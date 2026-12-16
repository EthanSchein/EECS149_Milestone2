/**
 * test_ahover.c - Host unit tests for the platform's pure modules (start
 * gesture, preflight checks, envelope monitor, failsafe, convergence, ring
 * log, protocol). The hardware adapter and whole flights are in test_hal.c;
 * the core's own tests are in inspection/.
 *
 * Build and run on the Mac:  make -C test
 *
 * Also writes build/sample_log.raw, a memory image with known contents, used
 * to check tools/ahover_download_log.py --from-file against the C layout.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ahover_config.h"
#include "ahover_hal.h"
#include "ahover_proto.h"
#include "ahover_rangestats.h"
#include "ahover_ringlog.h"
#include "ahover_safety.h"
#include "ahover_start.h"
#include "ahover_trigger.h"
#include "ahover_types.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    checks++;                                                                \
    if (!(cond)) {                                                           \
      failures++;                                                            \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);               \
    }                                                                        \
  } while (0)

#define CHECK_EQ(a, b)                                                       \
  do {                                                                       \
    checks++;                                                                \
    long _a = (long)(a), _b = (long)(b);                                     \
    if (_a != _b) {                                                          \
      failures++;                                                            \
      printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__,    \
             #a, #b, _a, _b);                                                \
    }                                                                        \
  } while (0)

/* ------------------------------------------------------------------------ */
/* Fixtures                                                                  */
/* ------------------------------------------------------------------------ */

static void setRange(ahoverSnapshot_t* s, int idx, uint16_t mm) {
  s->rangeMm[idx] = mm;
  if (ahoverRangeRawIsValid(mm)) {
    s->rangeValid |= (uint8_t)(1u << idx);
  } else {
    s->rangeValid &= (uint8_t)~(1u << idx);
  }
}

/* Drone on the floor in an open room, just after the estimator reset. */
static ahoverSnapshot_t groundSnapshot(uint32_t nowMs) {
  ahoverSnapshot_t s;
  memset(&s, 0, sizeof(s));
  s.timeMs = nowMs;
  s.seq = 1;
  setRange(&s, AHOVER_RANGE_FRONT, 1500);
  setRange(&s, AHOVER_RANGE_BACK, AHOVER_RANGE_NO_TARGET_MM);
  setRange(&s, AHOVER_RANGE_LEFT, 900);
  setRange(&s, AHOVER_RANGE_RIGHT, 2000);
  setRange(&s, AHOVER_RANGE_UP, 2300);
  setRange(&s, AHOVER_RANGE_DOWN, 12);
  s.flowSqual = 40;
  s.flowMotion = 0xB0;
  s.estimateFinite = true;
  s.varZ = 0.0001f;
  s.vbat = 4.05f;
  return s;
}

/* Same room, hovering at the plan height. */
static ahoverSnapshot_t hoverSnapshot(uint32_t nowMs, float height) {
  ahoverSnapshot_t s = groundSnapshot(nowMs);
  s.z = height;
  setRange(&s, AHOVER_RANGE_DOWN, (uint16_t)(height * 1000.0f));
  setRange(&s, AHOVER_RANGE_UP, 1800);
  s.vbat = 3.75f;
  return s;
}

static ahoverSystemStatus_t readySystem(void) {
  ahoverSystemStatus_t sys;
  memset(&sys, 0, sizeof(sys));
  sys.calibrated = true;
  sys.deckFlow = true;
  sys.deckMultiranger = true;
  sys.estimatorKalman = true;
  sys.controllerPid = true;
  sys.canArm = true;
  sys.configOk = true;
  return sys;
}

/* Flight envelope: takeoff height, cruise speed and distance along the wall. */
static ahoverPlan_t makePlan(float heightM, float cruiseMps, float endXM) {
  ahoverPlan_t plan = { .heightM = heightM, .missionS = 10.0f, .ascentMps = 0.3f, .descentMps = 0.15f,
                        .cruiseMps = cruiseMps, .endXM = endXM, .doneHoldS = 2.0f };
  return plan;
}

/* ------------------------------------------------------------------------ */
/* Start gesture                                                             */
/* ------------------------------------------------------------------------ */

/* Feed one classification every 100 ms (the flight loop rate) for durMs. */
static ahoverTrigPhase_t feed(ahoverTrigger_t* t, const ahoverTrigConfig_t* cfg, uint32_t* now,
                              ahoverUpClass_t up, uint32_t durMs) {
  ahoverTrigPhase_t p = t->phase;
  for (uint32_t elapsed = 0; elapsed < durMs; elapsed += 100) {
    *now += 100;
    p = ahoverTriggerUpdate(t, cfg, *now, up);
  }
  return p;
}

static void testTrigger(void) {
  printf("start gesture\n");
  ahoverTrigConfig_t cfg;
  ahoverTriggerDefaultConfig(&cfg);
  ahoverTrigger_t t;
  uint32_t now = 1000;

  /* Classification */
  CHECK_EQ(ahoverClassifyUp(false, AHOVER_RANGE_NO_TARGET_MM, &cfg), AHOVER_UP_CLEAR);
  CHECK_EQ(ahoverClassifyUp(true, 100, &cfg), AHOVER_UP_COVERED);
  CHECK_EQ(ahoverClassifyUp(true, 350, &cfg), AHOVER_UP_AMBIGUOUS);
  CHECK_EQ(ahoverClassifyUp(true, 2000, &cfg), AHOVER_UP_CLEAR);

  /* Valid gesture: cover 1.5 s, remove. */
  ahoverTriggerReset(&t, now);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_COVERED, 1500), AHOVER_TRIG_HELD);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 500), AHOVER_TRIG_FIRED);

  /* Too short: cover 0.5 s, remove -> nothing. */
  ahoverTriggerReset(&t, now);
  feed(&t, &cfg, &now, AHOVER_UP_COVERED, 500);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 2000), AHOVER_TRIG_IDLE);

  /* Too long (e.g. under a table): lockout, removal does not fire. */
  ahoverTriggerReset(&t, now);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_COVERED, 4000), AHOVER_TRIG_LOCKOUT);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 500), AHOVER_TRIG_LOCKOUT);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 600), AHOVER_TRIG_IDLE);

  /* Hand comes back while releasing: lockout. */
  ahoverTriggerReset(&t, now);
  feed(&t, &cfg, &now, AHOVER_UP_COVERED, 1500);
  feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 100);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_COVERED, 100), AHOVER_TRIG_LOCKOUT);

  /* Release never becomes clearly clear: back to idle, no fire. */
  ahoverTriggerReset(&t, now);
  feed(&t, &cfg, &now, AHOVER_UP_COVERED, 1500);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_AMBIGUOUS, 2500), AHOVER_TRIG_IDLE);

  /* Forced lockout (after a cancelled preflight): the cancelling hand cannot
   * start a new flight; a fresh full gesture is needed after clearing. */
  ahoverTriggerLockout(&t, now);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_COVERED, 1500), AHOVER_TRIG_LOCKOUT);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 500), AHOVER_TRIG_LOCKOUT);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 600), AHOVER_TRIG_IDLE);
  feed(&t, &cfg, &now, AHOVER_UP_COVERED, 1500);
  CHECK_EQ(feed(&t, &cfg, &now, AHOVER_UP_CLEAR, 500), AHOVER_TRIG_FIRED);
}

/* ------------------------------------------------------------------------ */
/* Preflight checks                                                          */
/* ------------------------------------------------------------------------ */

static void testPreflight(void) {
  printf("preflight checks\n");
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverPlan_t plan = makePlan(0.3f, 0.0f, 2.0f);
  const uint32_t now = 5000;
  const ahoverSystemStatus_t sys = readySystem();

  ahoverSnapshot_t s = groundSnapshot(now);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_FINAL_MASK, 0), 0);

  /* "No target" on a side sensor counts as clear. */
  CHECK(ahoverRangeIsClear(&s, AHOVER_RANGE_BACK, 0.3f));

  s = groundSnapshot(now);
  s.usbPower = true;
  uint32_t f = ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(f, AHOVER_PF_USB);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_USB_CONNECTED);

  s = groundSnapshot(now);
  s.vbat = NAN;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_BATTERY);
  s.vbat = 3.7f;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_BATTERY);

  s = groundSnapshot(now);
  s.pitch = -8.0f;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_LEVEL);

  s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_DOWN, AHOVER_RANGE_NO_TARGET_MM);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_ON_GROUND);
  setRange(&s, AHOVER_RANGE_DOWN, 400);   /* held in the air */
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_ON_GROUND);

  s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_LEFT, 200);
  f = ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(f, AHOVER_PF_CLEAR_HORIZONTAL);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_OBSTACLE_HORIZONTAL);

  /* Hand over the top: ignored by the gate (it is the gesture), caught by the
   * final check. */
  s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_UP, 100);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), 0);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_FINAL_MASK, 0), AHOVER_PF_CLEAR_UP);

  /* Low ceiling relative to the target height. */
  s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_UP, 700);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_FINAL_MASK, 0), AHOVER_PF_CLEAR_UP);

  /* Estimate drifted after reset. */
  s = groundSnapshot(now);
  s.x = 0.3f;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_FINAL_MASK, 0), AHOVER_PF_AT_ORIGIN);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), 0);

  /* Stale data and missing sample. */
  s = groundSnapshot(now - 1000);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_SENSOR_FRESH);
  s = groundSnapshot(now);
  s.seq = 0;
  CHECK(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0) & AHOVER_PF_SENSOR_FRESH);

  /* Supervisor and configuration. */
  s = groundSnapshot(now);
  ahoverSystemStatus_t bad = readySystem();
  bad.tumbled = true;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_SUPERVISOR);
  bad = readySystem();
  bad.canArm = false;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), AHOVER_PF_SUPERVISOR);
  bad = readySystem();
  bad.deckMultiranger = false;
  f = ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_DECK_MULTIRANGER_MISSING);

  /* An external setpoint source blocks the start. */
  bad = readySystem();
  bad.externalSetpoint = true;
  s = groundSnapshot(now);
  f = ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(f, AHOVER_PF_COMMANDER);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_EXTERNAL_SETPOINT);

  /* Inconsistent inspection parameters block the start. */
  bad = readySystem();
  bad.configOk = false;
  s = groundSnapshot(now);
  f = ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(f, AHOVER_PF_CONFIG);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_CONFIG_INVALID);

  /* The ceiling must clear the takeoff height of the plan in use. */
  ahoverPlan_t tall = makePlan(0.8f, 0.0f, 2.0f);
  s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_UP, 1200);   /* 0.8 + 0.5 needed */
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &tall, &lim, now, AHOVER_PF_FINAL_MASK, 0), AHOVER_PF_CLEAR_UP);
  setRange(&s, AHOVER_RANGE_UP, 1400);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &tall, &lim, now, AHOVER_PF_FINAL_MASK, 0), 0);

  /* Height not yet observed (fresh filter): final check fails. */
  s = groundSnapshot(now);
  s.varZ = 1.0f;
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0), 0);
  CHECK_EQ(ahoverPreflightEvaluate(&s, &sys, &plan, &lim, now, AHOVER_PF_FINAL_MASK, 0), AHOVER_PF_ESTIMATOR_VAR);

  /* Priority: deck missing is reported before battery. */
  bad = readySystem();
  bad.deckMultiranger = false;
  s.vbat = 3.0f;
  f = ahoverPreflightEvaluate(&s, &bad, &plan, &lim, now, AHOVER_PF_GATE_MASK, 0);
  CHECK_EQ(ahoverPreflightReason(f), AHOVER_REASON_DECK_MULTIRANGER_MISSING);
}

/* ------------------------------------------------------------------------ */
/* Horizontal clearance: blocked mask, hold, bench advisory                  */
/* ------------------------------------------------------------------------ */

static ahoverReason_t monitorFor(ahoverMonitor_t* m, uint32_t* now,
                                 ahoverSnapshot_t s, const ahoverPlan_t* plan,
                                 const ahoverLimits_t* lim, uint32_t durMs);

static void testClearance(void) {
  printf("horizontal clearance\n");
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverPlan_t plan = makePlan(0.3f, 0.0f, 2.0f);
  const ahoverSystemStatus_t sys = readySystem();
  uint32_t now = 20000;
  uint32_t seq = 5000;

  /* Enforced unless a bench image opts out. */
  CHECK(lim.horizontalAdvisory == false);
  CHECK(ahoverClampClearHoriz(NAN) == AHOVER_CLEAR_HORIZ_M);
  CHECK(ahoverClampClearHoriz(0.0f) == 0.10f);

  /* Which sensor: left at 254 mm, right "no target", back exactly at the limit. */
  ahoverSnapshot_t s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_LEFT, 254);
  setRange(&s, AHOVER_RANGE_RIGHT, AHOVER_RANGE_NO_TARGET_MM);
  setRange(&s, AHOVER_RANGE_BACK, 300);
  CHECK_EQ(ahoverHorizontalBlockedMask(&s, 0.30f), 1u << AHOVER_RANGE_LEFT);
  setRange(&s, AHOVER_RANGE_FRONT, 0);   /* valid zero: touching */
  CHECK_EQ(ahoverHorizontalBlockedMask(&s, 0.30f), (1u << AHOVER_RANGE_LEFT) | (1u << AHOVER_RANGE_FRONT));

  /* Flicker typical of a weak/grazing return on the left: 254 mm and
   * "no target" alternating. Per-sample judgement flaps; the hold does not. */
  ahoverClearance_t c;
  ahoverClearanceReset(&c);
  int rawFlaps = 0, heldFlaps = 0;
  uint8_t prevRaw = 0, prevHeld = 0;
  for (int k = 0; k < 40; k++) {
    now += 100;
    ahoverSnapshot_t f = groundSnapshot(now);
    f.seq = ++seq;
    setRange(&f, AHOVER_RANGE_LEFT, (k % 3 == 0) ? 254 : AHOVER_RANGE_NO_TARGET_MM);
    const uint8_t held = ahoverClearanceUpdate(&c, &f, &lim);
    if (k > 0 && c.rawMask != prevRaw) { rawFlaps++; }
    if (k > 0 && held != prevHeld) { heldFlaps++; }
    prevRaw = c.rawMask;
    prevHeld = held;
    /* The check fails at every sample once blocked, even when this sample is clear. */
    if (k > 0) {
      CHECK_EQ(ahoverPreflightEvaluate(&f, &sys, &plan, &lim, now, AHOVER_PF_GATE_MASK, held),
               AHOVER_PF_CLEAR_HORIZONTAL);
    }
  }
  CHECK(rawFlaps > 20);
  CHECK_EQ(heldFlaps, 0);
  CHECK_EQ(c.heldMask, 1u << AHOVER_RANGE_LEFT);

  /* Release only after >= clearance + margin for the whole hold time. */
  for (int k = 0; k < 9; k++) {       /* 0.9 s clear */
    now += 100;
    ahoverSnapshot_t f = groundSnapshot(now);
    f.seq = ++seq;
    ahoverClearanceUpdate(&c, &f, &lim);
  }
  CHECK_EQ(c.heldMask, 1u << AHOVER_RANGE_LEFT);
  for (int k = 0; k < 2; k++) {
    now += 100;
    ahoverSnapshot_t f = groundSnapshot(now);
    f.seq = ++seq;
    ahoverClearanceUpdate(&c, &f, &lim);
  }
  CHECK_EQ(c.heldMask, 0);

  /* Readings inside the margin band (300..349 mm) never release. */
  ahoverClearanceReset(&c);
  for (int k = 0; k < 30; k++) {
    now += 100;
    ahoverSnapshot_t f = groundSnapshot(now);
    f.seq = ++seq;
    setRange(&f, AHOVER_RANGE_RIGHT, (k == 0) ? 290 : 330);
    ahoverClearanceUpdate(&c, &f, &lim);
  }
  CHECK_EQ(c.heldMask, 1u << AHOVER_RANGE_RIGHT);
  CHECK_EQ(c.rawMask, 0);

  /* Repeated snapshot (same seq) is not counted twice. */
  ahoverSnapshot_t same = groundSnapshot(now);
  same.seq = seq;
  setRange(&same, AHOVER_RANGE_FRONT, 100);
  ahoverClearanceUpdate(&c, &same, &lim);
  CHECK_EQ(c.rawMask, 0);

  /* Bench advisory: the in-flight monitor records but does not return a
   * side obstacle; every other condition is unaffected. */
  ahoverMonitor_t m;
  ahoverMonitorReset(&m);
  ahoverLimits_t adv = lim;
  adv.horizontalAdvisory = true;
  ahoverSnapshot_t h = hoverSnapshot(now, 0.3f);
  setRange(&h, AHOVER_RANGE_RIGHT, 250);
  CHECK_EQ(monitorFor(&m, &now, h, &plan, &adv, 500), AHOVER_REASON_NONE);
  CHECK(m.horizontalAdvisoryTripped);
  h.roll = 45.0f;
  CHECK_EQ(monitorFor(&m, &now, h, &plan, &adv, 500), AHOVER_REASON_TILT_EXCESSIVE);
  ahoverMonitorReset(&m);
  h.roll = 0.0f;
  CHECK_EQ(monitorFor(&m, &now, h, &plan, &lim, 500), AHOVER_REASON_OBSTACLE_HORIZONTAL);
  CHECK(!m.horizontalAdvisoryTripped);

  /* In flight the left sensor faces the wall: that distance belongs to the
   * contracts' wall channel (governor, RETREAT), never to this check. */
  h = hoverSnapshot(now, 0.3f);
  setRange(&h, AHOVER_RANGE_LEFT, 250);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &plan, &lim), 0);
  CHECK_EQ(ahoverHorizontalBlockedMask(&h, lim.clearHorizM), 1u << AHOVER_RANGE_LEFT);   /* still blocks a start */
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, h, &plan, &lim, 1000), AHOVER_REASON_NONE);
  setRange(&h, AHOVER_RANGE_LEFT, 0);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &plan, &lim), 0);

  /* Front: the clearance grows with the cruise speed (0.30 m + 0.8 s of travel). */
  h = hoverSnapshot(now, 0.3f);
  setRange(&h, AHOVER_RANGE_FRONT, 600);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &plan, &lim), 0);                    /* hovering: 0.30 m */
  ahoverPlan_t cruising = makePlan(0.3f, 0.5f, 2.0f);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &cruising, &lim), 1u << AHOVER_RANGE_FRONT);   /* 0.5 m/s: 0.70 m */
  setRange(&h, AHOVER_RANGE_FRONT, 720);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &cruising, &lim), 0);
  setRange(&h, AHOVER_RANGE_BACK, 600);                                      /* back and right: plain clearance */
  setRange(&h, AHOVER_RANGE_RIGHT, 310);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &cruising, &lim), 0);
  setRange(&h, AHOVER_RANGE_BACK, 290);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &cruising, &lim), 1u << AHOVER_RANGE_BACK);
  /* A NaN speed must not shrink the front clearance. */
  ahoverPlan_t broken = makePlan(0.3f, NAN, 2.0f);
  setRange(&h, AHOVER_RANGE_BACK, AHOVER_RANGE_NO_TARGET_MM);
  setRange(&h, AHOVER_RANGE_FRONT, 250);
  CHECK_EQ(ahoverFlightBlockedMask(&h, &broken, &lim), 1u << AHOVER_RANGE_FRONT);
}

/* ------------------------------------------------------------------------ */
/* Range statistics                                                          */
/* ------------------------------------------------------------------------ */

static void testRangeStats(void) {
  printf("range statistics\n");
  ahoverRangeStats_t st;
  ahoverRangeStatsReset(&st);
  uint32_t seq = 9000;

  /* left: weak return (254 mm one sample in three); right: object near the
   * limit (290/310 mm); front: steady 1500 mm with one 600 mm spike. */
  for (int k = 0; k < 30; k++) {
    ahoverSnapshot_t s = groundSnapshot(1000u + 100u * (uint32_t)k);
    s.seq = ++seq;
    setRange(&s, AHOVER_RANGE_LEFT, (k % 3 == 0) ? 254 : AHOVER_RANGE_NO_TARGET_MM);
    setRange(&s, AHOVER_RANGE_RIGHT, (k & 1) ? 290 : 310);
    setRange(&s, AHOVER_RANGE_FRONT, (k == 10) ? 600 : 1500);
    ahoverRangeStatsUpdate(&st, &s, 0.30f);
    ahoverRangeStatsUpdate(&st, &s, 0.30f);   /* duplicate ignored */
  }
  const ahoverRangeStat_t* l = &st.dir[AHOVER_RANGE_LEFT];
  CHECK_EQ(l->samples, 30);
  CHECK_EQ(l->valid, 10);
  CHECK_EQ(l->blocked, 10);
  CHECK_EQ(l->flips, 19);
  CHECK_EQ(l->spikes, 0);
  CHECK_EQ(l->minValidMm, 254);
  CHECK_EQ(l->maxValidMm, 254);

  const ahoverRangeStat_t* r = &st.dir[AHOVER_RANGE_RIGHT];
  CHECK_EQ(r->valid, 30);
  CHECK_EQ(r->blocked, 15);
  CHECK_EQ(r->flips, 0);
  CHECK_EQ(r->minValidMm, 290);
  CHECK_EQ(r->maxValidMm, 310);

  const ahoverRangeStat_t* f = &st.dir[AHOVER_RANGE_FRONT];
  CHECK_EQ(f->blocked, 0);
  CHECK_EQ(f->spikes, 2);                 /* down and back up */

  const ahoverRangeStat_t* b = &st.dir[AHOVER_RANGE_BACK];
  CHECK_EQ(b->valid, 0);
  CHECK_EQ(b->minValidMm, AHOVER_RANGE_STAT_NONE);
  CHECK_EQ(b->lastMm, AHOVER_RANGE_NO_TARGET_MM);

  /* up/down never count as "blocked" (horizontal clearance only). */
  CHECK_EQ(st.dir[AHOVER_RANGE_DOWN].blocked, 0);
}

/* ------------------------------------------------------------------------ */
/* Flight envelope monitor                                                   */
/* ------------------------------------------------------------------------ */

/* Run the monitor every 100 ms (one cycle per sensor sample) for durMs with
 * the same snapshot (refreshed timestamp). Returns the first non-NONE verdict,
 * or NONE. Valid ranges get +-1 mm of noise like real ToF sensors, unless
 * noise is disabled (frozen sensor). */
static uint32_t testSeq = 100;

static ahoverReason_t monitorForNoise(ahoverMonitor_t* m, uint32_t* now,
                                      ahoverSnapshot_t s, const ahoverPlan_t* plan,
                                      const ahoverLimits_t* lim, uint32_t durMs, bool noise) {
  const ahoverSnapshot_t base = s;
  for (uint32_t elapsed = 0; elapsed < durMs; elapsed += 50) {
    *now += 50;
    s.timeMs = *now;
    s.seq = ++testSeq;
    for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
      if (noise && ((base.rangeValid >> i) & 1u)) {
        s.rangeMm[i] = (uint16_t)(base.rangeMm[i] + (testSeq & 1u));
      }
    }
    const ahoverReason_t r = ahoverMonitorUpdate(m, *now, &s, plan, lim, 0.0f, 0.0f);
    if (r != AHOVER_REASON_NONE) {
      return r;
    }
  }
  return AHOVER_REASON_NONE;
}

static ahoverReason_t monitorFor(ahoverMonitor_t* m, uint32_t* now,
                                 ahoverSnapshot_t s, const ahoverPlan_t* plan,
                                 const ahoverLimits_t* lim, uint32_t durMs) {
  return monitorForNoise(m, now, s, plan, lim, durMs, true);
}

static void testMonitor(void) {
  printf("flight envelope monitor\n");
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverPlan_t plan = makePlan(0.3f, 0.0f, 2.0f);
  ahoverMonitor_t m;
  uint32_t now = 10000;

  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, hoverSnapshot(now, 0.3f), &plan, &lim, 3000), AHOVER_REASON_NONE);

  /* On the floor during takeoff: side sensors near the floor are ignored, and
   * the height is the floor channel's business, not the envelope's. */
  ahoverMonitorReset(&m);
  ahoverSnapshot_t s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_RIGHT, 150);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 2000), AHOVER_REASON_NONE);

  /* Tilt beyond what the controller can command must persist 300 ms. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.roll = 45.0f;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 250), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 100), AHOVER_REASON_TILT_EXCESSIVE);
  /* Up to the core's own tilt assumption (35 deg) the envelope stays out. */
  ahoverMonitorReset(&m);
  s.roll = 34.0f;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 1000), AHOVER_REASON_NONE);

  /* A short spike resets the timer. */
  ahoverMonitorReset(&m);
  s.roll = 45.0f;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 200), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, hoverSnapshot(now, 0.3f), &plan, &lim, 100), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 200), AHOVER_REASON_NONE);

  /* Operator hand above the drone. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_UP, 120);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 300), AHOVER_REASON_OBSTACLE_UP);

  /* Obstacle on the right while flying. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_RIGHT, 250);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 300), AHOVER_REASON_OBSTACLE_HORIZONTAL);

  /* End wall ahead while cruising: caught 0.7 m out at 0.5 m/s. */
  ahoverPlan_t cruising = makePlan(0.3f, 0.5f, 2.0f);
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_FRONT, 650);
  CHECK_EQ(monitorFor(&m, &now, s, &cruising, &lim, 300), AHOVER_REASON_OBSTACLE_HORIZONTAL);
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 300), AHOVER_REASON_NONE);

  /* Corridor box: sideways limit, a little behind the start, a little beyond
   * the end. Flying along the wall inside it is fine. */
  ahoverPlan_t corridor = makePlan(0.3f, 0.3f, 3.0f);
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.x = 2.9f;
  s.y = 0.5f;
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 500), AHOVER_REASON_NONE);
  ahoverMonitorReset(&m);                             /* (a new position is a new flight here) */
  s.x = 3.4f;                                         /* up to 0.5 m past the end */
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 500), AHOVER_REASON_NONE);
  ahoverMonitorReset(&m);
  s.x = 3.6f;
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 250), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 100), AHOVER_REASON_GEOFENCE);
  ahoverMonitorReset(&m);
  s.x = -0.6f;
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 500), AHOVER_REASON_GEOFENCE);
  ahoverMonitorReset(&m);
  s.x = 1.0f;
  s.y = -1.6f;
  CHECK_EQ(monitorFor(&m, &now, s, &corridor, &lim, 500), AHOVER_REASON_GEOFENCE);
  /* A NaN position is never "inside" (in flight it is first caught as a
   * non-finite or jumping estimate; either way the drone lands). */
  ahoverMonitorReset(&m);
  s.y = NAN;
  CHECK(monitorFor(&m, &now, s, &corridor, &lim, 500) != AHOVER_REASON_NONE);

  /* Climbing through the ceiling (takeoff height + 0.3 m): the contracts only
   * bound how close the drone gets, not how far it climbs. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.7f);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 300), AHOVER_REASON_ALTITUDE_CEILING);
  ahoverPlan_t tall = makePlan(0.8f, 0.0f, 2.0f);
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, hoverSnapshot(now, 1.0f), &tall, &lim, 1000), AHOVER_REASON_NONE);
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, hoverSnapshot(now, 1.2f), &tall, &lim, 300), AHOVER_REASON_ALTITUDE_CEILING);

  /* Estimate and ToF disagree. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_DOWN, 900);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 1200), AHOVER_REASON_RANGE_MISMATCH);

  /* Owned by the contracts, so NOT envelope trips: downward range lost (A2 ->
   * HOVER -> LAND), battery voltage and flow quality (A6). */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_DOWN, AHOVER_RANGE_NO_TARGET_MM);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 3000), AHOVER_REASON_NONE);
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.vbat = 3.0f;
  s.flowSqual = 0;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 3000), AHOVER_REASON_NONE);

  /* The power manager's own low-battery state is an independent backstop. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.batteryLow = true;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 900), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 200), AHOVER_REASON_BATTERY_LOW);

  /* Stale data trips immediately, and outranks everything else. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.roll = 50.0f;
  now += 50;
  s.timeMs = now - 800;
  s.seq = ++testSeq;
  CHECK_EQ(ahoverMonitorUpdate(&m, now, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_SENSOR_STALE);

  /* Non-finite estimate. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.z = NAN;
  s.estimateFinite = false;
  now += 50;
  s.timeMs = now;
  s.seq = ++testSeq;
  CHECK_EQ(ahoverMonitorUpdate(&m, now, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_ESTIMATE_INVALID);

  /* Estimator reset mid-flight: variance back to 1.0 and position snaps to 0. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.5f);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 500), AHOVER_REASON_NONE);
  s.z = 0.0f;
  s.varZ = 1.0f;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 100), AHOVER_REASON_ESTIMATE_JUMP);

  /* Variance alone (no jump) must persist 200 ms. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.varZ = 0.05f;
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 150), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 100), AHOVER_REASON_ESTIMATOR_VARIANCE);
  s.varZ = NAN;
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, s, &plan, &lim, 300), AHOVER_REASON_ESTIMATOR_VARIANCE);

  /* Normal motion at the speed limit is not a jump: 0.9 m/s for 1 s. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  for (int i = 0; i < 20; i++) {
    now += 50;
    s.timeMs = now;
    s.seq = ++testSeq;
    s.x = 0.045f * (float)i - 0.4f;
    s.rangeMm[AHOVER_RANGE_FRONT] = (uint16_t)(1500 + i);
    s.rangeMm[AHOVER_RANGE_DOWN] = (uint16_t)(300 + (i & 1));
    CHECK_EQ(ahoverMonitorUpdate(&m, now, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_NONE);
  }

  /* Frozen Multi-ranger / ToF (sensor stopped measuring): identical values for > 1.5 s. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  CHECK_EQ(monitorForNoise(&m, &now, s, &plan, &lim, 1400, false), AHOVER_REASON_NONE);
  CHECK_EQ(monitorForNoise(&m, &now, s, &plan, &lim, 300, false), AHOVER_REASON_SENSOR_FROZEN);

  /* ... but "no target" everywhere (open space) never counts as frozen. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_UP; i++) {
    setRange(&s, i, AHOVER_RANGE_NO_TARGET_MM);
  }
  CHECK_EQ(monitorForNoise(&m, &now, s, &plan, &lim, 3000, true), AHOVER_REASON_NONE);

  /* Frozen sensors are not checked on the floor (takeoff). */
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorForNoise(&m, &now, groundSnapshot(now), &plan, &lim, 3000, false), AHOVER_REASON_NONE);
}

/* ------------------------------------------------------------------------ */
/* Failsafe lander                                                           */
/* ------------------------------------------------------------------------ */

static void testFailsafe(void) {
  printf("failsafe lander\n");
  ahoverFailsafe_t f;
  uint32_t now = 50000;

  /* Descends until the downward range has read "on the ground" three samples
   * in a row; a single low reading is not enough. */
  ahoverFailsafeStart(&f, now, 9000);
  ahoverSnapshot_t s = hoverSnapshot(now, 0.5f);
  for (int i = 0; i < 20; i++) {
    now += 100;
    CHECK(!ahoverFailsafeStep(&f, &s, now));
  }
  setRange(&s, AHOVER_RANGE_DOWN, 40);
  now += 100;
  CHECK(!ahoverFailsafeStep(&f, &s, now));
  setRange(&s, AHOVER_RANGE_DOWN, 300);            /* glitch over: counter restarts */
  now += 100;
  CHECK(!ahoverFailsafeStep(&f, &s, now));
  setRange(&s, AHOVER_RANGE_DOWN, 55);
  now += 100;
  CHECK(!ahoverFailsafeStep(&f, &s, now));
  now += 100;
  CHECK(!ahoverFailsafeStep(&f, &s, now));
  now += 100;
  CHECK(ahoverFailsafeStep(&f, &s, now));          /* third in a row: motors off */

  /* Latched: a reading that goes invalid after touchdown must not restart them. */
  setRange(&s, AHOVER_RANGE_DOWN, AHOVER_RANGE_NO_TARGET_MM);
  now += 100;
  CHECK(ahoverFailsafeStep(&f, &s, now));
  setRange(&s, AHOVER_RANGE_DOWN, 900);
  CHECK(ahoverFailsafeStep(&f, &s, now + 100));

  /* Without the ranger: motors off when the time limit has passed, not before. */
  ahoverFailsafeStart(&f, now, 9000);
  s = hoverSnapshot(now, 0.5f);
  setRange(&s, AHOVER_RANGE_DOWN, AHOVER_RANGE_NO_TARGET_MM);
  CHECK(!ahoverFailsafeStep(&f, &s, now + 8900));
  CHECK(!ahoverFailsafeStep(&f, &s, now + 9000));
  CHECK(ahoverFailsafeStep(&f, &s, now + 9100));

  /* A zero reading is "no sample yet" in the firmware's table only before the
   * first measurement; in flight a valid 0 mm means on the ground. */
  ahoverFailsafeStart(&f, now, 9000);
  s = hoverSnapshot(now, 0.5f);
  setRange(&s, AHOVER_RANGE_DOWN, 0);
  CHECK(!ahoverFailsafeStep(&f, &s, now + 100));
  CHECK(!ahoverFailsafeStep(&f, &s, now + 200));
  CHECK(ahoverFailsafeStep(&f, &s, now + 300));
}

/* ------------------------------------------------------------------------ */
/* Convergence, plan and limits                                              */
/* ------------------------------------------------------------------------ */

static void testConvergence(void) {
  printf("convergence, plan, limits\n");
  ahoverConvergence_t c;
  ahoverConvergenceReset(&c);
  uint32_t now = 0;

  /* Samples closer than the spacing are ignored. */
  for (int i = 0; i < 100; i++) {
    now += 10;
    ahoverConvergenceAdd(&c, now, 0.01f, 0.01f, 0.01f);
  }
  CHECK(c.count < AHOVER_CONVERGE_SAMPLES);
  CHECK(!ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD));

  ahoverConvergenceReset(&c);
  for (int i = 0; i < AHOVER_CONVERGE_SAMPLES - 1; i++) {
    now += 100;
    ahoverConvergenceAdd(&c, now, 0.01f, 0.01f, 0.01f);
  }
  CHECK(!ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD));
  now += 100;
  ahoverConvergenceAdd(&c, now, 0.01f, 0.01f, 0.0105f);
  CHECK(ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD));

  /* Still settling: spread too large. */
  ahoverConvergenceReset(&c);
  for (int i = 0; i < AHOVER_CONVERGE_SAMPLES; i++) {
    now += 100;
    const float v = 0.05f - 0.001f * (float)i;
    ahoverConvergenceAdd(&c, now, v, 0.01f, 0.01f);
  }
  CHECK(!ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD));

  /* NaN never counts as converged. */
  ahoverConvergenceReset(&c);
  for (int i = 0; i < AHOVER_CONVERGE_SAMPLES; i++) {
    now += 100;
    ahoverConvergenceAdd(&c, now, NAN, 0.01f, 0.01f);
  }
  CHECK(!ahoverConvergenceDone(&c, AHOVER_CONVERGE_SPREAD));

  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverLimitsApplyParams(&lim, 9.0f, 0.0f, NAN, 5.0f);
  CHECK(lim.vbatTakeoffMin == 4.20f);
  CHECK(lim.clearHorizM == 0.10f);
  CHECK(lim.geofenceM == AHOVER_GEOFENCE_M);
  CHECK(lim.varZMax == 0.25f);   /* always below the post-reset 1.0 */
  CHECK(ahoverClampOr(NAN, 1.0f, 2.0f, 1.5f) == 1.5f);
  CHECK(ahoverClampOr(5.0f, 1.0f, 2.0f, 1.5f) == 2.0f);

  CHECK(strcmp(ahoverStateName(AHOVER_STATE_FLIGHT), "FLIGHT") == 0);
  CHECK(strcmp(ahoverStateName(AHOVER_STATE_TOUCHDOWN), "TOUCHDOWN") == 0);
  CHECK(strcmp(ahoverReasonName(AHOVER_REASON_CONTRACT_GOVERNOR), "G5 governor guarantee violated") == 0);
  CHECK(strcmp(ahoverReasonName(200), "?") == 0);
  /* The tools read these names from the header by position. */
  CHECK_EQ(AHOVER_REASON_MISSION_COMPLETE, 1);
  CHECK_EQ(AHOVER_STATE_FLIGHT, 3);
}

/* ------------------------------------------------------------------------ */
/* Ring log                                                                  */
/* ------------------------------------------------------------------------ */

static ahoverRecord_t makeRecord(uint32_t i) {
  ahoverRecord_t r;
  memset(&r, 0, sizeof(r));
  r.timeMs = 100000u + 100u * i;
  r.state = (uint8_t)(i % AHOVER_STATE_COUNT);
  r.reason = (uint8_t)(i % 5);
  for (int k = 0; k < 6; k++) {
    r.rangeMm[k] = (uint16_t)(1000 + 10 * k + i);
  }
  r.rangeMm[AHOVER_RANGE_BACK] = (uint16_t)AHOVER_RANGE_NO_TARGET_MM;
  r.rangeValid = 0x3D;
  r.flowSqual = (uint8_t)i;
  r.inspMode = (uint8_t)(i % 7);
  r.inspFlags = (uint8_t)(0x0F ^ i);
  r.marginMm[0] = (int16_t)(900 - (int)i);
  r.marginMm[1] = (int16_t)(500 + (int)i);
  r.govCmdMmps[0] = (int16_t)(300 - 10 * (int)i);
  r.govCmdMmps[1] = (int16_t)(-200 + (int)i);
  r.outMmps[0] = 500;
  r.outMmps[1] = (int16_t)(300 - 10 * (int)i);
  r.outMmps[2] = (int16_t)(-150 - (int)i);
  r.monBits[0] = (uint8_t)(i & 0x3F);
  r.monBits[1] = 0x20;
  r.ageMs[0] = (uint8_t)(60 + i);
  r.ageMs[1] = 255;
  r.supBits = (uint16_t)(AHOVER_SUP_ACTIVE | (i & 0x0FFF));
  r.posMm[0] = (int16_t)i;
  r.posMm[1] = (int16_t)(-(int)i);
  r.posMm[2] = (int16_t)(300 + i);
  r.velMmps[0] = 5;
  r.velMmps[1] = -5;
  r.velMmps[2] = (int16_t)i;
  r.rpyCdeg[0] = 150;
  r.rpyCdeg[1] = -250;
  r.rpyCdeg[2] = (int16_t)(1000 + i);
  r.vbatMv = (uint16_t)(3900 - i);
  return r;
}

static void testRing(void) {
  printf("ring log\n");
  enum { N0 = 7, N1 = 5, CAP = N0 + N1 };
  static ahoverRecord_t seg0[N0];
  static ahoverRecord_t seg1[N1];
  ahoverRing_t r;
  ahoverRingInit(&r, seg0, N0, seg1, N1);
  ahoverLogMeta_t meta = { .flightBuild = 1, .recording = 0, .finalState = AHOVER_STATE_DONE,
                           .finalReason = AHOVER_REASON_MISSION_COMPLETE, .sampleHz = 10,
                           .sessionStartMs = 99000 };
  /* The parameter set of the session: here the simulation's own mission with
   * a wider wall standoff. */
  {
    ahoverInspParams_t u;
    ahoverHalParamsDefault(&u);
    u.cruise = 0.5f;
    u.endX = 9.0f;
    u.wBuf = 0.45f;
    insp_params_t p;
    ahoverPlan_t plan;
    ahoverHalBuildParams(&u, &p, &plan);
    ahoverHalLogParams(&p, &plan, &meta.params);
  }
  enum { PREFIX = 32 + 140, REC = 62 };
  CHECK_EQ(AHOVER_LOG_PARAM_COUNT, 35);           /* version 6: 34 of version 3, then SUP_SPEED */

  CHECK_EQ(r.capacity, CAP);
  CHECK_EQ(ahoverRingImageSize(&r), PREFIX + CAP * REC);

  for (uint32_t i = 0; i < 5; i++) {
    ahoverRecord_t rec = makeRecord(i);
    ahoverRingPush(&r, &rec);
  }
  CHECK_EQ(r.count, 5);
  CHECK_EQ(ahoverRingOldestIndex(&r), 0);

  /* Overfill: 30 records into 12 slots. */
  ahoverRingClear(&r);
  for (uint32_t i = 0; i < 30; i++) {
    ahoverRecord_t rec = makeRecord(i);
    ahoverRingPush(&r, &rec);
  }
  CHECK_EQ(r.count, CAP);
  CHECK_EQ(r.total, 30);
  CHECK_EQ(ahoverRingOldestIndex(&r), 30 % CAP);

  /* Read the whole image in odd-sized chunks (like 24-byte CRTP reads) and
   * check header + chronological order of the unrolled records. */
  uint8_t image[PREFIX + CAP * REC];
  const uint32_t size = ahoverRingImageSize(&r);
  for (uint32_t addr = 0; addr < size; addr += 23) {
    const uint32_t len = (size - addr < 23) ? size - addr : 23;
    CHECK(ahoverRingReadImage(&r, &meta, addr, len, &image[addr]));
  }
  CHECK(!ahoverRingReadImage(&r, &meta, size - 10, 11, image));
  CHECK(!ahoverRingReadImage(&r, &meta, size + 1, 0, image));
  CHECK(ahoverRingReadImage(&r, &meta, size, 0, image));

  /* Which reads reach the records (refused while flying), and which only the
   * header and the parameter block (always allowed). */
  CHECK(!ahoverRingTouchesRecords(&r, 0, 32));
  CHECK(!ahoverRingTouchesRecords(&r, 32, 140));
  CHECK(!ahoverRingTouchesRecords(&r, 148, 24));            /* ends exactly at the first record */
  CHECK(ahoverRingTouchesRecords(&r, 149, 24));
  CHECK(ahoverRingTouchesRecords(&r, PREFIX, 1));
  CHECK(ahoverRingTouchesRecords(&r, 0, 255));
  CHECK(ahoverRingTouchesRecords(&r, size - 1, 1));
  CHECK(!ahoverRingTouchesRecords(&r, PREFIX, 0));
  CHECK(!ahoverRingTouchesRecords(&r, size, 24));           /* beyond the image: not a read at all */
  CHECK(!ahoverRingTouchesRecords(&r, 0xFFFFFFF0u, 24));

  ahoverLogHeader_t h;
  memcpy(&h, image, sizeof(h));
  CHECK_EQ(h.magic, AHOVER_LOG_MAGIC);
  CHECK_EQ(h.version, 6);
  CHECK_EQ(h.headerSize, PREFIX);
  CHECK_EQ(h.recordSize, REC);
  ahoverLogParams_t lp;
  memcpy(&lp, &image[32], sizeof(lp));
  CHECK(memcmp(&lp, &meta.params, sizeof(lp)) == 0);
  CHECK(lp.v[AHOVER_LOG_PARAM_T] == 0.1f && lp.v[AHOVER_LOG_PARAM_CRUISE_SPEED] == 0.5f);
  CHECK(lp.v[AHOVER_LOG_PARAM_WALL_D_MIN] == 0.2f && lp.v[AHOVER_LOG_PARAM_WALL_BUFFER] == 0.45f);
  CHECK(lp.v[AHOVER_LOG_PARAM_FLOOR_MAX_RATE] == 0.2f && lp.v[AHOVER_LOG_PARAM_HOVER_TIMEOUT] == 2.0f);
  /* Version 3: A9's wall threshold and the platform contracts' bounds. */
  CHECK(lp.v[AHOVER_LOG_PARAM_A9_WALL] == 0.5f && lp.v[AHOVER_LOG_PARAM_ACC_REL_ERR] == AHOVER_ACC_REL_ERR);
  CHECK(lp.v[AHOVER_LOG_PARAM_ACC_SPEED] == AHOVER_ACC_SPEED_MPS && lp.v[AHOVER_LOG_PARAM_ACC_SLACK] == AHOVER_ACC_SLACK_M);
  CHECK(fabsf(lp.v[AHOVER_LOG_PARAM_LAT_PIPE_MAX] - 0.050f) < 1e-6f && fabsf(lp.v[AHOVER_LOG_PARAM_LAT_E2E_MAX] - 0.150f) < 1e-6f);
  /* Version 6: the supervisory submode's speed. */
  CHECK(lp.v[AHOVER_LOG_PARAM_SUP_SPEED] == AHOVER_DEFAULT_SUP_SPEED);
  CHECK_EQ(h.capacity, CAP);
  CHECK_EQ(h.count, CAP);
  CHECK_EQ(h.oldestIndex, 30 % CAP);
  CHECK_EQ(h.totalWritten, 30);
  CHECK_EQ(h.finalReason, AHOVER_REASON_MISSION_COMPLETE);

  for (uint32_t k = 0; k < CAP; k++) {
    const uint32_t slotIdx = (h.oldestIndex + k) % CAP;
    ahoverRecord_t rec;
    memcpy(&rec, &image[PREFIX + slotIdx * REC], sizeof(rec));
    const ahoverRecord_t expected = makeRecord(30 - CAP + k);
    CHECK(memcmp(&rec, &expected, sizeof(rec)) == 0);
  }

  /* Sample file for the Python decoder test. */
  FILE* fp = fopen("build/sample_log.raw", "wb");
  if (fp) {
    fwrite(image, 1, size, fp);
    fclose(fp);
  } else {
    printf("  (could not write build/sample_log.raw)\n");
  }
}

/* ------------------------------------------------------------------------ */
/* App channel protocol                                                      */
/* ------------------------------------------------------------------------ */

static void testProto(void) {
  printf("app channel protocol\n");
  ahoverStatus_t st = {
    .state = AHOVER_STATE_FLIGHT, .reason = AHOVER_REASON_NONE, .pfPhase = 3, .token = 0x5C,
    .flags = AHOVER_STATUS_FLIGHT_BUILD | AHOVER_STATUS_RECORDING | AHOVER_STATUS_ARMED,
    .zCm = -12, .vbatMv = 3712, .pfFailed = 0x00012345u, .recCount = 251, .airDs = 123,
  };
  uint8_t buf[AHOVER_PROTO_STATUS_LEN + 1];
  const size_t n = ahoverProtoEncodeStatus(&st, &buf[1]);
  CHECK_EQ(n, 19);
  CHECK_EQ(buf[1], 0x41);
  CHECK_EQ(buf[2], 0x81);

  ahoverStatus_t back;
  CHECK(ahoverProtoDecodeStatus(&buf[1], n, &back));
  CHECK(memcmp(&st, &back, sizeof(st)) == 0);
  CHECK(!ahoverProtoDecodeStatus(&buf[1], n - 1, &back));

  /* Full CRTP packet as the nRF51 notifies it: header 0xD2 + payload = 20 bytes. */
  buf[0] = 0xD2;
  FILE* fp = fopen("build/sample_status.bin", "wb");
  if (fp) {
    fwrite(buf, 1, n + 1, fp);
    fclose(fp);
  }

  /* RANGES */
  ahoverRanges_t rg = { .seq = 0x7B, .validMask = 0x3D, .blockedRaw = 0x04, .blockedHeld = 0x04, .clearCm = 30,
                        .rangeMm = { 1500, 32767, 254, 2000, 1800, 12 } };
  uint8_t rbuf[AHOVER_PROTO_RANGES_LEN + 1];
  rbuf[0] = 0xD2;
  CHECK_EQ(ahoverProtoEncodeRanges(&rg, &rbuf[1]), 19);
  ahoverRanges_t rgBack;
  CHECK(ahoverProtoDecodeRanges(&rbuf[1], 19, &rgBack));
  CHECK(memcmp(&rg, &rgBack, sizeof(rg)) == 0);
  CHECK(!ahoverProtoDecodeStatus(&rbuf[1], 19, &back));
  fp = fopen("build/sample_ranges.bin", "wb");
  if (fp) {
    fwrite(rbuf, 1, sizeof(rbuf), fp);
    fclose(fp);
  }

  /* STATS */
  ahoverRangeStatMsg_t sm = { .dir = 2, .samples = 300, .valid = 100, .blocked = 100, .flips = 199,
                              .spikes = 0, .minValidMm = 231, .maxValidMm = 287, .lastMm = 32767 };
  uint8_t sbuf[AHOVER_PROTO_STATS_LEN + 1];
  sbuf[0] = 0xD2;
  CHECK_EQ(ahoverProtoEncodeStat(&sm, &sbuf[1]), 19);
  ahoverRangeStatMsg_t smBack;
  CHECK(ahoverProtoDecodeStat(&sbuf[1], 19, &smBack));
  CHECK(memcmp(&sm, &smBack, sizeof(sm)) == 0);
  fp = fopen("build/sample_stat.bin", "wb");
  if (fp) {
    fwrite(sbuf, 1, sizeof(sbuf), fp);
    fclose(fp);
  }

  /* START reply: refused, USB and battery failing (the Python decoder reads this file). */
  {
    const ahoverStartReply_t sr = { .nonce = 0x37, .result = AHOVER_START_CHECKS, .state = AHOVER_STATE_IDLE,
                                    .token = 0x5D, .failed = AHOVER_PF_USB | AHOVER_PF_BATTERY };
    uint8_t tbuf[AHOVER_PROTO_START_LEN + 1];
    tbuf[0] = 0xD2;
    CHECK_EQ(ahoverProtoEncodeStartReply(&sr, &tbuf[1]), 10);
    CHECK_EQ(tbuf[2], 0x88);
    ahoverStartReply_t srBack;
    CHECK(ahoverProtoDecodeStartReply(&tbuf[1], 10, &srBack));
    CHECK(memcmp(&sr, &srBack, sizeof(sr)) == 0);
    CHECK(!ahoverProtoDecodeStartReply(&tbuf[1], 9, &srBack));
    CHECK(!ahoverProtoDecodeStartReply(&buf[1], n, &srBack));   /* a STATUS is not a START reply */
    CHECK(!ahoverProtoDecodeStatus(&tbuf[1], 10, &back));
    FILE* tf = fopen("build/sample_start.bin", "wb");
    if (tf) {
      fwrite(tbuf, 1, sizeof(tbuf), tf);
      fclose(tf);
    }
  }

  /* INSP: the core's view of a step (here: RETREAT from the wall, clearance latched). */
  ahoverInspMsg_t im = { .mode = INSP_MODE_RETREAT,
                         .flags = AHOVER_INSP_WALL_VALID | AHOVER_INSP_FLOOR_VALID | AHOVER_INSP_A9_CHECKED |
                                  AHOVER_INSP_A9_OK,
                         .wallMm = 187, .floorMm = 512, .wallCmdCmps = -30, .floorCmdCmps = 1,
                         .monWall = AHOVER_MONBIT_CLEARANCE, .monFloor = 0, .verdict = AHOVER_VERDICT_NONE,
                         .retreats = 1, .hovers = 0, .incWall = 2, .incFloor = 0, .xCm = -37 };
  uint8_t ibuf[AHOVER_PROTO_INSP_LEN + 1];
  ibuf[0] = 0xD2;
  CHECK_EQ(ahoverProtoEncodeInsp(&im, &ibuf[1]), 19);
  CHECK_EQ(ibuf[2], 0x86);
  ahoverInspMsg_t imBack;
  CHECK(ahoverProtoDecodeInsp(&ibuf[1], 19, &imBack));
  CHECK(memcmp(&im, &imBack, sizeof(im)) == 0);
  CHECK(!ahoverProtoDecodeInsp(&rbuf[1], 19, &imBack));
  CHECK(!ahoverProtoDecodeStatus(&ibuf[1], 19, &back));
  fp = fopen("build/sample_insp.bin", "wb");
  if (fp) {
    fwrite(ibuf, 1, sizeof(ibuf), fp);
    fclose(fp);
  }

  /* LIVE: the latest log record in pieces. 26 bytes each over the full-size
   * Bluetooth characteristic, 15 over the one that cuts packets at 20 bytes. */
  const ahoverRecord_t live = makeRecord(29);               /* the newest record of sample_log.raw */
  const uint8_t* raw = (const uint8_t*)&live;
  uint8_t lbuf[1 + AHOVER_PROTO_LIVE_HEADER + AHOVER_PROTO_LIVE_MAX_DATA];
  lbuf[0] = 0xD2;
  CHECK_EQ(sizeof(lbuf), 31);                               /* a full CRTP packet */
  static const uint8_t pieceSizes[2] = { AHOVER_PROTO_LIVE_MAX_DATA, 15 };
  static const char* const pieceFiles[2] = { "build/sample_live_26.bin", "build/sample_live_15.bin" };
  for (int k = 0; k < 2; k++) {
    uint8_t rebuilt[sizeof(ahoverRecord_t)];
    memset(rebuilt, 0xEE, sizeof(rebuilt));
    size_t total = 0;
    fp = fopen(pieceFiles[k], "wb");
    for (uint8_t off = 0; off < sizeof(ahoverRecord_t); off = (uint8_t)(off + pieceSizes[k])) {
      const size_t len = ahoverProtoEncodeLive(0x5A, off, raw, sizeof(live), pieceSizes[k], &lbuf[1]);
      CHECK(len <= AHOVER_PROTO_LIVE_HEADER + pieceSizes[k]);
      CHECK(len + 1 <= ((k == 1) ? 20u : 31u));             /* fits the characteristic it is meant for */
      uint8_t seq, offset;
      const uint8_t* data;
      size_t dataLen;
      CHECK(ahoverProtoDecodeLive(&lbuf[1], len, &seq, &offset, &data, &dataLen));
      CHECK(seq == 0x5A && offset == off);
      memcpy(&rebuilt[offset], data, dataLen);
      total += dataLen;
      if (fp) {
        const uint8_t packetLen = (uint8_t)(len + 1);
        fwrite(&packetLen, 1, 1, fp);
        fwrite(lbuf, 1, packetLen, fp);
      }
    }
    if (fp) {
      fclose(fp);
    }
    CHECK_EQ(total, sizeof(ahoverRecord_t));
    CHECK(memcmp(rebuilt, raw, sizeof(rebuilt)) == 0);
  }
  /* The last piece is short; beyond the end there is no data; a client cannot
   * ask for more than a packet holds. */
  CHECK_EQ(ahoverProtoEncodeLive(1, 52, raw, sizeof(live), 26, &lbuf[1]), AHOVER_PROTO_LIVE_HEADER + 10);
  CHECK_EQ(ahoverProtoEncodeLive(1, 62, raw, sizeof(live), 26, &lbuf[1]), AHOVER_PROTO_LIVE_HEADER);
  CHECK_EQ(ahoverProtoEncodeLive(1, 200, raw, sizeof(live), 26, &lbuf[1]), AHOVER_PROTO_LIVE_HEADER);
  CHECK_EQ(ahoverProtoEncodeLive(1, 0, raw, sizeof(live), 255, &lbuf[1]),
           AHOVER_PROTO_LIVE_HEADER + AHOVER_PROTO_LIVE_MAX_DATA);
  CHECK_EQ(ahoverProtoEncodeLive(1, 0, raw, sizeof(live), 0, &lbuf[1]), AHOVER_PROTO_LIVE_HEADER);
  {
    uint8_t seq, offset;
    const uint8_t* data;
    size_t dataLen;
    CHECK(!ahoverProtoDecodeLive(&ibuf[1], 19, &seq, &offset, &data, &dataLen));
    CHECK(!ahoverProtoDecodeLive(&lbuf[1], 3, &seq, &offset, &data, &dataLen));
  }
}

/* ------------------------------------------------------------------------ */
/* Platform contracts: sensor accuracy (G1c/G2c), latency (GL1/GL2)          */
/* ------------------------------------------------------------------------ */

/* One core step on a wall reading @p wallM (published 30 ms before @p t),
 * then the accuracy monitor on it. The core is held in TAKEOFF, so only its
 * perception runs; @p judged says whether the monitor counts the step. */
static void accStep(insp_drone_t* d, ahoverAccuracyMon_t* m, float t, float wallM, bool judged) {
  insp_hal_in_t in;
  memset(&in, 0, sizeof(in));
  in.t = t;
  in.wall_range_m = wallM;
  in.wall_stamp = t - 0.03f;
  in.floor_range_m = 0.8f;
  in.floor_stamp = t - 0.015f;
  in.vbat = 4.0f;
  in.flow_squal = 200.0f;
  insp_hal_out_t out;
  insp_step(d, &in, &out);
  ahoverAccuracyStep(m, &d->est_wall, in.wall_stamp, d->wall.valid, judged);
}

static void testContracts(void) {
  printf("platform contracts: accuracy, latency\n");

  /* The constants fit the platform they rest on. */
  CHECK(AHOVER_ACC_SPEED_MPS >= AHOVER_MAX_SPEED_XY_MPS && AHOVER_ACC_SPEED_MPS >= AHOVER_MAX_SPEED_Z_MPS);
  CHECK(AHOVER_LAT_PIPE_MAX_MS < AHOVER_SAMPLE_PERIOD_MS && AHOVER_LAT_PIPE_MAX_MS < AHOVER_WATCHDOG_STALL_MS);
  CHECK(AHOVER_LAT_E2E_MAX_MS < 2 * AHOVER_SAMPLE_PERIOD_MS);      /* inside the core's 2T freshness budget */

  /* Two readings that can both be within 5 % of the truth. */
  CHECK(ahoverAccuracyAgree(0.50f, 0.50f, 0.0f));
  CHECK(ahoverAccuracyAgree(0.50f, 0.60f, 0.1f));    /* 0.10 <= 0.058 + 0.10 + 0.01 */
  CHECK(!ahoverAccuracyAgree(0.50f, 0.70f, 0.1f));   /* 0.20 >  0.063 + 0.10 + 0.01 */
  CHECK(ahoverAccuracyAgree(0.50f, 0.70f, 0.2f));    /* time to move there at 1 m/s */
  CHECK(ahoverAccuracyAgree(0.70f, 0.50f, -0.2f));   /* symmetric */
  CHECK(ahoverAccuracyAgree(2.00f, 2.20f, 0.0f));    /* both within 5 % of 2.1 m */
  CHECK(!ahoverAccuracyAgree(2.00f, 2.25f, 0.0f));   /* no distance is within 5 % of both */
  CHECK(!ahoverAccuracyAgree(NAN, 0.5f, 0.1f) && !ahoverAccuracyAgree(0.5f, 0.5f, NAN));

  insp_params_t p = insp_default_params();
  p.takeoff_height = 1.0e6f;                         /* perception only */
  insp_drone_t d;
  ahoverAccuracyMon_t m;
  float t = 0.0f;

  /* Steady readings: nothing flagged. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 10; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.500f + 0.001f * (float)(k % 3), true);
  }
  CHECK_EQ(m.outliers, 0);
  CHECK(!m.violated);
  CHECK_EQ(m.n, 3);
  CHECK(fabsf(d.wall.margin - 0.501f) < 0.0015f);

  /* One spike: flagged, counted; the median rejects it, nothing latches. */
  t += 0.1f;
  accStep(&d, &m, t, 1.20f, true);
  CHECK_EQ(m.outliers, 1);
  CHECK(!m.violated && d.wall.margin < 0.51f);
  for (int k = 0; k < 4; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, true);
  }
  CHECK_EQ(m.outliers, 1);
  CHECK(!m.violated);

  /* The same reading held (no new publication) is not new: not compared again. */
  {
    insp_hal_in_t in;
    memset(&in, 0, sizeof(in));
    in.wall_range_m = 1.20f;
    in.floor_range_m = 0.8f;
    in.vbat = 4.0f;
    in.flow_squal = 200.0f;
    in.t = t + 0.1f;
    in.wall_stamp = t + 0.05f;
    in.floor_stamp = t + 0.08f;
    insp_hal_out_t out;
    insp_step(&d, &in, &out);
    ahoverAccuracyStep(&m, &d.est_wall, in.wall_stamp, d.wall.valid, true);
    CHECK_EQ(m.outliers, 2);                         /* the new spike */
    in.t = t + 0.2f;
    in.floor_stamp = t + 0.18f;                      /* the wall reading is not republished */
    insp_step(&d, &in, &out);
    ahoverAccuracyStep(&m, &d.est_wall, in.wall_stamp, d.wall.valid, true);
    CHECK_EQ(m.outliers, 2);
    CHECK(!m.violated);
    t += 0.2f;
  }

  /* Two in a row: the median itself is an outlier -> latched. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, true);
  }
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, true);
  CHECK(!m.violated);
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, true);
  CHECK(m.violated);
  CHECK_EQ(m.outliers, 2);
  CHECK(fabsf(d.wall.margin - 1.10f) < 0.001f);      /* ... which is what the governor would have used */

  /* Spikes on every other reading: two of three in the window, also latched
   * (the median of {1.1, 0.5, 1.1} is 1.1). */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, true);
  }
  const float alternating[] = { 1.10f, 0.50f, 1.10f };
  for (int k = 0; k < 3; k++) {
    t += 0.1f;
    accStep(&d, &m, t, alternating[k], true);
  }
  CHECK(m.violated);

  /* HARDWARE_VALIDATION run 2n: 1.5 m from the wall, a card into the beam at
   * 0.6 m and held: a 0.9 m jump, twice in the window -> latched. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 1.50f, true);
  }
  for (int k = 0; k < 3; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.60f, true);
  }
  CHECK(m.violated);
  /* A card at 0.3 m in front of a wall at 0.5 m: 0.2 m is what 1 m/s covers in
   * the 0.2 s to the median's reading. Only the first reading is an outlier. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, true);
  }
  for (int k = 0; k < 3; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.30f, true);
  }
  CHECK(!m.violated);
  CHECK_EQ(m.outliers, 1);

  /* A fast but physical approach (1 m/s, 10 cm per step) is not an outlier. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 10; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 1.50f - 0.10f * (float)k, true);
  }
  CHECK_EQ(m.outliers, 0);
  CHECK(!m.violated);

  /* Not judged: flagged in the window, but neither counted nor latched... */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, false);
  }
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, false);
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, false);
  CHECK_EQ(m.outliers, 0);
  CHECK(!m.violated);
  /* ... and a window that is mostly outliers when judging begins latches at once. */
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, true);
  CHECK(m.violated);

  /* After a gap the core empties its window; so does the monitor, and the
   * first reading after it has nothing to be compared with. */
  insp_init(&d, &p, t);
  ahoverAccuracyReset(&m);
  for (int k = 0; k < 5; k++) {
    t += 0.1f;
    accStep(&d, &m, t, 0.50f, true);
  }
  for (int k = 0; k < 4; k++) {
    t += 0.1f;
    accStep(&d, &m, t, INSP_RANGE_INVALID_M, true);  /* no target: margin invalid */
  }
  CHECK_EQ(m.n, 0);
  CHECK(!d.wall.valid);
  t += 0.1f;
  accStep(&d, &m, t, 1.10f, true);
  CHECK_EQ(m.outliers, 0);
  CHECK(!m.violated);

  /* Latency. */
  ahoverLatencyMon_t lat;
  ahoverLatencyReset(&lat);
  uint32_t pub[AHOVER_CH_COUNT] = { 970, 985 };
  ahoverLatencyStep(&lat, 1000, pub, 1002, true);
  CHECK_EQ(lat.pipeMs, 2);
  CHECK_EQ(lat.e2eMs[AHOVER_CH_WALL], 32);
  CHECK_EQ(lat.e2eMs[AHOVER_CH_FLOOR], 17);
  CHECK(!lat.violated[AHOVER_CH_WALL] && !lat.violated[AHOVER_CH_FLOOR]);
  /* GL1 at its bound holds; above it, both channels latch. */
  pub[0] = 1070;
  pub[1] = 1085;
  ahoverLatencyStep(&lat, 1100, pub, 1100 + AHOVER_LAT_PIPE_MAX_MS, true);
  CHECK(!lat.violated[AHOVER_CH_WALL]);
  ahoverLatencyReset(&lat);
  ahoverLatencyStep(&lat, 1100, pub, 1100 + AHOVER_LAT_PIPE_MAX_MS + 1, true);
  CHECK(lat.violated[AHOVER_CH_WALL] && lat.violated[AHOVER_CH_FLOOR]);
  CHECK_EQ(lat.pipeMaxMs, AHOVER_LAT_PIPE_MAX_MS + 1);
  /* GL2 on a new reading only: a wall reading 160 ms old at the decision
   * latches the wall; held (not new), the same age does not. */
  ahoverLatencyReset(&lat);
  pub[0] = 840;
  pub[1] = 990;
  ahoverLatencyStep(&lat, 1000, pub, 1000, true);
  CHECK(lat.violated[AHOVER_CH_WALL] && !lat.violated[AHOVER_CH_FLOOR]);
  CHECK_EQ(lat.e2eMaxMs[AHOVER_CH_WALL], 160);
  ahoverLatencyReset(&lat);
  pub[0] = 940;
  ahoverLatencyStep(&lat, 1000, pub, 1000, true);   /* new, 60 ms */
  ahoverLatencyStep(&lat, 1100, pub, 1100, true);   /* held: 160 ms old, the core's freshness rule (AL2) */
  CHECK(!lat.violated[AHOVER_CH_WALL]);
  CHECK_EQ(lat.e2eMs[AHOVER_CH_WALL], 0);
  CHECK_EQ(lat.e2eMaxMs[AHOVER_CH_WALL], 60);
  /* Never published: nothing to time. */
  ahoverLatencyReset(&lat);
  pub[0] = 0;
  ahoverLatencyStep(&lat, 1000, pub, 1000, true);
  CHECK_EQ(lat.e2eMs[AHOVER_CH_WALL], 0);
  /* Not judged: measured, not latched, not in the maxima. */
  ahoverLatencyReset(&lat);
  ahoverLatencyStep(&lat, 1000, pub, 1200, false);
  CHECK_EQ(lat.pipeMs, 200);
  CHECK(!lat.violated[AHOVER_CH_WALL] && lat.pipeMaxMs == 0);
  /* A snapshot taken after the clock was read is no delay (and no wrap). */
  ahoverLatencyStep(&lat, 1010, pub, 1000, true);
  CHECK_EQ(lat.pipeMs, 0);
  CHECK(!lat.violated[AHOVER_CH_WALL]);
  ahoverLatencyStep(&lat, 0xFFFFFFF0u, pub, 0x00000010u, true);   /* across the tick wrap: 32 ms */
  CHECK_EQ(lat.pipeMs, 32);

  /* Bits, verdict inputs. */
  ahoverContracts_t c;
  ahoverContractsReset(&c);
  CHECK(!ahoverContractsViolated(&c) && ahoverContractsOutliers(&c) == 0);
  c.acc[AHOVER_CH_FLOOR].violated = true;
  c.acc[AHOVER_CH_WALL].outliers = 2;
  c.lat.violated[AHOVER_CH_WALL] = true;
  CHECK_EQ(ahoverContractsBits(&c, AHOVER_CH_WALL), AHOVER_MONBIT_LATENCY);
  CHECK_EQ(ahoverContractsBits(&c, AHOVER_CH_FLOOR), AHOVER_MONBIT_ACCURACY);
  CHECK(ahoverContractsViolated(&c) && ahoverContractsOutliers(&c) == 2);
  /* The platform's bits do not collide with the core's. */
  CHECK_EQ((AHOVER_MONBIT_ACCURACY | AHOVER_MONBIT_LATENCY) &
           (AHOVER_MONBIT_G5_MASK | AHOVER_MONBIT_CLEARANCE), 0);
}

/* ------------------------------------------------------------------------ */
/* Supervisory submode (ahover_contracts.h)                                  */
/* ------------------------------------------------------------------------ */

/* A step in GOVERNED with every contract far from its bound. */
typedef struct {
  ahoverContracts_t c;
  insp_drone_t d;
  insp_hal_in_t in;
  insp_hal_out_t out;
} supRig_t;

static supRig_t supRig(void) {
  supRig_t g;
  memset(&g, 0, sizeof(g));
  const insp_params_t p = insp_default_params();
  insp_init(&g.d, &p, 0.0f);
  ahoverContractsReset(&g.c);
  g.d.mode = INSP_MODE_GOVERNED;
  g.d.wall.margin = g.d.floor.margin = 0.5f;
  g.d.wall.valid = g.d.floor.valid = true;
  g.in.t = 10.0f;
  g.d.est_wall.last_valid_stamp = 9.94f;
  g.d.est_floor.last_valid_stamp = 9.99f;
  g.in.wall_range_m = g.in.floor_range_m = 0.5f;
  g.in.vbat = 4.0f;
  g.in.flow_squal = 110.0f;
  return g;
}

static void supStep(supRig_t* g) { ahoverSupervisorStep(&g->c, &g->d, &g->in, &g->out); }

/* One change to the calm step: exactly @p bits are near, and any of them
 * enters SUPERVISORY in that same step. */
#define NEAR_CHECK(change, bits)                                             \
  do {                                                                       \
    supRig_t g = supRig();                                                   \
    change;                                                                  \
    supStep(&g);                                                             \
    CHECK_EQ(g.c.sup.near, (bits));                                          \
    CHECK_EQ(g.c.sup.active, (bits) != 0);                                   \
    CHECK_EQ(ahoverSupervisorBits(&g.c.sup), (bits) ? ((bits) | AHOVER_SUP_ACTIVE) : 0); \
  } while (0)

static void testSupervisor(void) {
  printf("supervisory submode: thresholds, entry, recovery\n");
  CHECK(AHOVER_SUP_COUNT < 15);                               /* clear of AHOVER_SUP_ACTIVE */
  CHECK_EQ(AHOVER_SUP_CLEAR_STEPS, 20);
  NEAR_CHECK((void)0, 0);

  /* Each threshold, from both sides, at the core's default bounds. Every
   * "near" value is still inside the contract's own bound. */
  /* minimum bounds, 1.20 x: d_min 0.20 m, q_min 30 */
  NEAR_CHECK(g.d.wall.margin = 0.241f, 0);
  NEAR_CHECK(g.d.wall.margin = 0.239f, AHOVER_SUP_BIT(G9_WALL));
  NEAR_CHECK(g.d.floor.margin = 0.241f, 0);
  NEAR_CHECK(g.d.floor.margin = 0.239f, AHOVER_SUP_BIT(G9_FLOOR));
  NEAR_CHECK(g.in.flow_squal = 37.0f, 0);
  NEAR_CHECK(g.in.flow_squal = 35.0f, AHOVER_SUP_BIT(A6_FLOW));
  /* maximum bounds, 0.80 x: tilt 0.61 rad, yaw 0.35 rad, range 1.9 / 2.5 m, age 0.2 s */
  const uint16_t both = AHOVER_SUP_BIT(A1_WALL) | AHOVER_SUP_BIT(A2_FLOOR);
  NEAR_CHECK(g.in.roll = -0.487f, 0);
  NEAR_CHECK(g.in.roll = -0.489f, both);
  NEAR_CHECK(g.in.pitch = 0.487f, 0);
  NEAR_CHECK(g.in.pitch = 0.489f, both);
  NEAR_CHECK(g.in.yaw = -0.279f, 0);
  NEAR_CHECK(g.in.yaw = -0.281f, AHOVER_SUP_BIT(A1_WALL));    /* the floor beam does not care */
  NEAR_CHECK(g.in.wall_range_m = 1.519f, 0);
  NEAR_CHECK(g.in.wall_range_m = 1.521f, AHOVER_SUP_BIT(A1_WALL));
  NEAR_CHECK(g.in.floor_range_m = 1.999f, 0);
  NEAR_CHECK(g.in.floor_range_m = 2.001f, AHOVER_SUP_BIT(A2_FLOOR));
  NEAR_CHECK(g.d.est_wall.last_valid_stamp = 9.841f, 0);
  NEAR_CHECK(g.d.est_wall.last_valid_stamp = 9.839f, AHOVER_SUP_BIT(A1_WALL));
  NEAR_CHECK(g.d.est_floor.last_valid_stamp = 9.841f, 0);
  NEAR_CHECK(g.d.est_floor.last_valid_stamp = 9.839f, AHOVER_SUP_BIT(A2_FLOOR));
  /* G6, 0.80 x 0.15 m/s, against the command, not against zero */
  NEAR_CHECK((g.out.vy = 0.3f, g.in.vy_est = 0.181f), 0);
  NEAR_CHECK((g.out.vy = 0.3f, g.in.vy_est = 0.179f), AHOVER_SUP_BIT(G6_WALL));
  NEAR_CHECK((g.out.vz = -0.2f, g.in.vz_est = -0.319f), 0);
  NEAR_CHECK((g.out.vz = -0.2f, g.in.vz_est = -0.321f), AHOVER_SUP_BIT(G6_FLOOR));
  /* latency, 0.80 x 50 ms and 150 ms */
  NEAR_CHECK(g.c.lat.pipeMs = 40, 0);
  NEAR_CHECK(g.c.lat.pipeMs = 41, AHOVER_SUP_BIT(GL1));
  NEAR_CHECK(g.c.lat.e2eMs[AHOVER_CH_WALL] = 120, 0);
  NEAR_CHECK(g.c.lat.e2eMs[AHOVER_CH_WALL] = 121, AHOVER_SUP_BIT(GL2));
  NEAR_CHECK(g.c.lat.e2eMs[AHOVER_CH_FLOOR] = 121, AHOVER_SUP_BIT(GL2));
  /* accuracy: taken from the accuracy monitor */
  NEAR_CHECK(g.c.acc[AHOVER_CH_WALL].near = true, AHOVER_SUP_BIT(G1C_WALL));
  NEAR_CHECK(g.c.acc[AHOVER_CH_FLOOR].near = true, AHOVER_SUP_BIT(G2C_FLOOR));
  /* several at once, and the thresholds follow the parameters of the flight */
  NEAR_CHECK((g.in.flow_squal = 33.0f, g.d.wall.margin = 0.23f), AHOVER_SUP_BIT(A6_FLOW) | AHOVER_SUP_BIT(G9_WALL));
  NEAR_CHECK((g.d.p.q_min = 50.0f, g.in.flow_squal = 61.0f), 0);
  NEAR_CHECK((g.d.p.q_min = 50.0f, g.in.flow_squal = 59.0f), AHOVER_SUP_BIT(A6_FLOW));
  /* a value that is not a number counts as near */
  NEAR_CHECK(g.in.flow_squal = NAN, AHOVER_SUP_BIT(A6_FLOW));

  /* Not supervised: validity and "no target" (discrete), the governor at its
   * cap (G5: where it always is), and A9 (over before GOVERNED). */
  NEAR_CHECK((g.d.wall.valid = false, g.d.wall.margin = 0.1f), 0);
  NEAR_CHECK(g.in.wall_range_m = INSP_RANGE_INVALID_M, 0);
  NEAR_CHECK((g.d.wall_gov.cmd = 0.3f, g.out.vy = 0.3f, g.in.vy_est = 0.3f), 0);
  NEAR_CHECK(g.d.a9_ok = false, 0);
  /* Nor the battery, at any voltage: just above v_min it is still NORMAL. */
  NEAR_CHECK(g.in.vbat = 3.50f, 0);
  NEAR_CHECK(g.in.vbat = 3.21f, 0);

  /* Recovery: exactly 20 consecutive clear steps. */
  supRig_t g = supRig();
  g.in.flow_squal = 33.0f;
  supStep(&g);
  CHECK(g.c.sup.active && g.c.sup.entries == 1);
  g.in.flow_squal = 110.0f;
  for (int k = 1; k <= 19; k++) {
    supStep(&g);
    CHECK(g.c.sup.active);
  }
  supStep(&g);
  CHECK(!g.c.sup.active);                                     /* the 20th */
  /* One near step after 19 clear ones: the count starts over. */
  g.in.flow_squal = 33.0f;
  supStep(&g);
  g.in.flow_squal = 110.0f;
  for (int k = 0; k < 19; k++) { supStep(&g); }
  g.in.yaw = 0.30f;                                           /* another contract counts as well */
  supStep(&g);
  g.in.yaw = 0.0f;
  for (int k = 0; k < 19; k++) { supStep(&g); }
  CHECK(g.c.sup.active);
  CHECK_EQ(g.c.sup.entries, 2);                               /* still the same stay */
  /* A step whose margin is invalid cannot be judged: not a clear one. */
  g.d.wall.valid = false;
  supStep(&g);
  g.d.wall.valid = true;
  for (int k = 0; k < 19; k++) { supStep(&g); }
  CHECK(g.c.sup.active);
  supStep(&g);
  CHECK(!g.c.sup.active);

  /* RETREAT is watched as well; the other modes enter nothing and, if
   * SUPERVISORY was on, keep it without counting. */
  g = supRig();
  g.d.mode = INSP_MODE_RETREAT;
  g.d.wall.margin = 0.22f;
  supStep(&g);
  CHECK(g.c.sup.active && g.c.sup.near == AHOVER_SUP_BIT(G9_WALL));
  static const insp_mode_t others[] = { INSP_MODE_TAKEOFF, INSP_MODE_HOVER, INSP_MODE_DONE, INSP_MODE_LAND,
                                        INSP_MODE_REFUSED };
  for (unsigned i = 0; i < sizeof(others) / sizeof(others[0]); i++) {
    g.d.mode = others[i];
    for (int k = 0; k < 30; k++) { supStep(&g); }
    CHECK(g.c.sup.active && g.c.sup.near == 0 && g.c.sup.clearSteps == 0);
    supRig_t fresh = supRig();
    fresh.d.mode = others[i];
    fresh.in.flow_squal = 20.0f;
    supStep(&fresh);
    CHECK_EQ(ahoverSupervisorBits(&fresh.c.sup), 0);
  }

  /* The accuracy monitor's side: a reading between 0.80 rho and rho is near
   * and not an outlier; a worse one is both; a closer one neither. */
  insp_params_t p = insp_default_params();
  p.takeoff_height = 1.0e6f;
  for (int kind = 0; kind < 3; kind++) {
    insp_drone_t d;
    ahoverAccuracyMon_t m;
    float t = 0.0f;
    insp_init(&d, &p, t);
    ahoverAccuracyReset(&m);
    for (int k = 0; k < 6; k++) {
      t += 0.1f;
      accStep(&d, &m, t, 1.30f, true);
      CHECK(!m.near);
    }
    t += 0.1f;
    const float dtS = (t - 0.03f) - m.stamp[1];               /* to the window's median (equal values: slot 1) */
    float x = 1.30f;                                          /* the largest reading that still agrees */
    while (ahoverAccuracyAgree(x + 0.001f, 1.30f, dtS)) { x += 0.001f; }
    accStep(&d, &m, t, (kind == 0) ? x - 0.060f : (kind == 1) ? x - 0.005f : x + 0.010f, true);
    CHECK_EQ(m.near, kind != 0);
    CHECK_EQ(m.outliers, kind == 2);
    CHECK(!m.violated);
    t += 0.1f;
    accStep(&d, &m, t, 1.30f, true);
    CHECK(!m.near);                                           /* of this step's reading only */
  }
}

/* ------------------------------------------------------------------------ */
/* Bluetooth start command: the decision (ahover_start.h)                    */
/* ------------------------------------------------------------------------ */

static ahoverStartRequest_t startReq(uint8_t token, uint8_t nonce, uint32_t postedMs) {
  const ahoverStartRequest_t r = { .token = token, .nonce = nonce, .postedMs = postedMs };
  return r;
}

static uint8_t decideResult(ahoverStarter_t* s, const ahoverStartRequest_t* q, uint8_t state, uint32_t failed,
                            uint32_t nowMs) {
  ahoverStartReply_t r;
  (void)ahoverStarterDecide(s, q, state, failed, nowMs, &r);
  return r.result;
}

static void testStart(void) {
  printf("start command decision\n");
  ahoverStarter_t s;
  ahoverStartReply_t r;
  ahoverStarterInit(&s, 0);
  CHECK_EQ(s.token, 1);                                      /* never 0 */
  ahoverStarterInit(&s, 200);
  CHECK_EQ(s.token, 200);

  /* IDLE, current token, every check passing: accepted, and the token is used up. */
  ahoverStartRequest_t q = startReq(200, 1, 1000);
  CHECK(ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 1100, &r));   /* true: start now */
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  CHECK_EQ(r.nonce, 1);
  CHECK_EQ(r.state, AHOVER_STATE_IDLE);
  CHECK(s.token != 200 && r.token == s.token);

  /* The same request again (the client repeats until it gets an answer): the
   * same answer, but it starts nothing, in any state, and the token is kept. */
  const uint8_t afterAccept = s.token;
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_PREFLIGHT, 0, 1300, &r));
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 1350, &r));   /* e.g. after an aborted start */
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);
  CHECK_EQ(s.token, afterAccept);

  /* A new press with the used token: stale. */
  q = startReq(200, 2, 1400);
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 1400, &r));
  CHECK_EQ(r.result, AHOVER_START_TOKEN);
  CHECK_EQ(s.token, afterAccept);

  /* Not in IDLE: refused whatever the token, in every other state. */
  const uint8_t others[] = { AHOVER_STATE_INIT, AHOVER_STATE_PREFLIGHT, AHOVER_STATE_FLIGHT,
                             AHOVER_STATE_TOUCHDOWN, AHOVER_STATE_DONE, AHOVER_STATE_FAULT };
  for (uint8_t i = 0; i < sizeof(others); i++) {
    q = startReq(s.token, (uint8_t)(10 + i), 2000);
    CHECK(!ahoverStarterDecide(&s, &q, others[i], 0, 2000, &r));
    CHECK_EQ(r.result, AHOVER_START_STATE);
    CHECK_EQ(r.state, others[i]);
    CHECK_EQ(s.token, afterAccept);
  }

  /* IDLE with a failing check: refused, the failing checks reported, the token kept. */
  q = startReq(s.token, 20, 3000);
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, AHOVER_PF_USB | AHOVER_PF_LEVEL, 3050, &r));
  CHECK_EQ(r.result, AHOVER_START_CHECKS);
  CHECK_EQ(r.failed, AHOVER_PF_USB | AHOVER_PF_LEVEL);
  CHECK_EQ(s.token, afterAccept);
  /* ... a repeat of that press stays refused even once the checks pass ... */
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 3100, &r));
  CHECK_EQ(r.result, AHOVER_START_CHECKS);
  /* ... a new press is decided afresh. */
  q = startReq(s.token, 21, 3200);
  CHECK(ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 3200, &r));
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);

  /* A new IDLE period (back from a mission, or an aborted start): new token;
   * a press made with the old one is refused. */
  const uint8_t before = s.token;
  ahoverStarterNewToken(&s);
  CHECK(s.token != before && s.token != 0);
  q = startReq(before, 30, 4000);
  CHECK_EQ(decideResult(&s, &q, AHOVER_STATE_IDLE, 0, 4000), AHOVER_START_TOKEN);

  /* Too old by the time the flight task got to it: refused, never acted on late. */
  q = startReq(s.token, 31, 5000);
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 5000 + AHOVER_START_MAX_AGE_MS + 1, &r));
  CHECK_EQ(r.result, AHOVER_START_EXPIRED);
  q = startReq(s.token, 32, 5000);
  CHECK_EQ(decideResult(&s, &q, AHOVER_STATE_IDLE, 0, 5000 + AHOVER_START_MAX_AGE_MS), AHOVER_START_ACCEPTED);
  /* A request stamped after the decision time is not "old". */
  q = startReq(s.token, 33, 6010);
  CHECK_EQ(decideResult(&s, &q, AHOVER_STATE_IDLE, 0, 6000), AHOVER_START_ACCEPTED);

  /* The token wraps around without ever being 0. */
  ahoverStarterInit(&s, 255);
  ahoverStarterNewToken(&s);
  CHECK_EQ(s.token, 1);

  /* Repeats are recognised among the last few decisions, not just the last one. */
  ahoverStarterInit(&s, 50);
  q = startReq(50, 1, 0);
  CHECK_EQ(decideResult(&s, &q, AHOVER_STATE_IDLE, 0, 0), AHOVER_START_ACCEPTED);
  for (uint8_t k = 2; k < 2 + AHOVER_START_HISTORY - 1; k++) {
    const ahoverStartRequest_t other = startReq(s.token, k, 0);
    (void)decideResult(&s, &other, AHOVER_STATE_PREFLIGHT, 0, 0);
  }
  CHECK(!ahoverStarterDecide(&s, &q, AHOVER_STATE_IDLE, 0, 0, &r));
  CHECK_EQ(r.result, AHOVER_START_ACCEPTED);

  CHECK(strstr(ahoverStartResultName(AHOVER_START_ACCEPTED), "accepted") != NULL);
  CHECK(strcmp(ahoverStartResultName(99), "?") == 0);
  CHECK(AHOVER_START_REPLY_WAIT_MS > AHOVER_START_MAX_AGE_MS);  /* the link always waits for a final answer */
}

int main(void) {
  testTrigger();
  testProto();
  testPreflight();
  testMonitor();
  testFailsafe();
  testClearance();
  testRangeStats();
  testConvergence();
  testRing();
  testContracts();
  testSupervisor();
  testStart();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
