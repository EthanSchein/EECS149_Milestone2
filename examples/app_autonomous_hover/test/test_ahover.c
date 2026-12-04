/**
 * test_ahover.c - Host unit tests for the pure modules of the autonomous hover
 * app (start gesture, safety checks, convergence, ring log).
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
#include "ahover_proto.h"
#include "ahover_rangestats.h"
#include "ahover_ringlog.h"
#include "ahover_safety.h"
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
  return sys;
}

/* ------------------------------------------------------------------------ */
/* Start gesture                                                             */
/* ------------------------------------------------------------------------ */

/* Feed one classification every 50 ms (the flight loop rate) for durMs. */
static ahoverTrigPhase_t feed(ahoverTrigger_t* t, const ahoverTrigConfig_t* cfg, uint32_t* now,
                              ahoverUpClass_t up, uint32_t durMs) {
  ahoverTrigPhase_t p = t->phase;
  for (uint32_t elapsed = 0; elapsed < durMs; elapsed += 50) {
    *now += 50;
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
  ahoverPlan_t plan;
  ahoverPlanMake(&plan, 0.3f, 10.0f, 0.25f, 0.2f);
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

static ahoverReason_t monitorFor(ahoverMonitor_t* m, uint32_t* now, ahoverFlightPhase_t phase,
                                 ahoverSnapshot_t s, const ahoverPlan_t* plan,
                                 const ahoverLimits_t* lim, uint32_t durMs);

static void testClearance(void) {
  printf("horizontal clearance\n");
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverPlan_t plan;
  ahoverPlanMake(&plan, 0.3f, 10.0f, 0.25f, 0.2f);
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
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, h, &plan, &adv, 500), AHOVER_REASON_NONE);
  CHECK(m.horizontalAdvisoryTripped);
  h.roll = 30.0f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, h, &plan, &adv, 500), AHOVER_REASON_TILT_EXCESSIVE);
  ahoverMonitorReset(&m);
  h.roll = 0.0f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, h, &plan, &lim, 500), AHOVER_REASON_OBSTACLE_HORIZONTAL);
  CHECK(!m.horizontalAdvisoryTripped);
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
/* In-flight monitor                                                         */
/* ------------------------------------------------------------------------ */

/* Run the monitor every 50 ms for durMs with the same snapshot (refreshed
 * timestamp). Returns the first non-NONE verdict, or NONE. */
/* Each call is one new sensor sample (fresh seq). Valid ranges get +-1 mm of
 * noise like real ToF sensors, unless noise is disabled (frozen sensor). */
static uint32_t testSeq = 100;

static ahoverReason_t monitorForNoise(ahoverMonitor_t* m, uint32_t* now, ahoverFlightPhase_t phase,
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
    const ahoverReason_t r = ahoverMonitorUpdate(m, *now, phase, &s, plan, lim, 0.0f, 0.0f);
    if (r != AHOVER_REASON_NONE) {
      return r;
    }
  }
  return AHOVER_REASON_NONE;
}

static ahoverReason_t monitorFor(ahoverMonitor_t* m, uint32_t* now, ahoverFlightPhase_t phase,
                                 ahoverSnapshot_t s, const ahoverPlan_t* plan,
                                 const ahoverLimits_t* lim, uint32_t durMs) {
  return monitorForNoise(m, now, phase, s, plan, lim, durMs, true);
}

static void testMonitor(void) {
  printf("in-flight monitor\n");
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverPlan_t plan;
  ahoverPlanMake(&plan, 0.3f, 10.0f, 0.25f, 0.2f);
  ahoverMonitor_t m;
  uint32_t now = 10000;

  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, hoverSnapshot(now, 0.3f), &plan, &lim, 3000), AHOVER_REASON_NONE);

  /* On the floor during takeoff: altitude band not enforced, side sensors
   * near the floor ignored. */
  ahoverMonitorReset(&m);
  ahoverSnapshot_t s = groundSnapshot(now);
  setRange(&s, AHOVER_RANGE_LEFT, 150);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_TAKEOFF, s, &plan, &lim, 2000), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 2000), AHOVER_REASON_ALTITUDE_DEVIATION);

  /* Tilt must persist 300 ms. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.roll = 25.0f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 250), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 100), AHOVER_REASON_TILT_EXCESSIVE);

  /* A short spike resets the timer. */
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 200), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, hoverSnapshot(now, 0.3f), &plan, &lim, 100), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 200), AHOVER_REASON_NONE);

  /* Operator hand above the drone. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_UP, 120);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 300), AHOVER_REASON_OBSTACLE_UP);

  /* Wall on the right while hovering. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_RIGHT, 250);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 300), AHOVER_REASON_OBSTACLE_HORIZONTAL);

  /* Drift outside the geofence. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.x = 0.4f;
  s.y = 0.4f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 500), AHOVER_REASON_GEOFENCE);

  /* Climbing through the ceiling. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.7f);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_TAKEOFF, s, &plan, &lim, 300), AHOVER_REASON_ALTITUDE_CEILING);

  /* Estimate and ToF disagree. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_DOWN, 900);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 1200), AHOVER_REASON_RANGE_MISMATCH);

  /* Downward range lost. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  setRange(&s, AHOVER_RANGE_DOWN, AHOVER_RANGE_NO_TARGET_MM);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 700), AHOVER_REASON_DOWN_RANGE_INVALID);

  /* Battery sag under load. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.vbat = 3.1f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 900), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 200), AHOVER_REASON_BATTERY_LOW);

  /* Poor flow texture, only when enabled. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.flowSqual = 2;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 2200), AHOVER_REASON_FLOW_QUALITY_LOW);
  ahoverMonitorReset(&m);
  lim.flowSqualMin = 0;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 3000), AHOVER_REASON_NONE);
  ahoverLimitsDefault(&lim);

  /* Stale data trips immediately, and outranks everything else. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.roll = 40.0f;
  now += 50;
  s.timeMs = now - 800;
  s.seq = ++testSeq;
  CHECK_EQ(ahoverMonitorUpdate(&m, now, AHOVER_PHASE_HOVER, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_SENSOR_STALE);

  /* Non-finite estimate. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.z = NAN;
  s.estimateFinite = false;
  now += 50;
  s.timeMs = now;
  s.seq = ++testSeq;
  CHECK_EQ(ahoverMonitorUpdate(&m, now, AHOVER_PHASE_HOVER, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_ESTIMATE_INVALID);

  /* Estimator reset mid-flight: variance back to 1.0 and position snaps to 0. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.5f);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 500), AHOVER_REASON_NONE);
  s.z = 0.0f;
  s.varZ = 1.0f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 100), AHOVER_REASON_ESTIMATE_JUMP);

  /* Variance alone (no jump) must persist 200 ms. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  s.varZ = 0.05f;
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 150), AHOVER_REASON_NONE);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 100), AHOVER_REASON_ESTIMATOR_VARIANCE);
  s.varZ = NAN;
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorFor(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 300), AHOVER_REASON_ESTIMATOR_VARIANCE);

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
    CHECK_EQ(ahoverMonitorUpdate(&m, now, AHOVER_PHASE_HOVER, &s, &plan, &lim, 0.0f, 0.0f), AHOVER_REASON_NONE);
  }

  /* Frozen Multi-ranger / ToF (driver task hung): identical values for > 1.5 s. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  CHECK_EQ(monitorForNoise(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 1400, false), AHOVER_REASON_NONE);
  CHECK_EQ(monitorForNoise(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 300, false), AHOVER_REASON_SENSOR_FROZEN);

  /* ... but "no target" everywhere (open space) never counts as frozen. */
  ahoverMonitorReset(&m);
  s = hoverSnapshot(now, 0.3f);
  for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_UP; i++) {
    setRange(&s, i, AHOVER_RANGE_NO_TARGET_MM);
  }
  CHECK_EQ(monitorForNoise(&m, &now, AHOVER_PHASE_HOVER, s, &plan, &lim, 3000, true), AHOVER_REASON_NONE);

  /* Frozen sensors are not checked on the floor (takeoff). */
  ahoverMonitorReset(&m);
  CHECK_EQ(monitorForNoise(&m, &now, AHOVER_PHASE_TAKEOFF, groundSnapshot(now), &plan, &lim, 3000, false), AHOVER_REASON_NONE);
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

  ahoverPlan_t p;
  ahoverPlanMake(&p, 5.0f, 100.0f, 0.0f, NAN);
  CHECK(p.heightM == AHOVER_HEIGHT_MAX_M);
  CHECK(p.hoverS == AHOVER_HOVER_MAX_S);
  CHECK(p.ascentMps == AHOVER_RATE_MIN_MPS);
  CHECK(p.descentMps == AHOVER_DEFAULT_DESCENT_MPS);
  ahoverPlanMake(&p, NAN, 10.0f, 0.25f, 0.2f);
  CHECK(p.heightM == AHOVER_DEFAULT_HEIGHT_M);

  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  ahoverLimitsApplyParams(&lim, 9.0f, NAN, 0.0f, 0.5f, 0, 5.0f);
  CHECK(lim.vbatTakeoffMin == 4.20f);
  CHECK(lim.vbatLandMin == AHOVER_VBAT_LAND_V);
  CHECK(lim.clearHorizM == 0.10f);
  CHECK(lim.flowSqualMin == 0);
  CHECK(lim.varZMax == 0.25f);   /* always below the post-reset 1.0 */

  CHECK(strcmp(ahoverStateName(AHOVER_STATE_HOVER), "HOVER") == 0);
  CHECK(strcmp(ahoverReasonName(AHOVER_REASON_GEOFENCE), "drifted outside geofence") == 0);
  CHECK(strcmp(ahoverReasonName(200), "?") == 0);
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
  r.flowDx = (int16_t)(-(int)i);
  r.flowDy = (int16_t)i;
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
                           .finalReason = AHOVER_REASON_HOVER_COMPLETE, .sampleHz = 10,
                           .sessionStartMs = 99000 };

  CHECK_EQ(r.capacity, CAP);
  CHECK_EQ(ahoverRingImageSize(&r), 32 + CAP * 44);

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
  uint8_t image[32 + CAP * 44];
  const uint32_t size = ahoverRingImageSize(&r);
  for (uint32_t addr = 0; addr < size; addr += 23) {
    const uint32_t len = (size - addr < 23) ? size - addr : 23;
    CHECK(ahoverRingReadImage(&r, &meta, addr, len, &image[addr]));
  }
  CHECK(!ahoverRingReadImage(&r, &meta, size - 10, 11, image));
  CHECK(!ahoverRingReadImage(&r, &meta, size + 1, 0, image));
  CHECK(ahoverRingReadImage(&r, &meta, size, 0, image));

  ahoverLogHeader_t h;
  memcpy(&h, image, sizeof(h));
  CHECK_EQ(h.magic, AHOVER_LOG_MAGIC);
  CHECK_EQ(h.recordSize, 44);
  CHECK_EQ(h.capacity, CAP);
  CHECK_EQ(h.count, CAP);
  CHECK_EQ(h.oldestIndex, 30 % CAP);
  CHECK_EQ(h.totalWritten, 30);
  CHECK_EQ(h.finalReason, AHOVER_REASON_HOVER_COMPLETE);

  for (uint32_t k = 0; k < CAP; k++) {
    const uint32_t slotIdx = (h.oldestIndex + k) % CAP;
    ahoverRecord_t rec;
    memcpy(&rec, &image[32 + slotIdx * 44], sizeof(rec));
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
    .state = AHOVER_STATE_HOVER, .reason = AHOVER_REASON_NONE, .pfPhase = 3, .trigger = 0,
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
}

int main(void) {
  testTrigger();
  testProto();
  testPreflight();
  testMonitor();
  testClearance();
  testRangeStats();
  testConvergence();
  testRing();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
