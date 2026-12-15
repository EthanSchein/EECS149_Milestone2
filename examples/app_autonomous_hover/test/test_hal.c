/**
 * test_hal.c - Host tests of the hardware adapter (ahover_hal.c) and of whole
 * flights.
 *
 * The flights use the real core (src/inspection/) and the real flight cycle
 * (ahoverHalFlightCycle: envelope check, core step, contract responses,
 * output), exactly as the firmware calls them. Only the drone is replaced, by
 * a small kinematic model that produces the same sensor snapshots the
 * firmware would: millimetre ranges with the drivers' publish times and
 * rates, a state estimate in degrees and the world frame, a battery voltage.
 *
 * The model is deliberately crude (velocity follows the setpoint with a
 * first-order lag). It is here to check the wiring, the units, the timing and
 * every response path, not flight dynamics: that is what the Webots
 * simulation is for.
 *
 * Build and run on the Mac:  make -C test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ahover_config.h"
#include "ahover_hal.h"
#include "ahover_safety.h"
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

#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

#define DEG (3.14159265f / 180.0f)
#define NEVER 0xFFFFFFFFu

/* ------------------------------------------------------------------------ */
/* Parameters                                                                */
/* ------------------------------------------------------------------------ */

static void testParams(void) {
  printf("adapter: parameters\n");
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  insp_params_t p;
  ahoverPlan_t plan;

  /* With the simulation's mission values the result is the simulation's
   * parameter set, field for field, except the measured sensor error
   * (AHOVER_EPS_*, AHOVER_LAND_WALL_JUMP_M): nothing else changes by itself. */
  u.cruise = 0.5f;
  u.endX = 9.0f;
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  const insp_params_t sim = insp_default_params();
  insp_params_t simMeasured = sim;
  simMeasured.wall.eps = AHOVER_EPS_WALL_M;
  simMeasured.floor.eps = AHOVER_EPS_FLOOR_M;
  simMeasured.land_wall_jump = AHOVER_LAND_WALL_JUMP_M;
  CHECK(memcmp(&p, &simMeasured, sizeof(p)) == 0);

  /* The platform's own defaults only make the mission smaller. */
  ahoverHalParamsDefault(&u);
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  CHECK(p.cruise_speed == AHOVER_DEFAULT_CRUISE_MPS && p.end_x == AHOVER_DEFAULT_END_X_M);
  CHECK(p.wall.d_min == sim.wall.d_min && p.wall.buffer == sim.wall.buffer && p.floor.max_rate == sim.floor.max_rate);
  CHECK(p.retreat_exit_margin == sim.retreat_exit_margin && p.T == sim.T);
  CHECK(plan.heightM == sim.takeoff_height && plan.ascentMps == sim.takeoff_rate && plan.descentMps == sim.land_rate);
  CHECK(plan.missionS == AHOVER_DEFAULT_MISSION_S && plan.doneHoldS == AHOVER_DEFAULT_DONE_HOLD_S);
  CHECK(plan.cruiseMps == p.cruise_speed && plan.endXM == p.end_x);

  /* Clamping, and non-finite values fall back to the defaults. */
  ahoverHalParamsDefault(&u);
  u.cruise = 5.0f;
  u.tkoffH = NAN;
  u.wRate = -1.0f;
  u.vMin = 1.0f;
  u.missionS = 1000.0f;
  u.psiMaxDeg = 90.0f;
  ahoverHalBuildParams(&u, &p, &plan);
  CHECK(p.cruise_speed == AHOVER_CRUISE_MAX_MPS);
  CHECK(p.takeoff_height == sim.takeoff_height);
  CHECK(p.wall.max_rate == 0.05f && p.wall.max_retreat == 0.05f);   /* retreat follows the approach speed */
  CHECK(p.v_min == 3.0f);
  CHECK(plan.missionS == AHOVER_MISSION_MAX_S);
  CHECK(NEAR(p.psi_max, 45.0f * DEG, 1e-5f));

  /* Consistency: a takeoff height from which A9 can never hold. */
  ahoverHalParamsDefault(&u);
  u.tkoffH = 0.5f;                       /* floor D_FREE is 0.73 m */
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), AHOVER_CFG_A9_FLOOR);
  /* A9 on the wall needs 0.5 m, not D_FREE: a wide standoff whose D_FREE lies
   * beyond the trusted range (0.2 + 1.4 + 0.3 + 0.05 = 1.95 > 1.9 m) is fine,
   * as long as the standoff itself can be sensed. */
  CHECK(NEAR(p.a9_wall_min, 0.5f, 1e-6f) && p.a9_wall_min == sim.a9_wall_min);
  ahoverHalParamsDefault(&u);
  u.wBuf = 1.4f;
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  CHECK(insp_d_free(&p.wall) > p.wall.r_max_used);
  /* A standoff the wall sensor cannot see: 0.34 + 1.5 + eps + 0.05 > 1.9 m. */
  u.wDMin = 0.34f;
  u.wBuf = 1.5f;
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), AHOVER_CFG_A9_WALL);
  /* The A9 threshold inside the RETREAT margin: 0.5 m <= d_min + eps. */
  ahoverHalParamsDefault(&u);
  u.wDMin = 0.45f;
  CHECK(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_A9_WALL);
  /* The 10 % sensor contract is stricter than eps where RETREAT is decided by
   * default (0.25 m: 2.8 cm against 5 cm; floor 0.24 m: 2.7 cm against 4 cm),
   * but not for a floor d_min of 0.6 m (7.1 cm > 4 cm). */
  CHECK(p.wall.eps == AHOVER_EPS_WALL_M && p.floor.eps == AHOVER_EPS_FLOOR_M);
  ahoverHalParamsDefault(&u);
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_ACCURACY, 0);
  u.fDMin = 0.6f;
  CHECK(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_ACCURACY);
  /* A buffer the sensor error eats up. */
  ahoverHalParamsDefault(&u);
  u.fBuf = 0.05f;                        /* eps 0.04 */
  CHECK(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_BUFFER_FLOOR);

  /* A smaller standoff brings the RETREAT exit margin down with it, so that
   * RETREAT can still end (in RETREAT the channel that is fine only holds). */
  ahoverHalParamsDefault(&u);
  u.fDMin = 0.15f;
  u.fBuf = 0.20f;                        /* floor standoff 0.35 m */
  u.tkoffH = 0.6f;
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  CHECK(NEAR(p.retreat_exit_margin, 0.15f + 0.20f * 2.0f / 3.0f, 1e-5f));
  CHECK(p.retreat_exit_margin < p.floor.d_min + p.floor.buffer);
  CHECK(p.retreat_exit_margin > p.floor.d_min + p.floor.eps);
  CHECK(p.retreat_exit_margin > p.wall.d_min + p.wall.eps);
  /* There is one exit margin for both channels. Lower the floor standoff to
   * 0.30 m and it lands on the wall's RETREAT entry (0.25 m): RETREAT would
   * end the moment it began. Refused, not flown. */
  u.fBuf = 0.15f;
  /* (And 0.15 m is too small a buffer for the wind contract: 0.03 + 0.15.) */
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), AHOVER_CFG_RETREAT_EXIT | AHOVER_CFG_WIND);
  /* A wider one leaves the simulation's value alone. */
  ahoverHalParamsDefault(&u);
  u.wBuf = 0.8f;
  ahoverHalBuildParams(&u, &p, &plan);
  CHECK(p.retreat_exit_margin == sim.retreat_exit_margin);
  /* Very different d_min on the two channels: one exit margin cannot serve both. */
  ahoverHalParamsDefault(&u);
  u.wDMin = 0.6f;
  CHECK(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_RETREAT_EXIT);
}

/* ------------------------------------------------------------------------ */
/* Input, output, telemetry                                                  */
/* ------------------------------------------------------------------------ */

static ahoverSnapshot_t flyingSnapshot(uint32_t nowMs) {
  ahoverSnapshot_t s;
  memset(&s, 0, sizeof(s));
  s.timeMs = nowMs;
  s.seq = 7;
  s.rangeMm[AHOVER_RANGE_LEFT] = 912;
  s.rangeMm[AHOVER_RANGE_DOWN] = 503;
  s.rangeUpdateMs[AHOVER_RANGE_LEFT] = nowMs - 40;
  s.rangeUpdateMs[AHOVER_RANGE_DOWN] = nowMs - 5;
  s.rangeValid = (1u << AHOVER_RANGE_LEFT) | (1u << AHOVER_RANGE_DOWN);
  s.estimateFinite = true;
  s.vbat = 3.71f;
  s.flowSqual = 96;
  s.thrustCmd = 43210.4f;
  for (int i = 0; i < 4; i++) {
    s.motorPwm[i] = (uint16_t)(48000 + 500 * i);
  }
  s.thrustBits = AHOVER_THRUST_CMD_VALID | AHOVER_THRUST_PWM_VALID | AHOVER_THRUST_REQ_VALID |
                 (uint8_t)(1u << (AHOVER_THRUST_SAT_SHIFT + 2));
  return s;
}

static void testInputOutput(void) {
  printf("adapter: input, output, telemetry\n");
  insp_hal_in_t in;
  const uint32_t t0 = 4000000u;          /* over an hour after boot */
  const uint32_t now = t0 + 12300u;

  ahoverSnapshot_t s = flyingSnapshot(now);
  s.x = 1.75f;
  s.roll = 10.0f;
  s.pitch = -4.0f;
  s.yaw = 5.0f;
  s.vz = -0.12f;
  ahoverHalFillInput(&s, now, t0, 0.25f, &in);
  CHECK(NEAR(in.t, 12.3f, 1e-4f));
  CHECK(NEAR(in.wall_range_m, 0.912f, 1e-6f) && NEAR(in.floor_range_m, 0.503f, 1e-6f));
  CHECK(NEAR(in.t - in.wall_stamp, 0.040f, 1e-4f));     /* ages survive the time base */
  CHECK(NEAR(in.t - in.floor_stamp, 0.005f, 1e-4f));
  CHECK(NEAR(in.roll, 10.0f * DEG, 1e-6f) && NEAR(in.pitch, -4.0f * DEG, 1e-6f) && NEAR(in.yaw, 5.0f * DEG, 1e-6f));
  CHECK(NEAR(in.x, 1.5f, 1e-6f));                       /* distance flown since takeoff */
  CHECK(NEAR(in.vz_est, -0.12f, 1e-6f));
  CHECK(NEAR(in.vbat, 3.71f, 1e-6f) && in.flow_squal == 96.0f);

  /* World-frame velocity -> body y. Facing +y (yaw 90 deg), moving along
   * world +x is moving to the right: body y = -1. */
  s = flyingSnapshot(now);
  s.vx = 1.0f;
  s.yaw = 90.0f;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(NEAR(in.vy_est, -1.0f, 1e-5f));
  s.vx = 0.0f;
  s.vy = 0.4f;
  s.yaw = 0.0f;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(NEAR(in.vy_est, 0.4f, 1e-6f));

  /* "No target": 32767 from the driver, 32766 after its float round trip,
   * and the z-ranger's out-of-range values. */
  s = flyingSnapshot(now);
  s.rangeMm[AHOVER_RANGE_LEFT] = 32767;
  s.rangeMm[AHOVER_RANGE_DOWN] = 8190;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(in.wall_range_m == INSP_RANGE_INVALID_M && in.floor_range_m == INSP_RANGE_INVALID_M);
  s.rangeMm[AHOVER_RANGE_LEFT] = 32766;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(in.wall_range_m == INSP_RANGE_INVALID_M);

  /* A direction the driver never published is 0 mm in the firmware's table.
   * The floor channel accepts 0 m as a reading, so it must not get there. */
  s = flyingSnapshot(now);
  s.rangeMm[AHOVER_RANGE_DOWN] = 0;
  s.rangeUpdateMs[AHOVER_RANGE_DOWN] = 0;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(in.floor_range_m == INSP_RANGE_INVALID_M);
  CHECK(in.t - in.floor_stamp > 100.0f);
  {
    insp_params_t p = insp_default_params();
    insp_drone_t d;
    insp_hal_out_t out;
    insp_init(&d, &p, in.t);
    insp_step(&d, &in, &out);
    CHECK(!d.floor.valid);
    CHECK(d.wall.valid);
  }
  /* No snapshot at all yet. */
  s.seq = 0;
  ahoverHalFillInput(&s, now, t0, 0.0f, &in);
  CHECK(in.wall_range_m == INSP_RANGE_INVALID_M && in.floor_range_m == INSP_RANGE_INVALID_M);

  /* A reading published before the time origin has a negative stamp, not a
   * huge one. */
  s = flyingSnapshot(t0 + 20);
  s.rangeUpdateMs[AHOVER_RANGE_LEFT] = t0 - 50;
  ahoverHalFillInput(&s, t0 + 20, t0, 0.0f, &in);
  CHECK(NEAR(in.wall_stamp, -0.050f, 1e-5f) && NEAR(in.t - in.wall_stamp, 0.070f, 1e-5f));

  /* Output: units, limits, non-finite values. */
  ahoverHalCmd_t cmd;
  insp_hal_out_t out = { .vx = 0.5f, .vy = 0.3f, .vz = -0.2f, .yaw_rate = -0.1f, .motors_off = false };
  CHECK(ahoverHalConvertOutput(&out, &cmd));
  CHECK(cmd.vx == 0.5f && cmd.vy == 0.3f && cmd.vz == -0.2f && !cmd.motorsOff);
  CHECK(NEAR(cmd.yawRateDps, -5.7296f, 1e-3f));
  out.vy = 9.0f;
  out.vz = -9.0f;
  out.yaw_rate = 3.1f;                    /* yaw far off: 178 deg/s asked */
  out.motors_off = true;
  CHECK(ahoverHalConvertOutput(&out, &cmd));
  CHECK(cmd.vy == AHOVER_CMD_MAX_VY_MPS && cmd.vz == -AHOVER_CMD_MAX_VZ_MPS && cmd.yawRateDps == AHOVER_CMD_MAX_YAW_DPS);
  CHECK(cmd.motorsOff);
  out.vy = NAN;
  CHECK(!ahoverHalConvertOutput(&out, &cmd));
  CHECK(cmd.vx == 0.0f && cmd.vy == 0.0f && cmd.vz == 0.0f && cmd.yawRateDps == 0.0f);
  CHECK(!cmd.motorsOff);                  /* a bad number must never cut the motors in the air */
  out.vy = 0.0f;
  out.yaw_rate = INFINITY;
  CHECK(!ahoverHalConvertOutput(&out, &cmd));

  /* Nothing the core can ask for with parameters inside their bounds is
   * shaped by the limits. */
  CHECK(AHOVER_CMD_MAX_VX_MPS >= AHOVER_CRUISE_MAX_MPS);
  CHECK(AHOVER_CMD_MAX_VY_MPS >= 0.5f && AHOVER_CMD_MAX_VZ_MPS >= AHOVER_RATE_MAX_MPS);

  /* Ages for the log. */
  CHECK_EQ(ahoverHalAgeMs(1.000f, 0.960f), 40);
  CHECK_EQ(ahoverHalAgeMs(1.000f, 1.010f), 0);
  CHECK_EQ(ahoverHalAgeMs(1.000f, 0.100f), 255);
  CHECK_EQ(ahoverHalAgeMs(1.000f, -1000.0f), 255);
  CHECK_EQ(ahoverHalAgeMs(NAN, 0.0f), 255);

  /* Monitor bits and the verdict names the tools print. */
  insp_monitor_t m;
  insp_monitor_init(&m);
  CHECK_EQ(ahoverHalMonitorBits(&m), 0);
  m.next_prev = INSP_VIOLATED;
  m.clearance = INSP_VIOLATED;
  CHECK_EQ(ahoverHalMonitorBits(&m), AHOVER_MONBIT_NEXT_PREV | AHOVER_MONBIT_CLEARANCE);
  CHECK(strstr(ahoverVerdictName(AHOVER_VERDICT_PASS), "sensed") != NULL);
  CHECK(strcmp(ahoverVerdictName(99), "?") == 0);

  /* Log record. */
  ahoverRecord_t r;
  s = flyingSnapshot(now);
  s.x = 1.234f;
  s.z = NAN;
  s.yaw = -3.21f;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  CHECK_EQ(r.state, AHOVER_STATE_FLIGHT);
  CHECK_EQ(r.inspMode, AHOVER_INSP_MODE_NONE);
  CHECK_EQ(r.posMm[0], 1234);
  CHECK_EQ(r.posMm[2], INT16_MIN);
  CHECK_EQ(r.rpyCdeg[2], -321);
  CHECK_EQ(r.rangeMm[AHOVER_RANGE_LEFT], 912);
  CHECK_EQ(r.vbatMv, 3710);
  CHECK_EQ(r.thrustCmd, 43210);
  CHECK_EQ(r.motorPwm[0], 48000);
  CHECK_EQ(r.motorPwm[3], 49500);
  CHECK_EQ(r.thrustBits, s.thrustBits);
  /* The command is clamped into its field; not read means not valid. */
  s.thrustCmd = 70000.0f;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  CHECK_EQ(r.thrustCmd, 65535);
  s.thrustCmd = -5.0f;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  CHECK_EQ(r.thrustCmd, 0);
  s.thrustCmd = NAN;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  CHECK_EQ(r.thrustCmd, 0);
  s.thrustBits = 0;
  s.thrustCmd = 40000.0f;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  CHECK_EQ(r.thrustCmd, 0);
  CHECK_EQ(r.thrustBits, 0);
}

/* ------------------------------------------------------------------------ */
/* Preview                                                                   */
/* ------------------------------------------------------------------------ */

static void testPreview(void) {
  printf("adapter: preview on the ground\n");
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  insp_params_t p;
  ahoverPlan_t plan;
  ahoverHalBuildParams(&u, &p, &plan);
  insp_drone_t d;
  ahoverHalPreviewInit(&d, &p, 0.0f);
  insp_hal_in_t in;
  const uint32_t t0 = 1000;

  /* Carried well above the takeoff height, next to a wall: the margins are
   * the real, filtered ones, and the core never leaves TAKEOFF (so nothing is
   * judged and no contract latches). */
  for (uint32_t k = 1; k <= 30; k++) {
    const uint32_t now = t0 + 100 * k;
    ahoverSnapshot_t s = flyingSnapshot(now);
    s.rangeMm[AHOVER_RANGE_LEFT] = (uint16_t)(600 + (k % 3));
    s.rangeMm[AHOVER_RANGE_DOWN] = (uint16_t)(1200 + (k % 2));
    s.roll = 20.0f;
    ahoverHalFillInput(&s, now, t0, 0.0f, &in);
    ahoverHalPreviewStep(&d, &in);
    CHECK_EQ(d.mode, INSP_MODE_TAKEOFF);
  }
  CHECK(d.wall.valid && d.floor.valid);
  CHECK(NEAR(d.wall.margin, 0.601f * cosf(20.0f * DEG), 0.002f));    /* tilt-corrected */
  CHECK(NEAR(d.floor.margin, 1.2f * cosf(20.0f * DEG), 0.002f));
  CHECK_EQ(ahoverHalMonitorBits(&d.mon_wall) | ahoverHalMonitorBits(&d.mon_floor), 0);
  CHECK_EQ(d.mon_wall.inconclusive_steps, 0);
  CHECK(ahoverHalFlags(&d, false, false, true) & AHOVER_INSP_PREVIEW);
  /* The flight parameters themselves are untouched. */
  CHECK(p.takeoff_height == insp_default_params().takeoff_height);

  /* Floor reading lost: the core's TAKEOFF gives up; the preview starts over
   * and recovers when the reading is back. */
  for (uint32_t k = 31; k <= 40; k++) {
    const uint32_t now = t0 + 100 * k;
    ahoverSnapshot_t s = flyingSnapshot(now);
    s.rangeMm[AHOVER_RANGE_DOWN] = 32766;
    ahoverHalFillInput(&s, now, t0, 0.0f, &in);
    ahoverHalPreviewStep(&d, &in);
    CHECK_EQ(d.mode, INSP_MODE_TAKEOFF);
  }
  CHECK(!d.floor.valid);
  for (uint32_t k = 41; k <= 44; k++) {
    const uint32_t now = t0 + 100 * k;
    ahoverSnapshot_t s = flyingSnapshot(now);
    ahoverHalFillInput(&s, now, t0, 0.0f, &in);
    ahoverHalPreviewStep(&d, &in);
  }
  CHECK(d.floor.valid && NEAR(d.floor.margin, 0.503f, 0.002f));
}

/* ------------------------------------------------------------------------ */
/* The model drone                                                           */
/* ------------------------------------------------------------------------ */

typedef struct {
  /* Truth. x along the wall, y toward the wall (left), z up; the wall is the
   * plane y = wallY, the floor z = 0. */
  float x, y, z, vx, vy, vz, yawDeg;
  float wallY;
  uint32_t nowMs;

  /* Drivers: latest published values and when. Multi-ranger every 100 ms,
   * z-ranger every 25 ms, like the firmware's. */
  uint16_t leftMm, downMm, upMm;
  uint32_t leftTick, downTick;
  uint32_t seq;
  uint32_t published;           /* random state for the sensors' jitter */

  /* Environment and faults (times in ms on the model's clock; NEVER = off) */
  uint16_t rightMm, frontMm;
  float vbat;
  uint8_t squal;
  uint32_t gustFromMs, gustToMs;
  float gustVy;                 /* m/s toward the wall while the gust is on */
  uint32_t leftLostFromMs, leftLostToMs;    /* sensor reports "no target" */
  uint32_t leftFrozenFromMs;                /* driver task stops publishing */
  uint32_t downLostFromMs;
  uint32_t vbatLowFromMs;
  float recessBelowZ, recessM;  /* below this height the wall is further away (a gap under its face) */
  bool vyEstBlind;              /* the flow sensor does not see sideways motion */
  float leanDeg;                /* steady roll, as a side wind needs */
  bool noLift;                  /* the motors cannot lift the drone */
  bool vzEstStuck;              /* the vertical velocity estimate never settles */
  /* Measurement errors: a reading = true distance x scale + error (m) */
  float leftScale;
  float leftErrM;
  uint32_t leftErrFromMs, leftErrToMs;
  float downErrM;
  uint32_t downErrFromMs, downErrToMs;
} world_t;

#define TAU_S 0.15f             /* velocity response time constant */
#define GROUND_RANGE_MM 15      /* z-ranger reading with the drone on the floor */

static void worldInit(world_t* w, float wallDistance) {
  memset(w, 0, sizeof(*w));
  w->wallY = wallDistance;
  w->nowMs = 100000;
  w->leftMm = (uint16_t)(wallDistance * 1000.0f);
  w->downMm = GROUND_RANGE_MM;
  w->upMm = 2400;
  w->leftTick = w->nowMs - 30;
  w->downTick = w->nowMs - 15;
  w->rightMm = 32766;
  w->frontMm = 32766;
  w->vbat = 3.75f;
  w->squal = 110;
  w->gustFromMs = w->gustToMs = NEVER;
  w->leftLostFromMs = w->leftLostToMs = NEVER;
  w->leftFrozenFromMs = NEVER;
  w->downLostFromMs = NEVER;
  w->vbatLowFromMs = NEVER;
  w->leftScale = 1.0f;
  w->leftErrFromMs = w->leftErrToMs = NEVER;
  w->downErrFromMs = w->downErrToMs = NEVER;
}

static bool within(uint32_t t, uint32_t from, uint32_t to) {
  return from != NEVER && t >= from && (to == NEVER || t < to);
}

/* Real ToF readings jitter by a millimetre or two even when nothing moves
 * (which is what the platform's frozen-sensor check relies on). */
static uint16_t jitter(world_t* w, float mm) {
  w->published = w->published * 1664525u + 1013904223u;          /* 0..2 mm, pseudo-random */
  return (uint16_t)(mm + (float)((w->published >> 24) % 3u));
}

static void worldPublish(world_t* w) {
  const uint32_t t = w->nowMs;
  if (t % 100 == 70 && !within(t, w->leftFrozenFromMs, NEVER)) {
    float range = w->leftScale * (w->wallY - w->y) / cosf(w->yawDeg * DEG);    /* the beam is along body y */
    if (w->z < w->recessBelowZ) {
      range += w->recessM;
    }
    if (within(t, w->leftErrFromMs, w->leftErrToMs)) {
      range += w->leftErrM;
    }
    w->leftMm = within(t, w->leftLostFromMs, w->leftLostToMs) ? 32766 : jitter(w, range * 1000.0f);
    w->upMm = jitter(w, 2400.0f - w->z * 1000.0f);
    w->leftTick = t;
  }
  if (t % 25 == 10) {
    const float err = within(t, w->downErrFromMs, w->downErrToMs) ? w->downErrM * 1000.0f : 0.0f;
    w->downMm = within(t, w->downLostFromMs, NEVER) ? 8190 : jitter(w, w->z * 1000.0f + GROUND_RANGE_MM + err);
    w->downTick = t;
  }
}

/* Advance the model by one cycle (100 ms) under the command just sent. */
static void worldAdvance(world_t* w, const ahoverHalCmd_t* cmd) {
  const float dt = 0.005f;
  for (int k = 0; k < 20; k++) {
    float tx = 0.0f, ty = 0.0f, tz = -1.5f;           /* motors off: drop */
    if (!cmd->motorsOff) {
      /* The setpoint is in the body frame. */
      const float c = cosf(w->yawDeg * DEG), s = sinf(w->yawDeg * DEG);
      tx = cmd->vx * c - cmd->vy * s;
      ty = cmd->vx * s + cmd->vy * c;
      tz = cmd->vz;
      if (w->noLift && tz > 0.0f) {
        tz = 0.0f;
      }
      w->yawDeg += cmd->yawRateDps * dt;
    }
    if (within(w->nowMs, w->gustFromMs, w->gustToMs) && w->z > 0.05f) {
      ty += w->gustVy;
    }
    w->vx += (tx - w->vx) * dt / TAU_S;
    w->vy += (ty - w->vy) * dt / TAU_S;
    w->vz += (tz - w->vz) * dt / TAU_S;
    w->x += w->vx * dt;
    w->y += w->vy * dt;
    w->z += w->vz * dt;
    if (w->z <= 0.0f) {                               /* on the floor */
      w->z = 0.0f;
      if (w->vz < 0.0f) {
        w->vz = 0.0f;
      }
      w->vx = 0.0f;
      w->vy = 0.0f;
    }
    w->nowMs += 5;
    worldPublish(w);
  }
}

/* What the acquisition task would publish now. */
static ahoverSnapshot_t worldSnapshot(world_t* w) {
  ahoverSnapshot_t s;
  memset(&s, 0, sizeof(s));
  s.timeMs = w->nowMs;
  s.seq = ++w->seq;
  const uint16_t mm[AHOVER_RANGE_COUNT] = { w->frontMm, 32766, w->leftMm, w->rightMm, w->upMm, w->downMm };
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    s.rangeMm[i] = mm[i];
    s.rangeUpdateMs[i] = w->leftTick;
    if (ahoverRangeRawIsValid(mm[i])) {
      s.rangeValid |= (uint8_t)(1u << i);
    }
  }
  s.rangeUpdateMs[AHOVER_RANGE_DOWN] = w->downTick;
  s.x = w->x;
  s.y = w->y;
  s.z = w->z;
  s.vx = w->vx;
  s.vy = w->vy;
  s.vz = w->vzEstStuck ? -0.1f : w->vz;
  s.yaw = w->yawDeg;
  s.roll = w->leanDeg;
  if (w->vyEstBlind) {
    s.vy = 0.0f;
    s.y = 0.0f;
  }
  s.varZ = 0.0002f;
  s.estimateFinite = true;
  s.flowSqual = w->squal;
  s.vbat = within(w->nowMs, w->vbatLowFromMs, NEVER) ? 3.10f : w->vbat;
  /* Hover thrust of a 32.5 g drone (0.0797 N per motor of THRUST_MAX 0.12),
   * and the duty cycle that gives it at this voltage. */
  s.thrustCmd = 43530.0f;
  for (int i = 0; i < 4; i++) {
    s.motorPwm[i] = (uint16_t)(65535.0f * 2.55f / s.vbat);
  }
  s.thrustBits = AHOVER_THRUST_CMD_VALID | AHOVER_THRUST_PWM_VALID | AHOVER_THRUST_REQ_VALID;
  return s;
}

/* ------------------------------------------------------------------------ */
/* Flying it                                                                 */
/* ------------------------------------------------------------------------ */

typedef struct {
  uint32_t cycles;
  float durationS;
  uint32_t modeCycles[7];       /* per insp_mode_t */
  float minWall, minFloor;      /* true distances while airborne and not landing */
  float maxZ, endZ, endX;
  float maxAbsVy, maxAbsVz, maxVx;   /* over all commands sent */
  bool landed;                  /* the flight ended with "motors off" */
  float landStartS;             /* when the landing started */
  float wallAtLandStart;
  ahoverHalCmd_t cmdAtLandStart; /* the command sent on that step (held: all zero) */
  float wallGovAtLandStart;     /* the wall governor's command on that step */
} flown_t;

typedef void (*hook_t)(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t);

/* Set to make the platform's frozen-sensor check irrelevant, to see what the
 * core does on its own. */
static bool coreAlone;

static ahoverLimits_t testLimits(void) {
  ahoverLimits_t lim;
  ahoverLimitsDefault(&lim);
  if (coreAlone) {
    lim.frozenMs = 600000;
  }
  return lim;
}

/* If set, fly() records every cycle here, the way the flight task does. */
static ahoverRing_t* recorder;

/* Start a flight with @p u and run it to "motors off" (or @p maxS). */
static void fly(world_t* w, ahoverHalFlight_t* f, const ahoverInspParams_t* u, flown_t* r, float maxS, hook_t hook) {
  insp_params_t p;
  ahoverPlan_t plan;
  const uint8_t cfg = ahoverHalBuildParams(u, &p, &plan);
  CHECK_EQ(cfg, 0);
  const ahoverLimits_t lim = testLimits();
  ahoverHalFlightStart(f, &p, &plan, &lim, w->x, w->y, w->nowMs);

  memset(r, 0, sizeof(*r));
  r->minWall = r->minFloor = 1e9f;
  r->landStartS = -1.0f;
  const uint32_t startMs = w->nowMs;

  while ((float)(w->nowMs - startMs) * 0.001f < maxS) {
    const float t = (float)(w->nowMs - startMs) * 0.001f;
    ahoverHalCycleIn_t ext = { .operatorLand = false, .estimatorOk = true, .controllerOk = true };
    if (hook) {
      hook(w, f, &ext, t);
    }
    const ahoverSnapshot_t s = worldSnapshot(w);
    ahoverHalFlightCycle(f, &s, w->nowMs, &ext);
    r->cycles++;
    r->modeCycles[f->stepMode]++;
    if (recorder) {
      ahoverRecord_t rec;
      ahoverHalRecordSnapshot(&rec, &s, AHOVER_STATE_FLIGHT, (uint8_t)f->reason);
      rec.timeMs = w->nowMs;
      ahoverHalRecordCore(&rec, &f->drone, &f->contracts, f->stepMode, &f->in, &f->cmd,
                          ahoverHalFlags(&f->drone, f->cmd.motorsOff, f->landRequested && !f->coreLanded, false), false);
      ahoverRingPush(recorder, &rec);
    }

    const bool landing = (f->drone.mode == INSP_MODE_LAND) || (f->drone.mode == INSP_MODE_REFUSED);
    if (landing && r->landStartS < 0.0f) {
      r->landStartS = t;
      r->wallAtLandStart = w->wallY - w->y;
      r->cmdAtLandStart = f->cmd;
      r->wallGovAtLandStart = f->drone.wall_gov.cmd;
    }
    if (f->drone.mode != INSP_MODE_TAKEOFF) {
      if (w->wallY - w->y < r->minWall) { r->minWall = w->wallY - w->y; }
      if (!landing && w->z < r->minFloor) { r->minFloor = w->z; }
    }
    if (w->z > r->maxZ) { r->maxZ = w->z; }
    if (fabsf(f->cmd.vy) > r->maxAbsVy) { r->maxAbsVy = fabsf(f->cmd.vy); }
    if (fabsf(f->cmd.vz) > r->maxAbsVz) { r->maxAbsVz = fabsf(f->cmd.vz); }
    if (f->cmd.vx > r->maxVx) { r->maxVx = f->cmd.vx; }

    if (f->cmd.motorsOff) {
      r->landed = true;
      break;
    }
    worldAdvance(w, &f->cmd);
  }
  r->durationS = (float)(w->nowMs - startMs) * 0.001f;
  r->endZ = w->z;
  r->endX = w->x;
}

/* Everything latched: the core's monitors and the platform's contracts. */
static uint8_t allMonitorBits(const ahoverHalFlight_t* f) {
  return (uint8_t)(ahoverHalChannelBits(f, AHOVER_CH_WALL) | ahoverHalChannelBits(f, AHOVER_CH_FLOOR));
}

/* ---- nominal flights ----------------------------------------------------- */

static void testFlightHold(void) {
  printf("flight: take off, settle on both standoffs, land on the mission time\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.yawDeg = 4.0f;                       /* placed slightly askew */
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);            /* cruise 0, mission 10 s */
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK(!f.landingSafety && !f.coreLanded);
  CHECK(f.drone.a9_checked && f.drone.a9_ok);
  CHECK(r.modeCycles[INSP_MODE_TAKEOFF] > 20 && r.modeCycles[INSP_MODE_TAKEOFF] < 45);   /* 0.8 m at 0.3 m/s */
  CHECK(NEAR((float)r.modeCycles[INSP_MODE_GOVERNED] * 0.1f, 10.0f, 0.25f));             /* the mission time */
  CHECK_EQ(r.modeCycles[INSP_MODE_RETREAT] + r.modeCycles[INSP_MODE_HOVER] + r.modeCycles[INSP_MODE_DONE], 0);
  /* Both governors brought the drone to the 0.5 m standoff and held it. */
  CHECK(NEAR(r.wallAtLandStart, 0.50f, 0.04f));
  CHECK(NEAR(f.drone.mon_floor.min_margin, 0.50f, 0.06f));
  CHECK(r.minWall > 0.45f && r.minFloor > 0.45f);
  CHECK(r.maxZ < 0.80f + AHOVER_CEILING_MARGIN_M);
  /* Never faster than the governors' caps, never forward. */
  CHECK(r.maxAbsVy <= 0.3f + 1e-4f && r.maxAbsVz <= 0.3f + 1e-4f && r.maxVx == 0.0f);
  /* Touchdown: motors off on the ground, not above it. */
  CHECK(r.endZ < 0.05f);
  CHECK(r.durationS - r.landStartS > 2.5f && r.durationS - r.landStartS < 6.0f);         /* ~0.5 m at 0.15 m/s */
  /* The heading was pulled back to the takeoff heading. */
  CHECK(fabsf(w.yawDeg) < 0.5f);
  /* Nothing broken, nothing inconclusive; the end was not reached. */
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(f.drone.mon_wall.inconclusive_steps + f.drone.mon_floor.inconclusive_steps, 0);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_INCOMPLETE);
}

static void testFlightCruise(void) {
  printf("flight: along the wall to the end, hold, land\n");
  world_t w;
  worldInit(&w, 1.00f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.cruise = 0.3f;
  u.endX = 2.0f;
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_COMPLETE);
  CHECK(!f.landingSafety);
  CHECK(f.watch.doneSeen);
  CHECK(NEAR((float)r.modeCycles[INSP_MODE_DONE] * 0.1f, AHOVER_DEFAULT_DONE_HOLD_S, 0.25f));
  CHECK(r.endX > 2.0f && r.endX < 2.2f);               /* held where it arrived */
  CHECK(NEAR(r.maxVx, 0.3f, 1e-4f));
  CHECK(r.minWall > 0.45f && r.minFloor > 0.45f);
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_PASS);

  /* The simulation's own mission: 9 m at 0.5 m/s, unchanged parameters. */
  worldInit(&w, 1.00f);
  ahoverHalParamsDefault(&u);
  u.cruise = 0.5f;
  u.endX = 9.0f;
  u.missionS = 40.0f;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_COMPLETE);
  CHECK(r.endX > 9.0f && r.endX < 9.3f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_PASS);
}

/* The parameter sets the README's staged test procedure asks for. */
static void testFlightStageParams(void) {
  printf("flight: the staged test procedure's parameter sets\n");
  world_t w;
  ahoverInspParams_t u;
  ahoverHalFlight_t f;
  flown_t r;

  /* Stage 4: low, far from the wall, no forward motion. */
  worldInit(&w, 1.50f);
  ahoverHalParamsDefault(&u);
  u.cruise = 0.0f;
  u.missionS = 5.0f;
  u.wBuf = 0.8f;
  u.tkoffH = 0.6f;
  u.fDMin = 0.15f;
  u.fBuf = 0.20f;
  fly(&w, &f, &u, &r, 60.0f, NULL);            /* (fly() checks the set is consistent) */
  CHECK(NEAR(insp_d_free(&f.params.wall), 1.35f, 1e-4f));
  CHECK(insp_d_free(&f.params.floor) <= f.params.takeoff_height);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK(f.drone.a9_ok);
  CHECK(r.maxZ < 0.60f + AHOVER_CEILING_MARGIN_M && r.maxZ < 0.70f);
  CHECK(r.minWall > 0.95f);                    /* never nearer than the 1.0 m standoff (a few cm of settling) */
  CHECK(r.minFloor > 0.30f);
  CHECK_EQ(f.drone.retreat_count + f.drone.hover_count, 0);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK(r.endZ < 0.05f);

  /* Stage 2 run (m) and Stage 6: short runs along the wall. */
  const float cruise[] = { 0.3f, 0.2f, 0.3f };
  const float endX[] = { 1.0f, 1.5f, 3.0f };
  for (int i = 0; i < 3; i++) {
    worldInit(&w, 1.20f);
    ahoverHalParamsDefault(&u);
    u.cruise = cruise[i];
    u.endX = endX[i];
    u.missionS = 30.0f;
    fly(&w, &f, &u, &r, 60.0f, NULL);
    CHECK(r.landed);
    CHECK_EQ(f.reason, AHOVER_REASON_MISSION_COMPLETE);
    CHECK(r.endX > endX[i] && r.endX < endX[i] + 0.2f);
    CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_PASS);
  }
}

/* The corridor mission (make INSP_CRUISE=0.2 INSP_END_X=2.0 INSP_MISSION_S=25
 * INSP_WALL=1.5): 2 m along the wall, 1.5 m from it, from several starts. */
static void testFlightCorridor(void) {
  printf("flight: 2 m along the corridor, 1.5 m from the wall\n");
  const float start[] = { 1.50f, 1.30f, 1.70f, 1.50f, 1.50f };
  const float gust[] = { 0.0f, 0.0f, 0.0f, 0.15f, -0.15f };     /* m/s sideways for 3 s */
  for (int i = 0; i < 5; i++) {
    world_t w;
    worldInit(&w, start[i]);
    w.gustVy = gust[i];
    w.gustFromMs = w.nowMs + 6000;
    w.gustToMs = w.nowMs + 9000;
    ahoverInspParams_t u;
    ahoverHalParamsDefault(&u);
    u.cruise = 0.2f;
    u.endX = 2.0f;
    u.missionS = 25.0f;
    u.wBuf = 1.5f - u.wDMin;
    ahoverHalFlight_t f;
    flown_t r;
    fly(&w, &f, &u, &r, 60.0f, NULL);
    const float wall = w.wallY - w.y;
    printf("  start %.2f gust %+.2f: x %.2f m, wall at the end %.2f m (smallest %.2f), min height %.2f, %.1f s\n",
           (double)start[i], (double)gust[i], (double)r.endX, (double)wall, (double)r.minWall, (double)r.minFloor,
           (double)r.durationS);
    CHECK(r.landed);
    CHECK_EQ(f.reason, AHOVER_REASON_MISSION_COMPLETE);
    CHECK(r.endX > 2.0f && r.endX < 2.2f);
    CHECK(NEAR(wall, 1.5f, 0.06f));
    CHECK(r.minWall > 1.25f && r.minFloor > 0.45f);
    CHECK_EQ(f.drone.retreat_count + f.drone.hover_count, 0);
    CHECK_EQ(allMonitorBits(&f), 0);
    /* 0.15 m/s toward the wall is what the wind contract allows; with the
     * readings' delay the model drone is just beyond it: noticed, flown on. */
    CHECK_EQ(ahoverHalWindBits(&f), gust[i] > 0.0f ? AHOVER_WINDBIT_WALL : 0);
    CHECK_EQ(ahoverHalVerdict(&f), gust[i] > 0.0f ? AHOVER_VERDICT_ASSUMPTION : AHOVER_VERDICT_PASS);
  }
}

/* The same mission (2 m, or 1.5 m) at the default 0.5 m standoff in a space 1.44 m wide
 * (wall left, something solid right), started 0.6 to 0.9 m from the wall. */
static void testFlightNarrow(float endX) {
  printf("flight: %.1f m along a 1.44 m wide space, 0.5 m from the wall\n", (double)endX);
  const float start[] = { 0.60f, 0.75f, 0.90f, 0.75f, 0.75f };
  const float gust[] = { 0.0f, 0.0f, 0.0f, 0.15f, -0.15f };
  for (int i = 0; i < 5; i++) {
    world_t w;
    worldInit(&w, start[i]);
    w.rightMm = (uint16_t)((1.44f - start[i]) * 1000.0f);
    w.gustVy = gust[i];
    w.gustFromMs = w.nowMs + 6000;
    w.gustToMs = w.nowMs + 9000;
    ahoverInspParams_t u;
    ahoverHalParamsDefault(&u);
    u.cruise = 0.2f;
    u.endX = endX;
    u.missionS = 25.0f;
    ahoverHalFlight_t f;
    flown_t r;
    fly(&w, &f, &u, &r, 60.0f, NULL);
    const float wall = w.wallY - w.y;
    printf("  start %.2f gust %+.2f: x %.2f m, wall at the end %.2f m (smallest %.2f), height at most %.2f, then %.2f, %.1f s\n",
           (double)start[i], (double)gust[i], (double)r.endX, (double)wall, (double)r.minWall, (double)r.maxZ,
           (double)r.minFloor, (double)r.durationS);
    CHECK(r.landed);
    CHECK_EQ(f.reason, AHOVER_REASON_MISSION_COMPLETE);
    CHECK(r.endX > endX && r.endX < endX + 0.2f);
    CHECK(NEAR(wall, 0.5f, 0.06f));
    CHECK(r.minWall > 0.30f && r.maxZ < 0.90f);
    CHECK_EQ(f.drone.retreat_count + f.drone.hover_count, 0);
    CHECK_EQ(allMonitorBits(&f), 0);
    /* 0.15 m/s toward the wall is what the wind contract allows; with the
     * readings' delay the model drone is just beyond it: noticed, flown on. */
    CHECK_EQ(ahoverHalWindBits(&f), gust[i] > 0.0f ? AHOVER_WINDBIT_WALL : 0);
    CHECK_EQ(ahoverHalVerdict(&f), gust[i] > 0.0f ? AHOVER_VERDICT_ASSUMPTION : AHOVER_VERDICT_PASS);
  }
}

/* ---- assumptions --------------------------------------------------------- */

static void testFlightA9Refused(void) {
  printf("flight: A9 refuses a start closer than 0.5 m to the wall\n");
  world_t w;
  worldInit(&w, 0.40f);                  /* A9 needs 0.5 m on the wall */
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_A9);
  CHECK(f.coreLanded && f.landingSafety);
  CHECK(f.drone.a9_checked && !f.drone.a9_ok);
  CHECK_EQ(f.drone.mode, INSP_MODE_REFUSED);
  CHECK_EQ(r.modeCycles[INSP_MODE_GOVERNED], 0);       /* governed flight never began */
  CHECK(r.cmdAtLandStart.vy <= 0.0f);                  /* and it never moved toward the wall ... */
  CHECK(r.minWall > 0.39f);
  CHECK(w.wallY - w.y > 0.45f && w.wallY - w.y < 0.52f);   /* ... but back to the standoff on the way down */
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);

  /* 0.6 m: refused while A9 needed D_FREE (0.85 m); enough now. Governed
   * flight starts inside D_FREE, closes on the standoff at less than full
   * rate (the cap) and holds it; nothing is broken. */
  worldInit(&w, 0.60f);
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK(f.drone.a9_checked && f.drone.a9_ok);
  CHECK(r.modeCycles[INSP_MODE_GOVERNED] > 90);
  CHECK(r.maxAbsVy < 0.15f);                           /* cap: alpha x (0.6 - 0.5) */
  CHECK(r.minWall > 0.45f && NEAR(r.wallAtLandStart, 0.50f, 0.04f));
  CHECK_EQ(f.drone.retreat_count, 0);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_INCOMPLETE);
}

static void testFlightWallLost(void) {
  printf("flight: wall reading lost -> stop closing -> HOVER -> LAND\n");
  world_t w;
  worldInit(&w, 1.60f);                  /* far: still approaching at the cap when it happens */
  w.leftLostFromMs = w.nowMs + 4200;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_SENSING);
  CHECK(f.coreLanded);
  CHECK_EQ(f.drone.hover_count, 1);
  /* invalid_steps_to_hover = 3: the fourth invalid step enters HOVER, which
   * lasts hover_timeout = 2 s. */
  CHECK(NEAR((float)r.modeCycles[INSP_MODE_HOVER] * 0.1f, 2.0f, 0.2f));
  CHECK_EQ(f.drone.mon_wall.inconclusive_steps, 4);
  /* It was closing at 0.3 m/s; blind, it must stop, not coast into the wall. */
  CHECK(r.minWall > 0.9f);
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);
}

static void testFlightDriverFrozen(void) {
  printf("flight: Multi-ranger driver stops publishing (value frozen)\n");
  /* The value on the bus stays a perfectly plausible 1.2 m. Only the update
   * time gives it away: this is what the timestamp added to range.c is for. */
  world_t w;
  worldInit(&w, 1.60f);
  w.leftFrozenFromMs = w.nowMs + 4200;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  const float wallAtFreeze = 1.60f - 0.3f * (4.2f - 2.9f);    /* closing at the cap since the end of takeoff */

  /* The core alone: the reading goes stale after 2T, the governor stops
   * closing at once, HOVER three steps later, LAND when HOVER times out. */
  coreAlone = true;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  coreAlone = false;
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_SENSING);
  CHECK(f.coreLanded);
  CHECK_EQ(f.drone.hover_count, 1);
  CHECK(NEAR((float)r.modeCycles[INSP_MODE_HOVER] * 0.1f, 2.0f, 0.2f));
  CHECK(ahoverRangeRawIsValid(w.leftMm) && w.leftMm > 900);   /* the stale value looked fine throughout */
  CHECK(r.minWall > wallAtFreeze - 0.10f);                    /* blind for a few centimetres, not for metres */
  CHECK(r.endZ < 0.05f);

  /* With the platform on top: the whole Multi-ranger is one driver task, so
   * all five values stop changing and the platform's frozen-sensor check lands
   * the drone after 1.5 s, while the core is already holding in HOVER. */
  worldInit(&w, 1.60f);
  w.leftFrozenFromMs = w.nowMs + 4200;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_SENSOR_FROZEN);
  CHECK(!f.coreLanded && f.landingSafety);
  CHECK_EQ(f.drone.hover_count, 1);                           /* the contract's response came first */
  CHECK(NEAR(r.landStartS, 4.2f + 1.5f, 0.2f));
  CHECK(r.minWall > wallAtFreeze - 0.10f);
  CHECK(r.endZ < 0.05f);

  /* For contrast: the same sensor publishing an unchanged value is NOT stale.
   * (A drone holding still in front of a flat wall does exactly this.) */
  insp_params_t p = insp_default_params();
  insp_drone_t d;
  insp_init(&d, &p, 0.0f);
  insp_hal_in_t in;
  insp_hal_out_t out;
  for (uint32_t k = 1; k <= 30; k++) {
    ahoverSnapshot_t s = flyingSnapshot(1000 + 100 * k);    /* 912 mm every time, fresh every time */
    ahoverHalFillInput(&s, 1000 + 100 * k, 1000, 0.0f, &in);
    insp_step(&d, &in, &out);
    CHECK(d.wall.valid);
  }
}

static void testFlightDropout(void) {
  printf("flight: short dropout is ridden out, but the run is excluded\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.leftLostFromMs = w.nowMs + 8000;
  w.leftLostToMs = w.nowMs + 8250;       /* three Multi-ranger samples */
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);      /* the mission carried on */
  CHECK_EQ(f.drone.hover_count, 0);
  CHECK(f.drone.mon_wall.inconclusive_steps >= 2 && f.drone.mon_wall.inconclusive_steps <= 3);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);
}

static void testFlightA6(void) {
  printf("flight: A6 battery\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.vbatLowFromMs = w.nowMs + 7000;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_A6);
  CHECK(f.coreLanded && f.drone.a6_violated);
  CHECK(NEAR(r.landStartS, 7.0f, 0.15f));              /* at once: A6 has no persistence */
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);

  /* Flow quality is the other half of A6. */
  worldInit(&w, 1.20f);
  w.squal = 20;                          /* q_min 30; not judged below 0.1 m */
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_A6);
  CHECK(r.maxZ > 0.1f && r.maxZ < 0.3f);
}

/* ---- guarantees ---------------------------------------------------------- */

static void testFlightRetreat(void) {
  printf("flight: pushed toward the wall -> RETREAT, then on with the mission\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.gustFromMs = w.nowMs + 9000;         /* settled on the standoff by then */
  w.gustToMs = w.nowMs + 9700;
  w.gustVy = 0.50f;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 18.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK(f.drone.retreat_count >= 1);
  CHECK(r.modeCycles[INSP_MODE_RETREAT] > 0);
  CHECK(r.minWall > 0.20f && r.minWall < 0.25f);       /* inside the RETREAT margin, outside d_min */
  CHECK_EQ(allMonitorBits(&f), 0);                     /* so no guarantee broke */
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);      /* and the mission went on */
  CHECK(NEAR(r.wallAtLandStart, 0.50f, 0.05f));        /* back on the standoff */
  CHECK_EQ(ahoverHalWindBits(&f), AHOVER_WINDBIT_WALL);       /* no guarantee broke, but the gust was beyond contract W */
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);
}

static void testFlightClearance(void) {
  printf("flight: sensed clearance reaches d_min -> RETREAT finishes, then land; FAIL\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.gustFromMs = w.nowMs + 9000;
  w.gustToMs = w.nowMs + 9700;
  w.gustVy = 0.60f;                      /* a little more than the governor can hold off */
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK(ahoverHalMonitorBits(&f.drone.mon_wall) & AHOVER_MONBIT_CLEARANCE);
  CHECK_EQ(ahoverHalMonitorBits(&f.drone.mon_wall) & AHOVER_MONBIT_G5_MASK, 0);   /* the governor did its part */
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_CLEARANCE);
  CHECK(f.landingSafety && !f.coreLanded);
  CHECK(r.minWall <= 0.20f && r.minWall > 0.10f);
  /* It did not land against the wall: the landing began once RETREAT had
   * opened the gap again (exit margin 0.4 m). */
  CHECK(r.wallAtLandStart >= 0.40f);
  CHECK(r.landStartS > 9.7f + 0.5f && r.landStartS < 9.7f + (float)AHOVER_CLEARANCE_RETREAT_MAX_MS * 0.001f);
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);
}

static void hookBreakGovernor(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)w;
  (void)ext;
  if (t > 6.95f && t < 7.05f) {
    f->drone.gov_wall.last_cmd = 0.9f;   /* as if memory were corrupted: 3x the cap */
  }
}

static void testFlightGovernorFault(void) {
  printf("flight: a governor guarantee breaks -> hold, land; FAIL\n");
  world_t w;
  worldInit(&w, 1.20f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, hookBreakGovernor);

  CHECK(r.landed);
  /* The core's own monitor caught it (prev_cmd above the cap, G5). */
  CHECK(ahoverHalMonitorBits(&f.drone.mon_wall) & AHOVER_MONBIT_PREV_LE);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_GOVERNOR);
  CHECK(f.landingSafety);
  CHECK(NEAR(r.landStartS, 7.0f, 0.25f));
  CHECK(r.maxAbsVy <= 0.3f + 1e-4f);                   /* the corrupt value never became a setpoint */
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);
}

static void hookNanOutput(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)w;
  (void)ext;
  if (t > 6.95f && t < 7.05f) {
    f->drone.p.cruise_speed = NAN;
  }
}

static void testFlightNanOutput(void) {
  printf("flight: non-finite controller output -> hold, land\n");
  world_t w;
  worldInit(&w, 1.20f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, hookNanOutput);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTROL_OUTPUT_INVALID);
  CHECK(isfinite(w.x) && isfinite(w.y) && isfinite(w.z));   /* nothing non-finite reached the "motors" */
  CHECK(r.endZ < 0.05f);
}

/* ---- platform contracts: sensor accuracy (G1c/G2c), latency (GL) --------- */

static bool cmdIsHold(const ahoverHalCmd_t* c) {
  return c->vx == 0.0f && c->vy == 0.0f && c->vz == 0.0f && c->yawRateDps == 0.0f && !c->motorsOff;
}

static void testFlightAccuracy(void) {
  printf("flight: sensor accuracy: one outlier is counted; a lasting one -> hold, land; FAIL\n");
  world_t w;
  ahoverInspParams_t u;
  ahoverHalFlight_t f;
  flown_t r;

  /* Nominal: perfect readings with 1-2 mm of noise agree with each other. */
  worldInit(&w, 1.20f);
  ahoverHalParamsDefault(&u);
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK_EQ(ahoverContractsOutliers(&f.contracts), 0);
  CHECK(!ahoverContractsViolated(&f.contracts));

  /* One wall reading 0.6 m long (a reflection): the median rejects it and the
   * flight goes on, but the 5 % assumption failed once, so the run is excluded. */
  worldInit(&w, 1.20f);
  w.leftErrM = 0.60f;
  w.leftErrFromMs = w.nowMs + 8000;      /* one Multi-ranger sample: published at +8070 */
  w.leftErrToMs = w.nowMs + 8100;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(f.contracts.acc[AHOVER_CH_WALL].outliers, 1);
  CHECK_EQ(f.contracts.acc[AHOVER_CH_FLOOR].outliers, 0);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK(r.minWall > 0.45f);
  CHECK_EQ(f.drone.retreat_count, 0);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);

  /* The same error, lasting. The first wrong reading is rejected by the
   * median; with the second the median is wrong too (1.1 m at the 0.5 m
   * standoff: "far, close in at full rate"). That step is held, then LAND. */
  worldInit(&w, 1.20f);
  w.leftErrM = 0.60f;
  w.leftErrFromMs = w.nowMs + 8000;
  u.missionS = 30.0f;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_ACCURACY);
  CHECK(f.landingSafety && !f.coreLanded);
  CHECK(ahoverHalChannelBits(&f, AHOVER_CH_WALL) & AHOVER_MONBIT_ACCURACY);
  CHECK_EQ(allMonitorBits(&f), AHOVER_MONBIT_ACCURACY);                  /* nothing else broke */
  CHECK_EQ(f.contracts.acc[AHOVER_CH_WALL].outliers, 2);
  CHECK(NEAR(r.landStartS, 8.2f, 0.06f));
  CHECK(r.wallGovAtLandStart > 0.25f && cmdIsHold(&r.cmdAtLandStart));   /* the full-rate command never left */
  CHECK(r.minWall > 0.45f);
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);

  /* The floor channel: the ToF reads 0.4 m long from 8 s on. Touchdown is
   * then found without the ranger (still after land_max_time). */
  worldInit(&w, 1.20f);
  w.downErrM = 0.40f;
  w.downErrFromMs = w.nowMs + 8000;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_ACCURACY);
  CHECK(ahoverHalChannelBits(&f, AHOVER_CH_FLOOR) & AHOVER_MONBIT_ACCURACY);
  CHECK_EQ(ahoverHalChannelBits(&f, AHOVER_CH_WALL), 0);
  CHECK(NEAR(r.landStartS, 8.2f, 0.06f));
  CHECK(cmdIsHold(&r.cmdAtLandStart));
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);

  /* What no runtime check can see: a sensor that is consistently wrong.
   * Reading 15 % long, every reading agrees with its neighbours, nothing is
   * flagged, and the drone holds 0.43 m from the wall instead of 0.5 m. This
   * is why the 5 % requirement is validated against a tape measure (EA1). */
  worldInit(&w, 1.20f);
  w.leftScale = 1.15f;
  ahoverHalParamsDefault(&u);
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(ahoverContractsOutliers(&f.contracts), 0);
  CHECK(NEAR(r.wallAtLandStart, 0.50f / 1.15f, 0.03f));
}

/* The flight task is held up between taking the snapshot and the core's
 * decision, once, at lateAtS. */
static float lateAtS;
static uint32_t lateByMs;
static uint32_t lateClockMs;
static uint32_t lateClock(void) { return lateClockMs; }

static void hookLateDecision(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)f;
  if (t > lateAtS - 0.05f && t < lateAtS + 0.05f) {
    lateClockMs = w->nowMs + lateByMs;
    ext->clockMs = lateClock;
  }
}

static void testFlightLatency(void) {
  printf("flight: latency: decision 80 ms after acquisition -> hold, land; FAIL. 40 ms: within\n");
  world_t w;
  ahoverInspParams_t u;
  ahoverHalFlight_t f;
  flown_t r;

  /* Nominal: the model publishes the wall 30 ms and the floor 15 ms before
   * each sample, and the decision takes no time. */
  worldInit(&w, 1.60f);
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK_EQ(f.contracts.lat.pipeMaxMs, 0);
  CHECK_EQ(f.contracts.lat.e2eMaxMs[AHOVER_CH_WALL], 30);
  CHECK_EQ(f.contracts.lat.e2eMaxMs[AHOVER_CH_FLOOR], 15);
  CHECK(!ahoverContractsViolated(&f.contracts));

  /* At 4.2 s, still closing on the wall at the cap. */
  lateAtS = 4.2f;
  lateByMs = 80;
  worldInit(&w, 1.60f);
  fly(&w, &f, &u, &r, 60.0f, hookLateDecision);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_LATENCY);
  CHECK(f.landingSafety && !f.coreLanded);
  /* One snapshot feeds both channels: both latch (GL1). */
  CHECK_EQ(ahoverHalChannelBits(&f, AHOVER_CH_WALL), AHOVER_MONBIT_LATENCY);
  CHECK_EQ(ahoverHalChannelBits(&f, AHOVER_CH_FLOOR), AHOVER_MONBIT_LATENCY);
  CHECK_EQ(f.contracts.lat.pipeMaxMs, 80);
  CHECK_EQ(f.contracts.lat.e2eMaxMs[AHOVER_CH_WALL], 30 + 80);   /* within GL2's 150 ms: GL1 caught it */
  CHECK(NEAR(r.landStartS, 4.2f, 0.06f));
  CHECK(r.wallGovAtLandStart > 0.25f && cmdIsHold(&r.cmdAtLandStart));   /* the late closing command was not sent */
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);

  /* 40 ms late is inside the 50 ms bound: recorded, nothing else. */
  lateByMs = 40;
  worldInit(&w, 1.60f);
  fly(&w, &f, &u, &r, 60.0f, hookLateDecision);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(f.contracts.lat.pipeMaxMs, 40);
  CHECK_EQ(f.contracts.lat.e2eMaxMs[AHOVER_CH_WALL], 30 + 40);
  CHECK_EQ(f.contracts.lat.e2eMaxMs[AHOVER_CH_FLOOR], 15 + 40);

  /* Not judged during TAKEOFF (outside the contract modes, as for the core's
   * monitors; the envelope and the failsafe cover it): the same delay at
   * 1.0 s changes nothing. */
  lateAtS = 1.0f;
  lateByMs = 80;
  worldInit(&w, 1.60f);
  fly(&w, &f, &u, &r, 60.0f, hookLateDecision);
  CHECK_EQ(f.reason, AHOVER_REASON_MISSION_TIME);
  CHECK_EQ(allMonitorBits(&f), 0);
  CHECK_EQ(f.contracts.lat.pipeMaxMs, 0);                       /* the largest on a judged step */
}

/* ---- platform envelope and landing -------------------------------------- */

static void hookOperatorLand(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)w;
  (void)f;
  ext->operatorLand = (t > 5.95f && t < 6.05f);
}

static void testFlightOperatorLand(void) {
  printf("flight: operator land\n");
  world_t w;
  worldInit(&w, 1.20f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, hookOperatorLand);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_OPERATOR_LAND);
  CHECK(f.landingSafety && !f.coreLanded);
  CHECK(NEAR(r.landStartS, 6.0f, 0.11f));              /* the same cycle: asked before the core step */
  CHECK_EQ(f.drone.mode, INSP_MODE_LAND);
  CHECK_EQ(f.stepMode, INSP_MODE_LAND);
  CHECK(r.endZ < 0.05f);
  CHECK(ahoverHalFlags(&f.drone, true, f.landRequested && !f.coreLanded, false) & AHOVER_INSP_LAND_REQ);

  /* During the climb as well. */
  worldInit(&w, 1.20f);
  fly(&w, &f, &u, &r, 60.0f, NULL);
  const float nominalS = r.durationS;
  worldInit(&w, 1.20f);
  ahoverHalParamsDefault(&u);
  u.missionS = 1.0f;                     /* (shortest mission, to end the flight early by time instead) */
  fly(&w, &f, &u, &r, 60.0f, NULL);
  CHECK(r.landed && r.durationS < nominalS - 5.0f);
}

static void hookObstacleRight(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)f;
  (void)ext;
  w->rightMm = (t > 6.0f) ? 250 : 32766;
}

static void testFlightEnvelope(void) {
  printf("flight: envelope trips land through the core\n");
  world_t w;
  worldInit(&w, 1.20f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, hookObstacleRight);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_OBSTACLE_HORIZONTAL);
  CHECK(r.landStartS > 6.0f && r.landStartS < 6.5f);
  CHECK(r.endZ < 0.05f);
  CHECK_EQ(allMonitorBits(&f), 0);                     /* not a contract matter */

  /* An end wall ahead while cruising: landed before reaching it. */
  worldInit(&w, 1.00f);
  ahoverHalParamsDefault(&u);
  u.cruise = 0.5f;
  u.endX = 9.0f;
  u.missionS = 40.0f;
  /* The model has no front sensor geometry: put the wall 1.5 m ahead by hand. */
  insp_params_t p;
  ahoverPlan_t plan;
  ahoverHalBuildParams(&u, &p, &plan);
  const ahoverLimits_t lim = testLimits();
  ahoverHalFlightStart(&f, &p, &plan, &lim, w.x, w.y, w.nowMs);
  const ahoverHalCycleIn_t ok = { .operatorLand = false, .estimatorOk = true, .controllerOk = true };
  bool landed = false;
  for (int k = 0; k < 400 && !landed; k++) {
    const float gap = 1.5f - w.x;
    w.frontMm = (gap < 4.0f && gap > 0.0f) ? (uint16_t)(gap * 1000.0f) : 0;
    const ahoverSnapshot_t s = worldSnapshot(&w);
    ahoverHalFlightCycle(&f, &s, w.nowMs, &ok);
    landed = f.cmd.motorsOff;
    if (!landed) {
      worldAdvance(&w, &f.cmd);
    }
  }
  CHECK(landed);
  CHECK_EQ(f.reason, AHOVER_REASON_OBSTACLE_HORIZONTAL);
  CHECK(w.x < 1.5f - 0.25f);                           /* stopped well short of it */

  /* The estimator was switched in flight. */
  worldInit(&w, 1.20f);
  ahoverHalParamsDefault(&u);
  ahoverHalBuildParams(&u, &p, &plan);
  ahoverHalFlightStart(&f, &p, &plan, &lim, w.x, w.y, w.nowMs);
  for (int k = 0; k < 50; k++) {
    const ahoverSnapshot_t s = worldSnapshot(&w);
    const ahoverHalCycleIn_t ext = { .operatorLand = false, .estimatorOk = (k < 40), .controllerOk = true };
    ahoverHalFlightCycle(&f, &s, w.nowMs, &ext);
    worldAdvance(&w, &f.cmd);
  }
  CHECK_EQ(f.reason, AHOVER_REASON_WRONG_ESTIMATOR);
  CHECK_EQ(f.drone.mode, INSP_MODE_LAND);
}

static void testFlightTakeoffTimeout(void) {
  printf("flight: no lift -> takeoff timeout\n");
  world_t w;
  worldInit(&w, 1.20f);
  w.noLift = true;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, NULL);

  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_TAKEOFF_TIMEOUT);
  /* 0.8 m at 0.3 m/s plus the 3 s margin, then three "on the ground" steps. */
  CHECK(NEAR(r.landStartS, 0.8f / 0.3f + 3.0f, 0.2f));
  CHECK(r.durationS - r.landStartS < 0.5f);
  CHECK_EQ(r.modeCycles[INSP_MODE_GOVERNED], 0);
}

static void testFlightLandingWithoutRanger(void) {
  printf("flight: landing without the floor ranger; backstop\n");
  /* Operator land, and the z-ranger dies at the same moment: LAND descends
   * blind and stops the motors when the drone has been still after
   * land_max_time. */
  world_t w;
  worldInit(&w, 1.20f);
  w.downLostFromMs = w.nowMs + 6000;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  ahoverHalFlight_t f;
  flown_t r;
  fly(&w, &f, &u, &r, 60.0f, hookOperatorLand);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_OPERATOR_LAND);
  CHECK(r.endZ < 0.01f);
  const insp_params_t sim = insp_default_params();
  CHECK(NEAR(r.durationS - r.landStartS, sim.land_max_time + (float)sim.land_still_steps * sim.T, 0.3f));

  /* Worse: the velocity estimate never settles either, so the core never
   * sees the touchdown. The platform stops the motors 5 s later. */
  worldInit(&w, 1.20f);
  w.downLostFromMs = w.nowMs + 6000;
  w.vzEstStuck = true;
  fly(&w, &f, &u, &r, 60.0f, hookOperatorLand);
  CHECK(r.landed);
  CHECK_EQ(f.reason, AHOVER_REASON_LAND_TIMEOUT);
  CHECK(r.endZ < 0.01f);                               /* it had long been on the ground */
  CHECK(NEAR(r.durationS - r.landStartS,
             sim.land_max_time + (float)sim.land_still_steps * sim.T + (float)AHOVER_LAND_BACKSTOP_MARGIN_MS * 0.001f,
             0.3f));
}

/* ---- the log record of a step ------------------------------------------- */

static void testRecordOfStep(void) {
  printf("adapter: log record of a core step\n");
  world_t w;
  worldInit(&w, 1.20f);
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  insp_params_t p;
  ahoverPlan_t plan;
  ahoverHalBuildParams(&u, &p, &plan);
  const ahoverLimits_t lim = testLimits();
  ahoverHalFlight_t f;
  ahoverHalFlightStart(&f, &p, &plan, &lim, w.x, w.y, w.nowMs);
  const ahoverHalCycleIn_t ok = { .operatorLand = false, .estimatorOk = true, .controllerOk = true };
  ahoverSnapshot_t s;
  for (int k = 0; k < 45; k++) {         /* into GOVERNED, approaching the wall */
    s = worldSnapshot(&w);
    ahoverHalFlightCycle(&f, &s, w.nowMs, &ok);
    worldAdvance(&w, &f.cmd);
  }
  CHECK_EQ(f.drone.mode, INSP_MODE_GOVERNED);

  ahoverRecord_t r;
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_FLIGHT, AHOVER_REASON_NONE);
  const uint8_t flags = ahoverHalFlags(&f.drone, f.cmd.motorsOff, false, false);
  ahoverHalRecordCore(&r, &f.drone, &f.contracts, f.stepMode, &f.in, &f.cmd, flags, false);
  CHECK_EQ(r.inspMode, INSP_MODE_GOVERNED);
  CHECK_EQ(r.inspFlags, AHOVER_INSP_WALL_VALID | AHOVER_INSP_FLOOR_VALID | AHOVER_INSP_A9_CHECKED | AHOVER_INSP_A9_OK);
  CHECK(abs(r.marginMm[0] - (int)(f.drone.wall.margin * 1000.0f)) <= 1);
  CHECK(abs(r.marginMm[1] - (int)(f.drone.floor.margin * 1000.0f)) <= 1);
  CHECK(r.govCmdMmps[0] > 0 && r.govCmdMmps[0] <= 300);          /* closing on the wall */
  CHECK_EQ(r.outMmps[1], r.govCmdMmps[0]);                        /* GOVERNED: vy is the wall command */
  CHECK_EQ(r.outMmps[2], -r.govCmdMmps[1]);                       /* and vz the floor command, sign flipped */
  CHECK_EQ(r.outMmps[0], 0);
  CHECK_EQ(r.monBits[0] | r.monBits[1], 0);
  /* The model publishes the wall 30 ms and the floor 15 ms before a sample. */
  CHECK(abs((int)r.ageMs[0] - 30) <= 1 && abs((int)r.ageMs[1] - 15) <= 1);
  CHECK_EQ(r.rangeMm[AHOVER_RANGE_LEFT], s.rangeMm[AHOVER_RANGE_LEFT]);
  /* The platform's contracts share the monitor bytes (bits 6-7). */
  f.contracts.acc[AHOVER_CH_WALL].violated = true;
  f.contracts.lat.violated[AHOVER_CH_FLOOR] = true;
  ahoverHalRecordCore(&r, &f.drone, &f.contracts, f.stepMode, &f.in, &f.cmd, flags, false);
  CHECK_EQ(r.monBits[0], AHOVER_MONBIT_ACCURACY);
  CHECK_EQ(r.monBits[1], AHOVER_MONBIT_LATENCY);
  CHECK_EQ(ahoverHalChannelBits(&f, AHOVER_CH_WALL), AHOVER_MONBIT_ACCURACY);

  /* A preview record says so and carries no setpoint. */
  ahoverHalRecordSnapshot(&r, &s, AHOVER_STATE_IDLE, AHOVER_REASON_NONE);
  ahoverHalRecordCore(&r, &f.drone, NULL, f.stepMode, &f.in, NULL, ahoverHalFlags(&f.drone, false, false, true), true);
  CHECK_EQ(r.inspMode, AHOVER_INSP_MODE_NONE);
  CHECK(r.inspFlags & AHOVER_INSP_PREVIEW);
  CHECK_EQ(r.outMmps[0] | r.outMmps[1] | r.outMmps[2], 0);
}

/* ---- onboard logs of whole flights, for the offline checker ------------- */

/* Fly a model flight and write the memory image the firmware would hold
 * afterwards. tools/insp_check_flight.py --selftest decodes these and must
 * reach the same conclusions as the checks here. */
static void writeFlightLog(const char* path, world_t* w, const ahoverInspParams_t* u, ahoverHalFlight_t* f,
                           flown_t* r, hook_t hook) {
  enum { N0 = 150, N1 = 200 };           /* the firmware's two segments */
  static ahoverRecord_t seg0[N0];
  static ahoverRecord_t seg1[N1];
  ahoverRing_t ring;
  ahoverRingInit(&ring, seg0, N0, seg1, N1);

  recorder = &ring;
  fly(w, f, u, r, 60.0f, hook);
  recorder = NULL;

  ahoverLogMeta_t meta;
  memset(&meta, 0, sizeof(meta));
  meta.flightBuild = 0;
  meta.finalState = AHOVER_STATE_DONE;
  meta.finalReason = (uint8_t)f->reason;
  meta.sampleHz = AHOVER_SAMPLE_HZ;
  ahoverHalLogParams(&f->params, &f->plan, &meta.params);

  static uint8_t image[32 + sizeof(ahoverLogParams_t) + (N0 + N1) * sizeof(ahoverRecord_t)];
  const uint32_t size = ahoverRingImageSize(&ring);
  CHECK_EQ(size, sizeof(image));
  CHECK(ahoverRingReadImage(&ring, &meta, 0, size, image));
  FILE* fp = fopen(path, "wb");
  if (fp) {
    fwrite(image, 1, size, fp);
    fclose(fp);
  } else {
    printf("  (could not write %s)\n", path);
  }
}

/* ---- the landing and the wall -------------------------------------------- */

static float landMaxVy, landVyOnGround;
static uint32_t pushFromLandingMs;

/* Push toward the wall from the moment the landing starts, and watch what the
 * landing asks for. f->cmd is the command of the previous cycle. */
static void hookLanding(world_t* w, ahoverHalFlight_t* f, ahoverHalCycleIn_t* ext, float t) {
  (void)ext;
  (void)t;
  if (f->stepMode != INSP_MODE_LAND) {
    return;
  }
  if (pushFromLandingMs == NEVER) {
    pushFromLandingMs = w->nowMs;
    w->gustFromMs = w->nowMs;
  }
  if (f->cmd.vy > landMaxVy) {
    landMaxVy = f->cmd.vy;
  }
  if (w->z <= 0.0f && f->drone.down_steps > 0 && fabsf(f->cmd.vy) > landVyOnGround) {
    landVyOnGround = fabsf(f->cmd.vy);
  }
}

static void testFlightLandingWall(void) {
  printf("flight: the landing keeps its distance from the wall\n");
  /* The flight of 2026-12-12 15:43 slid toward the wall at about 0.2 m/s, from
   * 0.41 m at the start of the landing to 0.15 m. Other flights saw the
   * reading jump to about 1 m below 0.35 m height. */
  for (int variant = 0; variant < 6; variant++) {
    world_t w;
    worldInit(&w, 1.00f);
    w.gustVy = (variant == 0 || variant == 3) ? 0.0f : (variant == 5) ? -0.20f : 0.20f;   /* 3: the jump alone */
    if (variant == 2 || variant == 3) {
      w.recessBelowZ = 0.35f;
      w.recessM = 0.50f;
    }
    w.vyEstBlind = (variant == 4);
    ahoverInspParams_t u;
    ahoverHalParamsDefault(&u);
    u.cruise = 0.2f;
    u.endX = 1.5f;
    u.missionS = 25.0f;
    ahoverHalFlight_t f;
    flown_t r;
    landMaxVy = landVyOnGround = 0.0f;
    pushFromLandingMs = NEVER;
    fly(&w, &f, &u, &r, 60.0f, hookLanding);
    const float end = w.wallY - w.y;
    CHECK(r.landed && f.reason == AHOVER_REASON_MISSION_COMPLETE);
    CHECK(r.endZ < 0.05f);
    CHECK(landMaxVy == 0.0f);                         /* never toward the wall */
    CHECK(landVyOnGround == 0.0f);                    /* no push while standing */
    CHECK(r.minWall > 0.37f);                         /* 0.2 m/s / gain 2 inside the standoff */
    if (variant == 0 || variant == 3) {
      CHECK(end > 0.47f && end < 0.56f);              /* nor wandering off: no chase after the jump */
    }
    CHECK(r.durationS - r.landStartS < 6.0f);         /* as long as ever */
    CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_PASS);   /* the landing is not under contract */
  }
}

/* ---- contract W: wind ---------------------------------------------------- */

static ahoverWindIn_t windIn(float margin, float pos, float cmd) {
  const ahoverWindIn_t in = { .judged = true,
                              .margin = { margin, 0.5f },
                              .valid = { true, true },
                              .pos = { pos, 0.5f },
                              .cmd = { cmd, 0.0f } };
  return in;
}

/* 1 s of governed flight commanded at @p cmd, the margin closing at @p real
 * and the position estimate seeing @p est. */
static void windSecond(ahoverWindMon_t* m, float cmd, float real, float est, float leanDeg) {
  memset(m, 0, sizeof(*m));
  for (int k = 0; k <= AHOVER_WIND_WINDOW_STEPS; k++) {
    ahoverWindIn_t in = windIn(1.0f - real * 0.1f * (float)k, est * 0.1f * (float)k, cmd);
    m->ch[0].prevCmd = cmd;
    in.rollDeg = leanDeg * 0.6f;
    in.pitchDeg = -leanDeg * 0.8f;
    ahoverWindStep(m, &in);
  }
}

static void testWindMonitor(void) {
  printf("contract W: ratings, movement, position estimate, lean\n");
  ahoverWindMon_t m;

  /* Movement: the bounds of the AirSim contract, over a window. */
  windSecond(&m, 0.20f, 0.20f, 0.20f, 0.0f);
  CHECK(m.ch[0].windows == 1 && m.ch[1].windows == 1 && ahoverWindMoveOk(&m));
  windSecond(&m, 0.20f, 0.20f + AHOVER_WIND_TRACK_OVER_MPS - 0.01f, 0.2f, 0.0f);
  CHECK(ahoverWindMoveOk(&m));
  windSecond(&m, 0.20f, 0.20f + AHOVER_WIND_TRACK_OVER_MPS + 0.01f, 0.2f, 0.0f);
  CHECK(!ahoverWindMoveOk(&m) && m.ch[0].over == 1 && m.ch[0].shortfall == 0 && m.ch[1].over == 0);
  windSecond(&m, 0.20f, 0.20f - AHOVER_WIND_TRACK_SHORT_MPS + 0.01f, 0.2f, 0.0f);
  CHECK(ahoverWindMoveOk(&m));
  windSecond(&m, 0.20f, 0.20f - AHOVER_WIND_TRACK_SHORT_MPS - 0.01f, 0.2f, 0.0f);
  CHECK(!ahoverWindMoveOk(&m) && m.ch[0].shortfall == 1 && m.ch[0].over == 0);

  /* Position estimate: 0.3 m off the ranger. */
  windSecond(&m, 0.0f, 0.0f, AHOVER_WIND_POS_ERR_M - 0.01f, 0.0f);
  CHECK(m.ch[0].posMisses == 0);
  windSecond(&m, 0.0f, 0.0f, AHOVER_WIND_POS_ERR_M + 0.01f, 0.0f);
  CHECK(m.ch[0].posMisses == 1 && ahoverWindMoveOk(&m));

  /* Lean, in any direction. */
  const ahoverWind_t calm = { 0.0f, 0.0f, 0.0f };
  windSecond(&m, 0.0f, 0.0f, 0.0f, AHOVER_WIND_LEAN_MAX_DEG - 0.1f);
  CHECK(m.leanOver == 0 && NEAR(m.leanMaxDeg, AHOVER_WIND_LEAN_MAX_DEG - 0.1f, 0.01f) && ahoverWindKnown(&calm, &m));
  windSecond(&m, 0.0f, 0.0f, 0.0f, AHOVER_WIND_LEAN_MAX_DEG + 0.1f);
  CHECK(m.leanOver == 1 && !ahoverWindKnown(&calm, &m));

  /* An invalid margin, or a step outside governed flight, abandons the window. */
  memset(&m, 0, sizeof(m));
  for (int k = 0; k < 40; k++) {
    ahoverWindIn_t in = windIn(1.0f - 0.05f * (float)k, 0.0f, 0.0f);     /* 0.5 m/s, uncommanded */
    in.valid[0] = (k % 8) != 7;
    ahoverWindStep(&m, &in);
  }
  CHECK(m.ch[0].windows == 0 && m.ch[1].windows == 3);
  memset(&m, 0, sizeof(m));
  for (int k = 0; k < 40; k++) {
    ahoverWindIn_t in = windIn(1.0f - 0.05f * (float)k, 0.0f, 0.0f);
    in.judged = false;
    in.rollDeg = 10.0f;
    ahoverWindStep(&m, &in);
  }
  CHECK(m.ch[0].windows == 0 && m.ch[1].windows == 0 && m.leanOver == 0 && m.ch[0].posMisses == 0);

  /* Ratings: horizontal (position), cross and vertical (movement). */
  const float rated = AHOVER_WIND_RATED_CROSS_MPS;
  ahoverWind_t wd = { 0.0f, -rated, rated };
  CHECK(ahoverWindPosRated(&wd) && ahoverWindMoveRated(&wd));
  wd.along = 0.1f;                                    /* each component inside, the speed not */
  CHECK(!ahoverWindPosRated(&wd) && ahoverWindMoveRated(&wd));
  wd = (ahoverWind_t){ 0.0f, 0.0f, -rated - 0.01f };
  CHECK(ahoverWindPosRated(&wd) && !ahoverWindMoveRated(&wd));
  wd = (ahoverWind_t){ 0.0f, NAN, 0.0f };
  CHECK(!ahoverWindPosRated(&wd) && !ahoverWindMoveRated(&wd));

  /* Parameters: declared wind is limited, defaults to none, and the buffers
   * must leave room for what the movement guarantee allows. */
  insp_params_t p;
  ahoverPlan_t plan;
  ahoverInspParams_t u;
  ahoverHalParamsDefault(&u);
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  CHECK(plan.wind.along == 0.0f && plan.wind.cross == 0.0f && plan.wind.vert == 0.0f);
  CHECK(p.wall.buffer > p.wall.eps + AHOVER_WIND_TRACK_OVER_MPS / p.wall.alpha);
  u.windAlong = -100.0f;
  u.windCross = NAN;
  u.windVert = 1.0f;
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan), 0);
  CHECK(plan.wind.along == -AHOVER_WIND_DECLARED_MAX_MPS && plan.wind.cross == 0.0f && plan.wind.vert == 1.0f);
  ahoverHalParamsDefault(&u);
  u.wBuf = 0.19f;                                     /* < 0.05 + 0.15 */
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_WIND, AHOVER_CFG_WIND);
  ahoverHalParamsDefault(&u);
  u.alpha = 0.5f;                                     /* the same push goes twice as far in */
  CHECK_EQ(ahoverHalBuildParams(&u, &p, &plan) & AHOVER_CFG_WIND, AHOVER_CFG_WIND);
}

static void testFlightWind(void) {
  printf("flight: wind: still air holds; a side wind is noticed; declared above the rating\n");
  world_t w;
  ahoverInspParams_t u;
  ahoverHalFlight_t f;
  flown_t r;

  for (int variant = 0; variant < 5; variant++) {
    worldInit(&w, 1.00f);
    ahoverHalParamsDefault(&u);
    u.cruise = 0.2f;
    u.endX = 1.5f;
    u.missionS = 25.0f;
    uint8_t expect = 0;
    switch (variant) {
      case 1:                                         /* steady push toward the wall, unannounced */
        w.gustFromMs = w.nowMs + 6000;
        w.gustVy = 0.20f;
        expect = AHOVER_WINDBIT_WALL;
        break;
      case 2:                                         /* the position holds, at the price of a lean */
        w.leanDeg = 6.0f;
        expect = AHOVER_WINDBIT_LEAN;
        break;
      case 3:                                         /* announced, above the rating; nothing happens */
        u.windCross = 2.0f;
        expect = AHOVER_WINDBIT_DECLARED;
        break;
      case 4:                                         /* announced, within it */
        u.windCross = AHOVER_WIND_RATED_CROSS_MPS;
        break;
      default:
        break;
    }
    fly(&w, &f, &u, &r, 60.0f, NULL);
    CHECK(r.landed && f.reason == AHOVER_REASON_MISSION_COMPLETE);     /* counted, never acted on */
    CHECK_EQ(ahoverHalWindBits(&f), expect);
    CHECK_EQ(ahoverHalVerdict(&f), expect ? AHOVER_VERDICT_ASSUMPTION : AHOVER_VERDICT_PASS);
    CHECK_EQ(allMonitorBits(&f), 0);
    CHECK(r.minWall > 0.25f);
    CHECK(f.contracts.wind.ch[0].windows >= 5 && f.contracts.wind.ch[1].windows >= 5);
  }
}

static void testFlightLogs(void) {
  printf("flight logs for the offline checker\n");
  world_t w;
  ahoverInspParams_t u;
  ahoverHalFlight_t f;
  flown_t r;

  /* Along the wall to the end: PASS. */
  worldInit(&w, 1.00f);
  ahoverHalParamsDefault(&u);
  u.cruise = 0.3f;
  u.endX = 2.0f;
  u.missionS = 30.0f;
  writeFlightLog("build/sample_flight_pass.raw", &w, &u, &f, &r, NULL);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_PASS);

  /* A steady side wind, declared above the rating: run excluded. */
  worldInit(&w, 1.00f);
  w.gustFromMs = w.nowMs + 5000;
  w.gustVy = 0.20f;
  ahoverHalParamsDefault(&u);
  u.cruise = 0.2f;
  u.endX = 1.5f;
  u.missionS = 30.0f;
  u.windCross = 2.0f;
  writeFlightLog("build/sample_flight_wind.raw", &w, &u, &f, &r, NULL);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);

  /* Pushed into the wall: clearance latched, FAIL. */
  worldInit(&w, 1.20f);
  w.gustFromMs = w.nowMs + 9000;
  w.gustToMs = w.nowMs + 9700;
  w.gustVy = 0.60f;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  writeFlightLog("build/sample_flight_clearance.raw", &w, &u, &f, &r, NULL);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);

  /* Wall reading lost: HOVER, LAND; run excluded. */
  worldInit(&w, 1.60f);
  w.leftLostFromMs = w.nowMs + 4200;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  writeFlightLog("build/sample_flight_lost.raw", &w, &u, &f, &r, NULL);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_ASSUMPTION);

  /* Wall sensor wrong from 8 s on: accuracy latched, hold, land; FAIL. */
  worldInit(&w, 1.20f);
  w.leftErrM = 0.60f;
  w.leftErrFromMs = w.nowMs + 8000;
  ahoverHalParamsDefault(&u);
  u.missionS = 30.0f;
  writeFlightLog("build/sample_flight_accuracy.raw", &w, &u, &f, &r, NULL);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_ACCURACY);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);

  /* One decision 80 ms after its snapshot, at 4.2 s: latency latched; FAIL. */
  worldInit(&w, 1.60f);
  lateAtS = 4.2f;
  lateByMs = 80;
  writeFlightLog("build/sample_flight_latency.raw", &w, &u, &f, &r, hookLateDecision);
  CHECK_EQ(f.reason, AHOVER_REASON_CONTRACT_LATENCY);
  CHECK_EQ(ahoverHalVerdict(&f), AHOVER_VERDICT_FAIL);
}

int main(void) {
  testParams();
  testInputOutput();
  testPreview();
  testRecordOfStep();
  testFlightHold();
  testFlightCruise();
  testFlightStageParams();
  testFlightCorridor();
  testFlightNarrow(2.0f);
  testFlightNarrow(1.5f);
  testFlightA9Refused();
  testFlightWallLost();
  testFlightDriverFrozen();
  testFlightDropout();
  testFlightA6();
  testFlightRetreat();
  testFlightClearance();
  testFlightGovernorFault();
  testFlightNanOutput();
  testFlightAccuracy();
  testFlightLatency();
  testFlightOperatorLand();
  testFlightEnvelope();
  testFlightTakeoffTimeout();
  testFlightLandingWithoutRanger();
  testFlightLandingWall();
  testWindMonitor();
  testFlightWind();
  testFlightLogs();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
