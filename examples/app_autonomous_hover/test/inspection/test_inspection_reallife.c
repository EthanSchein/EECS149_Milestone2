/*
 * Unit tests for the InspectionDrone core (_reallife). Host only, no Webots.
 *   make -f Makefile_reallife test
 */
#include <math.h>
#include <stdio.h>

#include "inspection_drone_reallife.h"

static int failures = 0, checks = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    checks++;                                                          \
    if (!(cond)) {                                                     \
      failures++;                                                      \
      printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
    }                                                                  \
  } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

/* ---------------- Governor ---------------- */
static void test_governor(void) {
  printf("governor\n");
  insp_params_t P = insp_default_params();
  const insp_channel_params_t *w = &P.wall; /* alpha 1, d_min 0.2, buffer 0.3, max_rate 0.3 */
  insp_governor_t g;
  insp_governor_init(&g);

  CHECK(NEAR(insp_governor_step(&g, w, 2.0f, true).cmd, 0.3f));  /* far: full rate */
  CHECK(NEAR(insp_governor_step(&g, w, 0.8f, true).cmd, 0.3f));  /* edge of braking zone */
  CHECK(NEAR(insp_governor_step(&g, w, 0.7f, true).cmd, 0.2f));  /* braking */
  CHECK(NEAR(insp_governor_step(&g, w, 0.5f, true).cmd, 0.0f));  /* standoff: stop */
  CHECK(NEAR(insp_governor_step(&g, w, 0.2f, true).cmd, -0.3f)); /* d_min: back away, clamped */
  CHECK(NEAR(insp_governor_step(&g, w, 0.0f, true).cmd, -0.3f)); /* clamp at -max_retreat */

  /* prev_cmd is the previous step's cmd */
  insp_governor_init(&g);
  insp_governor_out_t a = insp_governor_step(&g, w, 0.7f, true);
  insp_governor_out_t b = insp_governor_step(&g, w, 0.6f, true);
  CHECK(NEAR(b.prev_cmd, a.cmd));

  /* invalid: never close. After closing at +0.3, invalid gives 0. */
  insp_governor_init(&g);
  insp_governor_step(&g, w, 2.0f, true);
  CHECK(NEAR(insp_governor_step(&g, w, 2.0f, false).cmd, 0.0f));
  /* After retreating at -0.3, invalid keeps retreating. */
  insp_governor_init(&g);
  insp_governor_step(&g, w, 0.2f, true);
  CHECK(NEAR(insp_governor_step(&g, w, 9.9f, false).cmd, -0.3f));
}

/* ---------------- Ranger ---------------- */
static void test_ranger(void) {
  printf("ranger\n");
  insp_params_t P = insp_default_params();
  insp_ranger_t r;
  insp_ranger_init(&r);
  insp_ranger_out_t o = insp_ranger_step(&r, &P.wall, 1.0f, 0.0f, 0.0f, true);
  CHECK(o.valid && o.fresh);
  o = insp_ranger_step(&r, &P.wall, 1.0f, 0.0f, 0.05f, true); /* same stamp: not fresh */
  CHECK(!o.fresh && NEAR(o.age, 0.05f));
  o = insp_ranger_step(&r, &P.wall, INSP_RANGE_INVALID_M, 0.1f, 0.1f, true);
  CHECK(!o.valid); /* firmware invalid marker */
  o = insp_ranger_step(&r, &P.wall, 1.95f, 0.2f, 0.2f, true);
  CHECK(!o.valid); /* beyond r_max_used */
  o = insp_ranger_step(&r, &P.wall, 1.0f, 0.3f, 0.3f, false);
  CHECK(!o.valid); /* geometry assumption (yaw/tilt) failed */
}

/* ---------------- Estimator ---------------- */
static insp_margin_out_t feed(insp_margin_channel_t *m, insp_ranger_t *r, const insp_channel_params_t *c, float range,
                              float t) {
  insp_ranger_out_t ro = insp_ranger_step(r, c, range, t, t, true);
  return insp_margin_step(m, &ro, t, 1.0f, 0.0f, t, 0.1f);
}

static void test_estimator(void) {
  printf("estimator\n");
  insp_params_t P = insp_default_params();
  insp_margin_channel_t m;
  insp_ranger_t r;

  /* median helper */
  float v3[3] = {0.5f, 1.5f, 0.6f};
  CHECK(NEAR(insp_median_or_min(v3, 3), 0.6f));
  float v2[2] = {0.7f, 0.5f};
  CHECK(NEAR(insp_median_or_min(v2, 2), 0.5f)); /* 2 samples: smallest */

  /* one +1 m spike is rejected */
  insp_margin_init(&m);
  insp_ranger_init(&r);
  feed(&m, &r, &P.wall, 0.60f, 0.0f);
  feed(&m, &r, &P.wall, 0.60f, 0.1f);
  insp_margin_out_t o = feed(&m, &r, &P.wall, 1.60f, 0.2f);
  CHECK(o.valid && NEAR(o.margin, 0.60f));

  /* dropout: invalid immediately (never close on a dropout) */
  o = feed(&m, &r, &P.wall, INSP_RANGE_INVALID_M, 0.3f);
  CHECK(!o.valid);
  /* recovery after one dropout: valid again */
  o = feed(&m, &r, &P.wall, 0.60f, 0.4f);
  CHECK(o.valid);

  /* stale: no new reading for more than 2T -> invalid, window flushed */
  insp_ranger_out_t ro = insp_ranger_step(&r, &P.wall, 0.60f, 0.4f, 0.65f, true); /* same stamp, 0.25 s later */
  o = insp_margin_step(&m, &ro, 0.4f, 1.0f, 0.0f, 0.65f, 0.1f);
  CHECK(!o.valid);
  CHECK(m.n == 0);

  /* tilt correction: 1 m beam at 60 deg -> 0.5 m */
  insp_margin_init(&m);
  insp_ranger_init(&r);
  ro = insp_ranger_step(&r, &P.floor, 1.0f, 0.0f, 0.0f, true);
  o = insp_margin_step(&m, &ro, 0.0f, cosf(1.0471976f), 0.0f, 0.0f, 0.1f);
  CHECK(NEAR(o.margin, 0.5f));
}

/* ---------------- Monitors ---------------- */
static void test_monitors(void) {
  printf("monitors\n");
  insp_params_t P = insp_default_params();
  const insp_channel_params_t *w = &P.wall;
  insp_monitor_t m;

  /* A correct governor trace never violates. */
  insp_monitor_init(&m);
  insp_governor_t g;
  insp_governor_init(&g);
  for (float margin = 1.5f; margin > 0.21f; margin -= 0.05f) {
    insp_governor_out_t o = insp_governor_step(&g, w, margin, true);
    insp_monitor_step(&m, w, margin, true, o.cmd, o.prev_cmd);
  }
  CHECK(insp_monitor_guarantees_ok(&m));

  /* cap violated: cmd above alpha*(margin - 0.5) */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.6f, true, 0.2f, 0.0f);
  CHECK(m.cap == INSP_VIOLATED);

  /* very close: governor clamps to -max_retreat; that is not a cap violation (10 m/s run 002) */
  insp_monitor_init(&m);
  insp_governor_init(&g);
  insp_governor_out_t go = insp_governor_step(&g, w, 0.15f, true); /* cap -0.35, cmd -0.3 */
  insp_monitor_step(&m, w, 0.15f, true, go.cmd, go.prev_cmd);
  CHECK(m.cap == INSP_OK_SO_FAR);
  /* but retreating slower than max_retreat there is */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.15f, true, -0.1f, 0.0f);
  CHECK(m.cap == INSP_VIOLATED);

  /* rate violated */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 2.0f, true, 0.31f, 0.0f);
  CHECK(m.rate == INSP_VIOLATED);

  /* full rate when far: cmd 0.1 at margin 2.0 violates */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 2.0f, true, 0.1f, 0.0f);
  CHECK(m.full == INSP_VIOLATED);

  /* clearance: margin == d_min violates (strict >) */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.2f, true, -0.3f, 0.0f);
  CHECK(m.clearance == INSP_VIOLATED);

  /* next: one-step lag. Step 0 cannot be judged; at step 1 prev must equal step 0's cmd. */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.7f, true, 0.2f, 0.123f); /* first call: prev not judged */
  CHECK(m.next_prev == INSP_OK_SO_FAR);
  insp_monitor_step(&m, w, 0.6f, true, 0.1f, 0.2f); /* prev == 0.2: ok */
  CHECK(m.next_prev == INSP_OK_SO_FAR);
  insp_monitor_step(&m, w, 0.6f, true, 0.1f, 0.0f); /* prev should be 0.1: violated */
  CHECK(m.next_prev == INSP_VIOLATED);

  /* pause (left the contract modes): `next` restarts, no false alarm on return (15 m/s run 002) */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.7f, true, 0.2f, 0.0f);
  insp_monitor_pause(&m); /* HOVER step: governor moved on to some other cmd */
  insp_monitor_step(&m, w, 0.6f, true, 0.1f, -0.04f); /* prev is HOVER's cmd, not 0.2: not judged */
  CHECK(m.next_prev == INSP_OK_SO_FAR);

  /* G6 proxy counts against the velocity actually sent */
  insp_monitor_init(&m);
  insp_monitor_track(&m, 0.1f, 0.1f, 0.15f);
  insp_monitor_track(&m, 0.4f, 0.0f, 0.15f);
  CHECK(m.track_proxy_misses == 1);

  /* last-sample rule: a single-sample trace never judges `next` */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.7f, true, 0.2f, 0.25f);
  CHECK(m.next_prev == INSP_OK_SO_FAR);

  /* invalid steps are inconclusive, not violations */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.0f, false, 0.0f, 0.0f);
  CHECK(m.inconclusive_steps == 1 && insp_monitor_guarantees_ok(&m));

  /* latched: stays violated */
  insp_monitor_init(&m);
  insp_monitor_step(&m, w, 0.2f, true, -0.3f, 0.0f);
  insp_monitor_step(&m, w, 1.0f, true, 0.3f, -0.3f);
  CHECK(m.clearance == INSP_VIOLATED);
}

/* ---------------- Composed drone: modes ---------------- */
static insp_hal_in_t base_in(float t, float wall, float floor_) {
  insp_hal_in_t in = {0};
  in.t = t;
  in.wall_range_m = wall;
  in.wall_stamp = t;
  in.floor_range_m = floor_;
  in.floor_stamp = t;
  in.vbat = 4.0f;
  in.flow_squal = 200.0f;
  return in;
}

static void test_modes(void) {
  printf("modes\n");
  insp_params_t P = insp_default_params();
  insp_drone_t d;
  insp_hal_out_t out;
  float t = 0.0f;

  /* Takeoff, A9 passes (wall 1.0 >= 0.5, floor 0.8 >= 0.73) -> GOVERNED */
  insp_init(&d, &P, t);
  insp_hal_in_t in = base_in(t, 1.0f, 0.02f);
  insp_step(&d, &in, &out);
  CHECK(d.mode == INSP_MODE_TAKEOFF && out.vz > 0);
  for (int i = 1; i <= 3; i++) {
    t += 0.1f;
    in = base_in(t, 1.0f, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_GOVERNED && d.a9_ok);
  CHECK(NEAR(out.vx, P.cruise_speed) && NEAR(out.vy, 0.3f)); /* far from wall: full rate */

  /* Too close to the wall -> RETREAT, backs away */
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.24f, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_RETREAT && NEAR(out.vy, -0.3f) && NEAR(out.vx, P.cruise_speed)); /* keeps moving */
  /* still at 0.38 m (< retreat_exit_margin 0.4): stays in RETREAT */
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.38f, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_RETREAT);
  /* clear at 0.42 m (>= 0.4, below the 0.5 standoff) -> GOVERNED */
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.42f, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_GOVERNED);

  /* Wall dropout for more than N steps -> HOVER; recovers -> GOVERNED */
  for (int i = 0; i < 5; i++) {
    t += 0.1f;
    in = base_in(t, INSP_RANGE_INVALID_M, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_HOVER && NEAR(out.vx, 0.0f));
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, 0.8f);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_GOVERNED);

  /* Stale floor (stamp frozen) for longer than the hover timeout -> HOVER -> LAND */
  float frozen = t;
  for (int i = 0; i < 40; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, 0.8f);
    in.floor_stamp = frozen;
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_LAND && out.vz < 0);

  /* LAND without the floor ranger: past land_max_time but still climbing (fly-away) -> motors stay on */
  for (int i = 0; i < 100; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, 0.8f);
    in.floor_stamp = frozen;
    in.vz_est = 0.2f;
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_LAND && !out.motors_off);
  /* ... one still step is not a touchdown (vz can cross zero in the air) */
  t += 0.1f;
  in = base_in(t, 0.6f, 0.8f);
  in.floor_stamp = frozen;
  in.vz_est = 0.0f;
  insp_step(&d, &in, &out);
  CHECK(!out.motors_off);
  /* ... still for land_still_steps in a row (touchdown) -> motors off */
  for (int i = 1; i < 10; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, 0.8f);
    in.floor_stamp = frozen;
    in.vz_est = 0.0f;
    insp_step(&d, &in, &out);
  }
  CHECK(out.motors_off);

  /* LAND with the floor ranger: a valid reading near zero -> motors off immediately */
  t += 0.1f;
  insp_init(&d, &P, t);
  d.mode = INSP_MODE_LAND;
  d.mode_since = t;
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, 0.04f);
    in.vz_est = -0.15f;
    insp_step(&d, &in, &out);
  }
  CHECK(out.motors_off);

  /* ... and they stay off if the floor reading then becomes invalid, or reads high */
  for (int i = 0; i < 5; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, i < 3 ? INSP_RANGE_INVALID_M : 0.8f);
    insp_step(&d, &in, &out);
    CHECK(out.motors_off);
  }

  /* Landing keeps its distance from the wall: away from it inside the standoff, never toward it */
  insp_init(&d, &P, t);
  d.mode = INSP_MODE_LAND;
  d.mode_since = t;
  static const struct { float wall, vy; } LANDING[] = {
      {0.50f, 0.0f},                  /* at the standoff */
      {0.45f, -0.1f},                 /* inside it: gain 2 */
      {0.40f, -0.2f},
      {0.30f, -0.3f},                 /* limited to max_retreat */
      {1.00f, -0.3f},                 /* the beam slips under the wall: not believed ... */
      {INSP_RANGE_INVALID_M, -0.3f},  /* ... nor is a lost reading */
      {0.35f, -0.3f},                 /* the wall again */
      {0.40f, -0.2f},
      {0.45f, -0.1f},
  };
  /* The median of 3 follows one reading late; give each value three. */
  for (unsigned k = 0; k < sizeof(LANDING) / sizeof(LANDING[0]); k++) {
    for (int i = 0; i < 3; i++) {
      t += 0.1f;
      in = base_in(t, LANDING[k].wall, 0.4f);
      in.vz_est = -0.15f;
      insp_step(&d, &in, &out);
      CHECK(out.vy <= 0.0f && NEAR(out.vz, -P.land_rate));
    }
    CHECK(NEAR(out.vy, LANDING[k].vy));
  }
  /* Blind, the velocity estimate carries the distance on: 1 s at 0.1 m/s away from the wall */
  for (int i = 0; i < 10; i++) {
    t += 0.1f;
    in = base_in(t, INSP_RANGE_INVALID_M, 0.4f);
    in.vz_est = -0.15f;
    in.vy_est = -0.1f;
    insp_step(&d, &in, &out);
  }
  CHECK(NEAR(d.land_wall, 0.55f) && out.vy == 0.0f);
  /* On the ground it does not push, whatever the wall reads */
  for (int i = 0; i < 3; i++) {
    t += 0.1f;
    in = base_in(t, 0.2f, 0.03f);
    insp_step(&d, &in, &out);
  }
  CHECK(out.vy == 0.0f && d.wall.valid && d.wall.margin < 0.3f);

  /* One false low reading while landing, right after a gap in the data, must not stop the motors */
  insp_init(&d, &P, t);
  d.mode = INSP_MODE_LAND;
  d.mode_since = t;
  for (int i = 0; i < 6; i++) {
    t += 0.1f;
    in = base_in(t, 0.6f, i == 0 ? 0.02f : 0.8f);
    in.vz_est = -0.15f;
    insp_step(&d, &in, &out);
    CHECK(!out.motors_off);
  }

  /* Takeoff with no floor reading: short gap is tolerated, longer -> LAND, never climbs on */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 1.0f, INSP_RANGE_INVALID_M);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(d.mode == INSP_MODE_TAKEOFF);
  in = base_in(t, 1.0f, INSP_RANGE_INVALID_M);
  insp_step(&d, &in, &out);
  CHECK(d.mode == INSP_MODE_LAND && out.vz < 0);

  /* Floor reading lost partway up -> LAND; a lost wall reading alone does not abort the climb */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 12; i++) {
    in = base_in(t, INSP_RANGE_INVALID_M, 0.4f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(d.mode == INSP_MODE_TAKEOFF && out.vz > 0);
  for (int i = 0; i < 4; i++) {
    in = base_in(t, 1.0f, INSP_RANGE_INVALID_M);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(d.mode == INSP_MODE_LAND && out.vz < 0);

  /* A9 fails (wall closer than a9_wall_min = 0.5 m at takeoff) -> REFUSED */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 0.45f, 0.8f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(d.mode == INSP_MODE_REFUSED && d.a9_checked && !d.a9_ok);

  /* A9 at its threshold: 0.5 m to the wall is enough (it used to need D_FREE, 0.85 m) */
  CHECK(NEAR(P.a9_wall_min, 0.5f) && insp_d_free(&P.wall) > 0.8f);
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 0.5f, 0.8f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(d.mode == INSP_MODE_GOVERNED && d.a9_checked && d.a9_ok);

  /* Low battery in flight -> LAND */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 1.0f, 0.8f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  in = base_in(t, 1.0f, 0.8f);
  in.vbat = 3.0f;
  insp_step(&d, &in, &out);
  CHECK(d.mode == INSP_MODE_LAND && d.a6_violated);

  /* Yaw beyond psi_max makes the wall reading invalid (A1) */
  t = 0.0f;
  insp_init(&d, &P, t);
  in = base_in(t, 1.0f, 0.8f);
  in.yaw = 0.5f;
  insp_step(&d, &in, &out);
  CHECK(!d.wall.valid && out.yaw_rate < 0);

  /* Tilt 28 deg (leaning into wind) is still trusted; 40 deg is not */
  t = 0.0f;
  insp_init(&d, &P, t);
  in = base_in(t, 1.0f, 0.8f);
  in.roll = 0.49f;
  insp_step(&d, &in, &out);
  CHECK(d.wall.valid && d.floor.valid);
  t += 0.1f;
  in = base_in(t, 1.0f, 0.8f);
  in.roll = 0.70f;
  insp_step(&d, &in, &out);
  CHECK(!d.wall.valid && !d.floor.valid);

  /* HOVER backs away from a wall last seen inside the standoff, and holds if it was farther */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 1.0f, 0.8f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  for (int i = 0; i < 3; i++) { /* 3 samples so the median moves; last good: wall 0.45, floor 0.6 */
    in = base_in(t, 0.45f, 0.6f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  CHECK(NEAR(d.last_wall_margin, 0.45f) && NEAR(d.last_floor_margin, 0.6f));
  for (int i = 0; i < 5; i++) {
    t += 0.1f;
    in = base_in(t, INSP_RANGE_INVALID_M, INSP_RANGE_INVALID_M);
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_HOVER && NEAR(out.vy, -0.3f) && NEAR(out.vz, 0.0f) && NEAR(out.vx, 0.0f));

  /* End of corridor -> DONE */
  t = 0.0f;
  insp_init(&d, &P, t);
  for (int i = 0; i < 3; i++) {
    in = base_in(t, 1.0f, 0.8f);
    insp_step(&d, &in, &out);
    t += 0.1f;
  }
  in = base_in(t, 1.0f, 0.8f);
  in.x = 9.1f;
  insp_step(&d, &in, &out);
  CHECK(d.mode == INSP_MODE_DONE && NEAR(out.vx, 0.0f));

  /* DONE holds position: pushed back to 8.9 -> flies forward 0.2 m/s; far past -> clamped back */
  t += 0.1f;
  in = base_in(t, 0.5f, 0.5f);
  in.x = 8.9f;
  insp_step(&d, &in, &out);
  CHECK(d.mode == INSP_MODE_DONE && NEAR(out.vx, 0.2f));
  t += 0.1f;
  in = base_in(t, 0.5f, 0.5f);
  in.x = 10.0f;
  insp_step(&d, &in, &out);
  CHECK(NEAR(out.vx, -0.3f));

  /* DONE loses its readings for more than N steps -> HOVER */
  for (int i = 0; i < 5; i++) {
    t += 0.1f;
    in = base_in(t, 0.5f, INSP_RANGE_INVALID_M);
    in.x = 9.1f;
    insp_step(&d, &in, &out);
  }
  CHECK(d.mode == INSP_MODE_HOVER);
}

int main(void) {
  test_governor();
  test_ranger();
  test_estimator();
  test_monitors();
  test_modes();
  printf("\n%d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
