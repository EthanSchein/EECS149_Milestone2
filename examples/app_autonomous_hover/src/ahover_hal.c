/**
 * ahover_hal.c - Hardware adapter for the InspectionDrone core. See ahover_hal.h.
 *
 * Conventions on the two sides:
 *
 *                      core (insp_hal_*)          firmware
 *   angles             rad                        deg (stateEstimate.*)
 *   ranges             m, 32.767 = no reading     mm, 32767 = no target
 *   time               float s                    ms ticks
 *   velocity estimate  body y, world z            world frame x/y/z
 *   +y                 toward the wall            left (the wall is on the left)
 *   yaw rate           rad/s, + = yaw increases   deg/s, + = yaw increases
 *
 * Comparisons are written so that a NaN counts as "out of range".
 */
#include "ahover_hal.h"

#include <math.h>
#include <string.h>

#include "ahover_config.h"
#include "ahover_safety.h"

#define DEG_TO_RAD (3.14159265f / 180.0f)
#define RAD_TO_DEG (180.0f / 3.14159265f)

/* A reading the driver never published: stamp far in the past. */
#define NEVER_STAMP_S (-1000.0f)

/* ------------------------------------------------------------------------ */
/* Parameters                                                                */
/* ------------------------------------------------------------------------ */

void ahoverHalParamsDefault(ahoverInspParams_t* u) {
  const insp_params_t p = insp_default_params();
  u->cruise    = AHOVER_DEFAULT_CRUISE_MPS;
  u->endX      = AHOVER_DEFAULT_END_X_M;
  u->missionS  = AHOVER_DEFAULT_MISSION_S;
  u->doneHoldS = AHOVER_DEFAULT_DONE_HOLD_S;
  u->tkoffH    = p.takeoff_height;
  u->upRate    = p.takeoff_rate;
  u->downRate  = p.land_rate;
  u->alpha     = p.wall.alpha;
  u->wDMin     = p.wall.d_min;
  u->wBuf      = AHOVER_DEFAULT_WALL_BUF_M(p.wall.d_min, p.wall.buffer);
  u->wRate     = p.wall.max_rate;
  u->fDMin     = p.floor.d_min;
  u->fBuf      = p.floor.buffer;
  u->fRate     = p.floor.max_rate;
  u->vMin      = p.v_min;
  u->qMin      = p.q_min;
  u->psiMaxDeg = p.psi_max * RAD_TO_DEG;
  u->windAlong = (float)(AHOVER_CFG_WIND_ALONG_MPS);
  u->windCross = (float)(AHOVER_CFG_WIND_CROSS_MPS);
  u->windVert  = (float)(AHOVER_CFG_WIND_VERT_MPS);
}

static void buildChannel(insp_channel_params_t* c, float alpha, float dMin, float buffer, float rate) {
  /* The core's defaults have equal approach and retreat speeds; keep whatever
   * ratio they have when the approach speed is changed. */
  const float retreatRatio = c->max_retreat / c->max_rate;
  c->alpha       = alpha;
  c->d_min       = ahoverClampOr(dMin, 0.10f, 1.00f, c->d_min);
  c->buffer      = ahoverClampOr(buffer, 0.05f, 1.50f, c->buffer);
  c->max_rate    = ahoverClampOr(rate, 0.05f, 0.50f, c->max_rate);
  c->max_retreat = c->max_rate * retreatRatio;
}

uint8_t ahoverHalBuildParams(const ahoverInspParams_t* u, insp_params_t* p, ahoverPlan_t* plan) {
  ahoverInspParams_t d;
  ahoverHalParamsDefault(&d);
  *p = insp_default_params();
  const float defaultExit = p->retreat_exit_margin;
  /* The measured sensor error (ahover_config.h), in place of the core's. */
  p->wall.eps       = AHOVER_EPS_WALL_M;
  p->floor.eps      = AHOVER_EPS_FLOOR_M;
  p->land_wall_jump = AHOVER_LAND_WALL_JUMP_M;

  p->cruise_speed   = ahoverClampOr(u->cruise, 0.0f, AHOVER_CRUISE_MAX_MPS, d.cruise);
  p->end_x          = ahoverClampOr(u->endX, AHOVER_END_X_MIN_M, AHOVER_END_X_MAX_M, d.endX);
  p->takeoff_height = ahoverClampOr(u->tkoffH, AHOVER_HEIGHT_MIN_M, AHOVER_HEIGHT_MAX_M, d.tkoffH);
  p->takeoff_rate   = ahoverClampOr(u->upRate, AHOVER_RATE_MIN_MPS, AHOVER_RATE_MAX_MPS, d.upRate);
  p->land_rate      = ahoverClampOr(u->downRate, AHOVER_RATE_MIN_MPS, AHOVER_RATE_MAX_MPS, d.downRate);

  const float alpha = ahoverClampOr(u->alpha, 0.2f, 3.0f, d.alpha);
  buildChannel(&p->wall, alpha, u->wDMin, u->wBuf, u->wRate);
  buildChannel(&p->floor, alpha, u->fDMin, u->fBuf, u->fRate);

  p->v_min   = AHOVER_BATTERY_CHECKS ? ahoverClampOr(u->vMin, 3.0f, 3.7f, d.vMin) : 0.0f;   /* 0: never below */
  p->q_min   = ahoverClampOr(u->qMin, 0.0f, 150.0f, d.qMin);
  p->q_from  = AHOVER_FLOW_JUDGED_FROM_M;
  p->q_steps = AHOVER_FLOW_LOW_STEPS;
  p->psi_max = ahoverClampOr(u->psiMaxDeg, 5.0f, 45.0f, d.psiMaxDeg) * DEG_TO_RAD;

  /* RETREAT ends when BOTH margins are back above one exit margin. In RETREAT
   * a channel that is not too close only holds, so the exit margin must lie
   * below the smaller standoff or RETREAT would never end. The core's default
   * (0.4 m) is 2/3 of the way from d_min to the default standoff; keep that
   * proportion for smaller standoffs and never exceed the default. */
  float exitMargin = defaultExit;
  const float wallExit = p->wall.d_min + p->wall.buffer * (2.0f / 3.0f);
  const float floorExit = p->floor.d_min + p->floor.buffer * (2.0f / 3.0f);
  if (wallExit < exitMargin)  { exitMargin = wallExit; }
  if (floorExit < exitMargin) { exitMargin = floorExit; }
  p->retreat_exit_margin = exitMargin;

  plan->heightM    = p->takeoff_height;
  plan->missionS   = ahoverClampOr(u->missionS, AHOVER_MISSION_MIN_S, AHOVER_MISSION_MAX_S, d.missionS);
  plan->ascentMps  = p->takeoff_rate;
  plan->descentMps = p->land_rate;
  plan->cruiseMps  = p->cruise_speed;
  plan->endXM      = p->end_x;
  plan->doneHoldS  = ahoverClampOr(u->doneHoldS, 0.0f, AHOVER_DONE_HOLD_MAX_S, d.doneHoldS);

  const float windMax = AHOVER_WIND_DECLARED_MAX_MPS;
  plan->wind.along = ahoverClampOr(u->windAlong, -windMax, windMax, d.windAlong);
  plan->wind.cross = ahoverClampOr(u->windCross, -windMax, windMax, d.windCross);
  plan->wind.vert  = ahoverClampOr(u->windVert, -windMax, windMax, d.windVert);

  uint8_t bad = 0;
  /* A9 is checked once, when the floor margin first reaches the takeoff
   * height, and needs valid readings with the floor margin beyond its D_FREE
   * and the wall margin at least a9_wall_min (0.5 m). */
  if (!(p->takeoff_height >= insp_d_free(&p->floor))) {
    bad |= AHOVER_CFG_A9_FLOOR;
  }
  /* The wall threshold must lie outside the RETREAT margin (or governed flight
   * could start inside it) and within the trusted range; so must the standoff
   * the governor then settles on. */
  const float wallEntry = p->wall.d_min + p->wall.eps;
  if (!(p->a9_wall_min > wallEntry) || !(p->a9_wall_min + 0.05f <= p->wall.r_max_used) ||
      !(p->wall.d_min + p->wall.buffer + p->wall.eps + 0.05f <= p->wall.r_max_used)) {
    bad |= AHOVER_CFG_A9_WALL;
  }
  if (!(p->wall.buffer >= 2.0f * p->wall.eps)) {
    bad |= AHOVER_CFG_BUFFER_WALL;
  }
  if (!(p->floor.buffer >= 2.0f * p->floor.eps)) {
    bad |= AHOVER_CFG_BUFFER_FLOOR;
  }
  const float floorEntry = p->floor.d_min + p->floor.eps;
  if (!(p->retreat_exit_margin > wallEntry && p->retreat_exit_margin > floorEntry)) {
    bad |= AHOVER_CFG_RETREAT_EXIT;
  }
  if (!(fabsf(p->T * 1000.0f - (float)AHOVER_SAMPLE_PERIOD_MS) < 0.5f)) {
    bad |= AHOVER_CFG_PERIOD;
  }
  /* The sensor contract (AHOVER_ACC_REL_ERR of the true distance) must be at least as strict
   * as the core's absolute error bound eps where the core decides on
   * clearance: at a sensed margin of d_min + eps (RETREAT entry) the error
   * can be rho/(1-rho) of the reading. */
  const float k = AHOVER_ACC_REL_ERR / (1.0f - AHOVER_ACC_REL_ERR);
  if (!(k * wallEntry <= p->wall.eps) || !(k * floorEntry <= p->floor.eps)) {
    bad |= AHOVER_CFG_ACCURACY;
  }
  /* The AirSim proof's condition on the buffer: sensing error plus what the
   * movement guarantee allows beyond the command, in both channels. */
  const float overshoot = AHOVER_WIND_TRACK_OVER_MPS / alpha;
  if (!(p->wall.buffer > p->wall.eps + overshoot) || !(p->floor.buffer > p->floor.eps + overshoot)) {
    bad |= AHOVER_CFG_WIND;
  }
  return bad;
}

/* ------------------------------------------------------------------------ */
/* Input and output                                                          */
/* ------------------------------------------------------------------------ */

/* ms -> s relative to t0. The difference is signed: a reading can predate t0. */
static float relSeconds(uint32_t ms, uint32_t t0Ms) {
  return (float)(int32_t)(ms - t0Ms) * 0.001f;
}

static void fillRange(const ahoverSnapshot_t* s, int idx, uint32_t t0Ms, float* rangeM, float* stamp) {
  if (s->seq == 0 || s->rangeUpdateMs[idx] == 0) {
    /* No sample yet. The firmware's range table starts at 0 mm, which the
     * floor channel would accept as "on the ground": report no reading. */
    *rangeM = INSP_RANGE_INVALID_M;
    *stamp = NEVER_STAMP_S;
    return;
  }
  const uint16_t mm = s->rangeMm[idx];
  /* The driver's "no target" is 32767 mm, which arrives as 32766 after its
   * float round trip; anything beyond the sensor's range is the same thing. */
  *rangeM = (mm > AHOVER_RANGE_MAX_VALID_MM) ? INSP_RANGE_INVALID_M : (float)mm * 0.001f;
  *stamp = relSeconds(s->rangeUpdateMs[idx], t0Ms);
}

void ahoverHalFillInput(const ahoverSnapshot_t* s, uint32_t nowMs, uint32_t t0Ms, float refX, insp_hal_in_t* in) {
  /* Time is the step's own, not the snapshot's: if samples stop arriving the
   * readings must age, so that the core sees them go stale. */
  in->t = relSeconds(nowMs, t0Ms);
  fillRange(s, AHOVER_RANGE_LEFT, t0Ms, &in->wall_range_m, &in->wall_stamp);
  fillRange(s, AHOVER_RANGE_DOWN, t0Ms, &in->floor_range_m, &in->floor_stamp);

  /* Only abs() and cos() of roll and pitch are used, so the firmware's legacy
   * pitch sign does not matter. Yaw is relative to the heading at the
   * estimator reset, i.e. to how the drone was placed before takeoff. */
  in->roll  = s->roll * DEG_TO_RAD;
  in->pitch = s->pitch * DEG_TO_RAD;
  in->yaw   = s->yaw * DEG_TO_RAD;

  in->x = s->x - refX;

  /* stateEstimate.vx/vy are in the world frame; the core compares its body-y
   * command with the body-y velocity. */
  const float cosYaw = cosf(in->yaw);
  const float sinYaw = sinf(in->yaw);
  in->vy_est = -s->vx * sinYaw + s->vy * cosYaw;
  in->vz_est = s->vz;

  in->vbat = s->vbat;
  in->flow_squal = (float)s->flowSqual;
}

static float limit(float v, float max) {
  if (v > max) {
    return max;
  }
  if (v < -max) {
    return -max;
  }
  return v;
}

bool ahoverHalConvertOutput(const insp_hal_out_t* out, ahoverHalCmd_t* cmd) {
  memset(cmd, 0, sizeof(*cmd));
  if (!(isfinite(out->vx) && isfinite(out->vy) && isfinite(out->vz) && isfinite(out->yaw_rate))) {
    return false;   /* zero-velocity hold, motors stay on */
  }
  cmd->vx = limit(out->vx, AHOVER_CMD_MAX_VX_MPS);
  cmd->vy = limit(out->vy, AHOVER_CMD_MAX_VY_MPS);
  cmd->vz = limit(out->vz, AHOVER_CMD_MAX_VZ_MPS);
  cmd->yawRateDps = limit(out->yaw_rate * RAD_TO_DEG, AHOVER_CMD_MAX_YAW_DPS);
  cmd->motorsOff = out->motors_off;
  return true;
}

/* ------------------------------------------------------------------------ */
/* Land request, responses and verdict                                       */
/* ------------------------------------------------------------------------ */

static bool isLanding(insp_mode_t m) {
  return m == INSP_MODE_LAND || m == INSP_MODE_REFUSED;
}

void ahoverHalWatchReset(ahoverHalWatch_t* w) {
  memset(w, 0, sizeof(*w));
  w->prevMode = INSP_MODE_TAKEOFF;
}

bool ahoverHalRequestLand(insp_drone_t* d, ahoverHalWatch_t* w, float now) {
  if (isLanding(d->mode)) {
    return false;
  }
  /* What the core's own (file-local) set_mode() does for LAND. The touchdown
   * counters are only ever advanced in LAND, so they are still zero. */
  d->mode = INSP_MODE_LAND;
  d->mode_since = now;
  /* Not a landing the core chose: ahoverHalAfterStep must not name a cause. */
  w->prevMode = INSP_MODE_LAND;
  return true;
}

void ahoverHalAfterStep(ahoverHalWatch_t* w, const insp_drone_t* d, uint8_t platformBits, float now,
                        const ahoverPlan_t* plan, ahoverHalDecision_t* out) {
  out->landReason = AHOVER_REASON_NONE;
  out->coreReason = AHOVER_REASON_NONE;
  out->holdOutput = false;

  const insp_mode_t mode = d->mode;

  if (isLanding(mode)) {
    if (!isLanding(w->prevMode)) {
      /* The core's three ways into a landing. */
      if (mode == INSP_MODE_REFUSED) {
        out->coreReason = AHOVER_REASON_CONTRACT_A9;
      } else if (d->a6_violated) {
        out->coreReason = AHOVER_REASON_CONTRACT_A6;
      } else {
        out->coreReason = AHOVER_REASON_CONTRACT_SENSING;   /* HOVER timed out, or floor lost in TAKEOFF */
      }
    }
    w->prevMode = mode;
    return;
  }

  if (mode != INSP_MODE_TAKEOFF && !w->airborneSeen) {
    w->airborneSeen = true;
    w->missionStartS = now;
  }
  if (mode == INSP_MODE_DONE) {
    if (!w->inDone) {
      w->inDone = true;
      w->doneSinceS = now;
    }
    w->doneSeen = true;
  } else {
    w->inDone = false;
  }

  const uint8_t bits =
      (uint8_t)(ahoverHalMonitorBits(&d->mon_wall) | ahoverHalMonitorBits(&d->mon_floor) | platformBits);

  if (bits & AHOVER_MONBIT_G5_MASK) {
    /* The governor broke its own contract: its command cannot be trusted. */
    out->landReason = AHOVER_REASON_CONTRACT_GOVERNOR;
    out->holdOutput = true;
  } else if (bits & AHOVER_MONBIT_CLEARANCE) {
    /* Too close on sensed data. The core is already backing away (RETREAT);
     * landing next to the surface would be worse than letting it finish.
     * (Backing away stays safe even if the readings are also suspect.) */
    if (!w->clearanceSeen) {
      w->clearanceSeen = true;
      w->clearanceSinceS = now;
    }
    const bool retreatOverran = (now - w->clearanceSinceS) > (float)AHOVER_CLEARANCE_RETREAT_MAX_MS * 0.001f;
    if (mode != INSP_MODE_RETREAT || retreatOverran) {
      out->landReason = AHOVER_REASON_CONTRACT_CLEARANCE;
    }
  } else if (bits & AHOVER_MONBIT_ACCURACY) {
    /* The margin rests on readings that cannot all be within 10 % of the truth:
     * this step's command was computed from it and is not sent. */
    out->landReason = AHOVER_REASON_CONTRACT_ACCURACY;
    out->holdOutput = true;
  } else if (bits & AHOVER_MONBIT_LATENCY) {
    /* The decision is older than its data's budget: the drone may already be
     * where the command was not meant for. Not sent. */
    out->landReason = AHOVER_REASON_CONTRACT_LATENCY;
    out->holdOutput = true;
  } else if (w->inDone && (now - w->doneSinceS) >= plan->doneHoldS) {
    out->landReason = AHOVER_REASON_MISSION_COMPLETE;
  } else if (w->airborneSeen && (now - w->missionStartS) >= plan->missionS) {
    out->landReason = AHOVER_REASON_MISSION_TIME;
  }

  w->prevMode = mode;
}

ahoverVerdict_t ahoverHalVerdict(const ahoverHalFlight_t* f) {
  const insp_drone_t* d = &f->drone;
  const bool guaranteesOk = insp_monitor_guarantees_ok(&d->mon_wall) && insp_monitor_guarantees_ok(&d->mon_floor) &&
                            !ahoverContractsViolated(&f->contracts);
  /* An accuracy outlier is a reading that broke the 10 % assumption (EA1/EA2),
   * even when the median kept it out of the margin. */
  const bool assumptionsOk = d->a9_ok && !d->a6_violated && d->mon_wall.inconclusive_steps == 0 &&
                             d->mon_floor.inconclusive_steps == 0 && ahoverContractsOutliers(&f->contracts) == 0 &&
                             ahoverWindKnown(&f->plan.wind, &f->contracts.wind) &&
                             ahoverWindMoveOk(&f->contracts.wind);
  if (!guaranteesOk) {
    return AHOVER_VERDICT_FAIL;
  }
  if (!assumptionsOk) {
    return AHOVER_VERDICT_ASSUMPTION;
  }
  if (!f->watch.doneSeen) {
    return AHOVER_VERDICT_INCOMPLETE;
  }
  return AHOVER_VERDICT_PASS;
}

const char* ahoverVerdictName(uint8_t verdict) {
  switch (verdict) {
    case AHOVER_VERDICT_NONE:       return "none";
    case AHOVER_VERDICT_PASS:       return "PASS (sensed data only)";
    case AHOVER_VERDICT_INCOMPLETE: return "INCOMPLETE (did not reach the end)";
    case AHOVER_VERDICT_ASSUMPTION: return "ASSUMPTION VIOLATED (run excluded)";
    case AHOVER_VERDICT_FAIL:       return "FAIL (a guarantee was broken)";
    default:                        return "?";
  }
}

/* ------------------------------------------------------------------------ */
/* Flight cycle                                                              */
/* ------------------------------------------------------------------------ */

void ahoverHalFlightStart(ahoverHalFlight_t* f, const insp_params_t* p, const ahoverPlan_t* plan,
                          const ahoverLimits_t* lim, float refX, float refY, uint32_t nowMs) {
  memset(f, 0, sizeof(*f));
  f->params = *p;
  f->plan = *plan;
  f->limits = *lim;
  f->refX = refX;
  f->refY = refY;
  f->t0Ms = nowMs;
  insp_init(&f->drone, p, 0.0f);
  f->stepMode = f->drone.mode;
  ahoverHalWatchReset(&f->watch);
  ahoverMonitorReset(&f->monitor);
  ahoverContractsReset(&f->contracts);
  f->reason = AHOVER_REASON_NONE;
}

/* The platform's reasons to land all go through here: the first one wins and
 * the core's LAND mode does the landing. */
static void flightRequestLand(ahoverHalFlight_t* f, ahoverReason_t r) {
  if (f->landRequested) {
    return;
  }
  f->landRequested = true;
  f->landingSafety = (r != AHOVER_REASON_MISSION_COMPLETE) && (r != AHOVER_REASON_MISSION_TIME);
  f->reason = r;
  ahoverHalRequestLand(&f->drone, &f->watch, f->in.t);
}

void ahoverHalFlightCycle(ahoverHalFlight_t* f, const ahoverSnapshot_t* s, uint32_t nowMs,
                          const ahoverHalCycleIn_t* ext) {
  ahoverHalFillInput(s, nowMs, f->t0Ms, f->refX, &f->in);
  const uint32_t elapsedMs = (uint32_t)(nowMs - f->t0Ms);

  /* ---- 1. Platform envelope: anything outside it asks the core to land ---- */
  ahoverReason_t r = ahoverMonitorUpdate(&f->monitor, nowMs, s, &f->plan, &f->limits, f->refX, f->refY);
  /* Estimator or controller switched in flight (e.g. by a parameter write). */
  if (r == AHOVER_REASON_NONE && !ext->estimatorOk) {
    r = AHOVER_REASON_WRONG_ESTIMATOR;
  }
  if (r == AHOVER_REASON_NONE && !ext->controllerOk) {
    r = AHOVER_REASON_WRONG_CONTROLLER;
  }
  if (ext->operatorLand) {
    r = AHOVER_REASON_OPERATOR_LAND;
  }
  /* The core's TAKEOFF has no time limit of its own. */
  const uint32_t takeoffLimitMs = (uint32_t)(1000.0f * f->plan.heightM / f->plan.ascentMps) + AHOVER_TAKEOFF_MARGIN_MS;
  if (r == AHOVER_REASON_NONE && f->drone.mode == INSP_MODE_TAKEOFF && elapsedMs > takeoffLimitMs) {
    r = AHOVER_REASON_TAKEOFF_TIMEOUT;
  }
  if (r == AHOVER_REASON_NONE && elapsedMs > AHOVER_MAX_AIRBORNE_MS) {
    r = AHOVER_REASON_MAX_AIRBORNE;
  }
  if (r != AHOVER_REASON_NONE) {
    flightRequestLand(f, r);   /* before the step: this cycle's output is already the descent */
  }

  /* ---- 2. One core step: perception, governors, monitors, mode, actuation ---- */
  /* Like the core's monitors, the platform's judge a step by the mode it
   * started in (a landing asked for above has already set it to LAND). */
  const insp_mode_t modeAtStart = f->drone.mode;
  insp_hal_out_t out;
  insp_step(&f->drone, &f->in, &out);
  f->stepMode = f->drone.mode;
  const uint32_t decisionMs = ext->clockMs ? ext->clockMs() : nowMs;

  /* ---- 2b. The platform's contracts on this step: accuracy, latency ---- */
  const bool judged = (modeAtStart == INSP_MODE_GOVERNED) || (modeAtStart == INSP_MODE_RETREAT);
  ahoverContractsStep(&f->contracts, &f->drone, &f->in, s, decisionMs, judged);
  const uint8_t platformBits = (uint8_t)(ahoverContractsBits(&f->contracts, AHOVER_CH_WALL) |
                                         ahoverContractsBits(&f->contracts, AHOVER_CH_FLOOR));

  /* ---- 3. Responses to the contract monitors, end of mission ---- */
  ahoverHalDecision_t decision;
  ahoverHalAfterStep(&f->watch, &f->drone, platformBits, f->in.t, &f->plan, &decision);
  if (decision.coreReason != AHOVER_REASON_NONE && !f->landRequested) {
    /* The core started its own landing (A9 refused, A6, readings lost). */
    f->landRequested = true;
    f->landingSafety = true;
    f->coreLanded = true;
    f->reason = decision.coreReason;
  }
  if (decision.landReason != AHOVER_REASON_NONE) {
    flightRequestLand(f, decision.landReason);   /* after the step: the descent starts with the next one */
  }

  /* ---- 4. Output ---- */
  if (!ahoverHalConvertOutput(&out, &f->cmd)) {
    flightRequestLand(f, AHOVER_REASON_CONTROL_OUTPUT_INVALID);   /* f->cmd is a zero-velocity hold */
  } else if (decision.holdOutput) {
    memset(&f->cmd, 0, sizeof(f->cmd));
  }

  /* Backstop: the core stops the motors itself on touchdown, at the latest
   * land_max_time plus a still period after the landing started. If it has
   * not, the drone should have been on the ground for seconds. */
  const float backstopS = f->params.land_max_time + (float)f->params.land_still_steps * f->params.T +
                          (float)AHOVER_LAND_BACKSTOP_MARGIN_MS * 0.001f;
  if (isLanding(f->drone.mode) && !f->cmd.motorsOff && (f->in.t - f->drone.mode_since) > backstopS) {
    f->reason = AHOVER_REASON_LAND_TIMEOUT;
    f->landingSafety = true;
    f->cmd.motorsOff = true;
  }

  /* ---- 5. Contract W: what the drone did with the commands it was sent ---- */
  const insp_drone_t* d = &f->drone;
  const ahoverWindIn_t wind = {
    .judged = (f->stepMode == INSP_MODE_GOVERNED) || (f->stepMode == INSP_MODE_RETREAT),
    .rollDeg = s->roll,
    .pitchDeg = s->pitch,
    .margin = { d->wall.margin, d->floor.margin },
    .valid = { d->wall.valid, d->floor.valid },
    .pos = { s->y, -s->z },
    .cmd = { f->cmd.vy, -f->cmd.vz },
  };
  ahoverWindStep(&f->contracts.wind, &wind);
}

/* ------------------------------------------------------------------------ */
/* Telemetry                                                                 */
/* ------------------------------------------------------------------------ */

uint8_t ahoverHalMonitorBits(const insp_monitor_t* m) {
  uint8_t b = 0;
  if (m->cap == INSP_VIOLATED)       { b |= AHOVER_MONBIT_CAP; }
  if (m->rate == INSP_VIOLATED)      { b |= AHOVER_MONBIT_RATE; }
  if (m->full == INSP_VIOLATED)      { b |= AHOVER_MONBIT_FULL; }
  if (m->prev_le == INSP_VIOLATED)   { b |= AHOVER_MONBIT_PREV_LE; }
  if (m->next_prev == INSP_VIOLATED) { b |= AHOVER_MONBIT_NEXT_PREV; }
  if (m->clearance == INSP_VIOLATED) { b |= AHOVER_MONBIT_CLEARANCE; }
  return b;
}

uint8_t ahoverHalChannelBits(const ahoverHalFlight_t* f, ahoverChannel_t ch) {
  const insp_monitor_t* m = (ch == AHOVER_CH_WALL) ? &f->drone.mon_wall : &f->drone.mon_floor;
  return (uint8_t)(ahoverHalMonitorBits(m) | ahoverContractsBits(&f->contracts, ch));
}

uint8_t ahoverHalWindBits(const ahoverHalFlight_t* f) {
  const ahoverWindMon_t* m = &f->contracts.wind;
  const ahoverMoveMon_t* w = &m->ch[AHOVER_CH_WALL];
  const ahoverMoveMon_t* fl = &m->ch[AHOVER_CH_FLOOR];
  uint8_t b = 0;
  if (!ahoverWindPosRated(&f->plan.wind) || !ahoverWindMoveRated(&f->plan.wind)) { b |= AHOVER_WINDBIT_DECLARED; }
  if (m->leanOver != 0)                     { b |= AHOVER_WINDBIT_LEAN; }
  if (w->over != 0 || w->shortfall != 0)    { b |= AHOVER_WINDBIT_WALL; }
  if (fl->over != 0 || fl->shortfall != 0)  { b |= AHOVER_WINDBIT_FLOOR; }
  if (w->posMisses != 0 || fl->posMisses != 0) { b |= AHOVER_WINDBIT_POS; }
  return b;
}

uint8_t ahoverHalFlags(const insp_drone_t* d, bool motorsOff, bool landRequested, bool preview) {
  uint8_t f = 0;
  if (d->wall.valid)   { f |= AHOVER_INSP_WALL_VALID; }
  if (d->floor.valid)  { f |= AHOVER_INSP_FLOOR_VALID; }
  if (d->a9_checked)   { f |= AHOVER_INSP_A9_CHECKED; }
  if (d->a9_ok)        { f |= AHOVER_INSP_A9_OK; }
  if (d->a6_violated)  { f |= AHOVER_INSP_A6_VIOLATED; }
  if (motorsOff)       { f |= AHOVER_INSP_MOTORS_OFF; }
  if (landRequested)   { f |= AHOVER_INSP_LAND_REQ; }
  if (preview)         { f |= AHOVER_INSP_PREVIEW; }
  return f;
}

uint8_t ahoverHalAgeMs(float now, float stamp) {
  const float ms = (now - stamp) * 1000.0f;
  if (!(ms < 255.0f)) {
    return 255;
  }
  return (ms <= 0.0f) ? 0 : (uint8_t)(ms + 0.5f);
}

static int16_t toI16(float v, float scale) {
  if (!isfinite(v)) {
    return INT16_MIN;
  }
  const float scaled = v * scale;
  if (scaled >= 32767.0f) {
    return INT16_MAX;
  }
  if (scaled <= -32767.0f) {
    return -32767;
  }
  return (int16_t)(scaled + ((scaled >= 0.0f) ? 0.5f : -0.5f));
}

void ahoverHalLogParams(const insp_params_t* p, const ahoverPlan_t* plan, ahoverLogParams_t* out) {
  memset(out, 0, sizeof(*out));
  float* v = out->v;
  v[AHOVER_LOG_PARAM_T]                 = p->T;
  v[AHOVER_LOG_PARAM_CRUISE_SPEED]      = p->cruise_speed;
  v[AHOVER_LOG_PARAM_END_X]             = p->end_x;
  v[AHOVER_LOG_PARAM_TAKEOFF_HEIGHT]    = p->takeoff_height;
  v[AHOVER_LOG_PARAM_TAKEOFF_RATE]      = p->takeoff_rate;
  v[AHOVER_LOG_PARAM_LAND_RATE]         = p->land_rate;
  v[AHOVER_LOG_PARAM_MISSION_S]         = plan->missionS;
  v[AHOVER_LOG_PARAM_DONE_HOLD_S]       = plan->doneHoldS;
  v[AHOVER_LOG_PARAM_ALPHA]             = p->wall.alpha;
  v[AHOVER_LOG_PARAM_WALL_D_MIN]        = p->wall.d_min;
  v[AHOVER_LOG_PARAM_WALL_BUFFER]       = p->wall.buffer;
  v[AHOVER_LOG_PARAM_WALL_MAX_RATE]     = p->wall.max_rate;
  v[AHOVER_LOG_PARAM_WALL_MAX_RETREAT]  = p->wall.max_retreat;
  v[AHOVER_LOG_PARAM_WALL_EPS]          = p->wall.eps;
  v[AHOVER_LOG_PARAM_WALL_R_MAX_USED]   = p->wall.r_max_used;
  v[AHOVER_LOG_PARAM_FLOOR_D_MIN]       = p->floor.d_min;
  v[AHOVER_LOG_PARAM_FLOOR_BUFFER]      = p->floor.buffer;
  v[AHOVER_LOG_PARAM_FLOOR_MAX_RATE]    = p->floor.max_rate;
  v[AHOVER_LOG_PARAM_FLOOR_MAX_RETREAT] = p->floor.max_retreat;
  v[AHOVER_LOG_PARAM_FLOOR_EPS]         = p->floor.eps;
  v[AHOVER_LOG_PARAM_FLOOR_R_MAX_USED]  = p->floor.r_max_used;
  v[AHOVER_LOG_PARAM_V_MIN]             = p->v_min;
  v[AHOVER_LOG_PARAM_Q_MIN]             = p->q_min;
  v[AHOVER_LOG_PARAM_PSI_MAX]           = p->psi_max;
  v[AHOVER_LOG_PARAM_THETA_MAX]         = p->theta_max;
  v[AHOVER_LOG_PARAM_RETREAT_EXIT]      = p->retreat_exit_margin;
  v[AHOVER_LOG_PARAM_TRACK_ERR]         = p->track_err;
  v[AHOVER_LOG_PARAM_HOVER_TIMEOUT]     = p->hover_timeout;
  v[AHOVER_LOG_PARAM_A9_WALL]           = p->a9_wall_min;
  v[AHOVER_LOG_PARAM_ACC_REL_ERR]       = AHOVER_ACC_REL_ERR;
  v[AHOVER_LOG_PARAM_ACC_SPEED]         = AHOVER_ACC_SPEED_MPS;
  v[AHOVER_LOG_PARAM_ACC_SLACK]         = AHOVER_ACC_SLACK_M;
  v[AHOVER_LOG_PARAM_LAT_PIPE_MAX]      = (float)AHOVER_LAT_PIPE_MAX_MS * 0.001f;
  v[AHOVER_LOG_PARAM_LAT_E2E_MAX]       = (float)AHOVER_LAT_E2E_MAX_MS * 0.001f;
  v[AHOVER_LOG_PARAM_WIND_ALONG]        = plan->wind.along;
  v[AHOVER_LOG_PARAM_WIND_CROSS]        = plan->wind.cross;
  v[AHOVER_LOG_PARAM_WIND_VERT]         = plan->wind.vert;
  v[AHOVER_LOG_PARAM_WIND_RATED_HORIZ]  = AHOVER_WIND_RATED_HORIZ_MPS;
  v[AHOVER_LOG_PARAM_WIND_RATED_CROSS]  = AHOVER_WIND_RATED_CROSS_MPS;
  v[AHOVER_LOG_PARAM_WIND_RATED_VERT]   = AHOVER_WIND_RATED_VERT_MPS;
  v[AHOVER_LOG_PARAM_WIND_LEAN_MAX]     = AHOVER_WIND_LEAN_MAX_DEG;
  v[AHOVER_LOG_PARAM_WIND_TRACK_OVER]   = AHOVER_WIND_TRACK_OVER_MPS;
  v[AHOVER_LOG_PARAM_WIND_TRACK_SHORT]  = AHOVER_WIND_TRACK_SHORT_MPS;
  v[AHOVER_LOG_PARAM_WIND_POS_ERR]      = AHOVER_WIND_POS_ERR_M;
}

void ahoverHalRecordSnapshot(ahoverRecord_t* r, const ahoverSnapshot_t* s, uint8_t state, uint8_t reason) {
  memset(r, 0, sizeof(*r));
  r->timeMs = s->timeMs;
  r->state = state;
  r->reason = reason;
  r->inspMode = AHOVER_INSP_MODE_NONE;
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    r->rangeMm[i] = s->rangeMm[i];
  }
  r->rangeValid = s->rangeValid;
  r->flowSqual = s->flowSqual;
  r->posMm[0] = toI16(s->x, 1000.0f);
  r->posMm[1] = toI16(s->y, 1000.0f);
  r->posMm[2] = toI16(s->z, 1000.0f);
  r->velMmps[0] = toI16(s->vx, 1000.0f);
  r->velMmps[1] = toI16(s->vy, 1000.0f);
  r->velMmps[2] = toI16(s->vz, 1000.0f);
  r->rpyCdeg[0] = toI16(s->roll, 100.0f);
  r->rpyCdeg[1] = toI16(s->pitch, 100.0f);
  r->rpyCdeg[2] = toI16(s->yaw, 100.0f);
  const float mv = isfinite(s->vbat) ? s->vbat * 1000.0f : 0.0f;
  r->vbatMv = (mv > 0.0f && mv < 65535.0f) ? (uint16_t)mv : 0;
  r->thrustBits = s->thrustBits;
  if (s->thrustBits & AHOVER_THRUST_CMD_VALID) {
    const float t = s->thrustCmd;
    r->thrustCmd = !(t > 0.0f) ? 0 : (t >= 65535.0f ? 65535 : (uint16_t)(t + 0.5f));
  }
  for (int i = 0; i < 4; i++) {
    r->motorPwm[i] = s->motorPwm[i];
  }
}

void ahoverHalRecordCore(ahoverRecord_t* r, const insp_drone_t* d, const ahoverContracts_t* pc, insp_mode_t stepMode,
                         const insp_hal_in_t* in, const ahoverHalCmd_t* cmd, uint8_t flags, bool preview) {
  r->inspMode = preview ? AHOVER_INSP_MODE_NONE : (uint8_t)stepMode;
  r->inspFlags = flags;
  r->marginMm[0] = toI16(d->wall.margin, 1000.0f);
  r->marginMm[1] = toI16(d->floor.margin, 1000.0f);
  r->govCmdMmps[0] = toI16(d->wall_gov.cmd, 1000.0f);
  r->govCmdMmps[1] = toI16(d->floor_gov.cmd, 1000.0f);
  if (cmd) {
    r->outMmps[0] = toI16(cmd->vx, 1000.0f);
    r->outMmps[1] = toI16(cmd->vy, 1000.0f);
    r->outMmps[2] = toI16(cmd->vz, 1000.0f);
  }
  r->monBits[0] = ahoverHalMonitorBits(&d->mon_wall);
  r->monBits[1] = ahoverHalMonitorBits(&d->mon_floor);
  if (pc) {
    r->monBits[0] |= ahoverContractsBits(pc, AHOVER_CH_WALL);
    r->monBits[1] |= ahoverContractsBits(pc, AHOVER_CH_FLOOR);
  }
  r->ageMs[0] = ahoverHalAgeMs(in->t, in->wall_stamp);
  r->ageMs[1] = ahoverHalAgeMs(in->t, in->floor_stamp);
}

/* ------------------------------------------------------------------------ */
/* Preview                                                                   */
/* ------------------------------------------------------------------------ */

void ahoverHalPreviewInit(insp_drone_t* d, const insp_params_t* p, float now) {
  insp_params_t held = *p;
  held.takeoff_height = 1.0e6f;   /* never reached: the core stays in TAKEOFF */
  insp_init(d, &held, now);
}

void ahoverHalPreviewStep(insp_drone_t* d, const insp_hal_in_t* in) {
  insp_hal_out_t ignored;
  insp_step(d, in, &ignored);
  if (d->mode != INSP_MODE_TAKEOFF) {
    /* TAKEOFF gives up when the floor reading is lost; start over. */
    const insp_params_t p = d->p;
    insp_init(d, &p, in->t);
  }
}
