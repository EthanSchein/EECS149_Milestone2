/**
 * ahover_safety.c - Pure platform safety logic. See ahover_safety.h.
 *
 * Comparisons are written as `!(value <= limit)` so that a NaN value counts as
 * a violation instead of silently passing.
 */
#include "ahover_safety.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define DEG_TO_RAD (3.14159265f / 180.0f)

/* ------------------------------------------------------------------------ */
/* Names                                                                     */
/* ------------------------------------------------------------------------ */

static const char* const stateNames[] = {
#define AHOVER_X(name, str) str,
  AHOVER_STATE_LIST(AHOVER_X)
#undef AHOVER_X
};

static const char* const reasonNames[] = {
#define AHOVER_X(name, str) str,
  AHOVER_REASON_LIST(AHOVER_X)
#undef AHOVER_X
};

const char* ahoverStateName(uint8_t state) {
  return (state < AHOVER_STATE_COUNT) ? stateNames[state] : "?";
}

const char* ahoverReasonName(uint8_t reason) {
  return (reason < AHOVER_REASON_COUNT) ? reasonNames[reason] : "?";
}

/* ------------------------------------------------------------------------ */
/* Limits and plan                                                           */
/* ------------------------------------------------------------------------ */

void ahoverLimitsDefault(ahoverLimits_t* lim) {
  memset(lim, 0, sizeof(*lim));
  lim->vbatTakeoffMin         = AHOVER_VBAT_TAKEOFF_MIN_V;
  lim->levelMaxDeg            = AHOVER_LEVEL_MAX_DEG;
  lim->groundMaxM             = AHOVER_GROUND_MAX_M;
  lim->clearUpMarginM         = AHOVER_CLEAR_UP_MARGIN_M;
  lim->originTolXYM           = AHOVER_ORIGIN_TOL_XY_M;
  lim->originMinZM            = AHOVER_ORIGIN_MIN_Z_M;
  lim->originMaxZM            = AHOVER_ORIGIN_MAX_Z_M;

  lim->clearHorizM            = AHOVER_CLEAR_HORIZ_M;
  lim->staleMs                = AHOVER_STALE_MS;

  lim->vbatPersistMs          = AHOVER_VBAT_PERSIST_MS;
  lim->tiltMaxDeg             = AHOVER_TILT_MAX_DEG;
  lim->tiltPersistMs          = AHOVER_TILT_PERSIST_MS;
  lim->clearUpFlightM         = AHOVER_CLEAR_UP_FLIGHT_M;
  lim->clearUpPersistMs       = AHOVER_CLEAR_UP_PERSIST_MS;
  lim->frontLookaheadS        = AHOVER_FRONT_LOOKAHEAD_S;
  lim->clearHorizPersistMs    = AHOVER_CLEAR_HORIZ_PERSIST_MS;
  lim->ceilingMarginM         = AHOVER_CEILING_MARGIN_M;
  lim->ceilingPersistMs       = AHOVER_CEILING_PERSIST_MS;
  lim->rangeMismatchM         = AHOVER_RANGE_MISMATCH_M;
  lim->rangeMismatchPersistMs = AHOVER_RANGE_MISMATCH_PERSIST_MS;
  lim->geofenceM              = AHOVER_GEOFENCE_M;
  lim->geofenceBackM          = AHOVER_GEOFENCE_BACK_M;
  lim->geofenceAheadM         = AHOVER_GEOFENCE_AHEAD_M;
  lim->geofencePersistMs      = AHOVER_GEOFENCE_PERSIST_MS;
  lim->maxSpeedXYMps          = AHOVER_MAX_SPEED_XY_MPS;
  lim->maxSpeedZMps           = AHOVER_MAX_SPEED_Z_MPS;
  lim->speedPersistMs         = AHOVER_SPEED_PERSIST_MS;
  lim->monitorMinHeightM      = AHOVER_MONITOR_MIN_HEIGHT_M;
  lim->varZMax                = AHOVER_VARZ_MAX;
  lim->varZPersistMs          = AHOVER_VARZ_PERSIST_MS;
  lim->jumpMarginM            = AHOVER_JUMP_MARGIN_M;
  lim->frozenMs               = AHOVER_FROZEN_MS;
  lim->clearHoldMs            = AHOVER_CLEAR_HOLD_MS;
  lim->clearReleaseMarginM    = AHOVER_CLEAR_RELEASE_MARGIN_M;
  lim->horizontalAdvisory     = false;   /* enforced unless a BENCH image opts out */
}

float ahoverClampOr(float v, float lo, float hi, float fallback) {
  if (!isfinite(v)) {
    v = fallback;
  }
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

void ahoverLimitsApplyParams(ahoverLimits_t* lim, float vbatTakeoff, float clearHorizM,
                             float geofenceM, float varZMax) {
  lim->vbatTakeoffMin = ahoverClampOr(vbatTakeoff, 3.50f, 4.20f, AHOVER_VBAT_TAKEOFF_MIN_V);
  lim->clearHorizM    = ahoverClampClearHoriz(clearHorizM);
  lim->geofenceM      = ahoverClampOr(geofenceM, 0.20f, 3.00f, AHOVER_GEOFENCE_M);
  /* Upper bound well below the post-reset value of 1.0 so a reset is always caught. */
  lim->varZMax        = ahoverClampOr(varZMax, 0.0001f, 0.25f, AHOVER_VARZ_MAX);
}

float ahoverClampClearHoriz(float clearHorizM) {
  return ahoverClampOr(clearHorizM, 0.10f, 2.00f, AHOVER_CLEAR_HORIZ_M);
}

/* ------------------------------------------------------------------------ */
/* Range helpers                                                             */
/* ------------------------------------------------------------------------ */

bool ahoverRangeRawIsValid(uint16_t mm) {
  return mm <= AHOVER_RANGE_MAX_VALID_MM;
}

static bool rangeValid(const ahoverSnapshot_t* s, int idx) {
  return ((s->rangeValid >> idx) & 1u) != 0;
}

static float rangeM(const ahoverSnapshot_t* s, int idx) {
  return (float)s->rangeMm[idx] * 0.001f;
}

bool ahoverRangeIsClear(const ahoverSnapshot_t* s, int idx, float minM) {
  return !rangeValid(s, idx) || rangeM(s, idx) >= minM;
}

uint8_t ahoverHorizontalBlockedMask(const ahoverSnapshot_t* s, float minM) {
  uint8_t mask = 0;
  for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_RIGHT; i++) {
    if (!ahoverRangeIsClear(s, i, minM)) {
      mask |= (uint8_t)(1u << i);
    }
  }
  return mask;
}

static bool horizontalClear(const ahoverSnapshot_t* s, float minM) {
  return ahoverHorizontalBlockedMask(s, minM) == 0;
}

uint8_t ahoverFlightBlockedMask(const ahoverSnapshot_t* s, const ahoverPlan_t* plan, const ahoverLimits_t* lim) {
  /* A NaN cruise speed must not shrink the front clearance. */
  const float cruise = (plan->cruiseMps > 0.0f) ? plan->cruiseMps : 0.0f;
  const float frontM = lim->clearHorizM + cruise * lim->frontLookaheadS;
  uint8_t mask = 0;
  if (!ahoverRangeIsClear(s, AHOVER_RANGE_FRONT, frontM)) {
    mask |= (uint8_t)(1u << AHOVER_RANGE_FRONT);
  }
  if (!ahoverRangeIsClear(s, AHOVER_RANGE_BACK, lim->clearHorizM)) {
    mask |= (uint8_t)(1u << AHOVER_RANGE_BACK);
  }
  if (!ahoverRangeIsClear(s, AHOVER_RANGE_RIGHT, lim->clearHorizM)) {
    mask |= (uint8_t)(1u << AHOVER_RANGE_RIGHT);
  }
  return mask;
}

void ahoverClearanceReset(ahoverClearance_t* c) {
  memset(c, 0, sizeof(*c));
}

uint8_t ahoverClearanceUpdate(ahoverClearance_t* c, const ahoverSnapshot_t* s, const ahoverLimits_t* lim) {
  if (s->seq == 0 || (c->hasSeq && s->seq == c->lastSeq)) {
    return c->heldMask;
  }
  c->hasSeq = true;
  c->lastSeq = s->seq;

  c->rawMask = ahoverHorizontalBlockedMask(s, lim->clearHorizM);
  const float releaseM = lim->clearHorizM + lim->clearReleaseMarginM;

  for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_RIGHT; i++) {
    const uint8_t bit = (uint8_t)(1u << i);
    if (c->rawMask & bit) {
      c->heldMask |= bit;            /* block immediately */
      c->releasing[i] = false;
    } else if (c->heldMask & bit) {
      if (ahoverRangeIsClear(s, i, releaseM)) {
        if (!c->releasing[i]) {
          c->releasing[i] = true;
          c->releaseSinceMs[i] = s->timeMs;
        }
        if ((uint32_t)(s->timeMs - c->releaseSinceMs[i]) >= lim->clearHoldMs) {
          c->heldMask &= (uint8_t)~bit;
          c->releasing[i] = false;
        }
      } else {
        c->releasing[i] = false;     /* within the margin band: stay blocked */
      }
    }
  }
  return c->heldMask;
}

static bool isStale(const ahoverSnapshot_t* s, uint32_t nowMs, uint32_t staleMs) {
  return (s->seq == 0) || ((uint32_t)(nowMs - s->timeMs) > staleMs);
}

/* ------------------------------------------------------------------------ */
/* Preflight                                                                 */
/* ------------------------------------------------------------------------ */

uint32_t ahoverPreflightEvaluate(const ahoverSnapshot_t* s, const ahoverSystemStatus_t* sys,
                                 const ahoverPlan_t* plan, const ahoverLimits_t* lim,
                                 uint32_t nowMs, uint32_t mask, uint8_t horizHeldMask) {
  uint32_t failed = 0;

  if (!sys->calibrated)       { failed |= AHOVER_PF_CALIBRATED; }
  if (!sys->deckFlow)         { failed |= AHOVER_PF_DECK_FLOW; }
  if (!sys->deckMultiranger)  { failed |= AHOVER_PF_DECK_MULTIRANGER; }
  if (!sys->estimatorKalman)  { failed |= AHOVER_PF_ESTIMATOR; }
  if (!sys->controllerPid)    { failed |= AHOVER_PF_CONTROLLER; }

  if (isStale(s, nowMs, lim->staleMs)) { failed |= AHOVER_PF_SENSOR_FRESH; }
  if (!s->estimateFinite)     { failed |= AHOVER_PF_ESTIMATE_FINITE; }
  if (s->usbPower)            { failed |= AHOVER_PF_USB; }

  if (AHOVER_BATTERY_CHECKS && (!(s->vbat >= lim->vbatTakeoffMin) || s->batteryLow)) {
    failed |= AHOVER_PF_BATTERY;
  }

  if (!(fabsf(s->roll) <= lim->levelMaxDeg && fabsf(s->pitch) <= lim->levelMaxDeg)) {
    failed |= AHOVER_PF_LEVEL;
  }

  /* On the ground the flow deck's ToF sees the floor a few cm away. An invalid
   * reading here means a broken/blocked sensor or that the drone is held up. */
  if (!rangeValid(s, AHOVER_RANGE_DOWN) || !(rangeM(s, AHOVER_RANGE_DOWN) <= lim->groundMaxM)) {
    failed |= AHOVER_PF_ON_GROUND;
  }

  if (!horizontalClear(s, lim->clearHorizM) || horizHeldMask != 0) {
    failed |= AHOVER_PF_CLEAR_HORIZONTAL;
  }

  /* The supervisor must be able to arm (state "pre-flight checks passed") or
   * already be armed by us, and must not report tumbled/locked/crashed. */
  if (!(sys->canArm || sys->armed) || sys->tumbled || sys->locked || sys->crashed) {
    failed |= AHOVER_PF_SUPERVISOR;
  }

  if (!ahoverRangeIsClear(s, AHOVER_RANGE_UP, plan->heightM + lim->clearUpMarginM)) {
    failed |= AHOVER_PF_CLEAR_UP;
  }

  /* After kalman.resetEstimation the estimate restarts at (0,0,0); while the
   * drone sits still it must stay close to that. */
  if (!(fabsf(s->x) <= lim->originTolXYM && fabsf(s->y) <= lim->originTolXYM &&
        s->z >= lim->originMinZM && s->z <= lim->originMaxZM)) {
    failed |= AHOVER_PF_AT_ORIGIN;
  }

  /* A client is streaming setpoints: do not start a flight on top of it. */
  if (sys->externalSetpoint) {
    failed |= AHOVER_PF_COMMANDER;
  }

  /* The inspection parameters contradict each other (e.g. a takeoff height
   * from which the initial-clearance assumption A9 can never hold). */
  if (!sys->configOk) {
    failed |= AHOVER_PF_CONFIG;
  }

  /* Height must be well observed (ToF fused) before flying. */
  if (!(s->varZ <= lim->varZMax)) {
    failed |= AHOVER_PF_ESTIMATOR_VAR;
  }

  return failed & mask;
}

ahoverReason_t ahoverPreflightReason(uint32_t failed) {
  static const struct {
    uint32_t bit;
    ahoverReason_t reason;
  } map[] = {
    { AHOVER_PF_CALIBRATED,       AHOVER_REASON_NOT_CALIBRATED },
    { AHOVER_PF_DECK_FLOW,        AHOVER_REASON_DECK_FLOW_MISSING },
    { AHOVER_PF_DECK_MULTIRANGER, AHOVER_REASON_DECK_MULTIRANGER_MISSING },
    { AHOVER_PF_ESTIMATOR,        AHOVER_REASON_WRONG_ESTIMATOR },
    { AHOVER_PF_CONTROLLER,       AHOVER_REASON_WRONG_CONTROLLER },
    { AHOVER_PF_SENSOR_FRESH,     AHOVER_REASON_SENSOR_STALE },
    { AHOVER_PF_ESTIMATE_FINITE,  AHOVER_REASON_ESTIMATE_INVALID },
    { AHOVER_PF_SUPERVISOR,       AHOVER_REASON_SUPERVISOR_NOT_READY },
    { AHOVER_PF_COMMANDER,        AHOVER_REASON_EXTERNAL_SETPOINT },
    { AHOVER_PF_CONFIG,           AHOVER_REASON_CONFIG_INVALID },
    { AHOVER_PF_USB,              AHOVER_REASON_USB_CONNECTED },
    { AHOVER_PF_BATTERY,          AHOVER_REASON_BATTERY_LOW },
    { AHOVER_PF_LEVEL,            AHOVER_REASON_NOT_LEVEL },
    { AHOVER_PF_ON_GROUND,        AHOVER_REASON_NOT_ON_GROUND },
    { AHOVER_PF_CLEAR_HORIZONTAL, AHOVER_REASON_OBSTACLE_HORIZONTAL },
    { AHOVER_PF_CLEAR_UP,         AHOVER_REASON_OBSTACLE_UP },
    { AHOVER_PF_AT_ORIGIN,        AHOVER_REASON_ESTIMATE_NOT_AT_ORIGIN },
    { AHOVER_PF_ESTIMATOR_VAR,    AHOVER_REASON_ESTIMATOR_VARIANCE },
  };

  for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
    if (failed & map[i].bit) {
      return map[i].reason;
    }
  }
  return AHOVER_REASON_NONE;
}

/* ------------------------------------------------------------------------ */
/* Flight envelope monitor                                                   */
/* ------------------------------------------------------------------------ */

void ahoverMonitorReset(ahoverMonitor_t* m) {
  memset(m, 0, sizeof(*m));
}

/* Returns true once @p violated has held continuously for @p persistMs. */
static bool persist(ahoverMonitor_t* m, ahoverMonitorId_t id, bool violated, uint32_t nowMs, uint32_t persistMs) {
  if (!violated) {
    m->active[id] = false;
    return false;
  }
  if (!m->active[id]) {
    m->active[id] = true;
    m->sinceMs[id] = nowMs;
  }
  return (uint32_t)(nowMs - m->sinceMs[id]) >= persistMs;
}

ahoverReason_t ahoverMonitorUpdate(ahoverMonitor_t* m, uint32_t nowMs,
                                   const ahoverSnapshot_t* s, const ahoverPlan_t* plan,
                                   const ahoverLimits_t* lim, float refX, float refY) {
  /* All conditions are evaluated on every call so that each persistence timer
   * stays current; the highest-priority tripped one is reported. */
  bool trip[AHOVER_MON_COUNT];

  /* Conditions that need a valid height reading are skipped near the floor. */
  const bool aboveMin = (s->z >= lim->monitorMinHeightM);

  /* Sample-to-sample checks, evaluated once per new snapshot (the monitor is
   * called faster than the sample rate). */
  if (s->seq != 0 && (!m->hasPrev || s->seq != m->prevSeq)) {
    m->jumpDetected = false;
    if (!m->hasPrev) {
      m->rangerChangeMs = s->timeMs;
      m->downChangeMs = s->timeMs;
    } else {
      const uint32_t dtMs = (uint32_t)(s->timeMs - m->prevTimeMs);
      if (dtMs > 0 && dtMs <= 1000 && s->estimateFinite) {
        const float dx = s->x - m->prevX;
        const float dy = s->y - m->prevY;
        const float dz = s->z - m->prevZ;
        const float maxSpeed = (lim->maxSpeedXYMps > lim->maxSpeedZMps) ? lim->maxSpeedXYMps : lim->maxSpeedZMps;
        const float allowed = lim->jumpMarginM + maxSpeed * (float)dtMs * 0.001f;
        m->jumpDetected = !(sqrtf(dx * dx + dy * dy + dz * dz) <= allowed);
      }

      /* Liveness of the Multi-ranger (5 sensors read by one driver task) and
       * of the downward ToF. "No target" readings never change, so a sample
       * without any valid reading cannot show liveness and is not counted
       * against the sensor. */
      bool rangerChanged = false;
      for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_UP; i++) {
        rangerChanged |= (s->rangeMm[i] != m->prevRangeMm[i]);
      }
      const bool rangerAnyValid = (s->rangeValid & 0x1Fu) != 0;
      if (rangerChanged || !rangerAnyValid) {
        m->rangerChangeMs = s->timeMs;
      }
      const bool downChanged = (s->rangeMm[AHOVER_RANGE_DOWN] != m->prevRangeMm[AHOVER_RANGE_DOWN]);
      if (downChanged || !rangeValid(s, AHOVER_RANGE_DOWN)) {
        m->downChangeMs = s->timeMs;
      }
    }
    m->hasPrev = true;
    m->prevSeq = s->seq;
    m->prevTimeMs = s->timeMs;
    m->prevX = s->x;
    m->prevY = s->y;
    m->prevZ = s->z;
    memcpy(m->prevRangeMm, s->rangeMm, sizeof(m->prevRangeMm));
  }

  trip[AHOVER_MON_STALE] = persist(m, AHOVER_MON_STALE, isStale(s, nowMs, lim->staleMs), nowMs, 0);

  trip[AHOVER_MON_ESTIMATE] = persist(m, AHOVER_MON_ESTIMATE, !s->estimateFinite, nowMs, 0);

  trip[AHOVER_MON_JUMP] = persist(m, AHOVER_MON_JUMP, m->jumpDetected, nowMs, 0);

  trip[AHOVER_MON_VARZ] = persist(m, AHOVER_MON_VARZ, !(s->varZ <= lim->varZMax), nowMs, lim->varZPersistMs);

  /* Hand (or ceiling) above the drone: doubles as the operator's land gesture. */
  trip[AHOVER_MON_UP] = persist(m, AHOVER_MON_UP,
      !ahoverRangeIsClear(s, AHOVER_RANGE_UP, lim->clearUpFlightM), nowMs, lim->clearUpPersistMs);

  /* The voltage threshold belongs to the contracts (A6, insp.vMin). This is
   * the power manager's own low-battery state, as an independent backstop. */
  trip[AHOVER_MON_BATTERY] = persist(m, AHOVER_MON_BATTERY, AHOVER_BATTERY_CHECKS && s->batteryLow, nowMs, lim->vbatPersistMs);

  trip[AHOVER_MON_TILT] = persist(m, AHOVER_MON_TILT,
      !(fabsf(s->roll) <= lim->tiltMaxDeg && fabsf(s->pitch) <= lim->tiltMaxDeg), nowMs, lim->tiltPersistMs);

  trip[AHOVER_MON_CEILING] = persist(m, AHOVER_MON_CEILING,
      !(s->z <= plan->heightM + lim->ceilingMarginM), nowMs, lim->ceilingPersistMs);

  const float speedXY = sqrtf(s->vx * s->vx + s->vy * s->vy);
  trip[AHOVER_MON_SPEED] = persist(m, AHOVER_MON_SPEED,
      !(speedXY <= lim->maxSpeedXYMps && fabsf(s->vz) <= lim->maxSpeedZMps), nowMs, lim->speedPersistMs);

  /* Corridor box in the takeoff frame. The estimator is reset just before
   * takeoff, so its x axis is the heading the drone was placed with: along
   * the wall, if it was placed parallel to it. */
  const float dx = s->x - refX;
  const float dy = s->y - refY;
  const bool inCorridor = (dx >= -lim->geofenceBackM) && (dx <= plan->endXM + lim->geofenceAheadM) &&
                          (fabsf(dy) <= lim->geofenceM);
  trip[AHOVER_MON_GEOFENCE] = persist(m, AHOVER_MON_GEOFENCE, !inCorridor, nowMs, lim->geofencePersistMs);

  trip[AHOVER_MON_HORIZONTAL] = persist(m, AHOVER_MON_HORIZONTAL,
      aboveMin && (ahoverFlightBlockedMask(s, plan, lim) != 0), nowMs, lim->clearHorizPersistMs);

  /* The Kalman filter fuses the downward ToF; a persistent disagreement between
   * the estimate and the tilt-compensated range means one of them is wrong. */
  bool mismatch = false;
  if (aboveMin && rangeValid(s, AHOVER_RANGE_DOWN)) {
    const float tiltComp = cosf(s->roll * DEG_TO_RAD) * cosf(s->pitch * DEG_TO_RAD);
    const float downZ = rangeM(s, AHOVER_RANGE_DOWN) * tiltComp;
    mismatch = !(fabsf(s->z - downZ) <= lim->rangeMismatchM);
  }
  trip[AHOVER_MON_MISMATCH] = persist(m, AHOVER_MON_MISMATCH, mismatch, nowMs, lim->rangeMismatchPersistMs);

  trip[AHOVER_MON_RANGER_FROZEN] = persist(m, AHOVER_MON_RANGER_FROZEN,
      aboveMin && m->hasPrev && (uint32_t)(s->timeMs - m->rangerChangeMs) > lim->frozenMs, nowMs, 0);

  trip[AHOVER_MON_DOWN_FROZEN] = persist(m, AHOVER_MON_DOWN_FROZEN,
      aboveMin && m->hasPrev && (uint32_t)(s->timeMs - m->downChangeMs) > lim->frozenMs, nowMs, 0);

  static const ahoverReason_t reasons[AHOVER_MON_COUNT] = {
    [AHOVER_MON_STALE]      = AHOVER_REASON_SENSOR_STALE,
    [AHOVER_MON_ESTIMATE]   = AHOVER_REASON_ESTIMATE_INVALID,
    [AHOVER_MON_JUMP]       = AHOVER_REASON_ESTIMATE_JUMP,
    [AHOVER_MON_VARZ]       = AHOVER_REASON_ESTIMATOR_VARIANCE,
    [AHOVER_MON_UP]         = AHOVER_REASON_OBSTACLE_UP,
    [AHOVER_MON_BATTERY]    = AHOVER_REASON_BATTERY_LOW,
    [AHOVER_MON_TILT]       = AHOVER_REASON_TILT_EXCESSIVE,
    [AHOVER_MON_CEILING]    = AHOVER_REASON_ALTITUDE_CEILING,
    [AHOVER_MON_SPEED]      = AHOVER_REASON_SPEED_EXCESSIVE,
    [AHOVER_MON_GEOFENCE]   = AHOVER_REASON_GEOFENCE,
    [AHOVER_MON_HORIZONTAL] = AHOVER_REASON_OBSTACLE_HORIZONTAL,
    [AHOVER_MON_MISMATCH]   = AHOVER_REASON_RANGE_MISMATCH,
    [AHOVER_MON_RANGER_FROZEN] = AHOVER_REASON_SENSOR_FROZEN,
    [AHOVER_MON_DOWN_FROZEN]   = AHOVER_REASON_SENSOR_FROZEN,
  };

  /* Bench diagnostics only: record but do not act on side obstacles. */
  if (lim->horizontalAdvisory && trip[AHOVER_MON_HORIZONTAL]) {
    m->horizontalAdvisoryTripped = true;
    trip[AHOVER_MON_HORIZONTAL] = false;
  }

  for (int i = 0; i < AHOVER_MON_COUNT; i++) {
    if (trip[i]) {
      return reasons[i];
    }
  }
  return AHOVER_REASON_NONE;
}

/* ------------------------------------------------------------------------ */
/* Failsafe lander                                                           */
/* ------------------------------------------------------------------------ */

void ahoverFailsafeStart(ahoverFailsafe_t* f, uint32_t nowMs, uint32_t maxDescentMs) {
  memset(f, 0, sizeof(*f));
  f->startMs = nowMs;
  f->maxMs = maxDescentMs;
}

bool ahoverFailsafeStep(ahoverFailsafe_t* f, const ahoverSnapshot_t* s, uint32_t nowMs) {
  if (f->motorsOff) {
    return true;
  }
  const bool down = rangeValid(s, AHOVER_RANGE_DOWN) && (s->rangeMm[AHOVER_RANGE_DOWN] <= AHOVER_FAILSAFE_CUTOFF_MM);
  f->downCount = down ? (uint8_t)(f->downCount + 1u) : 0u;
  if (f->downCount >= AHOVER_FAILSAFE_DOWN_SAMPLES || (uint32_t)(nowMs - f->startMs) > f->maxMs) {
    f->motorsOff = true;
  }
  return f->motorsOff;
}

/* ------------------------------------------------------------------------ */
/* Kalman convergence                                                        */
/* ------------------------------------------------------------------------ */

void ahoverConvergenceReset(ahoverConvergence_t* c) {
  memset(c, 0, sizeof(*c));
}

void ahoverConvergenceAdd(ahoverConvergence_t* c, uint32_t sampleMs, float varPX, float varPY, float varPZ) {
  if (c->hasLast && (uint32_t)(sampleMs - c->lastMs) < AHOVER_CONVERGE_SPACING_MS - AHOVER_CONVERGE_JITTER_MS) {
    return;
  }
  c->hasLast = true;
  c->lastMs = sampleMs;

  c->var[0][c->head] = varPX;
  c->var[1][c->head] = varPY;
  c->var[2][c->head] = varPZ;
  c->timeMs[c->head] = sampleMs;
  c->head = (uint8_t)((c->head + 1) % AHOVER_CONVERGE_SAMPLES);
  if (c->count < AHOVER_CONVERGE_SAMPLES) {
    c->count++;
  }
}

int ahoverConvergenceIndex(const ahoverConvergence_t* c, int i) {
  return (c->head + AHOVER_CONVERGE_SAMPLES - c->count + i) % AHOVER_CONVERGE_SAMPLES;
}

uint32_t ahoverConvergenceSpanMs(const ahoverConvergence_t* c) {
  return (c->count == 0) ? 0u : (uint32_t)(c->lastMs - c->timeMs[ahoverConvergenceIndex(c, 0)]);
}

float ahoverConvergenceSpread(const ahoverConvergence_t* c, int axis) {
  if (c->count == 0) {
    return NAN;
  }
  float lo = INFINITY;
  float hi = -INFINITY;
  for (int i = 0; i < c->count; i++) {
    const float v = c->var[axis][ahoverConvergenceIndex(c, i)];
    if (!isfinite(v)) {
      return NAN;
    }
    lo = (v < lo) ? v : lo;
    hi = (v > hi) ? v : hi;
  }
  return hi - lo;
}

static bool windowFull(const ahoverConvergence_t* c) {
  return c->count == AHOVER_CONVERGE_SAMPLES && ahoverConvergenceSpanMs(c) >= AHOVER_CONVERGE_WINDOW_MS;
}

bool ahoverConvergenceDone(const ahoverConvergence_t* c, float spread) {
  if (!windowFull(c)) {
    return false;
  }
  for (int axis = 0; axis < 3; axis++) {
    if (!(ahoverConvergenceSpread(c, axis) < spread)) {   /* also false for NaN */
      return false;
    }
  }
  return true;
}

ahoverConvCause_t ahoverConvergenceDiagnose(const ahoverConvergence_t* c, float spread, const ahoverFusion_t* f) {
  if (ahoverConvergenceDone(c, spread)) {
    return AHOVER_CONV_OK;
  }
  if (f->extraResets > 0u) {
    return AHOVER_CONV_EXTRA_RESET;
  }
  if (!windowFull(c)) {
    return AHOVER_CONV_FEW_SAMPLES;
  }
  const float px = ahoverConvergenceSpread(c, 0);
  const float py = ahoverConvergenceSpread(c, 1);
  const float pz = ahoverConvergenceSpread(c, 2);
  if (!isfinite(px) || !isfinite(py) || !isfinite(pz)) {
    return AHOVER_CONV_NOT_FINITE;
  }
  /* Vertical velocity is only observed through the ToF, horizontal velocity
   * only through the optical flow. */
  const float seconds = (float)f->elapsedMs * 0.001f;
  if (pz >= spread && (float)f->tof < (float)AHOVER_CONVERGE_TOF_MIN_HZ * seconds) {
    return AHOVER_CONV_NO_TOF;
  }
  if ((px >= spread || py >= spread) && (float)f->flow < (float)AHOVER_CONVERGE_FLOW_MIN_HZ * seconds) {
    return AHOVER_CONV_NO_FLOW;
  }
  return AHOVER_CONV_UNSETTLED;
}

bool ahoverAtRest(const ahoverSnapshot_t* s, const ahoverLimits_t* lim) {
  /* Written so that a NaN fails every comparison. */
  const bool still = fabsf(s->gyroX) <= AHOVER_REST_GYRO_MAX_DPS && fabsf(s->gyroY) <= AHOVER_REST_GYRO_MAX_DPS &&
                     fabsf(s->gyroZ) <= AHOVER_REST_GYRO_MAX_DPS;
  const bool level = fabsf(s->roll) <= lim->levelMaxDeg && fabsf(s->pitch) <= lim->levelMaxDeg;
  return s->seq != 0 && still && level && rangeValid(s, AHOVER_RANGE_DOWN) &&
         s->rangeMm[AHOVER_RANGE_DOWN] <= AHOVER_REST_DOWN_MAX_MM;
}

const char* ahoverConvergenceCauseName(ahoverConvCause_t cause) {
  switch (cause) {
    case AHOVER_CONV_OK:          return "converged";
    case AHOVER_CONV_EXTRA_RESET: return "the filter was reset again while converging";
    case AHOVER_CONV_FEW_SAMPLES: return "too few samples in the window";
    case AHOVER_CONV_NOT_FINITE:  return "a variance is not finite";
    case AHOVER_CONV_NO_TOF:      return "PZ: too few height (ToF) measurements fused";
    case AHOVER_CONV_NO_FLOW:     return "PX/PY: too few optical flow measurements fused";
    case AHOVER_CONV_UNSETTLED:   return "fed normally, but a variance still changes";
    default:                      return "?";
  }
}
