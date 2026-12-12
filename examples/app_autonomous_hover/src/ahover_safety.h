/**
 * ahover_safety.h - Pure platform safety logic: preflight checks, the flight
 * envelope monitor, the failsafe lander and estimator convergence tracking.
 *
 * Every function here is a pure function of its arguments (plus the small
 * state structs passed in), with no firmware or FreeRTOS calls, so it is
 * unit-tested on the host.
 *
 * Three layers watch a flight, each with its own job:
 *   1. the InspectionDrone core (src/inspection/): the assume-guarantee
 *      contracts and their own responses (governors, RETREAT, HOVER, LAND);
 *   2. this file: the envelope the contracts say nothing about (estimator
 *      health, ceiling, corridor, obstacles ahead, operator), whose response
 *      is always "ask the core to land";
 *   3. the firmware's supervisor (tumble, crash, emergency stop, commander
 *      watchdog), which is left untouched.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_config.h"
#include "ahover_types.h"

const char* ahoverStateName(uint8_t state);
const char* ahoverReasonName(uint8_t reason);

/* ------------------------------------------------------------------------ */
/* Limits                                                                    */
/* ------------------------------------------------------------------------ */

typedef struct {
  /* Preflight */
  float vbatTakeoffMin;
  float levelMaxDeg;
  float groundMaxM;
  float clearUpMarginM;
  float originTolXYM;
  float originMinZM;
  float originMaxZM;

  /* Preflight and in flight */
  float clearHorizM;
  uint32_t staleMs;

  /* In flight */
                              uint32_t vbatPersistMs;
  float tiltMaxDeg;           uint32_t tiltPersistMs;
  float clearUpFlightM;       uint32_t clearUpPersistMs;
  float frontLookaheadS;      uint32_t clearHorizPersistMs;
  float ceilingMarginM;       uint32_t ceilingPersistMs;
  float rangeMismatchM;       uint32_t rangeMismatchPersistMs;
  float geofenceM;            uint32_t geofencePersistMs;
  float geofenceBackM;
  float geofenceAheadM;
  float maxSpeedXYMps;
  float maxSpeedZMps;         uint32_t speedPersistMs;
  float monitorMinHeightM;

  /* Estimator health and sensor liveness */
  float varZMax;              uint32_t varZPersistMs;
  float jumpMarginM;
  uint32_t frozenMs;

  /* Horizontal clearance hold (see ahoverClearance_t) */
  uint32_t clearHoldMs;
  float clearReleaseMarginM;

  /* BENCH images only: horizontal clearance is evaluated and reported but
   * not enforced. ahoverLimitsDefault() sets false and flight images never
   * change it (ahover_flight.c). */
  bool horizontalAdvisory;
} ahoverLimits_t;

/** Fill @p lim with the defaults from ahover_config.h. */
void ahoverLimitsDefault(ahoverLimits_t* lim);

/** Copy the user-adjustable limits (runtime params) into @p lim, clamped to
 *  sane ranges. Non-finite values fall back to the defaults. */
void ahoverLimitsApplyParams(ahoverLimits_t* lim, float vbatTakeoff, float clearHorizM,
                             float geofenceM, float varZMax);

/** Clamp a value to [lo, hi]; a non-finite value becomes @p fallback first. */
float ahoverClampOr(float v, float lo, float hi, float fallback);

/* ------------------------------------------------------------------------ */
/* Range helpers                                                             */
/* ------------------------------------------------------------------------ */

/** True if the raw value is a usable measurement (not "no target"). */
bool ahoverRangeRawIsValid(uint16_t mm);

/** True if direction @p idx is clear for at least @p minM. A "no target"
 *  reading counts as clear (nothing within the sensor's range). */
bool ahoverRangeIsClear(const ahoverSnapshot_t* s, int idx, float minM);

/** Bit set (bit i = range index i, front/back/left/right only) of the
 *  horizontal directions with a valid reading closer than @p minM. */
uint8_t ahoverHorizontalBlockedMask(const ahoverSnapshot_t* s, float minM);

/** Clamp of the ahover.clearHoriz param (shared with the diagnostics). */
float ahoverClampClearHoriz(float clearHorizM);

/** In-flight obstacle check: bit set of the directions that are too close.
 *  Front uses the clearance plus the distance covered in the look-ahead time
 *  at the cruise speed; back and right use the plain clearance. The left
 *  sensor is never included: it faces the wall, and the wall channel of the
 *  contracts owns that distance. */
uint8_t ahoverFlightBlockedMask(const ahoverSnapshot_t* s, const ahoverPlan_t* plan, const ahoverLimits_t* lim);

/* ------------------------------------------------------------------------ */
/* Horizontal clearance hold (preflight)                                     */
/* ------------------------------------------------------------------------ */

/** Makes the preflight clearance decision stable without making it less
 *  conservative: a direction becomes blocked on the FIRST sample closer than
 *  the clearance, and is only released after it has read at least
 *  clearance + release margin (or "no target") continuously for the hold
 *  time. Compared with judging each sample alone this can only add blocked
 *  time, never remove it. (Filters that require several consecutive close
 *  readings were rejected: they would also hide real obstacles that only
 *  return a valid echo some of the time.) */
typedef struct {
  bool     hasSeq;
  uint32_t lastSeq;
  uint8_t  rawMask;               /* latest sample only            */
  uint8_t  heldMask;              /* with hold, used by the checks  */
  bool     releasing[4];
  uint32_t releaseSinceMs[4];
} ahoverClearance_t;

void ahoverClearanceReset(ahoverClearance_t* c);

/** Feed one snapshot (repeated snapshots are ignored). Returns heldMask. */
uint8_t ahoverClearanceUpdate(ahoverClearance_t* c, const ahoverSnapshot_t* s, const ahoverLimits_t* lim);

/* ------------------------------------------------------------------------ */
/* Preflight checks                                                          */
/* ------------------------------------------------------------------------ */

#define AHOVER_PF_CALIBRATED        (1u << 0)
#define AHOVER_PF_DECK_FLOW         (1u << 1)
#define AHOVER_PF_DECK_MULTIRANGER  (1u << 2)
#define AHOVER_PF_ESTIMATOR         (1u << 3)
#define AHOVER_PF_CONTROLLER        (1u << 4)
#define AHOVER_PF_SENSOR_FRESH      (1u << 5)
#define AHOVER_PF_ESTIMATE_FINITE   (1u << 6)
#define AHOVER_PF_USB               (1u << 7)
#define AHOVER_PF_BATTERY           (1u << 8)
#define AHOVER_PF_LEVEL             (1u << 9)
#define AHOVER_PF_ON_GROUND         (1u << 10)
#define AHOVER_PF_CLEAR_HORIZONTAL  (1u << 11)
#define AHOVER_PF_SUPERVISOR        (1u << 12)
#define AHOVER_PF_CLEAR_UP          (1u << 13)
#define AHOVER_PF_AT_ORIGIN         (1u << 14)
#define AHOVER_PF_COMMANDER         (1u << 15)
#define AHOVER_PF_ESTIMATOR_VAR     (1u << 16)
#define AHOVER_PF_CONFIG            (1u << 17)

/* Checks that must pass before a START is accepted (ahover_start.h). The up
 * sensor is left to the countdown, where a hand over the drone cancels the
 * start, and to the final checks before arming; the estimate is not yet reset. */
#define AHOVER_PF_GATE_MASK  (AHOVER_PF_CALIBRATED | AHOVER_PF_DECK_FLOW | AHOVER_PF_DECK_MULTIRANGER | \
                              AHOVER_PF_ESTIMATOR | AHOVER_PF_CONTROLLER | AHOVER_PF_SENSOR_FRESH |       \
                              AHOVER_PF_ESTIMATE_FINITE | AHOVER_PF_USB | AHOVER_PF_BATTERY |             \
                              AHOVER_PF_LEVEL | AHOVER_PF_ON_GROUND | AHOVER_PF_CLEAR_HORIZONTAL |       \
                              AHOVER_PF_SUPERVISOR | AHOVER_PF_COMMANDER | AHOVER_PF_CONFIG)

/* Everything, evaluated after the estimator reset has converged, just before
 * arming. */
#define AHOVER_PF_FINAL_MASK (AHOVER_PF_GATE_MASK | AHOVER_PF_CLEAR_UP | AHOVER_PF_AT_ORIGIN | \
                              AHOVER_PF_ESTIMATOR_VAR)

/** Evaluate the checks selected by @p mask. Returns the bit set of FAILED
 *  checks (0 = all selected checks passed). Horizontal clearance fails if the
 *  current sample is blocked OR @p horizHeldMask (from ahoverClearance_t) is
 *  non-zero. Evaluation does not depend on lim->horizontalAdvisory; whether a
 *  failed check is enforced is decided by the caller's mask. */
uint32_t ahoverPreflightEvaluate(const ahoverSnapshot_t* s, const ahoverSystemStatus_t* sys,
                                 const ahoverPlan_t* plan, const ahoverLimits_t* lim,
                                 uint32_t nowMs, uint32_t mask, uint8_t horizHeldMask);

/** Reason code for the highest-priority failed check in @p failed. */
ahoverReason_t ahoverPreflightReason(uint32_t failed);

/* ------------------------------------------------------------------------ */
/* Flight envelope monitor                                                   */
/* ------------------------------------------------------------------------ */

typedef enum {
  AHOVER_MON_STALE = 0,
  AHOVER_MON_ESTIMATE,
  AHOVER_MON_JUMP,
  AHOVER_MON_VARZ,
  AHOVER_MON_UP,
  AHOVER_MON_BATTERY,
  AHOVER_MON_TILT,
  AHOVER_MON_CEILING,
  AHOVER_MON_SPEED,
  AHOVER_MON_GEOFENCE,
  AHOVER_MON_HORIZONTAL,
  AHOVER_MON_MISMATCH,
  AHOVER_MON_RANGER_FROZEN,
  AHOVER_MON_DOWN_FROZEN,
  AHOVER_MON_COUNT
} ahoverMonitorId_t;

/** Per-condition persistence timers, plus the previous sample for checks that
 *  compare consecutive samples (estimate jumps, frozen sensors). A condition
 *  only trips after it has been violated continuously for its persistence
 *  time. */
typedef struct {
  bool     active[AHOVER_MON_COUNT];
  uint32_t sinceMs[AHOVER_MON_COUNT];

  bool     hasPrev;
  uint32_t prevSeq;
  uint32_t prevTimeMs;
  float    prevX, prevY, prevZ;
  uint16_t prevRangeMm[AHOVER_RANGE_COUNT];
  bool     jumpDetected;        /* set for the sample that jumped */
  uint32_t rangerChangeMs;      /* last time a Multi-ranger value changed */
  uint32_t downChangeMs;        /* last time the downward range changed */

  /* Set when the horizontal-obstacle condition tripped while
   * lim->horizontalAdvisory was true (bench diagnostics; not acted upon). */
  bool     horizontalAdvisoryTripped;
} ahoverMonitor_t;

void ahoverMonitorReset(ahoverMonitor_t* m);

/** Evaluate all envelope conditions. Returns AHOVER_REASON_NONE, or the reason
 *  of the highest-priority condition that tripped; the caller responds by
 *  asking the core to land. @p refX / @p refY is the takeoff point. If
 *  lim->horizontalAdvisory is set (bench only), the horizontal-obstacle
 *  condition is recorded in m->horizontalAdvisoryTripped instead of returned. */
ahoverReason_t ahoverMonitorUpdate(ahoverMonitor_t* m, uint32_t nowMs,
                                   const ahoverSnapshot_t* s, const ahoverPlan_t* plan,
                                   const ahoverLimits_t* lim, float refX, float refY);

/* ------------------------------------------------------------------------ */
/* Failsafe lander                                                           */
/* ------------------------------------------------------------------------ */

/** What the sensor task does when the flight task stops running in the air:
 *  a fixed slow descent, then motors off once the downward range has read
 *  "on the ground" for a few samples or a time limit has passed. It uses none
 *  of the flight task's or the core's state. */
typedef struct {
  uint32_t startMs;
  uint32_t maxMs;
  uint8_t  downCount;
  bool     motorsOff;        /* latched */
} ahoverFailsafe_t;

/** @p maxDescentMs: longest time the descent may take (ceiling / descent rate
 *  plus a margin); the motors stop after it whatever the ranger says. */
void ahoverFailsafeStart(ahoverFailsafe_t* f, uint32_t nowMs, uint32_t maxDescentMs);

/** One step per sensor sample. Returns true when the motors must be off
 *  (stays true), false to keep descending. */
bool ahoverFailsafeStep(ahoverFailsafe_t* f, const ahoverSnapshot_t* s, uint32_t nowMs);

/* ------------------------------------------------------------------------ */
/* Kalman convergence                                                        */
/* ------------------------------------------------------------------------ */

/** Same criterion as cflib's reset_estimator.wait_for_position_estimator():
 *  the spread (max - min) of kalman.varPX/varPY/varPZ over a window of samples
 *  must be below a threshold. Samples closer than AHOVER_CONVERGE_SPACING_MS
 *  (less the jitter tolerance) are skipped, and the window must span at least
 *  AHOVER_CONVERGE_WINDOW_MS. Times are the samples' acquisition times. */
typedef struct {
  float    var[3][AHOVER_CONVERGE_SAMPLES];
  uint32_t timeMs[AHOVER_CONVERGE_SAMPLES];
  uint8_t  count;
  uint8_t  head;
  bool     hasLast;
  uint32_t lastMs;
} ahoverConvergence_t;

void ahoverConvergenceReset(ahoverConvergence_t* c);
void ahoverConvergenceAdd(ahoverConvergence_t* c, uint32_t sampleMs, float varPX, float varPY, float varPZ);
bool ahoverConvergenceDone(const ahoverConvergence_t* c, float spread);

/** Spread of one axis (0 PX, 1 PY, 2 PZ) over the samples held; NaN if one of
 *  them is not finite or there is none. */
float ahoverConvergenceSpread(const ahoverConvergence_t* c, int axis);
/** Time between the oldest and the newest sample held. */
uint32_t ahoverConvergenceSpanMs(const ahoverConvergence_t* c);
/** Ring index of the @p i-th sample held, oldest first (i < c->count). */
int ahoverConvergenceIndex(const ahoverConvergence_t* c, int i);

/** What happened to the filter while waiting. */
typedef struct {
  uint32_t elapsedMs;     /* since the filter was reset                       */
  uint32_t flow;          /* measurements fused in that time                  */
  uint32_t tof;
  uint32_t extraResets;   /* resets nobody asked for                          */
} ahoverFusion_t;

/** Why the criterion is not met. For the console only: no decision uses it. */
typedef enum {
  AHOVER_CONV_OK = 0,
  AHOVER_CONV_EXTRA_RESET,
  AHOVER_CONV_FEW_SAMPLES,
  AHOVER_CONV_NOT_FINITE,
  AHOVER_CONV_NO_TOF,
  AHOVER_CONV_NO_FLOW,
  AHOVER_CONV_UNSETTLED,
} ahoverConvCause_t;

ahoverConvCause_t ahoverConvergenceDiagnose(const ahoverConvergence_t* c, float spread, const ahoverFusion_t* f);
const char* ahoverConvergenceCauseName(ahoverConvCause_t cause);

/* The drone is at rest on the floor, judged without the state estimate: the
 * down range, the raw gyro and the levelness. (Whether the motors are off is
 * the caller's to know.) Anything missing or not finite: not at rest. */
bool ahoverAtRest(const ahoverSnapshot_t* s, const ahoverLimits_t* lim);
