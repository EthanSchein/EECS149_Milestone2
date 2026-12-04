/**
 * ahover_safety.h - Pure safety logic: preflight checks, in-flight monitor and
 * estimator convergence tracking.
 *
 * Every function here is a pure function of its arguments (plus the small
 * state structs passed in), with no firmware or FreeRTOS calls. That keeps the
 * checks unit-testable on the host and gives the planned assume-guarantee /
 * runtime-supervisor work a single place where each condition is defined.
 *
 * Note that these checks are *in addition to* the firmware's own supervisor
 * (tumble, crash, emergency stop, commander watchdog), which is left untouched.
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
  float vbatLandMin;          uint32_t vbatPersistMs;
  float tiltMaxDeg;           uint32_t tiltPersistMs;
  float clearUpFlightM;       uint32_t clearUpPersistMs;
                              uint32_t clearHorizPersistMs;
  float altBandM;             uint32_t altPersistMs;
  float ceilingMarginM;       uint32_t ceilingPersistMs;
  float rangeMismatchM;       uint32_t rangeMismatchPersistMs;
  float geofenceM;            uint32_t geofencePersistMs;
  float maxSpeedXYMps;
  float maxSpeedZMps;         uint32_t speedPersistMs;
                              uint32_t downInvalidPersistMs;
  uint8_t flowSqualMin;       uint32_t flowPersistMs;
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
void ahoverLimitsApplyParams(ahoverLimits_t* lim, float vbatTakeoff, float vbatLand,
                             float clearHorizM, float geofenceM, uint8_t flowSqualMin,
                             float varZMax);

/** Build a flight plan from (possibly user-modified) values, clamped to the
 *  hard bounds in ahover_config.h. Non-finite values fall back to defaults. */
void ahoverPlanMake(ahoverPlan_t* plan, float heightM, float hoverS, float ascentMps, float descentMps);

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

/* Checks that must pass before the start gesture is accepted. The up sensor is
 * excluded (the operator's hand covers it) and the estimate is not yet reset. */
#define AHOVER_PF_GATE_MASK  (AHOVER_PF_CALIBRATED | AHOVER_PF_DECK_FLOW | AHOVER_PF_DECK_MULTIRANGER | \
                              AHOVER_PF_ESTIMATOR | AHOVER_PF_CONTROLLER | AHOVER_PF_SENSOR_FRESH |       \
                              AHOVER_PF_ESTIMATE_FINITE | AHOVER_PF_USB | AHOVER_PF_BATTERY |             \
                              AHOVER_PF_LEVEL | AHOVER_PF_ON_GROUND | AHOVER_PF_CLEAR_HORIZONTAL |       \
                              AHOVER_PF_SUPERVISOR | AHOVER_PF_COMMANDER)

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
/* In-flight monitor                                                         */
/* ------------------------------------------------------------------------ */

typedef enum {
  AHOVER_PHASE_TAKEOFF = 0,  /* altitude band not yet enforced */
  AHOVER_PHASE_HOVER,
} ahoverFlightPhase_t;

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
  AHOVER_MON_ALT_BAND,
  AHOVER_MON_MISMATCH,
  AHOVER_MON_DOWN,
  AHOVER_MON_RANGER_FROZEN,
  AHOVER_MON_DOWN_FROZEN,
  AHOVER_MON_FLOW,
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

/** Evaluate all in-flight conditions. Returns AHOVER_REASON_NONE, or the reason
 *  of the highest-priority condition that tripped. Every tripped condition is
 *  "recoverable": the caller responds with a controlled landing. If
 *  lim->horizontalAdvisory is set (bench only), the horizontal-obstacle
 *  condition is recorded in m->horizontalAdvisoryTripped instead of returned. */
ahoverReason_t ahoverMonitorUpdate(ahoverMonitor_t* m, uint32_t nowMs, ahoverFlightPhase_t phase,
                                   const ahoverSnapshot_t* s, const ahoverPlan_t* plan,
                                   const ahoverLimits_t* lim, float refX, float refY);

/* ------------------------------------------------------------------------ */
/* Kalman convergence                                                        */
/* ------------------------------------------------------------------------ */

/** Same criterion as cflib's reset_estimator.wait_for_position_estimator():
 *  the spread (max - min) of kalman.varPX/varPY/varPZ over a window of samples
 *  must be below a threshold. Samples closer than AHOVER_CONVERGE_SPACING_MS
 *  are skipped, so the window always covers at least 2 s. */
typedef struct {
  float    var[3][AHOVER_CONVERGE_SAMPLES];
  uint8_t  count;
  uint8_t  head;
  bool     hasLast;
  uint32_t lastMs;
} ahoverConvergence_t;

void ahoverConvergenceReset(ahoverConvergence_t* c);
void ahoverConvergenceAdd(ahoverConvergence_t* c, uint32_t nowMs, float varPX, float varPY, float varPZ);
bool ahoverConvergenceDone(const ahoverConvergence_t* c, float spread);
