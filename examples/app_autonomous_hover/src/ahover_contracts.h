/**
 * ahover_contracts.h - The platform's own assume-guarantee contracts: the
 * ones the core (src/inspection/) cannot evaluate, because it never sees their
 * inputs (ground truth; when its input was acquired and its output used).
 *
 * Contracts 1/2: range sensor accuracy, per channel (wall = left Multi-ranger
 * beam, floor = Flow deck ToF). Requirement: |r - d| <= rho * d, rho = 10 % (AHOVER_ACC_REL_ERR),
 * for every valid reading r of a surface at true distance d.
 *
 *   Assumptions validated EXPERIMENTALLY (need ground truth; nothing onboard
 *   can check them):
 *     EA1  the requirement itself, on the surfaces flown over
 *          (HARDWARE_VALIDATION Stages 1 and 5, tools/insp_sensor_accuracy.py)
 *     EA2  the target is a flat, matte, continuous surface
 *   Assumptions monitored at RUNTIME, elsewhere:
 *     A1/A2  reading in range and fresh, tilt <= 35 deg, yaw <= 20 deg (core)
 *     AS     speed along the beam <= AHOVER_ACC_SPEED_MPS (envelope speed limit)
 *   Guarantee monitored at RUNTIME, here:
 *     G1c/G2c  the margin the governor uses is corroborated. Each reading the
 *          core pushes into its 3-sample median window is compared with the
 *          median of the window it joins: if the two cannot both meet the
 *          requirement (given AS and the time between them), it is an
 *          OUTLIER. A single outlier is what the median filter is there to
 *          reject: it is counted (it shows EA1 or EA2 failed for one reading,
 *          so the run's assumptions did not hold), not acted on. When the
 *          majority of the window are outliers, the median itself is one: the
 *          violation is latched.
 *   This check is necessary, not sufficient: a sensor that is consistently
 *   wrong (a constant bias or scale error) passes it. That is why EA1 must be
 *   validated experimentally.
 *
 * Contract L: end-to-end latency, per channel.
 *   publication  the driver published the reading (rangeGetUpdateTick)
 *   acquisition  the sensor task took the snapshot holding it
 *   decision     the core's output for the step that used that snapshot
 *
 *   Assumption validated EXPERIMENTALLY:
 *     AL1  a driver publishes a measurement within one of its own periods of
 *          taking it (Multi-ranger 100 ms, ToF 25 ms). Not observable onboard.
 *   Assumption monitored at RUNTIME, elsewhere:
 *     AL2  a reading is used for at most 2T after its publication (the core's
 *          freshness rule, A1/A2: older margins are invalid)
 *   Guarantees monitored at RUNTIME, here:
 *     GL1  acquisition -> decision <= AHOVER_LAT_PIPE_MAX_MS on every judged step
 *     GL2  publication -> decision <= AHOVER_LAT_E2E_MAX_MS on every judged step
 *          on which the channel's reading is new
 *
 * Contract W: wind, after the AirSim case's VioPositionAccuracy,
 * RatedWindActuationAccuracy and CorridorContainmentKnownConds.
 *   AW   assumption: the wind the operator measured is within the ratings
 *        (position: along^2 + cross^2; movement: cross, vertical).
 *        The drone cannot measure wind. It can only contradict the operator:
 *        a mean lean above AHOVER_WIND_LEAN_MAX_DEG over a window.
 *   G6w  guarantee, per channel and window of AHOVER_WIND_WINDOW_STEPS: the
 *        margin shrinks by the commanded distance, at most SHORT less and at
 *        most OVER more (against the larger of each command and the one
 *        before it).
 *   GP   guarantee, per channel: the position estimate and the ranger agree
 *        on the distance moved since governed flight began.
 *   Judged on the steps whose command came from GOVERNED or RETREAT, with a
 *   valid margin. Counted, never acted on: the governors already answer what
 *   the rangers see. AW or G6w not met: verdict ASSUMPTION VIOLATED, as the
 *   containment argument rests on both. GP is reported only: on this drone
 *   the margins do not come from the position estimate.
 *
 * Accuracy and latency are judged like the core's monitors: on steps that START in GOVERNED or
 * RETREAT. A violation is latched for the rest of the flight. The response
 * (ahover_hal.c): this step's output is not sent (zero-velocity hold), then
 * the core's LAND. Verdict FAIL. Outliers alone: verdict ASSUMPTION VIOLATED.
 *
 * Pure logic, host-testable: no firmware or FreeRTOS calls.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_types.h"
#include "inspection/inspection_drone_reallife.h"

typedef enum {
  AHOVER_CH_WALL = 0,
  AHOVER_CH_FLOOR,
  AHOVER_CH_COUNT
} ahoverChannel_t;

/* Sensor accuracy (G1c / G2c), one channel. */
typedef struct {
  /* The core's median window as it was at the end of the previous step
   * (values, fill, next slot), and for each slot the reading's publication
   * time and whether it was an outlier. Same slot indices as the core's. */
  float val[INSP_MEDIAN_N];
  float stamp[INSP_MEDIAN_N];
  bool  outlier[INSP_MEDIAN_N];
  int   n, head;
  float lastStamp;           /* stamp of the reading at the previous step */
  bool  haveStamp;
  /* Results */
  bool  violated;            /* latched                                     */
  int   outliers;            /* outliers that joined the window on judged steps */
} ahoverAccuracyMon_t;

/* Latency (GL1 / GL2), both channels. */
typedef struct {
  uint32_t lastPubMs[AHOVER_CH_COUNT];  /* publication seen at the previous step */
  bool     violated[AHOVER_CH_COUNT];   /* latched; GL1 sets both              */
  /* The latest step */
  uint32_t pipeMs;                      /* acquisition -> decision             */
  uint32_t e2eMs[AHOVER_CH_COUNT];      /* publication -> decision, 0 = not new */
  /* Largest on a judged step this flight */
  uint32_t pipeMaxMs;
  uint32_t e2eMaxMs[AHOVER_CH_COUNT];
} ahoverLatencyMon_t;

/* Wind (G6w, GP), one channel. Distances toward the surface are positive. */
typedef struct {
  /* The open window */
  float startMargin, cmdSum, capSum;    /* capSum: of max(command, previous command) */
  float prevCmd;
  /* GP's reference: the first judged step */
  float refMargin, refPos;
  uint8_t steps;                        /* commands in the window, 0 = none open */
  bool haveRef;
  /* Results */
  uint16_t windows;
  uint16_t over, shortfall;             /* windows that broke G6w              */
  uint16_t posMisses;                   /* steps that broke GP                 */
  float overMax, shortMax;              /* m/s, worst window                   */
  float posErrMax;                      /* m                                   */
} ahoverMoveMon_t;

typedef struct {
  ahoverMoveMon_t ch[AHOVER_CH_COUNT];
  float rollSum, pitchSum;              /* deg */
  uint8_t leanSteps;
  uint16_t leanOver;                    /* windows whose mean lean contradicts AW */
  float leanMaxDeg;
} ahoverWindMon_t;

/* One step, as the wind monitor sees it. */
typedef struct {
  bool  judged;                         /* the command came from GOVERNED or RETREAT */
  float rollDeg, pitchDeg;
  float margin[AHOVER_CH_COUNT];
  bool  valid[AHOVER_CH_COUNT];
  float pos[AHOVER_CH_COUNT];           /* position estimate, + toward the surface */
  float cmd[AHOVER_CH_COUNT];           /* velocity sent, + toward the surface */
} ahoverWindIn_t;

typedef struct {
  ahoverAccuracyMon_t acc[AHOVER_CH_COUNT];
  ahoverLatencyMon_t lat;
  ahoverWindMon_t wind;
} ahoverContracts_t;

void ahoverContractsReset(ahoverContracts_t* c);

/** Call once per flight cycle, right after insp_step().
 *  @p d, @p in    the core after its step, and the input it stepped on
 *  @p s           the snapshot that input was made from (acquisition and
 *                 publication times)
 *  @p decisionMs  when the core's output existed (same clock as s->timeMs)
 *  @p judged      the step started in GOVERNED or RETREAT */
void ahoverContractsStep(ahoverContracts_t* c, const insp_drone_t* d, const insp_hal_in_t* in,
                         const ahoverSnapshot_t* s, uint32_t decisionMs, bool judged);

/** AHOVER_MONBIT_ACCURACY / AHOVER_MONBIT_LATENCY of one channel. */
uint8_t ahoverContractsBits(const ahoverContracts_t* c, ahoverChannel_t ch);

/** Any platform guarantee latched (either channel). */
bool ahoverContractsViolated(const ahoverContracts_t* c);

/** Outliers on judged steps, both channels. */
int ahoverContractsOutliers(const ahoverContracts_t* c);

/** AW for the declared wind: within the rating of the position estimate /
 *  of the movement. Non-finite values are not. */
bool ahoverWindPosRated(const ahoverWind_t* wind);
bool ahoverWindMoveRated(const ahoverWind_t* wind);

/** AW as a whole: declared within every rating, and not contradicted in flight. */
bool ahoverWindKnown(const ahoverWind_t* wind, const ahoverWindMon_t* m);

/** G6w held in every window of both channels. */
bool ahoverWindMoveOk(const ahoverWindMon_t* m);

/** Call once per flight cycle, after the command to send is final. */
void ahoverWindStep(ahoverWindMon_t* m, const ahoverWindIn_t* in);

/* ------------------------------------------------------------------------ */
/* The pieces, exposed for the unit tests                                    */
/* ------------------------------------------------------------------------ */

/** True if readings @p a and @p b (m), taken @p dtS apart, can both be within
 *  AHOVER_ACC_REL_ERR of the true distance of a surface moving at most
 *  AHOVER_ACC_SPEED_MPS along the beam. Non-finite values do not agree. */
bool ahoverAccuracyAgree(float a, float b, float dtS);

void ahoverAccuracyReset(ahoverAccuracyMon_t* m);

/** @p est  the core's estimator of this channel after the step
 *  @p stamp      the stamp of this step's reading (insp_hal_in_t)
 *  @p marginValid the core's margin of this channel is valid at this step */
void ahoverAccuracyStep(ahoverAccuracyMon_t* m, const insp_margin_channel_t* est, float stamp, bool marginValid,
                        bool judged);

void ahoverLatencyReset(ahoverLatencyMon_t* m);

/** @p pubMs  publication time of each channel's reading (0 = never published) */
void ahoverLatencyStep(ahoverLatencyMon_t* m, uint32_t acqMs, const uint32_t pubMs[AHOVER_CH_COUNT],
                       uint32_t decisionMs, bool judged);
