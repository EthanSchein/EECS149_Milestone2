/**
 * ahover_hal.h - Hardware adapter between the platform and the InspectionDrone
 * core (src/inspection/, from the simulation repository; README section 2).
 *
 * The core talks to its platform only through insp_hal_in_t / insp_hal_out_t.
 * In Webots a simulated HAL filled and consumed them; this file does the same
 * for the real drone, and adds the decisions the simulation left to its test
 * harness:
 *
 *   parameters   insp_default_params() + the "insp" runtime params, clamped
 *                and checked for consistency;
 *   input        sensor snapshot -> insp_hal_in_t (units, frames, time base,
 *                and the "no reading yet" case);
 *   output       insp_hal_out_t -> body velocity command, with a last sanity
 *                check;
 *   land request the core has no "land now" input, so the platform's reasons
 *                to land (operator, envelope, end of mission) enter here;
 *   contracts    the platform's own contracts, which the core cannot see:
 *                sensor accuracy and end-to-end latency (ahover_contracts.h);
 *   responses    what to do when a contract monitor latches a violation, and
 *                why the core started landing by itself;
 *   verdict      the simulation's end-of-run verdict, on sensed data only;
 *   flight cycle all of the above in the order they run in the air, as one
 *                function, so that host tests fly the same code as the drone.
 *
 * Pure logic, host-testable: no firmware or FreeRTOS calls.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_contracts.h"
#include "ahover_ringlog.h"
#include "ahover_safety.h"
#include "ahover_types.h"
#include "inspection/inspection_drone_reallife.h"

/* ------------------------------------------------------------------------ */
/* Parameters                                                                */
/* ------------------------------------------------------------------------ */

/* Runtime-adjustable values (param group "insp"). Everything not listed here
 * keeps the core's default from insp_default_params(). */
typedef struct {
  /* Mission (platform defaults, see ahover_config.h) */
  float cruise;      /* m/s forward along the wall                           */
  float endX;        /* m, distance at which the core enters DONE            */
  float missionS;    /* s after takeoff before the platform lands            */
  float doneHoldS;   /* s to hold the end position before landing            */
  /* Core */
  float tkoffH;      /* m, floor margin at which takeoff ends                */
  float upRate;      /* m/s takeoff rate                                     */
  float downRate;    /* m/s landing rate                                     */
  float alpha;       /* 1/s governor gain, both channels                     */
  float wDMin;       /* m, wall: clearance that must never be reached        */
  float wBuf;        /* m, wall: standoff = wDMin + wBuf                     */
  float wRate;       /* m/s, wall: fastest approach (and retreat)            */
  float fDMin;       /* m, floor                                             */
  float fBuf;        /* m, floor                                             */
  float fRate;       /* m/s, floor                                           */
  float vMin;        /* V, A6 battery                                        */
  float qMin;        /* A6 flow quality (motion.squal)                       */
  float psiMaxDeg;   /* deg, A1: largest yaw at which the wall beam is trusted */
  /* The wind of this flight, measured by the operator (contract W), m/s */
  float windAlong;   /* along the wall                                       */
  float windCross;   /* + toward the wall                                    */
  float windVert;
} ahoverInspParams_t;

/* Consistency problems found by ahoverHalBuildParams (log insp.cfgBits). Any
 * of them blocks the start (AHOVER_PF_CONFIG). */
#define AHOVER_CFG_A9_FLOOR      (1u << 0)  /* takeoff height below the floor's D_FREE: A9 can never hold  */
#define AHOVER_CFG_A9_WALL       (1u << 1)  /* wall A9 threshold not above the RETREAT entry (d_min + eps),
                                               or it or the standoff beyond the longest trusted reading   */
#define AHOVER_CFG_BUFFER_WALL   (1u << 2)  /* wall buffer below 2 x eps: RETREAT would start at the standoff */
#define AHOVER_CFG_BUFFER_FLOOR  (1u << 3)  /* same for the floor                                          */
#define AHOVER_CFG_RETREAT_EXIT  (1u << 4)  /* RETREAT exit margin not above both RETREAT entry margins    */
#define AHOVER_CFG_PERIOD        (1u << 5)  /* core step period differs from the platform's sample period  */
#define AHOVER_CFG_ACCURACY      (1u << 6)  /* 10 % accuracy does not imply the core's eps at the RETREAT
                                               entry margin (d_min + eps), on either channel              */
#define AHOVER_CFG_WIND          (1u << 7)  /* a buffer not above eps + AHOVER_WIND_TRACK_OVER_MPS/alpha: the
                                               containment argument (contract W) does not close            */

/** Platform mission defaults plus the core's own defaults. */
void ahoverHalParamsDefault(ahoverInspParams_t* u);

/** Build the core parameters and the platform's flight envelope from @p u.
 *  Values are clamped to their bounds; non-finite ones fall back to the
 *  defaults. Returns the AHOVER_CFG_* bits that are wrong (0 = consistent). */
uint8_t ahoverHalBuildParams(const ahoverInspParams_t* u, insp_params_t* p, ahoverPlan_t* plan);

/* ------------------------------------------------------------------------ */
/* Input and output                                                          */
/* ------------------------------------------------------------------------ */

/** Fill the core's input for the step at @p nowMs.
 *  @p t0Ms  origin of the core's time base (so float seconds stay precise);
 *  @p refX  estimator x at takeoff: the core's x is the distance flown.
 *  A direction the driver never published is reported as "no reading". */
void ahoverHalFillInput(const ahoverSnapshot_t* s, uint32_t nowMs, uint32_t t0Ms, float refX, insp_hal_in_t* in);

/* Body-frame velocity command for the firmware's commander: x forward, y left
 * (toward the wall), z up, yaw rate counter-clockwise positive. */
typedef struct {
  float vx, vy, vz;    /* m/s   */
  float yawRateDps;    /* deg/s */
  bool  motorsOff;
} ahoverHalCmd_t;

/** Convert the core's output. Returns false if it is not finite; @p cmd is
 *  then a zero-velocity hold and the caller must land. Values are limited to
 *  the AHOVER_CMD_MAX_* bounds. */
bool ahoverHalConvertOutput(const insp_hal_out_t* out, ahoverHalCmd_t* cmd);

/* ------------------------------------------------------------------------ */
/* Land request, responses and verdict                                       */
/* ------------------------------------------------------------------------ */

/* What the platform remembers about the flight between core steps. */
typedef struct {
  insp_mode_t prevMode;
  bool  airborneSeen;        /* the core left TAKEOFF at least once          */
  float missionStartS;
  bool  inDone;
  bool  doneSeen;            /* the core reached DONE at least once          */
  float doneSinceS;
  bool  clearanceSeen;       /* the sensed clearance guarantee has latched   */
  float clearanceSinceS;
} ahoverHalWatch_t;

void ahoverHalWatchReset(ahoverHalWatch_t* w);

/** Make the core land: the equivalent of its own set_mode(LAND). The core's
 *  LAND mode needs neither ranger (fixed slow descent, motors off on
 *  touchdown), so it is the one landing used for every reason. No effect if
 *  the core is already landing. Returns true if the mode changed. */
bool ahoverHalRequestLand(insp_drone_t* d, ahoverHalWatch_t* w, float now);

typedef struct {
  /* The platform must ask the core to land now (NONE = nothing to do). */
  ahoverReason_t landReason;
  /* The core started landing by itself in this step: why (NONE = it did not). */
  ahoverReason_t coreReason;
  /* Do not send this step's output; hold zero velocity instead. Set when a
   * governor guarantee broke, since that output is the suspect. */
  bool holdOutput;
} ahoverHalDecision_t;

/** Call after every insp_step() of a flight. Applies the response policy, in
 *  this order of precedence:
 *
 *   G5 (cap, rate, full, prev, next) latched   land now, hold this output
 *   G9 sensed clearance latched                let RETREAT finish (bounded),
 *                                              then land
 *   G1c/G2c sensor accuracy latched            land now, hold this output
 *   GL latency latched                         land now, hold this output
 *   DONE held for plan->doneHoldS              land (mission complete)
 *   plan->missionS since the end of takeoff    land (mission time)
 *
 *  @p platformBits are the platform contracts' AHOVER_MONBIT_ACCURACY /
 *  _LATENCY bits of both channels (ahoverContractsBits). Also names the cause
 *  when the core entered LAND or REFUSED by itself (A9 refused, A6, readings
 *  lost). G6 (tracking proxy) and single accuracy outliers are counted and
 *  trigger nothing. */
void ahoverHalAfterStep(ahoverHalWatch_t* w, const insp_drone_t* d, uint8_t platformBits, float now,
                        const ahoverPlan_t* plan, ahoverHalDecision_t* out);

/* Same rule as the simulation's end-of-run verdict, without ground truth: a
 * PASS here means no guarantee broke ON SENSED DATA. Whether the drone really
 * stayed clear needs an external measurement. */
typedef enum {
  AHOVER_VERDICT_NONE = 0,     /* no flight yet                              */
  AHOVER_VERDICT_PASS,         /* reached the end, nothing broken            */
  AHOVER_VERDICT_INCOMPLETE,   /* nothing broken, end not reached            */
  AHOVER_VERDICT_ASSUMPTION,   /* an assumption did not hold: run excluded   */
  AHOVER_VERDICT_FAIL,         /* an onboard guarantee was broken            */
} ahoverVerdict_t;

/* ahoverHalVerdict() is declared below, with the flight it judges. */
const char* ahoverVerdictName(uint8_t verdict);

/* ------------------------------------------------------------------------ */
/* Flight cycle                                                              */
/* ------------------------------------------------------------------------ */

/* Everything one flight needs between its first and last cycle. */
typedef struct {
  /* Fixed for the flight (copied when it starts) */
  insp_params_t params;
  ahoverPlan_t plan;
  ahoverLimits_t limits;
  float refX, refY;          /* takeoff point on the state estimate          */
  uint32_t t0Ms;             /* start of the flight: origin of the core's clock */

  /* State */
  insp_drone_t drone;        /* the core                                     */
  ahoverHalWatch_t watch;
  ahoverMonitor_t monitor;   /* platform envelope                            */
  ahoverContracts_t contracts; /* platform contracts: accuracy, latency, wind */
  bool landRequested;        /* a landing has started; its reason is settled */
  bool landingSafety;        /* ... and it is not the normal end of the mission */
  bool coreLanded;           /* ... and the core chose it itself (a contract) */
  ahoverReason_t reason;     /* why the landing started; NONE while flying on */

  /* The latest cycle */
  insp_hal_in_t in;          /* what the core was given                      */
  insp_mode_t stepMode;      /* the mode the core's step ended in, which is
                                the one that produced cmd. drone.mode can
                                already be LAND for the next step when the
                                platform asked for a landing after the step. */
  ahoverHalCmd_t cmd;        /* what must be sent                            */
} ahoverHalFlight_t;

/* What the firmware reports each cycle besides the sensor snapshot. */
typedef struct {
  bool operatorLand;         /* ahover.land or the Bluetooth LAND command    */
  bool estimatorOk;          /* the Kalman estimator is still the active one */
  bool controllerOk;         /* the PID controller is still the active one   */
  /* Reads the clock (ms, the snapshot's time base) when the core's decision
   * exists, for the latency contract. NULL: the cycle's nowMs, i.e. a
   * decision that took no time (host tests). */
  uint32_t (*clockMs)(void);
} ahoverHalCycleIn_t;

/** Start a flight at @p nowMs: the core begins in its TAKEOFF mode. */
void ahoverHalFlightStart(ahoverHalFlight_t* f, const insp_params_t* p, const ahoverPlan_t* plan,
                          const ahoverLimits_t* lim, float refX, float refY, uint32_t nowMs);

/** One cycle of a flight, to be called once per sensor sample:
 *
 *   1. platform envelope (ahoverMonitorUpdate), takeoff and airborne time
 *      limits, operator: a trip makes the core land from this very step;
 *   2. one core step: perception, governors, contract monitors, mode logic;
 *      then the platform's contracts on that step (sensor accuracy, latency
 *      from acquisition to this decision);
 *   3. responses to latched contract violations and the end of the mission
 *      (ahoverHalAfterStep): the landing then starts with the next step;
 *   4. the command in f->cmd, checked; and the landing backstop.
 *
 * The caller sends f->cmd: a velocity setpoint, or motors off, which ends the
 * flight. The first reason to land wins and stays in f->reason. */
void ahoverHalFlightCycle(ahoverHalFlight_t* f, const ahoverSnapshot_t* s, uint32_t nowMs,
                          const ahoverHalCycleIn_t* ext);

/** Same rule as the simulation's end-of-run verdict, without ground truth, on
 *  the core's monitors and the platform's contracts. */
ahoverVerdict_t ahoverHalVerdict(const ahoverHalFlight_t* f);

/* ------------------------------------------------------------------------ */
/* Telemetry                                                                 */
/* ------------------------------------------------------------------------ */

/* Monitor verdict bits of one channel (1 = VIOLATED, latched). Bits 0-5 are
 * the core's monitors, bits 6-7 the platform's contracts. */
#define AHOVER_MONBIT_CAP        (1u << 0)
#define AHOVER_MONBIT_RATE       (1u << 1)
#define AHOVER_MONBIT_FULL       (1u << 2)
#define AHOVER_MONBIT_PREV_LE    (1u << 3)
#define AHOVER_MONBIT_NEXT_PREV  (1u << 4)
#define AHOVER_MONBIT_CLEARANCE  (1u << 5)
#define AHOVER_MONBIT_ACCURACY   (1u << 6)   /* G1c/G2c sensor accuracy (ahover_contracts.h) */
#define AHOVER_MONBIT_LATENCY    (1u << 7)   /* GL1/GL2 end-to-end latency                   */
#define AHOVER_MONBIT_G5_MASK    (AHOVER_MONBIT_CAP | AHOVER_MONBIT_RATE | AHOVER_MONBIT_FULL | \
                                  AHOVER_MONBIT_PREV_LE | AHOVER_MONBIT_NEXT_PREV)

/** The core's monitors only (bits 0-5). */
uint8_t ahoverHalMonitorBits(const insp_monitor_t* m);

/** Everything latched on one channel of a flight: the core's monitors and
 *  the platform's contracts. */
uint8_t ahoverHalChannelBits(const ahoverHalFlight_t* f, ahoverChannel_t ch);

/* Core status bits (log insp.flags, record inspFlags, Bluetooth). */
#define AHOVER_INSP_WALL_VALID   (1u << 0)
#define AHOVER_INSP_FLOOR_VALID  (1u << 1)
#define AHOVER_INSP_A9_CHECKED   (1u << 2)
#define AHOVER_INSP_A9_OK        (1u << 3)
#define AHOVER_INSP_A6_VIOLATED  (1u << 4)
#define AHOVER_INSP_MOTORS_OFF   (1u << 5)
#define AHOVER_INSP_LAND_REQ     (1u << 6)  /* the platform asked for the landing */
#define AHOVER_INSP_PREVIEW      (1u << 7)  /* on the ground: perception only     */

uint8_t ahoverHalFlags(const insp_drone_t* d, bool motorsOff, bool landRequested, bool preview);

/* Mode value in telemetry while the core is not flying the drone. */
#define AHOVER_INSP_MODE_NONE    0xFFu

/* insp.windBits: contract W so far this flight, 1 = not met. */
#define AHOVER_WINDBIT_DECLARED  (1u << 0)  /* declared wind above a rating            */
#define AHOVER_WINDBIT_LEAN      (1u << 1)  /* the lean contradicts the declared wind  */
#define AHOVER_WINDBIT_WALL      (1u << 2)  /* G6w: movement off the command, wall     */
#define AHOVER_WINDBIT_FLOOR     (1u << 3)  /* ... floor                               */
#define AHOVER_WINDBIT_POS       (1u << 4)  /* GP: position estimate off the rangers   */
uint8_t ahoverHalWindBits(const ahoverHalFlight_t* f);

/** Age of a reading at the step, in ms, limited to 0..255. */
uint8_t ahoverHalAgeMs(float now, float stamp);

/** The parameter set of a session, for the log (ahoverLogParams_t). */
void ahoverHalLogParams(const insp_params_t* p, const ahoverPlan_t* plan, ahoverLogParams_t* out);

/** Platform part of a log record (sensors, estimate, battery). */
void ahoverHalRecordSnapshot(ahoverRecord_t* r, const ahoverSnapshot_t* s, uint8_t state, uint8_t reason);

/** Core part of a log record, for the step that used @p in, ended in
 *  @p stepMode and produced @p cmd. @p pc: the platform contracts of the
 *  flight, whose bits join the core's in monBits (NULL in the preview). */
void ahoverHalRecordCore(ahoverRecord_t* r, const insp_drone_t* d, const ahoverContracts_t* pc, insp_mode_t stepMode,
                         const insp_hal_in_t* in, const ahoverHalCmd_t* cmd, uint8_t flags, bool preview);

/* ------------------------------------------------------------------------ */
/* Preview (on the ground)                                                   */
/* ------------------------------------------------------------------------ */

/** Runs the core's perception on live sensors while the drone is not flying,
 *  so the margins, validity and data ages can be checked on the bench before
 *  any flight. The output is never sent anywhere. The preview is the real
 *  core, held in its TAKEOFF mode by an unreachable takeoff height. */
void ahoverHalPreviewInit(insp_drone_t* d, const insp_params_t* p, float now);
void ahoverHalPreviewStep(insp_drone_t* d, const insp_hal_in_t* in);
