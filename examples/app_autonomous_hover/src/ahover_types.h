/**
 * ahover_types.h - Data types shared by the app's platform modules.
 *
 * Kept free of firmware headers so the pure logic (safety checks, start
 * gesture, ring log, hardware adapter) can be compiled and unit-tested on the
 * host.
 *
 * The InspectionDrone core (src/inspection/, assume-guarantee contracts and
 * mode logic) flies the drone. Everything named ahover_* is the platform
 * around it: it feeds the core from ahoverSnapshot_t (sensor and estimator
 * data), guards it with ahoverSystemStatus_t (firmware/supervisor status) and
 * sends what the core asks for.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ------------------------------------------------------------------------ */
/* States of the app's flight state machine                                  */
/* ------------------------------------------------------------------------ */

/* FLIGHT: the core is in control; its own mode (TAKEOFF, GOVERNED, RETREAT,
 * HOVER, DONE, LAND, REFUSED) is reported separately (log insp.mode).
 * TOUCHDOWN: the motors were stopped; waiting for the supervisor to agree. */
#define AHOVER_STATE_LIST(X) \
  X(INIT,      "INIT")       \
  X(IDLE,      "IDLE")       \
  X(PREFLIGHT, "PREFLIGHT")  \
  X(FLIGHT,    "FLIGHT")     \
  X(TOUCHDOWN, "TOUCHDOWN")  \
  X(DONE,      "DONE")       \
  X(FAULT,     "FAULT")

typedef enum {
#define AHOVER_X(name, str) AHOVER_STATE_##name,
  AHOVER_STATE_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_STATE_COUNT
} ahoverState_t;

/* ------------------------------------------------------------------------ */
/* Reasons for aborts, landings and faults (logged as ahover.reason)         */
/* ------------------------------------------------------------------------ */

/* Codes are stored in logs and in EEPROM: append new ones, and bump
 * AHOVER_LOG_VERSION / the summary version when the order changes. */
#define AHOVER_REASON_LIST(X)                                                     \
  X(NONE,                     "none")                                               \
  X(MISSION_COMPLETE,         "inspection complete (normal landing)")               \
  X(MISSION_TIME,             "mission time limit reached (normal landing)")        \
  X(OPERATOR_CANCEL,          "cancelled by operator")                              \
  X(OPERATOR_LAND,            "landing requested by operator")                      \
  X(INIT_API_MISSING,         "required log/param variable missing")                \
  X(INIT_TIMEOUT,             "initialisation timed out")                           \
  X(NOT_CALIBRATED,           "IMU not calibrated (keep the drone still)")          \
  X(DECK_FLOW_MISSING,        "Flow deck v2 not detected")                          \
  X(DECK_MULTIRANGER_MISSING, "Multi-ranger deck not detected")                     \
  X(WRONG_ESTIMATOR,          "Kalman estimator not active")                        \
  X(WRONG_CONTROLLER,         "PID controller not active")                          \
  X(USB_CONNECTED,            "USB power connected")                                \
  X(BATTERY_LOW,              "battery voltage too low")                            \
  X(NOT_LEVEL,                "drone not level")                                    \
  X(NOT_ON_GROUND,            "not resting on the ground")                          \
  X(OBSTACLE_HORIZONTAL,      "obstacle too close (front/back/right, or any side before takeoff)") \
  X(OBSTACLE_UP,              "obstacle or hand above the drone")                   \
  X(SENSOR_STALE,             "sensor data stale")                                  \
  X(ESTIMATE_INVALID,         "state estimate not finite")                          \
  X(ESTIMATOR_NOT_CONVERGED,  "Kalman estimator did not converge")                  \
  X(ESTIMATE_NOT_AT_ORIGIN,   "estimate not at origin after reset")                 \
  X(SUPERVISOR_NOT_READY,     "supervisor not ready (tumbled/locked/crashed)")      \
  X(SUPERVISOR_ARM_REJECTED,  "supervisor rejected arming")                         \
  X(SUPERVISOR_ARM_TIMEOUT,   "supervisor did not become ready to fly")             \
  X(SUPERVISOR_FAULT,         "supervisor stopped the flight")                      \
  X(CONFIG_INVALID,           "inspection parameters inconsistent (see insp.cfgBits)") \
  X(TILT_EXCESSIVE,           "attitude limit exceeded")                            \
  X(ALTITUDE_CEILING,         "altitude ceiling exceeded")                          \
  X(RANGE_MISMATCH,           "estimate disagrees with downward range")             \
  X(GEOFENCE,                 "left the flight corridor (geofence)")                \
  X(SPEED_EXCESSIVE,          "velocity limit exceeded")                            \
  X(TAKEOFF_TIMEOUT,          "takeoff height not reached in time")                 \
  X(LAND_TIMEOUT,             "landing overran, motors stopped by backstop")        \
  X(TOUCHDOWN_TIMEOUT,        "touchdown not confirmed by supervisor")              \
  X(MAX_AIRBORNE,             "maximum airborne time reached")                      \
  X(PREFLIGHT_TIMEOUT,        "preflight timed out")                                \
  X(EXTERNAL_SETPOINT,        "external setpoint stream active")                    \
  X(ESTIMATE_JUMP,            "state estimate jumped (estimator reset?)")           \
  X(ESTIMATOR_VARIANCE,       "estimator height uncertainty too high")              \
  X(SENSOR_FROZEN,            "range sensor stopped updating")                      \
  X(WATCHDOG_LAND,            "flight task stalled, failsafe landing")              \
  X(CONTROL_OUTPUT_INVALID,   "controller output not finite")                       \
  X(CONTRACT_A9,              "A9 initial clearance not met: start refused")        \
  X(CONTRACT_A6,              "A6 battery or flow quality below the contract limit") \
  X(CONTRACT_SENSING,         "A1/A2 range readings lost for too long")             \
  X(CONTRACT_GOVERNOR,        "G5 governor guarantee violated")                     \
  X(CONTRACT_CLEARANCE,       "G9 sensed clearance reached d_min")                  \
  X(CONTRACT_ACCURACY,        "G1c/G2c range readings inconsistent with 5% accuracy") \
  X(CONTRACT_LATENCY,         "GL sensor-to-decision latency above its bound")

typedef enum {
#define AHOVER_X(name, str) AHOVER_REASON_##name,
  AHOVER_REASON_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_REASON_COUNT
} ahoverReason_t;

/* ------------------------------------------------------------------------ */
/* Supervisory submode: the contracts that can trigger it                    */
/* ------------------------------------------------------------------------ */

/* Bit i of a trigger mask (log insp.supBits, record supBits) is entry i. */
#define AHOVER_SUP_LIST(X)                                                        \
  X(G9_WALL,    "G9 wall clearance")                                              \
  X(G9_FLOOR,   "G9 floor clearance")                                             \
  X(A1_WALL,    "A1 wall reading")                                                \
  X(A2_FLOOR,   "A2 floor reading")                                               \
  X(A6_FLOW,    "A6 flow quality")                                                \
  X(G6_WALL,    "G6 sideways tracking")                                           \
  X(G6_FLOOR,   "G6 vertical tracking")                                           \
  X(G1C_WALL,   "G1c wall accuracy")                                              \
  X(G2C_FLOOR,  "G2c floor accuracy")                                             \
  X(GL1,        "GL1 decision latency")                                           \
  X(GL2,        "GL2 end-to-end latency")

typedef enum {
#define AHOVER_X(name, str) AHOVER_SUP_IDX_##name,
  AHOVER_SUP_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_SUP_COUNT
} ahoverSupIdx_t;

#define AHOVER_SUP_BIT(name) ((uint16_t)(1u << AHOVER_SUP_IDX_##name))
#define AHOVER_SUP_ACTIVE    ((uint16_t)(1u << 15))   /* the submode is SUPERVISORY */

/* ------------------------------------------------------------------------ */
/* Sensor snapshot, produced by the acquisition task at the sample rate      */
/* ------------------------------------------------------------------------ */

/* Order of the six range sensors (also the order in the log record). */
typedef enum {
  AHOVER_RANGE_FRONT = 0,
  AHOVER_RANGE_BACK,
  AHOVER_RANGE_LEFT,
  AHOVER_RANGE_RIGHT,
  AHOVER_RANGE_UP,
  AHOVER_RANGE_DOWN,
  AHOVER_RANGE_COUNT
} ahoverRangeIdx_t;

/* The Multi-ranger driver writes 32767 mm when the VL53L1 reports anything but
 * a valid range (usually "no target in range"). Readings above 4 m are beyond
 * the sensors' specification and are treated the same way. */
#define AHOVER_RANGE_NO_TARGET_MM 32767u
#define AHOVER_RANGE_MAX_VALID_MM 4000u

typedef struct {
  uint32_t timeMs;          /* acquisition time, ms since boot          */
  uint32_t seq;             /* sample counter, 0 = no sample yet        */

  uint16_t rangeMm[AHOVER_RANGE_COUNT]; /* raw values from log group "range" */
  uint8_t  rangeValid;      /* bit i set: rangeMm[i] is a usable range  */
  /* Time the driver published rangeMm[i] (rangeGetUpdateTick(), ms since
   * boot; 0 = never). This, not a change of value, tells a new sample from a
   * held one: the contracts' freshness rule depends on it. */
  uint32_t rangeUpdateMs[AHOVER_RANGE_COUNT];

  int16_t  flowDx;          /* motion.deltaX, raw pixels                */
  int16_t  flowDy;          /* motion.deltaY                            */
  uint8_t  flowSqual;       /* motion.squal, surface quality            */
  uint8_t  flowMotion;      /* motion.motion, 0xB0 = valid motion data  */

  float x, y, z;            /* stateEstimate, m                         */
  float vx, vy, vz;         /* m/s                                      */
  float roll, pitch, yaw;   /* deg (pitch uses the legacy CF2 sign)     */
  float varPX, varPY, varPZ;/* Kalman velocity variances                */
  float varZ;               /* Kalman height variance, m^2 (1.0 after a
                               filter reset, small once the ToF is fused) */
  bool  estimateFinite;

  float vbat;               /* pm.vbat, V                               */
  bool  usbPower;           /* USB cable providing power                */
  bool  batteryLow;         /* power manager in low-power state         */
} ahoverSnapshot_t;

/* ------------------------------------------------------------------------ */
/* Firmware status gathered by the flight task every loop                    */
/* ------------------------------------------------------------------------ */

typedef struct {
  /* Boot / configuration checks (always real). */
  bool calibrated;
  bool deckFlow;
  bool deckMultiranger;
  bool estimatorKalman;
  bool controllerPid;

  /* Supervisor. Real in flight images; in bench images arming and flight
   * progress are simulated while tumbled/locked/crashed and canArm still come
   * from the real supervisor. */
  bool canArm;
  bool armed;
  bool canFly;
  bool isFlying;
  bool tumbled;
  bool locked;
  bool crashed;

  /* On the ground: a client (USB or Bluetooth) streamed setpoints and still
   * holds the commander priority (commander.c). In flight the app's own
   * setpoints outrank every CRTP client, so this is only a start gate. */
  bool externalSetpoint;

  /* The inspection parameter set passed its consistency checks
   * (ahoverHalBuildParams). */
  bool configOk;
} ahoverSystemStatus_t;

/* ------------------------------------------------------------------------ */
/* Flight envelope, latched from the inspection params when PREFLIGHT starts */
/* ------------------------------------------------------------------------ */

/* What the platform needs to know about the mission to bound it. The control
 * law itself lives in the core's insp_params_t. */
typedef struct {
  float heightM;      /* takeoff height: the highest planned altitude        */
  float missionS;     /* longest time from the end of takeoff to landing     */
  float ascentMps;    /* takeoff rate                                        */
  float descentMps;   /* landing rate                                        */
  float cruiseMps;    /* forward speed along the wall                        */
  float endXM;        /* distance to fly along the wall                      */
  float doneHoldS;    /* time to hold the end position before landing        */
  float supSpeed;     /* SUPERVISORY: forward speed as a fraction of cruise  */
} ahoverPlan_t;
