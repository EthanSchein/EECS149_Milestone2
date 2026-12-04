/**
 * ahover_types.h - Data types shared by the autonomous hover modules.
 *
 * Kept free of firmware headers so the pure logic (safety checks, start
 * gesture, ring log) can be compiled and unit-tested on the host.
 *
 * Future milestones (assume-guarantee contracts, runtime safety supervisor)
 * should consume the same two observation structs: ahoverSnapshot_t (sensor
 * and estimator data) and ahoverSystemStatus_t (firmware/supervisor status).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ------------------------------------------------------------------------ */
/* States of the app's flight state machine                                  */
/* ------------------------------------------------------------------------ */

#define AHOVER_STATE_LIST(X) \
  X(INIT,      "INIT")       \
  X(IDLE,      "IDLE")       \
  X(PREFLIGHT, "PREFLIGHT")  \
  X(TAKEOFF,   "TAKEOFF")    \
  X(HOVER,     "HOVER")      \
  X(LAND,      "LAND")       \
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

#define AHOVER_REASON_LIST(X)                                                      \
  X(NONE,                     "none")                                               \
  X(HOVER_COMPLETE,           "hover complete (normal landing)")                   \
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
  X(OBSTACLE_HORIZONTAL,      "obstacle too close (front/back/left/right)")         \
  X(OBSTACLE_UP,              "obstacle or hand above the drone")                   \
  X(DOWN_RANGE_INVALID,       "downward range invalid")                             \
  X(SENSOR_STALE,             "sensor data stale")                                  \
  X(ESTIMATE_INVALID,         "state estimate not finite")                          \
  X(ESTIMATOR_NOT_CONVERGED,  "Kalman estimator did not converge")                  \
  X(ESTIMATE_NOT_AT_ORIGIN,   "estimate not at origin after reset")                 \
  X(SUPERVISOR_NOT_READY,     "supervisor not ready (tumbled/locked/crashed)")      \
  X(SUPERVISOR_ARM_REJECTED,  "supervisor rejected arming")                         \
  X(SUPERVISOR_ARM_TIMEOUT,   "supervisor did not become ready to fly")             \
  X(SUPERVISOR_FAULT,         "supervisor stopped the flight")                      \
  X(COMMANDER_REJECTED,       "high-level commander rejected command")              \
  X(TILT_EXCESSIVE,           "attitude limit exceeded")                            \
  X(ALTITUDE_DEVIATION,       "altitude outside hover band")                        \
  X(ALTITUDE_CEILING,         "altitude ceiling exceeded")                          \
  X(RANGE_MISMATCH,           "estimate disagrees with downward range")             \
  X(GEOFENCE,                 "drifted outside geofence")                           \
  X(SPEED_EXCESSIVE,          "velocity limit exceeded")                            \
  X(FLOW_QUALITY_LOW,         "optical flow quality too low")                       \
  X(TAKEOFF_TIMEOUT,          "target height not reached in time")                  \
  X(LAND_TIMEOUT,             "landing overran, motors stopped by backstop")        \
  X(TOUCHDOWN_TIMEOUT,        "touchdown not confirmed by supervisor")              \
  X(MAX_AIRBORNE,             "maximum airborne time reached")                      \
  X(PREFLIGHT_TIMEOUT,        "preflight timed out")                                \
  X(EXTERNAL_SETPOINT,        "external setpoint stream took control")              \
  X(PLANNER_STOPPED,          "high-level planner stopped unexpectedly")            \
  X(ESTIMATE_JUMP,            "state estimate jumped (estimator reset?)")           \
  X(ESTIMATOR_VARIANCE,       "estimator height uncertainty too high")              \
  X(SENSOR_FROZEN,            "range sensor stopped updating")                      \
  X(WATCHDOG_LAND,            "flight task stalled, watchdog landing")

typedef enum {
#define AHOVER_X(name, str) AHOVER_REASON_##name,
  AHOVER_REASON_LIST(AHOVER_X)
#undef AHOVER_X
  AHOVER_REASON_COUNT
} ahoverReason_t;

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

  /* Supervisor and high-level commander. Real in flight images; in bench
   * images arming and flight progress are simulated while tumbled/locked/
   * crashed and canArm still come from the real supervisor. */
  bool canArm;
  bool armed;
  bool canFly;
  bool isFlying;
  bool tumbled;
  bool locked;
  bool crashed;
  bool hlStopped;           /* planner idle: landed or stopped, motors off */
  bool hlTrajFinished;      /* current trajectory reached its end          */

  /* A client (USB or Bluetooth) streamed setpoints, so the commander's active
   * priority is above the high-level commander: the planner was stopped and
   * the app no longer controls the drone (commander.c). Always real. */
  bool externalSetpoint;
} ahoverSystemStatus_t;

/* ------------------------------------------------------------------------ */
/* Flight plan, latched from params when PREFLIGHT starts                    */
/* ------------------------------------------------------------------------ */

typedef struct {
  float heightM;
  float hoverS;
  float ascentMps;
  float descentMps;
} ahoverPlan_t;
