/**
 * ahover_sensors.c - Sensor acquisition task.
 *
 * Where the data comes from (all read through the internal log API, log.h):
 *
 *   range.front/back/left/right/up  uint16 mm   Multi-ranger driver
 *                                   (src/deck/drivers/src/multiranger.c, 5x
 *                                   VL53L1, updated every 100 ms; 32767 mm
 *                                   when the sensor reports no valid target)
 *   range.zrange                    uint16 mm   Flow deck v2 downward VL53L1
 *                                   (zranger2.c, every 25 ms; fused by Kalman)
 *   rangeGetUpdateTick()            tick        when the driver published each
 *                                   of the six values (range.h). This is the
 *                                   one addition this app makes to the core
 *                                   firmware: the contracts' freshness rule
 *                                   needs to tell a new sample from a held one,
 *                                   and the value alone cannot (in flight logs
 *                                   6-17 % of consecutive readings are equal).
 *   motion.deltaX/deltaY            int16 px    Flow deck PMW3901 (flowdeck_v1v2.c,
 *   motion.squal / motion.motion    uint8       every 10 ms; fused by Kalman)
 *   stateEstimate.x/y/z/vx/vy/vz    float m,m/s Kalman estimator output
 *   stateEstimate.roll/pitch/yaw    float deg   (written by the stabilizer loop)
 *   gyro.x/y/z                      float deg/s raw rates (is the drone at rest?)
 *   kalman.varPX/varPY/varPZ        float       Kalman velocity variances
 *   kalman.varZ                     float m^2   Kalman height variance
 *   kalman.nReset/nResetOob         uint32      filter resets since boot, all / out of bounds
 *   kalman.nFlow/nTof               uint32      measurements fused since boot. The driver only
 *                                   passes a flow frame on if motion.motion == 0xB0, so a
 *                                   flow deck that works can still leave the filter without
 *                                   flow; these counters show it, motion.* alone does not.
 *   pm.vbat                         float V     battery voltage from the nRF51
 *   stabilizer.thrust               float       the controller's collective thrust
 *                                   command, 0..65535 = 0..4*THRUST_MAX N
 *   motor.m1..m4                    uint16      duty cycle each motor got, after
 *                                   battery compensation and capping
 *   motor.m1req..m4req              int32       what each motor asked for after
 *                                   battery compensation, before capping: above
 *                                   65535 the battery cannot deliver the thrust
 *
 * range.*, stateEstimate.*, pm.vbat and motor.m1..m4 are "CORE" log variables,
 * which Bitcraze treats as a stable API
 * (docs/development/apis_versions_deprecation.md).
 *
 * The thrust variables are only logged, never used to decide anything, so
 * they are optional: if this firmware lacks one, its record fields are marked
 * invalid and the drone still flies. tools/check_vars.py still checks the
 * names against the firmware the app is built with.
 *
 * The C function rangeGet() in range.h is NOT used: its comment says it
 * returns meters, but range.c returns the stored millimetre value.
 *
 * One sample is taken every AHOVER_SAMPLE_PERIOD_MS and the flight task is
 * woken straight away, so the core steps on data that is microseconds old on
 * the app side: the only age left is the drivers' own.
 *
 * logGetFloat()/logGetInt() ASSERT on an invalid ID, so every ID is validated
 * once at start-up; if any is missing the task publishes nothing and the
 * flight state machine goes to FAULT instead of crashing the firmware.
 */
#include "ahover_sensors.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "log.h"
#include "pm.h"
#include "range.h"
#include "static_mem.h"
#include "system.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"
#include "ahover_flight.h"
#include "ahover_main.h"
#include "ahover_ringlog.h"
#include "ahover_safety.h"
#include "ahover_watchdog.h"

/* rangeMm[] and rangeUpdateMs[] are indexed with the app's enum, the driver's
 * table with the firmware's: they must agree. */
_Static_assert((int)rangeFront == AHOVER_RANGE_FRONT && (int)rangeBack == AHOVER_RANGE_BACK &&
               (int)rangeLeft == AHOVER_RANGE_LEFT && (int)rangeRight == AHOVER_RANGE_RIGHT &&
               (int)rangeUp == AHOVER_RANGE_UP && (int)rangeDown == AHOVER_RANGE_DOWN,
               "range direction order differs between the app and range.h");

typedef struct {
  logVarId_t range[AHOVER_RANGE_COUNT];
  logVarId_t flowDx, flowDy, flowSqual, flowMotion;
  logVarId_t x, y, z, vx, vy, vz, roll, pitch, yaw;
  logVarId_t gyroX, gyroY, gyroZ;
  logVarId_t varPX, varPY, varPZ, varZ;
  logVarId_t kfResets, kfResetsOob, kfFlow, kfTof;
  logVarId_t vbat;
  logVarId_t thrust, motor[4], motorReq[4];
  bool haveThrust, haveMotor, haveMotorReq;
} sensorIds_t;

static sensorIds_t ids;
static volatile bool idsResolved = false;
static volatile bool idsOk = false;

static ahoverSnapshot_t latest;
static ahoverRangeStats_t rangeStats;   /* per-sensor diagnostics, every sample */
static SemaphoreHandle_t snapLock;
static StaticSemaphore_t snapLockBuffer;

STATIC_MEM_TASK_ALLOC(ahoverSensorTask, AHOVER_SENSOR_TASK_STACK);
static void ahoverSensorTask(void* param);

/* ------------------------------------------------------------------------ */

static bool resolve(logVarId_t* id, const char* group, const char* name) {
  *id = logGetVarId(group, name);
  if (!logVarIdIsValid(*id)) {
    DEBUG_PRINT("missing log variable %s.%s\n", group, name);
    return false;
  }
  return true;
}

/* Optional: written out so check_vars.py finds every name. */
static void resolveThrustIds(void) {
  ids.thrust      = logGetVarId("stabilizer", "thrust");
  ids.motor[0]    = logGetVarId("motor", "m1");
  ids.motor[1]    = logGetVarId("motor", "m2");
  ids.motor[2]    = logGetVarId("motor", "m3");
  ids.motor[3]    = logGetVarId("motor", "m4");
  ids.motorReq[0] = logGetVarId("motor", "m1req");
  ids.motorReq[1] = logGetVarId("motor", "m2req");
  ids.motorReq[2] = logGetVarId("motor", "m3req");
  ids.motorReq[3] = logGetVarId("motor", "m4req");
  ids.haveThrust = logVarIdIsValid(ids.thrust);
  ids.haveMotor = ids.haveMotorReq = true;
  for (int i = 0; i < 4; i++) {
    ids.haveMotor &= logVarIdIsValid(ids.motor[i]);
    ids.haveMotorReq &= logVarIdIsValid(ids.motorReq[i]);
  }
  if (!(ids.haveThrust && ids.haveMotor && ids.haveMotorReq)) {
    DEBUG_PRINT("thrust not logged:%s%s%s\n", ids.haveThrust ? "" : " stabilizer.thrust",
                ids.haveMotor ? "" : " motor.m1-m4", ids.haveMotorReq ? "" : " motor.m1req-m4req");
  }
}

static bool resolveIds(void) {
  bool ok = true;
  ok &= resolve(&ids.range[AHOVER_RANGE_FRONT], "range", "front");
  ok &= resolve(&ids.range[AHOVER_RANGE_BACK],  "range", "back");
  ok &= resolve(&ids.range[AHOVER_RANGE_LEFT],  "range", "left");
  ok &= resolve(&ids.range[AHOVER_RANGE_RIGHT], "range", "right");
  ok &= resolve(&ids.range[AHOVER_RANGE_UP],    "range", "up");
  ok &= resolve(&ids.range[AHOVER_RANGE_DOWN],  "range", "zrange");
  ok &= resolve(&ids.flowDx,     "motion", "deltaX");
  ok &= resolve(&ids.flowDy,     "motion", "deltaY");
  ok &= resolve(&ids.flowSqual,  "motion", "squal");
  ok &= resolve(&ids.flowMotion, "motion", "motion");
  ok &= resolve(&ids.x,     "stateEstimate", "x");
  ok &= resolve(&ids.y,     "stateEstimate", "y");
  ok &= resolve(&ids.z,     "stateEstimate", "z");
  ok &= resolve(&ids.vx,    "stateEstimate", "vx");
  ok &= resolve(&ids.vy,    "stateEstimate", "vy");
  ok &= resolve(&ids.vz,    "stateEstimate", "vz");
  ok &= resolve(&ids.roll,  "stateEstimate", "roll");
  ok &= resolve(&ids.pitch, "stateEstimate", "pitch");
  ok &= resolve(&ids.yaw,   "stateEstimate", "yaw");
  ok &= resolve(&ids.gyroX, "gyro", "x");
  ok &= resolve(&ids.gyroY, "gyro", "y");
  ok &= resolve(&ids.gyroZ, "gyro", "z");
  ok &= resolve(&ids.varPX, "kalman", "varPX");
  ok &= resolve(&ids.varPY, "kalman", "varPY");
  ok &= resolve(&ids.varPZ, "kalman", "varPZ");
  ok &= resolve(&ids.varZ,  "kalman", "varZ");
  ok &= resolve(&ids.kfResets,    "kalman", "nReset");
  ok &= resolve(&ids.kfResetsOob, "kalman", "nResetOob");
  ok &= resolve(&ids.kfFlow,      "kalman", "nFlow");
  ok &= resolve(&ids.kfTof,       "kalman", "nTof");
  ok &= resolve(&ids.vbat,  "pm", "vbat");
  resolveThrustIds();
  return ok;
}

static void acquire(ahoverSnapshot_t* s, uint32_t seq) {
  memset(s, 0, sizeof(*s));
  s->timeMs = T2M(xTaskGetTickCount());
  s->seq = seq;

  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    /* The driver writes the value, then its tick. Reading tick, value, tick
     * detects an update in between; the second read then belongs to the
     * second tick. */
    uint32_t tick = rangeGetUpdateTick((rangeDirection_t)i);
    uint16_t mm = (uint16_t)logGetUint(ids.range[i]);
    const uint32_t tickAfter = rangeGetUpdateTick((rangeDirection_t)i);
    if (tickAfter != tick) {
      mm = (uint16_t)logGetUint(ids.range[i]);
      tick = tickAfter;
    }
    s->rangeMm[i] = mm;
    s->rangeUpdateMs[i] = T2M(tick);
    if (ahoverRangeRawIsValid(mm)) {
      s->rangeValid |= (uint8_t)(1u << i);
    }
  }

  s->flowDx     = (int16_t)logGetInt(ids.flowDx);
  s->flowDy     = (int16_t)logGetInt(ids.flowDy);
  s->flowSqual  = (uint8_t)logGetUint(ids.flowSqual);
  s->flowMotion = (uint8_t)logGetUint(ids.flowMotion);

  s->x     = logGetFloat(ids.x);
  s->y     = logGetFloat(ids.y);
  s->z     = logGetFloat(ids.z);
  s->vx    = logGetFloat(ids.vx);
  s->vy    = logGetFloat(ids.vy);
  s->vz    = logGetFloat(ids.vz);
  s->roll  = logGetFloat(ids.roll);
  s->pitch = logGetFloat(ids.pitch);
  s->yaw   = logGetFloat(ids.yaw);
  s->gyroX = logGetFloat(ids.gyroX);
  s->gyroY = logGetFloat(ids.gyroY);
  s->gyroZ = logGetFloat(ids.gyroZ);
  s->varPX = logGetFloat(ids.varPX);
  s->varPY = logGetFloat(ids.varPY);
  s->varPZ = logGetFloat(ids.varPZ);
  s->varZ  = logGetFloat(ids.varZ);
  s->kfResets    = logGetUint(ids.kfResets);
  s->kfResetsOob = logGetUint(ids.kfResetsOob);
  s->kfFlow      = logGetUint(ids.kfFlow);
  s->kfTof       = logGetUint(ids.kfTof);
  s->estimateFinite = isfinite(s->x) && isfinite(s->y) && isfinite(s->z) &&
                      isfinite(s->vx) && isfinite(s->vy) && isfinite(s->vz) &&
                      isfinite(s->roll) && isfinite(s->pitch) && isfinite(s->yaw);

  /* pm.h is part of the app API: "charger connected" means the nRF51 reports
   * USB power (pm states charging/charged). */
  s->vbat       = logGetFloat(ids.vbat);
  s->usbPower   = pmIsChargerConnected();
  s->batteryLow = pmIsBatteryLow();

  if (ids.haveThrust) {
    s->thrustCmd = logGetFloat(ids.thrust);
    s->thrustBits |= AHOVER_THRUST_CMD_VALID;
  }
  if (ids.haveMotor) {
    for (int i = 0; i < 4; i++) {
      s->motorPwm[i] = (uint16_t)logGetUint(ids.motor[i]);
    }
    s->thrustBits |= AHOVER_THRUST_PWM_VALID;
  }
  if (ids.haveMotorReq) {
    for (int i = 0; i < 4; i++) {
      if (logGetInt(ids.motorReq[i]) > (int)UINT16_MAX) {
        s->thrustBits |= (uint8_t)(1u << (AHOVER_THRUST_SAT_SHIFT + i));
      }
    }
    s->thrustBits |= AHOVER_THRUST_REQ_VALID;
  }
}

static void ahoverSensorTask(void* param) {
  (void)param;
  systemWaitStart();

  idsOk = resolveIds();
  idsResolved = true;
  if (!idsOk) {
    DEBUG_PRINT("sensor acquisition disabled: firmware does not provide the expected log variables\n");
    while (1) {
      vTaskDelay(portMAX_DELAY);
    }
  }

  uint32_t seq = 0;
  TickType_t lastWake = xTaskGetTickCount();
  while (1) {
    /* vTaskDelayUntil gives a fixed sampling period independent of how long
     * one acquisition takes (it is ~tens of microseconds). This period is the
     * core's step period T. */
    vTaskDelayUntil(&lastWake, M2T(AHOVER_SAMPLE_PERIOD_MS));

    ahoverSnapshot_t s;
    acquire(&s, ++seq);

    xSemaphoreTake(snapLock, portMAX_DELAY);
    latest = s;
    ahoverRangeStatsUpdate(&rangeStats, &s, ahoverClampClearHoriz(ahoverParams.clearHoriz));
    xSemaphoreGive(snapLock);

    /* One sample, one cycle of the flight task (state machine + core step). */
    ahoverFlightNotifySample();

    /* Independent of the flight task: lands if that task stops running. */
    ahoverWatchdogCheck(&s);

    ahoverTlm.samples = seq;
    ahoverTlm.rangeValid = s.rangeValid;
  }
}

/* ------------------------------------------------------------------------ */

void ahoverSensorsInit(void) {
  snapLock = xSemaphoreCreateMutexStatic(&snapLockBuffer);
  memset(&latest, 0, sizeof(latest));
  ahoverRangeStatsReset(&rangeStats);
  STATIC_MEM_TASK_CREATE(ahoverSensorTask, ahoverSensorTask, "AHV-SENS", NULL, AHOVER_SENSOR_TASK_PRI);
}

bool ahoverSensorsIdsOk(void) {
  return idsOk;
}

bool ahoverSensorsReady(void) {
  return idsResolved;
}

void ahoverSensorsGetSnapshot(ahoverSnapshot_t* snap) {
  xSemaphoreTake(snapLock, portMAX_DELAY);
  *snap = latest;
  xSemaphoreGive(snapLock);
}

void ahoverSensorsGetRangeStat(int dir, ahoverRangeStat_t* out) {
  if (dir < 0 || dir >= AHOVER_RANGE_COUNT) {
    memset(out, 0, sizeof(*out));
    return;
  }
  xSemaphoreTake(snapLock, portMAX_DELAY);
  *out = rangeStats.dir[dir];
  xSemaphoreGive(snapLock);
}

void ahoverSensorsResetRangeStats(void) {
  xSemaphoreTake(snapLock, portMAX_DELAY);
  ahoverRangeStatsReset(&rangeStats);
  xSemaphoreGive(snapLock);
}
