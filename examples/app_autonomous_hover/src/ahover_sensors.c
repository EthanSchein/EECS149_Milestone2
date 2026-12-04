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
 *   motion.deltaX/deltaY            int16 px    Flow deck PMW3901 (flowdeck_v1v2.c,
 *   motion.squal / motion.motion    uint8       every 10 ms; fused by Kalman)
 *   stateEstimate.x/y/z/vx/vy/vz    float m,m/s Kalman estimator output
 *   stateEstimate.roll/pitch/yaw    float deg   (written by the stabilizer loop)
 *   kalman.varPX/varPY/varPZ        float       Kalman velocity variances
 *   kalman.varZ                     float m^2   Kalman height variance
 *   pm.vbat                         float V     battery voltage from the nRF51
 *
 * range.*, stateEstimate.* and pm.vbat are "CORE" log variables, which
 * Bitcraze treats as a stable API (docs/development/apis_versions_deprecation.md).
 *
 * The C function rangeGet() in range.h is NOT used: its comment says it
 * returns meters, but range.c returns the stored millimetre value.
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
#include "static_mem.h"
#include "system.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"
#include "ahover_datalog.h"
#include "ahover_flight.h"
#include "ahover_main.h"
#include "ahover_safety.h"
#include "ahover_watchdog.h"

typedef struct {
  logVarId_t range[AHOVER_RANGE_COUNT];
  logVarId_t flowDx, flowDy, flowSqual, flowMotion;
  logVarId_t x, y, z, vx, vy, vz, roll, pitch, yaw;
  logVarId_t varPX, varPY, varPZ, varZ;
  logVarId_t vbat;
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
  ok &= resolve(&ids.varPX, "kalman", "varPX");
  ok &= resolve(&ids.varPY, "kalman", "varPY");
  ok &= resolve(&ids.varPZ, "kalman", "varPZ");
  ok &= resolve(&ids.varZ,  "kalman", "varZ");
  ok &= resolve(&ids.vbat,  "pm", "vbat");
  return ok;
}

static void acquire(ahoverSnapshot_t* s, uint32_t seq) {
  memset(s, 0, sizeof(*s));
  s->timeMs = T2M(xTaskGetTickCount());
  s->seq = seq;

  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    const uint16_t mm = (uint16_t)logGetUint(ids.range[i]);
    s->rangeMm[i] = mm;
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
  s->varPX = logGetFloat(ids.varPX);
  s->varPY = logGetFloat(ids.varPY);
  s->varPZ = logGetFloat(ids.varPZ);
  s->varZ  = logGetFloat(ids.varZ);
  s->estimateFinite = isfinite(s->x) && isfinite(s->y) && isfinite(s->z) &&
                      isfinite(s->vx) && isfinite(s->vy) && isfinite(s->vz) &&
                      isfinite(s->roll) && isfinite(s->pitch) && isfinite(s->yaw);

  /* pm.h is part of the app API: "charger connected" means the nRF51 reports
   * USB power (pm states charging/charged). */
  s->vbat       = logGetFloat(ids.vbat);
  s->usbPower   = pmIsChargerConnected();
  s->batteryLow = pmIsBatteryLow();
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

static void toRecord(const ahoverSnapshot_t* s, ahoverRecord_t* r) {
  memset(r, 0, sizeof(*r));
  r->timeMs = s->timeMs;
  r->state = ahoverFlightGetState();
  r->reason = ahoverWatchdogTripped() ? (uint8_t)AHOVER_REASON_WATCHDOG_LAND : ahoverFlightGetReason();
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    r->rangeMm[i] = s->rangeMm[i];
  }
  r->rangeValid = s->rangeValid;
  r->flowSqual = s->flowSqual;
  r->flowDx = s->flowDx;
  r->flowDy = s->flowDy;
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
}

static uint32_t periodMs(void) {
  uint8_t hz = ahoverParams.sampleHz;
  if (hz < AHOVER_SAMPLE_HZ_MIN) {
    hz = AHOVER_SAMPLE_HZ_MIN;
  }
  if (hz > AHOVER_SAMPLE_HZ_MAX) {
    hz = AHOVER_SAMPLE_HZ_MAX;
  }
  return 1000u / hz;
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
     * one acquisition takes (it is ~tens of microseconds). */
    vTaskDelayUntil(&lastWake, M2T(periodMs()));

    ahoverSnapshot_t s;
    acquire(&s, ++seq);

    xSemaphoreTake(snapLock, portMAX_DELAY);
    latest = s;
    ahoverRangeStatsUpdate(&rangeStats, &s, ahoverClampClearHoriz(ahoverParams.clearHoriz));
    xSemaphoreGive(snapLock);

    /* Independent of the flight task: lands if that task stops running. */
    ahoverWatchdogCheck(s.timeMs);

    if (ahoverDatalogIsRecording()) {
      ahoverRecord_t rec;
      toRecord(&s, &rec);
      ahoverDatalogAppend(&rec);
    }

    ahoverTlm.samples = seq;
    ahoverTlm.rangeValid = s.rangeValid;
    ahoverTlm.recCount = ahoverDatalogCount();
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
