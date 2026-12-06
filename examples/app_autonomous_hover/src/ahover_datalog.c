/**
 * ahover_datalog.c - Ring buffer storage and MEM_TYPE_APP memory handler.
 *
 * Firmware interfaces used:
 *  - mem.h: memoryRegisterHandler() with a MemoryHandlerDef_t. The memory
 *    subsystem (src/modules/src/mem.c, crtp_mem.c) lists all registered
 *    memories to clients and forwards their read requests to our callback.
 *    Registration is only allowed before the CRTP memory task starts, hence
 *    ahoverDatalogInit() is called from appInit().
 *  - static_mem.h: NO_DMA_CCM_SAFE_ZERO_INIT places the first buffer segment
 *    in the 64 kB core-coupled RAM (CCM), which the firmware leaves partly
 *    unused, so less of the 128 kB main RAM is needed. CCM cannot be used for
 *    DMA; the buffer is only ever accessed with memcpy, so that's OK
 *    (docs/development/memory_management.md). Static allocation means the
 *    linker rejects a buffer that does not fit, instead of failing at runtime.
 */
#include "ahover_datalog.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include "mem.h"
#include "static_mem.h"

#include "ahover_config.h"
#include "ahover_flight.h"
#include "ahover_types.h"

/* Two segments, see AHOVER_LOG_*_RECORDS in ahover_config.h. */
NO_DMA_CCM_SAFE_ZERO_INIT static ahoverRecord_t logStorageCcm[AHOVER_LOG_CCM_RECORDS];
#if AHOVER_LOG_RAM_RECORDS > 0
static ahoverRecord_t logStorageRam[AHOVER_LOG_RAM_RECORDS];
#define LOG_RAM_SEGMENT logStorageRam
#else
#define LOG_RAM_SEGMENT 0
#endif

static ahoverRing_t ring;
static ahoverLogMeta_t meta;
static ahoverRecord_t latest;   /* newest record, recording or not */

/* Protects ring, meta and latest: written by the flight task (one record per
 * core step), read by the memory subsystem's task when a client downloads the
 * log and by the link task for the live view. Both readers run at a lower
 * priority than the flight task and hold the lock for one memcpy. */
static SemaphoreHandle_t lock;
static StaticSemaphore_t lockBuffer;

static uint32_t logMemGetSize(const uint8_t internalId) {
  (void)internalId;
  return ahoverRingImageSize(&ring);
}

static bool logMemRead(const uint8_t internalId, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer) {
  (void)internalId;
  /* In the air the records are off limits (the client gets a read error). */
  const uint8_t state = ahoverFlightGetState();
  const bool flying = (state == AHOVER_STATE_FLIGHT) || (state == AHOVER_STATE_TOUCHDOWN);
  if (flying && ahoverRingTouchesRecords(&ring, memAddr, readLen)) {
    return false;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool ok = ahoverRingReadImage(&ring, &meta, memAddr, readLen, buffer);
  xSemaphoreGive(lock);
  return ok;
}

/* Read-only: .write is NULL, which mem.c treats as "write not supported". */
static const MemoryHandlerDef_t memDef = {
  .type = MEM_TYPE_APP,
  .getSize = logMemGetSize,
  .read = logMemRead,
  .write = 0,
};

void ahoverDatalogInit(void) {
  lock = xSemaphoreCreateMutexStatic(&lockBuffer);
  ahoverRingInit(&ring, logStorageCcm, AHOVER_LOG_CCM_RECORDS, LOG_RAM_SEGMENT, AHOVER_LOG_RAM_RECORDS);
  meta.flightBuild = AHOVER_FLIGHT_BUILD;
  meta.finalState = AHOVER_STATE_INIT;
  memoryRegisterHandler(&memDef);
}

void ahoverDatalogStartSession(uint16_t sampleHz, uint32_t nowMs, const ahoverLogParams_t* params) {
  xSemaphoreTake(lock, portMAX_DELAY);
  ahoverRingClear(&ring);
  meta.params = *params;
  meta.sampleHz = sampleHz;
  meta.sessionStartMs = nowMs;
  meta.finalState = AHOVER_STATE_PREFLIGHT;
  meta.finalReason = AHOVER_REASON_NONE;
  meta.recording = 1;
  xSemaphoreGive(lock);
}

void ahoverDatalogStopSession(uint8_t finalState, uint8_t finalReason) {
  xSemaphoreTake(lock, portMAX_DELAY);
  meta.recording = 0;
  meta.finalState = finalState;
  meta.finalReason = finalReason;
  xSemaphoreGive(lock);
}

bool ahoverDatalogIsRecording(void) {
  return meta.recording != 0;
}

void ahoverDatalogPublish(const ahoverRecord_t* rec) {
  xSemaphoreTake(lock, portMAX_DELAY);
  latest = *rec;
  if (meta.recording) {
    ahoverRingPush(&ring, rec);
  }
  xSemaphoreGive(lock);
}

void ahoverDatalogGetLatest(ahoverRecord_t* rec) {
  xSemaphoreTake(lock, portMAX_DELAY);
  *rec = latest;
  xSemaphoreGive(lock);
}

uint16_t ahoverDatalogCount(void) {
  return ring.count;
}
