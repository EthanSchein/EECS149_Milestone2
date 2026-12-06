/**
 * ahover_summary.c - Last-session summary in EEPROM. See ahover_summary.h.
 */
#include "ahover_summary.h"

#include <math.h>
#include <string.h>

#include "log.h"
#include "storage.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"

#define SUMMARY_KEY     "ahover/last"
#define SUMMARY_VERSION 2   /* 2: reason codes renumbered; verdict and margins added */

typedef struct __attribute__((packed)) {
  uint8_t  version;
  uint8_t  finalState;
  uint8_t  finalReason;
  uint8_t  flightBuild;
  uint16_t flights;       /* sessions that reached TAKEOFF, ever */
  uint16_t records;       /* records in the RAM log at the end   */
  uint32_t airMs;
  int16_t  maxZMm;
  uint16_t minVbatMv;
  uint16_t maxDriftMm;    /* horizontal distance from takeoff    */
  uint16_t maxTiltCdeg;
  uint8_t  verdict;       /* ahoverVerdict_t, on sensed data     */
  uint8_t  finalMode;     /* insp_mode_t at the end, 0xFF = none */
  int16_t  minWallMm;     /* smallest sensed margins under contract, */
  int16_t  minFloorMm;    /* -1 = never under contract               */
} ahoverSummary_t;

_Static_assert(sizeof(ahoverSummary_t) == 26, "summary layout");

/* Naturally aligned copy of the stored summary, published through the log
 * group below (the packed struct is only used for storage). */
static struct {
  uint8_t  valid;
  uint8_t  state;
  uint8_t  reason;
  uint8_t  flightBuild;
  uint16_t flights;
  uint16_t records;
  uint32_t airMs;
  int16_t  maxZMm;
  uint16_t minVbatMv;
  uint16_t maxDriftMm;
  uint16_t maxTiltCdeg;
  uint8_t  verdict;
  uint8_t  finalMode;
  int16_t  minWallMm;
  int16_t  minFloorMm;
} pub;

static void publish(const ahoverSummary_t* s) {
  pub.state       = s->finalState;
  pub.reason      = s->finalReason;
  pub.flightBuild = s->flightBuild;
  pub.flights     = s->flights;
  pub.records     = s->records;
  pub.airMs       = s->airMs;
  pub.maxZMm      = s->maxZMm;
  pub.minVbatMv   = s->minVbatMv;
  pub.maxDriftMm  = s->maxDriftMm;
  pub.maxTiltCdeg = s->maxTiltCdeg;
  pub.verdict     = s->verdict;
  pub.finalMode   = s->finalMode;
  pub.minWallMm   = s->minWallMm;
  pub.minFloorMm  = s->minFloorMm;
  pub.valid       = 1;
}

/* Accumulated during the current flight. */
static uint16_t flights;
static float refX, refY;
static float maxZ, minVbat, maxDrift, maxTilt;
static bool inFlight;
static uint8_t verdict;
static uint8_t finalMode = 0xFF;
static int16_t minWallMm = -1, minFloorMm = -1;

void ahoverSummaryLoad(void) {
  ahoverSummary_t s;
  const size_t n = storageFetch(SUMMARY_KEY, &s, sizeof(s));
  if (n == sizeof(s) && s.version == SUMMARY_VERSION) {
    publish(&s);
    flights = s.flights;
  }
}

void ahoverSummaryFlightStart(float x0, float y0) {
  refX = x0;
  refY = y0;
  maxZ = 0.0f;
  minVbat = 99.0f;
  maxDrift = 0.0f;
  maxTilt = 0.0f;
  inFlight = true;
  verdict = 0;
  finalMode = 0xFF;
  minWallMm = -1;
  minFloorMm = -1;
  if (flights < 0xFFFFu) {
    flights++;
  }
}

void ahoverSummaryUpdate(const ahoverSnapshot_t* s) {
  if (!inFlight || !s->estimateFinite) {
    return;
  }
  maxZ = fmaxf(maxZ, s->z);
  if (isfinite(s->vbat) && s->vbat > 0.0f) {
    minVbat = fminf(minVbat, s->vbat);
  }
  const float dx = s->x - refX;
  const float dy = s->y - refY;
  maxDrift = fmaxf(maxDrift, sqrtf(dx * dx + dy * dy));
  maxTilt = fmaxf(maxTilt, fmaxf(fabsf(s->roll), fabsf(s->pitch)));
}

static int16_t marginMm(float m) {
  if (!(m >= 0.0f)) {
    return -1;
  }
  const float mm = m * 1000.0f;
  return (mm >= 32767.0f) ? 32767 : (int16_t)mm;
}

void ahoverSummarySetResult(uint8_t v, uint8_t mode, float minWallM, float minFloorM) {
  verdict = v;
  finalMode = mode;
  minWallMm = marginMm(minWallM);
  minFloorMm = marginMm(minFloorM);
}

static uint16_t toU16(float v, float scale) {
  const float x = v * scale;
  if (!(x > 0.0f)) {
    return 0;
  }
  return (x >= 65535.0f) ? 0xFFFFu : (uint16_t)x;
}

void ahoverSummaryStore(uint8_t finalState, uint8_t finalReason, uint16_t records, uint32_t airMs) {
  ahoverSummary_t s;
  memset(&s, 0, sizeof(s));
  s.version = SUMMARY_VERSION;
  s.finalState = finalState;
  s.finalReason = finalReason;
  s.flightBuild = AHOVER_FLIGHT_BUILD;
  s.flights = flights;
  s.records = records;
  s.airMs = inFlight ? airMs : 0;
  if (inFlight) {
    const float zMm = maxZ * 1000.0f;
    s.maxZMm = (int16_t)((zMm > 32767.0f) ? 32767.0f : zMm);
    s.minVbatMv = (minVbat < 98.0f) ? toU16(minVbat, 1000.0f) : 0;
    s.maxDriftMm = toU16(maxDrift, 1000.0f);
    s.maxTiltCdeg = toU16(maxTilt, 100.0f);
    s.verdict = verdict;
    s.finalMode = finalMode;
    s.minWallMm = minWallMm;
    s.minFloorMm = minFloorMm;
  } else {
    s.finalMode = 0xFF;
    s.minWallMm = -1;
    s.minFloorMm = -1;
  }
  inFlight = false;

  if (storageStore(SUMMARY_KEY, &s, sizeof(s))) {
    publish(&s);
  } else {
    DEBUG_PRINT("could not store the session summary in EEPROM\n");
  }
}

/**
 * Summary of the last flight session, kept in EEPROM so it survives a power
 * cycle (the full log is in RAM and does not).
 */
LOG_GROUP_START(ahvLast)
/** @brief 1 if a stored summary exists */
LOG_ADD(LOG_UINT8, valid, &pub.valid)
/** @brief Final app state of the last session (see ahover.state) */
LOG_ADD(LOG_UINT8, state, &pub.state)
/** @brief Final reason code of the last session (see ahover.reason) */
LOG_ADD(LOG_UINT8, reason, &pub.reason)
/** @brief 1 if the last session ran a flight image */
LOG_ADD(LOG_UINT8, flightBuild, &pub.flightBuild)
/** @brief Number of sessions that reached TAKEOFF since the summary was first stored */
LOG_ADD(LOG_UINT16, flights, &pub.flights)
/** @brief Records in the RAM log when the session ended */
LOG_ADD(LOG_UINT16, records, &pub.records)
/** @brief Time from takeoff command to end of session [ms] */
LOG_ADD(LOG_UINT32, airMs, &pub.airMs)
/** @brief Maximum estimated height [mm] */
LOG_ADD(LOG_INT16, maxZ, &pub.maxZMm)
/** @brief Minimum battery voltage in flight [mV] */
LOG_ADD(LOG_UINT16, minVbat, &pub.minVbatMv)
/** @brief Maximum horizontal drift from the takeoff point [mm] */
LOG_ADD(LOG_UINT16, maxDrift, &pub.maxDriftMm)
/** @brief Maximum roll/pitch [0.01 deg] */
LOG_ADD(LOG_UINT16, maxTilt, &pub.maxTiltCdeg)
/** @brief Contract verdict on sensed data: 0 none, 1 PASS, 2 INCOMPLETE, 3 ASSUMPTION VIOLATED, 4 FAIL */
LOG_ADD(LOG_UINT8, verdict, &pub.verdict)
/** @brief Core mode at the end of the flight (see insp.mode), 255 = no flight */
LOG_ADD(LOG_UINT8, mode, &pub.finalMode)
/** @brief Smallest sensed wall margin under contract [mm], -1 = never under contract */
LOG_ADD(LOG_INT16, minWall, &pub.minWallMm)
/** @brief Smallest sensed floor margin under contract [mm], -1 = never under contract */
LOG_ADD(LOG_INT16, minFloor, &pub.minFloorMm)
LOG_GROUP_STOP(ahvLast)
