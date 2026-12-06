/**
 * ahover_sensors.h - Periodic sensor acquisition, separate from flight logic.
 *
 * One FreeRTOS task samples all measurements every AHOVER_SAMPLE_PERIOD_MS
 * (10 Hz, the core's step period) with vTaskDelayUntil(), publishes the
 * latest ahoverSnapshot_t and wakes the flight task, which runs one cycle per
 * sample. The flight task only *reads* snapshots; it never triggers
 * acquisition. The same task runs the failsafe (ahover_watchdog.h).
 */
#pragma once

#include <stdbool.h>

#include "ahover_rangestats.h"
#include "ahover_types.h"

/** Create the acquisition task. Called from appInit(). */
void ahoverSensorsInit(void);

/** True once all log variables were found (false = firmware mismatch). */
bool ahoverSensorsIdsOk(void);

/** True once the task has resolved its variable IDs (ok or not). */
bool ahoverSensorsReady(void);

/** Copy the latest snapshot. snap->seq == 0 means no sample yet. */
void ahoverSensorsGetSnapshot(ahoverSnapshot_t* snap);

/** Copy the per-sensor statistics (ahover_rangestats.h) of direction @p dir. */
void ahoverSensorsGetRangeStat(int dir, ahoverRangeStat_t* out);

/** Restart the per-sensor statistics. */
void ahoverSensorsResetRangeStats(void);
