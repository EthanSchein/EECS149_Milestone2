/**
 * ahover_sensors.h - Periodic sensor acquisition, separate from flight logic.
 *
 * One FreeRTOS task samples all measurements at ahover.sampleHz (default
 * 10 Hz) with vTaskDelayUntil(), publishes the latest ahoverSnapshot_t, and
 * appends a compact record to the onboard log while a session is recording.
 * The flight task only *reads* snapshots; it never triggers acquisition.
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
