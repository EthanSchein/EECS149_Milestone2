/**
 * ahover_summary.h - Last-session summary kept in EEPROM.
 *
 * The full onboard log lives in RAM and is lost if the drone is switched off
 * (or the battery is knocked out in a crash) before it is downloaded. A 26-byte
 * summary of every session is therefore also written to the EEPROM key/value
 * storage (storage.h, the same store that holds persistent parameters) when the
 * session ends, and published at boot in log group "ahvLast".
 *
 * The write happens on the ground (DONE, aborted preflight) or after the
 * supervisor has already stopped the motors (FAULT), never during flight: an
 * EEPROM write can take a while if the store needs defragmenting.
 */
#pragma once

#include <stdint.h>

#include "ahover_types.h"

/** Load the previous summary (if any) for the "ahvLast" log group. */
void ahoverSummaryLoad(void);

/** Called when TAKEOFF starts: resets the in-flight statistics. */
void ahoverSummaryFlightStart(float refX, float refY);

/** Called with every new snapshot while airborne. */
void ahoverSummaryUpdate(const ahoverSnapshot_t* s);

/** Called when the core's flight ends: its verdict, final mode and the
 *  smallest sensed margins under contract (negative = none). */
void ahoverSummarySetResult(uint8_t verdict, uint8_t finalMode, float minWallM, float minFloorM);

/** Write the summary of the session that just ended to EEPROM. */
void ahoverSummaryStore(uint8_t finalState, uint8_t finalReason, uint16_t records, uint32_t airMs);
