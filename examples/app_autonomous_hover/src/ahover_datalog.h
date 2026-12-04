/**
 * ahover_datalog.h - Onboard flight log, downloadable after landing over USB.
 *
 * Records are kept in a ring buffer in CCM RAM and exposed read-only through
 * the firmware's memory subsystem as a MEM_TYPE_APP memory. Use
 * tools/ahover_download_log.py (cflib) to fetch and decode it.
 *
 * A session starts when PREFLIGHT begins (the buffer is cleared) and stops a
 * short while after DONE or FAULT, after which the contents stay frozen until
 * the next session or a power cycle. RAM contents are lost on power off, so
 * download the log before switching the drone off.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_ringlog.h"

/** Must be called from appInit() (registers the memory handler). */
void ahoverDatalogInit(void);

void ahoverDatalogStartSession(uint16_t sampleHz, uint32_t nowMs);
void ahoverDatalogStopSession(uint8_t finalState, uint8_t finalReason);
bool ahoverDatalogIsRecording(void);

/** Appends only while a session is recording. */
void ahoverDatalogAppend(const ahoverRecord_t* rec);

uint16_t ahoverDatalogCount(void);
