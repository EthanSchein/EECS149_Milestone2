/**
 * ahover_datalog.h - Onboard flight log, downloadable after landing over USB
 * or Bluetooth.
 *
 * Records are kept in a ring buffer in CCM RAM and exposed read-only through
 * the firmware's memory subsystem as a MEM_TYPE_APP memory: the firmware's own
 * memory-read protocol (CRTP port 4) serves it over whichever link is active.
 * Use tools/ahover_download_log.py (cflib, USB) or tools/ahover_ble.py log
 * (Bluetooth) to fetch and decode it.
 *
 * While the drone is flying only the header and the parameter block can be
 * read: the records are being written, and a client must not be able to load
 * the drone with a bulk transfer in the air. The newest record is always
 * available on its own (ahoverDatalogGetLatest), which is what the live view
 * over Bluetooth uses.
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

/** @p params: the parameter set latched for this session (stored in the log). */
void ahoverDatalogStartSession(uint16_t sampleHz, uint32_t nowMs, const ahoverLogParams_t* params);
void ahoverDatalogStopSession(uint8_t finalState, uint8_t finalReason);
bool ahoverDatalogIsRecording(void);

/** Publish the record of the cycle just finished: it becomes the latest
 *  record, and is appended to the ring while a session is recording. */
void ahoverDatalogPublish(const ahoverRecord_t* rec);

/** Copy the latest published record (all zero before the first one). */
void ahoverDatalogGetLatest(ahoverRecord_t* rec);

uint16_t ahoverDatalogCount(void);
