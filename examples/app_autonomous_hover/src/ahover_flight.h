/**
 * ahover_flight.h - Flight state machine task.
 *
 *                START (Bluetooth, ahover_start.h)
 *   INIT -> IDLE ------> PREFLIGHT -> FLIGHT -> TOUCHDOWN -> DONE
 *            ^  ^           |           |                    |
 *            |  |__abort____|           the InspectionDrone  |
 *            |                          core is in control   |
 *            |___ log frozen, mission state reset ___________|
 *
 *   any unrecoverable condition -> FAULT (latched until reboot)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_start.h"
#include "ahover_types.h"

/** Create the flight task. Called from appInit(). */
void ahoverFlightInit(void);

/** A new sensor snapshot was published: run one cycle. Called by the sensor
 *  task. */
void ahoverFlightNotifySample(void);

/** Current ahoverState_t (thread-safe read). */
uint8_t ahoverFlightGetState(void);

/** Last ahoverReason_t (thread-safe read). */
uint8_t ahoverFlightGetReason(void);

/** Incremented on every flight-loop iteration (for the watchdog). */
uint32_t ahoverFlightHeartbeat(void);

/** The latched flight envelope (for the watchdog's failsafe landing). */
ahoverPlan_t ahoverFlightPlan(void);

/** Link task: post a START request (ahover_start.h). The flight task decides
 *  it at its next cycle. Returns the request's sequence number. */
uint32_t ahoverFlightPostStart(uint8_t token, uint8_t nonce);

/** Link task: the decision on request @p seq, once the flight task has made
 *  it (true). */
bool ahoverFlightStartDecision(uint32_t seq, ahoverStartReply_t* out);

/** The current start token (published in STATUS). */
uint8_t ahoverFlightStartToken(void);
