/**
 * ahover_flight.h - Flight state machine task.
 *
 *   INIT -> IDLE -> PREFLIGHT -> FLIGHT -> TOUCHDOWN -> DONE
 *              ^        |           |
 *              |__abort_|           the InspectionDrone core is in control:
 *                                   TAKEOFF, GOVERNED, RETREAT, HOVER, DONE,
 *                                   LAND, REFUSED (src/inspection/)
 *   any unrecoverable condition -> FAULT (latched until reboot)
 */
#pragma once

#include <stdint.h>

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
