/**
 * ahover_flight.h - Flight state machine task.
 *
 *   INIT -> IDLE -> PREFLIGHT -> TAKEOFF -> HOVER -> LAND -> DONE
 *              ^        |            \________\________/
 *              |__abort_|        any recoverable condition -> LAND
 *   any unrecoverable condition -> FAULT (latched until reboot)
 */
#pragma once

#include <stdint.h>

/** Create the flight task. Called from appInit(). */
void ahoverFlightInit(void);

/** Current ahoverState_t (thread-safe read). */
uint8_t ahoverFlightGetState(void);

/** Last ahoverReason_t (thread-safe read). */
uint8_t ahoverFlightGetReason(void);

/** Incremented on every flight-loop iteration (for the watchdog). */
uint32_t ahoverFlightHeartbeat(void);

/** Descent rate of the latched flight plan, m/s (for the watchdog). */
float ahoverFlightDescentRate(void);
