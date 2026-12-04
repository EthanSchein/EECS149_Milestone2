/**
 * ahover_watchdog.h - Independent check that the flight task is alive.
 *
 * Runs in the sensor acquisition task (a different FreeRTOS task than the
 * state machine). If the flight task stops advancing its heartbeat for
 * AHOVER_WATCHDOG_STALL_MS while the drone is in TAKEOFF or HOVER, the
 * watchdog commands a controlled landing itself. Without it, a stalled flight
 * task would leave the high-level commander holding the hover setpoint until
 * the battery ran out.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/** Call once per sensor sample. */
void ahoverWatchdogCheck(uint32_t nowMs);

/** True once the watchdog has commanded a landing during this flight. */
bool ahoverWatchdogTripped(void);
