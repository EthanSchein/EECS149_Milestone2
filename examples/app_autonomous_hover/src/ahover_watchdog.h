/**
 * ahover_watchdog.h - Independent check that the flight task is alive, and the
 * failsafe landing if it is not.
 *
 * Runs in the sensor acquisition task (a different FreeRTOS task than the
 * state machine and the core). The flight task sends a setpoint every 100 ms;
 * if it stops, the supervisor would level the drone after 0.5 s, keep the last
 * vertical speed, and after 2 s cut the motors and lock, wherever the drone
 * is. Before that happens the watchdog takes over the setpoints: a fixed slow
 * descent with no horizontal motion, motors off on the ground
 * (ahoverFailsafe_t, ahover_safety.h). It needs nothing from the flight task
 * or the core, which may be what stopped.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_types.h"

/** Call once per sensor sample, with that sample. */
void ahoverWatchdogCheck(const ahoverSnapshot_t* s);

/** True once the watchdog has taken over the landing of this flight. While it
 *  is true the flight task must not send setpoints. */
bool ahoverWatchdogTripped(void);
