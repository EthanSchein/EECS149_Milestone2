/**
 * ahover_actuator.h - The only interface through which the app can arm the
 * drone or command flight.
 *
 * Two implementations exist and exactly one is linked (see src/Kbuild):
 *  - ahover_actuator_flight.c (make AHOVER_FLIGHT=1): supervisor arming and the
 *    firmware's high-level commander.
 *  - ahover_actuator_bench.c  (default): simulates arming and the flight
 *    timeline, never includes the high-level commander and keeps the real
 *    supervisor disarmed at all times. The motors cannot be started by this app.
 *
 * Keeping actuation behind this interface lets the state machine and safety
 * logic run unchanged in both images, so bench tests exercise the real logic.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_types.h"

/** Human-readable image type for boot messages. */
const char* ahoverActuatorName(void);

/** Called once per flight-loop iteration before the state machine runs. */
void ahoverActuatorPeriodic(uint32_t nowMs);

/** Fill the supervisor / high-level-commander fields of @p sys. */
void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys);

/** Request arming. Only valid on the ground; returns false if refused. */
bool ahoverActuatorArm(void);

/** Disarm, but only if not flying (never used to cut motors in the air).
 *  Returns true if the system is disarmed afterwards. */
bool ahoverActuatorDisarm(void);

/** Outside a flight session: disarm anything that armed the system while it
 *  is not flying, so the app owns arming. */
void ahoverActuatorHoldDisarmed(void);

/** Vertical takeoff from the current position to an absolute height.
 *  Returns 0 on success (high-level commander error code otherwise). */
int ahoverActuatorTakeoff(float heightM, float velocityMps);

/** Vertical landing to z = 0. The high-level commander turns the motors off
 *  by itself when the landing trajectory ends. Returns 0 on success. */
int ahoverActuatorLand(float velocityMps);

/** Last-resort backstop if a landing overruns: stop the trajectory planner,
 *  which requests motors off. Only used after the descent time has elapsed by
 *  a wide margin, i.e. when the drone should already be on the ground. */
void ahoverActuatorStopMotorsBackstop(void);
