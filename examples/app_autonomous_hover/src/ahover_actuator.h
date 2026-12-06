/**
 * ahover_actuator.h - The only interface through which the app can arm the
 * drone or command flight.
 *
 * Two implementations exist and exactly one is linked (see src/Kbuild):
 *  - ahover_actuator_flight.c (make AHOVER_FLIGHT=1): supervisor arming and
 *    velocity setpoints to the firmware's commander.
 *  - ahover_actuator_bench.c  (default): simulates arming and "flying", never
 *    includes the commander and keeps the real supervisor disarmed at all
 *    times. The motors cannot be started by this app.
 *
 * Keeping actuation behind this interface lets the core, the state machine and
 * the safety logic run unchanged in both images, so a bench image evaluates
 * the real contracts on the real sensors while the drone is carried by hand.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_types.h"

/** Human-readable image type for boot messages. */
const char* ahoverActuatorName(void);

/** Called once per flight-loop iteration before the state machine runs. */
void ahoverActuatorPeriodic(uint32_t nowMs);

/** Fill the supervisor fields of @p sys. */
void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys);

/** Request arming. Only valid on the ground; returns false if refused. */
bool ahoverActuatorArm(void);

/** Disarm, but only if not flying (never used to cut motors in the air).
 *  Returns true if the system is disarmed afterwards. */
bool ahoverActuatorDisarm(void);

/** Outside a flight session: disarm anything that armed the system while it
 *  is not flying, so the app owns arming. */
void ahoverActuatorHoldDisarmed(void);

/** Send one velocity setpoint in the body frame (x forward, y left, z up;
 *  yaw rate in deg/s, positive = yaw increases). The firmware's own
 *  controllers track it. The supervisor levels the drone if no setpoint
 *  arrives for 0.5 s and stops the motors after 2 s, so this (or
 *  ahoverActuatorMotorsOff) must be called every cycle of a flight. */
void ahoverActuatorSetVelocity(float vx, float vy, float vz, float yawRateDps);

/** Send a null setpoint: motors off. Also to be repeated every cycle until
 *  the supervisor reports "not flying"; a silent commander would make it lock
 *  the drone. */
void ahoverActuatorMotorsOff(void);

/** After landing: hand the commander back, so that other setpoint sources
 *  (cfclient, the high-level commander) work again without a reboot. */
void ahoverActuatorRelease(void);
