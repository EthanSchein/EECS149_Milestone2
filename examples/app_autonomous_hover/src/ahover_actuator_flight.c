/**
 * ahover_actuator_flight.c - Real actuation via the supervisor and the
 * commander. Linked only into flight images (make AHOVER_FLIGHT=1).
 *
 * How the firmware pieces fit together (src/modules/src/stabilizer.c):
 *
 *  Every stabilizer step (1 kHz) the loop
 *   1. runs the state estimator (Kalman, fed by IMU + flow + ToF);
 *   2. takes the newest setpoint from the commander (the one with the highest
 *      priority that was sent last);
 *   3. lets the supervisor update its state and, if needed, override the
 *      setpoint (e.g. null setpoint when locked/tumbled, level attitude when
 *      the setpoint is older than 0.5 s);
 *   4. runs the controller (PID by default) and drives the motors only if
 *      supervisorAreMotorsAllowedToRun().
 *
 *  So this app never touches motors or the controller directly. It:
 *   - arms through supervisorRequestArming(true) (only accepted in the
 *     supervisor state "pre-flight checks passed", see supervisorCanArm());
 *   - sends the core's velocity setpoint with commanderSetSetpoint() once per
 *     core step (100 ms). The setpoint stays in force until the next one, the
 *     firmware's velocity PID (100 Hz) and attitude PID (500 Hz) track it;
 *   - stops the motors with a null setpoint, as the CRTP "stop" setpoint does.
 *
 *  Setpoint mapping (the same modes as the CRTP velocity setpoints):
 *     mode.x/y/z = modeVelocity, velocity_body = true   body-frame velocity
 *     mode.yaw   = modeVelocity, attitudeRate.yaw       yaw rate, deg/s
 *  The controller integrates the yaw rate into a yaw angle setpoint, so the
 *  core's "yaw rate = -k * yaw" pulls the heading back to the takeoff heading.
 *
 *  Priority: the app uses the highest commander priority. Setpoints streamed
 *  by a CRTP client (USB or Bluetooth) and high-level commands rank lower and
 *  are ignored while the app is flying; the supervisor's emergency stop is not
 *  a setpoint and always works.
 *
 *  All supervisor protections (tumble/crash detection, emergency stop,
 *  commander watchdog, preflight and landing timeouts) stay active.
 */
#include "ahover_actuator.h"

#include <string.h>

#include "autoconf.h"
#include "commander.h"
#include "supervisor.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"

#if !AHOVER_FLIGHT_BUILD
#error "ahover_actuator_flight.c must only be linked into flight images (make AHOVER_FLIGHT=1)"
#endif

/* The brushed CF2.1 auto-arms unless this is set (supervisor.c: AUTO_ARMING).
 * app-config sets it; refuse to build a flight image without it. */
#ifndef CONFIG_MOTORS_REQUIRE_ARMING
#error "Flight images require CONFIG_MOTORS_REQUIRE_ARMING=y (see app-config) so the drone never auto-arms"
#endif

/* Armed-but-not-flying must not spin the propellers of the brushed CF2.1. */
#if defined(CONFIG_MOTORS_DEFAULT_IDLE_THRUST) && (CONFIG_MOTORS_DEFAULT_IDLE_THRUST != 0)
#error "This app expects CONFIG_MOTORS_DEFAULT_IDLE_THRUST=0 (see app-config)"
#endif

#define SETPOINT_PRIORITY COMMANDER_PRIORITY_EXTRX

const char* ahoverActuatorName(void) {
  return "FLIGHT image (can arm and fly)";
}

void ahoverActuatorPeriodic(uint32_t nowMs) {
  (void)nowMs;
}

void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys) {
  sys->canArm   = supervisorCanArm();
  sys->armed    = supervisorIsArmed();
  sys->canFly   = supervisorCanFly();
  sys->isFlying = supervisorIsFlying();
  sys->tumbled  = supervisorIsTumbled();
  sys->locked   = supervisorIsLocked();
  sys->crashed  = supervisorIsCrashed();
}

bool ahoverActuatorArm(void) {
  if (!supervisorCanArm()) {
    return false;
  }
  return supervisorRequestArming(true);
}

bool ahoverActuatorDisarm(void) {
  /* Disarming while flying makes the supervisor go Flying -> Reset, which
   * stops the motors abruptly. Never do that from here. */
  if (supervisorIsFlying()) {
    return false;
  }
  return supervisorRequestArming(false);
}

void ahoverActuatorHoldDisarmed(void) {
  if (supervisorIsArmed() && !supervisorIsFlying()) {
    supervisorRequestArming(false);
    DEBUG_PRINT("disarmed: arming is only allowed by the app's start sequence\n");
  }
}

void ahoverActuatorSetVelocity(float vx, float vy, float vz, float yawRateDps) {
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x = modeVelocity;
  sp.mode.y = modeVelocity;
  sp.mode.z = modeVelocity;
  sp.velocity.x = vx;
  sp.velocity.y = vy;
  sp.velocity.z = vz;
  sp.velocity_body = true;
  sp.mode.yaw = modeVelocity;
  sp.attitudeRate.yaw = yawRateDps;
  commanderSetSetpoint(&sp, SETPOINT_PRIORITY);
}

void ahoverActuatorMotorsOff(void) {
  /* All modes disabled and zero thrust: the controller cuts the power. */
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  commanderSetSetpoint(&sp, SETPOINT_PRIORITY);
}

void ahoverActuatorRelease(void) {
  commanderRelaxPriority();
}
