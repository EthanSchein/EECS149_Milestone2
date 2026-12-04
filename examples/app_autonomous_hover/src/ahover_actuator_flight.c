/**
 * ahover_actuator_flight.c - Real actuation via the supervisor and the
 * high-level commander. Linked only into flight images (make AHOVER_FLIGHT=1).
 *
 * How the firmware pieces fit together (src/modules/src/stabilizer.c):
 *
 *  Every stabilizer step (1 kHz) the loop
 *   1. runs the state estimator (Kalman, fed by IMU + flow + ToF);
 *   2. blocks the high-level (HL) commander unless supervisorCanFly();
 *   3. asks the HL commander for a setpoint (if it is following a trajectory)
 *      and passes it to the commander with priority COMMANDER_PRIORITY_HIGHLEVEL;
 *   4. lets the supervisor update its state and, if needed, override the
 *      setpoint (e.g. null setpoint when locked/tumbled);
 *   5. runs the controller (PID by default) and drives the motors only if
 *      supervisorAreMotorsAllowedToRun().
 *
 *  So this app never touches motors or the controller directly. It:
 *   - arms through supervisorRequestArming(true) (only accepted in the
 *     supervisor state "pre-flight checks passed", see supervisorCanArm());
 *   - plans trajectories with crtpCommanderHighLevelTakeoffWithVelocity() /
 *     LandWithVelocity(). The HL commander then generates smooth position
 *     setpoints onboard every step, so no radio link or streaming is needed
 *     and the supervisor's commander watchdog stays satisfied;
 *   - relies on the planner's LANDING mode, which switches the motors off
 *     itself when the landing trajectory ends (planner.c: LANDING -> IDLE,
 *     crtp_commander_high_level.c: IDLE -> null setpoint).
 *
 *  All supervisor protections (tumble/crash detection, emergency stop,
 *  commander watchdog, preflight and landing timeouts) stay active.
 */
#include "ahover_actuator.h"

#include "autoconf.h"
#include "crtp_commander_high_level.h"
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
  sys->hlStopped      = crtpCommanderHighLevelIsStopped();
  sys->hlTrajFinished = crtpCommanderHighLevelIsTrajectoryFinished();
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

int ahoverActuatorTakeoff(float heightM, float velocityMps) {
  /* relative = false: heightM is an absolute z. Uses the current yaw, so the
   * heading at takeoff is held; x/y of the trajectory are the current
   * position, so the drone hovers above its takeoff point. */
  return crtpCommanderHighLevelTakeoffWithVelocity(heightM, velocityMps, false);
}

int ahoverActuatorLand(float velocityMps) {
  /* Absolute target z = 0. Note: the planner also accepts a landing request
   * from the ground (it would spin up), so the state machine only calls this
   * from TAKEOFF or HOVER. */
  return crtpCommanderHighLevelLandWithVelocity(0.0f, velocityMps, false);
}

void ahoverActuatorStopMotorsBackstop(void) {
  crtpCommanderHighLevelStop();
}
