/**
 * ahover_actuator_bench.c - Bench (dry-run) actuator. Linked by default.
 *
 * Guarantees of a bench image:
 *  - This file does not include commander.h and never sends a setpoint, so the
 *    app cannot make the motors turn. (Check with: arm-none-eabi-nm on the app
 *    objects, see README.)
 *  - The only supervisor call that changes state is supervisorRequestArming(false):
 *    if anything arms the real supervisor (e.g. the Arm button in cfclient), it
 *    is disarmed again within one flight-loop period (100 ms). The motors are
 *    only allowed to run while armed (supervisorAreMotorsAllowedToRun()).
 *
 * Everything else is simulated so the core, the state machine, the envelope
 * monitor, LEDs and the onboard log behave as in flight:
 *  - "arming" succeeds if the real supervisor could arm (supervisorCanArm());
 *  - "flying" starts with the first velocity setpoint and ends 2 s after the
 *    motors-off request, like the supervisor's thrust-based hysteresis.
 * The sensors are real. Carried by hand, the drone goes through the core's
 * modes exactly as it would in the air: lift it to the takeoff height for the
 * A9 check, bring it toward the wall for the governor and RETREAT, cover a
 * sensor for HOVER and LAND. Tumble / lock / crash flags still come from the
 * real supervisor, so turning the drone over exercises the FAULT path.
 *
 * Exception not covered by this app: cfclient's propeller test (health
 * module) drives the motors directly when requested by the user.
 */
#include "ahover_actuator.h"

#include "FreeRTOS.h"
#include "task.h"

#include "supervisor.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"

#if AHOVER_FLIGHT_BUILD
#error "ahover_actuator_bench.c must only be linked into bench images"
#endif

#define SIM_SPINDOWN_MS 2000

typedef enum {
  SIM_GROUND = 0,
  SIM_FLYING,
  SIM_SPINDOWN,
} simPhase_t;

static bool simArmed;
static simPhase_t simPhase = SIM_GROUND;
static uint32_t simPhaseStartMs;

static uint32_t nowMs(void) {
  return T2M(xTaskGetTickCount());
}

const char* ahoverActuatorName(void) {
  return "BENCH image (motors disabled, flight is simulated)";
}

void ahoverActuatorPeriodic(uint32_t now) {
  /* Keep the real supervisor disarmed whatever requested arming. */
  if (supervisorIsArmed()) {
    supervisorRequestArming(false);
    DEBUG_PRINT("[BENCH] arming request reverted: bench images never arm\n");
  }

  if (simPhase == SIM_SPINDOWN && (uint32_t)(now - simPhaseStartMs) >= SIM_SPINDOWN_MS) {
    simPhase = SIM_GROUND;
    simPhaseStartMs = now;
  }
}

void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys) {
  /* Real supervisor */
  sys->canArm  = supervisorCanArm();
  sys->tumbled = supervisorIsTumbled();
  sys->locked  = supervisorIsLocked();
  sys->crashed = supervisorIsCrashed();

  /* Simulated */
  sys->armed = simArmed;
  sys->canFly = simArmed;
  sys->isFlying = (simPhase == SIM_FLYING) || (simPhase == SIM_SPINDOWN);
}

bool ahoverActuatorArm(void) {
  if (!supervisorCanArm()) {
    return false;
  }
  simArmed = true;
  DEBUG_PRINT("[BENCH] would arm the supervisor now\n");
  return true;
}

bool ahoverActuatorDisarm(void) {
  if (simPhase != SIM_GROUND) {
    return false;
  }
  if (simArmed) {
    DEBUG_PRINT("[BENCH] would disarm the supervisor now\n");
  }
  simArmed = false;
  return true;
}

void ahoverActuatorHoldDisarmed(void) {
  /* The real supervisor is already held disarmed in ahoverActuatorPeriodic(). */
}

void ahoverActuatorSetVelocity(float vx, float vy, float vz, float yawRateDps) {
  (void)yawRateDps;
  if (!simArmed) {
    return;
  }
  /* Called every 100 ms: only report the start. The setpoints themselves are
   * in the log (insp.vx/vy/vz) and in the onboard record. */
  if (simPhase != SIM_FLYING) {
    DEBUG_PRINT("[BENCH] would start flying: first setpoint vx %.2f vy %.2f vz %.2f m/s\n",
                (double)vx, (double)vy, (double)vz);
    simPhase = SIM_FLYING;
    simPhaseStartMs = nowMs();
  }
}

void ahoverActuatorMotorsOff(void) {
  if (simPhase == SIM_FLYING) {
    DEBUG_PRINT("[BENCH] would stop the motors now\n");
    simPhase = SIM_SPINDOWN;
    simPhaseStartMs = nowMs();
  }
}

void ahoverActuatorRelease(void) {
}
