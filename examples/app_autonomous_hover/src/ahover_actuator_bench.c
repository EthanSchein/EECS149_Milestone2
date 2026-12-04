/**
 * ahover_actuator_bench.c - Bench (dry-run) actuator. Linked by default.
 *
 * Guarantees of a bench image:
 *  - This file does not include crtp_commander_high_level.h and the app never
 *    calls any high-level commander function, so it cannot generate flight
 *    setpoints. (Check with: arm-none-eabi-nm on the app objects, see README.)
 *  - The only supervisor call that changes state is supervisorRequestArming(false):
 *    if anything arms the real supervisor (e.g. the Arm button in cfclient), it
 *    is disarmed again within one flight-loop period (50 ms). The motors are
 *    only allowed to run while armed (supervisorAreMotorsAllowedToRun()).
 *
 * Everything else is simulated so the state machine, safety monitor, LEDs and
 * onboard log behave as in flight:
 *  - "arming" succeeds if the real supervisor could arm (supervisorCanArm());
 *  - takeoff/landing finish after height / rate seconds;
 *  - "flying" ends 2 s after the landing finishes, like the supervisor's
 *    thrust-based hysteresis.
 * Tumble / lock / crash flags still come from the real supervisor, so turning
 * the drone over during a dry run exercises the FAULT path.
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
  SIM_TAKEOFF,
  SIM_LANDING,
  SIM_SPINDOWN,
} simPhase_t;

static bool simArmed;
static simPhase_t simPhase = SIM_GROUND;
static uint32_t simPhaseStartMs;
static uint32_t simDurationMs;
static float simHeightM;

static uint32_t nowMs(void) {
  return T2M(xTaskGetTickCount());
}

static uint32_t durationMs(float distanceM, float rateMps) {
  if (!(rateMps > 0.0f) || !(distanceM > 0.0f)) {
    return 0;
  }
  return (uint32_t)(1000.0f * distanceM / rateMps);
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

  if (simPhase == SIM_LANDING && (uint32_t)(now - simPhaseStartMs) >= simDurationMs) {
    simPhase = SIM_SPINDOWN;
    simPhaseStartMs = now;
  } else if (simPhase == SIM_SPINDOWN && (uint32_t)(now - simPhaseStartMs) >= SIM_SPINDOWN_MS) {
    simPhase = SIM_GROUND;
    simPhaseStartMs = now;
  }
}

void ahoverActuatorGetStatus(ahoverSystemStatus_t* sys) {
  const uint32_t now = nowMs();

  /* Real supervisor */
  sys->canArm  = supervisorCanArm();
  sys->tumbled = supervisorIsTumbled();
  sys->locked  = supervisorIsLocked();
  sys->crashed = supervisorIsCrashed();

  /* Simulated */
  sys->armed = simArmed;
  sys->canFly = simArmed;
  sys->isFlying = (simPhase == SIM_TAKEOFF) || (simPhase == SIM_LANDING) || (simPhase == SIM_SPINDOWN);
  sys->hlStopped = (simPhase == SIM_GROUND) || (simPhase == SIM_SPINDOWN);
  sys->hlTrajFinished = (simPhase != SIM_LANDING && simPhase != SIM_TAKEOFF) ||
                        ((uint32_t)(now - simPhaseStartMs) >= simDurationMs);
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
  if (simPhase == SIM_TAKEOFF || simPhase == SIM_LANDING || simPhase == SIM_SPINDOWN) {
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

int ahoverActuatorTakeoff(float heightM, float velocityMps) {
  if (!simArmed || simPhase != SIM_GROUND) {
    return 1;
  }
  DEBUG_PRINT("[BENCH] would take off to %.2f m at %.2f m/s\n", (double)heightM, (double)velocityMps);
  simHeightM = heightM;
  simPhase = SIM_TAKEOFF;
  simPhaseStartMs = nowMs();
  simDurationMs = durationMs(heightM, velocityMps);
  return 0;
}

int ahoverActuatorLand(float velocityMps) {
  if (simPhase != SIM_TAKEOFF) {
    return 1;
  }
  DEBUG_PRINT("[BENCH] would land at %.2f m/s\n", (double)velocityMps);
  simPhase = SIM_LANDING;
  simPhaseStartMs = nowMs();
  simDurationMs = durationMs(simHeightM, velocityMps);
  return 0;
}

void ahoverActuatorStopMotorsBackstop(void) {
  DEBUG_PRINT("[BENCH] would stop the trajectory planner (motors off)\n");
  simPhase = SIM_SPINDOWN;
  simPhaseStartMs = nowMs();
}
