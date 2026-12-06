/**
 * ahover_watchdog.c - Flight task watchdog and failsafe landing. See
 * ahover_watchdog.h.
 *
 * The setpoints go through the same actuator as the flight task's. The
 * commander takes the newest setpoint of the highest priority, and both tasks
 * use the same priority, so once the watchdog has tripped the flight task (if
 * it comes back) stops sending and only follows the landing to the end
 * (ahover_flight.c, TOUCHDOWN). If it never comes back, the watchdog keeps
 * sending "motors off" and the supervisor disarms after its landing timeout.
 */
#include "ahover_watchdog.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_actuator.h"
#include "ahover_config.h"
#include "ahover_flight.h"
#include "ahover_safety.h"

static bool initialised;
static uint32_t lastHeartbeat;
static uint32_t lastHeartbeatMs;
static volatile bool tripped;
static ahoverFailsafe_t failsafe;
static bool offReported;

void ahoverWatchdogCheck(const ahoverSnapshot_t* s) {
  const uint32_t nowMs = s->timeMs;
  const uint32_t hb = ahoverFlightHeartbeat();
  if (!initialised || hb != lastHeartbeat) {
    initialised = true;
    lastHeartbeat = hb;
    lastHeartbeatMs = nowMs;
  }

  const uint8_t state = ahoverFlightGetState();
  if (state != AHOVER_STATE_FLIGHT && state != AHOVER_STATE_TOUCHDOWN) {
    tripped = false;   /* re-armed for the next flight */
    return;
  }

  if (!tripped) {
    if (state != AHOVER_STATE_FLIGHT || (uint32_t)(nowMs - lastHeartbeatMs) <= AHOVER_WATCHDOG_STALL_MS) {
      return;
    }
    const ahoverPlan_t plan = ahoverFlightPlan();
    /* Worst case: from the ceiling, at the landing rate. */
    const uint32_t maxMs = (uint32_t)(1000.0f * (plan.heightM + AHOVER_CEILING_MARGIN_M) / plan.descentMps) +
                           AHOVER_FAILSAFE_MARGIN_MS;
    ahoverFailsafeStart(&failsafe, nowMs, maxMs);
    offReported = false;
    tripped = true;
    DEBUG_PRINT("WATCHDOG: flight task stalled for %u ms, failsafe landing\n",
                (unsigned)(nowMs - lastHeartbeatMs));
  }

  /* The landing is the watchdog's until the state machine leaves the flight. */
  if (ahoverFailsafeStep(&failsafe, s, nowMs)) {
    ahoverActuatorMotorsOff();
    if (!offReported) {
      offReported = true;
      DEBUG_PRINT("WATCHDOG: motors off\n");
    }
  } else {
    ahoverActuatorSetVelocity(0.0f, 0.0f, -ahoverFlightPlan().descentMps, 0.0f);
  }
}

bool ahoverWatchdogTripped(void) {
  return tripped;
}
