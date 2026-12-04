/**
 * ahover_watchdog.c - Flight task watchdog. See ahover_watchdog.h.
 *
 * The landing command goes through the same actuator as the state machine.
 * The high-level commander serialises trajectory changes with its own lock,
 * so calling it from this task is safe. When the flight task resumes it sees
 * ahoverWatchdogTripped() and follows the landing instead of commanding again.
 * If the flight task never resumes, the planner still stops the motors at
 * touchdown and the supervisor disarms after its landing timeout.
 */
#include "ahover_watchdog.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_actuator.h"
#include "ahover_config.h"
#include "ahover_flight.h"
#include "ahover_types.h"

static bool initialised;
static uint32_t lastHeartbeat;
static uint32_t lastHeartbeatMs;
static volatile bool tripped;

void ahoverWatchdogCheck(uint32_t nowMs) {
  const uint32_t hb = ahoverFlightHeartbeat();
  if (!initialised || hb != lastHeartbeat) {
    initialised = true;
    lastHeartbeat = hb;
    lastHeartbeatMs = nowMs;
  }

  const uint8_t state = ahoverFlightGetState();
  const bool airborne = (state == AHOVER_STATE_TAKEOFF) || (state == AHOVER_STATE_HOVER);
  if (!airborne) {
    /* Re-arm for the next flight once the state machine has moved on. */
    if (state != AHOVER_STATE_LAND) {
      tripped = false;
    }
    return;
  }

  if (!tripped && (uint32_t)(nowMs - lastHeartbeatMs) > AHOVER_WATCHDOG_STALL_MS) {
    tripped = true;
    const int rc = ahoverActuatorLand(ahoverFlightDescentRate());
    DEBUG_PRINT("WATCHDOG: flight task stalled for %u ms, landing (rc %d)\n",
                (unsigned)(nowMs - lastHeartbeatMs), rc);
  }
}

bool ahoverWatchdogTripped(void) {
  return tripped;
}
