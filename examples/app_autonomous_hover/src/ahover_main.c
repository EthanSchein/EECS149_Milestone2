/**
 * ahover_main.c - Entry point of the autonomous hover app, plus its param and
 * log definitions.
 *
 * How the app layer starts (src/modules/src/app_handler.c, system.c):
 *  - With CONFIG_APP_ENABLE=y, systemInit() calls appInit() from the system
 *    task, *before* memInit(), deckInit() and crtpMemInit().
 *  - The firmware's default appInit() is a weak symbol that creates one task
 *    running appMain() after systemWaitStart().
 *
 * This app overrides appInit() because it must register a MEM_TYPE_APP memory
 * handler (for downloading the onboard log), and the memory subsystem stops
 * accepting registrations as soon as its CRTP task starts, which happens
 * before appMain() would run. Overriding appInit() is the documented way to
 * take control (docs/userguides/app_layer.md); no task is then created for
 * appMain(), so this file creates its own two tasks.
 *
 * Nothing here arms the drone or touches the motors. Those calls only exist
 * in ahover_actuator_flight.c, which is linked only into flight images.
 */
#include <stdbool.h>
#include <stdint.h>

#include "app.h"

#include "log.h"
#include "param.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_config.h"
#include "ahover_datalog.h"
#include "ahover_flight.h"
#include "ahover_led.h"
#include "ahover_link.h"
#include "ahover_main.h"
#include "ahover_sensors.h"

ahoverParams_t ahoverParams = {
  .enable       = 0,
  .land         = 0,
  .height       = AHOVER_DEFAULT_HEIGHT_M,
  .hoverTime    = AHOVER_DEFAULT_HOVER_S,
  .upRate       = AHOVER_DEFAULT_ASCENT_MPS,
  .downRate     = AHOVER_DEFAULT_DESCENT_MPS,
  .sampleHz     = AHOVER_DEFAULT_SAMPLE_HZ,
  .vbatTakeoff  = AHOVER_VBAT_TAKEOFF_MIN_V,
  .vbatLand     = AHOVER_VBAT_LAND_V,
  .clearHoriz   = AHOVER_CLEAR_HORIZ_M,
  .geofence     = AHOVER_GEOFENCE_M,
  .flowSqualMin = AHOVER_FLOW_SQUAL_MIN,
  .varZMax      = AHOVER_VARZ_MAX,
  .flightBuild  = AHOVER_FLIGHT_BUILD,
  .testStall    = 0,
  .horizDiag    = AHOVER_FLIGHT_BUILD ? 0 : 1,   /* bench default: diagnostic-only */
};

ahoverTelemetry_t ahoverTlm;

void appInit(void) {
  /* Order matters: the memory handler must be registered here, before the
   * memory subsystem's task starts (see file comment). */
  ahoverDatalogInit();
  ahoverLedInit();
  ahoverSensorsInit();
  ahoverFlightInit();
  ahoverLinkInit();
}

/* Not called: overriding appInit() means the firmware never starts appMain().
 * Defined because app.h declares it and src/modules/src/app_handler.c
 * references it. */
void appMain(void) {
}

/**
 * Autonomous hover app settings. Profile values are latched when the preflight
 * sequence starts, so changes during a flight have no effect.
 */
PARAM_GROUP_START(ahover)
/** @brief 1 = accept the start gesture (set before unplugging USB). Cleared automatically at takeoff. */
PARAM_ADD(PARAM_UINT8, enable, &ahoverParams.enable)
/** @brief Set to 1 to land now (in flight) or cancel the preflight sequence. Self-clearing. */
PARAM_ADD(PARAM_UINT8, land, &ahoverParams.land)
/** @brief Target hover height [m], clamped to 0.2..1.5 */
PARAM_ADD(PARAM_FLOAT, height, &ahoverParams.height)
/** @brief Hover duration [s], clamped to 1..30 */
PARAM_ADD(PARAM_FLOAT, hoverTime, &ahoverParams.hoverTime)
/** @brief Ascent rate [m/s], clamped to 0.1..0.5 */
PARAM_ADD(PARAM_FLOAT, upRate, &ahoverParams.upRate)
/** @brief Descent rate [m/s], clamped to 0.1..0.5 */
PARAM_ADD(PARAM_FLOAT, downRate, &ahoverParams.downRate)
/** @brief Sensor acquisition and recording rate [Hz], clamped to 5..50 */
PARAM_ADD(PARAM_UINT8, sampleHz, &ahoverParams.sampleHz)
/** @brief Minimum resting battery voltage to start a flight [V] */
PARAM_ADD(PARAM_FLOAT, vbatTakeoff, &ahoverParams.vbatTakeoff)
/** @brief Land when the battery stays below this voltage [V] */
PARAM_ADD(PARAM_FLOAT, vbatLand, &ahoverParams.vbatLand)
/** @brief Minimum front/back/left/right clearance [m] */
PARAM_ADD(PARAM_FLOAT, clearHoriz, &ahoverParams.clearHoriz)
/** @brief Maximum horizontal drift from the takeoff point [m] */
PARAM_ADD(PARAM_FLOAT, geofence, &ahoverParams.geofence)
/** @brief Land if motion.squal stays below this (0 = check disabled) */
PARAM_ADD(PARAM_UINT8, flowSqualMin, &ahoverParams.flowSqualMin)
/** @brief Land if kalman.varZ stays above this [m^2]; a filter reset gives 1.0 */
PARAM_ADD(PARAM_FLOAT, varZMax, &ahoverParams.varZMax)
/** @brief 1 if this image can fly, 0 for a bench image (read only) */
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, flightBuild, &ahoverParams.flightBuild)
#if !AHOVER_FLIGHT_BUILD
/** @brief Bench images only: 1 = stall the flight task for 1 s during a dry run, to test the watchdog */
PARAM_ADD(PARAM_UINT8, testStall, &ahoverParams.testStall)
/** @brief Bench images only: 1 (default) = horizontal clearance is reported but not enforced; 0 = enforced as in flight */
PARAM_ADD(PARAM_UINT8, horizDiag, &ahoverParams.horizDiag)
#endif
PARAM_GROUP_STOP(ahover)

/**
 * Autonomous hover app status. The raw measurements are available in the
 * firmware's own groups: range.*, motion.*, stateEstimate.*, pm.vbat.
 */
LOG_GROUP_START(ahover)
/** @brief App state: 0 INIT, 1 IDLE, 2 PREFLIGHT, 3 TAKEOFF, 4 HOVER, 5 LAND, 6 DONE, 7 FAULT */
LOG_ADD(LOG_UINT8, state, &ahoverTlm.state)
/** @brief Last abort / landing / fault reason code (see ahover_types.h) */
LOG_ADD(LOG_UINT8, reason, &ahoverTlm.reason)
/** @brief Preflight sub-phase: 0 countdown, 1 estimator reset, 2 converge, 3 arm */
LOG_ADD(LOG_UINT8, pfPhase, &ahoverTlm.pfPhase)
/** @brief Start gesture phase: 0 idle, 1 covering, 2 held, 3 releasing, 4 lockout, 5 fired */
LOG_ADD(LOG_UINT8, trigger, &ahoverTlm.trigger)
/** @brief Bit set of preflight checks currently failing (AHOVER_PF_* in ahover_safety.h) */
LOG_ADD(LOG_UINT32, pfFailed, &ahoverTlm.pfFailed)
/** @brief Range validity bits: 0 front, 1 back, 2 left, 3 right, 4 up, 5 down */
LOG_ADD(LOG_UINT8, rangeValid, &ahoverTlm.rangeValid)
/** @brief Number of sensor samples taken */
LOG_ADD(LOG_UINT32, samples, &ahoverTlm.samples)
/** @brief Age of the sensor snapshot used by the flight task [ms] */
LOG_ADD(LOG_UINT16, snapAge, &ahoverTlm.snapAgeMs)
/** @brief Records currently held in the onboard log buffer */
LOG_ADD(LOG_UINT16, recCount, &ahoverTlm.recCount)
/** @brief Time since the takeoff command [ms] */
LOG_ADD(LOG_UINT32, airMs, &ahoverTlm.airMs)
/** @brief Bit 4: an external setpoint source has priority over the HL commander; bit 6: supervisor armed; bit 7: horizontal clearance diagnostic-only (bench) */
LOG_ADD(LOG_UINT8, flags, &ahoverTlm.flags)
/** @brief Checks failing but not enforced (bench diagnostics), AHOVER_PF_* bits */
LOG_ADD(LOG_UINT32, pfAdvisory, &ahoverTlm.pfAdvisory)
/** @brief Horizontal directions closer than the clearance in the latest sample (bit 0 front, 1 back, 2 left, 3 right) */
LOG_ADD(LOG_UINT8, horizRaw, &ahoverTlm.horizRaw)
/** @brief Same, including the preflight hold (what the clearance check uses) */
LOG_ADD(LOG_UINT8, horizHeld, &ahoverTlm.horizHeld)
LOG_GROUP_STOP(ahover)
