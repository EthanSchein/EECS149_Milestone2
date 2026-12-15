/**
 * ahover_main.c - Entry point of the app, plus its param and log definitions.
 *
 * The app flies the InspectionDrone core (src/inspection/): a wall-following
 * controller whose components carry assume-guarantee contracts that are
 * evaluated at every step. The ahover_* modules are the platform around it.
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
 * appMain(), so this file creates its own tasks.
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
#include "ahover_hal.h"
#include "ahover_led.h"
#include "ahover_link.h"
#include "ahover_main.h"
#include "ahover_sensors.h"

ahoverParams_t ahoverParams = {
  .land         = 0,
  .vbatTakeoff  = AHOVER_VBAT_TAKEOFF_MIN_V,
  .clearHoriz   = AHOVER_CLEAR_HORIZ_M,
  .geofence     = AHOVER_GEOFENCE_M,
  .varZMax      = AHOVER_VARZ_MAX,
  .flightBuild  = AHOVER_FLIGHT_BUILD,
  .testStall    = 0,
  .horizDiag    = AHOVER_FLIGHT_BUILD ? 0 : 1,   /* bench default: diagnostic-only */
  .restAid      = 1,
};

ahoverTelemetry_t ahoverTlm;

/* Filled in appInit(): most defaults are the core's own (a function, not
 * constants), so that the two can never drift apart. */
ahoverInspParams_t ahoverInspParams;

ahoverInspTlm_t ahoverInsp = {
  .mode = AHOVER_INSP_MODE_NONE,
};

void appInit(void) {
  ahoverHalParamsDefault(&ahoverInspParams);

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
 * Platform settings. Values are latched when the preflight sequence starts,
 * so changes during a flight have no effect.
 */
PARAM_GROUP_START(ahover)
/** @brief Set to 1 to land now (in flight) or cancel the preflight sequence. Self-clearing. */
PARAM_ADD(PARAM_UINT8, land, &ahoverParams.land)
/** @brief Minimum resting battery voltage to start a flight [V] */
PARAM_ADD(PARAM_FLOAT, vbatTakeoff, &ahoverParams.vbatTakeoff)
/** @brief Minimum clearance [m]: all four sides before takeoff; front (plus a speed-dependent margin), back and right in flight. The left side is the wall and belongs to the contracts. */
PARAM_ADD(PARAM_FLOAT, clearHoriz, &ahoverParams.clearHoriz)
/** @brief Maximum sideways drift from the takeoff point [m] (the corridor is 0.5 m longer than insp.endX at both ends) */
PARAM_ADD(PARAM_FLOAT, geofence, &ahoverParams.geofence)
/** @brief Land if kalman.varZ stays above this [m^2]; a filter reset gives 1.0 */
PARAM_ADD(PARAM_FLOAT, varZMax, &ahoverParams.varZMax)
/** @brief 1 (default) = between the preflight reset and arming, a drone at rest on the floor is reported to the Kalman filter as not moving; 0 = optical flow only */
PARAM_ADD(PARAM_UINT8, restAid, &ahoverParams.restAid)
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
 * InspectionDrone mission and contract parameters. Defaults: the mission
 * values from ahover_config.h, everything else from the core's
 * insp_default_params(). Latched and clamped when the preflight sequence
 * starts; an inconsistent set blocks the start (log insp.cfgBits).
 */
PARAM_GROUP_START(insp)
/** @brief Forward speed along the wall [m/s], 0..0.6. 0 = stay at the takeoff point */
PARAM_ADD(PARAM_FLOAT, cruise, &ahoverInspParams.cruise)
/** @brief Distance along the wall at which the core holds position (DONE) [m] */
PARAM_ADD(PARAM_FLOAT, endX, &ahoverInspParams.endX)
/** @brief Time after takeoff at which the platform lands [s], 1..50 */
PARAM_ADD(PARAM_FLOAT, missionS, &ahoverInspParams.missionS)
/** @brief Time the end position is held before landing [s] */
PARAM_ADD(PARAM_FLOAT, doneHoldS, &ahoverInspParams.doneHoldS)
/** @brief Floor margin at which takeoff ends and A9 is checked [m], 0.3..1.5 */
PARAM_ADD(PARAM_FLOAT, tkoffH, &ahoverInspParams.tkoffH)
/** @brief Takeoff rate [m/s], 0.1..0.5 */
PARAM_ADD(PARAM_FLOAT, upRate, &ahoverInspParams.upRate)
/** @brief Landing rate [m/s], 0.1..0.5 */
PARAM_ADD(PARAM_FLOAT, downRate, &ahoverInspParams.downRate)
/** @brief Governor gain, both channels [1/s] */
PARAM_ADD(PARAM_FLOAT, alpha, &ahoverInspParams.alpha)
/** @brief Wall: clearance that must never be reached (d_min) [m] */
PARAM_ADD(PARAM_FLOAT, wDMin, &ahoverInspParams.wDMin)
/** @brief Wall: buffer [m]; the standoff is wDMin + wBuf */
PARAM_ADD(PARAM_FLOAT, wBuf, &ahoverInspParams.wBuf)
/** @brief Wall: fastest approach and retreat [m/s] */
PARAM_ADD(PARAM_FLOAT, wRate, &ahoverInspParams.wRate)
/** @brief Floor: clearance that must never be reached (d_min) [m] */
PARAM_ADD(PARAM_FLOAT, fDMin, &ahoverInspParams.fDMin)
/** @brief Floor: buffer [m]; the hold height is fDMin + fBuf */
PARAM_ADD(PARAM_FLOAT, fBuf, &ahoverInspParams.fBuf)
/** @brief Floor: fastest descent and climb under the governor [m/s] */
PARAM_ADD(PARAM_FLOAT, fRate, &ahoverInspParams.fRate)
/** @brief A6: land when the battery is below this [V] */
PARAM_ADD(PARAM_FLOAT, vMin, &ahoverInspParams.vMin)
/** @brief A6: land when motion.squal is below this */
PARAM_ADD(PARAM_FLOAT, qMin, &ahoverInspParams.qMin)
/** @brief A1: largest yaw from the takeoff heading at which the wall reading is trusted [deg] */
PARAM_ADD(PARAM_FLOAT, psiMax, &ahoverInspParams.psiMaxDeg)
/** @brief Measured wind along the wall [m/s]: the drone cannot sense it, so it must be told (contract W) */
PARAM_ADD(PARAM_FLOAT, windAlong, &ahoverInspParams.windAlong)
/** @brief Measured wind across, positive toward the wall [m/s] */
PARAM_ADD(PARAM_FLOAT, windCross, &ahoverInspParams.windCross)
/** @brief Measured vertical wind [m/s] */
PARAM_ADD(PARAM_FLOAT, windVert, &ahoverInspParams.windVert)
PARAM_GROUP_STOP(insp)

/**
 * App status. The raw measurements are available in the firmware's own
 * groups: range.*, motion.*, stateEstimate.*, pm.vbat.
 */
LOG_GROUP_START(ahover)
/** @brief App state: 0 INIT, 1 IDLE, 2 PREFLIGHT, 3 FLIGHT, 4 TOUCHDOWN, 5 DONE, 6 FAULT */
LOG_ADD(LOG_UINT8, state, &ahoverTlm.state)
/** @brief Last abort / landing / fault reason code (see ahover_types.h) */
LOG_ADD(LOG_UINT8, reason, &ahoverTlm.reason)
/** @brief Preflight sub-phase: 0 countdown, 1 estimator reset, 2 converge, 3 arm */
LOG_ADD(LOG_UINT8, pfPhase, &ahoverTlm.pfPhase)
/** @brief Start token a Bluetooth START must carry (changes on every return to IDLE and every accepted start) */
LOG_ADD(LOG_UINT8, startTok, &ahoverTlm.startToken)
/** @brief 1 = IDLE and every start check passes: a START would be accepted */
LOG_ADD(LOG_UINT8, startReady, &ahoverTlm.startReady)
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
/** @brief Time since the first setpoint of the flight [ms] */
LOG_ADD(LOG_UINT32, airMs, &ahoverTlm.airMs)
/** @brief Bit 4: an external setpoint source holds the commander; bit 6: supervisor armed; bit 7: horizontal clearance diagnostic-only (bench) */
LOG_ADD(LOG_UINT8, flags, &ahoverTlm.flags)
/** @brief Checks failing but not enforced (bench diagnostics), AHOVER_PF_* bits */
LOG_ADD(LOG_UINT32, pfAdvisory, &ahoverTlm.pfAdvisory)
/** @brief Horizontal directions closer than the clearance in the latest sample (bit 0 front, 1 back, 2 left, 3 right) */
LOG_ADD(LOG_UINT8, horizRaw, &ahoverTlm.horizRaw)
/** @brief Same, including the preflight hold (what the clearance check uses) */
LOG_ADD(LOG_UINT8, horizHeld, &ahoverTlm.horizHeld)
/** @brief Estimator convergence (latest or last attempt): spread of kalman.varPX over the window, must be < 0.001 */
LOG_ADD(LOG_FLOAT, cvPX, &ahoverTlm.cvSpread[0])
/** @brief Same, kalman.varPY */
LOG_ADD(LOG_FLOAT, cvPY, &ahoverTlm.cvSpread[1])
/** @brief Same, kalman.varPZ */
LOG_ADD(LOG_FLOAT, cvPZ, &ahoverTlm.cvSpread[2])
/** @brief Samples in the convergence window (20 needed) */
LOG_ADD(LOG_UINT8, cvCount, &ahoverTlm.cvCount)
/** @brief Estimator resets nobody asked for during the attempt */
LOG_ADD(LOG_UINT8, cvExtra, &ahoverTlm.cvExtra)
/** @brief Time since the estimator was reset for the attempt [ms] */
LOG_ADD(LOG_UINT16, cvMs, &ahoverTlm.cvMs)
/** @brief Optical flow measurements the filter fused in that time */
LOG_ADD(LOG_UINT16, cvFlow, &ahoverTlm.cvFlow)
/** @brief Height (ToF) measurements the filter fused in that time */
LOG_ADD(LOG_UINT16, cvTof, &ahoverTlm.cvTof)
LOG_GROUP_STOP(ahover)

/**
 * The InspectionDrone core's view of the latest step: what the contracts were
 * evaluated on and what they concluded. On the ground the margins come from a
 * perception preview (flags bit 7), so the sensing can be checked on the bench.
 */
LOG_GROUP_START(insp)
/** @brief Core mode: 0 TAKEOFF, 1 GOVERNED, 2 HOVER, 3 RETREAT, 4 LAND, 5 DONE, 6 REFUSED, 255 not flying */
LOG_ADD(LOG_UINT8, mode, &ahoverInsp.mode)
/** @brief Bit 0 wall margin valid, 1 floor margin valid, 2 A9 checked, 3 A9 ok, 4 A6 violated, 5 motors off, 6 landing requested by the platform, 7 preview (on the ground) */
LOG_ADD(LOG_UINT8, flags, &ahoverInsp.flags)
/** @brief Wall margin: left range, tilt- and yaw-corrected, median of 3 [m] */
LOG_ADD(LOG_FLOAT, wallM, &ahoverInsp.wallM)
/** @brief Floor margin: down range, tilt-corrected, median of 3 [m] */
LOG_ADD(LOG_FLOAT, floorM, &ahoverInsp.floorM)
/** @brief Wall governor command, positive = toward the wall [m/s] */
LOG_ADD(LOG_FLOAT, wallCmd, &ahoverInsp.wallCmd)
/** @brief Floor governor command, positive = down [m/s] */
LOG_ADD(LOG_FLOAT, floorCmd, &ahoverInsp.floorCmd)
/** @brief Body velocity setpoint sent, forward [m/s] */
LOG_ADD(LOG_FLOAT, vx, &ahoverInsp.vx)
/** @brief Body velocity setpoint sent, left = toward the wall [m/s] */
LOG_ADD(LOG_FLOAT, vy, &ahoverInsp.vy)
/** @brief Body velocity setpoint sent, up [m/s] */
LOG_ADD(LOG_FLOAT, vz, &ahoverInsp.vz)
/** @brief Distance flown along the wall since takeoff [m] */
LOG_ADD(LOG_FLOAT, x, &ahoverInsp.x)
/** @brief Wall monitors, 1 = violated (latched): bit 0 cap, 1 rate, 2 full, 3 prev, 4 next, 5 clearance, 6 accuracy, 7 latency */
LOG_ADD(LOG_UINT8, monW, &ahoverInsp.monW)
/** @brief Floor monitors, same bits */
LOG_ADD(LOG_UINT8, monF, &ahoverInsp.monF)
/** @brief Verdict of the last finished flight, on sensed data: 0 none, 1 PASS, 2 INCOMPLETE, 3 ASSUMPTION VIOLATED, 4 FAIL */
LOG_ADD(LOG_UINT8, verdict, &ahoverInsp.verdict)
/** @brief Parameter problems (AHOVER_CFG_* in ahover_hal.h): bit 0 takeoff height below floor D_FREE, 1 wall A9 threshold or standoff does not fit, 2/3 wall/floor buffer below 2 eps, 4 RETREAT exit margin, 5 step period, 6 10 % accuracy coarser than eps, 7 a buffer too small for contract W */
LOG_ADD(LOG_UINT8, cfgBits, &ahoverInsp.cfgBits)
/** @brief Steps under contract with an invalid wall margin */
LOG_ADD(LOG_UINT16, incW, &ahoverInsp.incW)
/** @brief Steps under contract with an invalid floor margin */
LOG_ADD(LOG_UINT16, incF, &ahoverInsp.incF)
/** @brief G6 proxy: steps where the sideways velocity estimate was off the command by more than track_err */
LOG_ADD(LOG_UINT16, trkW, &ahoverInsp.trkW)
/** @brief G6 proxy: same for the vertical velocity */
LOG_ADD(LOG_UINT16, trkF, &ahoverInsp.trkF)
/** @brief Times RETREAT was entered this flight */
LOG_ADD(LOG_UINT8, retreats, &ahoverInsp.retreats)
/** @brief Times HOVER was entered this flight */
LOG_ADD(LOG_UINT8, hovers, &ahoverInsp.hovers)
/** @brief Duration of the last core step [us] */
LOG_ADD(LOG_UINT16, stepUs, &ahoverInsp.stepUs)
/** @brief Longest core step since boot [us] */
LOG_ADD(LOG_UINT16, stepUsMax, &ahoverInsp.stepUsMax)
/** @brief Age of the wall reading used at the step [ms], 255 = older */
LOG_ADD(LOG_UINT8, wallAge, &ahoverInsp.wallAgeMs)
/** @brief Age of the floor reading used at the step [ms], 255 = older */
LOG_ADD(LOG_UINT8, floorAge, &ahoverInsp.floorAgeMs)
/** @brief Smallest sensed wall margin under contract this flight [m] */
LOG_ADD(LOG_FLOAT, minWall, &ahoverInsp.minWallM)
/** @brief Smallest sensed floor margin under contract this flight [m] */
LOG_ADD(LOG_FLOAT, minFloor, &ahoverInsp.minFloorM)
/** @brief G1c: wall readings inconsistent with 10 % accuracy (single outliers, counted) */
LOG_ADD(LOG_UINT16, accW, &ahoverInsp.accW)
/** @brief G2c: floor readings inconsistent with 10 % accuracy (single outliers, counted) */
LOG_ADD(LOG_UINT16, accF, &ahoverInsp.accF)
/** @brief GL1: sensor data acquisition to the controller's decision, latest step [ms] */
LOG_ADD(LOG_UINT16, latMs, &ahoverInsp.latMs)
/** @brief GL1: largest acquisition-to-decision latency under contract this flight [ms] */
LOG_ADD(LOG_UINT16, latMax, &ahoverInsp.latMaxMs)
/** @brief GL2: largest wall publication-to-decision latency under contract this flight [ms] */
LOG_ADD(LOG_UINT16, e2eMaxW, &ahoverInsp.e2eMaxW)
/** @brief GL2: largest floor publication-to-decision latency under contract this flight [ms] */
LOG_ADD(LOG_UINT16, e2eMaxF, &ahoverInsp.e2eMaxF)
/** @brief Contract W this flight, 1 = not met: bit 0 declared wind above a rating, 1 lean contradicts the declared wind, 2 wall movement off the command (G6w), 3 floor movement, 4 position estimate off the rangers (GP) */
LOG_ADD(LOG_UINT8, windBits, &ahoverInsp.windBits)
LOG_GROUP_STOP(insp)
