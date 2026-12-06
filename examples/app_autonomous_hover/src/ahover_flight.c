/**
 * ahover_flight.c - Flight state machine. One cycle per sensor sample (10 Hz),
 * which is also one step of the InspectionDrone core.
 *
 * States
 *   INIT       wait for IMU calibration, check decks / estimator / controller,
 *              wait (non-fatally) for initial Kalman convergence.
 *   IDLE       disarmed. Accepts the start gesture only if ahover.enable == 1
 *              and all gate checks pass (USB unplugged, battery, level, on
 *              ground, clearance, supervisor ready, parameters consistent).
 *   PREFLIGHT  countdown (operator steps back) -> Kalman reset -> wait for
 *              convergence -> final checks -> arm -> wait until the supervisor
 *              allows flight. Any failure aborts to IDLE (still on the ground).
 *   FLIGHT     the core is in control (src/inspection/). Every cycle:
 *                1. platform envelope check; a trip asks the core to land;
 *                2. sensors -> insp_hal_in_t -> insp_step() -> insp_hal_out_t:
 *                   perception, governors, contract monitors, mode logic
 *                   (TAKEOFF, GOVERNED, RETREAT, HOVER, DONE, LAND, REFUSED);
 *                3. responses to what the monitors latched, end of mission;
 *                4. the velocity setpoint, or "motors off", to the commander.
 *   TOUCHDOWN  motors off; null setpoints until the supervisor no longer
 *              reports flying, then disarm.
 *   DONE       landed and disarmed. Stays here; a new flight needs
 *              ahover.enable = 1 again (no automatic repetition).
 *   FAULT      unrecoverable condition (latched until reboot).
 *
 * Responses
 *   - Everything the contracts cover is handled inside the core, unchanged
 *     from the simulation: a reading lost -> the governor stops closing ->
 *     HOVER -> LAND; too close -> RETREAT; A6 / A9 -> LAND / REFUSED.
 *   - A latched guarantee violation, an envelope trip, the operator and the
 *     end of the mission all lead to the same landing: the core's LAND mode
 *     (fixed slow descent, motors off on touchdown, no ranger needed).
 *   - Supervisor reports tumbled/locked/crashed or stops allowing flight -> the
 *     supervisor has already cut the motors -> FAULT (no commands sent).
 *   - The app never disarms or stops the motors while airborne, except for the
 *     landing-overrun backstop after the drone should already be down.
 *
 * Outside a flight the same core instance runs as a preview on the live
 * sensors (output discarded), so margins, validity and data ages can be read
 * on the bench.
 *
 * Sensor data comes exclusively from the acquisition task's snapshots
 * (ahover_sensors.c); this task never samples sensors itself.
 */
#include "ahover_flight.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "autoconf.h"
#include "commander.h"
#include "controller.h"
#include "estimator.h"
#include "param.h"
#include "sensors.h"
#include "static_mem.h"
#include "system.h"
#include "usec_time.h"

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_actuator.h"
#include "ahover_config.h"
#include "ahover_datalog.h"
#include "ahover_hal.h"
#include "ahover_led.h"
#include "ahover_main.h"
#include "ahover_proto.h"
#include "ahover_safety.h"
#include "ahover_sensors.h"
#include "ahover_summary.h"
#include "ahover_trigger.h"
#include "ahover_watchdog.h"

#ifndef CONFIG_ESTIMATOR_KALMAN_ENABLE
#error "This app requires the Kalman estimator (CONFIG_ESTIMATOR_KALMAN_ENABLE=y)"
#endif

/* The preview's float clock is restarted before it loses millisecond
 * resolution. */
#define PREVIEW_RESTART_MS 600000u

/* In bench images USB may stay connected so the dry run can be watched live
 * in cfclient (the image cannot fly anyway). Flight images require USB to be
 * unplugged before the start gesture is accepted. */
#if AHOVER_FLIGHT_BUILD
#define USB_CHECK_MASK AHOVER_PF_USB
#else
#define USB_CHECK_MASK 0u
#endif
/* Horizontal clearance: always enforced in flight images. Bench images (which
 * cannot start the motors) can make it diagnostic-only with ahover.horizDiag so
 * the simulated sequence can be tested on a cluttered desk; it is still
 * evaluated and reported (ahover.pfAdvisory, Bluetooth status). */
#if AHOVER_FLIGHT_BUILD
static bool horizontalAdvisory(void) { return false; }
#else
static bool horizontalAdvisory(void) { return ahoverParams.horizDiag != 0; }
#endif

/* Checks that are enforced (a failure blocks the start). */
static uint32_t enforcedMask(uint32_t checks) {
  uint32_t m = (checks & ~AHOVER_PF_USB) | USB_CHECK_MASK;
  if (horizontalAdvisory()) {
    m &= ~AHOVER_PF_CLEAR_HORIZONTAL;
  }
  return m;
}

typedef enum {
  PF_COUNTDOWN = 0,
  PF_EST_RESET,
  PF_CONVERGE,
  PF_ARM,
} pfPhase_t;

/* ------------------------------------------------------------------------ */
/* State                                                                     */
/* ------------------------------------------------------------------------ */

static volatile uint8_t state = AHOVER_STATE_INIT;
static volatile uint8_t reason = AHOVER_REASON_NONE;
static uint32_t stateEnterMs;

static pfPhase_t pfPhase;
static uint32_t pfPhaseEnterMs;
static uint32_t countdownLastPrinted;

static ahoverPlan_t plan;
static ahoverLimits_t limits;
static ahoverTrigConfig_t trigCfg;
static ahoverTrigger_t trigger;
static ahoverClearance_t clearance;     /* preflight side-clearance hold */
static uint32_t lastPrintedAdvisory;
static uint32_t lastAdvisoryPrintMs;
static bool advisoryFlightReported;
static ahoverConvergence_t conv;
static uint32_t convLastSeq;

static bool initCalibratedSeen;
static uint32_t initConvergeStartMs;

static bool cancelCoverTiming;
static uint32_t cancelCoverSinceMs;

/* The flight: the core (flight.drone) and everything the platform keeps
 * around it. Never allocated dynamically, never touched by another task.
 * Outside FLIGHT/TOUCHDOWN the same core instance runs the perception
 * preview. */
static ahoverHalFlight_t flight;
static insp_params_t inspParams;        /* built from the params; latched at PREFLIGHT */
static uint8_t cfgBits;                 /* AHOVER_CFG_*: 0 = parameters consistent */
static bool coreFlying;                 /* flight.drone is flying the drone */
static bool previewValid;               /* flight.drone is a preview instance */
static insp_params_t previewParams;
static uint32_t previewT0Ms;
static bool coreStepped;                /* the core ran in this cycle   */
static bool coreSteppedPreview;
static insp_mode_t lastMode;
static bool a9Reported;
static bool landingReported;
static bool watchdogOwned;              /* the failsafe is landing the drone */

static float refX, refY;
static uint32_t flightStartMs;
static uint32_t touchdownMs;
static uint32_t touchdownTimeoutMs;

static bool sessionStopPending;
static uint32_t sessionStopAtMs;

static volatile uint32_t heartbeat;
static bool externalReported;

static uint32_t lastPrintedPfFailed;
static uint32_t lastPfPrintMs;
static bool readyAnnounced;
static uint32_t lastStatusPrintMs;
static uint32_t lastFaultPrintMs;

static paramVarId_t idDeckFlow2;
static paramVarId_t idDeckMultiranger;
static paramVarId_t idKalmanReset;
static paramVarId_t idEnable;
static paramVarId_t idLand;
static bool paramIdsOk;

static TaskHandle_t flightTaskHandle;
STATIC_MEM_TASK_ALLOC(ahoverFlightTask, AHOVER_FLIGHT_TASK_STACK);
static void ahoverFlightTask(void* param);

static void finishFlight(void);

/* ------------------------------------------------------------------------ */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------ */

static uint32_t nowMs(void) {
  return T2M(xTaskGetTickCount());
}

static uint32_t since(uint32_t now, uint32_t then) {
  return (uint32_t)(now - then);
}

static bool resolveParam(paramVarId_t* id, const char* group, const char* name) {
  const paramVarId_t found = paramGetVarId(group, name);
  *id = found;
  /* Note: the macro does not parenthesise its argument, so pass a plain name. */
  if (!PARAM_VARID_IS_VALID(found)) {
    DEBUG_PRINT("missing parameter %s.%s\n", group, name);
    return false;
  }
  return true;
}

static bool resolveParams(void) {
  bool ok = true;
  /* deck.bcFlow2 / deck.bcMultiranger are read-only params set by the deck
   * drivers when the deck was detected and initialised. */
  ok &= resolveParam(&idDeckFlow2, "deck", "bcFlow2");
  ok &= resolveParam(&idDeckMultiranger, "deck", "bcMultiranger");
  /* Writing 1 makes the Kalman task re-initialise the filter (estimator_kalman.c). */
  ok &= resolveParam(&idKalmanReset, "kalman", "resetEstimation");
  ok &= resolveParam(&idEnable, "ahover", "enable");
  ok &= resolveParam(&idLand, "ahover", "land");
  return ok;
}

/* Clear one of our own self-clearing params through the param API, so a
 * connected cfclient is told about the new value. */
static void clearParam(paramVarId_t id, uint8_t* var) {
  if (*var == 0) {
    return;
  }
  if (paramIdsOk) {
    paramSetInt(id, 0);
  } else {
    *var = 0;   /* paramSetInt() would ASSERT on an unresolved ID */
  }
}

static void gatherStatus(ahoverSystemStatus_t* sys) {
  memset(sys, 0, sizeof(*sys));
  sys->calibrated      = sensorsAreCalibrated();
  sys->deckFlow        = paramIdsOk && (paramGetUint(idDeckFlow2) != 0);
  sys->deckMultiranger = paramIdsOk && (paramGetUint(idDeckMultiranger) != 0);
  sys->estimatorKalman = (stateEstimatorGetType() == StateEstimatorTypeKalman);
  sys->controllerPid   = (controllerGetType() == ControllerTypePID);
  ahoverActuatorGetStatus(sys);

  /* commander.c: the newest setpoint of the highest priority wins, and a
   * raised priority stays until it is relaxed. On the ground a priority above
   * the idle level means a client (USB or Bluetooth, e.g. a phone app's
   * joystick) streamed setpoints. In flight it is the app's own: it uses the
   * highest priority, so a client cannot take over (ahover_actuator_flight.c). */
  const bool appOwnsCommander = (state == AHOVER_STATE_FLIGHT) || (state == AHOVER_STATE_TOUCHDOWN);
  sys->externalSetpoint = !appOwnsCommander && (commanderGetActivePriority() > COMMANDER_PRIORITY_HIGHLEVEL);
  sys->configOk = (cfgBits == 0);

  uint8_t flags = 0;
  if (sys->externalSetpoint) { flags |= AHOVER_STATUS_EXTERNAL_SP; }
  if (sys->armed)            { flags |= AHOVER_STATUS_ARMED; }
  ahoverTlm.flags = flags;
}

/* On the ground and disarmed only: if an earlier client left the commander
 * priority raised and has not sent a setpoint for a while, lower it again
 * (what cflib's notify_setpoint_stop does). Never called while airborne. */
static void releaseStaleExternalControl(const ahoverSystemStatus_t* sys) {
  if (!sys->externalSetpoint) {
    externalReported = false;
    return;
  }
  if (sys->armed || sys->isFlying) {
    return;
  }
  if (commanderGetInactivityTime() > M2T(AHOVER_EXTERNAL_STALE_MS)) {
    commanderRelaxPriority();
    DEBUG_PRINT("released a stale external setpoint priority\n");
  } else if (!externalReported) {
    externalReported = true;
    DEBUG_PRINT("a client is streaming setpoints: start blocked (never stream setpoints to this app)\n");
  }
}

/* Platform limits, the core's parameters and the flight envelope, all from
 * the current params. Called every cycle in IDLE and once more when the start
 * gesture is accepted; from then on they are fixed for the flight. */
static void refreshLimitsAndPlan(void) {
  ahoverLimitsDefault(&limits);
  ahoverLimitsApplyParams(&limits, ahoverParams.vbatTakeoff, ahoverParams.clearHoriz,
                          ahoverParams.geofence, ahoverParams.varZMax);
  cfgBits = ahoverHalBuildParams(&ahoverInspParams, &inspParams, &plan);
  ahoverInsp.cfgBits = cfgBits;
  limits.horizontalAdvisory = horizontalAdvisory();
}

static void setReason(ahoverReason_t r) {
  reason = (uint8_t)r;
  ahoverTlm.reason = (uint8_t)r;
}

static void enterState(ahoverState_t s, uint32_t now) {
  DEBUG_PRINT("%s -> %s\n", ahoverStateName(state), ahoverStateName((uint8_t)s));
  state = (uint8_t)s;
  stateEnterMs = now;
  ahoverTlm.state = (uint8_t)s;
}

static void enterPfPhase(pfPhase_t p, uint32_t now) {
  pfPhase = p;
  pfPhaseEnterMs = now;
  ahoverTlm.pfPhase = (uint8_t)p;
}

/* Keep recording for a short tail, then freeze the log for download. */
static void scheduleSessionStop(uint32_t now) {
  if (ahoverDatalogIsRecording()) {
    sessionStopPending = true;
    sessionStopAtMs = now + AHOVER_RECORD_TAIL_MS;
  }
}

static void serviceSession(uint32_t now) {
  if (sessionStopPending && (int32_t)(now - sessionStopAtMs) >= 0) {
    sessionStopPending = false;
    ahoverDatalogStopSession(state, reason);
    DEBUG_PRINT("onboard log frozen: %u records (download over USB with tools/ahover_download_log.py)\n",
                (unsigned)ahoverDatalogCount());
    /* On the ground (or motors already stopped by the supervisor): safe to
     * spend time on an EEPROM write. */
    ahoverSummaryStore(state, reason, ahoverDatalogCount(), ahoverTlm.airMs);
  }
}

static const char* const rangeNames[AHOVER_RANGE_COUNT] = { "front", "back", "left", "right", "up", "down" };

/* Name every horizontal sensor that is (or was, within the hold) too close. */
static void printBlockedSensors(const ahoverSnapshot_t* s) {
  const uint8_t mask = (uint8_t)(clearance.rawMask | clearance.heldMask);
  for (int i = AHOVER_RANGE_FRONT; i <= AHOVER_RANGE_RIGHT; i++) {
    if (mask & (1u << i)) {
      const bool valid = ((s->rangeValid >> i) & 1u) != 0;
      DEBUG_PRINT("  %s sensor: now %u mm%s, clearance %u mm%s\n", rangeNames[i],
                  (unsigned)s->rangeMm[i], valid ? "" : " (no target)",
                  (unsigned)(limits.clearHorizM * 1000.0f),
                  (clearance.rawMask & (1u << i)) ? "" : " (held: was closer < 1 s ago)");
    }
  }
}

static void printPfFailures(uint32_t failed, const ahoverSnapshot_t* s) {
  DEBUG_PRINT("not ready: %s (checks 0x%05lx)\n",
              ahoverReasonName(ahoverPreflightReason(failed)), (unsigned long)failed);
  if (failed & AHOVER_PF_CLEAR_HORIZONTAL) {
    printBlockedSensors(s);
  }
}

/* Bench diagnostics: report a horizontal clearance failure that is not enforced. */
static void reportAdvisory(uint32_t advisory, const ahoverSnapshot_t* s, uint32_t now) {
  ahoverTlm.pfAdvisory = advisory;
  if (advisory != lastPrintedAdvisory && since(now, lastAdvisoryPrintMs) >= 2000) {
    lastPrintedAdvisory = advisory;
    lastAdvisoryPrintMs = now;
    if (advisory) {
      DEBUG_PRINT("[BENCH] diagnostic only, not enforced: %s\n",
                  ahoverReasonName(ahoverPreflightReason(advisory)));
      printBlockedSensors(s);
    }
  }
}

static void enterFault(ahoverReason_t r, uint32_t now) {
  setReason(r);
  DEBUG_PRINT("FAULT: %s. Reboot required.\n", ahoverReasonName(r));
  finishFlight();
  scheduleSessionStop(now);
  enterState(AHOVER_STATE_FAULT, now);
  ahoverLedShow(AHOVER_LED_FAULT);
  lastFaultPrintMs = now;
}

/* ------------------------------------------------------------------------ */
/* INIT                                                                      */
/* ------------------------------------------------------------------------ */

static void stepInit(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  ahoverActuatorHoldDisarmed();

  /* Bounded: whatever is missing, INIT ends in IDLE or FAULT. */
  if (since(now, stateEnterMs) > AHOVER_INIT_TIMEOUT_MS + AHOVER_INIT_CONVERGE_MS) {
    enterFault(!ahoverSensorsReady() ? AHOVER_REASON_INIT_API_MISSING :
               (sys->calibrated ? AHOVER_REASON_INIT_TIMEOUT : AHOVER_REASON_NOT_CALIBRATED), now);
    return;
  }
  if (!ahoverSensorsReady()) {
    return;
  }
  if (!ahoverSensorsIdsOk() || !paramIdsOk) {
    enterFault(AHOVER_REASON_INIT_API_MISSING, now);
    return;
  }

  /* Decks, estimator and controller are fixed before systemStart(), so a
   * mismatch here will not resolve itself. */
  if (!sys->deckFlow)        { enterFault(AHOVER_REASON_DECK_FLOW_MISSING, now); return; }
  if (!sys->deckMultiranger) { enterFault(AHOVER_REASON_DECK_MULTIRANGER_MISSING, now); return; }
  if (!sys->estimatorKalman) { enterFault(AHOVER_REASON_WRONG_ESTIMATOR, now); return; }
  if (!sys->controllerPid)   { enterFault(AHOVER_REASON_WRONG_CONTROLLER, now); return; }

  if (!sys->calibrated || snap->seq == 0) {
    if (since(now, stateEnterMs) > AHOVER_INIT_TIMEOUT_MS) {
      enterFault(sys->calibrated ? AHOVER_REASON_INIT_TIMEOUT : AHOVER_REASON_NOT_CALIBRATED, now);
    }
    return;
  }

  if (!initCalibratedSeen) {
    initCalibratedSeen = true;
    initConvergeStartMs = now;
    ahoverConvergenceReset(&conv);
    convLastSeq = 0;
    DEBUG_PRINT("IMU calibrated, decks OK (flow v2, multi-ranger), Kalman + PID active\n");
  }

  if (snap->seq != convLastSeq) {
    convLastSeq = snap->seq;
    ahoverConvergenceAdd(&conv, now, snap->varPX, snap->varPY, snap->varPZ);
  }

  const bool converged = ahoverConvergenceDone(&conv, AHOVER_CONVERGE_SPREAD);
  if (converged || since(now, initConvergeStartMs) > AHOVER_INIT_CONVERGE_MS) {
    if (converged) {
      DEBUG_PRINT("Kalman estimator converged\n");
    } else {
      DEBUG_PRINT("Kalman not converged yet (drone moving?); it is reset and re-checked before takeoff\n");
    }
    DEBUG_PRINT("set ahover.enable=1 to allow the start gesture\n");
    enterState(AHOVER_STATE_IDLE, now);
    ahoverTriggerReset(&trigger, now);
    readyAnnounced = false;
    lastPrintedPfFailed = 0;
  }
}

/* ------------------------------------------------------------------------ */
/* IDLE                                                                      */
/* ------------------------------------------------------------------------ */

static void beginPreflight(uint32_t now) {
  refreshLimitsAndPlan();   /* latched for the whole flight from here on */
  setReason(AHOVER_REASON_NONE);
  sessionStopPending = false;
  ahoverLogParams_t logParams;
  ahoverHalLogParams(&inspParams, &plan, &logParams);
  ahoverDatalogStartSession(AHOVER_SAMPLE_HZ, now, &logParams);
  DEBUG_PRINT("start gesture accepted. Takeoff to %.2f m, then along the wall at %.2f m/s for %.1f m (at most %.0f s)\n",
              (double)plan.heightM, (double)plan.cruiseMps, (double)plan.endXM, (double)plan.missionS);
  DEBUG_PRINT("standoff: wall %.2f m (start beyond %.2f), floor %.2f m (start beyond %.2f)\n",
              (double)(inspParams.wall.d_min + inspParams.wall.buffer), (double)insp_d_free(&inspParams.wall),
              (double)(inspParams.floor.d_min + inspParams.floor.buffer), (double)insp_d_free(&inspParams.floor));
  DEBUG_PRINT("STEP BACK: takeoff in %u s (hand over the drone or ahover.land=1 cancels)\n",
              (unsigned)(AHOVER_COUNTDOWN_MS / 1000));
  enterState(AHOVER_STATE_PREFLIGHT, now);
  enterPfPhase(PF_COUNTDOWN, now);
  countdownLastPrinted = AHOVER_COUNTDOWN_MS / 1000;
  cancelCoverTiming = false;
  ahoverLedShow(AHOVER_LED_COUNTDOWN);
}

static void stepIdle(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  ahoverActuatorHoldDisarmed();
  releaseStaleExternalControl(sys);
  clearParam(idLand, &ahoverParams.land);

  refreshLimitsAndPlan();
  const uint32_t all = ahoverPreflightEvaluate(snap, sys, &plan, &limits, now, AHOVER_PF_GATE_MASK,
                                               clearance.heldMask);
  const uint32_t failed = all & enforcedMask(AHOVER_PF_GATE_MASK);
  ahoverTlm.pfFailed = failed;
  reportAdvisory(all & AHOVER_PF_CLEAR_HORIZONTAL & ~failed, snap, now);

  if (!ahoverParams.enable) {
    ahoverTriggerReset(&trigger, now);
    ahoverLedShow(AHOVER_LED_HEARTBEAT);
    readyAnnounced = false;
    return;
  }

  if (failed) {
    ahoverTriggerReset(&trigger, now);
    ahoverLedShow(AHOVER_LED_BLOCKED);
    /* Print when the set of failing checks changes, at most every 2 s, so a
     * reading flickering at a threshold does not flood the console. */
    if (failed != lastPrintedPfFailed && since(now, lastPfPrintMs) >= 2000) {
      printPfFailures(failed, snap);
      lastPrintedPfFailed = failed;
      lastPfPrintMs = now;
    }
    readyAnnounced = false;
    return;
  }
  lastPrintedPfFailed = 0;

  if (!readyAnnounced) {
    DEBUG_PRINT("READY: hold a hand ~10 cm above the drone for 1-3 s, then pull it away\n");
    readyAnnounced = true;
  }

  const bool upValid = ((snap->rangeValid >> AHOVER_RANGE_UP) & 1u) != 0;
  const ahoverUpClass_t up = ahoverClassifyUp(upValid, snap->rangeMm[AHOVER_RANGE_UP], &trigCfg);
  const ahoverTrigPhase_t phase = ahoverTriggerUpdate(&trigger, &trigCfg, now, up);

  if (phase == AHOVER_TRIG_FIRED) {
    beginPreflight(now);
  } else if (phase == AHOVER_TRIG_HELD) {
    ahoverLedShow(AHOVER_LED_HELD);
  } else {
    ahoverLedShow(AHOVER_LED_READY);
  }
}

/* ------------------------------------------------------------------------ */
/* PREFLIGHT                                                                 */
/* ------------------------------------------------------------------------ */

static void startFlight(uint32_t now);

static void abortPreflight(ahoverReason_t r, uint32_t now) {
  setReason(r);
  DEBUG_PRINT("preflight aborted: %s\n", ahoverReasonName(r));
  ahoverActuatorDisarm();     /* on the ground: safe */
  /* Any abort withdraws the start permission; re-enable explicitly. */
  clearParam(idEnable, &ahoverParams.enable);
  DEBUG_PRINT("start disabled; set ahover.enable=1 to try again\n");
  scheduleSessionStop(now);
  enterState(AHOVER_STATE_IDLE, now);
  ahoverTriggerLockout(&trigger, now);
  readyAnnounced = false;
  lastPrintedPfFailed = 0;
}

static void stepPreflight(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  /* Conditions that cancel the sequence in every sub-phase. */
  if (ahoverParams.land) {
    clearParam(idLand, &ahoverParams.land);
    abortPreflight(AHOVER_REASON_OPERATOR_CANCEL, now);
    return;
  }

  const bool upValid = ((snap->rangeValid >> AHOVER_RANGE_UP) & 1u) != 0;
  if (ahoverClassifyUp(upValid, snap->rangeMm[AHOVER_RANGE_UP], &trigCfg) == AHOVER_UP_COVERED) {
    if (!cancelCoverTiming) {
      cancelCoverTiming = true;
      cancelCoverSinceMs = now;
    }
    if (since(now, cancelCoverSinceMs) >= AHOVER_CANCEL_COVER_MS) {
      abortPreflight(AHOVER_REASON_OPERATOR_CANCEL, now);
      return;
    }
  } else {
    cancelCoverTiming = false;
  }

  if (USB_CHECK_MASK && snap->usbPower) {
    abortPreflight(AHOVER_REASON_USB_CONNECTED, now);
    return;
  }
  if (sys->tumbled || sys->locked || sys->crashed) {
    abortPreflight(AHOVER_REASON_SUPERVISOR_NOT_READY, now);
    return;
  }
  if (since(now, stateEnterMs) > AHOVER_PREFLIGHT_TIMEOUT_MS) {
    abortPreflight(AHOVER_REASON_PREFLIGHT_TIMEOUT, now);
    return;
  }

  const uint32_t inPhase = since(now, pfPhaseEnterMs);

  switch (pfPhase) {
    case PF_COUNTDOWN: {
      const uint32_t remainingS = (AHOVER_COUNTDOWN_MS - (inPhase < AHOVER_COUNTDOWN_MS ? inPhase : AHOVER_COUNTDOWN_MS) + 999) / 1000;
      if (remainingS < countdownLastPrinted && remainingS > 0) {
        countdownLastPrinted = remainingS;
        DEBUG_PRINT("takeoff sequence in %u s\n", (unsigned)remainingS);
      }
      if (inPhase >= AHOVER_COUNTDOWN_MS) {
        /* The drone was handled since boot; restart the estimate at the
         * current spot so x/y = 0 is the takeoff point. */
        paramSetInt(idKalmanReset, 1);
        DEBUG_PRINT("Kalman reset requested, waiting for convergence\n");
        enterPfPhase(PF_EST_RESET, now);
      }
      break;
    }

    case PF_EST_RESET:
      if (inPhase >= AHOVER_EST_RESET_SETTLE_MS) {
        ahoverConvergenceReset(&conv);
        convLastSeq = snap->seq;
        enterPfPhase(PF_CONVERGE, now);
      }
      break;

    case PF_CONVERGE: {
      if (snap->seq != convLastSeq) {
        convLastSeq = snap->seq;
        ahoverConvergenceAdd(&conv, now, snap->varPX, snap->varPY, snap->varPZ);
      }
      if (!ahoverConvergenceDone(&conv, AHOVER_CONVERGE_SPREAD)) {
        if (inPhase > AHOVER_CONVERGE_TIMEOUT_MS) {
          abortPreflight(AHOVER_REASON_ESTIMATOR_NOT_CONVERGED, now);
        }
        break;
      }

      const uint32_t all = ahoverPreflightEvaluate(snap, sys, &plan, &limits, now, AHOVER_PF_FINAL_MASK,
                                                   clearance.heldMask);
      const uint32_t failed = all & enforcedMask(AHOVER_PF_FINAL_MASK);
      ahoverTlm.pfFailed = failed;
      reportAdvisory(all & AHOVER_PF_CLEAR_HORIZONTAL & ~failed, snap, now);
      if (failed) {
        printPfFailures(failed, snap);
        abortPreflight(ahoverPreflightReason(failed), now);
        break;
      }

      refX = snap->x;
      refY = snap->y;
      DEBUG_PRINT("converged, all checks passed (vbat %.2f V). Arming\n", (double)snap->vbat);
      if (!ahoverActuatorArm()) {
        abortPreflight(AHOVER_REASON_SUPERVISOR_ARM_REJECTED, now);
        break;
      }
      enterPfPhase(PF_ARM, now);
      break;
    }

    case PF_ARM:
      if (sys->canFly) {
        /* Consume the start permission: one flight per enable. */
        clearParam(idEnable, &ahoverParams.enable);
        startFlight(now);
      } else if (inPhase > AHOVER_ARM_TIMEOUT_MS) {
        abortPreflight(AHOVER_REASON_SUPERVISOR_ARM_TIMEOUT, now);
      }
      break;
  }
}

/* ------------------------------------------------------------------------ */
/* The core: telemetry, preview, flight                                      */
/* ------------------------------------------------------------------------ */

static uint16_t sat16(int v) {
  return (v < 0) ? 0 : ((v > 0xFFFF) ? 0xFFFFu : (uint16_t)v);
}

static uint8_t sat8(int v) {
  return (v < 0) ? 0 : ((v > 0xFF) ? 0xFFu : (uint8_t)v);
}

static void noteStepTime(uint64_t startUs) {
  const uint64_t us = usecTimestamp() - startUs;
  ahoverInsp.stepUs = (us > 0xFFFFu) ? 0xFFFFu : (uint16_t)us;
  if (ahoverInsp.stepUs > ahoverInsp.stepUsMax) {
    ahoverInsp.stepUsMax = ahoverInsp.stepUs;
  }
}

/* Publish the step just taken. The per-flight results (monitor verdicts,
 * counters, smallest margins) are only written by a flight, so they stay
 * readable over USB after landing while the preview keeps the live values
 * (margins, validity, ages) current. */
static void publishCore(bool preview) {
  const insp_drone_t* d = &flight.drone;
  ahoverInsp.mode = preview ? AHOVER_INSP_MODE_NONE : (uint8_t)flight.stepMode;
  ahoverInsp.flags = ahoverHalFlags(d, !preview && flight.cmd.motorsOff, !preview && flight.landRequested && !flight.coreLanded, preview);
  ahoverInsp.wallM = d->wall.margin;
  ahoverInsp.floorM = d->floor.margin;
  ahoverInsp.wallCmd = d->wall_gov.cmd;
  ahoverInsp.floorCmd = d->floor_gov.cmd;
  ahoverInsp.vx = preview ? 0.0f : flight.cmd.vx;
  ahoverInsp.vy = preview ? 0.0f : flight.cmd.vy;
  ahoverInsp.vz = preview ? 0.0f : flight.cmd.vz;
  ahoverInsp.x = flight.in.x;
  ahoverInsp.wallAgeMs = ahoverHalAgeMs(flight.in.t, flight.in.wall_stamp);
  ahoverInsp.floorAgeMs = ahoverHalAgeMs(flight.in.t, flight.in.floor_stamp);
  if (preview) {
    return;
  }
  ahoverInsp.monW = ahoverHalMonitorBits(&d->mon_wall);
  ahoverInsp.monF = ahoverHalMonitorBits(&d->mon_floor);
  ahoverInsp.incW = sat16(d->mon_wall.inconclusive_steps);
  ahoverInsp.incF = sat16(d->mon_floor.inconclusive_steps);
  ahoverInsp.trkW = sat16(d->mon_wall.track_proxy_misses);
  ahoverInsp.trkF = sat16(d->mon_floor.track_proxy_misses);
  ahoverInsp.retreats = sat8(d->retreat_count);
  ahoverInsp.hovers = sat8(d->hover_count);
  /* The monitors start at a huge value: -1 means "no step under contract". */
  ahoverInsp.minWallM = (d->mon_wall.min_margin < 100.0f) ? d->mon_wall.min_margin : -1.0f;
  ahoverInsp.minFloorM = (d->mon_floor.min_margin < 100.0f) ? d->mon_floor.min_margin : -1.0f;
}

/* Perception preview on the ground: the real core on the real sensors, its
 * output discarded. */
static void servicePreview(uint32_t now, const ahoverSnapshot_t* snap) {
  if (snap->seq == 0) {
    return;
  }
  if (!previewValid || memcmp(&previewParams, &inspParams, sizeof(previewParams)) != 0 ||
      since(now, previewT0Ms) > PREVIEW_RESTART_MS) {
    previewParams = inspParams;
    previewT0Ms = now;
    ahoverHalPreviewInit(&flight.drone, &inspParams, 0.0f);
    previewValid = true;
  }
  ahoverHalFillInput(snap, now, previewT0Ms, 0.0f, &flight.in);
  const uint64_t startUs = usecTimestamp();
  ahoverHalPreviewStep(&flight.drone, &flight.in);
  noteStepTime(startUs);
  coreStepped = true;
  coreSteppedPreview = true;
  publishCore(true);
}

/* Hand the drone to the core. Called once the supervisor allows flight. */
static void startFlight(uint32_t now) {
  previewValid = false;
  /* The parameters, the envelope and the takeoff point are copied here and
   * cannot change until the drone is down. */
  ahoverHalFlightStart(&flight, &inspParams, &plan, &limits, refX, refY, now);
  coreFlying = true;
  lastMode = flight.drone.mode;
  a9Reported = false;
  landingReported = false;
  watchdogOwned = false;

  ahoverSummaryFlightStart(refX, refY);
  flightStartMs = now;
  advisoryFlightReported = false;
  lastStatusPrintMs = now;
  ahoverInsp.verdict = AHOVER_VERDICT_NONE;
  DEBUG_PRINT("core in control: TAKEOFF\n");
  enterState(AHOVER_STATE_FLIGHT, now);
  ahoverLedShow(AHOVER_LED_FLYING);
}

/* End of the core's flight: verdict and the figures for the summary. */
static void finishFlight(void) {
  if (!coreFlying) {
    return;
  }
  coreFlying = false;
  const insp_drone_t* d = &flight.drone;
  const ahoverVerdict_t verdict = ahoverHalVerdict(d, &flight.watch);
  ahoverInsp.verdict = (uint8_t)verdict;
  ahoverSummarySetResult((uint8_t)verdict, (uint8_t)d->mode, ahoverInsp.minWallM, ahoverInsp.minFloorM);

  DEBUG_PRINT("flight ended in core mode %s: %s\n", insp_mode_name(d->mode), ahoverVerdictName((uint8_t)verdict));
  DEBUG_PRINT("  A9 %s, A6 %s, inconclusive steps wall %d floor %d, retreats %d, hovers %d\n",
              d->a9_checked ? (d->a9_ok ? "ok" : "FAILED") : "not checked",
              d->a6_violated ? "VIOLATED" : "ok",
              d->mon_wall.inconclusive_steps, d->mon_floor.inconclusive_steps,
              d->retreat_count, d->hover_count);
  DEBUG_PRINT("  smallest sensed margin: wall %.3f m, floor %.3f m (d_min %.2f / %.2f); -1 = never under contract\n",
              (double)ahoverInsp.minWallM, (double)ahoverInsp.minFloorM,
              (double)flight.params.wall.d_min, (double)flight.params.floor.d_min);
  DEBUG_PRINT("  monitors (1 = violated) wall 0x%02x floor 0x%02x; G6 proxy misses wall %d floor %d\n",
              (unsigned)ahoverInsp.monW, (unsigned)ahoverInsp.monF,
              d->mon_wall.track_proxy_misses, d->mon_floor.track_proxy_misses);
}

static bool supervisorStoppedFlight(const ahoverSystemStatus_t* sys) {
  return sys->tumbled || sys->locked || sys->crashed || !sys->canFly;
}

static void enterTouchdown(uint32_t now, bool byWatchdog) {
  watchdogOwned = byWatchdog;
  touchdownMs = now;
  touchdownTimeoutMs = AHOVER_TOUCHDOWN_TIMEOUT_MS;
  if (byWatchdog) {
    /* The failsafe may still be on its way down. */
    touchdownTimeoutMs += (uint32_t)(1000.0f * (plan.heightM + AHOVER_CEILING_MARGIN_M) / plan.descentMps) +
                          AHOVER_FAILSAFE_MARGIN_MS;
  } else {
    DEBUG_PRINT("touchdown, motors off\n");
  }
  finishFlight();
  enterState(AHOVER_STATE_TOUCHDOWN, now);
}

static void reportFlight(uint32_t now) {
  const insp_drone_t* d = &flight.drone;
  if (flight.stepMode != lastMode) {
    DEBUG_PRINT("core: %s -> %s (wall %.2f m%s, floor %.2f m%s)\n", insp_mode_name(lastMode),
                insp_mode_name(flight.stepMode), (double)d->wall.margin, d->wall.valid ? "" : " invalid",
                (double)d->floor.margin, d->floor.valid ? "" : " invalid");
    lastMode = flight.stepMode;
  }
  if (d->a9_checked && !a9Reported) {
    a9Reported = true;
    DEBUG_PRINT("A9 initial clearance %s: wall %.2f m (needs %.2f), floor %.2f m (needs %.2f)\n",
                d->a9_ok ? "ok" : "FAILED", (double)d->wall.margin, (double)insp_d_free(&flight.params.wall),
                (double)d->floor.margin, (double)insp_d_free(&flight.params.floor));
  }
  if (flight.landRequested && !landingReported) {
    landingReported = true;
    DEBUG_PRINT("%s landing: %s\n", flight.coreLanded ? "CONTRACT" : (flight.landingSafety ? "SAFETY" : "normal"),
                ahoverReasonName(flight.reason));
  }
  if (since(now, lastStatusPrintMs) >= 1000) {
    lastStatusPrintMs = now;
    DEBUG_PRINT("%s x=%.2f wall=%.2f%s floor=%.2f%s out=%.2f/%.2f/%.2f vbat=%.2f\n", insp_mode_name(flight.stepMode),
                (double)flight.in.x, (double)d->wall.margin, d->wall.valid ? "" : "!",
                (double)d->floor.margin, d->floor.valid ? "" : "!",
                (double)flight.cmd.vx, (double)flight.cmd.vy, (double)flight.cmd.vz, (double)flight.in.vbat);
  }
}

static void stepFlight(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  /* The failsafe took over the setpoints while this task was stalled. Leave
   * them to it and only follow the landing to its end. */
  if (ahoverWatchdogTripped()) {
    setReason(AHOVER_REASON_WATCHDOG_LAND);
    DEBUG_PRINT("SAFETY landing: %s\n", ahoverReasonName(AHOVER_REASON_WATCHDOG_LAND));
    enterTouchdown(now, true);
    ahoverLedShow(AHOVER_LED_LANDING_SAFETY);
    return;
  }

  if (supervisorStoppedFlight(sys)) {
    DEBUG_PRINT("supervisor: tumbled=%d locked=%d crashed=%d canFly=%d\n",
                sys->tumbled, sys->locked, sys->crashed, sys->canFly);
    enterFault(AHOVER_REASON_SUPERVISOR_FAULT, now);
    return;
  }

  ahoverHalCycleIn_t ext = {
    .operatorLand = (ahoverParams.land != 0),
    .estimatorOk = sys->estimatorKalman,
    .controllerOk = sys->controllerPid,
  };
  clearParam(idLand, &ahoverParams.land);

  /* Envelope check, core step (perception, governors, contract monitors, mode
   * logic), responses, output: ahover_hal.c. */
  const uint64_t startUs = usecTimestamp();
  ahoverHalFlightCycle(&flight, snap, now, &ext);
  noteStepTime(startUs);
  coreStepped = true;
  coreSteppedPreview = false;

  if (flight.monitor.horizontalAdvisoryTripped && !advisoryFlightReported) {
    advisoryFlightReported = true;   /* bench only: limits.horizontalAdvisory */
    ahoverTlm.pfAdvisory |= AHOVER_PF_CLEAR_HORIZONTAL;
    DEBUG_PRINT("[BENCH] diagnostic only: an obstacle (front/back/right) would have triggered a landing\n");
    printBlockedSensors(snap);
  }
  if (flight.reason != AHOVER_REASON_NONE) {
    setReason(flight.reason);
  }
  publishCore(false);
  reportFlight(now);

  if (flight.cmd.motorsOff) {
    ahoverActuatorMotorsOff();
    enterTouchdown(now, false);
  } else {
    ahoverActuatorSetVelocity(flight.cmd.vx, flight.cmd.vy, flight.cmd.vz, flight.cmd.yawRateDps);
  }

  /* Red on: a landing for a safety reason, or the contracts' own degraded
   * modes (backing away, or holding blind). */
  const bool degraded = (flight.stepMode == INSP_MODE_RETREAT) || (flight.stepMode == INSP_MODE_HOVER);
  ahoverLedShow((flight.landingSafety || degraded) ? AHOVER_LED_LANDING_SAFETY : AHOVER_LED_FLYING);
}

static void stepTouchdown(uint32_t now, const ahoverSystemStatus_t* sys) {
  /* Already down: operator requests change nothing. */
  clearParam(idLand, &ahoverParams.land);

  /* Keep the commander fed: the supervisor counts the drone as flying for 2 s
   * after the thrust went to zero, and a setpoint older than 2 s in that
   * state makes it lock until reboot. */
  if (!watchdogOwned) {
    ahoverActuatorMotorsOff();
  }

  if (sys->tumbled || sys->locked || sys->crashed) {
    enterFault(AHOVER_REASON_SUPERVISOR_FAULT, now);
    return;
  }

  if (!sys->isFlying) {
    ahoverActuatorDisarm();
    ahoverActuatorRelease();
    DEBUG_PRINT("landed and disarmed (%s). Set ahover.enable=1 for another flight\n", ahoverReasonName(reason));
    scheduleSessionStop(now);
    enterState(AHOVER_STATE_DONE, now);
    ahoverLedShow(AHOVER_LED_DONE);
  } else if (since(now, touchdownMs) > touchdownTimeoutMs) {
    enterFault(AHOVER_REASON_TOUCHDOWN_TIMEOUT, now);
  }
}

/* ------------------------------------------------------------------------ */
/* Task                                                                      */
/* ------------------------------------------------------------------------ */

static void ahoverFlightTask(void* param) {
  (void)param;
  systemWaitStart();

  paramIdsOk = resolveParams();
  ahoverSummaryLoad();
  ahoverLimitsDefault(&limits);
  ahoverTriggerDefaultConfig(&trigCfg);
  ahoverClearanceReset(&clearance);
  refreshLimitsAndPlan();

  DEBUG_PRINT("InspectionDrone app: %s\n", ahoverActuatorName());
  DEBUG_PRINT("default mission: takeoff %.2f m, cruise %.2f m/s, end %.1f m, at most %.0f s; log %u records\n",
              (double)plan.heightM, (double)plan.cruiseMps, (double)plan.endXM, (double)plan.missionS,
              (unsigned)AHOVER_LOG_CAPACITY);

  uint32_t now = nowMs();
  stateEnterMs = now;
  ahoverTriggerReset(&trigger, now);
  ahoverLedShow(AHOVER_LED_OFF);

  while (1) {
    /* One cycle per sensor sample. Without one (sensor task stopped) the cycle
     * still runs: the data then ages and both the envelope monitor and the
     * core act on it. */
    ulTaskNotifyTake(pdTRUE, M2T(AHOVER_SAMPLE_WAIT_MS));
    now = nowMs();
    heartbeat++;
    coreStepped = false;

    ahoverSnapshot_t snap;
    ahoverSensorsGetSnapshot(&snap);
    ahoverSystemStatus_t sys;
    gatherStatus(&sys);
    ahoverActuatorPeriodic(now);

    /* Side-clearance hold runs on every new sample, in every state. */
    ahoverClearanceUpdate(&clearance, &snap, &limits);
    ahoverTlm.horizRaw = clearance.rawMask;
    ahoverTlm.horizHeld = clearance.heldMask;
    ahoverTlm.clearCm = (uint8_t)(limits.clearHorizM * 100.0f + 0.5f);
    if (limits.horizontalAdvisory) {
      ahoverTlm.flags |= AHOVER_STATUS_HORIZ_ADVISORY;
    }

    switch ((ahoverState_t)state) {
      case AHOVER_STATE_INIT:      stepInit(now, &snap, &sys); break;
      case AHOVER_STATE_IDLE:      stepIdle(now, &snap, &sys); break;
      case AHOVER_STATE_PREFLIGHT: stepPreflight(now, &snap, &sys); break;
      case AHOVER_STATE_FLIGHT:    stepFlight(now, &snap, &sys); break;
      case AHOVER_STATE_TOUCHDOWN: stepTouchdown(now, &sys); break;

      case AHOVER_STATE_DONE:
        ahoverActuatorHoldDisarmed();
        releaseStaleExternalControl(&sys);
        clearParam(idLand, &ahoverParams.land);
        ahoverLedShow(AHOVER_LED_DONE);
        if (ahoverParams.enable) {
          DEBUG_PRINT("start re-enabled\n");
          setReason(AHOVER_REASON_NONE);
          enterState(AHOVER_STATE_IDLE, now);
          ahoverTriggerReset(&trigger, now);
          readyAnnounced = false;
        }
        break;

      case AHOVER_STATE_FAULT:
      default:
        ahoverActuatorHoldDisarmed();
        clearParam(idEnable, &ahoverParams.enable);
        clearParam(idLand, &ahoverParams.land);
        ahoverLedShow(AHOVER_LED_FAULT);
        if (since(now, lastFaultPrintMs) > 10000) {
          lastFaultPrintMs = now;
          DEBUG_PRINT("FAULT: %s. Reboot required.\n", ahoverReasonName(reason));
        }
        break;
    }

    /* Not flying (also right after a state change): keep the preview going. */
    if (!coreStepped && state != AHOVER_STATE_FLIGHT && state != AHOVER_STATE_TOUCHDOWN &&
        state != AHOVER_STATE_INIT) {
      servicePreview(now, &snap);
    }

    if (state == AHOVER_STATE_FLIGHT || state == AHOVER_STATE_TOUCHDOWN) {
      ahoverTlm.airMs = since(now, flightStartMs);
      ahoverSummaryUpdate(&snap);
    }

    /* One record per cycle: the sensors, and the core's view of the step taken
     * with them. It is always the "latest" record (the live view over
     * Bluetooth reads that one), and goes into the log while a session is
     * recording. */
    if (snap.seq != 0) {
      ahoverRecord_t rec;
      ahoverHalRecordSnapshot(&rec, &snap, state, reason);
      rec.timeMs = now;
      if (coreStepped) {
        ahoverHalRecordCore(&rec, &flight.drone, flight.stepMode, &flight.in,
                            coreSteppedPreview ? 0 : &flight.cmd, ahoverInsp.flags, coreSteppedPreview);
      }
      ahoverDatalogPublish(&rec);
    }
    ahoverTlm.recCount = ahoverDatalogCount();

#if !AHOVER_FLIGHT_BUILD
    /* Bench images only: simulate a hung flight task to exercise the watchdog. */
    if (ahoverParams.testStall && state == AHOVER_STATE_FLIGHT) {
      ahoverParams.testStall = 0;
      DEBUG_PRINT("[BENCH] test: stalling the flight task for 1 s\n");
      vTaskDelay(M2T(1000));
    }
#endif

    serviceSession(now);

    ahoverTlm.trigger = (uint8_t)trigger.phase;
    ahoverTlm.snapAgeMs = (snap.seq == 0) ? 0xFFFF : (uint16_t)((since(now, snap.timeMs) > 0xFFFE) ? 0xFFFE : since(now, snap.timeMs));
  }
}

/* ------------------------------------------------------------------------ */

void ahoverFlightInit(void) {
  flightTaskHandle = STATIC_MEM_TASK_CREATE(ahoverFlightTask, ahoverFlightTask, "AHV-FLT", NULL, AHOVER_FLIGHT_TASK_PRI);
}

void ahoverFlightNotifySample(void) {
  if (flightTaskHandle) {
    xTaskNotifyGive(flightTaskHandle);
  }
}

uint8_t ahoverFlightGetState(void) {
  return state;
}

uint8_t ahoverFlightGetReason(void) {
  return reason;
}

uint32_t ahoverFlightHeartbeat(void) {
  return heartbeat;
}

ahoverPlan_t ahoverFlightPlan(void) {
  return plan;
}
