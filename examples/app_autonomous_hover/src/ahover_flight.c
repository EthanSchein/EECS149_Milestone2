/**
 * ahover_flight.c - Flight state machine (20 Hz FreeRTOS task).
 *
 * States
 *   INIT       wait for IMU calibration, check decks / estimator / controller,
 *              wait (non-fatally) for initial Kalman convergence.
 *   IDLE       disarmed. Accepts the start gesture only if ahover.enable == 1
 *              and all gate checks pass (USB unplugged, battery, level, on
 *              ground, clearance, supervisor ready, ...).
 *   PREFLIGHT  countdown (operator steps back) -> Kalman reset -> wait for
 *              convergence -> final checks -> arm -> wait until the supervisor
 *              allows flight. Any failure aborts to IDLE (still on the ground).
 *   TAKEOFF    high-level commander takeoff to the target height.
 *   HOVER      hold position/height/heading for the hover duration.
 *   LAND       high-level commander landing; motors stop at touchdown;
 *              disarm once the supervisor no longer reports flying.
 *   DONE       landed and disarmed. Stays here; a new flight needs
 *              ahover.enable = 1 again (no automatic repetition).
 *   FAULT      unrecoverable condition (latched until reboot).
 *
 * Responses
 *   - Recoverable condition in TAKEOFF/HOVER (safety monitor, operator hand
 *     above the drone, ahover.land, time limits) -> controlled LAND.
 *   - Supervisor reports tumbled/locked/crashed or stops allowing flight -> the
 *     supervisor has already cut the motors -> FAULT (no commands sent).
 *   - The app never disarms or stops the motors while airborne, except for the
 *     landing-overrun backstop after the drone should already be down.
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

#define DEBUG_MODULE "AHOVER"
#include "debug.h"

#include "ahover_actuator.h"
#include "ahover_config.h"
#include "ahover_datalog.h"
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

#define LOOP_PERIOD_MS (1000 / AHOVER_FLIGHT_LOOP_HZ)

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
static ahoverMonitor_t monitor;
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

static float refX, refY;
static uint32_t takeoffCmdMs;
static uint32_t hoverStartMs;
static uint32_t landCmdMs;
static uint32_t landExpectedMs;
static bool touchdownSeen;
static uint32_t touchdownMs;
static bool backstopUsed;

static bool sessionStopPending;
static uint32_t sessionStopAtMs;

static volatile uint32_t heartbeat;
static uint32_t lastSummarySeq;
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

STATIC_MEM_TASK_ALLOC(ahoverFlightTask, AHOVER_FLIGHT_TASK_STACK);
static void ahoverFlightTask(void* param);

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

  /* commander.c: the setpoint with the highest priority wins. The HL commander
   * uses COMMANDER_PRIORITY_HIGHLEVEL; any streamed CRTP setpoint (USB or
   * Bluetooth client, e.g. a phone app's joystick) has a higher priority, stops
   * the HL planner and keeps control until a client relaxes the priority. */
  sys->externalSetpoint = commanderGetActivePriority() > COMMANDER_PRIORITY_HIGHLEVEL;

  uint8_t flags = 0;
  if (sys->externalSetpoint) { flags |= AHOVER_STATUS_EXTERNAL_SP; }
  if (sys->armed)            { flags |= AHOVER_STATUS_ARMED; }
  ahoverTlm.flags = flags;
}

/* On the ground and disarmed only: if an earlier client left the commander
 * priority raised and has not sent a setpoint for a while, hand control back
 * to the HL commander (what cflib's notify_setpoint_stop does). Never called
 * while airborne. */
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

static void refreshLimitsAndPlan(void) {
  ahoverLimitsDefault(&limits);
  ahoverLimitsApplyParams(&limits, ahoverParams.vbatTakeoff, ahoverParams.vbatLand,
                          ahoverParams.clearHoriz, ahoverParams.geofence, ahoverParams.flowSqualMin,
                          ahoverParams.varZMax);
  ahoverPlanMake(&plan, ahoverParams.height, ahoverParams.hoverTime,
                 ahoverParams.upRate, ahoverParams.downRate);
  limits.horizontalAdvisory = horizontalAdvisory();
}

static uint16_t clampedSampleHz(void) {
  uint8_t hz = ahoverParams.sampleHz;
  if (hz < AHOVER_SAMPLE_HZ_MIN) { hz = AHOVER_SAMPLE_HZ_MIN; }
  if (hz > AHOVER_SAMPLE_HZ_MAX) { hz = AHOVER_SAMPLE_HZ_MAX; }
  return hz;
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
  ahoverDatalogStartSession(clampedSampleHz(), now);
  DEBUG_PRINT("start gesture accepted. Plan: %.2f m, hover %.1f s, up %.2f m/s, down %.2f m/s\n",
              (double)plan.heightM, (double)plan.hoverS, (double)plan.ascentMps, (double)plan.descentMps);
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
        const int rc = ahoverActuatorTakeoff(plan.heightM, plan.ascentMps);
        if (rc != 0) {
          DEBUG_PRINT("takeoff rejected (error %d)\n", rc);
          abortPreflight(AHOVER_REASON_COMMANDER_REJECTED, now);
          break;
        }
        /* Consume the start permission: one flight per enable. */
        clearParam(idEnable, &ahoverParams.enable);
        ahoverSummaryFlightStart(refX, refY);
        takeoffCmdMs = now;
        ahoverMonitorReset(&monitor);
        advisoryFlightReported = false;
        lastStatusPrintMs = now;
        enterState(AHOVER_STATE_TAKEOFF, now);
        ahoverLedShow(AHOVER_LED_FLYING);
      } else if (inPhase > AHOVER_ARM_TIMEOUT_MS) {
        abortPreflight(AHOVER_REASON_SUPERVISOR_ARM_TIMEOUT, now);
      }
      break;
  }
}

/* ------------------------------------------------------------------------ */
/* TAKEOFF / HOVER / LAND                                                    */
/* ------------------------------------------------------------------------ */

/* Enter LAND. @p alreadyCommanded: the watchdog has issued the landing. */
static void enterLand(ahoverReason_t r, uint32_t now, bool alreadyCommanded) {
  setReason(r);
  const bool safety = (r != AHOVER_REASON_HOVER_COMPLETE);
  DEBUG_PRINT("%s landing: %s\n", safety ? "SAFETY" : "normal", ahoverReasonName(r));

  if (!alreadyCommanded) {
    const int rc = ahoverActuatorLand(plan.descentMps);
    if (rc != 0) {
      DEBUG_PRINT("land rejected (error %d)\n", rc);
      enterFault(AHOVER_REASON_COMMANDER_REJECTED, now);
      return;
    }
  }

  /* The HL commander plans the landing from its last *setpoint*, which never
   * exceeds the plan height, so this bound holds even if the estimate is
   * wrong (using the estimate here could make the timeout arbitrarily long). */
  landCmdMs = now;
  landExpectedMs = (uint32_t)(1000.0f * plan.heightM / plan.descentMps);
  touchdownSeen = false;
  backstopUsed = false;
  enterState(AHOVER_STATE_LAND, now);
  ahoverLedShow(safety ? AHOVER_LED_LANDING_SAFETY : AHOVER_LED_FLYING);
}

static void beginLand(ahoverReason_t r, uint32_t now, const ahoverSnapshot_t* snap) {
  (void)snap;
  enterLand(r, now, false);
}

static bool supervisorStoppedFlight(const ahoverSystemStatus_t* sys) {
  return sys->tumbled || sys->locked || sys->crashed || !sys->canFly;
}

/* Common TAKEOFF/HOVER checks. Returns false if the state was left. */
static bool stepAirborneChecks(uint32_t now, ahoverFlightPhase_t phase,
                               const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  /* The watchdog already commanded a landing while this task was stalled. */
  if (ahoverWatchdogTripped()) {
    enterLand(AHOVER_REASON_WATCHDOG_LAND, now, true);
    return false;
  }

  if (supervisorStoppedFlight(sys)) {
    DEBUG_PRINT("supervisor: tumbled=%d locked=%d crashed=%d canFly=%d\n",
                sys->tumbled, sys->locked, sys->crashed, sys->canFly);
    enterFault(AHOVER_REASON_SUPERVISOR_FAULT, now);
    return false;
  }

  /* Someone else is controlling the drone: a client streamed setpoints, which
   * stopped the HL planner (commander.c), or the planner was stopped/landed by
   * an external high-level command. The app cannot command anything useful;
   * yield. If the external stream stops, the supervisor's commander watchdog
   * levels the drone after 0.5 s and stops the motors after 2 s. */
  if (sys->externalSetpoint) {
    enterFault(AHOVER_REASON_EXTERNAL_SETPOINT, now);
    return false;
  }
  if (sys->hlStopped) {
    enterFault(AHOVER_REASON_PLANNER_STOPPED, now);
    return false;
  }

  ahoverReason_t r = ahoverMonitorUpdate(&monitor, now, phase, snap, &plan, &limits, refX, refY);
  if (monitor.horizontalAdvisoryTripped && !advisoryFlightReported) {
    advisoryFlightReported = true;   /* bench only: lim.horizontalAdvisory */
    ahoverTlm.pfAdvisory |= AHOVER_PF_CLEAR_HORIZONTAL;
    DEBUG_PRINT("[BENCH] diagnostic only: a side obstacle would have triggered a landing\n");
    printBlockedSensors(snap);
  }
  /* Estimator or controller switched in flight (e.g. by a parameter write). */
  if (r == AHOVER_REASON_NONE && !sys->estimatorKalman) {
    r = AHOVER_REASON_WRONG_ESTIMATOR;
  }
  if (r == AHOVER_REASON_NONE && !sys->controllerPid) {
    r = AHOVER_REASON_WRONG_CONTROLLER;
  }
  if (ahoverParams.land) {
    clearParam(idLand, &ahoverParams.land);
    r = AHOVER_REASON_OPERATOR_LAND;
  }
  if (r == AHOVER_REASON_NONE && since(now, takeoffCmdMs) > AHOVER_MAX_AIRBORNE_MS) {
    r = AHOVER_REASON_MAX_AIRBORNE;
  }
  if (r != AHOVER_REASON_NONE) {
    beginLand(r, now, snap);
    return false;
  }
  return true;
}

static void stepTakeoff(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  if (!stepAirborneChecks(now, AHOVER_PHASE_TAKEOFF, snap, sys)) {
    return;
  }

  const uint32_t expectedMs = (uint32_t)(1000.0f * plan.heightM / plan.ascentMps);
  if (sys->hlTrajFinished && fabsf(snap->z - plan.heightM) <= AHOVER_TAKEOFF_REACHED_M) {
    DEBUG_PRINT("target height reached (z %.2f m), hovering %.1f s\n", (double)snap->z, (double)plan.hoverS);
    hoverStartMs = now;
    enterState(AHOVER_STATE_HOVER, now);
  } else if (since(now, takeoffCmdMs) > expectedMs + AHOVER_TAKEOFF_MARGIN_MS) {
    beginLand(AHOVER_REASON_TAKEOFF_TIMEOUT, now, snap);
  }
}

static void stepHover(uint32_t now, const ahoverSnapshot_t* snap, const ahoverSystemStatus_t* sys) {
  if (!stepAirborneChecks(now, AHOVER_PHASE_HOVER, snap, sys)) {
    return;
  }
  if (since(now, hoverStartMs) >= (uint32_t)(plan.hoverS * 1000.0f)) {
    beginLand(AHOVER_REASON_HOVER_COMPLETE, now, snap);
  }
}

static void stepLand(uint32_t now, const ahoverSystemStatus_t* sys) {
  /* Already landing: operator requests and monitor verdicts change nothing. */
  clearParam(idLand, &ahoverParams.land);

  /* An external setpoint also stops the planner, which would otherwise look
   * like a normal touchdown below. */
  if (sys->externalSetpoint) {
    enterFault(AHOVER_REASON_EXTERNAL_SETPOINT, now);
    return;
  }

  if (!sys->hlStopped) {
    if (supervisorStoppedFlight(sys)) {
      enterFault(AHOVER_REASON_SUPERVISOR_FAULT, now);
      return;
    }
    if (!backstopUsed && since(now, landCmdMs) > landExpectedMs + AHOVER_LAND_MARGIN_MS) {
      backstopUsed = true;
      setReason(AHOVER_REASON_LAND_TIMEOUT);
      DEBUG_PRINT("landing overran by %u ms: stopping planner (motors off)\n", (unsigned)AHOVER_LAND_MARGIN_MS);
      ahoverActuatorStopMotorsBackstop();
    }
    return;
  }

  /* Landing trajectory finished: the planner has switched the motors off. */
  if (!touchdownSeen) {
    touchdownSeen = true;
    touchdownMs = now;
    DEBUG_PRINT("touchdown, motors off\n");
  }

  if (!sys->isFlying) {
    ahoverActuatorDisarm();
    DEBUG_PRINT("landed and disarmed (%s). Set ahover.enable=1 for another flight\n", ahoverReasonName(reason));
    scheduleSessionStop(now);
    enterState(AHOVER_STATE_DONE, now);
    ahoverLedShow(AHOVER_LED_DONE);
  } else if (since(now, touchdownMs) > AHOVER_TOUCHDOWN_TIMEOUT_MS) {
    enterFault(AHOVER_REASON_TOUCHDOWN_TIMEOUT, now);
  }
}

/* ------------------------------------------------------------------------ */
/* Task                                                                      */
/* ------------------------------------------------------------------------ */

static void printStatusLine(uint32_t now, const ahoverSnapshot_t* s) {
  if (since(now, lastStatusPrintMs) < 1000) {
    return;
  }
  lastStatusPrintMs = now;
  DEBUG_PRINT("%s z=%.2f x=%.2f y=%.2f up=%u vbat=%.2f\n", ahoverStateName(state),
              (double)s->z, (double)s->x, (double)s->y, (unsigned)s->rangeMm[AHOVER_RANGE_UP], (double)s->vbat);
}

static void ahoverFlightTask(void* param) {
  (void)param;
  systemWaitStart();

  paramIdsOk = resolveParams();
  ahoverSummaryLoad();
  ahoverLimitsDefault(&limits);
  ahoverTriggerDefaultConfig(&trigCfg);
  ahoverClearanceReset(&clearance);
  refreshLimitsAndPlan();

  DEBUG_PRINT("Autonomous hover app: %s\n", ahoverActuatorName());
  DEBUG_PRINT("default plan %.2f m / %.1f s, sampling %u Hz, log %u records\n",
              (double)plan.heightM, (double)plan.hoverS, (unsigned)clampedSampleHz(), (unsigned)AHOVER_LOG_CAPACITY);

  uint32_t now = nowMs();
  stateEnterMs = now;
  ahoverTriggerReset(&trigger, now);
  ahoverLedShow(AHOVER_LED_OFF);

  TickType_t lastWake = xTaskGetTickCount();
  while (1) {
    vTaskDelayUntil(&lastWake, M2T(LOOP_PERIOD_MS));
    now = nowMs();
    heartbeat++;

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
      case AHOVER_STATE_TAKEOFF:   stepTakeoff(now, &snap, &sys); break;
      case AHOVER_STATE_HOVER:     stepHover(now, &snap, &sys); break;
      case AHOVER_STATE_LAND:      stepLand(now, &sys); break;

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

    if (state == AHOVER_STATE_TAKEOFF || state == AHOVER_STATE_HOVER || state == AHOVER_STATE_LAND) {
      ahoverTlm.airMs = since(now, takeoffCmdMs);
      printStatusLine(now, &snap);
      if (snap.seq != lastSummarySeq) {
        lastSummarySeq = snap.seq;
        ahoverSummaryUpdate(&snap);
      }
    }

#if !AHOVER_FLIGHT_BUILD
    /* Bench images only: simulate a hung flight task to exercise the watchdog. */
    if (ahoverParams.testStall && (state == AHOVER_STATE_TAKEOFF || state == AHOVER_STATE_HOVER)) {
      ahoverParams.testStall = 0;
      DEBUG_PRINT("[BENCH] test: stalling the flight task for 1 s\n");
      vTaskDelay(M2T(1000));
      lastWake = xTaskGetTickCount();
    }
#endif

    serviceSession(now);

    ahoverTlm.trigger = (uint8_t)trigger.phase;
    ahoverTlm.snapAgeMs = (snap.seq == 0) ? 0xFFFF : (uint16_t)((since(now, snap.timeMs) > 0xFFFE) ? 0xFFFE : since(now, snap.timeMs));
  }
}

/* ------------------------------------------------------------------------ */

void ahoverFlightInit(void) {
  STATIC_MEM_TASK_CREATE(ahoverFlightTask, ahoverFlightTask, "AHV-FLT", NULL, AHOVER_FLIGHT_TASK_PRI);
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

float ahoverFlightDescentRate(void) {
  return plan.descentMps;
}
