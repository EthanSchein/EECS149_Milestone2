/**
 * ahover_trigger.c - Start gesture detector. See ahover_trigger.h.
 */
#include "ahover_trigger.h"

#include "ahover_config.h"

void ahoverTriggerDefaultConfig(ahoverTrigConfig_t* cfg) {
  cfg->coverMm         = AHOVER_GESTURE_COVER_MM;
  cfg->clearMm         = AHOVER_GESTURE_CLEAR_MM;
  cfg->holdMs          = AHOVER_GESTURE_HOLD_MS;
  cfg->holdMaxMs       = AHOVER_GESTURE_HOLD_MAX_MS;
  cfg->releaseStableMs = AHOVER_GESTURE_RELEASE_MS;
  cfg->releaseWindowMs = AHOVER_GESTURE_RELEASE_WIN_MS;
  cfg->lockoutClearMs  = AHOVER_GESTURE_LOCKOUT_MS;
}

ahoverUpClass_t ahoverClassifyUp(bool valid, uint16_t mm, const ahoverTrigConfig_t* cfg) {
  if (!valid || mm >= cfg->clearMm) {
    return AHOVER_UP_CLEAR;
  }
  if (mm <= cfg->coverMm) {
    return AHOVER_UP_COVERED;
  }
  return AHOVER_UP_AMBIGUOUS;
}

static void enter(ahoverTrigger_t* t, ahoverTrigPhase_t phase, uint32_t nowMs) {
  t->phase = phase;
  t->phaseStartMs = nowMs;
  t->clearTiming = false;
}

/* Tracks how long the sensor has been continuously clear. */
static uint32_t clearFor(ahoverTrigger_t* t, uint32_t nowMs, ahoverUpClass_t up) {
  if (up != AHOVER_UP_CLEAR) {
    t->clearTiming = false;
    return 0;
  }
  if (!t->clearTiming) {
    t->clearTiming = true;
    t->clearSinceMs = nowMs;
  }
  return (uint32_t)(nowMs - t->clearSinceMs);
}

void ahoverTriggerReset(ahoverTrigger_t* t, uint32_t nowMs) {
  enter(t, AHOVER_TRIG_IDLE, nowMs);
}

void ahoverTriggerLockout(ahoverTrigger_t* t, uint32_t nowMs) {
  enter(t, AHOVER_TRIG_LOCKOUT, nowMs);
}

ahoverTrigPhase_t ahoverTriggerUpdate(ahoverTrigger_t* t, const ahoverTrigConfig_t* cfg,
                                      uint32_t nowMs, ahoverUpClass_t up) {
  const uint32_t inPhase = (uint32_t)(nowMs - t->phaseStartMs);

  switch (t->phase) {
    case AHOVER_TRIG_IDLE:
      if (up == AHOVER_UP_COVERED) {
        enter(t, AHOVER_TRIG_COVERING, nowMs);
      }
      break;

    case AHOVER_TRIG_COVERING:
      if (up != AHOVER_UP_COVERED) {
        enter(t, AHOVER_TRIG_IDLE, nowMs);       /* released too early */
      } else if (inPhase >= cfg->holdMs) {
        t->phase = AHOVER_TRIG_HELD;             /* keep start time: max hold counts from first cover */
      }
      break;

    case AHOVER_TRIG_HELD:
      if (up == AHOVER_UP_COVERED) {
        if (inPhase > cfg->holdMaxMs) {
          enter(t, AHOVER_TRIG_LOCKOUT, nowMs);  /* held too long */
        }
      } else {
        enter(t, AHOVER_TRIG_RELEASING, nowMs);
        if (clearFor(t, nowMs, up) >= cfg->releaseStableMs) {
          t->phase = AHOVER_TRIG_FIRED;
        }
      }
      break;

    case AHOVER_TRIG_RELEASING:
      if (up == AHOVER_UP_COVERED) {
        enter(t, AHOVER_TRIG_LOCKOUT, nowMs);    /* came back: reject */
      } else if (clearFor(t, nowMs, up) >= cfg->releaseStableMs) {
        t->phase = AHOVER_TRIG_FIRED;
      } else if (inPhase > cfg->releaseWindowMs) {
        enter(t, AHOVER_TRIG_IDLE, nowMs);       /* never cleanly cleared */
      }
      break;

    case AHOVER_TRIG_LOCKOUT:
      if (clearFor(t, nowMs, up) >= cfg->lockoutClearMs) {
        enter(t, AHOVER_TRIG_IDLE, nowMs);
      }
      break;

    case AHOVER_TRIG_FIRED:
    default:
      break;
  }

  return t->phase;
}
