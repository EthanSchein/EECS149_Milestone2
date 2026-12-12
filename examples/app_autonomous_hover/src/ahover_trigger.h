/**
 * ahover_trigger.h - Radio-free start gesture using the Multi-ranger's upward
 * sensor.
 *
 * Gesture: hold a hand 5-15 cm above the drone for 1-3 s (the status LED turns
 * solid green after 1 s), then pull it away. The gesture only fires when the
 * hand is removed cleanly within the release window.
 *
 * Design choices against accidental triggering:
 *  - covering for longer than the maximum hold (e.g. the drone sits under a
 *    table) locks the detector out until the sensor has been clear for a while;
 *  - re-covering while releasing also locks it out;
 *  - (formerly) the flight state machine only fed this detector while the
 *    start was explicitly enabled and all gate checks passed.
 *
 * NOT USED TO START MISSIONS: missions start with the Bluetooth START command
 * (ahover_start.h). Only ahoverClassifyUp() is still used, by the flight task,
 * to cancel the start countdown when a hand is held over the drone; the
 * gesture state machine is kept, and unit-tested, for reference.
 *
 * Pure logic, host-testable.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  AHOVER_UP_CLEAR = 0,      /* no target, or farther than clearMm   */
  AHOVER_UP_COVERED,        /* valid reading closer than coverMm    */
  AHOVER_UP_AMBIGUOUS,      /* in between                           */
} ahoverUpClass_t;

typedef enum {
  AHOVER_TRIG_IDLE = 0,
  AHOVER_TRIG_COVERING,     /* covered, hold time not reached yet   */
  AHOVER_TRIG_HELD,         /* hold reached: remove hand now        */
  AHOVER_TRIG_RELEASING,    /* hand removed, waiting for stable clear */
  AHOVER_TRIG_LOCKOUT,      /* rejected, waiting for sensor to clear */
  AHOVER_TRIG_FIRED,        /* gesture accepted                     */
} ahoverTrigPhase_t;

typedef struct {
  uint16_t coverMm;
  uint16_t clearMm;
  uint32_t holdMs;
  uint32_t holdMaxMs;
  uint32_t releaseStableMs;
  uint32_t releaseWindowMs;
  uint32_t lockoutClearMs;
} ahoverTrigConfig_t;

typedef struct {
  ahoverTrigPhase_t phase;
  uint32_t phaseStartMs;
  bool     clearTiming;
  uint32_t clearSinceMs;
} ahoverTrigger_t;

void ahoverTriggerDefaultConfig(ahoverTrigConfig_t* cfg);

/** Classify one upward range reading. @p valid is false for "no target". */
ahoverUpClass_t ahoverClassifyUp(bool valid, uint16_t mm, const ahoverTrigConfig_t* cfg);

void ahoverTriggerReset(ahoverTrigger_t* t, uint32_t nowMs);

/** Force the lockout phase: a new gesture is only possible after the sensor
 *  has been clear for lockoutClearMs. Used after a cancelled preflight so the
 *  cancelling hand cannot immediately become a new start gesture. */
void ahoverTriggerLockout(ahoverTrigger_t* t, uint32_t nowMs);

/** Advance the detector with one classified reading. Returns the new phase. */
ahoverTrigPhase_t ahoverTriggerUpdate(ahoverTrigger_t* t, const ahoverTrigConfig_t* cfg,
                                      uint32_t nowMs, ahoverUpClass_t up);
