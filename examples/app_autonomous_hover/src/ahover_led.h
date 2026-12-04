/**
 * ahover_led.h - Status LED patterns (the only feedback without a radio).
 *
 * Uses the front-right GREEN LED (USER_NOTF_LED, otherwise only used for user
 * notifications) for status and the front-left RED LED for warnings/faults.
 * The firmware's own patterns (front-right red "alive" blink, blue charging
 * LED) are unchanged.
 *
 *   Pattern          green (front right)        red (front left)
 *   HEARTBEAT        short blip every 2 s        off     start not enabled
 *   READY            1 Hz blink                  off     waiting for gesture
 *   BLOCKED          off                         1 Hz    enabled, but a check fails
 *   HELD             solid                       off     gesture held: remove hand
 *   COUNTDOWN        fast blink (5 Hz)           off     step back
 *   FLYING           solid                       off
 *   LANDING_SAFETY   solid                       solid   safety-triggered landing
 *   DONE             double blink every 2 s      off
 *   FAULT            off                         fast blink (4 Hz)
 */
#pragma once

typedef enum {
  AHOVER_LED_OFF = 0,
  AHOVER_LED_HEARTBEAT,
  AHOVER_LED_READY,
  AHOVER_LED_BLOCKED,
  AHOVER_LED_HELD,
  AHOVER_LED_COUNTDOWN,
  AHOVER_LED_FLYING,
  AHOVER_LED_LANDING_SAFETY,
  AHOVER_LED_DONE,
  AHOVER_LED_FAULT,
  AHOVER_LED_COUNT
} ahoverLedPattern_t;

/** Register the sequences. Called from appInit(). */
void ahoverLedInit(void);

/** Switch pattern (no-op if already shown). Non-blocking. */
void ahoverLedShow(ahoverLedPattern_t pattern);
