/**
 * ahover_led.c - Status LED patterns via the firmware's LED sequencer.
 *
 * ledseq.h: a sequence is an array of {on/off, wait ms} steps ending in
 * LEDSEQ_LOOP or LEDSEQ_STOP, bound to one LED by a ledseqContext_t. Sequences
 * registered earlier have higher priority on the same LED, so the firmware's
 * own sequences (registered in ledseqInit()) win over these. ledseqRun()/
 * ledseqStop() only enqueue a command (non-blocking) and can fail if the queue
 * is full; a failed switch is retried on the next call.
 */
#include "ahover_led.h"

#include <stdbool.h>
#include <stddef.h>

#include "led.h"
#include "ledseq.h"

#define STATUS_LED LED_GREEN_R
#define WARN_LED   LED_RED_L

static ledseqStep_t heartbeatDef[] = {
  { true, LEDSEQ_WAITMS(50) }, { false, LEDSEQ_WAITMS(1950) }, { false, LEDSEQ_LOOP },
};
static ledseqStep_t readyDef[] = {
  { true, LEDSEQ_WAITMS(500) }, { false, LEDSEQ_WAITMS(500) }, { false, LEDSEQ_LOOP },
};
static ledseqStep_t solidDef[] = {
  { true, LEDSEQ_WAITMS(1000) }, { true, LEDSEQ_LOOP },
};
static ledseqStep_t fastDef[] = {
  { true, LEDSEQ_WAITMS(100) }, { false, LEDSEQ_WAITMS(100) }, { false, LEDSEQ_LOOP },
};
static ledseqStep_t doneDef[] = {
  { true, LEDSEQ_WAITMS(100) }, { false, LEDSEQ_WAITMS(150) },
  { true, LEDSEQ_WAITMS(100) }, { false, LEDSEQ_WAITMS(1650) }, { false, LEDSEQ_LOOP },
};
static ledseqStep_t warnSlowDef[] = {
  { true, LEDSEQ_WAITMS(500) }, { false, LEDSEQ_WAITMS(500) }, { false, LEDSEQ_LOOP },
};
static ledseqStep_t warnSolidDef[] = {
  { true, LEDSEQ_WAITMS(1000) }, { true, LEDSEQ_LOOP },
};
static ledseqStep_t faultDef[] = {
  { true, LEDSEQ_WAITMS(125) }, { false, LEDSEQ_WAITMS(125) }, { false, LEDSEQ_LOOP },
};

static ledseqContext_t seqHeartbeat = { .sequence = heartbeatDef, .led = STATUS_LED };
static ledseqContext_t seqReady     = { .sequence = readyDef,     .led = STATUS_LED };
static ledseqContext_t seqSolid     = { .sequence = solidDef,     .led = STATUS_LED };
static ledseqContext_t seqFast      = { .sequence = fastDef,      .led = STATUS_LED };
static ledseqContext_t seqDone      = { .sequence = doneDef,      .led = STATUS_LED };
static ledseqContext_t seqWarnSlow  = { .sequence = warnSlowDef,  .led = WARN_LED };
static ledseqContext_t seqWarnSolid = { .sequence = warnSolidDef, .led = WARN_LED };
static ledseqContext_t seqFault     = { .sequence = faultDef,     .led = WARN_LED };

static ledseqContext_t* const allSeqs[] = {
  &seqHeartbeat, &seqReady, &seqSolid, &seqFast, &seqDone, &seqWarnSlow, &seqWarnSolid, &seqFault,
};
#define NUM_SEQS (sizeof(allSeqs) / sizeof(allSeqs[0]))

/* Up to two sequences (status + warning LED) per pattern. */
static ledseqContext_t* const patterns[AHOVER_LED_COUNT][2] = {
  [AHOVER_LED_OFF]            = { NULL,          NULL },
  [AHOVER_LED_HEARTBEAT]      = { &seqHeartbeat, NULL },
  [AHOVER_LED_READY]          = { &seqReady,     NULL },
  [AHOVER_LED_BLOCKED]        = { NULL,          &seqWarnSlow },
  [AHOVER_LED_HELD]           = { &seqSolid,     NULL },
  [AHOVER_LED_COUNTDOWN]      = { &seqFast,      NULL },
  [AHOVER_LED_FLYING]         = { &seqSolid,     NULL },
  [AHOVER_LED_LANDING_SAFETY] = { &seqSolid,     &seqWarnSolid },
  [AHOVER_LED_DONE]           = { &seqDone,      NULL },
  [AHOVER_LED_FAULT]          = { NULL,          &seqFault },
};

static ahoverLedPattern_t current = AHOVER_LED_OFF;
static bool applied = true;

void ahoverLedInit(void) {
  for (size_t i = 0; i < NUM_SEQS; i++) {
    ledseqRegisterSequence(allSeqs[i]);
  }
}

static bool inPattern(ahoverLedPattern_t p, const ledseqContext_t* seq) {
  return patterns[p][0] == seq || patterns[p][1] == seq;
}

void ahoverLedShow(ahoverLedPattern_t pattern) {
  if (pattern >= AHOVER_LED_COUNT || (pattern == current && applied)) {
    return;
  }

  /* The sequencer's command queue only holds 10 entries, so normally only the
   * previous pattern's sequences are stopped (<= 4 commands per switch). After
   * a failed switch, everything not in the new pattern is stopped. */
  bool ok = true;
  for (size_t i = 0; i < NUM_SEQS; i++) {
    const bool wasShown = !applied || inPattern(current, allSeqs[i]);
    if (wasShown && !inPattern(pattern, allSeqs[i])) {
      ok &= ledseqStop(allSeqs[i]);
    }
  }
  for (int i = 0; i < 2; i++) {
    if (patterns[pattern][i]) {
      ok &= ledseqRun(patterns[pattern][i]);
    }
  }

  current = pattern;
  applied = ok;
}
