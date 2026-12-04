/**
 * ahover_rangestats.h - Per-sensor ranging statistics for diagnosing
 * intermittent check failures.
 *
 * Updated with every sensor sample (not just when a client polls), so short
 * events that a 4 Hz Bluetooth poll would miss are still counted. The
 * counters distinguish the usual causes of a flickering clearance check:
 *
 *   weak/grazing target   : many validity flips, valid only part of the time
 *   object near the limit : always valid, min < clearance <= max
 *   isolated glitches     : spikes (large jumps between valid readings)
 *   real close obstacle   : always valid, max < clearance
 *
 * Pure logic, host-testable. Counters saturate at 65535.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ahover_types.h"

#define AHOVER_RANGE_STAT_NONE 0xFFFFu   /* min/max when no valid reading */

typedef struct {
  uint16_t samples;      /* readings seen                                  */
  uint16_t valid;        /* readings with a valid range (<= 4 m)           */
  uint16_t blocked;      /* horizontal only: valid and closer than clearance */
  uint16_t flips;        /* valid <-> no-target transitions                */
  uint16_t spikes;       /* |change| > AHOVER_RANGE_SPIKE_MM between two
                            consecutive valid readings                     */
  uint16_t minValidMm;
  uint16_t maxValidMm;
  uint16_t lastMm;       /* last raw value (32767 = no target)             */

  /* internal */
  bool     hasPrev;
  bool     prevValid;
  uint16_t prevMm;
} ahoverRangeStat_t;

typedef struct {
  ahoverRangeStat_t dir[AHOVER_RANGE_COUNT];
  bool     hasSeq;
  uint32_t lastSeq;
} ahoverRangeStats_t;

void ahoverRangeStatsReset(ahoverRangeStats_t* st);

/** Add one snapshot (repeated snapshots are ignored). @p clearHorizM is the
 *  horizontal clearance used for the "blocked" counter. */
void ahoverRangeStatsUpdate(ahoverRangeStats_t* st, const ahoverSnapshot_t* s, float clearHorizM);
