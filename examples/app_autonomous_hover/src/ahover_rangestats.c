/**
 * ahover_rangestats.c - Per-sensor ranging statistics. See ahover_rangestats.h.
 */
#include "ahover_rangestats.h"

#include <string.h>

#include "ahover_config.h"

static void inc(uint16_t* v) {
  if (*v < 0xFFFFu) {
    (*v)++;
  }
}

void ahoverRangeStatsReset(ahoverRangeStats_t* st) {
  memset(st, 0, sizeof(*st));
  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    st->dir[i].minValidMm = AHOVER_RANGE_STAT_NONE;
    st->dir[i].maxValidMm = AHOVER_RANGE_STAT_NONE;
    st->dir[i].lastMm = (uint16_t)AHOVER_RANGE_NO_TARGET_MM;
  }
}

void ahoverRangeStatsUpdate(ahoverRangeStats_t* st, const ahoverSnapshot_t* s, float clearHorizM) {
  if (s->seq == 0 || (st->hasSeq && s->seq == st->lastSeq)) {
    return;
  }
  st->hasSeq = true;
  st->lastSeq = s->seq;

  const float clearMm = clearHorizM * 1000.0f;

  for (int i = 0; i < AHOVER_RANGE_COUNT; i++) {
    ahoverRangeStat_t* d = &st->dir[i];
    const uint16_t mm = s->rangeMm[i];
    const bool valid = ((s->rangeValid >> i) & 1u) != 0;

    inc(&d->samples);
    d->lastMm = mm;

    if (valid) {
      inc(&d->valid);
      if (d->minValidMm == AHOVER_RANGE_STAT_NONE || mm < d->minValidMm) {
        d->minValidMm = mm;
      }
      if (d->maxValidMm == AHOVER_RANGE_STAT_NONE || mm > d->maxValidMm) {
        d->maxValidMm = mm;
      }
      if (i <= AHOVER_RANGE_RIGHT && (float)mm < clearMm) {
        inc(&d->blocked);
      }
    }

    if (d->hasPrev) {
      if (valid != d->prevValid) {
        inc(&d->flips);
      } else if (valid) {
        const int diff = (int)mm - (int)d->prevMm;
        if (diff > AHOVER_RANGE_SPIKE_MM || diff < -AHOVER_RANGE_SPIKE_MM) {
          inc(&d->spikes);
        }
      }
    }
    d->hasPrev = true;
    d->prevValid = valid;
    d->prevMm = mm;
  }
}
