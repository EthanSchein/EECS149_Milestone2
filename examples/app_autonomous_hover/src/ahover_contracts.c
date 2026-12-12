/**
 * ahover_contracts.c - The platform's own contracts: sensor accuracy and
 * end-to-end latency. See ahover_contracts.h.
 *
 * Comparisons are written so that a NaN counts as a violation.
 */
#include "ahover_contracts.h"

#include <math.h>
#include <string.h>

#include "ahover_config.h"
#include "ahover_hal.h"

/* From |r - d| <= rho d follows d <= r / (1 - rho), so |r - d| <= rho/(1-rho) r:
 * the error bound in terms of the reading, which is all the drone has. */
#define ACC_K (AHOVER_ACC_REL_ERR / (1.0f - AHOVER_ACC_REL_ERR))

/* ------------------------------------------------------------------------ */
/* Sensor accuracy (G1c / G2c)                                               */
/* ------------------------------------------------------------------------ */

bool ahoverAccuracyAgree(float a, float b, float dtS) {
  /* |a - b| <= |a - d_a| + |d_a - d_b| + |d_b - b|
   *         <= k a + v dt + k b                      (+ slack) */
  const float bound = ACC_K * (fabsf(a) + fabsf(b)) + AHOVER_ACC_SPEED_MPS * fabsf(dtS) + AHOVER_ACC_SLACK_M;
  return fabsf(a - b) <= bound;
}

/* The slot insp_median_or_min() takes its value from, with the same tie
 * rules (src/inspection/margin_estimator_reallife.c). With n < 3 the window
 * holds slots 0..n-1: the core only ever empties it completely. */
static int medianSlot(const float* v, int n) {
  if (n <= 1) {
    return 0;
  }
  if (n == 2) {
    return v[0] < v[1] ? 0 : 1;
  }
  const float a = v[0], b = v[1], c = v[2];
  if ((a <= b && b <= c) || (c <= b && b <= a)) {
    return 1;
  }
  if ((b <= a && a <= c) || (c <= a && a <= b)) {
    return 0;
  }
  return 2;
}

void ahoverAccuracyReset(ahoverAccuracyMon_t* m) {
  memset(m, 0, sizeof(*m));
}

void ahoverAccuracyStep(ahoverAccuracyMon_t* m, const insp_margin_channel_t* est, float stamp, bool marginValid,
                        bool judged) {
  /* The core's ranger calls a reading new when its stamp changed since the
   * previous step; the estimator pushes a new, valid one into the window and
   * records its stamp as the newest valid one. */
  const bool fresh = !m->haveStamp || stamp != m->lastStamp;
  m->lastStamp = stamp;
  m->haveStamp = true;
  const bool pushed = fresh && est->last_reading_valid && est->last_valid_stamp == stamp;

  if (pushed) {
    const int slot = m->head;               /* where the core just wrote it */
    const float sample = est->buf[slot];    /* tilt-corrected, as the median sees it */
    bool outlier = false;
    if (m->n > 0) {
      /* Against the median of the window it joins: the margin the governor
       * used last step, itself robust to one outlier. */
      const int ms = medianSlot(m->val, m->n);
      outlier = !ahoverAccuracyAgree(sample, m->val[ms], stamp - m->stamp[ms]);
    }
    m->stamp[slot] = stamp;
    m->outlier[slot] = outlier;
    if (outlier && judged) {
      m->outliers++;
    }
  }

  /* Follow the core's window, including the emptying after a gap. */
  memcpy(m->val, est->buf, sizeof(m->val));
  m->n = est->n;
  m->head = est->head;
  if (m->n == 0) {
    memset(m->outlier, 0, sizeof(m->outlier));
  }

  /* The margin must rest on a majority of corroborated readings. Not judged
   * when the margin is invalid: the governor does not close on it then, and
   * the core counts the step as inconclusive (A1/A2). */
  if (judged && marginValid && m->n > 0) {
    int bad = 0;
    for (int i = 0; i < m->n; i++) {
      if (m->outlier[i]) {
        bad++;
      }
    }
    if (2 * bad > m->n) {
      m->violated = true;
    }
  }
}

/* ------------------------------------------------------------------------ */
/* Latency (GL1 / GL2)                                                       */
/* ------------------------------------------------------------------------ */

/* Tick difference; an "earlier" time that is later (a snapshot taken between
 * reading the clock and using it) counts as no delay. */
static uint32_t elapsedMs(uint32_t later, uint32_t earlier) {
  const int32_t d = (int32_t)(later - earlier);
  return (d > 0) ? (uint32_t)d : 0u;
}

void ahoverLatencyReset(ahoverLatencyMon_t* m) {
  memset(m, 0, sizeof(*m));
}

void ahoverLatencyStep(ahoverLatencyMon_t* m, uint32_t acqMs, const uint32_t pubMs[AHOVER_CH_COUNT],
                       uint32_t decisionMs, bool judged) {
  m->pipeMs = elapsedMs(decisionMs, acqMs);
  if (judged) {
    if (m->pipeMs > m->pipeMaxMs) {
      m->pipeMaxMs = m->pipeMs;
    }
    if (m->pipeMs > AHOVER_LAT_PIPE_MAX_MS) {
      /* One snapshot feeds both channels. */
      m->violated[AHOVER_CH_WALL] = true;
      m->violated[AHOVER_CH_FLOOR] = true;
    }
  }

  for (int ch = 0; ch < AHOVER_CH_COUNT; ch++) {
    /* Only a reading published since the previous step has a meaningful
     * publication-to-decision time; a held one ages, and that is AL2. */
    const bool isNew = pubMs[ch] != 0 && pubMs[ch] != m->lastPubMs[ch];
    m->lastPubMs[ch] = pubMs[ch];
    m->e2eMs[ch] = isNew ? elapsedMs(decisionMs, pubMs[ch]) : 0u;
    if (judged && isNew) {
      if (m->e2eMs[ch] > m->e2eMaxMs[ch]) {
        m->e2eMaxMs[ch] = m->e2eMs[ch];
      }
      if (m->e2eMs[ch] > AHOVER_LAT_E2E_MAX_MS) {
        m->violated[ch] = true;
      }
    }
  }
}

/* ------------------------------------------------------------------------ */
/* Both                                                                      */
/* ------------------------------------------------------------------------ */

void ahoverContractsReset(ahoverContracts_t* c) {
  for (int ch = 0; ch < AHOVER_CH_COUNT; ch++) {
    ahoverAccuracyReset(&c->acc[ch]);
  }
  ahoverLatencyReset(&c->lat);
}

void ahoverContractsStep(ahoverContracts_t* c, const insp_drone_t* d, const insp_hal_in_t* in,
                         const ahoverSnapshot_t* s, uint32_t decisionMs, bool judged) {
  ahoverAccuracyStep(&c->acc[AHOVER_CH_WALL], &d->est_wall, in->wall_stamp, d->wall.valid, judged);
  ahoverAccuracyStep(&c->acc[AHOVER_CH_FLOOR], &d->est_floor, in->floor_stamp, d->floor.valid, judged);
  const uint32_t pub[AHOVER_CH_COUNT] = { s->rangeUpdateMs[AHOVER_RANGE_LEFT], s->rangeUpdateMs[AHOVER_RANGE_DOWN] };
  ahoverLatencyStep(&c->lat, s->timeMs, pub, decisionMs, judged);
}

uint8_t ahoverContractsBits(const ahoverContracts_t* c, ahoverChannel_t ch) {
  uint8_t b = 0;
  if (c->acc[ch].violated) {
    b |= AHOVER_MONBIT_ACCURACY;
  }
  if (c->lat.violated[ch]) {
    b |= AHOVER_MONBIT_LATENCY;
  }
  return b;
}

bool ahoverContractsViolated(const ahoverContracts_t* c) {
  return (ahoverContractsBits(c, AHOVER_CH_WALL) | ahoverContractsBits(c, AHOVER_CH_FLOOR)) != 0;
}

int ahoverContractsOutliers(const ahoverContracts_t* c) {
  return c->acc[AHOVER_CH_WALL].outliers + c->acc[AHOVER_CH_FLOOR].outliers;
}
