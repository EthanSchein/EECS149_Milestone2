/*
 * Onboard contract monitors (_reallife), one per channel. Finite-trace semantics, sampled every T.
 *
 * Each property is OK_SO_FAR until it fails, then VIOLATED (latched for the whole flight).
 * Steps where the margin is invalid are not judged; they are counted in `inconclusive_steps`.
 *
 *   G5 cap:       always cmd <= max(alpha*(margin - d_min - buffer), -max_retreat)   (when valid)
 *                 (the governor's retreat speed is clamped, so very close it backs away at
 *                  max_retreat rather than at the cap's larger value)
 *   G5 rate:      always cmd <= max_rate
 *   G5 full:      always margin >= d_min+buffer+max_rate/alpha -> cmd == max_rate  (when valid)
 *   G5 prev_le:   always prev_cmd <= max_rate
 *   G5 next_prev: always (not (next False)) -> next(prev_cmd) == cmd
 *                 checked on the pair (k-1, k): the verdict for step k-1 arrives at step k,
 *                 and the last sample is never judged (it has no successor).
 *   G9.1 sensed:  always margin > d_min                                   (when valid)
 *   G6 proxy:     abs(velocity estimate - velocity actually sent) <= track_err, counted, not latched
 */
#ifndef MONITORS_REALLIFE_H
#define MONITORS_REALLIFE_H

#include "inspection_types_reallife.h"

typedef enum { INSP_OK_SO_FAR = 0, INSP_VIOLATED = 1 } insp_verdict_t;

typedef struct {
  insp_verdict_t cap, rate, full, prev_le, next_prev, clearance;
  int inconclusive_steps;
  int track_proxy_misses;
  float min_margin;
  /* state for `next` */
  bool have_prev_step;
  float prev_step_cmd;
} insp_monitor_t;

void insp_monitor_init(insp_monitor_t *m);

void insp_monitor_step(insp_monitor_t *m, const insp_channel_params_t *p, float margin, bool valid, float cmd,
                       float prev_cmd);

/* Call on steps outside the contract modes: the governor keeps stepping, so the `next` check
   must restart instead of comparing against a stale command (15 m/s run 002 false alarm). */
void insp_monitor_pause(insp_monitor_t *m);

/* G6 proxy against the velocity actually sent (not the governor's command; they differ in RETREAT). */
void insp_monitor_track(insp_monitor_t *m, float v_est, float v_sent, float track_err);

bool insp_monitor_guarantees_ok(const insp_monitor_t *m);

#endif
