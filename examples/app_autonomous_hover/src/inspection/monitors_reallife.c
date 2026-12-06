#include "monitors_reallife.h"

#define TOL 1e-5f /* float rounding */

static float absf(float x) { return x < 0.0f ? -x : x; }

void insp_monitor_init(insp_monitor_t *m) {
  m->cap = m->rate = m->full = m->prev_le = m->next_prev = m->clearance = INSP_OK_SO_FAR;
  m->inconclusive_steps = 0;
  m->track_proxy_misses = 0;
  m->min_margin = 1e9f;
  m->have_prev_step = false;
  m->prev_step_cmd = 0.0f;
}

void insp_monitor_pause(insp_monitor_t *m) { m->have_prev_step = false; }

void insp_monitor_track(insp_monitor_t *m, float v_est, float v_sent, float track_err) {
  if (absf(v_est - v_sent) > track_err)
    m->track_proxy_misses++;
}

void insp_monitor_step(insp_monitor_t *m, const insp_channel_params_t *p, float margin, bool valid, float cmd,
                       float prev_cmd) {
  /* Properties that do not depend on the margin. */
  if (cmd > p->max_rate + TOL)
    m->rate = INSP_VIOLATED;
  if (prev_cmd > p->max_rate + TOL)
    m->prev_le = INSP_VIOLATED;
  /* next: the previous step's cmd must reappear as this step's prev_cmd. */
  if (m->have_prev_step && absf(prev_cmd - m->prev_step_cmd) > TOL)
    m->next_prev = INSP_VIOLATED;
  m->have_prev_step = true;
  m->prev_step_cmd = cmd;

  if (!valid) {
    m->inconclusive_steps++;
    return;
  }

  if (margin < m->min_margin)
    m->min_margin = margin;
  if (margin <= p->d_min)
    m->clearance = INSP_VIOLATED;
  /* The cap limits approach speed. Below -max_retreat the governor is clamped (it backs away at
     its top retreat speed), so the bound is max(cap, -max_retreat). */
  float cap = p->alpha * (margin - p->d_min - p->buffer);
  if (cap < -p->max_retreat)
    cap = -p->max_retreat;
  if (cmd > cap + TOL)
    m->cap = INSP_VIOLATED;
  if (margin >= p->d_min + p->buffer + p->max_rate / p->alpha && absf(cmd - p->max_rate) > TOL)
    m->full = INSP_VIOLATED;
}

bool insp_monitor_guarantees_ok(const insp_monitor_t *m) {
  return m->cap == INSP_OK_SO_FAR && m->rate == INSP_OK_SO_FAR && m->full == INSP_OK_SO_FAR &&
         m->prev_le == INSP_OK_SO_FAR && m->next_prev == INSP_OK_SO_FAR && m->clearance == INSP_OK_SO_FAR;
}
