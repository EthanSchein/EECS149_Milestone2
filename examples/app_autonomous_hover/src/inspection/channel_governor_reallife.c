#include "channel_governor_reallife.h"

void insp_governor_init(insp_governor_t *g) { g->last_cmd = 0.0f; }

insp_governor_out_t insp_governor_step(insp_governor_t *g, const insp_channel_params_t *p, float margin, bool valid) {
  insp_governor_out_t o;
  o.prev_cmd = g->last_cmd;
  o.cap = p->alpha * (margin - p->d_min - p->buffer);
  float cmd;
  if (valid) {
    cmd = o.cap < p->max_rate ? o.cap : p->max_rate;
    if (cmd < -p->max_retreat)
      cmd = -p->max_retreat;
  } else {
    cmd = g->last_cmd < 0.0f ? g->last_cmd : 0.0f;
  }
  g->last_cmd = cmd;
  o.cmd = cmd;
  return o;
}
