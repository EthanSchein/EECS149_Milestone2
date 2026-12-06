/*
 * ChannelGovernor (_reallife). cmd is the allowed approach speed toward the surface (m/s):
 *   valid:   cmd = max(-max_retreat, min(max_rate, alpha * (margin - d_min - buffer)))
 *   invalid: cmd = min(0, last_cmd)   never close on a surface you cannot see
 * prev_cmd is the command from the previous step (the contract's `prev`).
 */
#ifndef CHANNEL_GOVERNOR_REALLIFE_H
#define CHANNEL_GOVERNOR_REALLIFE_H

#include "inspection_types_reallife.h"

typedef struct {
  float last_cmd;
} insp_governor_t;

typedef struct {
  float cmd;
  float prev_cmd;
  float cap; /* alpha * (margin - d_min - buffer); meaningful only when valid */
} insp_governor_out_t;

void insp_governor_init(insp_governor_t *g);
insp_governor_out_t insp_governor_step(insp_governor_t *g, const insp_channel_params_t *p, float margin, bool valid);

#endif
