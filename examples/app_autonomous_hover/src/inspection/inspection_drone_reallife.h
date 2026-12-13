/*
 * InspectionDrone (_reallife): the composed component and the mode logic.
 * One call per step period T:  insp_step(&drone, &in, &out).
 * Evaluation order: perception (rangers -> estimator) -> governors -> monitors -> mode -> actuation.
 */
#ifndef INSPECTION_DRONE_REALLIFE_H
#define INSPECTION_DRONE_REALLIFE_H

#include "actuation_reallife.h"
#include "channel_governor_reallife.h"
#include "inspection_types_reallife.h"
#include "margin_estimator_reallife.h"
#include "monitors_reallife.h"
#include "ranger_reallife.h"

typedef struct {
  insp_params_t p;
  insp_mode_t mode;

  /* Perception */
  insp_ranger_t ranger_wall, ranger_floor;
  insp_margin_channel_t est_wall, est_floor;
  /* Governors */
  insp_governor_t gov_wall, gov_floor;
  /* Monitors */
  insp_monitor_t mon_wall, mon_floor;

  /* Telemetry from the last step (for logs) */
  insp_margin_out_t wall, floor;
  insp_governor_out_t wall_gov, floor_gov;
  int wall_invalid_steps, floor_invalid_steps;
  float mode_since;      /* s, time the current mode started */
  bool a9_checked, a9_ok; /* initial clearance at the start of GOVERNED */
  bool a6_violated;       /* battery / flow quality */
  int flow_low_steps;     /* consecutive judged steps with flow quality below q_min */
  int retreat_count, hover_count;
  float done_x;           /* m, position held in DONE */
  int down_steps, still_steps; /* landing: consecutive steps that look like touchdown */
  bool motors_stopped;         /* latched after touchdown; only insp_init clears it */
  float last_wall_margin, last_floor_margin; /* m, last valid margins (HOVER backs away from these) */
  float land_wall;        /* m, landing: distance kept to the wall, carried on when the reading jumps away */
} insp_drone_t;

insp_params_t insp_default_params(void);
void insp_init(insp_drone_t *d, const insp_params_t *p, float now);
void insp_step(insp_drone_t *d, const insp_hal_in_t *in, insp_hal_out_t *out);

/* D_FREE for a channel: d_min + buffer + max_rate/alpha + eps. A9 needs it on the floor; on the
   wall A9 needs p->a9_wall_min. */
float insp_d_free(const insp_channel_params_t *c);
const char *insp_mode_name(insp_mode_t m);

#endif
