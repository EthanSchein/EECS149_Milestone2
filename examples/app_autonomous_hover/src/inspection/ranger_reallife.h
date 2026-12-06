/* RangerWall / RangerFloor (_reallife): turn a raw reading into raw value, valid flag and age. */
#ifndef RANGER_REALLIFE_H
#define RANGER_REALLIFE_H

#include "inspection_types_reallife.h"

typedef struct {
  float last_stamp;
  bool have_stamp;
} insp_ranger_t;

typedef struct {
  float raw;   /* m */
  bool valid;  /* A1/A2: reading in range, geometry OK */
  bool fresh;  /* a new reading arrived since the last step */
  float age;   /* s since the reading arrived */
} insp_ranger_out_t;

void insp_ranger_init(insp_ranger_t *r);

/* geometry_ok: the attitude assumptions hold (yaw/tilt within limits). */
insp_ranger_out_t insp_ranger_step(insp_ranger_t *r, const insp_channel_params_t *p, float range_m, float stamp,
                                   float now, bool geometry_ok);

#endif
