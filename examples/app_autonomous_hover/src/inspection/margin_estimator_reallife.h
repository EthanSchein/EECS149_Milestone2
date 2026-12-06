/*
 * MarginEstimator (_reallife), one instance per channel.
 *
 * On each fresh, valid reading: margin sample = raw * tilt_cos - sensor_offset, pushed into a
 * 3-sample window. The margin is the median of the window (one spike is rejected). With fewer
 * than 3 samples it is the smallest one (conservative).
 * valid = the latest reading was valid AND the newest valid sample is at most 2T old.
 * When the data goes stale (> 2T) the window is emptied, so old samples are never reused.
 */
#ifndef MARGIN_ESTIMATOR_REALLIFE_H
#define MARGIN_ESTIMATOR_REALLIFE_H

#include "inspection_types_reallife.h"
#include "ranger_reallife.h"

typedef struct {
  float buf[INSP_MEDIAN_N];
  int n;    /* samples in the window */
  int head; /* next write index */
  float last_valid_stamp;
  bool last_reading_valid;
} insp_margin_channel_t;

typedef struct {
  float margin; /* m */
  bool valid;
} insp_margin_out_t;

void insp_margin_init(insp_margin_channel_t *m);

insp_margin_out_t insp_margin_step(insp_margin_channel_t *m, const insp_ranger_out_t *r, float stamp, float tilt_cos,
                                   float sensor_offset, float now, float T);

/* Exposed for unit tests. */
float insp_median_or_min(const float *v, int n);

#endif
