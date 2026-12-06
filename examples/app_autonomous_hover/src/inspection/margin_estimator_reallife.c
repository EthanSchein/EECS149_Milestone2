#include "margin_estimator_reallife.h"

void insp_margin_init(insp_margin_channel_t *m) {
  m->n = 0;
  m->head = 0;
  m->last_valid_stamp = 0.0f;
  m->last_reading_valid = false;
  for (int i = 0; i < INSP_MEDIAN_N; i++)
    m->buf[i] = 0.0f;
}

float insp_median_or_min(const float *v, int n) {
  if (n <= 0)
    return 0.0f;
  if (n == 1)
    return v[0];
  if (n == 2)
    return v[0] < v[1] ? v[0] : v[1];
  /* n == 3 */
  float a = v[0], b = v[1], c = v[2];
  if ((a <= b && b <= c) || (c <= b && b <= a))
    return b;
  if ((b <= a && a <= c) || (c <= a && a <= b))
    return a;
  return c;
}

insp_margin_out_t insp_margin_step(insp_margin_channel_t *m, const insp_ranger_out_t *r, float stamp, float tilt_cos,
                                   float sensor_offset, float now, float T) {
  if (r->fresh) {
    m->last_reading_valid = r->valid;
    if (r->valid) {
      m->buf[m->head] = r->raw * tilt_cos - sensor_offset;
      m->head = (m->head + 1) % INSP_MEDIAN_N;
      if (m->n < INSP_MEDIAN_N)
        m->n++;
      m->last_valid_stamp = stamp;
    }
  }

  bool stale = m->n == 0 || (now - m->last_valid_stamp) > 2.0f * T;
  if (stale && m->n > 0) {
    m->n = 0; /* never reuse old samples after a gap */
    m->head = 0;
  }

  insp_margin_out_t o;
  o.valid = !stale && m->last_reading_valid;
  o.margin = insp_median_or_min(m->buf, m->n);
  return o;
}
