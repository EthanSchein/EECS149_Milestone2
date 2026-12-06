#include "ranger_reallife.h"

void insp_ranger_init(insp_ranger_t *r) {
  r->last_stamp = 0.0f;
  r->have_stamp = false;
}

insp_ranger_out_t insp_ranger_step(insp_ranger_t *r, const insp_channel_params_t *p, float range_m, float stamp,
                                   float now, bool geometry_ok) {
  insp_ranger_out_t o;
  o.raw = range_m;
  o.fresh = !r->have_stamp || stamp != r->last_stamp;
  r->last_stamp = stamp;
  r->have_stamp = true;
  o.age = now - stamp;
  o.valid = geometry_ok && range_m < INSP_RANGE_INVALID_M - 0.001f && range_m >= p->r_min &&
            range_m <= p->r_max_used;
  return o;
}
