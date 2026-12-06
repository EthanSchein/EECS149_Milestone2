#include "actuation_reallife.h"

void insp_velocity_action(float forward, float cmd_closing, float cmd_descent, float yaw_rate, insp_hal_out_t *out) {
  out->vx = forward;
  out->vy = cmd_closing; /* +y is toward the wall */
  out->vz = -cmd_descent; /* closing on the floor means going down */
  out->yaw_rate = yaw_rate;
  out->motors_off = false;
}
