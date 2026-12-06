/*
 * VelocityActionGenerator (_reallife): turns the two channel commands into a body velocity
 * setpoint, the same as the paper: (vx, vy, vz) = (forward, cmd_closing, -cmd_descent).
 * DroneControls is the platform's job: it receives insp_hal_out_t and sends it on.
 */
#ifndef ACTUATION_REALLIFE_H
#define ACTUATION_REALLIFE_H

#include "inspection_types_reallife.h"

void insp_velocity_action(float forward, float cmd_closing, float cmd_descent, float yaw_rate, insp_hal_out_t *out);

#endif
