/*
 * Shared types for the InspectionDrone core (_reallife).
 *
 * This code is identical in Webots (SIL) and in the Crazyflie firmware app. Rules: no dynamic
 * allocation, no globals, float only (the STM32F405 has a single-precision FPU), no blocking
 * calls. The platform talks to the core only through insp_hal_in_t / insp_hal_out_t.
 */
#ifndef INSPECTION_TYPES_REALLIFE_H
#define INSPECTION_TYPES_REALLIFE_H

#include <stdbool.h>

/* The firmware reports an invalid Multiranger / z-ranger reading as 32767 mm. */
#define INSP_RANGE_INVALID_M 32.767f

/* Number of samples in the median filter. */
#define INSP_MEDIAN_N 3

typedef enum {
  INSP_MODE_TAKEOFF = 0,
  INSP_MODE_GOVERNED,
  INSP_MODE_HOVER,
  INSP_MODE_RETREAT,
  INSP_MODE_LAND,
  INSP_MODE_DONE,
  INSP_MODE_REFUSED /* A9 (initial clearance) failed after takeoff: land */
} insp_mode_t;

/* One governed channel (wall or floor). */
typedef struct {
  /* Governor */
  float alpha;       /* 1/s */
  float d_min;       /* m, must never be reached */
  float buffer;      /* m, standoff = d_min + buffer */
  float max_rate;    /* m/s, fastest approach */
  float max_retreat; /* m/s, fastest move away */
  /* Sensor */
  float eps;           /* m, sensor error bound (EPS_W / EPS_F) */
  float r_min;         /* m, shortest valid reading */
  float r_max_used;    /* m, longest reading we trust */
  float sensor_offset; /* m, subtracted from the reading to get the margin */
} insp_channel_params_t;

typedef struct {
  float T; /* s, core step period (0.1 = Multiranger rate) */
  insp_channel_params_t wall;
  insp_channel_params_t floor;
  float psi_max;          /* rad, max abs(yaw) for the wall beam to be trusted (A1) */
  float theta_max;        /* rad, max abs(roll), abs(pitch) (A1, A2) */
  float k_yaw;            /* 1/s, yaw hold gain */
  float cruise_speed;     /* m/s, forward along the corridor */
  float takeoff_height;   /* m, floor margin at which takeoff ends */
  float takeoff_rate;     /* m/s */
  float land_rate;        /* m/s */
  float land_max_time;    /* s, motors off after this long in LAND, even without the floor ranger */
  float land_cutoff;      /* m, motors off when the floor margin is below this */
  float land_still_speed; /* m/s, |vz| below this after land_max_time counts as touchdown */
  int land_down_steps;    /* consecutive steps of low floor reading before the motors stop */
  int land_still_steps;   /* consecutive still steps (after land_max_time) before the motors stop */
  float land_wall_gain;   /* 1/s, landing: speed away from the wall per metre inside the standoff */
  float land_wall_jump;   /* m, landing: a wall reading this much further away than expected is not the wall */
  float retreat_exit_margin; /* m, RETREAT -> GOVERNED once both margins are at least this */
  float a9_wall_min;      /* m, A9: smallest sensed wall margin at which governed flight may start
                             (the floor margin must still reach D_FREE) */
  float end_x;            /* m, end of the corridor on the state estimate */
  float k_hold_x;         /* 1/s, DONE position hold gain along the corridor */
  float max_hold_speed;   /* m/s, DONE position hold speed limit */
  int invalid_steps_to_hover; /* N: consecutive invalid steps before HOVER */
  float hover_timeout;    /* s, HOVER longer than this -> LAND */
  float v_min;            /* V, battery (A6) */
  float q_min;            /* flow quality motion.squal (A6) */
  float q_from;           /* m, floor margin above which takeoff judges the flow quality (A6) */
  int q_steps;            /* consecutive steps below q_min that violate A6 (1 = a single one) */
  float track_err;        /* m/s, onboard tracking proxy tolerance (G6) */
} insp_params_t;

/* Everything the core reads from the platform, once per step. */
typedef struct {
  float t;             /* s, monotonic */
  float wall_range_m;  /* latest left-beam reading, INSP_RANGE_INVALID_M if none */
  float wall_stamp;    /* s, time that reading arrived */
  float floor_range_m; /* latest down reading */
  float floor_stamp;
  float roll, pitch, yaw; /* rad */
  float x;                /* m, state estimate along the corridor */
  float vy_est, vz_est;   /* m/s, state estimate (body y, world z), for the G6 proxy */
  float vbat;             /* V */
  float flow_squal;       /* motion.squal */
} insp_hal_in_t;

/* Everything the core asks the platform to do. Velocities in the body frame (yaw is held at 0). */
typedef struct {
  float vx, vy, vz; /* m/s; +y toward the wall, +z up */
  float yaw_rate;   /* rad/s */
  bool motors_off;
} insp_hal_out_t;

#endif
