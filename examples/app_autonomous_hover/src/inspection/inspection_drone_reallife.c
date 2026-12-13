#include "inspection_drone_reallife.h"

#include <math.h>

static float absf(float x) { return x < 0.0f ? -x : x; }

/* Placeholder values ([example] in the plan) until the hardware is characterized. */
insp_params_t insp_default_params(void) {
  insp_params_t p;
  p.T = 0.1f;

  p.wall.alpha = 1.0f;
  p.wall.d_min = 0.2f;
  p.wall.buffer = 0.3f;
  p.wall.max_rate = 0.3f;
  p.wall.max_retreat = 0.3f;
  p.wall.eps = 0.05f;
  p.wall.r_min = 0.02f;
  p.wall.r_max_used = 1.9f; /* sim Multiranger reads to 2 m */
  p.wall.sensor_offset = 0.0f;

  p.floor.alpha = 1.0f;
  p.floor.d_min = 0.2f;
  p.floor.buffer = 0.3f;
  p.floor.max_rate = 0.2f;
  p.floor.max_retreat = 0.2f;
  p.floor.eps = 0.03f;
  p.floor.r_min = 0.0f;
  p.floor.r_max_used = 2.5f; /* z-ranger noise grows past 2.5 m */
  p.floor.sensor_offset = 0.0f;

  p.psi_max = 0.35f;   /* ~20 deg */
  p.theta_max = 0.61f; /* ~35 deg: readings are tilt-corrected; placeholder until bench-tested */
  p.k_yaw = 1.0f;
  p.cruise_speed = 0.5f;
  p.takeoff_height = 0.8f;
  p.takeoff_rate = 0.3f;
  p.land_rate = 0.15f;
  p.land_max_time = 8.0f;
  p.land_cutoff = 0.06f;
  p.land_still_speed = 0.03f;
  p.land_down_steps = 3;   /* outlasts one false reading in the 3-sample window */
  p.land_still_steps = 10; /* 1 s: in the air, vz can pass through zero */
  p.land_wall_gain = 2.0f; /* 1/s: a 0.2 m/s push settles 0.1 m inside the standoff (flight 2026-12-12 15:43) */
  p.land_wall_jump = 0.06f; /* per reading: 5 % of 0.5 m, plus the 3 cm the drone can move between two */
  p.retreat_exit_margin = 0.4f;
  p.a9_wall_min = 0.5f; /* the standoff; was D_FREE (0.85 m). Above the RETREAT entry (d_min + eps) */
  p.end_x = 9.0f;
  p.k_hold_x = 1.0f;
  p.max_hold_speed = 0.3f;
  p.invalid_steps_to_hover = 3;
  p.hover_timeout = 2.0f;
  p.v_min = 3.2f;
  p.q_min = 30.0f;
  p.q_from = 0.1f; /* as for the battery */
  p.q_steps = 1;
  p.track_err = 0.15f;
  return p;
}

float insp_d_free(const insp_channel_params_t *c) { return c->d_min + c->buffer + c->max_rate / c->alpha + c->eps; }

const char *insp_mode_name(insp_mode_t m) {
  switch (m) {
    case INSP_MODE_TAKEOFF: return "TAKEOFF";
    case INSP_MODE_GOVERNED: return "GOVERNED";
    case INSP_MODE_HOVER: return "HOVER";
    case INSP_MODE_RETREAT: return "RETREAT";
    case INSP_MODE_LAND: return "LAND";
    case INSP_MODE_DONE: return "DONE";
    case INSP_MODE_REFUSED: return "REFUSED";
  }
  return "?";
}

void insp_init(insp_drone_t *d, const insp_params_t *p, float now) {
  d->p = *p;
  d->mode = INSP_MODE_TAKEOFF;
  insp_ranger_init(&d->ranger_wall);
  insp_ranger_init(&d->ranger_floor);
  insp_margin_init(&d->est_wall);
  insp_margin_init(&d->est_floor);
  insp_governor_init(&d->gov_wall);
  insp_governor_init(&d->gov_floor);
  insp_monitor_init(&d->mon_wall);
  insp_monitor_init(&d->mon_floor);
  d->wall.margin = d->floor.margin = 0.0f;
  d->wall.valid = d->floor.valid = false;
  d->wall_gov.cmd = d->wall_gov.prev_cmd = d->wall_gov.cap = 0.0f;
  d->floor_gov = d->wall_gov;
  d->wall_invalid_steps = d->floor_invalid_steps = 0;
  d->mode_since = now;
  d->a9_checked = d->a9_ok = false;
  d->a6_violated = false;
  d->flow_low_steps = 0;
  d->retreat_count = d->hover_count = 0;
  d->done_x = 0.0f;
  d->down_steps = d->still_steps = 0;
  d->motors_stopped = false;
  d->last_wall_margin = d->last_floor_margin = 1e9f;
  d->land_wall = 1e9f;
}

/* Sideways command while landing: away from the wall or zero, never toward it.

   Distance: the wall reading, as long as it continues from the previous one. A reading that jumps
   away is ignored (below about 0.35 m the beam can pass under the wall's face into a recess:
   flights of 2026-12-12); so is a lost one. The last distance is then carried on with the velocity
   estimate. A reading that jumps closer is believed.

   Not on the ground: there the drone cannot follow, and the controller would wind up a lean. */
static float landing_wall_cmd(insp_drone_t *d, const insp_hal_in_t *in) {
  const insp_params_t *p = &d->p;
  if (isfinite(in->vy_est)) /* a broken estimate is itself a reason to land */
    d->land_wall -= in->vy_est * p->T;
  if (d->wall.valid && d->wall.margin < d->land_wall + p->land_wall_jump)
    d->land_wall = d->wall.margin;
  const bool in_air = d->floor.valid ? d->floor.margin > p->land_cutoff : in->vz_est < -p->land_still_speed;
  float cmd = p->land_wall_gain * (d->land_wall - (p->wall.d_min + p->wall.buffer));
  if (!in_air || !(cmd < 0.0f))
    return 0.0f;
  return cmd < -p->wall.max_retreat ? -p->wall.max_retreat : cmd;
}

static void set_mode(insp_drone_t *d, insp_mode_t m, float now) {
  if (m == d->mode)
    return;
  if (m == INSP_MODE_RETREAT)
    d->retreat_count++;
  if (m == INSP_MODE_HOVER)
    d->hover_count++;
  d->mode = m;
  d->mode_since = now;
}

void insp_step(insp_drone_t *d, const insp_hal_in_t *in, insp_hal_out_t *out) {
  const insp_params_t *p = &d->p;
  const float now = in->t;

  /* ---- Perception ---- */
  const bool tilt_ok = absf(in->roll) <= p->theta_max && absf(in->pitch) <= p->theta_max;
  const bool wall_geom_ok = tilt_ok && absf(in->yaw) <= p->psi_max; /* A1 includes yaw */
  insp_ranger_out_t rw = insp_ranger_step(&d->ranger_wall, &p->wall, in->wall_range_m, in->wall_stamp, now, wall_geom_ok);
  insp_ranger_out_t rf = insp_ranger_step(&d->ranger_floor, &p->floor, in->floor_range_m, in->floor_stamp, now, tilt_ok);
  /* Left beam lies along body +y: roll and yaw lengthen it. Down beam: roll and pitch. */
  const float wall_cos = cosf(in->roll) * cosf(in->yaw);
  const float floor_cos = cosf(in->roll) * cosf(in->pitch);
  d->wall = insp_margin_step(&d->est_wall, &rw, in->wall_stamp, wall_cos, p->wall.sensor_offset, now, p->T);
  d->floor = insp_margin_step(&d->est_floor, &rf, in->floor_stamp, floor_cos, p->floor.sensor_offset, now, p->T);
  if (d->wall.valid)
    d->last_wall_margin = d->wall.margin;
  if (d->floor.valid)
    d->last_floor_margin = d->floor.margin;
  d->wall_invalid_steps = d->wall.valid ? 0 : d->wall_invalid_steps + 1;
  d->floor_invalid_steps = d->floor.valid ? 0 : d->floor_invalid_steps + 1;

  /* ---- Governors (always run, so the monitors see a continuous trace) ---- */
  d->wall_gov = insp_governor_step(&d->gov_wall, &p->wall, d->wall.margin, d->wall.valid);
  d->floor_gov = insp_governor_step(&d->gov_floor, &p->floor, d->floor.margin, d->floor.valid);

  /* ---- Monitors: contracts apply in GOVERNED and RETREAT only ---- */
  if (d->mode == INSP_MODE_GOVERNED || d->mode == INSP_MODE_RETREAT) {
    insp_monitor_step(&d->mon_wall, &p->wall, d->wall.margin, d->wall.valid, d->wall_gov.cmd, d->wall_gov.prev_cmd);
    insp_monitor_step(&d->mon_floor, &p->floor, d->floor.margin, d->floor.valid, d->floor_gov.cmd,
                      d->floor_gov.prev_cmd);
  } else {
    insp_monitor_pause(&d->mon_wall);
    insp_monitor_pause(&d->mon_floor);
  }

  /* ---- Mode logic ---- */
  const bool airborne = d->mode != INSP_MODE_TAKEOFF || (d->floor.valid && d->floor.margin > 0.1f);
  const bool flow_judged = d->mode != INSP_MODE_TAKEOFF || (d->floor.valid && d->floor.margin > p->q_from);
  d->flow_low_steps = (flow_judged && in->flow_squal < p->q_min) ? d->flow_low_steps + 1 : 0;
  if (d->mode != INSP_MODE_LAND && d->mode != INSP_MODE_REFUSED &&
      ((airborne && in->vbat < p->v_min) || (d->flow_low_steps > 0 && d->flow_low_steps >= p->q_steps))) {
    d->a6_violated = true; /* A6: battery or flow quality */
    set_mode(d, INSP_MODE_LAND, now);
  }

  const bool too_close_wall = d->wall.valid && d->wall.margin <= p->wall.d_min + p->wall.eps;
  const bool too_close_floor = d->floor.valid && d->floor.margin <= p->floor.d_min + p->floor.eps;
  const bool lost = d->wall_invalid_steps > p->invalid_steps_to_hover ||
                    d->floor_invalid_steps > p->invalid_steps_to_hover;
  const float yaw_rate = -p->k_yaw * in->yaw;

  switch (d->mode) {
    case INSP_MODE_TAKEOFF:
      /* Without the floor reading, takeoff would never end: land. (Not HOVER, which returns to
         GOVERNED without the A9 check.) */
      if (d->floor_invalid_steps > p->invalid_steps_to_hover)
        set_mode(d, INSP_MODE_LAND, now);
      else if (d->floor.valid && d->floor.margin >= p->takeoff_height) {
        /* A9: start governed flight only with room: wall margin at least a9_wall_min (0.5 m),
           floor margin at least its D_FREE. */
        d->a9_checked = true;
        d->a9_ok = d->wall.valid && d->floor.valid && d->wall.margin >= p->a9_wall_min &&
                   d->floor.margin >= insp_d_free(&p->floor);
        set_mode(d, d->a9_ok ? INSP_MODE_GOVERNED : INSP_MODE_REFUSED, now);
      }
      break;
    case INSP_MODE_GOVERNED:
      if (lost)
        set_mode(d, INSP_MODE_HOVER, now);
      else if (too_close_wall || too_close_floor)
        set_mode(d, INSP_MODE_RETREAT, now);
      else if (in->x >= p->end_x) {
        d->done_x = in->x;
        set_mode(d, INSP_MODE_DONE, now);
      }
      break;
    case INSP_MODE_RETREAT:
      if (lost)
        set_mode(d, INSP_MODE_HOVER, now);
      /* Exit once both margins are safely clear (not the full standoff: in wind the floor can sit
         just under 0.5 m for seconds, keeping RETREAT on; 15 m/s run 002). */
      else if (d->wall.valid && d->floor.valid && d->wall.margin >= p->retreat_exit_margin &&
               d->floor.margin >= p->retreat_exit_margin)
        set_mode(d, INSP_MODE_GOVERNED, now);
      break;
    case INSP_MODE_HOVER:
      if (d->wall.valid && d->floor.valid)
        set_mode(d, INSP_MODE_GOVERNED, now);
      else if (now - d->mode_since > p->hover_timeout)
        set_mode(d, INSP_MODE_LAND, now);
      break;
    case INSP_MODE_DONE:
      /* Same lost-reading rule as GOVERNED (15 m/s run 002: DONE carried on blind). */
      if (lost)
        set_mode(d, INSP_MODE_HOVER, now);
      break;
    case INSP_MODE_LAND:
    case INSP_MODE_REFUSED:
      break;
  }

  /* Where the landing starts from, whoever asks for it and whenever. */
  if (d->mode != INSP_MODE_LAND && d->mode != INSP_MODE_REFUSED)
    d->land_wall = d->last_wall_margin;

  /* ---- Actuation ---- */
  switch (d->mode) {
    case INSP_MODE_TAKEOFF:
      insp_velocity_action(0.0f, 0.0f, -p->takeoff_rate, yaw_rate, out);
      break;
    case INSP_MODE_GOVERNED:
      insp_velocity_action(p->cruise_speed, d->wall_gov.cmd, d->floor_gov.cmd, yaw_rate, out);
      break;
    case INSP_MODE_RETREAT: {
      /* Back away on the channel that is too close; the other may only hold or back away.
         Keep moving along the corridor: that does not reduce either margin, and stopping can
         park the drone inside a gust (15 m/s run 001). */
      float cw = too_close_wall ? -p->wall.max_retreat : (d->wall_gov.cmd < 0.0f ? d->wall_gov.cmd : 0.0f);
      float cf = too_close_floor ? -p->floor.max_retreat : (d->floor_gov.cmd < 0.0f ? d->floor_gov.cmd : 0.0f);
      insp_velocity_action(p->cruise_speed, cw, cf, yaw_rate, out);
      break;
    }
    case INSP_MODE_HOVER: {
      /* Blind fallback. Do not park: if the last good reading of a surface was inside the
         standoff, keep backing away from where it was (wind may be pushing us toward it). */
      float cw = d->last_wall_margin < p->wall.d_min + p->wall.buffer ? -p->wall.max_retreat : 0.0f;
      float cf = d->last_floor_margin < p->floor.d_min + p->floor.buffer ? -p->floor.max_retreat : 0.0f;
      insp_velocity_action(0.0f, cw, cf, yaw_rate, out);
      break;
    }
    case INSP_MODE_DONE: {
      /* Hold position: x by a P loop on the state estimate (so wind cannot push it back),
         y and z by the governors, which keep holding the 0.5 m standoff (closing only). */
      float vx = p->k_hold_x * (d->done_x - in->x);
      if (vx > p->max_hold_speed) vx = p->max_hold_speed;
      if (vx < -p->max_hold_speed) vx = -p->max_hold_speed;
      insp_velocity_action(vx, d->wall_gov.cmd, d->floor_gov.cmd, yaw_rate, out);
      break;
    }
    case INSP_MODE_LAND:
    case INSP_MODE_REFUSED:
      /* Fixed slow descent; does not need the floor ranger. Motors stop only when the drone is
         down: a valid floor reading near zero, or (without the ranger) after land_max_time with
         no vertical motion (touchdown). A timer alone cut the motors 4.7 m up (15 m/s run 001).
         Either sign must last several steps, because the motors then stay off: a reading that
         goes invalid after touchdown must not restart them.
         Sideways it keeps its distance from the wall: with a zero command the drone slid from
         0.41 m to 0.15 m on the way down (flight of 2026-12-12 15:43). */
      insp_velocity_action(0.0f, landing_wall_cmd(d, in), p->land_rate, yaw_rate, out);
      {
        bool ranger_says_down = d->floor.valid && d->floor.margin <= p->land_cutoff;
        bool touchdown = now - d->mode_since > p->land_max_time && absf(in->vz_est) < p->land_still_speed;
        d->down_steps = ranger_says_down ? d->down_steps + 1 : 0;
        d->still_steps = touchdown ? d->still_steps + 1 : 0;
        if (d->down_steps >= p->land_down_steps || d->still_steps >= p->land_still_steps)
          d->motors_stopped = true;
        out->motors_off = d->motors_stopped;
      }
      break;
  }

  /* G6 proxy on the velocity actually sent, in the contract modes. */
  if (d->mode == INSP_MODE_GOVERNED || d->mode == INSP_MODE_RETREAT) {
    insp_monitor_track(&d->mon_wall, in->vy_est, out->vy, p->track_err);
    insp_monitor_track(&d->mon_floor, in->vz_est, out->vz, p->track_err);
  }
}
