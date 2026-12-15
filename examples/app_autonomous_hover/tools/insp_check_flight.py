#!/usr/bin/env python3
"""Offline check of a real InspectionDrone flight against its contracts.

    python3 ahover_download_log.py --csv flight1.csv      # writes flight1.csv + flight1.json
    python3 insp_check_flight.py flight1.csv

The counterpart of the simulation's check_trace_reallife.py. The simulation
has ground truth (the simulator's true positions); a flight log does not. So
this tool checks what the log can show, and says what it cannot:

  checked here, from the onboard log
    A9      initial clearance at the start of governed flight (wall 0.5 m,
            floor D_FREE; a version 2 log: the wall's D_FREE, 0.85 m)
    A1/A2   steps under contract whose margin was invalid (inconclusive)
    A6      battery and flow quality
    G5      governor: cap, max rate, full rate when far. Recomputed here from
            the logged margins and commands, independently of the onboard
            monitor, and compared with what the monitor latched
    G9      clearance > d_min ON SENSED MARGINS
    G1c/G2c sensor accuracy, runtime part: readings consistent with 5 %
            accuracy. Recomputed here from the raw readings and their ages
            (the core's median window rebuilt), and compared with the onboard
            monitor. Single outliers are counted (assumption EA1 failed once),
            a window whose majority are outliers is a violation
    GL      latency: the onboard verdict; and, recomputed, the publication-to-
            step age of every new reading (a lower bound of GL2, which adds
            the decision time). GL1 (acquisition to decision) is measured
            onboard only (insp.latMax)
    G6      tracking proxy: velocity estimate against the setpoint sent
    wiring  that the setpoint sent is what the mode says it should be (or
            the hold of a contract response)

  NOT checkable without an external measurement (motion capture, Lighthouse,
  or a tape measure and a camera)
    G1/G2   sensor accuracy itself: |reading - true distance| <= 5 % (EA1).
            Validated on the bench and at the hold: insp_sensor_accuracy.py
    G9      clearance on the TRUE distance, which is the actual safety verdict
    G6      true tracking error

Exit code: 0 no guarantee broken on sensed data, 1 a guarantee was broken,
2 no flight in the log.

    python3 insp_check_flight.py --selftest     # after make -C test
    python3 insp_plot_flight.py flight1.csv     # the same judgements, drawn over time
"""

import argparse
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ahover_download_log as dl  # noqa: E402  (stdlib only)

CONTRACT_MODES = ('GOVERNED', 'RETREAT')
LANDING_MODES = ('LAND', 'REFUSED')
# The log stores margins in mm and commands in mm/s.
TOL = 0.0025

# insp_default_params(), used only when the log's own parameters are missing.
DEFAULT_PARAMS = {
    't': 0.1, 'cruise_speed': 0.5, 'end_x': 9.0, 'takeoff_height': 0.8, 'takeoff_rate': 0.3, 'land_rate': 0.15,
    'alpha': 1.0, 'wall_d_min': 0.2, 'wall_buffer': 0.3, 'wall_max_rate': 0.3, 'wall_max_retreat': 0.3,
    'wall_eps': 0.05, 'floor_d_min': 0.2, 'floor_buffer': 0.3, 'floor_max_rate': 0.2, 'floor_max_retreat': 0.2,
    'floor_eps': 0.03, 'v_min': 3.2, 'q_min': 30.0, 'track_err': 0.15,
    'wall_r_max_used': 1.9, 'floor_r_max_used': 2.5, 'theta_max': 0.61, 'psi_max': 0.35,
    # version 3 on: A9's wall threshold, the platform contracts' bounds (src/ahover_config.h)
    'a9_wall': 0.5, 'acc_rel_err': 0.05, 'acc_speed': 1.0, 'acc_slack': 0.01, 'lat_pipe_max': 0.05,
    'lat_e2e_max': 0.15,
    # version 4 on: contract W, the wind the operator declared and its bounds
    'wind_along': 0.0, 'wind_cross': 0.0, 'wind_vert': 0.0, 'wind_rated_horiz': 0.5, 'wind_rated_cross': 0.5,
    'wind_rated_vert': 0.5, 'wind_lean_max': 4.0, 'wind_track_over': 0.15, 'wind_track_short': 0.25,
    'wind_pos_err': 0.3,
}
WIND_WINDOW = 10                       # AHOVER_WIND_WINDOW_STEPS
# insp_default_params(), not logged
R_MIN = {'wall': 0.02, 'floor': 0.0}
INVALID_M = 32.767                     # INSP_RANGE_INVALID_M
RANGE_MAX_VALID_MM = 4000              # AHOVER_RANGE_MAX_VALID_MM
AGE_UNKNOWN_MS = 255                   # the record's "older than that"
MONBIT_CORE, MONBIT_ACCURACY, MONBIT_LATENCY = 0x3F, 0x40, 0x80
MONBIT_HOLD = 0x1F | MONBIT_ACCURACY | MONBIT_LATENCY      # responses that hold the step's output


def num(row, key):
    v = row.get(key, '')
    return None if v in ('', None) else float(v)


def flag(row, key):
    return str(row.get(key, '')) == '1'


def d_free(p, ch):
    return p[ch + '_d_min'] + p[ch + '_buffer'] + p[ch + '_max_rate'] / p['alpha'] + p[ch + '_eps']


def a9_threshold(p, ch):
    """A9: the smallest margin at which governed flight may start."""
    return p['a9_wall'] if ch == 'wall' else d_free(p, ch)


def contract_params(logged):
    """The parameters a flight was judged with: its log's, and the defaults for
    anything the log lacks. A version 2 log has no a9_wall: its firmware
    started governed flight at the wall's D_FREE."""
    p = dict(DEFAULT_PARAMS)
    if logged:
        p.update(logged)
        if 'a9_wall' not in logged:
            p['a9_wall'] = d_free(p, 'wall')
        p['platform_monitors'] = 'acc_rel_err' in logged
        p['wind_monitors'] = 'wind_rated_horiz' in logged
    return p


def wind_rated(p):
    """Contract W's assumption on the declared wind: (position estimate, movement)."""
    return (math.hypot(p['wind_along'], p['wind_cross']) <= p['wind_rated_horiz'] + 1e-6,
            abs(p['wind_cross']) <= p['wind_rated_cross'] + 1e-6 and abs(p['wind_vert']) <= p['wind_rated_vert'] + 1e-6)


def annotate_wind(flight, steps, p):
    """Contract W, rebuilt as ahoverWindStep() does it. Adds to each step
      aw         None outside the contract modes, else 'ok' / 'bad': declared
                 wind above a rating, or a window whose mean lean contradicts it
      g6ww,g6wf  None outside a finished window, else 'ok' / 'bad' for the
                 window the step belongs to
      gpw,gpf    position estimate against the ranger since governed flight
                 began, m; None when not judged
    and to the window's first step lean (deg), ovw/ovf and shw/shf (m/s)."""
    rated = all(wind_rated(p))
    window_s = WIND_WINDOW * p['t']
    for st in steps:
        st['aw'] = ('ok' if rated else 'bad') if st['gov'] else None
        st.update({k: None for k in ('g6ww', 'g6wf', 'gpw', 'gpf', 'lean', 'ovw', 'ovf', 'shw', 'shf')})

    for ch, key, pos_key, out, sign in (('wall', 'w', 'y_m', 'vy_out', 1.0), ('floor', 'f', 'z_m', 'vz_out', -1.0)):
        n, prev, ref = 0, 0.0, None
        for i, (r, st) in enumerate(zip(flight, steps)):
            m, pos, cmd = num(r, ch + '_margin'), num(r, pos_key), sign * (num(r, out) or 0.0)
            valid = flag(r, ch + '_valid') and m is not None
            if not valid:
                n = 0
            elif n == WIND_WINDOW:
                moved = start - m
                over, short = (moved - caps * p['t']) / window_s, (cmds * p['t'] - moved) / window_s
                bad = over > p['wind_track_over'] + TOL or short > p['wind_track_short'] + TOL
                for s in steps[i - n:i]:
                    s['g6w' + key] = 'bad' if bad else 'ok'
                steps[i - n]['ov' + key], steps[i - n]['sh' + key] = over, short
                n = 0
            if st['gov'] and valid:
                if n == 0:
                    start, cmds, caps = m, 0.0, 0.0
                cmds, caps, n = cmds + cmd, caps + max(cmd, prev), n + 1
                if pos is not None:
                    ref = ref or (m, sign * pos)
                    st['gp' + key] = abs((sign * pos - ref[1]) - (ref[0] - m))
            else:
                n = 0
            prev = cmd

    n = 0
    for i, st in enumerate(steps):
        n = n + 1 if st['gov'] else 0
        if n == WIND_WINDOW:
            w = flight[i + 1 - n:i + 1]
            lean = math.hypot(sum(num(r, 'roll_deg') or 0.0 for r in w), sum(num(r, 'pitch_deg') or 0.0 for r in w)) / n
            steps[i + 1 - n]['lean'] = lean
            if lean > p['wind_lean_max'] + 0.01:
                for s in steps[i + 1 - n:i + 1]:
                    s['aw'] = 'bad'
            n = 0


def agree(a, b, dt, p):
    """ahoverAccuracyAgree(): readings a and b (m), dt s apart, can both be
    within acc_rel_err of the true distance of a surface moving at most
    acc_speed along the beam."""
    k = p['acc_rel_err'] / (1.0 - p['acc_rel_err'])
    return abs(a - b) <= k * (abs(a) + abs(b)) + p['acc_speed'] * abs(dt) + p['acc_slack']


def median_slot(v, n):
    """The slot the core's median-or-min takes its value from (same tie rules)."""
    if n <= 1:
        return 0
    if n == 2:
        return 0 if v[0] < v[1] else 1
    a, b, c = v
    if a <= b <= c or c <= b <= a:
        return 1
    if b <= a <= c or c <= a <= b:
        return 0
    return 2


class Window:
    """One channel's 3-sample median window, as the core keeps it
    (margin_estimator_reallife.c), with the outlier flag ahover_contracts.c
    keeps per slot. Rebuilt step by step from the log."""

    def __init__(self):
        self.val, self.stamp, self.out = [0.0] * 3, [0] * 3, [False] * 3
        self.n = self.head = 0
        self.last_stamp = None
        self.last_valid_stamp = None
        self.last_reading_valid = False

    def step(self, t_ms, stamp_ms, sample, margin_valid, p):
        """One core step. stamp_ms: the reading's publication time (None if the
        log cannot tell); sample: the tilt-corrected reading, None if the core
        would reject it; margin_valid: the core's verdict, as logged.
        Returns (new reading?, outlier: None if not pushed)."""
        fresh = stamp_ms is not None and stamp_ms != self.last_stamp
        if stamp_ms is not None:
            self.last_stamp = stamp_ms
        outlier = None
        if fresh:
            self.last_reading_valid = sample is not None
            if sample is not None:
                outlier = False
                if self.n > 0:
                    ms = median_slot(self.val[:self.n] if self.n < 3 else self.val, self.n)
                    outlier = not agree(sample, self.val[ms], (stamp_ms - self.stamp[ms]) / 1000.0, p)
                self.val[self.head], self.stamp[self.head], self.out[self.head] = sample, stamp_ms, outlier
                self.head = (self.head + 1) % 3
                self.n = min(self.n + 1, 3)
                self.last_valid_stamp = stamp_ms
        # Emptied after a gap (stale). The logged validity says so whenever the
        # last reading was valid; otherwise only the age rule (> 2T) can.
        if margin_valid:
            stale = False
        elif self.last_reading_valid:
            stale = True
        else:
            stale = self.last_valid_stamp is None or t_ms - self.last_valid_stamp > 2000 * p['t']
        if stale and self.n > 0:
            self.n = self.head = 0
            self.out = [False] * 3
        return fresh, outlier

    def majority_outliers(self):
        return self.n > 0 and 2 * sum(self.out[:self.n]) > self.n


def annotate(rows, p):
    """The per-step view of a flight: for every record in which the core was in
    control, what each contract says about that step. The report below and the
    plots (insp_plot_flight.py) are both built from this.

    Returns (flight, steps): the rows, and one dict per row with
      judged   the onboard monitors judged this step (see below)
      gov      the step ended in a contract mode (GOVERNED / RETREAT)
      a9       None until A9 has been checked, then 'ok' / 'bad'
      a1, a2   wall / floor reading usable at this step: 'ok' / 'bad'
      a6       'ok' / 'bad' (battery, flow quality; latched by the core)
      g5w,g5f  governor guarantees recomputed from the logged margin and
               command: None when not judged, else 'ok' / 'bad'; 'why' lists
               which of cap / rate / full failed
      g9w,g9f  sensed clearance > d_min: None when not judged or the margin is
               invalid, else 'ok' / 'bad'
      g6w,g6f  tracking proxy: None outside the contract modes, else the
               absolute error in m/s
      accw,accf  sensor accuracy (G1c/G2c), rebuilt: None when not judged, else
               'ok', 'outlier' (a reading that cannot be within 5 % joined the
               median window: counted) or 'bad' (most of the window are such)
      outw,outf  an outlier joined the window at this judged step
      e2ew,e2ef  latency: publication-to-step age (ms) of a reading new at this
               judged step, None otherwise. A lower bound of the onboard GL2
      aw, g6ww, g6wf, gpw, gpf   contract W, see annotate_wind()
      onb_w, onb_f   what the onboard monitors had latched by this step (bits)

    Two views of "under contract", because of the order inside a core step
    (perception, governors, monitors, THEN the mode logic, then actuation):
      judged   the monitors judge a step by the mode it STARTED in, which is
               the mode the previous record ended in. The step in which the
               core leaves GOVERNED is still judged; the step in which it
               enters is not. A landing the platform asked for before the
               step is the exception: that step started in LAND.
      gov      the setpoint and the G6 proxy belong to the mode the step
               ENDED in, which is the mode in the record.
    """
    flight = [r for r in rows if r.get('mode')]
    steps = []
    prev_mode = 'TAKEOFF'
    a9 = None
    a6_bad = False
    windows = {'wall': Window(), 'floor': Window()}
    for r in flight:
        asked_before = r['mode'] in LANDING_MODES and flag(r, 'land_req')
        judged = prev_mode in CONTRACT_MODES and not asked_before
        prev_mode = r['mode']
        st = {'judged': judged, 'gov': r['mode'] in CONTRACT_MODES, 'why': {}}

        if flag(r, 'a9_checked'):
            a9 = 'ok' if flag(r, 'a9_ok') else 'bad'
        st['a9'] = a9
        a6_bad = a6_bad or flag(r, 'a6_violated')
        st['a6'] = 'bad' if a6_bad else 'ok'

        for ch, key in (('wall', 'w'), ('floor', 'f')):
            valid = flag(r, ch + '_valid')
            st['a1' if ch == 'wall' else 'a2'] = 'ok' if valid else 'bad'
            d_min, buf = p[ch + '_d_min'], p[ch + '_buffer']
            rate, retreat, alpha = p[ch + '_max_rate'], p[ch + '_max_retreat'], p['alpha']
            g5 = g9 = None
            if judged:
                cmd = num(r, ch + '_cmd')
                why = []
                if cmd is not None and cmd > rate + TOL:
                    why.append('rate')
                if valid and cmd is not None:
                    m = num(r, ch + '_margin')
                    if cmd > max(alpha * (m - d_min - buf), -retreat) + TOL:
                        why.append('cap')
                    # Skip the boundary itself: the log's millimetres cannot tell which side it was on.
                    if m >= d_min + buf + rate / alpha + TOL and abs(cmd - rate) > TOL:
                        why.append('full')
                    g9 = 'bad' if m <= d_min else 'ok'
                g5 = 'bad' if why else 'ok'
                st['why'][ch] = why
            st['g5' + key], st['g9' + key] = g5, g9
            bits = r.get('mon_%s_bits' % ch, '')
            st['onb_' + key] = int(bits) if bits != '' else 0

        for key, est, out in (('g6w', 'vy_body_mps', 'vy_out'), ('g6f', 'vz_mps', 'vz_out')):
            e, o = num(r, est), num(r, out)
            st[key] = abs(e - o) if (st['gov'] and e is not None and o is not None) else None

        # Contracts 1/2 (accuracy) and L (latency): the core's view of each
        # reading, rebuilt from the raw value, its age and the attitude.
        t_ms = int(float(r['time_ms']))
        roll, pitch, yaw = (math.radians(num(r, k) or 0.0) for k in ('roll_deg', 'pitch_deg', 'yaw_deg'))
        tilt_ok = abs(roll) <= p['theta_max'] and abs(pitch) <= p['theta_max']
        for ch, key, raw, ok, cos in (('wall', 'w', 'left_raw_mm', tilt_ok and abs(yaw) <= p['psi_max'],
                                       math.cos(roll) * math.cos(yaw)),
                                      ('floor', 'f', 'down_raw_mm', tilt_ok, math.cos(roll) * math.cos(pitch))):
            age, mm = num(r, ch + '_age_ms'), num(r, raw)
            stamp = None if age is None or age >= AGE_UNKNOWN_MS else t_ms - int(age)
            reading = None if mm is None or mm > RANGE_MAX_VALID_MM else mm / 1000.0
            usable = ok and reading is not None and R_MIN[ch] <= reading <= p[ch + '_r_max_used']
            valid = flag(r, ch + '_valid')
            fresh, outlier = windows[ch].step(t_ms, stamp, reading * cos if usable else None, valid, p)
            acc = None
            if judged:
                acc = 'bad' if valid and windows[ch].majority_outliers() else 'outlier' if outlier else 'ok'
            st['acc' + key], st['out' + key] = acc, bool(judged and outlier)
            st['e2e' + key] = age if (judged and fresh and age is not None) else None
        steps.append(st)
    annotate_wind(flight, steps, p)
    return flight, steps


def analyse(rows, p):
    """Returns a dict of findings for the rows where the core was flying."""
    flight, steps = annotate(rows, p)
    res = {'steps': len(flight)}
    if not flight:
        return res
    judged = [r for r, s in zip(flight, steps) if s['judged']]
    gov = [r for r, s in zip(flight, steps) if s['gov']]
    res['contract_steps'] = len(judged)

    # ---- timeline ----
    timeline = []
    for r in flight:
        if not timeline or timeline[-1][0] != r['mode']:
            timeline.append([r['mode'], float(r['t_s']), float(r['t_s'])])
        timeline[-1][2] = float(r['t_s'])
    res['timeline'] = timeline
    res['modes'] = [m for m, _a, _b in timeline]
    res['retreats'] = res['modes'].count('RETREAT')
    res['hovers'] = res['modes'].count('HOVER')
    res['reached_done'] = 'DONE' in res['modes']
    dts = [round(float(b['t_s']) - float(a['t_s']), 3) for a, b in zip(flight, flight[1:])]
    res['period_max'] = max(dts) if dts else 0.0
    res['period_bad'] = sum(1 for d in dts if abs(d - p['t']) > 0.02)

    # ---- assumptions ----
    checked = [r for r in flight if flag(r, 'a9_checked')]
    res['a9_checked'] = bool(checked)
    res['a9_ok'] = steps[-1]['a9'] == 'ok'
    if checked:
        first = checked[0]
        res['a9_wall'], res['a9_floor'] = num(first, 'wall_margin'), num(first, 'floor_margin')
    res['inc_wall'] = sum(1 for s in steps if s['judged'] and s['a1'] == 'bad')
    res['inc_floor'] = sum(1 for s in steps if s['judged'] and s['a2'] == 'bad')
    res['a6_violated'] = steps[-1]['a6'] == 'bad'
    airborne = [r for r in flight if r['mode'] != 'TAKEOFF' and r['mode'] not in LANDING_MODES]
    res['vbat_min'] = min((num(r, 'vbat_v') for r in airborne), default=None)
    res['squal_min'] = min((num(r, 'flow_squal') for r in airborne), default=None)

    # ---- guarantees on sensed data ----
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        margins = [num(r, ch + '_margin') for r, s in zip(flight, steps) if s['g9' + key] is not None]
        res[ch + '_min'] = min(margins, default=None)
        res[ch + '_clearance_bad'] = sum(1 for s in steps if s['g9' + key] == 'bad')
        for what in ('cap', 'rate', 'full'):
            res['%s_%s_bad' % (ch, what)] = sum(1 for s in steps if what in s['why'].get(ch, ()))
        # What the onboard monitor latched (bits accumulate, so the last record has them all).
        res[ch + '_onboard_bits'] = steps[-1]['onb_' + key]

    # ---- platform contracts: accuracy (rebuilt), latency (lower bound) ----
    e2e_bound = round(p['lat_e2e_max'] * 1000.0)
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        res[ch + '_outliers'] = sum(1 for s in steps if s['out' + key])
        res[ch + '_accuracy_bad'] = sum(1 for s in steps if s['acc' + key] == 'bad')
        e2e = [s['e2e' + key] for s in steps if s['e2e' + key] is not None]
        res[ch + '_e2e_max'] = max(e2e, default=None)
        res[ch + '_latency_bad'] = sum(1 for e in e2e if e > e2e_bound)

    # ---- G6 proxy ----
    for name, key in (('wall', 'g6w'), ('floor', 'g6f')):
        errs = [s[key] for s in steps if s[key] is not None]
        res[name + '_track_max'] = max(errs, default=0.0)
        res[name + '_track_mean'] = sum(errs) / len(errs) if errs else 0.0
        res[name + '_track_miss'] = sum(1 for e in errs if e > p['track_err'])

    # ---- contract W: wind ----
    def largest(key):
        return max((s[key] for s in steps if s[key] is not None), default=None)
    res['wind_rated'] = all(wind_rated(p))
    res['lean_max'] = largest('lean')
    res['lean_bad'] = sum(1 for s in steps if s['lean'] is not None and s['lean'] > p['wind_lean_max'] + 0.01)
    res['wind_known'] = res['wind_rated'] and res['lean_bad'] == 0
    for ch, key in (('wall', 'w'), ('floor', 'f')):
        res[ch + '_over_max'], res[ch + '_short_max'] = largest('ov' + key), largest('sh' + key)
        res[ch + '_move_windows'] = sum(1 for s in steps if s['ov' + key] is not None)
        res[ch + '_move_bad'] = sum(1 for s in steps if s['ov' + key] is not None and s['g6w' + key] == 'bad')
        res[ch + '_pos_max'] = largest('gp' + key)
        res[ch + '_pos_bad'] = sum(1 for s in steps if s['gp' + key] is not None and s['gp' + key] > p['wind_pos_err'] + TOL)

    # ---- the landing: outside the contracts, but the wall is still there ----
    landing = [num(r, 'wall_margin') for r in flight if r['mode'] in LANDING_MODES and flag(r, 'wall_valid')
               and (num(r, 'floor_margin') or 0.0) > 0.06]
    res['landing_wall_min'] = min(landing, default=None)

    # ---- wiring: is the setpoint what the mode says? ----
    wiring = held = 0
    prev_bits = 0
    for r in flight:
        vx, vy, vz = num(r, 'vx_out'), num(r, 'vy_out'), num(r, 'vz_out')
        bits = int(num(r, 'mon_wall_bits') or 0) | int(num(r, 'mon_floor_bits') or 0)
        newly_latched, prev_bits = bits & ~prev_bits, bits
        if flag(r, 'motors_off') or vx is None:
            continue
        if newly_latched & MONBIT_HOLD and max(abs(vx), abs(vy), abs(vz)) <= TOL:
            held += 1                        # the response: this step's output was not sent
            continue
        if r['mode'] == 'GOVERNED':
            ok = (abs(vx - p['cruise_speed']) <= TOL and abs(vy - num(r, 'wall_cmd')) <= TOL
                  and abs(vz + num(r, 'floor_cmd')) <= TOL)
        elif r['mode'] == 'TAKEOFF':
            ok = abs(vx) <= TOL and abs(vy) <= TOL and abs(vz - p['takeoff_rate']) <= TOL
        elif r['mode'] in LANDING_MODES:
            # Sideways: away from the wall or zero, never toward it.
            ok = (abs(vx) <= TOL and -p['wall_max_retreat'] - TOL <= vy <= TOL and abs(vz + p['land_rate']) <= TOL)
        elif r['mode'] == 'RETREAT':
            ok = abs(vx - p['cruise_speed']) <= TOL and vy <= TOL and vz >= -TOL    # never toward a surface
        elif r['mode'] == 'HOVER':
            ok = abs(vx) <= TOL and vy <= TOL and vz >= -TOL
        else:
            ok = True
        if not ok:
            wiring += 1
    res['wiring_bad'] = wiring
    res['held'] = held

    # ---- data age ----
    for ch in ('wall', 'floor'):
        ages = [num(r, ch + '_age_ms') for r in gov if num(r, ch + '_age_ms') is not None]
        res[ch + '_age_max'] = max(ages, default=None)
        res[ch + '_age_mean'] = sum(ages) / len(ages) if ages else None

    # ---- verdict, as onboard (and as the simulation prints it) ----
    recomputed_bad = sum(res[ch + k] for ch in ('wall', 'floor')
                         for k in ('_clearance_bad', '_cap_bad', '_rate_bad', '_full_bad'))
    recomputed_platform_bad = sum(res[ch + k] for ch in ('wall', 'floor') for k in ('_accuracy_bad', '_latency_bad'))
    onboard_bad = res['wall_onboard_bits'] | res['floor_onboard_bits']
    res['guarantees_ok'] = recomputed_bad == 0 and recomputed_platform_bad == 0 and onboard_bad == 0
    # A single accuracy outlier: the 5 % assumption (EA1/EA2) failed for one reading.
    assumptions_ok = (res['a9_ok'] and not res['a6_violated'] and res['inc_wall'] == 0 and res['inc_floor'] == 0
                      and res['wall_outliers'] == 0 and res['floor_outliers'] == 0)
    # Contract W counts from the firmware that monitors it.
    if p.get('wind_monitors', True):
        assumptions_ok = (assumptions_ok and res['wind_known'] and res['wall_move_bad'] == 0
                          and res['floor_move_bad'] == 0)
    if not res['guarantees_ok']:
        res['verdict'] = 'FAIL'
    elif not assumptions_ok:
        res['verdict'] = 'ASSUMPTION VIOLATED'
    elif not res['reached_done']:
        res['verdict'] = 'INCOMPLETE'
    else:
        res['verdict'] = 'PASS'
    # The two views of the same flight must agree. (A version 2 log predates the
    # platform's monitors: nothing onboard to compare the rebuilt accuracy with.)
    res['monitor_disagrees'] = (recomputed_bad == 0) != (onboard_bad & MONBIT_CORE == 0)
    res['accuracy_disagrees'] = p.get('platform_monitors', True) and any(
        (res[ch + '_accuracy_bad'] > 0) != bool(res[ch + '_onboard_bits'] & MONBIT_ACCURACY) for ch in ('wall', 'floor'))
    return res


def fmt(v, spec='%.3f', none='-'):
    return none if v is None else spec % v


def report(res, p, session, params_from_log):
    if not res.get('steps'):
        print('No flight in this log: the core never took control (mode column empty).')
        return 2
    if session:
        print('Session: %s image, ended %s: %s' % ('FLIGHT' if session.get('flight_build') else 'BENCH (hand-carried)',
                                                  session.get('final_state'), session.get('final_reason')))
        if session.get('overwritten'):
            print('  NOTE: %d records were overwritten; the start of the session is missing' % session['overwritten'])
    if not params_from_log:
        print('WARNING: no <log>.json with the flight\'s parameters; using the core defaults. If insp.* params '
              'were changed for this flight the checks below are against the wrong numbers.')
    print('Steps: %d with the core in control, %d judged by the contract monitors (started in GOVERNED/RETREAT)'
          % (res['steps'], res['contract_steps']))
    print('Modes: ' + ' -> '.join('%s %.1fs' % (m, b - a + p['t']) for m, a, b in res['timeline']))
    if res['period_bad']:
        print('  NOTE: %d steps were not %.0f ms apart (longest %.0f ms): the step counters in the contracts '
              'assume a fixed period' % (res['period_bad'], p['t'] * 1000, res['period_max'] * 1000))

    print('\nAssumptions')
    if res['a9_checked']:
        print('  A9 initial clearance : %s (wall %s m, needs %.2f; floor %s m, needs %.2f)'
              % ('ok' if res['a9_ok'] else 'FAILED', fmt(res.get('a9_wall'), '%.2f'), a9_threshold(p, 'wall'),
                 fmt(res.get('a9_floor'), '%.2f'), a9_threshold(p, 'floor')))
    else:
        print('  A9 initial clearance : not checked (takeoff did not finish)')
    print('  A1/A2 readings       : %d inconclusive steps on the wall, %d on the floor%s'
          % (res['inc_wall'], res['inc_floor'],
             '' if res['inc_wall'] + res['inc_floor'] == 0 else '  <- run excluded'))
    print('  A6 battery, flow     : %s (lowest %s V, limit %.2f; lowest squal %s, limit %.0f)'
          % ('VIOLATED' if res['a6_violated'] else 'ok', fmt(res['vbat_min'], '%.2f'), p['v_min'],
             fmt(res['squal_min'], '%.0f'), p['q_min']))
    print('  AW wind              : %s (declared along %.1f, cross %.1f, vertical %.1f m/s; rated %.1f horizontal, '
          '%.1f cross, %.1f vertical)'
          % ('ok' if res['wind_known'] else 'NOT MET', p['wind_along'], p['wind_cross'], p['wind_vert'],
             p['wind_rated_horiz'], p['wind_rated_cross'], p['wind_rated_vert']))
    print('                         largest lean over 1 s %s deg, limit %.1f%s'
          % (fmt(res['lean_max'], '%.1f'), p['wind_lean_max'],
             '' if res['lean_bad'] == 0 else '  <- more wind than declared?'))
    print('                         (the drone cannot sense wind: declare what you measured, --wind or INSP_WIND_*)')
    outliers = res['wall_outliers'] + res['floor_outliers']
    print('  EA1 %2.0f %% accuracy    : %s' % (100 * p['acc_rel_err'], 'no reading contradicted it' if not outliers else
          '%d reading(s) could not be within %.0f %% of the truth (wall %d, floor %d)  <- run excluded'
          % (outliers, 100 * p['acc_rel_err'], res['wall_outliers'], res['floor_outliers'])))
    print('                         (the requirement itself needs the truth: insp_sensor_accuracy.py)')

    print('\nGuarantees, on sensed data')
    for ch in ('wall', 'floor'):
        bad = res[ch + '_clearance_bad']
        print('  G9 %-5s clearance   : smallest margin %s m (d_min %.2f, standoff %.2f) %s'
              % (ch, fmt(res[ch + '_min']), p[ch + '_d_min'], p[ch + '_d_min'] + p[ch + '_buffer'],
                 'ok' if bad == 0 else '<- VIOLATED on %d steps' % bad))
    for ch in ('wall', 'floor'):
        bad = res[ch + '_cap_bad'] + res[ch + '_rate_bad'] + res[ch + '_full_bad']
        latched = dl.monitor_names(res[ch + '_onboard_bits'] & MONBIT_CORE)     # the platform's: below
        print('  G5 %-5s governor    : recomputed %s; onboard monitor %s'
              % (ch, 'ok' if bad == 0 else 'VIOLATED (cap %d, rate %d, full %d steps)'
                 % (res[ch + '_cap_bad'], res[ch + '_rate_bad'], res[ch + '_full_bad']),
                 'ok' if not latched else 'latched ' + latched))
    if res['monitor_disagrees']:
        print('  NOTE: the recomputation and the onboard monitors disagree. Look at the steps around the '
              'first violation; the log\'s 1 mm resolution can explain a single boundary step, not more.')
    for ch, g in (('wall', 'G1c'), ('floor', 'G2c')):
        bad = res[ch + '_accuracy_bad']
        latched = res[ch + '_onboard_bits'] & MONBIT_ACCURACY
        onboard = ('latched' if latched else 'ok') if p.get('platform_monitors', True) else 'not in this firmware'
        print('  %s %-5s accuracy   : recomputed %s; onboard monitor %s'
              % (g, ch, 'ok' if bad == 0 else 'VIOLATED on %d step(s): most of the median window are outliers'
                 % bad, onboard))
    if res['accuracy_disagrees']:
        print('  NOTE: the rebuilt accuracy check and the onboard monitor disagree. The log\'s 1 mm and 0.01 deg '
              'resolution can explain a reading right at the bound, not more.')
    lat_latched = (res['wall_onboard_bits'] | res['floor_onboard_bits']) & MONBIT_LATENCY
    print('  GL latency           : onboard %s; new readings were wall %s ms, floor %s ms old at the step '
          '(GL2 <= %.0f ms, plus the decision time)%s'
          % ('LATCHED' if lat_latched else 'ok' if p.get('platform_monitors', True) else 'not in this firmware',
             fmt(res['wall_e2e_max'], '%.0f'), fmt(res['floor_e2e_max'], '%.0f'), p['lat_e2e_max'] * 1000,
             '' if res['wall_latency_bad'] + res['floor_latency_bad'] == 0 else '  <- VIOLATED'))
    print('                         (GL1 acquisition -> decision <= %.0f ms is measured onboard only: insp.latMax)'
          % (p['lat_pipe_max'] * 1000))
    print('  G6 tracking proxy    : sideways max %.2f m/s (mean %.2f), vertical max %.2f m/s (mean %.2f); '
          'over %.2f m/s on %d / %d steps'
          % (res['wall_track_max'], res['wall_track_mean'], res['floor_track_max'], res['floor_track_mean'],
             p['track_err'], res['wall_track_miss'], res['floor_track_miss']))
    print('                         (counted only, as in the simulation; use it to fit track_err)')

    for ch in ('wall', 'floor'):
        print('  G6w %-5s movement    : over 1 s at most %s m/s closer than commanded (<= %.2f), %s m/s short (<= %.2f)%s'
              % (ch, fmt(res[ch + '_over_max'], '%.2f'), p['wind_track_over'], fmt(res[ch + '_short_max'], '%.2f'),
                 p['wind_track_short'], '' if res[ch + '_move_bad'] == 0 else
                 '  <- NOT MET in %d of %d windows' % (res[ch + '_move_bad'], res[ch + '_move_windows'])))
    print('  GP position estimate : off the rangers by at most %s m sideways, %s m in height (<= %.2f, reported only)%s'
          % (fmt(res['wall_pos_max'], '%.2f'), fmt(res['floor_pos_max'], '%.2f'), p['wind_pos_err'],
             '' if res['wall_pos_bad'] + res['floor_pos_bad'] == 0 else '  <- NOT MET'))
    if not p.get('wind_monitors', True):
        print('                         (this firmware did not monitor the wind contract: not part of the verdict)')
    clear = res['wall_clearance_bad'] + res['floor_clearance_bad'] == 0
    if res['contract_steps']:
        print('  Containment          : %s, %s the known wind conditions%s'
              % ('kept' if clear else 'BROKEN', 'inside' if res['wind_known'] else 'OUTSIDE',
                 '' if res['wind_known'] else ' (nothing is claimed there: this flight is a test of it)'))

    print('\nPlatform')
    if res['landing_wall_min'] is not None:
        print('  landing              : closest to the wall %.2f m (the landing is outside the contracts)'
              % res['landing_wall_min'])
    held = ' (%d held by a contract response)' % res['held'] if res['held'] else ''
    print('  setpoint wiring      : %s' % ('ok: every setpoint matches its mode' + held if res['wiring_bad'] == 0 else
                                           '%d steps where the setpoint is not what the mode asks for (held or '
                                           'limited output?)' % res['wiring_bad']))
    print('  data age at the step : wall mean %s ms, max %s ms; floor mean %s ms, max %s ms (stale beyond %.0f ms)'
          % (fmt(res['wall_age_mean'], '%.0f'), fmt(res['wall_age_max'], '%.0f'),
             fmt(res['floor_age_mean'], '%.0f'), fmt(res['floor_age_max'], '%.0f'), 2 * p['t'] * 1000))
    print('  RETREAT entered %d time(s), HOVER %d time(s)' % (res['retreats'], res['hovers']))

    print('\nVerdict on sensed data: %s' % res['verdict'])
    print('Plots of this flight: python3 insp_plot_flight.py <the csv>')
    print('Not checked (needs an external measurement of the true distances): sensor accuracy against the truth '
          'G1/G2 (EA1: insp_sensor_accuracy.py), clearance on the true distance, true tracking error.')
    return 0 if res['guarantees_ok'] else 1


def load(csv_path, params_path):
    with open(csv_path, newline='') as f:
        rows = list(csv.DictReader(f))
    session = None
    candidate = params_path or os.path.splitext(csv_path)[0] + '.json'
    if os.path.exists(candidate):
        with open(candidate) as f:
            session = json.load(f)
    elif params_path:
        raise OSError('no such file: %s' % params_path)
    return rows, session


def declare_wind(p, text):
    """--wind: the wind measured at the flight, if it was not declared before it."""
    if text is None:
        return
    values = [float(v) for v in text.split(',')]
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError('--wind needs three numbers: along,cross,vertical')
    p['wind_along'], p['wind_cross'], p['wind_vert'] = values
    p['wind_monitors'] = True           # judge the flight by it, whatever its firmware did


def selftest(sample_dir):
    """Decode the log images written by the C tests (model flights flown by
    the real core) and check that this tool reaches the same conclusions."""
    def run(name):
        with open(os.path.join(sample_dir, name), 'rb') as f:
            h, rows = dl.decode_image(f.read())
        # Through the CSV text form, as a real log goes.
        rows = [{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows]
        p = contract_params(h['params'])
        return analyse(rows, p), p

    res, p = run('sample_flight_pass.raw')
    assert res['verdict'] == 'PASS', res['verdict']
    assert res['modes'] == ['TAKEOFF', 'GOVERNED', 'DONE', 'LAND'], res['modes']
    assert res['a9_ok'] and not res['a6_violated'] and res['inc_wall'] == 0 and res['inc_floor'] == 0
    assert res['wiring_bad'] == 0 and not res['monitor_disagrees'] and res['period_bad'] == 0
    assert 0.45 < res['wall_min'] < 0.52 and 0.45 < res['floor_min'] < 0.52, (res['wall_min'], res['floor_min'])
    assert abs(p['cruise_speed'] - 0.3) < 1e-6 and abs(p['end_x'] - 2.0) < 1e-6, p
    assert 25 <= res['wall_age_max'] <= 35 and res['floor_age_max'] <= 20, (res['wall_age_max'], res['floor_age_max'])
    assert abs(p['a9_wall'] - 0.5) < 1e-6 and abs(p['acc_rel_err'] - 0.10) < 1e-6 and abs(p['lat_e2e_max'] - 0.15) < 1e-6
    assert res['wall_outliers'] == res['floor_outliers'] == 0 and not res['accuracy_disagrees']
    assert res['wall_e2e_max'] == 30 and res['floor_e2e_max'] == 15 and res['held'] == 0

    res, p = run('sample_flight_clearance.raw')
    assert res['verdict'] == 'FAIL', res['verdict']
    assert res['wall_clearance_bad'] >= 1 and res['wall_min'] <= p['wall_d_min']
    assert res['wall_onboard_bits'] == 0x20 and res['floor_onboard_bits'] == 0     # clearance only
    assert res['wall_cap_bad'] == 0 and res['wall_rate_bad'] == 0 and res['wall_full_bad'] == 0
    assert not res['monitor_disagrees'] and res['retreats'] == 1 and res['wiring_bad'] == 0

    res, p = run('sample_flight_lost.raw')
    assert res['verdict'] == 'ASSUMPTION VIOLATED', res['verdict']
    assert res['inc_wall'] == 4 and res['hovers'] == 1 and res['guarantees_ok']
    assert res['modes'] == ['TAKEOFF', 'GOVERNED', 'HOVER', 'LAND'], res['modes']
    assert res['wiring_bad'] == 0

    # Wall sensor wrong from 8 s on: accuracy latched onboard, and rebuilt here.
    res, p = run('sample_flight_accuracy.raw')
    assert res['verdict'] == 'FAIL', res['verdict']
    assert res['wall_onboard_bits'] == MONBIT_ACCURACY and res['floor_onboard_bits'] == 0
    assert res['wall_accuracy_bad'] >= 1 and res['wall_outliers'] == 2 and res['floor_outliers'] == 0, res
    assert not res['monitor_disagrees'] and not res['accuracy_disagrees']
    assert res['wiring_bad'] == 0 and res['held'] == 1 and res['modes'][-1] == 'LAND'

    # One decision 80 ms after its snapshot: latency latched on both channels.
    # The data ages in the log stay small: it is GL1 that broke.
    res, p = run('sample_flight_latency.raw')
    assert res['verdict'] == 'FAIL', res['verdict']
    assert res['wall_onboard_bits'] == MONBIT_LATENCY and res['floor_onboard_bits'] == MONBIT_LATENCY
    assert res['wall_latency_bad'] == 0 and res['wall_outliers'] == 0 and not res['monitor_disagrees']
    assert res['wiring_bad'] == 0 and res['held'] == 1

    # Contract W: still air holds; a push toward the wall breaks the movement
    # guarantee, a declared wind above the rating the assumption.
    res, p = run('sample_flight_pass.raw')
    assert res['wind_known'] and res['wall_move_bad'] == res['floor_move_bad'] == 0, res
    assert res['wall_move_windows'] >= 5 and res['wall_pos_bad'] == 0 and res['landing_wall_min'] > 0.45
    res, p = run('sample_flight_wind.raw')
    assert res['verdict'] == 'ASSUMPTION VIOLATED' and res['guarantees_ok'], res['verdict']
    assert abs(p['wind_cross'] - 2.0) < 1e-6 and not res['wind_rated'] and not res['wind_known']
    assert res['wall_move_bad'] >= 1 and res['floor_move_bad'] == 0 and res['wall_over_max'] > 0.15
    assert res['wiring_bad'] == 0

    def older(image, version, param_count):
        """@image as a log of an earlier @version wrote it: its first
        @param_count parameters, and records without the thrust (version 5)."""
        prefix = dl.HEADER_SIZE + 4 * param_count if param_count else dl.PREFIX_SIZE
        out = bytearray(image[:prefix])
        for k in range((len(image) - dl.PREFIX_SIZE) // dl.RECORD_SIZE):
            at = dl.PREFIX_SIZE + k * dl.RECORD_SIZE
            out += image[at:at + dl.RECORD_SIZE_V4]
        out[4], out[5], out[6] = version, prefix, dl.RECORD_SIZE_V4  # version, headerSize, recordSize
        return bytes(out)

    # This version: the thrust is logged. The model hovers on 0.0797 N a motor.
    with open(os.path.join(sample_dir, 'sample_flight_pass.raw'), 'rb') as f:
        v5 = f.read()
    h, rows = dl.decode_image(v5)
    flying = [r for r in rows if r['mode']]
    assert h['version'] == 5 and flying and all(r['motors_saturated'] == 0 for r in flying)
    assert all(abs(r['thrust_cmd_n'] - 0.3188) < 1e-3 and abs(r['thrust_est_n'] - 0.3188) < 3e-3
               for r in flying), flying[0]
    # A version 4 log: 60-byte records, the same columns but no thrust.
    h, rows = dl.decode_image(older(v5, 4, None))
    assert h['version'] == 4 and len(rows) > 100 and all(r['thrust_cmd'] == r['m1_pwm'] == '' for r in rows)

    # A version 2 log (before the A9 change): same records, 28 parameters, and
    # A9 judged against the threshold that firmware used, the wall's D_FREE.
    h, rows = dl.decode_image(older(v5, 2, dl.PARAM_COUNT_V2))
    assert h['version'] == 2 and 'a9_wall' not in h['params'] and len(rows) > 100
    p = contract_params(h['params'])
    assert abs(a9_threshold(p, 'wall') - 0.85) < 1e-6 and not p['platform_monitors']
    res = analyse([{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows], p)
    assert res['verdict'] == 'PASS' and not res['accuracy_disagrees'], res['verdict']

    # A version 3 log (before contract W): 34 parameters, wind not in the verdict.
    with open(os.path.join(sample_dir, 'sample_flight_wind.raw'), 'rb') as f:
        h, rows = dl.decode_image(older(f.read(), 3, dl.PARAM_COUNT_V3))
    p = contract_params(h['params'])
    assert h['version'] == 3 and 'a9_wall' in h['params'] and p['platform_monitors'] and not p['wind_monitors']
    assert analyse([{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows], p)['verdict'] == 'PASS'

    # A log with no flight in it.
    assert analyse([{'mode': '', 't_s': '0.0'}], dict(DEFAULT_PARAMS)).get('steps') == 0
    assert dl.MODE_NAMES[:2] == ['TAKEOFF', 'GOVERNED'] and len(dl.MODE_NAMES) == 7, dl.MODE_NAMES
    print('selftest OK')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', help='flight log CSV from ahover_download_log.py')
    parser.add_argument('--params', help='session JSON written next to the CSV (default: <csv name>.json)')
    parser.add_argument('--wind', metavar='ALONG,CROSS,VERT', help='the wind measured at this flight, m/s (cross: + '
                        'toward the wall); replaces the one declared before it')
    parser.add_argument('--selftest', action='store_true', help='check this tool against the C tests\' sample logs')
    parser.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.selftest:
        return selftest(args.sample_dir)
    if not args.csv:
        parser.error('give a flight log CSV, or --selftest')

    rows, session = load(args.csv, args.params)
    p = contract_params(session.get('params') if session else None)
    declare_wind(p, args.wind)
    res = analyse(rows, p)
    return report(res, p, session, bool(session and session.get('params')))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(2)
