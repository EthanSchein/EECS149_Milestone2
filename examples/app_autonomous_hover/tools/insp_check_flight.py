#!/usr/bin/env python3
"""Offline check of a real InspectionDrone flight against its contracts.

    python3 ahover_download_log.py --csv flight1.csv      # writes flight1.csv + flight1.json
    python3 insp_check_flight.py flight1.csv

The counterpart of the simulation's check_trace_reallife.py. The simulation
has ground truth (the simulator's true positions); a flight log does not. So
this tool checks what the log can show, and says what it cannot:

  checked here, from the onboard log
    A9      initial clearance at the start of governed flight
    A1/A2   steps under contract whose margin was invalid (inconclusive)
    A6      battery and flow quality
    G5      governor: cap, max rate, full rate when far. Recomputed here from
            the logged margins and commands, independently of the onboard
            monitor, and compared with what the monitor latched
    G9      clearance > d_min ON SENSED MARGINS
    G6      tracking proxy: velocity estimate against the setpoint sent
    wiring  that the setpoint sent is what the mode says it should be

  NOT checkable without an external measurement (motion capture, Lighthouse,
  or a tape measure and a camera)
    G1/G2   sensor accuracy: sensed margin against the true distance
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
}


def num(row, key):
    v = row.get(key, '')
    return None if v in ('', None) else float(v)


def flag(row, key):
    return str(row.get(key, '')) == '1'


def d_free(p, ch):
    return p[ch + '_d_min'] + p[ch + '_buffer'] + p[ch + '_max_rate'] / p['alpha'] + p[ch + '_eps']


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
        steps.append(st)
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

    # ---- G6 proxy ----
    for name, key in (('wall', 'g6w'), ('floor', 'g6f')):
        errs = [s[key] for s in steps if s[key] is not None]
        res[name + '_track_max'] = max(errs, default=0.0)
        res[name + '_track_mean'] = sum(errs) / len(errs) if errs else 0.0
        res[name + '_track_miss'] = sum(1 for e in errs if e > p['track_err'])

    # ---- wiring: is the setpoint what the mode says? ----
    wiring = 0
    for r in flight:
        vx, vy, vz = num(r, 'vx_out'), num(r, 'vy_out'), num(r, 'vz_out')
        if flag(r, 'motors_off') or vx is None:
            continue
        if r['mode'] == 'GOVERNED':
            ok = (abs(vx - p['cruise_speed']) <= TOL and abs(vy - num(r, 'wall_cmd')) <= TOL
                  and abs(vz + num(r, 'floor_cmd')) <= TOL)
        elif r['mode'] == 'TAKEOFF':
            ok = abs(vx) <= TOL and abs(vy) <= TOL and abs(vz - p['takeoff_rate']) <= TOL
        elif r['mode'] in LANDING_MODES:
            ok = abs(vx) <= TOL and abs(vy) <= TOL and abs(vz + p['land_rate']) <= TOL
        elif r['mode'] == 'RETREAT':
            ok = abs(vx - p['cruise_speed']) <= TOL and vy <= TOL and vz >= -TOL    # never toward a surface
        elif r['mode'] == 'HOVER':
            ok = abs(vx) <= TOL and vy <= TOL and vz >= -TOL
        else:
            ok = True
        if not ok:
            wiring += 1
    res['wiring_bad'] = wiring

    # ---- data age ----
    for ch in ('wall', 'floor'):
        ages = [num(r, ch + '_age_ms') for r in gov if num(r, ch + '_age_ms') is not None]
        res[ch + '_age_max'] = max(ages, default=None)
        res[ch + '_age_mean'] = sum(ages) / len(ages) if ages else None

    # ---- verdict, as onboard (and as the simulation prints it) ----
    recomputed_bad = sum(res[ch + k] for ch in ('wall', 'floor')
                         for k in ('_clearance_bad', '_cap_bad', '_rate_bad', '_full_bad'))
    onboard_bad = res['wall_onboard_bits'] | res['floor_onboard_bits']
    res['guarantees_ok'] = recomputed_bad == 0 and onboard_bad == 0
    assumptions_ok = res['a9_ok'] and not res['a6_violated'] and res['inc_wall'] == 0 and res['inc_floor'] == 0
    if not res['guarantees_ok']:
        res['verdict'] = 'FAIL'
    elif not assumptions_ok:
        res['verdict'] = 'ASSUMPTION VIOLATED'
    elif not res['reached_done']:
        res['verdict'] = 'INCOMPLETE'
    else:
        res['verdict'] = 'PASS'
    # The two views of the same flight must agree.
    res['monitor_disagrees'] = (recomputed_bad == 0) != (onboard_bad == 0)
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
              % ('ok' if res['a9_ok'] else 'FAILED', fmt(res.get('a9_wall'), '%.2f'), d_free(p, 'wall'),
                 fmt(res.get('a9_floor'), '%.2f'), d_free(p, 'floor')))
    else:
        print('  A9 initial clearance : not checked (takeoff did not finish)')
    print('  A1/A2 readings       : %d inconclusive steps on the wall, %d on the floor%s'
          % (res['inc_wall'], res['inc_floor'],
             '' if res['inc_wall'] + res['inc_floor'] == 0 else '  <- run excluded'))
    print('  A6 battery, flow     : %s (lowest %s V, limit %.2f; lowest squal %s, limit %.0f)'
          % ('VIOLATED' if res['a6_violated'] else 'ok', fmt(res['vbat_min'], '%.2f'), p['v_min'],
             fmt(res['squal_min'], '%.0f'), p['q_min']))
    print('  wind                 : not sensed. Note the fan setting with the flight.')

    print('\nGuarantees, on sensed data')
    for ch in ('wall', 'floor'):
        bad = res[ch + '_clearance_bad']
        print('  G9 %-5s clearance   : smallest margin %s m (d_min %.2f, standoff %.2f) %s'
              % (ch, fmt(res[ch + '_min']), p[ch + '_d_min'], p[ch + '_d_min'] + p[ch + '_buffer'],
                 'ok' if bad == 0 else '<- VIOLATED on %d steps' % bad))
    for ch in ('wall', 'floor'):
        bad = res[ch + '_cap_bad'] + res[ch + '_rate_bad'] + res[ch + '_full_bad']
        latched = dl.monitor_names(res[ch + '_onboard_bits'])
        print('  G5 %-5s governor    : recomputed %s; onboard monitor %s'
              % (ch, 'ok' if bad == 0 else 'VIOLATED (cap %d, rate %d, full %d steps)'
                 % (res[ch + '_cap_bad'], res[ch + '_rate_bad'], res[ch + '_full_bad']),
                 'ok' if not latched else 'latched ' + latched))
    if res['monitor_disagrees']:
        print('  NOTE: the recomputation and the onboard monitors disagree. Look at the steps around the '
              'first violation; the log\'s 1 mm resolution can explain a single boundary step, not more.')
    print('  G6 tracking proxy    : sideways max %.2f m/s (mean %.2f), vertical max %.2f m/s (mean %.2f); '
          'over %.2f m/s on %d / %d steps'
          % (res['wall_track_max'], res['wall_track_mean'], res['floor_track_max'], res['floor_track_mean'],
             p['track_err'], res['wall_track_miss'], res['floor_track_miss']))
    print('                         (counted only, as in the simulation; use it to fit track_err)')

    print('\nPlatform')
    print('  setpoint wiring      : %s' % ('ok: every setpoint matches its mode' if res['wiring_bad'] == 0 else
                                           '%d steps where the setpoint is not what the mode asks for (held or '
                                           'limited output?)' % res['wiring_bad']))
    print('  data age at the step : wall mean %s ms, max %s ms; floor mean %s ms, max %s ms (stale beyond %.0f ms)'
          % (fmt(res['wall_age_mean'], '%.0f'), fmt(res['wall_age_max'], '%.0f'),
             fmt(res['floor_age_mean'], '%.0f'), fmt(res['floor_age_max'], '%.0f'), 2 * p['t'] * 1000))
    print('  RETREAT entered %d time(s), HOVER %d time(s)' % (res['retreats'], res['hovers']))

    print('\nVerdict on sensed data: %s' % res['verdict'])
    print('Plots of this flight: python3 insp_plot_flight.py <the csv>')
    print('Not checked (needs an external measurement of the true distances): sensor accuracy G1/G2, '
          'clearance on the true distance, true tracking error.')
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


def selftest(sample_dir):
    """Decode the log images written by the C tests (model flights flown by
    the real core) and check that this tool reaches the same conclusions."""
    def run(name):
        with open(os.path.join(sample_dir, name), 'rb') as f:
            h, rows = dl.decode_image(f.read())
        # Through the CSV text form, as a real log goes.
        rows = [{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows]
        p = dict(DEFAULT_PARAMS)
        p.update(h['params'])
        return analyse(rows, p), p

    res, p = run('sample_flight_pass.raw')
    assert res['verdict'] == 'PASS', res['verdict']
    assert res['modes'] == ['TAKEOFF', 'GOVERNED', 'DONE', 'LAND'], res['modes']
    assert res['a9_ok'] and not res['a6_violated'] and res['inc_wall'] == 0 and res['inc_floor'] == 0
    assert res['wiring_bad'] == 0 and not res['monitor_disagrees'] and res['period_bad'] == 0
    assert 0.45 < res['wall_min'] < 0.52 and 0.45 < res['floor_min'] < 0.52, (res['wall_min'], res['floor_min'])
    assert abs(p['cruise_speed'] - 0.3) < 1e-6 and abs(p['end_x'] - 2.0) < 1e-6, p
    assert 25 <= res['wall_age_max'] <= 35 and res['floor_age_max'] <= 20, (res['wall_age_max'], res['floor_age_max'])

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

    # A log with no flight in it.
    assert analyse([{'mode': '', 't_s': '0.0'}], dict(DEFAULT_PARAMS)).get('steps') == 0
    assert dl.MODE_NAMES[:2] == ['TAKEOFF', 'GOVERNED'] and len(dl.MODE_NAMES) == 7, dl.MODE_NAMES
    print('selftest OK')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', help='flight log CSV from ahover_download_log.py')
    parser.add_argument('--params', help='session JSON written next to the CSV (default: <csv name>.json)')
    parser.add_argument('--selftest', action='store_true', help='check this tool against the C tests\' sample logs')
    parser.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.selftest:
        return selftest(args.sample_dir)
    if not args.csv:
        parser.error('give a flight log CSV, or --selftest')

    rows, session = load(args.csv, args.params)
    p = dict(DEFAULT_PARAMS)
    if session and session.get('params'):
        p.update(session['params'])
    res = analyse(rows, p)
    return report(res, p, session, bool(session and session.get('params')))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(2)
