#!/usr/bin/env python3
"""Experimental validation of the sensor accuracy assumption EA1 (contracts 1/2):

    every valid range reading r of a surface at true distance d has
    |r - d| <= rho * d   (rho = AHOVER_ACC_REL_ERR, 10 % since the 2026-12-14 bench points)

The drone cannot check this in flight: it needs the true distance. Its
onboard monitor (G1c/G2c) only catches readings that contradict each other; a
sensor that is consistently 10 % long passes it. So record readings at
distances measured with a tape, and compare here:

    # Stage 1 (bench, README / HARDWARE_VALIDATION.md): one recording per distance
    python3 ahover_usb.py watch --seconds 15 --csv flights/s1_wall_050.csv     # wall at 0.50 m by tape
    python3 insp_sensor_accuracy.py wall flights/s1_wall_030.csv=0.30 flights/s1_wall_050.csv=0.50 ...
    python3 insp_sensor_accuracy.py floor flights/s1_floor_050.csv=0.50 ...

    # Stage 5 (in flight): the hold, with the true distance taped or filmed
    python3 insp_sensor_accuracy.py wall flights/s5a.csv=0.52 --from 6 --to 9

Reads `ahover_usb.py watch` CSVs (range.left, range.zrange) and flight log
CSVs (left_raw_mm, down_raw_mm). The reading is the raw one, along the beam:
measure from the sensor's face, with the drone level and parallel to the wall.

For each recording: the valid readings, their mean, and the worst relative
error. PASS when every valid reading is within the bound. Exit code 0 all
PASS, 1 any FAIL, 2 no valid reading.

    python3 insp_sensor_accuracy.py --selftest
"""

import argparse
import contextlib
import csv
import io
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

# Which column holds a channel's raw reading (mm), per CSV kind.
COLUMNS = {'wall': ('range.left', 'left_raw_mm', 'left_mm'), 'floor': ('range.zrange', 'down_raw_mm', 'down_mm'),
           'right': ('range.right', 'right_mm'),  # right, front, back: bench checks only, not used by the contracts
           'front': ('range.front', 'front_mm'), 'back': ('range.back', 'back_mm')}
RANGE_MAX_VALID_MM = 4000               # AHOVER_RANGE_MAX_VALID_MM: above it, "no target"
TRUSTED_M = {'wall': 1.9, 'floor': 2.5, 'right': 1.9, 'front': 1.9, 'back': 1.9}  # the core's r_max_used: longer readings are never used
DEFAULT_REL_ERR = 0.05


def bound_from_config():
    """AHOVER_ACC_REL_ERR from ../src/ahover_config.h (single source of truth)."""
    path = os.path.join(HERE, '..', 'src', 'ahover_config.h')
    try:
        with open(path, encoding='utf-8') as f:
            m = re.search(r'#define\s+AHOVER_ACC_REL_ERR\s+([0-9.]+)f?', f.read())
        return float(m.group(1)) if m else DEFAULT_REL_ERR
    except OSError:
        return DEFAULT_REL_ERR


def readings(rows, channel, t_from=None, t_to=None):
    """(valid readings in m, readings without a target) of @channel in @rows."""
    if not rows:
        return [], 0
    column = next((c for c in COLUMNS[channel] if c in rows[0]), None)
    if column is None:
        raise ValueError('no %s column (%s) in this CSV' % (channel, ' or '.join(COLUMNS[channel])))
    valid, none = [], 0
    for r in rows:
        t = r.get('t_s', '')
        if t_from is not None and (t == '' or float(t) < t_from):
            continue
        if t_to is not None and (t == '' or float(t) > t_to):
            continue
        v = r.get(column, '')
        if v in ('', None):
            continue
        mm = float(v)
        if mm <= 0 or mm > RANGE_MAX_VALID_MM:
            none += 1
            continue
        valid.append(mm / 1000.0)
    return valid, none


def evaluate(values, truth, rel_err):
    """The statistics of one recording against the true distance."""
    if not values:
        return {'n': 0, 'pass': False}
    errs = [(v - truth) / truth for v in values]
    worst = max(errs, key=abs)
    return {
        'n': len(values),
        'mean': sum(values) / len(values),
        'mean_rel': sum(errs) / len(errs),
        'worst': truth * (1 + worst),
        'worst_rel': worst,
        'outside': sum(1 for e in errs if abs(e) > rel_err),
        'pass': all(abs(e) <= rel_err for e in errs),
    }


def report(channel, results, rel_err):
    """results: [(name, truth, stats, no_target)]. Returns the exit code."""
    print('EA1 %s: every valid reading within %.0f %% of the true distance' % (channel, 100 * rel_err))
    any_data = False
    for name, truth, st, none in results:
        if not st['n']:
            print('  %-28s truth %.3f m: no valid reading (%d without a target)  NO DATA' % (name, truth, none))
            continue
        any_data = True
        note = '' if truth <= TRUSTED_M[channel] else '  (beyond the %.1f m the core trusts)' % TRUSTED_M[channel]
        print('  %-28s truth %.3f m: %4d valid%s, mean %.3f m (%+.1f %%), worst %.3f m (%+.1f %%)  %s%s'
              % (name, truth, st['n'], ' (%d without a target)' % none if none else '', st['mean'],
                 100 * st['mean_rel'], st['worst'], 100 * st['worst_rel'],
                 'PASS' if st['pass'] else 'FAIL: %d outside' % st['outside'], note))
    if not any_data:
        return 2
    failed = [r for r in results if r[2]['n'] and not r[2]['pass']]
    if failed:
        print('Verdict: FAIL. On this surface the %s sensor does not meet the %.0f %% the contracts assume: their '
              'clearance argument does not apply. Do not fly here (README section 4).' % (channel, 100 * rel_err))
        return 1
    print('Verdict: PASS at %d distance(s). Write the worst error into the record sheet.' % len(results))
    return 0


def parse_point(text):
    """'file.csv=0.50' -> ('file.csv', 0.5)"""
    path, sep, truth = text.rpartition('=')
    if not sep or not path:
        raise ValueError('expected <csv>=<true distance in m>, got "%s"' % text)
    d = float(truth)
    if not d > 0:
        raise ValueError('the true distance must be positive, got "%s"' % truth)
    return path, d


def quiet(fn, *args):
    """fn(*args) with its printout captured: (result, text)."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        result = fn(*args)
    return result, out.getvalue()


def selftest(sample_dir):
    assert abs(bound_from_config() - 0.10) < 1e-9, bound_from_config()
    rel = 0.05  # the cases below are written for a 5 % bound
    # A watch recording: 4 % long at most, two "no target" readings, which do not count.
    rows = [{'t_s': '%.1f' % (0.1 * k), 'range.left': str(v), 'range.zrange': '503'}
            for k, v in enumerate([500, 510, 520, 32767, 495, 32766, 505])]
    vals, none = readings(rows, 'wall')
    assert len(vals) == 5 and none == 2
    st = evaluate(vals, 0.50, rel)
    assert st['pass'] and abs(st['worst_rel'] - 0.04) < 1e-9 and st['outside'] == 0
    code, text = quiet(report, 'wall', [('bench.csv', 0.50, st, none)], rel)
    assert code == 0 and '+4.0 %' in text and 'PASS' in text and '(2 without a target)' in text, text
    # 6 % long once: FAIL. Short readings count as well.
    st = evaluate([0.50, 0.53, 0.49], 0.50, rel)
    assert not st['pass'] and st['outside'] == 1
    assert evaluate([0.47], 0.50, rel)['outside'] == 1 and not evaluate([], 0.5, rel)['pass']
    code, text = quiet(report, 'wall', [('bad.csv', 0.50, st, 0)], rel)
    assert code == 1 and 'FAIL: 1 outside' in text and 'Do not fly here' in text, text
    assert quiet(report, 'floor', [('empty.csv', 0.50, evaluate([], 0.5, rel), 3)], rel)[0] == 2
    # Time window, as for the hold of a flight.
    vals, _ = readings(rows, 'wall', t_from=0.15, t_to=0.45)
    assert vals == [0.52, 0.495], vals
    vals, _ = readings(rows, 'floor')
    assert len(vals) == 7 and evaluate(vals, 0.50, rel)['pass']
    # A flight log CSV (its columns are left_raw_mm / down_raw_mm).
    sample = os.path.join(sample_dir, 'sample_flight_pass.raw')
    if os.path.exists(sample):
        sys.path.insert(0, HERE)
        import ahover_download_log as dl  # noqa: E402  (stdlib only)
        with open(sample, 'rb') as f:
            _h, flight = dl.decode_image(f.read())
        flight = [{k: str(v) for k, v in r.items()} for r in flight]
        # Holding the 0.5 m floor standoff; the model's ToF sits 15 mm above z = 0.485 m.
        vals, _ = readings(flight, 'floor', t_from=7.0, t_to=9.0)
        assert len(vals) == 21 and evaluate(vals, 0.500, rel)['pass'], vals
        assert not evaluate(vals, 0.45, rel)['pass']                 # a wrong tape reading is caught
    for bad in ('x.csv', '=0.5', 'x.csv=0', 'x.csv=-1'):
        try:
            parse_point(bad)
        except ValueError:
            continue
        raise AssertionError('accepted "%s"' % bad)
    assert parse_point('a=b.csv=0.85') == ('a=b.csv', 0.85)
    print('selftest OK')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('channel', nargs='?', choices=('wall', 'floor', 'right', 'front', 'back'),
                        help='wall = left Multi-ranger beam, floor = Flow deck ToF')
    parser.add_argument('points', nargs='*', metavar='CSV=TRUTH', help='a recording and its true distance in m')
    parser.add_argument('--from', dest='t_from', type=float, help='use readings from this time on (s, column t_s)')
    parser.add_argument('--to', dest='t_to', type=float, help='use readings up to this time (s)')
    parser.add_argument('--bound', type=float, help='relative error bound (default: AHOVER_ACC_REL_ERR, 0.10)')
    parser.add_argument('--selftest', action='store_true', help='check this tool without a drone')
    parser.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.selftest:
        return selftest(args.sample_dir)
    if not args.channel or not args.points:
        parser.error('give the channel and at least one CSV=TRUTH, or --selftest')
    rel = args.bound if args.bound else bound_from_config()
    results = []
    for point in args.points:
        path, truth = parse_point(point)
        with open(path, newline='') as f:
            rows = list(csv.DictReader(f))
        vals, none = readings(rows, args.channel, args.t_from, args.t_to)
        results.append((os.path.basename(path), truth, evaluate(vals, truth, rel), none))
    return report(args.channel, results, rel)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, OSError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(2)
