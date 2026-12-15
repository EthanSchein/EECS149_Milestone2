#!/usr/bin/env python3
"""The wind's force on the drone over a flight, from its log (README section 4.4).

    python3 insp_wind_forces.py f1.csv                       # every second of governed flight
    python3 insp_wind_forces.py f1.csv --window 20.4:22.2:fan --window 15:19:calm

Newton over each window: what the lean and the thrust should have done to the
velocity, against what it did. The rest is the air.

  horizontal: a_x = -g tan(pitch) + F_x/m and a_y = -g tan(roll) + F_y/m, the
              firmware's legacy signs (positive pitch is nose up, checked
              against still-air flights). World frame = body frame: the
              drone holds yaw near 0.
  vertical:   F_z = m a_z + W - thrust cos(lean). From version 5 the thrust is
              the logged thrust the motors made (thrust_est_n). In older logs
              it is not known, so F_z is computed as if the motors gave all
              the battery allowed (the firmware's curve at the logged voltage):
              meaningful only where the drone was told to climb and did not,
              i.e. the controller was at full thrust.

The horizontal force is then turned into the airspeed that would make it
(wind_envelope.py's drag model, over its range of body drag areas): an estimate
of the wind at the drone, to compare with the anemometer.

Accelerations are velocity differences over the whole window, so windows of
about 0.5 s or more; the Kalman velocity is noisy step to step.
"""

import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ahover_download_log as dl  # noqa: E402  (stdlib only)
import wind_envelope as we        # noqa: E402

COLS = ('t_s', 'x_m', 'z_m', 'vx_mps', 'vy_mps', 'vz_mps', 'pitch_deg', 'roll_deg', 'vbat_v')


def load(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                row = {k: float(r[k]) for k in COLS}
            except (KeyError, ValueError):
                continue
            row['mode'] = r.get('mode', '')
            for k in ('vx_out', 'vz_out', 'thrust_est_n'):
                try:
                    row[k] = float(r.get(k) or 'nan')
                except ValueError:
                    row[k] = float('nan')
            rows.append(row)
    return rows


def airspeed(frame, force):
    """Airspeed that drags with @force at a small lean, for each body drag area."""
    th = math.radians(3.0)
    return [we.bisect(lambda v: frame.horiz_drag(v, th, c) - abs(force), 0, 60) for c in we.CDAS]


def window(rows, t0, t1, mass):
    w = [r for r in rows if t0 - 1e-6 <= r['t_s'] <= t1 + 1e-6]
    if len(w) < 3:
        return None
    a, b = w[0], w[-1]
    dt = b['t_s'] - a['t_s']
    W = mass * we.G
    mean = lambda f: sum(f(r) for r in w) / len(w)  # noqa: E731
    tan_p = mean(lambda r: math.tan(math.radians(r['pitch_deg'])))
    tan_r = mean(lambda r: math.tan(math.radians(r['roll_deg'])))
    tilt = lambda r: math.cos(math.radians(r['pitch_deg'])) * math.cos(math.radians(r['roll_deg']))  # noqa: E731
    logged = all(not math.isnan(r['thrust_est_n']) for r in w)
    if logged:
        lift = mean(lambda r: r['thrust_est_n'] * tilt(r))
    else:
        lift = mean(lambda r: 4 * min(dl.THRUST_MAX_N, dl.motor_thrust_n(r['vbat_v'])) * tilt(r))
    a_z = (b['vz_mps'] - a['vz_mps']) / dt
    return {
        'dx': b['x_m'] - a['x_m'], 'vx_cmd': mean(lambda r: r['vx_out']),
        'lean': math.degrees(math.atan(math.hypot(tan_p, tan_r))),
        'peak': max(max(abs(r['pitch_deg']), abs(r['roll_deg'])) for r in w),
        'Fx': mass * ((b['vx_mps'] - a['vx_mps']) / dt + we.G * tan_p),
        'Fy': mass * ((b['vy_mps'] - a['vy_mps']) / dt + we.G * tan_r),
        'dz': b['z_m'] - a['z_m'], 'vz_cmd': mean(lambda r: r['vz_out']), 'a_z': a_z,
        'vbat': mean(lambda r: r['vbat_v']), 'Fz': mass * a_z + W - lift, 'logged': logged,
    }


def parse_window(text):
    parts = text.split(':')
    if len(parts) not in (2, 3):
        raise argparse.ArgumentTypeError('give T0:T1 or T0:T1:LABEL, seconds of t_s')
    return float(parts[0]), float(parts[1]), parts[2] if len(parts) == 3 else ''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', help='flight log CSV from ahover_download_log.py or ahover_ble.py')
    ap.add_argument('--window', action='append', type=parse_window, metavar='T0:T1[:LABEL]',
                    help='a span of t_s to judge (repeatable); default: each second the core flew')
    ap.add_argument('--mass-g', type=float, default=32.5, help='takeoff mass (default 32.5)')
    args = ap.parse_args()

    rows = load(args.csv)
    flown = [r['t_s'] for r in rows if r['mode']]
    if not flown:
        sys.exit('no flight in %s' % args.csv)
    spans = args.window or [(t, min(t + 1.0, flown[-1]), '') for t in
                            [flown[0] + k for k in range(int(flown[-1] - flown[0]) + 1)] if t < flown[-1]]
    mass = args.mass_g / 1000.0
    frame = we.Airframe(mass)

    print('force of the air on the drone, N (x: along, + forward; y: + left; z: + up); weight %.3f N' % (mass * we.G))
    print('%-12s %-10s %6s %6s %5s %5s %7s %7s %-14s %6s %6s %6s %5s %7s'
          % ('window', 'label', 'dx m', 'vx cmd', 'lean', 'peak', 'F_x', 'F_y', 'wind est m/s', 'dz m', 'vz cmd',
             'a_z', 'vbat', 'F_z'))
    any_guess = False
    for t0, t1, label in spans:
        s = window(rows, t0, t1, mass)
        if s is None:
            continue
        lo_hi = airspeed(frame, math.hypot(s['Fx'], s['Fy']))
        any_guess |= not s['logged']
        print('%5.1f-%-6.1f %-10s %+6.2f %6.2f %5.1f %5.1f %+7.3f %+7.3f %4.1f .. %-6.1f %+6.2f %+6.2f %+6.2f %5.2f %+7.3f%s'
              % (t0, t1, label[:10], s['dx'], s['vx_cmd'], s['lean'], s['peak'], s['Fx'], s['Fy'],
                 min(lo_hi), max(lo_hi), s['dz'], s['vz_cmd'], s['a_z'], s['vbat'], s['Fz'],
                 '' if s['logged'] else ' *'))
    print('\nwind est: the airspeed whose drag is the horizontal force, body drag area %s m^2. It includes the '
          'drone\'s own speed.' % ' .. '.join(str(c) for c in (we.CDAS[0], we.CDAS[-1])))
    if any_guess:
        print('* no thrust in this log (before version 5): F_z as if the motors gave all the battery allowed. '
              'Only meaningful where the drone was told to climb and did not.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
