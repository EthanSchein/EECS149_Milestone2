#!/usr/bin/env python3
"""How much steady wind the airframe can take, from its thrust (README section 4.4).

    python3 wind_envelope.py                    # 32.5 g, full thrust
    python3 wind_envelope.py --mass-g 34 --vbat 2.9   # heavier, nearly flat battery

This is physics, not a rating: contract W's ratings (AHOVER_WIND_RATED_*) come
from fan flights (HARDWARE_VALIDATION Stage 7). It bounds what those flights can
hope to show, and says where to start them.

Thrust: the firmware's own model (platform_defaults_cf2.h, Crazyflie 2.1+
propellers, battery compensation on): at most THRUST_MAX = 0.12 N per motor,
less once the battery cannot reach the motor voltage that needs (about 3.05 V).
Rotor drag: the Crazyflie 2.0 system identification (Forster 2015: kf =
3.16e-10 N/rpm^2, 9.1785e-7 N s/m per rad/s of summed rotor speed), as
gym-pybullet-drones uses it. Body drag: 0.5 rho CdA v^2, with CdA unmeasured
and therefore swept. Holding position in a steady wind means leaning until the
side force W tan(lean) equals the drag at that airspeed.

Downdraft: air flowing down through the propellers costs thrust. Two bounds:
fixed rpm, thrust falling linearly to zero at about 1.2 x the propeller's pitch
speed (pessimistic), and ideal momentum theory at fixed power (optimistic).
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ahover_download_log as dl  # noqa: E402  (stdlib only)

G, RHO = 9.81, 1.225
KF_RPM = 3.16e-10                     # N / rpm^2, per rotor
K_ROTOR_XY = 9.1785e-7                # N s/m per rad/s, summed over the rotors
PROP_D, PROP_PITCH = 0.047, 0.017     # 47-17 propellers, m
FIRMWARE_TILT_DEG = 20.0              # PID_VEL_ROLL_MAX / PID_VEL_PITCH_MAX
CDAS = (0.0015, 0.0025, 0.004)        # m^2, body drag area: low, nominal, high
CDA_TOP = 0.004                       # m^2, seen from above (downdraft)


def bisect(f, lo, hi, it=200):
    """Root of f on [lo, hi], f rising through zero."""
    for _ in range(it):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
    return (lo + hi) / 2


class Airframe:
    def __init__(self, mass_kg, vbat=None):
        self.W = mass_kg * G
        motor = dl.THRUST_MAX_N if vbat is None else min(dl.THRUST_MAX_N, dl.motor_thrust_n(vbat))
        self.T_motor = motor
        self.T_max = 4 * motor

    def horiz_drag(self, v, theta, cda):
        rpm = math.sqrt(self.W / math.cos(theta) / 4 / KF_RPM)
        return K_ROTOR_XY * 4 * rpm * 2 * math.pi / 60 * v + 0.5 * RHO * cda * v * v

    def max_wind(self, tilt_deg, cda):
        """Steady wind (airspeed) held at @tilt_deg of lean."""
        th = math.radians(tilt_deg)
        return bisect(lambda v: self.horiz_drag(v, th, cda) - self.W * math.tan(th), 0, 60)

    def thrust_tilt(self, headroom):
        """Most lean at which the thrust left after @headroom still holds height."""
        usable = self.T_max * (1 - headroom)
        return math.degrees(math.acos(self.W / usable)) if usable > self.W else 0.0

    def downdraft(self, headroom):
        """Largest downdraft held, (fixed rpm, fixed power)."""
        rps = math.sqrt(self.T_motor / KF_RPM) / 60
        v0 = 1.2 * PROP_PITCH * rps
        area = math.pi * (PROP_D / 2) ** 2
        power = self.T_motor ** 1.5 / math.sqrt(2 * RHO * area)

        def need(w):
            return self.W + 0.5 * RHO * CDA_TOP * w * w

        def fixed_rpm(w):
            return self.T_max * max(0.0, 1 - w / v0)

        def fixed_power(w):
            return 4 * bisect(lambda t: t * (w / 2 + math.sqrt(w * w / 4 + t / (2 * RHO * area))) - power, 0, 1)

        if fixed_rpm(0) * (1 - headroom) <= need(0):
            return 0.0, 0.0
        return (bisect(lambda w: need(w) - fixed_rpm(w) * (1 - headroom), 0, v0),
                bisect(lambda w: need(w) - fixed_power(w) * (1 - headroom), 0, 20))


def report(a, label):
    print('%s: weight %.3f N, full thrust %.3f N, thrust/weight %.2f, hover at %.0f %% of full'
          % (label, a.W, a.T_max, a.T_max / a.W, 100 * a.W / a.T_max))
    print('  lean the thrust allows: %.1f deg with nothing spare, %.1f deg keeping 20 %% for control; '
          'the firmware allows %.0f deg' % (a.thrust_tilt(0), a.thrust_tilt(0.2), FIRMWARE_TILT_DEG))
    print('\n  steady horizontal wind held, m/s, by lean and body drag area CdA:')
    print('  lean   ' + ''.join('CdA %-8s' % c for c in CDAS))
    for tilt, what in ((4, 'the app\'s lean alarm (AHOVER_WIND_LEAN_MAX_DEG)'),
                       (10, 'half the firmware limit: the rest for gusts'),
                       (FIRMWARE_TILT_DEG, 'the firmware limit: the most it can hold'),
                       (a.thrust_tilt(0.2), 'the thrust limit, 20 % spare (needs another controller)')):
        if tilt > 0:
            print('  %4.1f   ' % tilt + ''.join('%-12.1f' % a.max_wind(tilt, c) for c in CDAS) + what)
    print('\n  downdraft held, m/s (fixed rpm .. fixed power):')
    for head in (0.0, 0.2):
        lo, hi = a.downdraft(head)
        print('    %2.0f %% thrust spare: %.1f .. %.1f' % (100 * head, lo, hi))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mass-g', type=float, default=32.5, help='takeoff mass with decks and battery (default 32.5)')
    ap.add_argument('--vbat', type=float, help='battery voltage under load, V: thrust as the firmware\'s curve '
                    'gives it there (default: full thrust, 0.12 N a motor)')
    args = ap.parse_args()
    report(Airframe(args.mass_g / 1000.0), '%.1f g, full thrust' % args.mass_g)
    if args.vbat:
        print()
        report(Airframe(args.mass_g / 1000.0, args.vbat), '%.1f g at %.2f V' % (args.mass_g, args.vbat))
    return 0


if __name__ == '__main__':
    sys.exit(main())
