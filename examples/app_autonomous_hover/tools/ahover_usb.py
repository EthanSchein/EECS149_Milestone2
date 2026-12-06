#!/usr/bin/env python3
"""
The steps that need the USB cable, from the terminal (no cfclient needed).

    python3 ahover_usb.py show                         # image, state, checks, parameters, last flight
    python3 ahover_usb.py set insp.missionS=5 insp.cruise=0
    python3 ahover_usb.py set ahover.enable=1          # allow the start gesture: USB only, on purpose
    python3 ahover_usb.py watch                        # what the core sees, 10 times a second
    python3 ahover_usb.py watch --seconds 30 --csv bench.csv

Setting ahover.enable = 1 is the preflight step that makes the start gesture
live. It is done here, over the cable, and the Bluetooth tool does not offer
it: plugging the cable in is a deliberate act at the drone, and while USB
power is present the firmware refuses to start a flight.

Parameters are not stored: after a power cycle they are back at the values
compiled into the image, and ahover.enable is 0.

Requires cflib (pip install cflib). One CRTP link at a time: while this tool
is connected, the Bluetooth tool gets no replies.
"""

import argparse
import csv
import os
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ahover_download_log as dl  # noqa: E402  (stdlib only)
from ahover_ble import VERDICT_NAMES, check_list  # noqa: E402  (stdlib only until it connects)

LOG_BLOCK_BYTES = 26                 # payload of one log block (cflib's LogConfig limit)

CFG_NAMES = ['takeoff height below the floor D_FREE (A9 could never hold)',
             'wall D_FREE beyond the longest trusted wall reading (A9 could never hold)',
             'wall buffer below 2 x eps (RETREAT would start at the standoff)',
             'floor buffer below 2 x eps (RETREAT would start at the standoff)',
             'RETREAT exit margin not above both RETREAT entry margins',
             'core step period differs from the sample period']                                        # AHOVER_CFG_* in src/ahover_hal.h

STATUS_VARS = ['ahover.state', 'ahover.reason', 'ahover.pfFailed', 'ahover.pfAdvisory', 'ahover.recCount',
               'insp.cfgBits', 'insp.verdict', 'insp.stepUsMax', 'pm.vbat', 'motion.squal']
LAST_VARS = ['ahvLast.valid', 'ahvLast.state', 'ahvLast.reason', 'ahvLast.flightBuild', 'ahvLast.flights',
             'ahvLast.records', 'ahvLast.airMs', 'ahvLast.maxZ', 'ahvLast.minVbat', 'ahvLast.maxDrift',
             'ahvLast.maxTilt', 'ahvLast.verdict', 'ahvLast.mode', 'ahvLast.minWall', 'ahvLast.minFloor']
WATCH_VARS = ['ahover.state', 'insp.mode', 'insp.flags', 'insp.wallM', 'insp.floorM', 'insp.wallAge',
              'insp.floorAge', 'insp.stepUs', 'insp.stepUsMax', 'insp.cfgBits',
              'stateEstimate.roll', 'stateEstimate.pitch', 'stateEstimate.yaw', 'pm.vbat', 'motion.squal',
              'range.left', 'range.zrange']
PARAM_GROUPS = ('ahover', 'insp')


def cfg_list(bits):
    return [CFG_NAMES[i] if i < len(CFG_NAMES) else 'bit %d' % i for i in range(8) if bits & (1 << i)]


def parse_assignments(items):
    """['insp.cruise=0.3', ...] -> [('insp.cruise', '0.3'), ...]"""
    out = []
    for item in items:
        name, sep, value = item.partition('=')
        name, value = name.strip(), value.strip()
        if not sep or name.count('.') != 1 or not value:
            raise ValueError('expected group.name=value, got "%s"' % item)
        float(value)                                   # a number, whatever the parameter's type
        out.append((name, value))
    return out


def pack_blocks(sized, limit=LOG_BLOCK_BYTES):
    """[(name, bytes)] -> lists of names, each fitting one log block, order kept."""
    blocks, used = [[]], 0
    for name, size in sized:
        if used + size > limit and blocks[-1]:
            blocks.append([])
            used = 0
        blocks[-1].append(name)
        used += size
    return [b for b in blocks if b]


def same_value(element_pytype, wanted, got):
    if element_pytype in ('<f', '<d', '<e'):
        return abs(float(wanted) - float(got)) <= 1e-6 * max(1.0, abs(float(wanted)))
    return int(float(wanted)) == int(float(got))


def format_watch(v):
    flags = int(v.get('insp.flags', 0))
    mode = int(v.get('insp.mode', dl.INSP_MODE_NONE))
    cfg = int(v.get('insp.cfgBits', 0))

    def margin(key, bit):
        return '%6.3f m %s' % (v.get(key, float('nan')), 'ok ' if flags & (1 << bit) else 'BAD')

    return ('%-9s %-8s wall %s  floor %s  age %3d/%3d ms  roll %+5.1f pitch %+5.1f yaw %+6.1f  '
            'vbat %.2f  squal %3d  step %4d us (max %d)%s'
            % (dl.state_name(int(v.get('ahover.state', 0))),
               'preview' if flags & 0x80 else dl.mode_name(mode),
               margin('insp.wallM', 0), margin('insp.floorM', 1),
               v.get('insp.wallAge', 0), v.get('insp.floorAge', 0),
               v.get('stateEstimate.roll', 0.0), v.get('stateEstimate.pitch', 0.0), v.get('stateEstimate.yaw', 0.0),
               v.get('pm.vbat', 0.0), v.get('motion.squal', 0),
               v.get('insp.stepUs', 0), v.get('insp.stepUsMax', 0),
               '  CONFIG: ' + '; '.join(cfg_list(cfg)) if cfg else ''))


# --------------------------------------------------------------------------
# The link
# --------------------------------------------------------------------------

class Usb:
    def __init__(self, uri):
        import cflib.crtp
        from cflib.crazyflie import Crazyflie
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        cflib.crtp.init_drivers()
        print('connecting to %s ...' % uri, file=sys.stderr)
        self.scf = SyncCrazyflie(uri, cf=Crazyflie(rw_cache=None))
        self.cf = self.scf.cf

    def __enter__(self):
        self.scf.open_link()
        self.scf.wait_for_params()
        if self.cf.param.toc.get_element_by_complete_name('ahover.enable') is None:
            self.scf.close_link()
            raise RuntimeError('no "ahover" parameters: is the InspectionDrone firmware (cf2_insp_*.bin) flashed?')
        return self

    def __exit__(self, *exc):
        self.scf.close_link()

    def known_logs(self, names):
        """Split into (name, size) the drone has, and the names it does not have."""
        sized, missing = [], []
        for n in names:
            e = self.cf.log.toc.get_element_by_complete_name(n)
            if e is None:
                missing.append(n)
            else:
                sized.append((n, struct.calcsize(e.pytype)))
        return sized, missing

    def start_logs(self, names, period_ms, on_data):
        """on_data(dict) is called from cflib's thread for every block that arrives."""
        from cflib.crazyflie.log import LogConfig
        sized, missing = self.known_logs(names)
        configs = []
        for i, block in enumerate(pack_blocks(sized)):
            lc = LogConfig(name='usb%d' % i, period_in_ms=period_ms)
            for n in block:
                lc.add_variable(n)
            self.cf.log.add_config(lc)
            lc.data_received_cb.add_callback(lambda _ts, data, _lc: on_data(data))
            lc.start()
            configs.append(lc)
        return configs, missing

    def read_logs(self, names, timeout_s=3.0):
        """One value of each variable."""
        sized, _missing = self.known_logs(names)
        want = {n for n, _s in sized}
        values, done, lock = {}, threading.Event(), threading.Lock()

        def on_data(data):
            with lock:
                values.update(data)
                if want <= set(values):
                    done.set()

        configs, missing = self.start_logs(names, 100, on_data)
        done.wait(timeout_s)
        for lc in configs:
            lc.stop()
            lc.delete()
        with lock:
            return dict(values), missing

    def params(self, group):
        toc = self.cf.param.toc.toc.get(group, {})
        return [(n, self.cf.param.get_value('%s.%s' % (group, n))) for n in sorted(toc)]

    def set_param(self, name, value, timeout_s=2.0):
        element = self.cf.param.toc.get_element_by_complete_name(name)
        if element is None:
            raise KeyError('the drone has no parameter "%s"' % name)
        group, short = name.split('.')
        echoed = threading.Event()

        def on_update(_name, _value):
            echoed.set()

        before = self.cf.param.get_value(name)
        self.cf.param.add_update_callback(group=group, name=short, cb=on_update)
        try:
            echoed.clear()
            self.cf.param.set_value(name, value)       # raises on a read-only parameter
            echoed.wait(timeout_s)
        finally:
            self.cf.param.remove_update_callback(group=group, name=short, cb=on_update)
        after = self.cf.param.get_value(name)
        return before, after, same_value(element.pytype, value, after)


# --------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------

def print_status(usb):
    v, missing = usb.read_logs(STATUS_VARS)
    build = int(float(usb.cf.param.get_value('ahover.flightBuild')))
    enable = int(float(usb.cf.param.get_value('ahover.enable')))
    print('image      %s' % ('FLIGHT (can arm and fly)' if build else 'BENCH (motors can never be commanded)'))
    print('state      %s   last reason: %s' % (dl.state_name(int(v.get('ahover.state', 0))),
                                             dl.reason_name(int(v.get('ahover.reason', 0)))))
    print('enable     %d   %s' % (enable, 'start gesture is live once USB is unplugged' if enable
                                  else 'start gesture ignored'))
    failing = check_list(int(v.get('ahover.pfFailed', 0)))
    advisory = check_list(int(v.get('ahover.pfAdvisory', 0)))
    print('checks     %s' % (', '.join(failing) if failing else 'none failing'))
    if advisory:
        print('           not enforced on this image: %s' % ', '.join(advisory))
    cfg = int(v.get('insp.cfgBits', 0))
    print('parameters %s' % ('consistent' if not cfg else 'INCONSISTENT: ' + '; '.join(cfg_list(cfg))))
    print('battery    %.2f V   flow quality %d   longest core step %d us   records held %d'
          % (v.get('pm.vbat', 0.0), v.get('motion.squal', 0), v.get('insp.stepUsMax', 0),
             v.get('ahover.recCount', 0)))
    if missing:
        print('           (not in this firmware: %s)' % ', '.join(missing))
    return cfg


def cmd_show(usb, _args):
    print_status(usb)
    for group in PARAM_GROUPS:
        print()
        for n, value in usb.params(group):
            print('  %-22s %s' % ('%s.%s' % (group, n), value))
    last, _missing = usb.read_logs(LAST_VARS)
    print()
    if not int(last.get('ahvLast.valid', 0)):
        print('last flight: none stored')
        return 0
    print('last flight (#%d, %s image): ended %s, %s; verdict %s; final mode %s'
          % (last.get('ahvLast.flights', 0), 'flight' if last.get('ahvLast.flightBuild', 0) else 'bench',
             dl.state_name(int(last.get('ahvLast.state', 0))), dl.reason_name(int(last.get('ahvLast.reason', 0))),
             VERDICT_NAMES[min(int(last.get('ahvLast.verdict', 0)), len(VERDICT_NAMES) - 1)],
             dl.mode_name(int(last.get('ahvLast.mode', dl.INSP_MODE_NONE)))))
    print('  %.1f s in the air, %d records, highest %.2f m, lowest battery %.2f V, drift %.2f m, tilt %.1f deg'
          % (last.get('ahvLast.airMs', 0) / 1000.0, last.get('ahvLast.records', 0),
             last.get('ahvLast.maxZ', 0) / 1000.0, last.get('ahvLast.minVbat', 0) / 1000.0,
             last.get('ahvLast.maxDrift', 0) / 1000.0, last.get('ahvLast.maxTilt', 0) / 100.0))

    def mm(key):
        value = last.get(key, -1)
        return 'none' if value < 0 else '%.3f m' % (value / 1000.0)
    print('  smallest sensed margin under contract: wall %s, floor %s' % (mm('ahvLast.minWall'), mm('ahvLast.minFloor')))
    return 0


def cmd_set(usb, args):
    pairs = parse_assignments(args.assignments)
    bad = 0
    for name, value in pairs:
        try:
            before, after, ok = usb.set_param(name, value)
        except (KeyError, AttributeError) as e:
            print('%-22s NOT SET: %s' % (name, e.args[0]))
            bad += 1
            continue
        print('%-22s %s -> %s%s' % (name, before, after, '' if ok else '   NOT TAKEN (asked for %s)' % value))
        bad += 0 if ok else 1
    time.sleep(0.3)                                   # the app re-checks its parameters every cycle
    print()
    cfg = print_status(usb)
    if cfg:
        print('\nThe firmware will refuse to start with these parameters.')
    if any(n == 'ahover.enable' and float(v) != 0 for n, v in pairs) and not bad:
        print('\nNow unplug USB. The drone will not start while USB power is present.')
    return 1 if bad or cfg else 0


def cmd_watch(usb, args):
    latest, lock = {}, threading.Lock()
    tick = threading.Event()

    def on_data(data):
        with lock:
            latest.update(data)
        if 'insp.wallM' in data:
            tick.set()

    configs, missing = usb.start_logs(WATCH_VARS, 100, on_data)
    if missing:
        print('(not in this firmware: %s)' % ', '.join(missing), file=sys.stderr)
    out = writer = None
    if args.csv:
        out = open(args.csv, 'w', newline='')
        writer = csv.writer(out)
        writer.writerow(['t_s'] + WATCH_VARS)
    t0 = time.time()
    try:
        while args.seconds <= 0 or time.time() - t0 < args.seconds:
            if not tick.wait(1.0):
                continue
            tick.clear()
            with lock:
                v = dict(latest)
            line = format_watch(v)
            print(('\r' + line + '   ') if sys.stdout.isatty() and not args.scroll else line,
                  end='' if sys.stdout.isatty() and not args.scroll else '\n', flush=True)
            if writer:
                writer.writerow(['%.2f' % (time.time() - t0)] + [v.get(n, '') for n in WATCH_VARS])
    except KeyboardInterrupt:
        pass
    finally:
        print()
        for lc in configs:
            lc.stop()
        if out:
            out.close()
            print('saved %s' % args.csv)
    return 0


def selftest():
    assert parse_assignments(['insp.cruise=0.3', ' ahover.enable = 1 ']) == [('insp.cruise', '0.3'),
                                                                            ('ahover.enable', '1')]
    for bad in ('insp.cruise', 'cruise=1', 'insp.cruise=', 'insp.cruise=fast', 'a.b.c=1'):
        try:
            parse_assignments([bad])
        except ValueError:
            continue
        raise AssertionError('accepted "%s"' % bad)
    sized = [('a', 1), ('b', 4), ('c', 4), ('d', 4), ('e', 4), ('f', 4), ('g', 4), ('h', 2), ('i', 4)]
    blocks = pack_blocks(sized)
    assert [n for b in blocks for n in b] == [n for n, _s in sized]
    assert all(sum(dict(sized)[n] for n in b) <= LOG_BLOCK_BYTES for b in blocks) and len(blocks) == 2
    assert pack_blocks([]) == [] and pack_blocks([('x', 40)]) == [['x']]
    assert same_value('<f', '0.3', '0.30000001192092896') and not same_value('<f', '0.3', '0.5')
    assert same_value('<B', '1', '1') and not same_value('<B', '1', '0')
    assert cfg_list(0) == [] and cfg_list(0x11) == [CFG_NAMES[0], CFG_NAMES[4]] and cfg_list(0x80) == ['bit 7']
    line = format_watch({'ahover.state': 1, 'insp.mode': 255, 'insp.flags': 0x81, 'insp.wallM': 1.203,
                         'insp.floorM': 0.031, 'insp.wallAge': 43, 'insp.floorAge': 12, 'pm.vbat': 3.92,
                         'motion.squal': 110, 'insp.stepUs': 80, 'insp.stepUsMax': 412, 'insp.cfgBits': 4})
    assert line.startswith('IDLE') and 'preview' in line and '1.203 m ok' in line and '0.031 m BAD' in line
    assert 'CONFIG: wall buffer below 2 x eps (' in line
    assert format_watch({})                           # nothing received yet: still a line
    # The variable lists name what the firmware defines.
    src = open(os.path.join(HERE, '..', 'src', 'ahover_main.c')).read() \
        + open(os.path.join(HERE, '..', 'src', 'ahover_summary.c')).read()
    for name in STATUS_VARS + LAST_VARS + WATCH_VARS:
        group, short = name.split('.')
        if group in ('ahover', 'insp', 'ahvLast'):
            assert ', %s, ' % short in src, name
    print('selftest OK')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--uri', default='usb://0', help='Crazyflie URI (default usb://0)')
    sub = parser.add_subparsers(dest='command')
    sub.add_parser('show', help='image, state, failing checks, parameters, last flight')
    p = sub.add_parser('set', help='set parameters and read them back')
    p.add_argument('assignments', nargs='+', metavar='group.name=value')
    p = sub.add_parser('watch', help='what the core sees, 10 times a second')
    p.add_argument('--seconds', type=float, default=0, help='stop after this long (default: until Ctrl-C)')
    p.add_argument('--csv', help='also save every line to this file')
    p.add_argument('--scroll', action='store_true', help='one line per reading instead of one line updated')
    sub.add_parser('selftest', help='check this tool without a drone')
    args = parser.parse_args()

    if args.command == 'selftest':
        return selftest()
    if args.command is None:
        parser.print_help()
        return 2
    if args.command == 'set':
        try:
            parse_assignments(args.assignments)
        except ValueError as e:
            parser.error(str(e))
    try:
        with Usb(args.uri) as usb:
            return {'show': cmd_show, 'set': cmd_set, 'watch': cmd_watch}[args.command](usb, args)
    except Exception as e:  # noqa: BLE001  (cflib raises bare Exception for a failed connection)
        print('error: %s' % e, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
