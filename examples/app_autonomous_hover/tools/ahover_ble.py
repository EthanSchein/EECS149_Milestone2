#!/usr/bin/env python3
"""Bluetooth LE remote for the autonomous-hover app (no Crazyradio needed).

Talks to the Crazyflie's nRF51 over Bluetooth LE from a Mac:

    python3 ahover_ble.py scan                       # find the drone
    python3 ahover_ble.py status [--watch]           # app state, height, battery
    python3 ahover_ble.py ranges [--watch] [--csv F] # six distances + validity
    python3 ahover_ble.py diag [--seconds 20]        # which sensor fails the clearance, and why
    python3 ahover_ble.py land                       # controlled landing / cancel start
    python3 ahover_ble.py estop                      # EMERGENCY STOP (motors off, latched)
    python3 ahover_ble.py monitor [--deadman]        # live status + ranges; L = land, SPACE = estop
    python3 ahover_ble.py packets                    # byte values for a phone BLE app
    python3 ahover_ble.py selftest --sample-dir ../test/build

Safety properties of this tool:
  * It never sends setpoints, arming, high-level commands or parameter writes.
    Only: the app's requests on the CRTP app channel (header 0xD2: STATUS,
    LAND, RANGES, STATS, STATS_RESET), the firmware supervisor's emergency stop
    (0x91 0x03), the optional emergency-stop watchdog (0x91 0x04, --deadman
    only) and the CRTP null packet 0xFF used to poll for replies.
  * The emergency stop is handled by the firmware supervisor, not by the app,
    so it works even if the app has stopped running. It is latching: the drone
    must be power-cycled afterwards.
  * Do NOT connect the official Crazyflie phone apps while the app is flying:
    they stream joystick setpoints, which take control away from the onboard
    high-level commander (the app then goes to FAULT).

Notes:
  * Bluetooth commands are ignored while a USB client (cfclient/cflib) has the
    USB link open; unplug USB when using BLE.
  * Only one Bluetooth central can be connected at a time (Mac OR phone).
  * macOS asks for Bluetooth permission for the terminal app on first use.

Requires: python3 -m pip install bleak
"""

import argparse
import asyncio
import csv
import os
import re
import struct
import sys
import time

SERVICE_UUID = '00000201-1c7f-4f9e-947b-43b7c00a9a08'
CRTP_UUID = '00000202-1c7f-4f9e-947b-43b7c00a9a08'

# CRTP packets (first byte = CRTP header: port << 4 | channel)
PKT_NULL = bytes([0xFF])                    # port 15 ch 3: ignored, lets replies out
PKT_ESTOP = bytes([0x91, 0x03])             # supervisor (port 9) command ch 1: emergency stop
PKT_ESTOP_WATCHDOG = bytes([0x91, 0x04])    # supervisor: emergency-stop watchdog keepalive
APP_HEADER = 0xD2                           # platform (port 13) ch 2: app channel
MAGIC = 0x41
CMD_STATUS, CMD_LAND, CMD_RANGES, CMD_STATS, CMD_STATS_RESET = 0x01, 0x02, 0x03, 0x04, 0x05
PKT_STATUS = bytes([APP_HEADER, MAGIC, CMD_STATUS])
PKT_LAND = bytes([APP_HEADER, MAGIC, CMD_LAND])
PKT_RANGES = bytes([APP_HEADER, MAGIC, CMD_RANGES])
PKT_STATS_RESET = bytes([APP_HEADER, MAGIC, CMD_STATS_RESET])

STATUS_FMT = '<BBBBBBBhHIHH'                # ahoverStatus_t encoding, 19 bytes
RANGES_FMT = '<BBBBBBB6H'                   # ahoverRanges_t encoding, 19 bytes
STATS_FMT = '<BBB8H'                        # ahoverRangeStatMsg_t encoding, 19 bytes
for _fmt in (STATUS_FMT, RANGES_FMT, STATS_FMT):
    assert struct.calcsize(_fmt) == 19

NO_TARGET_MM = 32767
STAT_NONE = 0xFFFF
DIRS = ['front', 'back', 'left', 'right', 'up', 'down']
DIR_LETTERS = 'FBLRUD'
FLAG_NAMES = ['flightImage', 'enabled', 'recording', 'usbPower', 'externalSetpoint', 'watchdog', 'armed',
              'horizDiag']
TRIGGER_NAMES = ['idle', 'covering', 'held', 'releasing', 'lockout', 'fired']
PF_PHASES = ['countdown', 'estimatorReset', 'converge', 'arm']

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from ahover_download_log import load_names  # noqa: E402  (stdlib only)

STATE_NAMES, REASON_NAMES = load_names()


def load_check_names():
    """AHOVER_PF_* bit names from src/ahover_safety.h (single source of truth)."""
    try:
        with open(os.path.join(HERE, '..', 'src', 'ahover_safety.h'), encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return {}
    return {int(bit): n for n, bit in re.findall(r'#define\s+AHOVER_PF_(\w+)\s+\(1u << (\d+)\)', text)}


CHECK_NAMES = load_check_names()


def name(table, i):
    return table[i] if i < len(table) else str(i)


def check_list(bits):
    return [CHECK_NAMES.get(i, 'bit%d' % i) for i in range(32) if bits & (1 << i)]


def mask_letters(mask):
    return ''.join(DIR_LETTERS[i] for i in range(6) if mask & (1 << i)) or '-'


# --------------------------------------------------------------------------
# Decoding (packets as notified: CRTP header byte + payload)
# --------------------------------------------------------------------------

def _payload(packet, cmd, fmt):
    if len(packet) < 1 + struct.calcsize(fmt) or packet[0] != APP_HEADER:
        return None
    f = struct.unpack_from(fmt, packet, 1)
    if f[0] != MAGIC or f[1] != (0x80 | cmd):
        return None
    return f


def decode_status(packet):
    f = _payload(packet, CMD_STATUS, STATUS_FMT)
    if f is None:
        return None
    st = dict(zip(['magic', 'cmd', 'state', 'reason', 'pf_phase', 'trigger', 'flags', 'z_cm', 'vbat_mv',
                   'pf_failed', 'rec_count', 'air_ds'], f))
    st['flag_list'] = [n for i, n in enumerate(FLAG_NAMES) if st['flags'] & (1 << i)]
    return st


def decode_ranges(packet):
    f = _payload(packet, CMD_RANGES, RANGES_FMT)
    if f is None:
        return None
    r = dict(zip(['magic', 'cmd', 'seq', 'valid_mask', 'blocked_raw', 'blocked_held', 'clear_cm'], f[:7]))
    r['mm'] = list(f[7:13])
    r['valid'] = [bool(r['valid_mask'] & (1 << i)) for i in range(6)]
    return r


def decode_stat(packet):
    f = _payload(packet, CMD_STATS, STATS_FMT)
    if f is None:
        return None
    return dict(zip(['magic', 'cmd', 'dir', 'samples', 'valid', 'blocked', 'flips', 'spikes', 'min_mm',
                     'max_mm', 'last_mm'], f))


def format_status(st):
    line = '%-9s z=%5.2f m  vbat=%4.2f V  rec=%3d  air=%5.1f s' % (
        name(STATE_NAMES, st['state']), st['z_cm'] / 100.0, st['vbat_mv'] / 1000.0,
        st['rec_count'], st['air_ds'] / 10.0)
    if st['state'] == 2:  # PREFLIGHT
        line += '  phase=%s' % name(PF_PHASES, st['pf_phase'])
    if st['state'] == 1:  # IDLE
        line += '  gesture=%s' % name(TRIGGER_NAMES, st['trigger'])
    if st['pf_failed']:
        line += '  failing=%s' % ','.join(check_list(st['pf_failed']))
    if st['reason']:
        line += '  reason="%s"' % name(REASON_NAMES, st['reason'])
    if st['flag_list']:
        line += '  [%s]' % ','.join(st['flag_list'])
    return line


def format_ranges(r):
    """e.g.  F 1500 ok | B  --- nt | L  254 ok<CLR | ...  clear 300  held:L"""
    clear_mm = r['clear_cm'] * 10
    parts = []
    for i in range(6):
        mm, valid = r['mm'][i], r['valid'][i]
        if not valid:
            text = '%s  --- %-6s' % (DIR_LETTERS[i], 'nt' if mm == NO_TARGET_MM else 'inv%d' % mm)
        else:
            close = i < 4 and mm < clear_mm
            text = '%s %4d %-6s' % (DIR_LETTERS[i], mm, 'ok<CLR' if close else 'ok')
        parts.append(text)
    return '%s| clear %d mm  now:%s held:%s  #%03d' % (
        '| '.join(parts), clear_mm, mask_letters(r['blocked_raw']), mask_letters(r['blocked_held']), r['seq'])


# --------------------------------------------------------------------------
# Diagnosis of the per-sensor counters
# --------------------------------------------------------------------------

def classify(stat, clear_mm, horizontal):
    """Explain a sensor's counters. Returns (verdict, explanation)."""
    n, v = stat['samples'], stat['valid']
    if n == 0:
        return 'NO DATA', 'no samples recorded'
    vf = v / n
    rng = ('%d-%d mm' % (stat['min_mm'], stat['max_mm'])) if v else 'none'
    if not horizontal:
        return 'INFO', 'valid %.0f%%, flips %d, spikes %d, valid readings %s' % (100 * vf, stat['flips'], stat['spikes'], rng)
    if stat['blocked'] == 0:
        if v == 0:
            return 'CLEAR', 'never a valid reading (nothing within ~4 m, or sensor not responding)'
        return 'CLEAR', 'never closer than %d mm; valid %.0f%%, readings %s' % (clear_mm, 100 * vf, rng)
    bf = stat['blocked'] / n
    if vf < 0.98 and stat['flips'] >= 2:
        return ('INTERMITTENT RETURN',
                'valid only %.0f%% of samples with %d valid/no-target flips; valid readings %s, '
                '%.0f%% of samples closer than %d mm. Typical of a weak or grazing target: the floor at a '
                'shallow angle, a table edge, a cable or a thin/dark object. The driver reports every '
                'sample that is not status RANGE_VALID as "no target".'
                % (100 * vf, stat['flips'], rng, 100 * bf, clear_mm))
    if stat['spikes'] > 0 and bf < 0.10 and stat['max_mm'] - stat['min_mm'] > 150:
        return ('ISOLATED SPIKES',
                '%d jumps > 100 mm between consecutive valid readings; readings %s, only %.0f%% of samples '
                'closer than %d mm. Occasional spurious short readings.' % (stat['spikes'], rng, 100 * bf, clear_mm))
    if stat['max_mm'] >= clear_mm:
        return ('NOISE AT THE LIMIT',
                'always valid, readings %s straddle the %d mm clearance (%.0f%% below). A real object '
                'roughly at the clearance distance; sensor noise moves it across the threshold.'
                % (rng, clear_mm, 100 * bf))
    return 'OBSTACLE', 'always valid and closer than %d mm (%s): a real object inside the clearance' % (clear_mm, rng)


def print_diagnosis(stats, clear_mm):
    print('\nsensor   samples valid%  blocked  flips spikes   min..max mm   last')
    for s in stats:
        mn = '-' if s['min_mm'] == STAT_NONE else str(s['min_mm'])
        mx = '-' if s['max_mm'] == STAT_NONE else str(s['max_mm'])
        last = 'nt' if s['last_mm'] == NO_TARGET_MM else str(s['last_mm'])
        vf = 100.0 * s['valid'] / s['samples'] if s['samples'] else 0.0
        blocked = str(s['blocked']) if s['dir'] < 4 else '-'
        print('%-7s %8d %5.0f%% %8s %6d %6d %7s..%-6s %6s' % (
            DIRS[s['dir']], s['samples'], vf, blocked, s['flips'], s['spikes'], mn, mx, last))

    culprits = sorted((s for s in stats if s['dir'] < 4 and s['blocked'] > 0), key=lambda s: -s['blocked'])
    print()
    if not culprits:
        print('No horizontal sensor read closer than %d mm during the test.' % clear_mm)
    else:
        print('Horizontal clearance failures came from: %s' % ', '.join(
            '%s (%d samples)' % (DIRS[s['dir']].upper(), s['blocked']) for s in culprits))
    for s in stats:
        verdict, text = classify(s, clear_mm, s['dir'] < 4)
        if s['dir'] < 4 and verdict == 'CLEAR':
            continue
        print('  %-6s %s: %s' % (DIRS[s['dir']], verdict, text))
    if any(classify(s, clear_mm, True)[0] == 'INTERMITTENT RETURN' for s in culprits):
        print('\n  If nothing is actually there: the side sensors sit a few cm above the floor and have a\n'
              '  ~27 deg field of view, so the lower edge of the beam reaches the floor at about\n'
              '  4.2 x (sensor height): ~19 cm for 4.5 cm. To confirm, set the drone on a small box\n'
              '  ~10 cm high and run diag again: floor echoes move out to ~4.2 x the new sensor height\n'
              '  (or vanish), a real object stays at the same distance.')


# --------------------------------------------------------------------------
# Bluetooth
# --------------------------------------------------------------------------

def need_bleak():
    try:
        import bleak  # noqa: F401
    except ImportError:
        print('bleak is not installed: python3 -m pip install bleak', file=sys.stderr)
        sys.exit(1)


async def find_device(args):
    """Find exactly one drone. Several drones in a lab all advertise "Crazyflie",
    so with more than one in range an explicit --address is required: sending
    an emergency stop to the wrong drone would leave yours flying."""
    from bleak import BleakScanner
    if args.address:
        dev = await BleakScanner.find_device_by_address(args.address, timeout=args.timeout)
        if dev is None:
            raise RuntimeError('device %s not found (off, out of range, or connected elsewhere?)' % args.address)
        return dev

    found = await BleakScanner.discover(timeout=args.timeout, return_adv=True)
    matches = [(d, ad) for d, ad in found.values() if (d.name or ad.local_name or '') == args.name]
    if not matches:
        raise RuntimeError('no Bluetooth device named "%s" found. Is the drone on and not connected to '
                           'another phone/computer?' % args.name)
    if len(matches) > 1:
        listing = '\n'.join('  %s  RSSI %d dBm' % (d.address, ad.rssi) for d, ad in matches)
        raise RuntimeError('%d drones named "%s" in range; pick yours with --address:\n%s'
                           % (len(matches), args.name, listing))
    return matches[0][0]


class CrazyflieLink:
    """Write CRTP packets to the nRF51 and collect notified replies."""

    def __init__(self, client):
        self.client = client
        self.rx = asyncio.Queue()

    async def start(self):
        await self.client.start_notify(CRTP_UUID, lambda _s, data: self.rx.put_nowait(bytes(data)))

    async def send(self, packet):
        await self.client.write_gatt_char(CRTP_UUID, packet, response=True)

    async def request(self, packet, match, timeout=1.5, poll_s=0.03):
        """Send a request, then poll with null packets until a matching reply."""
        while not self.rx.empty():
            self.rx.get_nowait()
        await self.send(packet)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            await self.send(PKT_NULL)
            try:
                data = await asyncio.wait_for(self.rx.get(), poll_s)
            except asyncio.TimeoutError:
                continue
            result = match(data)
            if result is not None:
                return result
        return None

    async def status(self):
        return await self.request(PKT_STATUS, decode_status)

    async def ranges(self):
        return await self.request(PKT_RANGES, decode_ranges)

    async def stat(self, direction):
        def match(data):
            s = decode_stat(data)
            return s if s is not None and s['dir'] == direction else None
        return await self.request(bytes([APP_HEADER, MAGIC, CMD_STATS, direction]), match)

    async def stats_reset(self):
        def is_ack(data):
            return True if data[:3] == bytes([APP_HEADER, MAGIC, 0x80 | CMD_STATS_RESET]) else None
        return await self.request(PKT_STATS_RESET, is_ack)

    async def land(self):
        def is_ack(data):
            if len(data) >= 4 and data[0] == APP_HEADER and data[1] == MAGIC and data[2] == (0x80 | CMD_LAND):
                return data[3]
            return None
        for _ in range(3):
            state = await self.request(PKT_LAND, is_ack, timeout=0.5)
            if state is not None:
                return state
        return None

    async def estop(self):
        for _ in range(3):
            await self.send(PKT_ESTOP)
            await asyncio.sleep(0.02)


async def with_link(args, body):
    from bleak import BleakClient
    dev = await find_device(args)
    print('connecting to %s (%s) ...' % (dev.name, dev.address))
    t0 = time.monotonic()
    async with BleakClient(dev) as client:
        link = CrazyflieLink(client)
        await link.start()
        print('connected in %.1f s' % (time.monotonic() - t0))
        return await body(link)


# --------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------

async def cmd_scan(args):
    from bleak import BleakScanner
    print('scanning %.0f s ...' % args.timeout)
    found = await BleakScanner.discover(timeout=args.timeout, return_adv=True)
    hits = 0
    for dev, adv in found.values():
        label = dev.name or adv.local_name or ''
        if label == args.name or SERVICE_UUID in [u.lower() for u in adv.service_uuids]:
            hits += 1
            print('  %-12s %s  RSSI %d dBm' % (label, dev.address, adv.rssi))
    if not hits:
        print('  no Crazyflie found (on? another device connected? BLE disabled because a Crazyradio was used?)')


async def cmd_status(args):
    async def body(link):
        while True:
            st = await link.status()
            print(format_status(st) if st else 'no status reply (app not running, or USB link open?)')
            if not args.watch:
                return
            await asyncio.sleep(0.5)
    await with_link(args, body)


async def cmd_ranges(args):
    async def body(link):
        writer, fh = None, None
        if args.csv:
            fh = open(args.csv, 'w', newline='')
            writer = csv.writer(fh)
            writer.writerow(['t_s', 'seq'] + ['%s_mm' % d for d in DIRS] + ['%s_valid' % d for d in DIRS]
                            + ['blocked_now', 'blocked_held', 'clear_mm'])
        t0 = time.monotonic()
        try:
            while True:
                r = await link.ranges()
                if r is None:
                    print('no ranges reply')
                else:
                    print(format_ranges(r))
                    if writer:
                        writer.writerow(['%.3f' % (time.monotonic() - t0), r['seq']] + r['mm']
                                        + [int(v) for v in r['valid']]
                                        + [mask_letters(r['blocked_raw']), mask_letters(r['blocked_held']),
                                           r['clear_cm'] * 10])
                if not args.watch:
                    return
        finally:
            if fh:
                fh.close()
                print('wrote %s' % args.csv)
    await with_link(args, body)


async def cmd_diag(args):
    async def body(link):
        r = await link.ranges()
        if r is None:
            raise RuntimeError('no reply from the app')
        clear_mm = r['clear_cm'] * 10
        if not await link.stats_reset():
            raise RuntimeError('statistics reset not acknowledged')
        print('collecting every sensor sample onboard for %d s; keep the drone still and do not move nearby...'
              % args.seconds)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            r = await link.ranges()
            if r is not None:
                print('\r' + format_ranges(r)[:150].ljust(150), end='', flush=True)
            await asyncio.sleep(0.2)
        print()
        stats = []
        for d in range(6):
            s = await link.stat(d)
            if s is None:
                raise RuntimeError('no statistics reply for %s' % DIRS[d])
            stats.append(s)
        print_diagnosis(stats, clear_mm)
    await with_link(args, body)


async def cmd_land(args):
    async def body(link):
        state = await link.land()
        if state is None:
            print('no acknowledgement. Land request may not have arrived; use estop if needed.')
        else:
            print('land request acknowledged (state was %s)' % name(STATE_NAMES, state))
    await with_link(args, body)


async def cmd_estop(args):
    async def body(link):
        await link.estop()
        print('EMERGENCY STOP sent: motors stop and stay off until the drone is power-cycled.')
    await with_link(args, body)


async def cmd_monitor(args):
    import termios
    import tty

    keys = asyncio.Queue()
    loop = asyncio.get_running_loop()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)

    async def body(link):
        if args.deadman:
            print('DEADMAN ARMED: if this program stops or Bluetooth drops, the motors stop within 1 s '
                  '(latched until power-cycle).')
        print('keys:  SPACE = EMERGENCY STOP   l = land   q = quit')
        drawn = False
        last_poll = 0.0
        status_text, ranges_text = 'waiting...', ''
        while True:
            while not keys.empty():
                k = keys.get_nowait()
                if k == ' ':
                    await link.estop()
                    print('\r\n*** EMERGENCY STOP SENT ***')
                    drawn = False
                elif k in ('l', 'L'):
                    state = await link.land()
                    print('\r\nland %s' % ('acknowledged' if state is not None else 'NOT acknowledged'))
                    drawn = False
                elif k in ('q', 'Q'):
                    print('\r\nquit')
                    return
            if args.deadman:
                await link.send(PKT_ESTOP_WATCHDOG)
            now = time.monotonic()
            if now - last_poll >= 0.25:
                last_poll = now
                st = await link.status()
                status_text = format_status(st) if st else 'no status reply'
                r = await link.ranges()
                ranges_text = format_ranges(r) if r else 'no ranges reply'
                if drawn:
                    sys.stdout.write('\x1b[1F')            # back to the start of the status line
                sys.stdout.write('\x1b[2K' + status_text[:170] + '\n\x1b[2K' + ranges_text[:170])
                sys.stdout.flush()
                drawn = True
            await asyncio.sleep(0.02)

    tty.setcbreak(fd)
    loop.add_reader(fd, lambda: keys.put_nowait(sys.stdin.read(1)))
    try:
        await with_link(args, body)
    finally:
        loop.remove_reader(fd)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()


def cmd_packets(_args):
    def hexs(b):
        return b.hex().upper()
    print('Write these byte arrays to characteristic %s' % CRTP_UUID.upper())
    print('(service %s) with a generic BLE app such as nRF Connect:' % SERVICE_UUID.upper())
    print('  EMERGENCY STOP : %s' % hexs(PKT_ESTOP))
    print('  LAND / cancel  : %s' % hexs(PKT_LAND))
    print('  STATUS request : %s   then write %s a few times and read the notification' % (hexs(PKT_STATUS), hexs(PKT_NULL)))
    print('  RANGES request : %s   (same polling)' % hexs(PKT_RANGES))


def cmd_selftest(args):
    """Decode packets produced by the C encoders (make -C test writes them)."""
    def load(fname):
        with open(os.path.join(args.sample_dir, fname), 'rb') as f:
            return f.read()

    st = decode_status(load('sample_status.bin'))
    assert st is not None, 'not a status packet'
    for k, v in dict(state=4, reason=0, pf_phase=3, trigger=0, z_cm=-12, vbat_mv=3712, pf_failed=0x12345,
                     rec_count=251, air_ds=123).items():
        assert st[k] == v, (k, st[k], v)
    assert st['flag_list'] == ['flightImage', 'recording', 'armed'], st['flag_list']

    r = decode_ranges(load('sample_ranges.bin'))
    assert r is not None and decode_status(load('sample_ranges.bin')) is None
    assert r['mm'] == [1500, 32767, 254, 2000, 1800, 12], r['mm']
    assert r['valid'] == [True, False, True, True, True, True], r['valid']
    assert (r['seq'], r['blocked_raw'], r['blocked_held'], r['clear_cm']) == (0x7B, 0x04, 0x04, 30)

    s = decode_stat(load('sample_stat.bin'))
    assert s is not None
    for k, v in dict(dir=2, samples=300, valid=100, blocked=100, flips=199, spikes=0, min_mm=231, max_mm=287,
                     last_mm=32767).items():
        assert s[k] == v, (k, s[k], v)
    assert classify(s, 300, True)[0] == 'INTERMITTENT RETURN'
    assert classify(dict(samples=100, valid=100, blocked=40, flips=0, spikes=0, min_mm=285, max_mm=318,
                         last_mm=300), 300, True)[0] == 'NOISE AT THE LIMIT'
    assert classify(dict(samples=100, valid=100, blocked=100, flips=0, spikes=0, min_mm=150, max_mm=160,
                         last_mm=155), 300, True)[0] == 'OBSTACLE'
    assert classify(dict(samples=100, valid=100, blocked=2, flips=0, spikes=4, min_mm=40, max_mm=1500,
                         last_mm=1500), 300, True)[0] == 'ISOLATED SPIKES'
    assert CHECK_NAMES.get(11) == 'CLEAR_HORIZONTAL', CHECK_NAMES
    assert PKT_ESTOP == bytes.fromhex('9103') and PKT_LAND == bytes.fromhex('D24102')

    print('selftest OK')
    print('  ' + format_status(st))
    print('  ' + format_ranges(r))
    print_diagnosis([s], 300)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', default='Crazyflie', help='advertised name (default Crazyflie)')
    parser.add_argument('--address', help='device address/UUID from "scan" (skips name lookup)')
    parser.add_argument('--timeout', type=float, default=8.0, help='scan timeout in seconds')
    sub = parser.add_subparsers(dest='cmd', required=True)
    sub.add_parser('scan')
    p = sub.add_parser('status')
    p.add_argument('--watch', action='store_true', help='repeat every 0.5 s')
    p = sub.add_parser('ranges')
    p.add_argument('--watch', action='store_true', help='repeat as fast as the link allows')
    p.add_argument('--csv', help='also write every reading to this CSV file')
    p = sub.add_parser('diag')
    p.add_argument('--seconds', type=int, default=20, help='collection time (default 20)')
    sub.add_parser('land')
    sub.add_parser('estop')
    p = sub.add_parser('monitor')
    p.add_argument('--deadman', action='store_true',
                   help='also send the supervisor emergency-stop watchdog: motors stop if the link is lost')
    sub.add_parser('packets')
    p = sub.add_parser('selftest')
    p.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.cmd == 'packets':
        return cmd_packets(args)
    if args.cmd == 'selftest':
        return cmd_selftest(args)

    need_bleak()
    handlers = {'scan': cmd_scan, 'status': cmd_status, 'ranges': cmd_ranges, 'diag': cmd_diag,
                'land': cmd_land, 'estop': cmd_estop, 'monitor': cmd_monitor}
    asyncio.run(handlers[args.cmd](args))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(1)
