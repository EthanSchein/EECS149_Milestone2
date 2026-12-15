#!/usr/bin/env python3
"""Bluetooth LE client for the InspectionDrone app (no Crazyradio needed).

Talks to the Crazyflie's nRF51 over Bluetooth LE from a Mac, with Bleak:

    python3 ahover_ble.py scan                       # find the drone
    python3 ahover_ble.py status [--watch]           # app state, height, battery
    python3 ahover_ble.py insp [--watch] [--csv F]   # the contracts: mode, margins, commands, monitors
    python3 ahover_ble.py live [--csv F] [--hz 5]    # every sensor and the core's view, as in the flight log
    python3 ahover_ble.py ranges [--watch] [--csv F] # six distances + validity
    python3 ahover_ble.py console                    # the firmware's console text (mode changes, verdict, ...)
    python3 ahover_ble.py log [--csv F] [--raw F]    # download the flight log after landing
    python3 ahover_ble.py diag [--seconds 20]        # which sensor fails the clearance, and why
    python3 ahover_ble.py land                       # make the core land / cancel start
    python3 ahover_ble.py estop                      # EMERGENCY STOP (motors off, latched)
    python3 ahover_ble.py monitor [--deadman]        # live status + contracts + ranges; the flight console:
                                                     #   s = start a mission, l = land, SPACE = estop, d = log
    python3 ahover_ble.py packets                    # byte values for a phone BLE app
    python3 ahover_ble.py selftest --sample-dir ../test/build

Missions are started from `monitor` with the s key (START, ahover_start.h).
Everything else here only watches or stops. All control, all contract
evaluation and the decision whether a start is allowed run on the drone: once
a mission has started, losing the connection changes nothing onboard. After a
mission the drone returns to IDLE by itself and the next s starts the next
mission, in the same connection (press d first to keep the finished one's log:
the next mission overwrites it).

How the link works (nRF51 firmware 2022.03, src/ble/ble_crazyflies.c):

  * The drone offers three characteristics. "crtp" (...0202) takes a whole CRTP
    packet per write and notifies each packet coming back CUT TO 20 BYTES.
    "crtpdown" (...0204) notifies every packet complete, in one or two
    segments. "crtpup" (...0203) takes segmented writes without acknowledgement.
    This tool writes to "crtp" and listens on "crtpdown", so it can use the
    firmware's own protocols at full packet size: its memory-read service
    (CRTP port 4) for the flight log, and its console (port 0). --legacy
    listens on "crtp" instead, with smaller pieces.
  * The drone sends one packet down for each packet it receives, never on its
    own, so this tool polls with the CRTP null packet 0xFF. Expect 15-30
    packets a second: the live view is a few Hz, a log download takes about
    half a minute.
  * Console text queues up on the drone while nobody listens (up to 200
    packets). After connecting, that backlog comes out first; this tool skips
    through it (`console` prints it).
  * The radio transmits at -16 dBm. That is a few metres, less through a body:
    keep the Mac close, and do not rely on this link at the far end of a long
    wall. (The emergency stop needs the link too.)

Safety properties of this tool:
  * It never sends setpoints, arming, high-level commands or parameter writes.
    Only: requests to the app on the CRTP app channel (header 0xD2: STATUS,
    LAND, RANGES, STATS, STATS_RESET, INSP, LIVE, START), reads of the app's log
    memory (port 4), the firmware supervisor's emergency stop (0x91 0x03), the
    optional emergency-stop watchdog (0x91 0x04, --deadman only) and the null
    packet.
  * START (monitor, key s) only asks. The drone accepts it only in IDLE, with
    every preflight gate check passing, and only with the start token of the
    status this tool last showed (so never from before the last mission ended
    or a reboot); then the unchanged preflight sequence runs: 5 s countdown
    (l cancels), Kalman reset, convergence, final checks, arming. The request
    is repeated until answered; a repeat of the same key press never starts a
    second mission. There is no `start` command outside `monitor`: a mission
    can only be started with the emergency stop under the operator's finger.
  * The emergency stop is handled by the firmware supervisor, not by the app,
    so it works even if the app has stopped running. It is latching: the drone
    must be power-cycled afterwards. In `monitor` the SPACE key is acted on at
    once, whatever the display is waiting for.
  * The log's records cannot be read while the drone is flying (the firmware
    refuses), so a download can never load the drone in the air.
  * Do NOT connect the official Crazyflie phone apps: they stream joystick
    setpoints. On the ground that blocks the start; in flight the app's own
    setpoints outrank them, so they are ignored.

Notes:
  * Bluetooth commands are ignored while a USB client (cfclient/cflib) has the
    USB link open; unplug USB when using BLE.
  * Only one Bluetooth central can be connected at a time (Mac OR phone).
  * macOS asks for Bluetooth permission for the terminal app on first use.

Requires: python3 -m pip install bleak
"""

import argparse
import asyncio
import collections
import csv
import os
import random
import re
import struct
import sys
import time

SERVICE_UUID = '00000201-1c7f-4f9e-947b-43b7c00a9a08'
CRTP_UUID = '00000202-1c7f-4f9e-947b-43b7c00a9a08'       # whole packets up; packets down cut to 20 bytes
CRTPUP_UUID = '00000203-1c7f-4f9e-947b-43b7c00a9a08'     # segmented packets up, no acknowledgement
CRTPDOWN_UUID = '00000204-1c7f-4f9e-947b-43b7c00a9a08'   # complete packets down, in segments

# CRTP packets (first byte = CRTP header: port << 4 | channel)
PKT_NULL = bytes([0xFF])                    # port 15 ch 3: ignored, lets replies out
PKT_ESTOP = bytes([0x91, 0x03])             # supervisor (port 9) command ch 1: emergency stop
PKT_ESTOP_WATCHDOG = bytes([0x91, 0x04])    # supervisor: emergency-stop watchdog keepalive
APP_HEADER = 0xD2                           # platform (port 13) ch 2: app channel
MAGIC = 0x41
CMD_STATUS, CMD_LAND, CMD_RANGES, CMD_STATS, CMD_STATS_RESET, CMD_INSP, CMD_LIVE, CMD_START = range(1, 9)
PKT_STATUS = bytes([APP_HEADER, MAGIC, CMD_STATUS])
PKT_LAND = bytes([APP_HEADER, MAGIC, CMD_LAND])
PKT_RANGES = bytes([APP_HEADER, MAGIC, CMD_RANGES])
PKT_STATS_RESET = bytes([APP_HEADER, MAGIC, CMD_STATS_RESET])
PKT_INSP = bytes([APP_HEADER, MAGIC, CMD_INSP])

# The firmware's memory service (src/modules/src/crtp_mem.c)
CONSOLE_HEADER = 0x00                       # port 0 ch 0: console text
MEM_SETTINGS = 0x40                         # port 4 ch 0
MEM_READ = 0x41                             # port 4 ch 1
MEM_CMD_GET_NBR, MEM_CMD_GET_INFO = 1, 2
MEM_TYPE_APP = 0x18

# Largest piece that fits one packet on each characteristic.
MODE_FULL, MODE_LEGACY = 'crtpdown', 'crtp'
MEM_CHUNK = {MODE_FULL: 24, MODE_LEGACY: 13}       # reply = header + 6 + data: 31 / 20 bytes
LIVE_CHUNK = {MODE_FULL: 26, MODE_LEGACY: 15}      # reply = header + 4 + data: 31 / 20 bytes

STATUS_FMT = '<BBBBBBBhHIHH'                # ahoverStatus_t encoding, 19 bytes
START_FMT = '<BBBBBBI'                      # ahoverStartReply_t encoding, 10 bytes
RANGES_FMT = '<BBBBBBB6H'                   # ahoverRanges_t encoding, 19 bytes
STATS_FMT = '<BBB8H'                        # ahoverRangeStatMsg_t encoding, 19 bytes
INSP_FMT = '<BBBBhhbbBBBBBBBh'              # ahoverInspMsg_t encoding, 19 bytes
for _fmt in (STATUS_FMT, RANGES_FMT, STATS_FMT, INSP_FMT):
    assert struct.calcsize(_fmt) == 19
assert struct.calcsize(START_FMT) == 10

NO_TARGET_MM = 32767
STAT_NONE = 0xFFFF
DIRS = ['front', 'back', 'left', 'right', 'up', 'down']
DIR_LETTERS = 'FBLRUD'
FLAG_NAMES = ['flightImage', 'ready', 'recording', 'usbPower', 'externalSetpoint', 'watchdog', 'armed',
              'horizDiag']
PF_PHASES = ['countdown', 'estimatorReset', 'converge', 'arm']

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ahover_download_log as dl  # noqa: E402  (stdlib only)
from ahover_download_log import (INSP_FLAG_NAMES, INSP_MODE_NONE, MODE_NAMES, load_names,  # noqa: E402
                                 mode_name, monitor_names)

STATE_NAMES, REASON_NAMES = load_names()
VERDICT_NAMES = ['-', 'PASS', 'INCOMPLETE', 'ASSUMPTION VIOLATED', 'FAIL']   # ahoverVerdict_t, on sensed data
FLYING_STATES = ('FLIGHT', 'TOUCHDOWN')


def load_check_names():
    """AHOVER_PF_* bit names from src/ahover_safety.h (single source of truth)."""
    try:
        with open(os.path.join(HERE, '..', 'src', 'ahover_safety.h'), encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return {}
    return {int(bit): n for n, bit in re.findall(r'#define\s+AHOVER_PF_(\w+)\s+\(1u << (\d+)\)', text)}


CHECK_NAMES = load_check_names()
CHECK_BITS = {n: 1 << i for i, n in CHECK_NAMES.items()}


def load_start_results():
    """[(NAME, text)] of the START results, from AHOVER_START_RESULT_LIST in
    src/ahover_start.h (single source of truth; the code is the index)."""
    try:
        with open(os.path.join(HERE, '..', 'src', 'ahover_start.h'), encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return []
    return re.findall(r'X\((\w+),\s*"([^"]*)"\)', text)


START_RESULTS = load_start_results()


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
    st = dict(zip(['magic', 'cmd', 'state', 'reason', 'pf_phase', 'token', 'flags', 'z_cm', 'vbat_mv',
                   'pf_failed', 'rec_count', 'air_ds'], f))
    st['flag_list'] = [n for i, n in enumerate(FLAG_NAMES) if st['flags'] & (1 << i)]
    return st


def decode_start(packet):
    f = _payload(packet, CMD_START, START_FMT)
    if f is None:
        return None
    rep = dict(zip(['magic', 'cmd', 'nonce', 'result', 'state', 'token', 'failed'], f))
    rep['result_name'] = START_RESULTS[rep['result']][0] if rep['result'] < len(START_RESULTS) else str(rep['result'])
    return rep


def format_start(rep):
    """One line for a START reply."""
    i = rep['result']
    line = 'START %s' % (START_RESULTS[i][1] if i < len(START_RESULTS) else 'result %d' % i)
    if rep['result_name'] == 'CHECKS':
        line += ': %s' % ','.join(check_list(rep['failed']))
    elif rep['result_name'] == 'STATE':
        line += ' (it is in %s)' % name(STATE_NAMES, rep['state'])
    elif rep['result_name'] == 'TOKEN':
        line += '; press s again'
    return line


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


def decode_insp(packet):
    f = _payload(packet, CMD_INSP, INSP_FMT)
    if f is None:
        return None
    m = dict(zip(['magic', 'cmd', 'mode', 'flags', 'wall_mm', 'floor_mm', 'wall_cmd_cmps', 'floor_cmd_cmps',
                  'mon_wall', 'mon_floor', 'verdict', 'retreats', 'hovers', 'inc_wall', 'inc_floor', 'x_cm'], f))
    for i, n in enumerate(INSP_FLAG_NAMES):
        m[n] = bool(m['flags'] & (1 << i))
    return m


def decode_live(packet):
    """One piece of the latest log record: {'seq', 'offset', 'data'}."""
    if len(packet) < 5 or packet[0] != APP_HEADER or packet[1] != MAGIC or packet[2] != (0x80 | CMD_LIVE):
        return None
    return {'seq': packet[3], 'offset': packet[4], 'data': bytes(packet[5:])}


def assemble_live(pieces, size, chunk):
    """Put the pieces of one snapshot together. @p pieces: {seq: {offset: data}}.
    Returns the record, or None while no snapshot is complete. Pieces of
    different snapshots are never mixed: every reply names its snapshot."""
    offsets = range(0, size, chunk)
    for seq in sorted(pieces, reverse=True):
        parts = pieces[seq]
        if all(o in parts for o in offsets):
            raw = b''.join(parts[o] for o in offsets)
            if len(raw) == size:
                return raw
    return None


def format_live(row):
    """One line per record: the same values as a row of the downloaded log."""
    def f(key, spec='%5.2f', none='  -  '):
        v = row.get(key, '')
        return none if v == '' else spec % v

    def margin(ch):
        v = row.get(ch + '_margin', '')
        if v == '':
            return '   -  '
        return '%5.2f%s' % (v, ' ' if row.get(ch + '_valid') == 1 else '!')

    label = row['mode'] or ('preview' if row.get('preview') == 1 else row['state'])
    line = '%-9s x %s y %s z %s  v %s %s %s  rpy %s %s %s' % (
        label, f('x_m'), f('y_m'), f('z_m'), f('vx_mps'), f('vy_body_mps'), f('vz_mps'),
        f('roll_deg', '%5.1f'), f('pitch_deg', '%5.1f'), f('yaw_deg', '%5.1f'))
    line += '  wall %s cmd %s  floor %s cmd %s' % (margin('wall'), f('wall_cmd', '%+.2f', '  -  '),
                                                  margin('floor'), f('floor_cmd', '%+.2f', '  -  '))
    if row.get('vx_out', '') != '':
        line += '  out %s %s %s' % (f('vx_out', '%+.2f'), f('vy_out', '%+.2f'), f('vz_out', '%+.2f'))
    line += '  age %s/%s ms  squal %s  %s V' % (f('wall_age_ms', '%3d', '  -'), f('floor_age_ms', '%3d', '  -'),
                                              f('flow_squal', '%3d'), f('vbat_v', '%.2f'))
    broken = [n + ':' + row[k] for n, k in (('wall', 'mon_wall'), ('floor', 'mon_floor')) if row.get(k)]
    if broken:
        line += '  ' + ' '.join(broken) + ' VIOLATED'
    return line


def format_insp(m):
    """e.g.  GOVERNED  wall 0.612 m cmd +0.11  floor 0.498 m cmd +0.00  x 1.23 m  A9 ok  monitors ok"""
    def margin(mm, valid):
        return '%6.3f m%s' % (mm / 1000.0, ' ' if valid else '!')      # ! = invalid: not to be trusted

    label = 'preview' if m['preview'] else (mode_name(m['mode']) or 'idle')
    line = '%-8s wall %s cmd %+.2f  floor %s cmd %+.2f' % (
        label, margin(m['wall_mm'], m['wall_valid']), m['wall_cmd_cmps'] / 100.0,
        margin(m['floor_mm'], m['floor_valid']), m['floor_cmd_cmps'] / 100.0)
    if not m['preview'] and m['mode'] != INSP_MODE_NONE:
        line += '  x %5.2f m' % (m['x_cm'] / 100.0)
        if m['a9_checked']:
            line += '  A9 %s' % ('ok' if m['a9_ok'] else 'FAILED')
        if m['a6_violated']:
            line += '  A6 VIOLATED'
        if m['land_req']:
            line += '  [landing requested]'
        if m['motors_off']:
            line += '  [motors off]'
    broken = [('wall:' + monitor_names(m['mon_wall'])) if m['mon_wall'] else '',
              ('floor:' + monitor_names(m['mon_floor'])) if m['mon_floor'] else '']
    broken = [b for b in broken if b]
    # The monitor and counter fields keep the last flight's values on the ground.
    line += '  monitors %s' % (' '.join(broken) + ' VIOLATED' if broken else 'ok')
    if m['retreats'] or m['hovers'] or m['inc_wall'] or m['inc_floor']:
        line += '  retreat x%d hover x%d invalid steps %d/%d' % (m['retreats'], m['hovers'], m['inc_wall'],
                                                               m['inc_floor'])
    if m['verdict']:
        line += '  last flight: %s' % name(VERDICT_NAMES, m['verdict'])
    return line


def format_status(st):
    line = '%-9s z=%5.2f m  vbat=%4.2f V  rec=%3d  air=%5.1f s' % (
        name(STATE_NAMES, st['state']), st['z_cm'] / 100.0, st['vbat_mv'] / 1000.0,
        st['rec_count'], st['air_ds'] / 10.0)
    if st['state'] == 2:  # PREFLIGHT
        line += '  phase=%s' % name(PF_PHASES, st['pf_phase'])
    if st['state'] == 1:  # IDLE
        line += '  READY: press s' if st['flags'] & 0x02 else '  not ready'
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
# Transport
# --------------------------------------------------------------------------

class Reassembler:
    """Whole CRTP packets from the segments notified on "crtpdown".

    nRF51 firmware, bleCrazyfliesSendPacket(): a packet of n bytes is sent as
        [0x80 | pid << 5 | (n - 1)] + its first 19 bytes
        [pid << 5] + the rest                       (only if n > 19)
    with a 2-bit pid that changes with every packet. The nRF51 does not check
    whether a notification could be queued, so either half can go missing.
    """

    def __init__(self):
        self.pid = None
        self.length = 0
        self.head = b''
        self.dropped = 0

    def feed(self, seg):
        if not seg:
            return None
        ctrl = seg[0]
        if ctrl & 0x80:                                 # first (or only) segment
            if self.pid is not None:
                self.dropped += 1                       # the previous packet never got its second half
            self.pid = None
            length = (ctrl & 0x1F) + 1
            body = bytes(seg[1:])
            if length <= 19:
                if len(body) < length:
                    self.dropped += 1
                    return None
                return body[:length]
            if len(body) < 19:
                self.dropped += 1
                return None
            self.pid, self.length, self.head = ctrl & 0x60, length, body[:19]
            return None
        if self.pid is None or (ctrl & 0x60) != self.pid:
            self.dropped += 1                           # a second half without its first
            return None
        rest = bytes(seg[1:1 + self.length - 19])
        self.pid = None
        if len(rest) != self.length - 19:
            self.dropped += 1
            return None
        return self.head + rest


def segment_up(packet):
    """A short packet as one "crtpup" segment (same format, uplink)."""
    assert 1 <= len(packet) <= 19
    return bytes([0x80 | (len(packet) - 1)]) + bytes(packet)


class ConsoleBuffer:
    """Console text (CRTP port 0) reassembled into lines."""

    def __init__(self, keep=400):
        self.partial = ''
        self.lines = collections.deque(maxlen=keep)
        self.total = 0
        self.on_line = None
        self.log = None                                 # open text file: every line also goes there

    def feed(self, data):
        self.partial += bytes(data).decode('ascii', errors='replace').replace('\x00', '')
        while '\n' in self.partial:
            line, self.partial = self.partial.split('\n', 1)
            self._emit(line.rstrip('\r'))
        if len(self.partial) > 300:                     # text without a line end: do not grow for ever
            self._emit(self.partial)
            self.partial = ''

    def _emit(self, line):
        self.total += 1
        self.lines.append(line)
        if self.log:
            self.log.write('%s %s\n' % (time.strftime('%H:%M:%S'), line))
            self.log.flush()
        if self.on_line:
            self.on_line(line)

    def last(self):
        return self.lines[-1] if self.lines else ''


class MemReadError(RuntimeError):
    """The drone answered a memory read with an error status."""


class BleakRadio:
    """The nRF51's Crazyflie service through Bleak."""

    def __init__(self, client):
        self.client = client
        services = client.services
        self.crtp = services.get_characteristic(CRTP_UUID)
        self.up = services.get_characteristic(CRTPUP_UUID)
        self.down = services.get_characteristic(CRTPDOWN_UUID)
        if self.crtp is None:
            raise RuntimeError('this device has no Crazyflie CRTP characteristic')

    @property
    def has_down(self):
        return self.down is not None and 'notify' in self.down.properties

    @property
    def has_up(self):
        return self.up is not None and 'write-without-response' in self.up.properties

    async def notify_down(self, callback):
        await self.client.start_notify(self.down, lambda _s, data: callback(bytes(data)))

    async def stop_notify_down(self):
        await self.client.stop_notify(self.down)

    async def notify_crtp(self, callback):
        await self.client.start_notify(self.crtp, lambda _s, data: callback(bytes(data)))

    async def write_crtp(self, data):
        await self.client.write_gatt_char(self.crtp, bytes(data), response=True)

    async def write_up(self, data):
        await self.client.write_gatt_char(self.up, bytes(data), response=False)


class CrazyflieLink:
    """CRTP packets to the drone and back, over a radio (BleakRadio, or the
    simulated drone of the self-test)."""

    def __init__(self, radio):
        self.radio = radio
        self.mode = None
        self.rx = asyncio.Queue()
        self.rx_count = 0                   # packets received (console included)
        self.tx_count = 0
        self.console = ConsoleBuffer()
        self.reasm = Reassembler()
        self.poll_wait = 0.06               # how long to wait for the packet a poll lets out
        self.resend_polls = 8               # ask again after this many polls without the reply
        self.patience = 1.0                 # scales the reply timeouts (the self-test shortens them)
        self._rx_event = asyncio.Event()
        self._tx_lock = asyncio.Lock()      # one acknowledged write at a time (CoreBluetooth keeps one future per characteristic)
        self._req_lock = asyncio.Lock()     # one request/reply exchange at a time

    # ---- set-up ----

    async def start(self, legacy=False):
        if self.radio.has_down and not legacy:
            await self.radio.notify_down(self._on_down)
            self.mode = MODE_FULL
        else:
            await self.radio.notify_crtp(self._on_crtp)
            self.mode = MODE_LEGACY

    async def use_legacy(self):
        """Listen on "crtp" instead (packets cut to 20 bytes)."""
        if self.mode == MODE_LEGACY:
            return
        await self.radio.notify_crtp(self._on_crtp)
        try:
            await self.radio.stop_notify_down()
        except Exception:                   # noqa: BLE001  (nothing depends on it)
            pass
        self.mode = MODE_LEGACY

    def describe(self):
        if self.mode == MODE_FULL:
            return 'full-size packets on "crtpdown"'
        return 'packets cut to 20 bytes on "crtp": smaller pieces, console text incomplete'

    async def settle(self, report=None):
        """Get past what the drone queued before the connection, and make sure
        packets come back at all. Returns the number of packets skipped."""
        skipped = await self.drain()
        if self.mode == MODE_FULL and self.rx_count == 0:
            # Nothing at all on "crtpdown": is it this characteristic, or is nobody answering?
            if await self.status() is None and self.rx_count == 0:
                await self.use_legacy()
                if report:
                    report('nothing arrives on "crtpdown"; listening on "crtp" instead (%s)' % self.describe())
                skipped += await self.drain()
        if skipped and report:
            report('skipped %d packets the drone had queued before the connection (%d lines of console text; '
                   '`console` prints them)' % (skipped, self.console.total))
        return skipped

    # ---- packets ----

    def _on_down(self, segment):
        packet = self.reasm.feed(segment)
        if packet is not None:
            self._deliver(packet)

    def _on_crtp(self, packet):
        self._deliver(bytes(packet))

    def _deliver(self, packet):
        if not packet:
            return
        self.rx_count += 1
        self._rx_event.set()
        if (packet[0] & 0xF3) == CONSOLE_HEADER:
            self.console.feed(packet[1:])
        elif (packet[0] & 0xF3) != 0xF3:    # (null packets carry nothing)
            self.rx.put_nowait(packet)

    async def send(self, packet):
        async with self._tx_lock:
            await self.radio.write_crtp(packet)
        self.tx_count += 1

    async def _wait_new(self, seen, timeout):
        """Wait until a packet beyond number @p seen has arrived."""
        if self.rx_count != seen:
            return True
        self._rx_event.clear()
        if self.rx_count != seen:
            return True
        try:
            await asyncio.wait_for(self._rx_event.wait(), timeout)
        except asyncio.TimeoutError:
            pass
        return self.rx_count != seen

    def _discard(self):
        while not self.rx.empty():
            self.rx.get_nowait()

    async def drain(self, quiet_polls=3, limit=600):
        """Poll until nothing comes back: the drone only sends a packet when it
        receives one, so whatever it queued (console text, mostly) has to be
        pulled out one poll at a time before fresh replies can follow."""
        async with self._req_lock:
            start, quiet, polls = self.rx_count, 0, 0
            while quiet < quiet_polls and polls < limit:
                seen = self.rx_count
                await self.send(PKT_NULL)
                polls += 1
                quiet = 0 if await self._wait_new(seen, 2 * self.poll_wait) else quiet + 1
            self._discard()
            return self.rx_count - start

    async def request(self, packet, match, timeout=1.5):
        """Send a request, then poll with null packets until a matching reply.
        All requests of this tool can be repeated without harm, and are: the
        drone drops a reply when its queue is full, and the nRF51 drops a
        notification it cannot queue."""
        async with self._req_lock:
            self._discard()
            await self.send(packet)
            deadline = time.monotonic() + timeout * self.patience
            polls = 0
            while True:
                while not self.rx.empty():
                    result = match(self.rx.get_nowait())
                    if result is not None:
                        return result
                if time.monotonic() >= deadline:
                    return None
                if polls and polls % self.resend_polls == 0:
                    await self.send(packet)
                seen = self.rx_count
                await self.send(PKT_NULL)
                polls += 1
                await self._wait_new(seen, self.poll_wait)

    # ---- the app's requests ----

    async def status(self):
        return await self.request(PKT_STATUS, decode_status)

    async def insp(self):
        return await self.request(PKT_INSP, decode_insp)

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
        """Ask the core to land (or cancel the start); returns the state the app was in, or None."""
        def is_ack(data):
            if len(data) >= 4 and data[0] == APP_HEADER and data[1] == MAGIC and data[2] == (0x80 | CMD_LAND):
                return data[3]
            return None
        for _ in range(3):
            state = await self.request(PKT_LAND, is_ack, timeout=0.5)
            if state is not None:
                return state
        return None

    async def request_start(self, token, nonce, timeout=2.5):
        """Ask the drone to start a mission (ahover_start.h). @p token is the
        start token of the latest status, @p nonce is new for each key press.
        Returns the drone's decision (decode_start), a PENDING reply if no
        decision came back, or None if nothing came back.

        The request is repeated until an answer arrives, like every request of
        this tool: the drone answers a repeat (same token and nonce) with its
        first answer and does nothing else, so one call starts at most one
        mission. The drone decides alone, with its own preflight checks."""
        seen = {}

        def match(data):
            rep = decode_start(data)
            if rep is None or rep['nonce'] != nonce:
                return None
            if rep['result_name'] == 'PENDING':     # not decided in time: ask again (a repeat is harmless)
                seen['pending'] = rep
                return None
            return rep
        rep = await self.request(bytes([APP_HEADER, MAGIC, CMD_START, token & 0xFF, nonce & 0xFF]), match, timeout)
        return rep if rep is not None else seen.get('pending')

    async def land_now(self):
        """The land request without waiting for anything."""
        for _ in range(2):
            await self.send(PKT_LAND)

    async def estop(self):
        """Emergency stop, by both ways in: the unacknowledged characteristic
        first (nothing to wait for), then the acknowledged one."""
        if self.radio.has_up:
            try:
                for _ in range(2):
                    await asyncio.wait_for(self.radio.write_up(segment_up(PKT_ESTOP)), 0.3)
            except Exception:               # noqa: BLE001  (the acknowledged writes below must still go out)
                pass
        for _ in range(3):
            await self.send(PKT_ESTOP)
            await asyncio.sleep(0.02)

    async def live_record(self, timeout=1.0):
        """The latest log record as one consistent snapshot (72 bytes), or None."""
        size, chunk = dl.RECORD_SIZE, LIVE_CHUNK[self.mode]
        async with self._req_lock:
            self._discard()
            for offset in range(0, size, chunk):        # offset 0 first: it takes the snapshot
                await self.send(bytes([APP_HEADER, MAGIC, CMD_LIVE, offset, chunk]))
            pieces = {}
            deadline = time.monotonic() + timeout * self.patience
            while True:
                while not self.rx.empty():
                    piece = decode_live(self.rx.get_nowait())
                    if piece is not None:
                        pieces.setdefault(piece['seq'], {})[piece['offset']] = piece['data']
                raw = assemble_live(pieces, size, chunk)
                if raw is not None or time.monotonic() >= deadline:
                    return raw
                seen = self.rx_count
                await self.send(PKT_NULL)
                await self._wait_new(seen, self.poll_wait)

    # ---- the firmware's memory service ----

    async def find_app_memory(self):
        """(id, size) of the app's memory: the flight log image.

        Only ids below the count the drone itself reports are ever used, here
        and in mem_read(): the firmware ASSERTs (stops the motors and reboots)
        on a memory request with an id it does not have."""
        def nbr(p):
            ok = len(p) >= 3 and (p[0] & 0xF3) == MEM_SETTINGS and p[1] == MEM_CMD_GET_NBR
            return p[2] if ok else None

        count = await self.request(bytes([MEM_SETTINGS, MEM_CMD_GET_NBR]), nbr, timeout=3.0)
        if count is None:
            raise RuntimeError('no reply from the drone\'s memory service')
        for mem_id in range(count):
            def info(p, mem_id=mem_id):
                ok = (len(p) >= 8 and (p[0] & 0xF3) == MEM_SETTINGS and p[1] == MEM_CMD_GET_INFO
                      and p[2] == mem_id)
                return (p[3], int.from_bytes(p[4:8], 'little')) if ok else None

            found = await self.request(bytes([MEM_SETTINGS, MEM_CMD_GET_INFO, mem_id]), info, timeout=3.0)
            if found is not None and found[0] == MEM_TYPE_APP:
                return mem_id, found[1]
        return None

    async def mem_read(self, mem_id, addr, length, progress=None, passes=8):
        """Read @p length bytes at @p addr. The requests are sent one after the
        other without waiting for each reply; every reply names its address, so
        lost ones are simply asked for again."""
        chunk = MEM_CHUNK[self.mode]
        want = collections.OrderedDict((a, min(chunk, addr + length - a)) for a in range(addr, addr + length, chunk))
        got = {}

        def absorb():
            while not self.rx.empty():
                p = self.rx.get_nowait()
                if len(p) < 7 or (p[0] & 0xF3) != MEM_READ or p[1] != mem_id:
                    continue
                a = int.from_bytes(p[2:6], 'little')
                if a not in want:
                    continue
                if p[6] != 0:
                    raise MemReadError('the drone refused to read %d bytes at offset %d (status %d)'
                                       % (want[a], a, p[6]))
                if len(p) - 7 == want[a]:
                    got[a] = bytes(p[7:])

        async with self._req_lock:
            self._discard()
            for _ in range(passes):
                missing = [a for a in want if a not in got]
                if not missing:
                    break
                for a in missing:
                    await self.send(bytes([MEM_READ, mem_id]) + a.to_bytes(4, 'little') + bytes([want[a]]))
                    absorb()
                    if progress:
                        progress(len(got), len(want))
                # Each packet sent lets one packet out, and console text shares
                # the queue: the last replies need a few more polls.
                quiet = 0
                while len(got) < len(want) and quiet < 4:
                    seen = self.rx_count
                    await self.send(PKT_NULL)
                    quiet = 0 if await self._wait_new(seen, 2 * self.poll_wait) else quiet + 1
                    absorb()
                if progress:
                    progress(len(got), len(want))
        missing = [a for a in want if a not in got]
        if missing:
            raise RuntimeError('%d of %d pieces never arrived (out of range, or another client connected?)'
                               % (len(missing), len(want)))
        return b''.join(got[a] for a in want)


async def download_log(link, progress=None, wait_recording_s=6.0):
    """The flight log image, as ahover_download_log.py reads it over USB.
    Returns (image, header). Only the slots that hold records are fetched."""
    mem = await link.find_app_memory()
    if mem is None:
        raise RuntimeError('the drone lists no app memory: is the InspectionDrone firmware (cf2_insp_*.bin) flashed?')
    mem_id, size = mem

    # The log is frozen 2 s after the session ends; give it that time.
    deadline = time.monotonic() + wait_recording_s
    while True:
        prefix = await link.mem_read(mem_id, 0, dl.PREFIX_SIZE)
        h = dl.parse_header(prefix)
        if not h['recording'] or time.monotonic() >= deadline:
            break
        await asyncio.sleep(0.5)

    prefix = prefix[:h['header_size']]                # an older (version 2) log has a shorter prefix
    total = h['header_size'] + h['capacity'] * h['record_size']
    if size < total:
        raise RuntimeError('the app memory is %d bytes, its header describes %d' % (size, total))
    used = dl.used_record_bytes(h)
    body = await link.mem_read(mem_id, h['header_size'], used, progress) if used else b''

    # Has it changed meanwhile?
    after = dl.parse_header(await link.mem_read(mem_id, 0, dl.HEADER_SIZE))
    if any(after[k] != h[k] for k in ('total_written', 'session_start_ms', 'count', 'oldest_index')):
        raise RuntimeError('the log changed during the download (still recording, or a new session started). '
                           'Wait for the DONE pattern (green double blink) and run the command again.')
    return prefix + body + bytes(total - len(prefix) - len(body)), h


# --------------------------------------------------------------------------
# A simulated drone, for the self-test
# --------------------------------------------------------------------------

class SimDrone:
    """The drone's end of the link, as a radio for CrazyflieLink.

    Modelled on the sources, where the behaviour that shapes this tool comes
    from:
      nRF51 2022.03  ble_crazyflies.c  three characteristics; every packet down
                                       is notified cut to 20 bytes on "crtp"
                                       and in segments on "crtpdown"; no check
                                       that a notification could be queued
                     main.c            one packet up at a time
      STM32          radiolink.c       one packet down for each packet up
                     crtp.c            transmit queue of 200 packets
                     console.c, app_channel.c   sends that never wait: dropped
                                       when the queue is full
                     crtp_mem.c        memory replies wait for room instead
      app            ahover_link.c, ahover_datalog.c
    """

    TX_QUEUE = 200

    def __init__(self, image, seed=1):
        self.image = bytes(image)
        self.mems = [(0x00, 8192), (0x01, 112), (0x01, 112), (MEM_TYPE_APP, len(self.image)), (0x14, 3200)]
        self.state = 5                          # DONE
        self.txq = collections.deque()
        self.mem_waiting = collections.deque()
        self.sub_down = None
        self.sub_crtp = None
        self.has_down = True
        self.has_up = True
        self.down_mute = False                  # "crtpdown" present but silent
        self.loss = 0.0                         # share of notifications that do not make it
        self.rng = random.Random(seed)
        self.pid = 0
        self.slot_free = True
        self.in_write = False
        self.uplink = 0
        self.estops = 0
        self.lands = 0
        self.watchdogs = 0
        self.live_seq = 0
        self.live_latched = bytes(dl.RECORD_SIZE)
        self.live_next = lambda: bytes(dl.RECORD_SIZE)
        self.chatter = None                     # called on every packet up: firmware printing meanwhile
        self.status_fields = dict(reason=1, pf_phase=3, flags=0x01, z_cm=1, vbat_mv=3900,
                                  pf_failed=0, rec_count=0, air_ds=0)
        # START, as ahover_start.c decides it (the request's age is not modelled)
        self.token = 0x15
        self.start_failed = 0                   # AHOVER_PF_* bits failing
        self.start_slow = 0                     # answer this many requests PENDING first: a busy flight task
        self.start_drop = 0                     # drop this many START replies (app channel queue full)
        self.start_history = collections.deque(maxlen=4)
        self.starts = 0                         # missions begun
        self.start_requests = 0
        self.insp_packet = None
        self.ranges_packet = None

    # ---- radio interface ----

    async def notify_down(self, callback):
        self.sub_down = callback

    async def stop_notify_down(self):
        self.sub_down = None

    async def notify_crtp(self, callback):
        self.sub_crtp = callback

    async def write_crtp(self, data):
        # Acknowledged writes: one at a time on the air, and the tool must not overlap them either.
        assert not self.in_write, 'two acknowledged writes at once'
        self.in_write = True
        try:
            await asyncio.sleep(0)
            assert 1 <= len(data) <= 20, 'a write to "crtp" is one packet of at most 20 bytes'
            self.slot_free = True               # a new connection event
            self._stm32_receive(bytes(data))
        finally:
            self.in_write = False

    async def write_up(self, data):
        ctrl = data[0]
        assert ctrl & 0x80 and (ctrl & 0x1F) + 1 == len(data) - 1 <= 19
        if self.slot_free:                      # the nRF51 holds one packet; a second in the same event is lost
            self.slot_free = False
            self._stm32_receive(bytes(data[1:]))

    # ---- nRF51: packet down ----

    def _notify(self, callback, data):
        if self.rng.random() >= self.loss:
            callback(data)

    def _nrf_send(self, packet):
        if self.sub_crtp:
            self._notify(self.sub_crtp, packet[:20])
        if self.sub_down and not self.down_mute:
            pid = (self.pid << 5) & 0x60
            self._notify(self.sub_down, bytes([0x80 | pid | ((len(packet) - 1) & 0x1F)]) + packet[:19])
            if len(packet) > 19:
                self._notify(self.sub_down, bytes([pid]) + packet[19:])
        self.pid += 1

    # ---- STM32: link and services ----

    def _queue(self, packet, wait=False):
        assert len(packet) <= 31
        if len(self.txq) < self.TX_QUEUE:
            self.txq.append(packet)
        elif wait:
            self.mem_waiting.append(packet)     # crtpSendPacketBlock: the memory task waits for room
        # else: dropped (crtpSendPacket with no wait)

    def print(self, text):
        """Console output of the firmware."""
        for i in range(0, len(text), 30):
            self._queue(bytes([CONSOLE_HEADER]) + text[i:i + 30].encode('ascii'))

    def _stm32_receive(self, packet):
        self.uplink += 1
        # "If a radio packet is received, one can be sent": what is at the head now, not the answer to this one.
        out = self.txq.popleft() if self.txq else None
        while self.mem_waiting and len(self.txq) < self.TX_QUEUE:
            self.txq.append(self.mem_waiting.popleft())
        if self.chatter:
            self.chatter(self)
        self._dispatch(packet)
        if out is not None:
            self._nrf_send(out)

    def _dispatch(self, p):
        header = p[0] & 0xF3
        if header == 0xF3:
            return                                              # null packet
        if p[:2] == PKT_ESTOP:
            self.estops += 1
        elif p[:2] == PKT_ESTOP_WATCHDOG:
            self.watchdogs += 1
        elif header == MEM_SETTINGS and len(p) >= 2:
            if p[1] == MEM_CMD_GET_NBR:
                self._queue(bytes([MEM_SETTINGS, MEM_CMD_GET_NBR, len(self.mems)]), wait=True)
            elif p[1] == MEM_CMD_GET_INFO and len(p) >= 3:
                # mem.c: ASSERT(memId < nrOfHandlers). A real drone reboots on this.
                assert p[2] < len(self.mems), 'memory info asked for an id the drone does not have'
                kind, size = self.mems[p[2]]
                self._queue(bytes([MEM_SETTINGS, MEM_CMD_GET_INFO, p[2], kind]) + size.to_bytes(4, 'little')
                            + bytes(12 if kind == 0x01 else 8), wait=True)
        elif header == MEM_READ and len(p) >= 7:
            self._mem_read(p[1], int.from_bytes(p[2:6], 'little'), p[6])
        elif header == APP_HEADER and len(p) >= 3 and p[1] == MAGIC:
            self._app(p)

    def _start(self, token, nonce):
        """(nonce, result, state, token, failed) for a START request."""
        results = [n for n, _ in START_RESULTS]
        if self.start_slow > 0:
            self.start_slow -= 1
            return nonce, results.index('PENDING'), self.state, self.token, 0
        for t, n, reply in self.start_history:
            if (t, n) == (token, nonce):
                return reply                    # a repeat: the first answer, nothing else
        failed = 0
        if STATE_NAMES[self.state] != 'IDLE':
            result = 'STATE'
        elif token != self.token:
            result = 'TOKEN'
        elif self.start_failed:
            result, failed = 'CHECKS', self.start_failed
        else:
            result = 'ACCEPTED'
            self.token = self.token % 255 + 1
            self.state = STATE_NAMES.index('PREFLIGHT')
            self.starts += 1
        reply = (nonce, results.index(result), self.state, self.token, failed)
        self.start_history.append((token, nonce, reply))
        return reply

    def _mem_read(self, mem_id, addr, length):
        reply = bytes([MEM_READ, mem_id]) + addr.to_bytes(4, 'little')
        assert mem_id < len(self.mems), 'memory read with an id the drone does not have'   # ASSERT, as above
        ok = self.mems[mem_id][0] == MEM_TYPE_APP
        ok = ok and length <= 24 and addr + length <= len(self.image)
        flying = STATE_NAMES[self.state] in FLYING_STATES
        if ok and flying and length and addr + length > dl.PREFIX_SIZE:
            ok = False                                          # ahover_datalog.c: no records while flying
        self._queue(reply + (bytes([0]) + self.image[addr:addr + length] if ok else bytes([5])), wait=True)

    def _app(self, p):
        cmd = p[2]
        if cmd == CMD_STATUS:
            f = self.status_fields
            self._queue(bytes([APP_HEADER]) + struct.pack(
                STATUS_FMT, MAGIC, 0x80 | CMD_STATUS, self.state, f['reason'], f['pf_phase'], self.token,
                f['flags'], f['z_cm'], f['vbat_mv'], f['pf_failed'], f['rec_count'], f['air_ds']))
        elif cmd == CMD_LAND:
            self.lands += 1
            self._queue(bytes([APP_HEADER, MAGIC, 0x80 | CMD_LAND, self.state]))
        elif cmd == CMD_START and len(p) >= 5:
            self.start_requests += 1
            reply = self._start(p[3], p[4])
            if self.start_drop > 0:
                self.start_drop -= 1
                return
            self._queue(bytes([APP_HEADER]) + struct.pack(START_FMT, MAGIC, 0x80 | CMD_START, *reply))
        elif cmd == CMD_INSP and self.insp_packet:
            self._queue(self.insp_packet)
        elif cmd == CMD_RANGES and self.ranges_packet:
            self._queue(self.ranges_packet)
        elif cmd == CMD_LIVE and len(p) >= 5:
            offset, want = p[3], p[4]
            if offset == 0:
                self.live_latched = self.live_next()
                self.live_seq = (self.live_seq + 1) & 0xFF
            data = self.live_latched[offset:offset + min(want, 26)]
            self._queue(bytes([APP_HEADER, MAGIC, 0x80 | CMD_LIVE, self.live_seq, offset]) + data)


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


async def with_link(args, body, settle=True):
    """Connect and run @p body. With @p settle the drone's backlog is skipped
    first (several seconds after a flight); the commands that must act at once
    (estop, land, monitor) do without."""
    from bleak import BleakClient
    dev = await find_device(args)
    print('connecting to %s (%s) ...' % (dev.name, dev.address))
    t0 = time.monotonic()
    async with BleakClient(dev) as client:
        link = CrazyflieLink(BleakRadio(client))
        await link.start(legacy=args.legacy)
        print('connected in %.1f s; %s' % (time.monotonic() - t0, link.describe()))
        if settle:
            await link.settle(report=print)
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


async def cmd_insp(args):
    async def body(link):
        writer, fh = None, None
        if args.csv:
            fh = open(args.csv, 'w', newline='')
            writer = csv.writer(fh)
            writer.writerow(['t_s', 'mode', 'wall_m', 'wall_valid', 'floor_m', 'floor_valid', 'wall_cmd',
                             'floor_cmd', 'x_m', 'mon_wall', 'mon_floor', 'preview'])
        t0 = time.monotonic()
        try:
            while True:
                m = await link.insp()
                if m is None:
                    print('no reply (app not running, older firmware, or USB link open?)')
                else:
                    print(format_insp(m))
                    if writer:
                        writer.writerow(['%.3f' % (time.monotonic() - t0), mode_name(m['mode']),
                                         m['wall_mm'] / 1000.0, int(m['wall_valid']), m['floor_mm'] / 1000.0,
                                         int(m['floor_valid']), m['wall_cmd_cmps'] / 100.0,
                                         m['floor_cmd_cmps'] / 100.0, m['x_cm'] / 100.0,
                                         monitor_names(m['mon_wall']), monitor_names(m['mon_floor']),
                                         int(m['preview'])])
                if not args.watch:
                    return
                await asyncio.sleep(0.2)
        finally:
            if fh:
                fh.close()
                print('wrote %s' % args.csv)
    await with_link(args, body)


async def cmd_live(args):
    """Every record the core produces that the link can carry: the same
    72 bytes as a row of the flight log, decoded the same way."""
    async def body(link):
        writer, fh = None, None
        columns = ['host_s'] + dl.CSV_COLUMNS
        if args.csv:
            fh = open(args.csv, 'w', newline='')
            writer = csv.DictWriter(fh, fieldnames=columns)
            writer.writeheader()
        period = 1.0 / max(0.5, min(args.hz, 10.0))
        t0 = time.monotonic()
        first_ms, last_ms, shown, misses = None, None, 0, 0
        try:
            while True:
                started = time.monotonic()
                raw = await link.live_record()
                if raw is None:
                    misses += 1
                    print('no reply (app not running, firmware without the live record, or out of range?)')
                else:
                    row = dl.decode_single_record(raw)
                    if row['time_ms'] == 0:
                        print('the drone has no record yet (still initialising)')
                    elif row['time_ms'] != last_ms:                 # the core steps at 10 Hz: skip repeats
                        last_ms = row['time_ms']
                        first_ms = last_ms if first_ms is None else first_ms
                        row['t_s'] = round((last_ms - first_ms) / 1000.0, 3)
                        row['host_s'] = round(time.monotonic() - t0, 3)
                        print('%7.1f s %s' % (row['t_s'], format_live(row)))
                        shown += 1
                        if writer:
                            writer.writerow(row)
                await asyncio.sleep(max(0.0, period - (time.monotonic() - started)))
        finally:
            if fh:
                fh.close()
                print('wrote %d records to %s (the columns of a downloaded log; insp_check_flight.py reads it, '
                      'but only the downloaded log has every step)' % (shown, args.csv))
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


async def cmd_console(args):
    """The firmware's console over Bluetooth: first what it queued before the
    connection (the oldest 200 packets since the last time somebody listened),
    then new text as it is printed."""
    async def body(link):
        link.console.on_line = print
        if link.mode == MODE_LEGACY:
            print('(listening on "crtp": every console packet is cut to 19 characters)')
        backlog = await link.drain()
        print('--- %d queued packets shown above; new text follows (Ctrl-C to stop) ---' % backlog)
        while True:
            await link.send(PKT_NULL)
            await asyncio.sleep(0.08)
    await with_link(args, body, settle=False)


async def cmd_log(args):
    async def body(link):
        st = await link.status()
        if st is None:
            raise RuntimeError('no reply from the app (InspectionDrone firmware flashed? USB link closed?)')
        if name(STATE_NAMES, st['state']) in FLYING_STATES:
            raise RuntimeError('the drone is flying: the log can be read after it has landed (use `live` or '
                               '`monitor` meanwhile)')

        def progress(done, total):
            print('\r  %3.0f %%  (%d of %d pieces)' % (100.0 * done / max(1, total), done, total), end='', flush=True)

        t0, tx0 = time.monotonic(), link.tx_count
        image, h = await download_log(link, progress)
        seconds = time.monotonic() - t0
        got = dl.PREFIX_SIZE + dl.used_record_bytes(h)
        print('\rdownloaded %d bytes in %.1f s (%.0f bytes/s, %d packets sent, %d incomplete packets discarded)'
              % (got, seconds, got / max(seconds, 1e-3), link.tx_count - tx0, link.reasm.dropped))

        if args.raw:
            with open(args.raw, 'wb') as f:
                f.write(image)
            print('raw image saved to %s' % args.raw)
        h, rows = dl.decode_image(image)
        dl.print_summary(h, rows)
        out = save_log(h, rows, args.csv)
        print('next: python3 %s %s' % (os.path.join(os.path.relpath(HERE), 'insp_check_flight.py'), out))
    await with_link(args, body)


def save_log(h, rows, out=None):
    """Write a decoded log as CSV (+ parameters as JSON); returns the CSV name."""
    import datetime
    out = out or 'insp_log_%s.csv' % datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    dl.write_csv(out, rows)
    dl.write_session_json(os.path.splitext(out)[0] + '.json', h)
    return out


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
        await link.land_now()                   # first, without waiting for anything
        state = await link.land()
        if state is None:
            print('land request sent. No acknowledgement came back (the drone\'s reply queue may still be full '
                  'of console text): check the LEDs, and use estop if needed.')
        else:
            print('land request acknowledged (state was %s)' % name(STATE_NAMES, state))
    await with_link(args, body, settle=False)


async def cmd_estop(args):
    async def body(link):
        await link.estop()
        print('EMERGENCY STOP sent: motors stop and stay off until the drone is power-cycled.')
    await with_link(args, body, settle=False)


async def cmd_monitor(args):
    import termios
    import tty

    loop = asyncio.get_running_loop()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    quit_event = asyncio.Event()
    shared = {'link': None, 'early': [], 'notes': [], 'status': None, 'busy': None,
              # The drone remembers its last few answers by (token, nonce): a random start keeps a new run of
              # this tool from getting the answer meant for a key press of an earlier run.
              'nonce': random.randrange(255)}

    async def guarded(coro, what):
        try:
            await coro
        except Exception as e:                  # noqa: BLE001
            shared['notes'].append('%s FAILED: %s' % (what, e))

    def act(key):
        # Runs as soon as the key arrives, whatever the display loop is waiting for.
        link = shared['link']
        if key in ('q', 'Q'):
            quit_event.set()
        elif link is None:
            shared['early'].append(key)
        elif key == ' ':
            asyncio.ensure_future(guarded(link.estop(), 'emergency stop'))
            shared['notes'].append('*** EMERGENCY STOP SENT ***')
        elif key in ('l', 'L'):
            asyncio.ensure_future(guarded(link.land_now(), 'land'))
            shared['notes'].append('land request sent')
        elif key in ('s', 'S', 'd', 'D'):
            if shared['busy']:
                shared['notes'].append('%s ignored: still busy with %s' % (key, shared['busy']))
            elif shared['status'] is None:
                shared['notes'].append('%s ignored: no status from the drone yet' % key)
            elif key in ('s', 'S'):
                asyncio.ensure_future(busy('start', start_mission(link)))
            else:
                asyncio.ensure_future(busy('the log download', download(link)))

    async def busy(what, coro):
        shared['busy'] = what
        try:
            await guarded(coro, what)
        finally:
            shared['busy'] = None

    async def start_mission(link):
        # The token of the status on screen: a START is only valid while the drone
        # is still in the IDLE period that status came from. The drone decides.
        st = shared['status']
        nonce = shared['nonce'] = shared['nonce'] % 255 + 1       # new for each key press, never 0
        shared['notes'].append('start requested (drone in %s)' % name(STATE_NAMES, st['state']))
        rep = await link.request_start(st['token'], nonce)
        if rep is None:
            shared['notes'].append('START: no answer from the drone. Watch the status line before pressing s '
                                   'again')
        else:
            shared['notes'].append(format_start(rep))

    async def download(link):
        if name(STATE_NAMES, shared['status']['state']) not in ('IDLE', 'DONE', 'FAULT'):
            shared['notes'].append('log: only on the ground, waiting for a start (IDLE), DONE or FAULT')
            return
        shared['notes'].append('downloading the log (the display slows down meanwhile)...')
        image, h = await download_log(link)
        h, rows = dl.decode_image(image)
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):     # (its messages would scribble over the display)
            out = save_log(h, rows)
        shared['notes'].append('log saved: %s (%d records); check it with insp_check_flight.py' % (out, len(rows)))

    async def deadman(link):
        # Its own schedule: the firmware stops the motors when this is 1 s late.
        while True:
            await link.send(PKT_ESTOP_WATCHDOG)
            await asyncio.sleep(0.3)

    async def body(link):
        # The display has room for the newest console line only, and a line shown here is gone from the drone's
        # queue: `console` cannot print it afterwards. So keep all of them.
        if args.console_log:
            link.console.log = open(args.console_log, 'a')
        shared['link'] = link
        for key in shared['early']:
            act(key)
        watchdog = asyncio.ensure_future(guarded(deadman(link), 'deadman')) if args.deadman else None
        if args.deadman:
            print('DEADMAN ARMED: if this program stops or Bluetooth drops, the motors stop within 1 s '
                  '(latched until power-cycle).')
        print('keys:  SPACE = EMERGENCY STOP   l = land / cancel start   s = start a mission   '
              'd = download the log   q = quit')
        try:
            await link.settle(report=print)
            drawn = False
            lines = ['waiting...', '', '', '']
            while not quit_event.is_set():
                started = time.monotonic()
                if shared['notes']:
                    print(('\r\n' if drawn else '') + '\r\n'.join(shared['notes']))
                    shared['notes'].clear()
                    drawn = False
                st = await link.status()
                if st is not None:
                    shared['status'] = st
                m = await link.insp()
                r = await link.ranges()
                lines = [format_status(st) if st else 'no status reply',
                         format_insp(m) if m else 'no contract reply',
                         format_ranges(r) if r else 'no ranges reply',
                         'console: ' + link.console.last()]
                if drawn:
                    sys.stdout.write('\x1b[3F')             # back to the start of the status line
                sys.stdout.write('\n'.join('\x1b[2K' + text[:170] for text in lines))
                sys.stdout.flush()
                drawn = True
                await asyncio.sleep(max(0.02, 0.25 - (time.monotonic() - started)))
            print('\r\nquit')
            if args.console_log:
                print('console text saved to %s' % args.console_log)
        finally:
            if watchdog:
                watchdog.cancel()

    tty.setcbreak(fd)
    loop.add_reader(fd, lambda: act(sys.stdin.read(1)))
    try:
        await with_link(args, body, settle=False)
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
    print('  INSP request   : %s   (same polling)' % hexs(PKT_INSP))
    print('  START request  : %s TT NN   TT = token (7th byte of the STATUS reply), NN = a new'
          % hexs(bytes([APP_HEADER, MAGIC, CMD_START])))
    print('                   byte per press; poll and read the answer (D24188 NN result ...), repeat if none')
    print('Replies longer than 20 bytes (the live record, console text, log data) arrive complete only on')
    print('characteristic %s, in two notifications.' % CRTPDOWN_UUID.upper())


# --------------------------------------------------------------------------
# Self-test
# --------------------------------------------------------------------------

async def selftest_link(sample_dir):
    """The link, the log download and the live view against a simulated drone
    (SimDrone), with the log images and packets the C tests wrote."""
    import insp_check_flight as chk

    def load(fname):
        with open(os.path.join(sample_dir, fname), 'rb') as f:
            return f.read()

    def connect(sim):
        link = CrazyflieLink(sim)
        link.poll_wait = 0.002          # the simulated drone answers at once
        link.patience = 0.05
        return link

    def verdict(image):
        h, rows = dl.decode_image(image)
        rows = [{k: ('' if v == '' else str(v)) for k, v in r.items()} for r in rows]
        p = dict(chk.DEFAULT_PARAMS)
        p.update(h['params'])
        return chk.analyse(rows, p)['verdict']

    image = load('sample_flight_pass.raw')
    h_ref, rows_ref = dl.decode_image(image)
    used = dl.PREFIX_SIZE + dl.used_record_bytes(h_ref)
    assert 0 < h_ref['count'] < h_ref['capacity']

    # ---- segments -> packets ----
    r = Reassembler()
    short, long = bytes(range(1, 8)), bytes(range(31))
    assert r.feed(bytes([0x80 | 6]) + short) == short
    assert r.feed(bytes([0x80 | 0x20 | 30]) + long[:19]) is None
    assert r.feed(bytes([0x20]) + long[19:]) == long
    assert r.feed(bytes([0x80 | 0x40 | 30]) + long[:19]) is None       # ... its second half is lost ...
    assert r.feed(bytes([0x80 | 6]) + short) == short and r.dropped == 1
    assert r.feed(bytes([0x20]) + long[19:]) is None and r.dropped == 2    # a second half on its own
    assert r.feed(bytes([0x80 | 0x40 | 30]) + long[:19]) is None
    assert r.feed(bytes([0x20]) + long[19:]) is None and r.dropped == 3    # the wrong packet's second half
    assert r.feed(bytes([0x80 | 0x60 | 19]) + long[:19]) is None
    assert r.feed(bytes([0x60]) + long[19:20]) == long[:20]                # exactly one byte over
    assert segment_up(PKT_ESTOP) == bytes([0x81, 0x91, 0x03])

    # ---- the live record as the C encoder cuts it, for both characteristics ----
    newest = dl.decode_image(load('sample_log.raw'))[1][-1]
    for chunk, fname, limit in ((26, 'sample_live_26.bin', 31), (15, 'sample_live_15.bin', 20)):
        blob, pieces, i = load(fname), {}, 0
        while i < len(blob):
            packet = blob[i + 1:i + 1 + blob[i]]
            i += 1 + blob[i]
            assert len(packet) <= limit, (fname, len(packet))
            piece = decode_live(packet)
            assert piece is not None and piece['seq'] == 0x5A
            pieces.setdefault(piece['seq'], {})[piece['offset']] = piece['data']
        row = dl.decode_single_record(assemble_live(pieces, dl.RECORD_SIZE, chunk))
        assert {k: v for k, v in row.items() if k != 't_s'} == {k: v for k, v in newest.items() if k != 't_s'}
        assert LIVE_CHUNK[MODE_FULL if chunk == 26 else MODE_LEGACY] == chunk
    assert 'RETREAT' not in format_live(newest) and format_live(newest)

    # ---- a connection after a flight: the drone's queue is full of old console text ----
    sim = SimDrone(image)
    sim.insp_packet, sim.ranges_packet = load('sample_insp.bin'), load('sample_ranges.bin')
    lines = ['%03d core: GOVERNED -> RETREAT (wall 0.24 m)' % i for i in range(150)]
    for line in lines:
        sim.print(line + '\n')
    assert len(sim.txq) == SimDrone.TX_QUEUE                 # full: the drone dropped the rest itself
    link = connect(sim)
    await link.start()
    assert link.mode == MODE_FULL
    notes = []
    assert await link.settle(report=notes.append) == SimDrone.TX_QUEUE and len(notes) == 1
    kept = len(link.console.lines)
    assert kept >= 100 and list(link.console.lines) == lines[:kept]     # complete lines, in order
    st = await link.status()
    assert st is not None and name(STATE_NAMES, st['state']) == 'DONE'
    m = await link.insp()
    assert m is not None and mode_name(m['mode']) == 'RETREAT' and m['wall_mm'] == 187
    assert (await link.ranges())['mm'][2] == 254
    assert await link.land() == sim.state and sim.lands == 1

    # ---- the log over the firmware's memory service ----
    assert await link.find_app_memory() == (3, len(image))
    sent = link.tx_count
    got, h = await download_log(link)
    assert len(got) == len(image) and got[:used] == image[:used] and not any(got[used:])
    assert dl.decode_image(got)[1] == rows_ref               # the same rows as over USB
    assert verdict(got) == 'PASS'
    pieces = -(-(used - dl.PREFIX_SIZE) // MEM_CHUNK[MODE_FULL])
    assert link.tx_count - sent < pieces + 60, (link.tx_count - sent, pieces)   # about one packet up per piece
    assert link.reasm.dropped == 0

    # ---- the same with packets going missing and the firmware printing meanwhile ----
    sim = SimDrone(load('sample_flight_clearance.raw'), seed=7)
    sim.loss = 0.05
    def chatter(s, count=[0]):
        count[0] += 1
        if count[0] % 9 == 0:
            s.print('RETREAT x=0.00 wall=0.19 floor=0.50 out=0.00/-0.30/0.00 vbat=3.75\n')
    sim.chatter = chatter
    link = connect(sim)
    await link.start()
    await link.settle()
    got, h = await download_log(link)
    n = dl.PREFIX_SIZE + dl.used_record_bytes(h)
    assert got[:n] == sim.image[:n]
    assert verdict(got) == 'FAIL'
    assert link.reasm.dropped > 0 and link.console.total > 10
    assert any('RETREAT x=0.00' in line for line in link.console.lines)

    # ---- a ring that has wrapped: every slot is needed ----
    wrapped = load('sample_log.raw')
    sim = SimDrone(wrapped)
    link = connect(sim)
    await link.start()
    got, h = await download_log(link)
    assert got == wrapped and h['count'] == h['capacity'] and h['oldest_index'] != 0

    # ---- still recording: wait a little, then take it; changed meanwhile: say so ----
    recording = bytearray(image)
    recording[24] = 1
    sim = SimDrone(recording)
    link = connect(sim)
    await link.start()
    got, h = await download_log(link, wait_recording_s=0.02)
    assert h['recording'] == 1 and got[:used] == bytes(recording[:used])
    def new_session(s, at=sim.uplink + 40):
        if s.uplink == at:
            changed = bytearray(s.image)
            changed[16] ^= 0x10                          # total_written
            s.image = bytes(changed)
    sim.chatter = new_session
    try:
        await download_log(link, wait_recording_s=0.02)
        raise AssertionError('a log that changed during the download was accepted')
    except RuntimeError as e:
        assert 'changed during the download' in str(e)

    # ---- in the air the records are refused, the header is not ----
    sim = SimDrone(image)
    sim.state = STATE_NAMES.index('FLIGHT')
    link = connect(sim)
    await link.start()
    assert dl.parse_header(await link.mem_read(3, 0, dl.PREFIX_SIZE))['count'] == h_ref['count']
    try:
        await link.mem_read(3, dl.PREFIX_SIZE, 60)
        raise AssertionError('records were readable in flight')
    except MemReadError:
        pass

    # ---- the characteristic that cuts packets at 20 bytes ----
    sim = SimDrone(image)
    sim.has_down = False
    link = connect(sim)
    await link.start()
    assert link.mode == MODE_LEGACY
    got, _ = await download_log(link)
    assert got[:used] == image[:used]
    sim = SimDrone(image)
    link = connect(sim)
    await link.start(legacy=True)                            # asked for
    assert link.mode == MODE_LEGACY and (await link.status()) is not None
    sim = SimDrone(image)
    sim.down_mute = True                                     # "crtpdown" is there but nothing comes
    link = connect(sim)
    await link.start()
    notes = []
    await link.settle(report=notes.append)
    assert link.mode == MODE_LEGACY and notes and (await link.status()) is not None

    # ---- the live record: whole snapshots only, whatever goes missing ----
    for legacy in (False, True):
        sim = SimDrone(image, seed=3)
        sim.loss = 0.10
        counter = [0]
        def next_record(counter=counter):
            counter[0] += 1
            return bytes([counter[0] & 0xFF]) * dl.RECORD_SIZE
        sim.live_next = next_record
        link = connect(sim)
        await link.start(legacy=legacy)
        whole = 0
        for _ in range(60):
            raw = await link.live_record()
            if raw is not None:
                assert len(raw) == dl.RECORD_SIZE and len(set(raw)) == 1, 'pieces of two snapshots were mixed'
                whole += 1
        assert whole > 30, whole
    sim = SimDrone(image)
    sim.live_next = lambda: load('sample_log.raw')[-dl.RECORD_SIZE:]
    link = connect(sim)
    await link.start()
    assert dl.decode_single_record(await link.live_record())['time_ms'] > 0

    # ---- START: one key press starts at most one mission, whatever the link loses ----
    idle = STATE_NAMES.index('IDLE')
    for drop in (0, 3):
        sim = SimDrone(image, seed=11)
        sim.state, sim.loss = idle, (0.2 if drop else 0.0)
        sim.start_drop = drop                                       # the answer to the press is lost 3 times
        link = connect(sim)
        await link.start()
        st = await link.status()
        assert st['token'] == 0x15
        rep = await link.request_start(st['token'], 0x42)
        assert rep['result_name'] == 'ACCEPTED' and rep['nonce'] == 0x42 and rep['token'] == 0x16, rep
        assert sim.starts == 1 and name(STATE_NAMES, sim.state) == 'PREFLIGHT'
        again = await link.request_start(st['token'], 0x42)          # the same press again: its first answer
        assert again['result_name'] == 'ACCEPTED' and sim.starts == 1
        late = await link.request_start(st['token'], 0x43)           # a new press with the old status
        assert late['result_name'] == 'STATE' and 'PREFLIGHT' in format_start(late) and sim.starts == 1
        assert sim.start_requests >= 3 + drop                       # (repeated until answered)

    sim = SimDrone(image)
    sim.state = idle
    link = connect(sim)
    await link.start()
    sim.start_failed = CHECK_BITS['USB'] | CHECK_BITS['BATTERY']
    rep = await link.request_start(sim.token, 1)
    assert rep['result_name'] == 'CHECKS' and check_list(rep['failed']) == ['USB', 'BATTERY'] and sim.starts == 0
    assert format_start(rep).endswith('a preflight check fails: USB,BATTERY'), format_start(rep)
    sim.start_failed = 0
    assert (await link.request_start(sim.token, 1))['result_name'] == 'CHECKS'    # a repeat: still its answer
    assert (await link.request_start(sim.token ^ 0x80, 2))['result_name'] == 'TOKEN' and sim.starts == 0
    sim.start_slow = 2                                              # the flight task is late twice: asked again
    rep = await link.request_start(sim.token, 3)
    assert rep['result_name'] == 'ACCEPTED' and sim.starts == 1
    sim.state = STATE_NAMES.index('DONE')
    assert (await link.request_start(sim.token, 4))['result_name'] == 'STATE' and sim.starts == 1
    sim.start_slow = 10 ** 6                                        # never decided: reported as such
    rep = await link.request_start(sim.token, 5, timeout=0.5)
    assert rep is not None and rep['result_name'] == 'PENDING' and sim.starts == 1

    # ---- emergency stop: both ways in; and without the unacknowledged one ----
    sim = SimDrone(image)
    link = connect(sim)
    await link.start()
    await link.estop()
    assert sim.estops == 4                                   # 1 of the 2 unacknowledged (one slot), 3 acknowledged
    sim = SimDrone(image)
    sim.has_up = False
    link = connect(sim)
    await link.start()
    await link.estop()
    assert sim.estops == 3

    # ---- a keepalive running beside a download never overlaps a write ----
    sim = SimDrone(image)
    link = connect(sim)
    await link.start()
    async def keepalive():
        while True:
            await link.send(PKT_ESTOP_WATCHDOG)
            await asyncio.sleep(0)
    beat = asyncio.ensure_future(keepalive())
    try:
        got, _ = await download_log(link)                    # (SimDrone asserts on overlapping writes)
        await link.estop()
    finally:
        beat.cancel()
    # (Whether the second unacknowledged stop shares a connection event with the
    # first depends on how the keepalive is scheduled: 4 or 5 arrive.)
    assert got[:used] == image[:used] and sim.watchdogs > 50 and sim.estops >= 4


def cmd_selftest(args):
    """Decode packets produced by the C encoders (make -C test writes them),
    then run the link against a simulated drone."""
    def load(fname):
        with open(os.path.join(args.sample_dir, fname), 'rb') as f:
            return f.read()

    st = decode_status(load('sample_status.bin'))
    assert st is not None, 'not a status packet'
    for k, v in dict(state=3, reason=0, pf_phase=3, token=0x5C, z_cm=-12, vbat_mv=3712, pf_failed=0x12345,
                     rec_count=251, air_ds=123).items():
        assert st[k] == v, (k, st[k], v)
    assert st['flag_list'] == ['flightImage', 'recording', 'armed'], st['flag_list']

    # START: the result names, a refusal and an acceptance as the C encoder wrote them,
    # and the status of a drone waiting for one (from the flight-task harness).
    assert [n for n, _ in START_RESULTS] == ['PENDING', 'ACCEPTED', 'STATE', 'TOKEN', 'CHECKS', 'EXPIRED']
    a = decode_start(load('sample_start.bin'))
    assert a is not None and decode_status(load('sample_start.bin')) is None
    assert (a['nonce'], a['result_name'], a['state'], a['token']) == (0x37, 'CHECKS', 1, 0x5D), a
    assert check_list(a['failed']) == ['USB', 'BATTERY'], check_list(a['failed'])
    a = decode_start(load('sample_start_accepted.bin'))
    assert a is not None and a['result_name'] == 'ACCEPTED' and name(STATE_NAMES, a['state']) == 'IDLE'
    assert a['failed'] == 0 and 'accepted' in format_start(a)
    idle = decode_status(load('sample_status_idle.bin'))
    assert idle is not None and name(STATE_NAMES, idle['state']) == 'IDLE' and idle['pf_failed'] == 0
    assert idle['flag_list'] == ['flightImage', 'ready'] and 'READY: press s' in format_status(idle), idle
    assert decode_start(load('sample_status_idle.bin')) is None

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
    assert CHECK_NAMES.get(17) == 'CONFIG', CHECK_NAMES
    assert PKT_ESTOP == bytes.fromhex('9103') and PKT_LAND == bytes.fromhex('D24102')
    assert name(STATE_NAMES, st['state']) == 'FLIGHT', STATE_NAMES
    assert all(n in STATE_NAMES for n in FLYING_STATES), STATE_NAMES

    # The core's view of a step: RETREAT from the wall, sensed clearance latched.
    m = decode_insp(load('sample_insp.bin'))
    assert m is not None and decode_status(load('sample_insp.bin')) is None
    assert decode_insp(load('sample_ranges.bin')) is None
    for k, v in dict(wall_mm=187, floor_mm=512, wall_cmd_cmps=-30, floor_cmd_cmps=1, mon_wall=0x20, mon_floor=0,
                     verdict=0, retreats=1, hovers=0, inc_wall=2, inc_floor=0, x_cm=-37).items():
        assert m[k] == v, (k, m[k], v)
    assert mode_name(m['mode']) == 'RETREAT', (m['mode'], MODE_NAMES)
    assert m['wall_valid'] and m['floor_valid'] and m['a9_checked'] and m['a9_ok']
    assert not (m['a6_violated'] or m['motors_off'] or m['land_req'] or m['preview'])
    assert monitor_names(m['mon_wall']) == 'clearance'
    assert 'RETREAT' in format_insp(m) and 'wall:clearance VIOLATED' in format_insp(m)

    asyncio.run(selftest_link(args.sample_dir))

    print('selftest OK')
    print('  ' + format_status(st))
    print('  ' + format_insp(m))
    print('  ' + format_ranges(r))
    print('  ' + format_live(dl.decode_image(load('sample_flight_pass.raw'))[1][60]))
    print_diagnosis([s], 300)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', default='Crazyflie', help='advertised name (default Crazyflie)')
    parser.add_argument('--address', help='device address/UUID from "scan" (skips name lookup)')
    parser.add_argument('--timeout', type=float, default=8.0, help='scan timeout in seconds')
    parser.add_argument('--legacy', action='store_true',
                        help='listen on the "crtp" characteristic (packets cut to 20 bytes) instead of "crtpdown"')
    sub = parser.add_subparsers(dest='cmd', required=True)
    sub.add_parser('scan')
    p = sub.add_parser('status')
    p.add_argument('--watch', action='store_true', help='repeat every 0.5 s')
    p = sub.add_parser('insp')
    p.add_argument('--watch', action='store_true', help='repeat about 4 times a second')
    p.add_argument('--csv', help='also write every reply to this CSV file')
    p = sub.add_parser('live')
    p.add_argument('--csv', help='also write every record to this CSV file (the columns of a downloaded log)')
    p.add_argument('--hz', type=float, default=5.0, help='records per second to ask for, 0.5-10 (default 5)')
    p = sub.add_parser('ranges')
    p.add_argument('--watch', action='store_true', help='repeat as fast as the link allows')
    p.add_argument('--csv', help='also write every reading to this CSV file')
    sub.add_parser('console')
    p = sub.add_parser('log')
    p.add_argument('--csv', help='output CSV (default insp_log_<time>.csv); the parameters go to <name>.json')
    p.add_argument('--raw', help='also save the raw memory image to this file')
    p = sub.add_parser('diag')
    p.add_argument('--seconds', type=int, default=20, help='collection time (default 20)')
    sub.add_parser('land')
    sub.add_parser('estop')
    p = sub.add_parser('monitor')
    p.add_argument('--deadman', action='store_true',
                   help='also send the supervisor emergency-stop watchdog: motors stop if the link is lost')
    p.add_argument('--console-log', metavar='FILE', default='insp_console_%s.txt' % time.strftime('%Y%m%d_%H%M%S'),
                   help='append every console line to this file (default insp_console_<time>.txt; "" = do not)')
    sub.add_parser('packets')
    p = sub.add_parser('selftest')
    p.add_argument('--sample-dir', default=os.path.join(HERE, '..', 'test', 'build'))
    args = parser.parse_args()

    if args.cmd == 'packets':
        return cmd_packets(args)
    if args.cmd == 'selftest':
        return cmd_selftest(args)

    need_bleak()
    handlers = {'scan': cmd_scan, 'status': cmd_status, 'insp': cmd_insp, 'live': cmd_live, 'ranges': cmd_ranges,
                'console': cmd_console, 'log': cmd_log, 'diag': cmd_diag, 'land': cmd_land, 'estop': cmd_estop,
                'monitor': cmd_monitor}
    asyncio.run(handlers[args.cmd](args))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(1)
