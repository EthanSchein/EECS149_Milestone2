#!/usr/bin/env python3
"""Download and decode the InspectionDrone app's onboard flight log.

After landing, plug in USB (the drone keeps running on its battery, so the log
in RAM survives), close cfclient, and run:

    python3 ahover_download_log.py                     # usb://0 -> CSV
    python3 ahover_download_log.py --raw flight1.raw   # also keep the raw image
    python3 ahover_download_log.py --from-file flight1.raw   # decode offline

Without a cable: `python3 ahover_ble.py log` downloads the same image over
Bluetooth (slower, about half a minute) and decodes it with this module.

Then check the flight against the contracts:

    python3 insp_check_flight.py flight1.csv

The app exposes the log as a read-only MEM_TYPE_APP memory (type 0x18); this
script reads it with cflib's memory API. The binary layout is defined in
src/ahover_ringlog.h: a 32-byte header, the parameter set the flight used, and
a ring of 72-byte records, one per core step (the sensors, the state estimate,
the core's view of that step, and from version 5 the thrust command and the
four motor outputs; versions 2 to 4 have 60-byte records without them). The parameters are written next to the CSV
as <name>.json, where insp_check_flight.py picks them up.

Requires cflib for downloading (pip install cflib); decoding a raw file does
not need cflib.
"""

import argparse
import csv
import datetime
import json
import math
import os
import re
import struct
import sys
import threading

HEADER_FMT = '<IBBBBHHHHIIBBB5x'               # ahoverLogHeader_t, 32 bytes
RECORD_FMT_V4 = '<IBBBB6HBB3h3h3hH2h2h3h2B2B'  # ahoverRecord_t, versions 2 to 4: 60 bytes
RECORD_FMT = RECORD_FMT_V4 + 'H4HBB'           # version 5 on: + thrust, 72 bytes
HEADER_SIZE = struct.calcsize(HEADER_FMT)
RECORD_SIZE = struct.calcsize(RECORD_FMT)
RECORD_SIZE_V4 = struct.calcsize(RECORD_FMT_V4)
LOG_VERSION = 5
# Version 2 (before the A9 change and the platform's accuracy and latency
# contracts) has the same records and the first 28 parameters; still decoded,
# so earlier flights can be checked again.
PARAM_COUNT_V2 = 28
# Version 3 (before contract W, wind): likewise, with the first 34.
PARAM_COUNT_V3 = 34
# Thrust, from the firmware's platform_defaults_cf2.h for the Crazyflie 2.1+
# propellers with battery compensation (its defaults, and what this app is
# flown with). THRUST_MAX is per motor; the cubic gives the thrust of one motor,
# in N, from the voltage across it.
THRUST_MAX_N = 0.12
VMOTOR2THRUST = (-0.02476537915958403, 0.06523793527519485, -0.026792504967750107, 0.006776789303971145)
THRUST_CMD_VALID, THRUST_PWM_VALID, THRUST_REQ_VALID, THRUST_SAT_SHIFT = 0x01, 0x02, 0x04, 4
MAGIC = 0x31564841                     # "AHV1"
NO_TARGET_MM = 32767
INT16_MIN = -32768
TYPE_APP = 0x18
RANGE_NAMES = ['front', 'back', 'left', 'right', 'up', 'down']
INSP_MODE_NONE = 0xFF                  # the core was not flying the drone
# AHOVER_INSP_* (src/ahover_hal.h)
INSP_FLAG_NAMES = ['wall_valid', 'floor_valid', 'a9_checked', 'a9_ok', 'a6_violated', 'motors_off', 'land_req',
                   'preview']
# AHOVER_MONBIT_* (src/ahover_hal.h): 1 = violated, latched. Bits 0-5 the core's
# monitors, 6-7 the platform's contracts (sensor accuracy G1c/G2c, latency GL).
MONITOR_NAMES = ['cap', 'rate', 'full', 'prev', 'next', 'clearance', 'accuracy', 'latency']

assert HEADER_SIZE == 32 and RECORD_SIZE == 72 and RECORD_SIZE_V4 == 60


def record_size_for(version):
    return RECORD_SIZE if version >= 5 else RECORD_SIZE_V4


def motor_thrust_n(volts):
    """Thrust of one motor at @volts across it, by the firmware's own fit."""
    c0, c1, c2, c3 = VMOTOR2THRUST
    return max(0.0, c0 + c1 * volts + c2 * volts ** 2 + c3 * volts ** 3)


def load_names():
    """Read state and reason names from the C header (single source of truth)."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'ahover_types.h')
    states, reasons = [], []
    try:
        with open(path, encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return states, reasons

    def entries(list_name):
        m = re.search(r'#define\s+%s\(X\)(.*?)\n\n' % list_name, text, re.S)
        if not m:
            return []
        return re.findall(r'X\(\s*(\w+)\s*,\s*"([^"]*)"\s*\)', m.group(1))

    states = [name for name, _ in entries('AHOVER_STATE_LIST')]
    reasons = [desc for _, desc in entries('AHOVER_REASON_LIST')]
    return states, reasons


def load_param_names():
    """Names of the logged parameters, in order (AHOVER_LOG_PARAM_LIST)."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'ahover_ringlog.h')
    try:
        with open(path, encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return []
    m = re.search(r'#define\s+AHOVER_LOG_PARAM_LIST\(X\)(.*?)\n\n', text, re.S)
    return [n.lower() for n in re.findall(r'X\((\w+)\)', m.group(1))] if m else []


def load_mode_names():
    """Core mode names from the core's own header (single source of truth)."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'inspection',
                        'inspection_types_reallife.h')
    try:
        with open(path, encoding='utf-8') as f:
            text = f.read()
    except OSError:
        return []
    m = re.search(r'typedef enum \{(.*?)\}\s*insp_mode_t;', text, re.S)
    return re.findall(r'INSP_MODE_(\w+)', m.group(1)) if m else []


STATE_NAMES, REASON_NAMES = load_names()
MODE_NAMES = load_mode_names()
PARAM_NAMES = load_param_names()
PREFIX_SIZE = HEADER_SIZE + 4 * len(PARAM_NAMES)      # offset of the first record (this version)


def param_names_for(version):
    """The logged parameters of a log of @version, in order."""
    return PARAM_NAMES[:{2: PARAM_COUNT_V2, 3: PARAM_COUNT_V3}.get(version)]


def mode_name(code):
    if code == INSP_MODE_NONE:
        return ''
    return MODE_NAMES[code] if code < len(MODE_NAMES) else str(code)


def monitor_names(bits):
    return '+'.join(n for i, n in enumerate(MONITOR_NAMES) if bits & (1 << i))


def state_name(code):
    return STATE_NAMES[code] if code < len(STATE_NAMES) else str(code)


def reason_name(code):
    return REASON_NAMES[code] if code < len(REASON_NAMES) else str(code)


def parse_header(blob):
    fields = struct.unpack_from(HEADER_FMT, blob, 0)
    keys = ['magic', 'version', 'header_size', 'record_size', 'flight_build', 'capacity',
            'count', 'oldest_index', 'sample_hz', 'total_written', 'session_start_ms',
            'recording', 'final_state', 'final_reason']
    h = dict(zip(keys, fields))
    if h['magic'] != MAGIC:
        raise ValueError('bad magic 0x%08x: not an autonomous-hover log' % h['magic'])
    if not PARAM_NAMES:
        raise ValueError('cannot read the parameter names from ../src/ahover_ringlog.h')
    names = param_names_for(h['version'])
    if (h['version'] not in (2, 3, 4, LOG_VERSION) or h['header_size'] != HEADER_SIZE + 4 * len(names)
            or h['record_size'] != record_size_for(h['version'])):
        raise ValueError('unsupported log format (version %d, header %d, record %d): this tool reads '
                         'versions 2 to %d. A version 1 log comes from the milestone-1 hover firmware; decode it '
                         'with that revision of the tool.'
                         % (h['version'], h['header_size'], h['record_size'], LOG_VERSION))
    h['param_names'] = names
    return h


def decode_records(h, record_area):
    """Unroll the ring into chronological order and convert units."""
    rows = []
    version = h.get('version', LOG_VERSION)
    fmt, size = (RECORD_FMT, RECORD_SIZE) if version >= 5 else (RECORD_FMT_V4, RECORD_SIZE_V4)
    for k in range(h['count']):
        slot = (h['oldest_index'] + k) % h['capacity']
        f = struct.unpack_from(fmt, record_area, slot * size)
        time_ms, state, reason, insp_mode, insp_flags = f[0:5]
        ranges_mm = f[5:11]
        valid_bits, squal = f[11], f[12]
        pos, vel, rpy, vbat_mv = f[13:16], f[16:19], f[19:22], f[22]
        margin, gov, out = f[23:25], f[25:27], f[27:30]
        mon, age = f[30:32], f[32:34]

        def scaled(v, s):
            return '' if v == INT16_MIN else round(v / s, 4)

        row = {
            'time_ms': time_ms,
            'state': state_name(state),
            'reason': reason_name(reason),
        }
        for i, name in enumerate(RANGE_NAMES):
            valid = (valid_bits >> i) & 1
            row['%s_m' % name] = round(ranges_mm[i] / 1000.0, 3) if valid else ''
            row['%s_raw_mm' % name] = ranges_mm[i]
        row.update({
            'flow_squal': squal,
            'x_m': scaled(pos[0], 1000.0), 'y_m': scaled(pos[1], 1000.0), 'z_m': scaled(pos[2], 1000.0),
            'vx_mps': scaled(vel[0], 1000.0), 'vy_mps': scaled(vel[1], 1000.0), 'vz_mps': scaled(vel[2], 1000.0),
            'roll_deg': scaled(rpy[0], 100.0), 'pitch_deg': scaled(rpy[1], 100.0), 'yaw_deg': scaled(rpy[2], 100.0),
            'vbat_v': round(vbat_mv / 1000.0, 3),
        })

        # The core's view of the step taken with the values above. In flight
        # the columns are named as in the simulation's logs (mode, wall_margin,
        # wall_cmd, vy_out, ...) so the two can be compared directly.
        flying = insp_mode != INSP_MODE_NONE
        preview = bool(insp_flags & 0x80)
        have_core = flying or preview
        row['mode'] = mode_name(insp_mode)
        for i, name in enumerate(INSP_FLAG_NAMES):
            row[name] = ((insp_flags >> i) & 1) if have_core else ''
        row.update({
            'wall_margin': scaled(margin[0], 1000.0) if have_core else '',
            'floor_margin': scaled(margin[1], 1000.0) if have_core else '',
            'wall_cmd': scaled(gov[0], 1000.0) if have_core else '',
            'floor_cmd': scaled(gov[1], 1000.0) if have_core else '',
            'vx_out': scaled(out[0], 1000.0) if flying else '',
            'vy_out': scaled(out[1], 1000.0) if flying else '',
            'vz_out': scaled(out[2], 1000.0) if flying else '',
            'mon_wall': monitor_names(mon[0]) if flying else '',
            'mon_floor': monitor_names(mon[1]) if flying else '',
            'mon_wall_bits': mon[0] if flying else '',
            'mon_floor_bits': mon[1] if flying else '',
            'wall_age_ms': age[0] if have_core else '',
            'floor_age_ms': age[1] if have_core else '',
        })
        # Body-frame sideways velocity estimate, as the core's G6 proxy sees it.
        if '' not in (row['vx_mps'], row['vy_mps'], row['yaw_deg']):
            yaw = math.radians(row['yaw_deg'])
            row['vy_body_mps'] = round(-row['vx_mps'] * math.sin(yaw) + row['vy_mps'] * math.cos(yaw), 4)
        else:
            row['vy_body_mps'] = ''
        row.update(decode_thrust(f[34:] if version >= 5 else None, row['vbat_v']))
        rows.append(row)

    if rows:
        t0 = rows[0]['time_ms']
        for row in rows:
            row['t_s'] = round((row['time_ms'] - t0) / 1000.0, 3)
    return rows


def decode_thrust(f, vbat):
    """The thrust columns of one record; blank where not logged (before version 5,
    or a firmware without the variable). thrust_cmd_n is what the controller
    asked for; thrust_est_n what the motors made by the firmware's thrust curve,
    from the duty cycles and the battery voltage. motors_saturated counts the
    motors that asked for more than full duty: the thrust asked for was not
    there (flat battery, or the cap that keeps attitude control)."""
    row = {k: '' for k in ('thrust_cmd', 'thrust_cmd_n', 'thrust_est_n', 'motors_saturated',
                           'm1_pwm', 'm2_pwm', 'm3_pwm', 'm4_pwm')}
    if f is None:
        return row
    cmd, pwm, bits = f[0], f[1:5], f[5]
    if bits & THRUST_CMD_VALID:
        row['thrust_cmd'] = cmd
        row['thrust_cmd_n'] = round(cmd / 65535.0 * 4 * THRUST_MAX_N, 4)
    if bits & THRUST_PWM_VALID:
        for i in range(4):
            row['m%d_pwm' % (i + 1)] = round(pwm[i] / 65535.0, 4)
        if vbat:
            row['thrust_est_n'] = round(sum(motor_thrust_n(p / 65535.0 * vbat) for p in pwm), 4)
    if bits & THRUST_REQ_VALID:
        row['motors_saturated'] = sum((bits >> (THRUST_SAT_SHIFT + i)) & 1 for i in range(4))
    return row


def decode_single_record(raw):
    """Decode one record of this version on its own (the live view over Bluetooth)."""
    return decode_records({'count': 1, 'capacity': 1, 'oldest_index': 0, 'version': LOG_VERSION}, raw)[0]


def used_record_bytes(h):
    """Bytes of the record area that hold records. A ring that has not wrapped
    yet is filled from slot 0, so a download can stop after the last one."""
    return min(h['count'], h['capacity']) * h['record_size']


def decode_image(image):
    h = parse_header(image)
    prefix = h['header_size']
    need = prefix + h['capacity'] * h['record_size']
    if len(image) < need:
        raise ValueError('image truncated: %d bytes, expected %d' % (len(image), need))
    values = struct.unpack_from('<%df' % len(h['param_names']), image, HEADER_SIZE)
    h['params'] = {n: round(v, 6) for n, v in zip(h['param_names'], values)}
    return h, decode_records(h, image[prefix:need])


def session_info(h):
    """What a checker needs to know about the session besides the records."""
    return {
        'flight_build': bool(h['flight_build']),
        'final_state': state_name(h['final_state']),
        'final_reason': reason_name(h['final_reason']),
        'sample_hz': h['sample_hz'],
        'records': h['count'],
        'overwritten': max(0, h['total_written'] - h['capacity']),
        'log_version': h['version'],
        'params': h['params'],
    }


def write_session_json(path, h):
    with open(path, 'w') as f:
        json.dump(session_info(h), f, indent=2)
        f.write('\n')
    print('wrote the session parameters to %s' % path)


def print_summary(h, rows):
    print('image type   : %s' % ('FLIGHT' if h['flight_build'] else 'BENCH (simulated flight)'))
    print('final state  : %s' % state_name(h['final_state']))
    print('final reason : %s' % reason_name(h['final_reason']))
    print('records      : %d of %d slots (%d written, %d overwritten), %d Hz'
          % (h['count'], h['capacity'], h['total_written'],
             max(0, h['total_written'] - h['capacity']), h['sample_hz']))
    if h['recording']:
        print('WARNING      : the drone was still recording; wait for the DONE/FAULT LED pattern for a stable log')
    p = h['params']
    print('parameters   : cruise %.2f m/s to %.1f m, takeoff %.2f m; wall d_min %.2f + buffer %.2f, '
          'floor d_min %.2f + buffer %.2f; alpha %.1f /s'
          % (p['cruise_speed'], p['end_x'], p['takeoff_height'], p['wall_d_min'], p['wall_buffer'],
             p['floor_d_min'], p['floor_buffer'], p['alpha']))
    if rows:
        duration = rows[-1]['t_s']
        zs = [r['z_m'] for r in rows if r['z_m'] != '']
        print('duration     : %.1f s' % duration)
        if zs:
            print('z range      : %.3f .. %.3f m' % (min(zs), max(zs)))
        print('vbat range   : %.2f .. %.2f V' % (min(r['vbat_v'] for r in rows), max(r['vbat_v'] for r in rows)))
        states = []
        for r in rows:
            if not states or states[-1] != r['state']:
                states.append(r['state'])
        print('states       : %s' % ' -> '.join(states))
        modes = []
        for r in rows:
            if r['mode'] and (not modes or modes[-1] != r['mode']):
                modes.append(r['mode'])
        if modes:
            print('core modes   : %s' % ' -> '.join(modes))
            print('contracts    : python3 insp_check_flight.py <the csv> checks this flight against them')


CSV_COLUMNS = (['t_s', 'time_ms', 'state', 'reason', 'mode']
               + ['wall_margin', 'wall_valid', 'floor_margin', 'floor_valid', 'wall_cmd', 'floor_cmd',
                  'vx_out', 'vy_out', 'vz_out', 'mon_wall', 'mon_floor', 'wall_age_ms', 'floor_age_ms',
                  'a9_checked', 'a9_ok', 'a6_violated', 'motors_off', 'land_req', 'preview']
               + ['%s_m' % n for n in RANGE_NAMES]
               + ['flow_squal', 'x_m', 'y_m', 'z_m', 'vx_mps', 'vy_mps', 'vz_mps', 'vy_body_mps',
                  'roll_deg', 'pitch_deg', 'yaw_deg', 'vbat_v']
               + ['%s_raw_mm' % n for n in RANGE_NAMES]
               + ['mon_wall_bits', 'mon_floor_bits']
               + ['thrust_cmd', 'thrust_cmd_n', 'thrust_est_n', 'motors_saturated',
                  'm1_pwm', 'm2_pwm', 'm3_pwm', 'm4_pwm'])


def write_csv(path, rows):
    if not rows:
        print('no records to write')
        return
    columns = CSV_COLUMNS
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    print('wrote %d rows to %s' % (len(rows), path))


# --------------------------------------------------------------------------
# Download over cflib
# --------------------------------------------------------------------------

def read_memory(cf, mem, addr, length, timeout_s=30.0):
    done = threading.Event()
    result = {}

    def on_read(m, a, data):
        if m.id == mem.id and a == addr:
            result['data'] = bytes(data)
            done.set()

    def on_fail(m, a, data):
        if m.id == mem.id and a == addr:
            result['error'] = True
            done.set()

    cf.mem.mem_read_cb.add_callback(on_read)
    cf.mem.mem_read_failed_cb.add_callback(on_fail)
    try:
        if not cf.mem.read(mem, addr, length):
            raise RuntimeError('cflib refused the read request (another read in progress?)')
        if not done.wait(timeout_s):
            raise TimeoutError('timeout reading %d bytes at 0x%x' % (length, addr))
        if 'error' in result:
            raise RuntimeError('the Crazyflie rejected the read at 0x%x' % addr)
        return result['data']
    finally:
        cf.mem.mem_read_cb.remove_callback(on_read)
        cf.mem.mem_read_failed_cb.remove_callback(on_fail)


def download(uri):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.mem import MemoryElement
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    type_app = getattr(MemoryElement, 'TYPE_APP', TYPE_APP)
    cflib.crtp.init_drivers()
    print('connecting to %s ...' % uri)
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        mems = cf.mem.get_mems(type_app)
        if not mems:
            raise RuntimeError('no app memory found: is the InspectionDrone firmware (cf2_insp_*.bin) flashed?')
        mem = mems[0]
        print('found app memory id %d, %d bytes' % (mem.id, mem.size))

        image = bytearray(read_memory(cf, mem, 0, HEADER_SIZE))
        h = parse_header(image)
        total = h['header_size'] + h['capacity'] * h['record_size']
        chunk = 2048
        addr = HEADER_SIZE
        while addr < total:
            n = min(chunk, total - addr)
            image += read_memory(cf, mem, addr, n)
            addr += n
            print('\r  %5.1f %%' % (100.0 * addr / total), end='', flush=True)
        print()
        return bytes(image)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--uri', default='usb://0', help='Crazyflie URI (default usb://0)')
    parser.add_argument('--csv', help='output CSV (default ahover_log_<time>.csv)')
    parser.add_argument('--raw', help='also save the raw memory image to this file')
    parser.add_argument('--from-file', help='decode a saved raw image instead of downloading')
    args = parser.parse_args()

    if args.from_file:
        with open(args.from_file, 'rb') as f:
            image = f.read()
    else:
        image = download(args.uri)
        if args.raw:
            with open(args.raw, 'wb') as f:
                f.write(image)
            print('raw image saved to %s' % args.raw)

    h, rows = decode_image(image)
    print_summary(h, rows)
    out = args.csv or 'insp_log_%s.csv' % datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    write_csv(out, rows)
    write_session_json(os.path.splitext(out)[0] + '.json', h)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, TimeoutError, OSError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(1)
