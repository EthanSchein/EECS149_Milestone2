#!/usr/bin/env python3
"""Download and decode the autonomous-hover app's onboard flight log.

After landing, plug in USB (the drone keeps running on its battery, so the log
in RAM survives), close cfclient, and run:

    python3 ahover_download_log.py                     # usb://0 -> CSV
    python3 ahover_download_log.py --raw flight1.raw   # also keep the raw image
    python3 ahover_download_log.py --from-file flight1.raw   # decode offline

The app exposes the log as a read-only MEM_TYPE_APP memory (type 0x18); this
script reads it with cflib's memory API. The binary layout is defined in
src/ahover_ringlog.h (32-byte header + ring of 44-byte records).

Requires cflib for downloading (pip install cflib); decoding a raw file does
not need cflib.
"""

import argparse
import csv
import datetime
import os
import re
import struct
import sys
import threading

HEADER_FMT = '<IBBBBHHHHIIBBB5x'      # ahoverLogHeader_t, 32 bytes
RECORD_FMT = '<IBB6HBBhh3h3h3hH'      # ahoverRecord_t, 44 bytes
HEADER_SIZE = struct.calcsize(HEADER_FMT)
RECORD_SIZE = struct.calcsize(RECORD_FMT)
MAGIC = 0x31564841                     # "AHV1"
NO_TARGET_MM = 32767
INT16_MIN = -32768
TYPE_APP = 0x18
RANGE_NAMES = ['front', 'back', 'left', 'right', 'up', 'down']

assert HEADER_SIZE == 32 and RECORD_SIZE == 44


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


STATE_NAMES, REASON_NAMES = load_names()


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
    if h['version'] != 1 or h['header_size'] != HEADER_SIZE or h['record_size'] != RECORD_SIZE:
        raise ValueError('unsupported log format (version %d, header %d, record %d)'
                         % (h['version'], h['header_size'], h['record_size']))
    return h


def decode_records(h, record_area):
    """Unroll the ring into chronological order and convert units."""
    rows = []
    for k in range(h['count']):
        slot = (h['oldest_index'] + k) % h['capacity']
        f = struct.unpack_from(RECORD_FMT, record_area, slot * RECORD_SIZE)
        time_ms, state, reason = f[0], f[1], f[2]
        ranges_mm = f[3:9]
        valid_bits, squal, flow_dx, flow_dy = f[9], f[10], f[11], f[12]
        pos, vel, rpy, vbat_mv = f[13:16], f[16:19], f[19:22], f[22]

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
            'flow_dx': flow_dx, 'flow_dy': flow_dy, 'flow_squal': squal,
            'x_m': scaled(pos[0], 1000.0), 'y_m': scaled(pos[1], 1000.0), 'z_m': scaled(pos[2], 1000.0),
            'vx_mps': scaled(vel[0], 1000.0), 'vy_mps': scaled(vel[1], 1000.0), 'vz_mps': scaled(vel[2], 1000.0),
            'roll_deg': scaled(rpy[0], 100.0), 'pitch_deg': scaled(rpy[1], 100.0), 'yaw_deg': scaled(rpy[2], 100.0),
            'vbat_v': round(vbat_mv / 1000.0, 3),
        })
        rows.append(row)

    if rows:
        t0 = rows[0]['time_ms']
        for row in rows:
            row['t_s'] = round((row['time_ms'] - t0) / 1000.0, 3)
    return rows


def decode_image(image):
    h = parse_header(image)
    need = HEADER_SIZE + h['capacity'] * RECORD_SIZE
    if len(image) < need:
        raise ValueError('image truncated: %d bytes, expected %d' % (len(image), need))
    return h, decode_records(h, image[HEADER_SIZE:need])


def print_summary(h, rows):
    print('image type   : %s' % ('FLIGHT' if h['flight_build'] else 'BENCH (simulated flight)'))
    print('final state  : %s' % state_name(h['final_state']))
    print('final reason : %s' % reason_name(h['final_reason']))
    print('records      : %d of %d slots (%d written, %d overwritten), %d Hz'
          % (h['count'], h['capacity'], h['total_written'],
             max(0, h['total_written'] - h['capacity']), h['sample_hz']))
    if h['recording']:
        print('WARNING      : the drone was still recording; wait for the DONE/FAULT LED pattern for a stable log')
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


def write_csv(path, rows):
    if not rows:
        print('no records to write')
        return
    columns = ['t_s', 'time_ms', 'state', 'reason']
    columns += ['%s_m' % n for n in RANGE_NAMES]
    columns += ['flow_dx', 'flow_dy', 'flow_squal', 'x_m', 'y_m', 'z_m', 'vx_mps', 'vy_mps', 'vz_mps',
                'roll_deg', 'pitch_deg', 'yaw_deg', 'vbat_v']
    columns += ['%s_raw_mm' % n for n in RANGE_NAMES]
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
            raise RuntimeError('no app memory found: is the autonomous-hover firmware flashed?')
        mem = mems[0]
        print('found app memory id %d, %d bytes' % (mem.id, mem.size))

        image = bytearray(read_memory(cf, mem, 0, HEADER_SIZE))
        h = parse_header(image)
        total = HEADER_SIZE + h['capacity'] * RECORD_SIZE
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
    out = args.csv or 'ahover_log_%s.csv' % datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    write_csv(out, rows)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, TimeoutError, OSError) as e:
        print('error: %s' % e, file=sys.stderr)
        sys.exit(1)
