#!/usr/bin/env python3
"""Check that every log variable and parameter the app looks up by name exists.

The app resolves them at boot and goes to FAULT ("required log/param variable
missing") if one is absent. The host tests use a fake table, so they cannot see
a variable that the firmware declares under another group. This does:

  check_vars.py --elf build/cf2.elf   the tables in the linked image (run by make)
  check_vars.py --source ../..        LOG_/PARAM_ macros in the sources (run by make -C test)
"""
import argparse
import os
import re
import struct
import sys

APP_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src')
LOOKUP = re.compile(r'\b(resolve|resolveParam|logGetVarId|paramGetVarId)\(\s*(?:&[^,"]+,\s*)?"(\w+)"\s*,\s*"(\w+)"')


def read(path):
    with open(path, errors='replace') as f:
        return f.read()


def lookups():
    found = []
    for name in sorted(os.listdir(APP_SRC)):
        if name.endswith('.c'):
            for func, group, var in LOOKUP.findall(read(os.path.join(APP_SRC, name))):
                found.append(('param' if 'aram' in func else 'log', group, var, name))
    return found


def from_elf(path):
    with open(path, 'rb') as f:
        d = f.read()
    if d[:5] != b'\x7fELF\x01':
        sys.exit('%s is not a 32-bit ELF file' % path)
    phoff, shoff = struct.unpack_from('<II', d, 28)
    phsize, phnum, shsize, shnum = struct.unpack_from('<4H', d, 42)
    segments = [struct.unpack_from('<5I', d, phoff + i * phsize) for i in range(phnum)]
    sections = [struct.unpack_from('<10I', d, shoff + i * shsize) for i in range(shnum)]

    def offset(addr):
        for kind, off, vaddr, _, filesz in segments:
            if kind == 1 and vaddr <= addr < vaddr + filesz:
                return off + addr - vaddr
        sys.exit('address 0x%08x is not in the image' % addr)

    def text(off):
        return d[off:d.index(b'\0', off)].decode('latin1')

    symbols = {}
    for sec in sections:
        if sec[1] == 2:   # SHT_SYMTAB
            strings = sections[sec[6]][4]
            for off in range(sec[4], sec[4] + sec[5], 16):
                name, value = struct.unpack_from('<II', d, off)
                symbols[text(strings + name)] = value

    names = set()
    # sizeof(struct log_s) is 12, sizeof(struct param_s) is 20; type at 0, name at 4
    for kind, size in (('log', 12), ('param', 20)):
        start, stop = symbols['_%s_start' % kind], symbols['_%s_stop' % kind]
        if (stop - start) % size:
            sys.exit('%s table: entry size is no longer %d bytes, update this script' % (kind, size))
        group = ''
        for off in range(offset(start), offset(start) + stop - start, size):
            entry_type, name = d[off], text(offset(struct.unpack_from('<I', d, off + 4)[0]))
            if entry_type & 0x80:      # LOG_GROUP / PARAM_GROUP
                if entry_type & 1:     # ..._START
                    group = name
            else:
                names.add((kind, group, name))
    return names


def from_source(root):
    names = set()
    macro = re.compile(r'^[ \t]*(LOG|PARAM)_(GROUP_START|ADD\w*)\(([^)]*)', re.M)
    for top in (os.path.join(root, 'src'), APP_SRC):
        for folder, _, files in os.walk(top):
            for f in files:
                if not f.endswith('.c'):
                    continue
                group = None
                for kind, what, args in macro.findall(read(os.path.join(folder, f))):
                    args = [a.strip() for a in args.split(',')]
                    if what == 'GROUP_START':
                        group = args[0]
                    elif len(args) > 1:
                        names.add((kind.lower(), group, args[1]))
    return names


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    where = ap.add_mutually_exclusive_group(required=True)
    where.add_argument('--elf')
    where.add_argument('--source', metavar='FIRMWARE_ROOT')
    args = ap.parse_args()

    have = from_elf(args.elf) if args.elf else from_source(args.source)
    wanted = lookups()
    if not wanted:
        sys.exit('check_vars: found no lookups in %s' % APP_SRC)
    missing = [w for w in wanted if w[:3] not in have]
    for kind, group, var, name in missing:
        others = sorted(g for k, g, v in have if k == kind and v == var)
        print('MISSING %s %s.%s (used in %s)%s' % (kind, group, var, name,
              '; it exists in group: ' + ', '.join(others) if others else ''))
    print('check_vars: %d lookups, %d missing' % (len(wanted), len(missing)))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())
