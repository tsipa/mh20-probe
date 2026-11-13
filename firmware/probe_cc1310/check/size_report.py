#!/usr/bin/env python3
"""Flash and RAM use of the probe bootloader and application ELF files (stdlib only).

usage: size_report.py [--note TEXT] bootloader.elf app_a.elf [app_b.elf ...]
Fails if an image exceeds its region (the linker scripts also enforce this).
"""
import struct
import sys
from pathlib import Path

LIMITS = {  # name: (flash origin, flash size)
    'bootloader': (0x00000, 0x02000),
    'app_a': (0x02100, 0x0DF00),
    'app_b': (0x10100, 0x0DF00),
}
SRAM_BASE, SRAM_SIZE = 0x20000000, 0x5000
CCFG_BASE = 0x1FFA8


def elf_info(path):
    b = Path(path).read_bytes()
    if b[:4] != b'\x7fELF' or b[4] != 1 or b[5] != 1:
        raise SystemExit('%s: not a little-endian ELF32 file' % path)
    shoff, = struct.unpack_from('<I', b, 0x20)
    shentsize, shnum, shstrndx = struct.unpack_from('<HHH', b, 0x2E)
    phoff, = struct.unpack_from('<I', b, 0x1C)
    phentsize, phnum = struct.unpack_from('<HH', b, 0x2A)
    secs = [struct.unpack_from('<IIIIIIIIII', b, shoff + i * shentsize) for i in range(shnum)]
    strtab = secs[shstrndx]

    def name(off, tab):
        s = tab[4] + off
        return b[s:b.index(b'\0', s)].decode()

    flash, ram, ccfg = 0, 0, 0
    for sh in secs:
        nm, typ, flags, addr, off, size = sh[0], sh[1], sh[2], sh[3], sh[4], sh[5]
        if not flags & 2 or size == 0:  # SHF_ALLOC
            continue
        if SRAM_BASE <= addr < SRAM_BASE + SRAM_SIZE:
            ram += size
        elif addr == CCFG_BASE:
            ccfg += size
    # Flash = loadable program segments below the CCFG (includes .data initialisers).
    for i in range(phnum):
        ptype, poff, vaddr, paddr, filesz = struct.unpack_from('<IIIII', b, phoff + i * phentsize)
        if ptype == 1 and filesz and paddr < CCFG_BASE:
            flash += filesz
    syms = {}
    for sh in secs:
        if sh[1] == 2:  # SHT_SYMTAB
            link = secs[sh[6]]
            for j in range(sh[5] // 16):
                st_name, st_value, st_size, st_info, st_other, st_shndx = struct.unpack_from('<IIIBBH', b, sh[4] + j * 16)
                if st_name:
                    syms[name(st_name, link)] = st_value
    return flash, ram, ccfg, syms.get('__stack_size', 0)


def main(argv):
    note = ''
    if argv[:1] == ['--note']:
        note, argv = argv[1], argv[2:]
    bad = False
    print('%-12s %22s %26s' % ('image', 'flash (bytes)', 'SRAM (incl. stack)'))
    for path in argv:
        stem = Path(path).stem
        origin, limit = LIMITS.get(stem, (0, 0))
        flash, ram, ccfg, stack = elf_info(path)
        over = limit and flash > limit
        bad |= bool(over) or ram + stack > SRAM_SIZE
        extra = '  + CCFG %d bytes at 0x%05X' % (ccfg, CCFG_BASE) if ccfg else ''
        print('%-12s %7d / %5d (%5.1f%%) %7d / %5d (%5.1f%%)%s%s'
              % (stem, flash, limit, 100.0 * flash / limit if limit else 0, ram + stack, SRAM_SIZE,
                 100.0 * (ram + stack) / SRAM_SIZE, extra, '  OVER LIMIT' if over else ''))
    if note:
        print(note)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
