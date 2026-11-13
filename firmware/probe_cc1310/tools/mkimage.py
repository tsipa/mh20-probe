#!/usr/bin/env python3
"""CC1310 probe image tool (Python 3 standard library only).

Formats are defined in firmware/station/ProbeImageFormat.h; the constants below must match
it (tests/verify_mkimage.py checks them and cross-checks the output with the C validators).

  image    BIN -> slot image (256-byte header + body), state words erased (0xFF)
  bundle   slot A image + slot B image -> station update bundle (probe_bundle.bin)
  factory  bootloader Intel HEX (with CCFG) + slot A image -> probe_factory.hex for JTAG,
           slot A state: seq = 1, confirmed = 0, other state words 0xFF
  info     print what a file contains (image, bundle, Intel HEX)
  verify   like info, exit status 1 if anything is wrong; --sclk-lf / --dcdc also require
           these CCFG settings in every HEX file (the Makefile passes the build options)
  dump     analyse a flash or RAM read-out of a module (e.g. the E70 factory firmware, read
           before the first erase): CCFG settings (LF clock, DC/DC, debug lock, erase) and the
           RF setup commands found in it (front-end mode, bias, TX power, frequency);
           --sclk-lf / --dcdc / --rf-frontend / --rf-bias: exit 1 unless they match
  buildinfo  print the default build time and build id (used by the Makefile)
"""
import argparse
import os
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path

# ---- ProbeImageFormat.h --------------------------------------------------------------------
FLASH_SIZE = 0x20000
SECTOR_SIZE = 0x1000
BOOT_BASE, BOOT_SIZE = 0x00000, 0x02000
SLOT_BASE = (0x02000, 0x10000)
SLOT_SIZE = 0x0E000
NV_BASE = 0x1E000
CCFG_SECTOR = 0x1F000
HEADER_SIZE = 0x100
BODY_MAX = SLOT_SIZE - HEADER_SIZE
MAGIC = 0x4950484D          # "MHPI"
HEADER_VERSION = 1
ERASED, SET = 0xFFFFFFFF, 0x00000000
MAX_TRIALS = 3
OFF = dict(magic=0x00, hdr_version=0x04, slot=0x06, flags=0x07, fw_version=0x08, body_size=0x0C,
           body_crc=0x10, link_addr=0x14, build_time=0x18, build_id=0x1C, header_crc=0x2C,
           seq=0x40, pending=0x44, trial=0x48, confirmed=0x4C, rejected=0x50)
HEADER_CRC_SPAN = 0x2C
STATE_WORDS = ('seq', 'pending', 'trial', 'confirmed', 'rejected')

BUNDLE_MAGIC = 0x4250484D   # "MHPB"
BUNDLE_VERSION = 1
BUNDLE_HEADER_SIZE = 64
BOFF = dict(magic=0x00, version=0x04, count=0x06, fw_version=0x08, img_offset=0x0C, img_size=0x14,
            img_crc=0x1C, header_crc=0x3C)
BUNDLE_MAX_SIZE = BUNDLE_HEADER_SIZE + 2 * SLOT_SIZE

# ---- CC1310 ---------------------------------------------------------------------------------
SRAM_BASE, SRAM_SIZE = 0x20000000, 0x5000
CCFG_BASE, CCFG_SIZE = 0x1FFA8, 0x58
CCFG = dict(mode_conf=0x0C, bl_config=0x30, erase_conf=0x34, tap_dap_0=0x3C, tap_dap_1=0x40,
            image_valid=0x44, prot_31_0=0x48)
SCLK_LF = {0: 'XOSC_HF/1536', 1: 'external', 2: 'XOSC_LF', 3: 'RCOSC_LF'}
# CCFG MODE_CONF bits: DCDC_RECHARGE (27) and DCDC_ACTIVE (26), 0 = the DC/DC is used.
MODE_DCDC_RECHARGE, MODE_DCDC_ACTIVE = 1 << 27, 1 << 26


def crc32(data, crc=0):
    return zlib.crc32(bytes(data), crc) & 0xFFFFFFFF


def rd32(b, o):
    return struct.unpack_from('<I', b, o)[0]


def slot_name(s):
    return 'AB'[s]


class ImageError(Exception):
    pass


# ---- Build info -----------------------------------------------------------------------------
def git(*args):
    try:
        r = subprocess.run(['git', *args], cwd=Path(__file__).resolve().parent, capture_output=True,
                           text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def default_build_time():
    """SOURCE_DATE_EPOCH, else the commit time (reproducible), else now."""
    env = os.environ.get('SOURCE_DATE_EPOCH')
    if env:
        return int(env) & 0xFFFFFFFF
    t = git('log', '-1', '--format=%ct')
    return int(t) if t and t.isdigit() else int(time.time())


def default_build_id():
    """Git commit hash prefix, '+' if the work tree has changes; empty without git."""
    h = git('rev-parse', '--short=12', 'HEAD')
    if not h:
        return ''
    dirty = git('status', '--porcelain', '--untracked-files=no')
    return h + ('+' if dirty else '')


def build_id_bytes(s):
    b = s.encode('ascii')
    if len(b) > 16:
        raise ImageError('build id longer than 16 bytes: %r' % s)
    return b + bytes(16 - len(b))


# ---- Image ----------------------------------------------------------------------------------
def check_vectors(body, slot):
    """The body must start with a Cortex-M vector table linked for this slot."""
    vt = SLOT_BASE[slot] + HEADER_SIZE
    sp, pc = struct.unpack_from('<II', body, 0)
    errs = []
    if not (SRAM_BASE < sp <= SRAM_BASE + SRAM_SIZE) or sp & 3:
        errs.append('initial SP 0x%08X is not a top of stack in SRAM' % sp)
    if not pc & 1 or not (vt + 8 <= (pc & ~1) < vt + len(body)):
        errs.append('reset vector 0x%08X is not a Thumb address inside the slot %s body '
                    '(linked for the other slot?)' % (pc, slot_name(slot)))
    return errs


def make_header(slot, fw_version, body, build_time, build_id):
    h = bytearray(b'\xff' * HEADER_SIZE)
    struct.pack_into('<IHBB', h, 0, MAGIC, HEADER_VERSION, slot, 0xFF)
    struct.pack_into('<IIIII', h, OFF['fw_version'], fw_version, len(body), crc32(body),
                     SLOT_BASE[slot] + HEADER_SIZE, build_time)
    h[OFF['build_id']:OFF['build_id'] + 16] = build_id_bytes(build_id)
    struct.pack_into('<I', h, OFF['header_crc'], crc32(h[:HEADER_CRC_SPAN]))
    return bytes(h)


def make_image(slot, fw_version, body, build_time, build_id):
    if not 8 <= len(body) <= BODY_MAX:
        raise ImageError('body size %d outside 8..%d' % (len(body), BODY_MAX))
    if not 0 <= fw_version <= 0xFFFFFFFF:
        raise ImageError('fw_version must be a u32')
    errs = check_vectors(body, slot)
    if errs:
        raise ImageError('; '.join(errs))
    return make_header(slot, fw_version, body, build_time, build_id) + bytes(body)


def parse_header(h):
    f = {k: rd32(h, OFF[k]) for k in ('magic', 'fw_version', 'body_size', 'body_crc', 'link_addr',
                                      'build_time', 'header_crc') + STATE_WORDS}
    f['hdr_version'] = struct.unpack_from('<H', h, OFF['hdr_version'])[0]
    f['slot'], f['flags'] = h[OFF['slot']], h[OFF['flags']]
    f['build_id'] = bytes(h[OFF['build_id']:OFF['build_id'] + 16])
    return f


def header_errors(h, slot):
    """Mirror of pimg_header_ok, with reasons."""
    if len(h) < HEADER_SIZE:
        return ['header truncated (%d bytes)' % len(h)]
    f = parse_header(h)
    errs = []
    if f['magic'] != MAGIC:
        errs.append('bad magic 0x%08X' % f['magic'])
    if f['hdr_version'] != HEADER_VERSION:
        errs.append('header version %d' % f['hdr_version'])
    if f['slot'] != slot:
        errs.append('header is for slot %d, expected %s' % (f['slot'], slot_name(slot)))
    if f['link_addr'] != SLOT_BASE[slot] + HEADER_SIZE:
        errs.append('link address 0x%08X, expected 0x%08X' % (f['link_addr'], SLOT_BASE[slot] + HEADER_SIZE))
    if not 8 <= f['body_size'] <= BODY_MAX:
        errs.append('body size %d' % f['body_size'])
    if crc32(h[:HEADER_CRC_SPAN]) != f['header_crc']:
        errs.append('header CRC mismatch')
    return errs


def image_errors(img, slot, state='erased'):
    """Mirror of pimg_image_ok plus file-level checks. state: 'erased' (image file, bundle)
    or None (do not check the state words)."""
    errs = header_errors(img, slot)
    if errs:
        return errs
    f = parse_header(img)
    body = img[HEADER_SIZE:HEADER_SIZE + f['body_size']]
    if len(body) != f['body_size']:
        return ['body truncated: %d of %d bytes' % (len(body), f['body_size'])]
    if crc32(body) != f['body_crc']:
        errs.append('body CRC mismatch')
    errs += check_vectors(body, slot)
    if any(b != 0xFF for b in img[0x30:0x40]) or any(b != 0xFF for b in img[0x54:HEADER_SIZE]) or f['flags'] != 0xFF:
        errs.append('reserved header bytes are not 0xFF')
    if state == 'erased':
        for k in STATE_WORDS:
            if f[k] != ERASED:
                errs.append('state word %s = 0x%08X, must be erased in an image file' % (k, f[k]))
    return errs


def describe_header(f):
    bid = f['build_id'].rstrip(b'\0')
    try:
        bid = bid.decode('ascii')
    except UnicodeDecodeError:
        bid = bid.hex()
    state = ' '.join('%s=%08X' % (k, f[k]) for k in STATE_WORDS)
    return ('slot %s  fw_version %d  body %d bytes  crc %08X  link 0x%05X  built %s  id %s\n    %s'
            % (slot_name(f['slot']) if f['slot'] < 2 else f['slot'], f['fw_version'], f['body_size'],
               f['body_crc'], f['link_addr'],
               time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime(f['build_time'])), bid or '-', state))


# ---- Bundle ---------------------------------------------------------------------------------
def make_bundle(img_a, img_b):
    imgs = (bytes(img_a), bytes(img_b))
    for s, img in enumerate(imgs):
        errs = image_errors(img, s)
        if errs:
            raise ImageError('slot %s image: %s' % (slot_name(s), '; '.join(errs)))
        size = HEADER_SIZE + rd32(img, OFF['body_size'])
        if len(img) != size:
            raise ImageError('slot %s image file has %d bytes, header says %d' % (slot_name(s), len(img), size))
    va, vb = (rd32(i, OFF['fw_version']) for i in imgs)
    if va != vb:
        raise ImageError('fw_version differs between the images (%d, %d)' % (va, vb))
    off_a = BUNDLE_HEADER_SIZE
    off_b = (off_a + len(imgs[0]) + 15) & ~15
    out = bytearray(b'\xff' * (off_b + len(imgs[1])))
    struct.pack_into('<IHHI', out, 0, BUNDLE_MAGIC, BUNDLE_VERSION, 2, va)
    struct.pack_into('<II', out, BOFF['img_offset'], off_a, off_b)
    struct.pack_into('<II', out, BOFF['img_size'], len(imgs[0]), len(imgs[1]))
    struct.pack_into('<II', out, BOFF['img_crc'], crc32(imgs[0]), crc32(imgs[1]))
    struct.pack_into('<I', out, BOFF['header_crc'], crc32(out[:BOFF['header_crc']]))
    out[off_a:off_a + len(imgs[0])] = imgs[0]
    out[off_b:off_b + len(imgs[1])] = imgs[1]
    return bytes(out)


def bundle_errors(b):
    """Mirror of pbundle_parse + pbundle_images_ok, with reasons. Returns (errors, info)."""
    if len(b) < BUNDLE_HEADER_SIZE:
        return ['bundle shorter than its header'], None
    if len(b) > BUNDLE_MAX_SIZE:
        return ['bundle larger than %d bytes' % BUNDLE_MAX_SIZE], None
    magic, ver, count, fw = struct.unpack_from('<IHHI', b, 0)
    errs = []
    if magic != BUNDLE_MAGIC:
        errs.append('bad bundle magic 0x%08X' % magic)
    if ver != BUNDLE_VERSION or count != 2:
        errs.append('bundle version %d / count %d' % (ver, count))
    if crc32(b[:BOFF['header_crc']]) != rd32(b, BOFF['header_crc']):
        errs.append('bundle header CRC mismatch')
    if errs:
        return errs, None
    info = dict(fw_version=fw, offset=[], size=[], crc=[])
    for s in range(2):
        o, n, c = (rd32(b, BOFF[k] + 4 * s) for k in ('img_offset', 'img_size', 'img_crc'))
        info['offset'].append(o); info['size'].append(n); info['crc'].append(c)
        if o < BUNDLE_HEADER_SIZE or o & 15 or not HEADER_SIZE + 8 <= n <= SLOT_SIZE or o + n > len(b):
            errs.append('slot %s: bad offset/size %d/%d' % (slot_name(s), o, n))
            continue
        img = b[o:o + n]
        if crc32(img) != c:
            errs.append('slot %s: image CRC mismatch' % slot_name(s))
        e = image_errors(img, s)
        errs += ['slot %s: %s' % (slot_name(s), x) for x in e]
        if not e:
            if HEADER_SIZE + rd32(img, OFF['body_size']) != n:
                errs.append('slot %s: image size %d does not match the header' % (slot_name(s), n))
            if rd32(img, OFF['fw_version']) != fw:
                errs.append('slot %s: fw_version differs from the bundle header' % slot_name(s))
    if not errs and info['offset'][1] < info['offset'][0] + info['size'][0]:
        errs.append('images overlap')
    return errs, info


# ---- Intel HEX ------------------------------------------------------------------------------
class Flash:
    """Sparse 128 KiB flash image: data plus a written-byte mask."""

    def __init__(self):
        self.data = bytearray(b'\xff' * FLASH_SIZE)
        self.used = bytearray(FLASH_SIZE)

    def put(self, addr, blob, what=''):
        if addr < 0 or addr + len(blob) > FLASH_SIZE:
            raise ImageError('%s: data at 0x%X..0x%X is outside the 128 KiB flash' % (what, addr, addr + len(blob)))
        if any(self.used[addr:addr + len(blob)]):
            raise ImageError('%s: overlaps data already placed at 0x%X' % (what, addr))
        self.data[addr:addr + len(blob)] = blob
        self.used[addr:addr + len(blob)] = b'\x01' * len(blob)

    def runs(self):
        a = 0
        while a < FLASH_SIZE:
            if not self.used[a]:
                a += 1
                continue
            e = a
            while e < FLASH_SIZE and self.used[e]:
                e += 1
            yield a, e
            a = e

    def used_in(self, lo, hi):
        return any(self.used[lo:hi])


def read_hex(path):
    fl = Flash()
    base = 0
    seen_eof = False
    for n, line in enumerate(Path(path).read_text().splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if line[0] != ':' or seen_eof:
            raise ImageError('%s:%d: not an Intel HEX record' % (path, n))
        rec = bytes.fromhex(line[1:])
        if len(rec) < 5 or len(rec) != 5 + rec[0] or sum(rec) & 0xFF:
            raise ImageError('%s:%d: bad record length or checksum' % (path, n))
        cnt, addr, typ, data = rec[0], (rec[1] << 8) | rec[2], rec[3], rec[4:-1]
        if typ == 0:
            fl.put(base + addr, data, '%s:%d' % (path, n))
        elif typ == 1:
            seen_eof = True
        elif typ == 2:
            base = int.from_bytes(data, 'big') << 4
        elif typ == 4:
            base = int.from_bytes(data, 'big') << 16
        elif typ in (3, 5):
            pass  # start address: irrelevant for flash programming
        else:
            raise ImageError('%s:%d: unknown record type %d' % (path, n, typ))
    if not seen_eof:
        raise ImageError('%s: no end-of-file record' % path)
    return fl


def write_hex(fl, path, width=16):
    out, upper = [], -1

    def rec(typ, addr, data):
        b = bytes([len(data), (addr >> 8) & 0xFF, addr & 0xFF, typ]) + bytes(data)
        out.append(':' + (b + bytes([(-sum(b)) & 0xFF])).hex().upper())

    for a, e in fl.runs():
        while a < e:
            if a >> 16 != upper:
                upper = a >> 16
                rec(4, 0, upper.to_bytes(2, 'big'))
            n = min(width, e - a, 0x10000 - (a & 0xFFFF))
            rec(0, a & 0xFFFF, fl.data[a:a + n])
            a += n
    rec(1, 0, b'')
    Path(path).write_text('\n'.join(out) + '\n')


def sclk_lf(mode_conf):
    return SCLK_LF[(mode_conf >> 22) & 3]


def dcdc_state(mode_conf):
    """'on' if the DC/DC is used in active mode and for the standby recharge, 'off' if in
    neither, else a description of the mix."""
    active, recharge = not mode_conf & MODE_DCDC_ACTIVE, not mode_conf & MODE_DCDC_RECHARGE
    if active == recharge:
        return 'on' if active else 'off'
    return 'active only' if active else 'recharge only'


def ccfg_expect_errors(mode_conf, expect):
    """expect: {'sclk_lf': 'RCOSC_LF' | 'XOSC_LF', 'dcdc': 'on' | 'off'} (missing keys: no check)."""
    errs = []
    if expect.get('sclk_lf') and sclk_lf(mode_conf) != expect['sclk_lf']:
        errs.append('CCFG: SCLK_LF is %s, the build options say %s' % (sclk_lf(mode_conf), expect['sclk_lf']))
    if expect.get('dcdc') and dcdc_state(mode_conf) != expect['dcdc']:
        errs.append('CCFG: DC/DC %s, the build options say %s' % (dcdc_state(mode_conf), expect['dcdc']))
    return errs


def boot_errors(fl, factory=False, expect=None):
    """Bootloader placement and CCFG checks. factory=False: a bootloader HEX, which may only
    contain the bootloader and the CCFG; factory=True: slots are checked by factory_errors.
    expect: CCFG settings the build options require (ccfg_expect_errors)."""
    errs = []
    if not fl.used_in(0, 8):
        errs.append('no bootloader vector table at address 0')
    else:
        sp, pc = struct.unpack_from('<II', fl.data, 0)
        if not (SRAM_BASE < sp <= SRAM_BASE + SRAM_SIZE) or not pc & 1 or not (pc & ~1) < BOOT_SIZE:
            errs.append('bootloader vectors SP 0x%08X / reset 0x%08X invalid' % (sp, pc))
    if not factory and fl.used_in(BOOT_SIZE, CCFG_SECTOR):
        errs.append('bootloader code beyond 0x%05X (slots or NV sector)' % BOOT_SIZE)
    if fl.used_in(CCFG_SECTOR, CCFG_BASE):
        errs.append('data in the last sector below the CCFG')
    if not all(fl.used[CCFG_BASE:CCFG_BASE + CCFG_SIZE]):
        errs.append('CCFG (88 bytes at 0x%05X) missing or incomplete' % CCFG_BASE)
        return errs
    c = lambda k: rd32(fl.data, CCFG_BASE + CCFG[k])
    if c('image_valid') != 0:
        errs.append('CCFG IMAGE_VALID_CONF = 0x%08X: the ROM would not start the flash image' % c('image_valid'))
    bl = c('bl_config')
    if bl >> 24 == 0xC5:
        errs.append('CCFG: ROM serial bootloader enabled (BOOTLOADER_ENABLE = 0xC5)')
    if bl & 0xFF == 0xC5:
        errs.append('CCFG: ROM bootloader backdoor enabled (BL_ENABLE = 0xC5)')
    if (c('tap_dap_0') >> 16) & 0xFF != 0xC5:
        errs.append('CCFG: CPU debug access (CPU_DAP) disabled')
    if not c('erase_conf') & 0x100:
        errs.append('CCFG: chip erase disabled (the device could never be recovered)')
    if (c('mode_conf') >> 22) & 3 not in (2, 3):
        errs.append('CCFG: SCLK_LF is %s, expected XOSC_LF or RCOSC_LF' % SCLK_LF[(c('mode_conf') >> 22) & 3])
    prot = c('prot_31_0')
    for s in range(SLOT_BASE[0] // SECTOR_SIZE, CCFG_SECTOR // SECTOR_SIZE):
        if not prot >> s & 1:
            errs.append('CCFG: sector %d (0x%05X) is write protected; OTA needs it writable' % (s, s * SECTOR_SIZE))
            break
    return errs + ccfg_expect_errors(c('mode_conf'), expect or {})


def describe_ccfg(fl):
    if not all(fl.used[CCFG_BASE:CCFG_BASE + CCFG_SIZE]):
        return 'CCFG: absent'
    c = lambda k: rd32(fl.data, CCFG_BASE + CCFG[k])
    bl = c('bl_config')
    prot = c('prot_31_0')
    protected = [s for s in range(32) if not prot >> s & 1]
    return ('CCFG: SCLK_LF %s, DC/DC %s, ROM bootloader %s, backdoor %s, CPU DAP %s, chip erase %s, '
            'IMAGE_VALID 0x%08X, write-protected sectors %s'
            % (sclk_lf(c('mode_conf')), dcdc_state(c('mode_conf')), 'on' if bl >> 24 == 0xC5 else 'off',
               'on' if bl & 0xFF == 0xC5 else 'off', 'on' if (c('tap_dap_0') >> 16) & 0xFF == 0xC5 else 'off',
               'allowed' if c('erase_conf') & 0x100 else 'disabled', c('image_valid'),
               ','.join(map(str, protected)) or 'none'))


def make_factory(boot_fl, img_a, seq=1):
    errs = boot_errors(boot_fl)
    if errs:
        raise ImageError('bootloader: ' + '; '.join(errs))
    errs = image_errors(img_a, 0)
    if errs:
        raise ImageError('slot A image: ' + '; '.join(errs))
    img = bytearray(img_a[:HEADER_SIZE + rd32(img_a, OFF['body_size'])])
    struct.pack_into('<I', img, OFF['seq'], seq)
    struct.pack_into('<I', img, OFF['confirmed'], SET)
    fl = Flash()
    for a, e in boot_fl.runs():
        fl.put(a, boot_fl.data[a:e], 'bootloader')
    fl.put(SLOT_BASE[0], img, 'slot A image')
    return fl


def factory_errors(fl, expect=None):
    errs = boot_errors(fl, factory=True, expect=expect)
    img = bytes(fl.data[SLOT_BASE[0]:SLOT_BASE[0] + SLOT_SIZE])
    e = image_errors(img, 0, state=None)
    errs += ['slot A: ' + x for x in e]
    if not e:
        f = parse_header(img)
        want = dict(seq=1, pending=ERASED, trial=ERASED, confirmed=SET, rejected=ERASED)
        for k, v in want.items():
            if f[k] != v:
                errs.append('slot A: %s = 0x%08X, expected 0x%08X' % (k, f[k], v))
        end = SLOT_BASE[0] + HEADER_SIZE + f['body_size']
        if fl.used_in(end, SLOT_BASE[0] + SLOT_SIZE):
            errs.append('slot A: data after the image body')
    if fl.used_in(SLOT_BASE[1], NV_BASE):
        errs.append('slot B is not empty')
    if fl.used_in(NV_BASE, CCFG_SECTOR):
        errs.append('NV sector is not empty')
    return errs


# ---- Boot selection (mirror of pimg_select_boot, for info output) ----------------------------
def trials_used(t):
    return sum(1 for i in range(8) if not t >> i & 1)


def seq_valid(s):
    return s not in (ERASED, 0)


def select_boot(valid, hdr):
    """Returns (kind, slot, reject_slot), kind in NONE/NORMAL/TRIAL/FALLBACK."""
    reject, best = 0xFF, -1

    def better(s):
        return best < 0 or (seq_valid(hdr[s]['seq']) and (not seq_valid(hdr[best]['seq']) or hdr[s]['seq'] > hdr[best]['seq']))

    for s in range(2):
        h = hdr[s]
        if not valid[s] or h['rejected'] != ERASED or h['pending'] != SET or h['confirmed'] == SET:
            continue
        if trials_used(h['trial']) >= MAX_TRIALS:
            reject = s
            continue
        if better(s):
            best = s
    if best >= 0:
        return 'TRIAL', best, reject
    for s in range(2):
        h = hdr[s]
        if not valid[s] or h['rejected'] != ERASED or s == reject or h['confirmed'] != SET:
            continue
        if better(s):
            best = s
    if best >= 0:
        return 'NORMAL', best, reject
    for p in range(2):
        for s in range(2):
            h = hdr[s]
            if not valid[s] or (p == 0 and (h['rejected'] != ERASED or s == reject)):
                continue
            if better(s):
                best = s
        if best >= 0:
            return 'FALLBACK', best, reject
    return 'NONE', 0, reject


# ---- File type detection and reports -----------------------------------------------------------
def load(path):
    p = Path(path)
    raw = p.read_bytes()
    if raw[:1] == b':':
        return 'hex', read_hex(p)
    if len(raw) >= 4 and rd32(raw, 0) == BUNDLE_MAGIC:
        return 'bundle', raw
    if len(raw) >= 4 and rd32(raw, 0) == MAGIC:
        return 'image', raw
    return 'unknown', raw


def report(path, out=print, expect=None):
    """Prints a description; returns the list of errors. expect: CCFG settings every HEX file
    must have (ccfg_expect_errors)."""
    kind, obj = load(path)
    out('%s: %s' % (path, kind))
    if kind == 'image':
        slot = obj[OFF['slot']] if len(obj) > OFF['slot'] else 0
        errs = image_errors(obj, slot if slot < 2 else 0)
        if len(obj) >= HEADER_SIZE:
            out('  ' + describe_header(parse_header(obj)))
        if not errs and len(obj) != HEADER_SIZE + rd32(obj, OFF['body_size']):
            errs.append('file has %d bytes, header says %d' % (len(obj), HEADER_SIZE + rd32(obj, OFF['body_size'])))
        return errs
    if kind == 'bundle':
        errs, info = bundle_errors(obj)
        if info:
            out('  fw_version %d, %d bytes' % (info['fw_version'], len(obj)))
            for s in range(2):
                o = info['offset'][s]
                out('  image %s at %d, %d bytes, crc %08X' % (slot_name(s), o, info['size'][s], info['crc'][s]))
                if o + HEADER_SIZE <= len(obj):
                    out('    ' + describe_header(parse_header(obj[o:o + HEADER_SIZE])))
        return errs
    if kind == 'hex':
        fl = obj
        for a, e in fl.runs():
            out('  0x%05X..0x%05X  %6d bytes' % (a, e - 1, e - a))
        out('  ' + describe_ccfg(fl))
        has_a = fl.used_in(SLOT_BASE[0], SLOT_BASE[0] + HEADER_SIZE)
        if not has_a:  # bootloader only
            return boot_errors(fl, expect=expect)
        errs = factory_errors(fl, expect)
        valid, hdr = [], []
        for s in range(2):
            img = bytes(fl.data[SLOT_BASE[s]:SLOT_BASE[s] + SLOT_SIZE])
            hdr.append(parse_header(img))
            valid.append(not image_errors(img, s, state=None))
            if valid[s]:
                out('  slot %s: ' % slot_name(s) + describe_header(hdr[s]))
        kind_, slot, rej = select_boot(valid, hdr)
        out('  boot selection: %s%s' % (kind_, '' if kind_ == 'NONE' else ' slot ' + slot_name(slot)))
        if kind_ != 'NORMAL' or slot != 0:
            errs.append('boot selection is %s, expected NORMAL slot A' % kind_)
        return errs
    return ['unrecognised file (not an image, bundle or Intel HEX)']


# ---- Read-out of a module (dump) -----------------------------------------------------------------
# A flash read-out of a module's factory firmware tells what its maker configured: the CCFG
# (LF clock source, DC/DC use, debug lock, erase permissions) and the RF setup command
# (front-end mode and bias of the module's RF network). CC13x0 layouts: radio operation header
# (commandNo, status, pNextOp, startTime, startTrigger, condition) = 14 bytes, then the
# command fields (rf_prop_cmd.h, rf_common_cmd.h).
CMD_PROP_RADIO_DIV_SETUP, CMD_FS = 0x3807, 0x0803
LO_DIVIDERS = (0, 2, 4, 5, 6, 10, 12, 15, 30)
FRONT_END = {0: 'differential', 1: 'single-ended RF_P', 2: 'single-ended RF_N', 3: 'antenna diversity, RF_P first',
             4: 'antenna diversity, RF_N first', 5: 'single-ended RF_P, external front-end control',
             6: 'single-ended RF_N, external front-end control'}


def load_readout(path, base):
    """(start address, bytes) of a read-out: Intel HEX at its flash addresses (gaps read as
    erased) or a raw binary that starts at base."""
    raw = Path(path).read_bytes()
    if raw[:1] == b':':
        fl = read_hex(path)
        runs = list(fl.runs())
        if not runs:
            raise ImageError('%s: no data' % path)
        return runs[0][0], bytes(fl.data[runs[0][0]:runs[-1][1]])
    if not raw:
        raise ImageError('%s: empty file' % path)
    return base, raw


def readout_ccfg(base, mem):
    """Description lines of the CCFG and its MODE_CONF, or (lines, None) if not covered."""
    o = CCFG_BASE - base
    if o < 0 or o + CCFG_SIZE > len(mem):
        return ['CCFG: not in the read-out (the last 88 bytes of the flash, 0x1FFA8..0x1FFFF)'], None
    c = lambda k: rd32(mem, o + CCFG[k])
    mode, bl, erase, t0, t1 = c('mode_conf'), c('bl_config'), c('erase_conf'), c('tap_dap_0'), c('tap_dap_1')
    taps = (('CPU DAP', t0 >> 16), ('PRCM TAP', t0 >> 8), ('TEST TAP', t0), ('PBIST2 TAP', t1 >> 16),
            ('PBIST1 TAP', t1 >> 8), ('WUC/AON TAP', t1))
    prot = c('prot_31_0')
    # 24 MHz crystal load trim: XOSC_CAP_MOD (bit 17) 0 applies the signed XOSC_CAPARRAY_DELTA
    # (bits 15:8) to the factory-trimmed cap array. A module maker may trim it for its crystal;
    # our ccfg.c keeps TI's default (no change), which would move the carrier by that trim.
    delta = mode >> 8 & 0xFF
    xosc = ('TI default (XOSC_CAP_MOD 1, no change)' if mode >> 17 & 1 else
            'MODIFIED, delta %+d (XOSC_CAP_MOD 0, XOSC_CAPARRAY_DELTA 0x%02X): set the same in bootloader/ccfg.c'
            % ((delta ^ 0x80) - 0x80, delta))
    lines = ['CCFG MODE_CONF 0x%08X: SCLK_LF %s, DC/DC %s' % (mode, sclk_lf(mode), dcdc_state(mode)),
             'CCFG 24 MHz crystal cap array: ' + xosc,
             'CCFG debug access: ' + ', '.join('%s %s' % (k, 'on' if v & 0xFF == 0xC5 else 'off') for k, v in taps),
             'CCFG erase: chip erase %s, bank erase %s' % ('allowed' if erase & 0x100 else 'DISABLED',
                                                          'allowed' if erase & 1 else 'disabled'),
             'CCFG ROM serial bootloader %s, backdoor %s'
             % ('on' if bl >> 24 == 0xC5 else 'off', 'on (DIO%d, active %s)' % (bl >> 8 & 0xFF, 'high' if bl >> 16 & 1
                                                                                else 'low') if bl & 0xFF == 0xC5 else 'off'),
             'CCFG IMAGE_VALID 0x%08X, write-protected sectors %s'
             % (c('image_valid'), ','.join(str(i) for i in range(32) if not prot >> i & 1) or 'none')]
    if (t0 >> 16) & 0xFF != 0xC5:
        lines.append('NOTE: the CPU debug port is locked; only a chip erase over cJTAG can unlock the chip%s'
                     % ('' if erase & 0x100 else ', and chip erase is DISABLED: the chip can never be reprogrammed'))
    return lines, mode


def readout_rf(base, mem):
    """(description lines, [(address, frontEndMode, biasMode)]) of the RF setup commands
    (CMD_PROP_RADIO_DIV_SETUP, CMD_FS) found at 4-byte aligned addresses, with plausibility
    checks against random data."""
    lines, setups = [], []
    u16 = lambda o: struct.unpack_from('<H', mem, o)[0]
    for o in range(0, len(mem) - 36, 4):
        cmd, status = u16(o), u16(o + 2)
        if status > 0x0FFF:
            continue
        if cmd == CMD_PROP_RADIO_DIV_SETUP:
            mod, rate, cfg = u16(o + 14), rd32(mem, o + 16), u16(o + 24)
            centre, lodiv = u16(o + 32), mem[o + 36]
            if mod & 7 > 2 or cfg & 7 not in FRONT_END or lodiv not in LO_DIVIDERS or not 100 <= centre <= 1100:
                continue
            setups.append((base + o, cfg & 7, cfg >> 3 & 1))
            prescale, word = rate & 0xFF, rate >> 8 & 0x1FFFFF
            kbps = 24e3 * word / (prescale * 2 ** 20) if prescale else 0.0
            lines.append('RF: CMD_PROP_RADIO_DIV_SETUP at 0x%08X: frontEndMode %d (%s), biasMode %d (%s), '
                         'txPower 0x%04X, centerFreq %d MHz, loDivider %d, intFreq 0x%04X, rxBw 0x%02X, '
                         '%s %.2f kbps, deviation %.2f kHz, overrides at 0x%08X'
                         % (base + o, cfg & 7, FRONT_END[cfg & 7], cfg >> 3 & 1, 'external' if cfg >> 3 & 1 else 'internal',
                            u16(o + 26), centre, lodiv, u16(o + 34), mem[o + 20],
                            ('FSK', 'GFSK', 'OOK')[mod & 7], kbps, (mod >> 3) * 0.25, rd32(mem, o + 28)))
        elif cmd == CMD_FS:
            freq, fract = u16(o + 14), u16(o + 16)
            if 100 <= freq <= 1100:
                lines.append('RF: CMD_FS at 0x%08X: %.4f MHz' % (base + o, freq + fract / 65536.0))
    if not setups:
        lines.append('RF: no CMD_PROP_RADIO_DIV_SETUP found. Initialised data may be stored compressed in '
                     'flash: read the RAM (0x20000000..0x20004FFF) while the factory firmware runs and '
                     'analyse it with --base 0x20000000.')
    return lines, setups


def dump_report(path, base, expect, out=print):
    """Prints the analysis of a read-out; returns the list of errors. expect: CCFG settings
    (ccfg_expect_errors) and 'rf_frontend' / 'rf_bias' that every CMD_PROP_RADIO_DIV_SETUP
    found must have (missing or None: no check)."""
    start, mem = load_readout(path, base)
    out('%s: read-out 0x%08X..0x%08X (%d bytes)' % (path, start, start + len(mem) - 1, len(mem)))
    lines, mode = readout_ccfg(start, mem)
    rf_lines, setups = readout_rf(start, mem)
    for x in lines + rf_lines:
        out('  ' + x)
    errs = []
    if expect.get('sclk_lf') or expect.get('dcdc'):
        errs += ['CCFG not in the read-out'] if mode is None else ccfg_expect_errors(mode, expect)
    want = [(k, i, expect.get(k)) for i, k in ((1, 'rf_frontend'), (2, 'rf_bias')) if expect.get(k) is not None]
    if want and not setups:
        errs.append('RF: no CMD_PROP_RADIO_DIV_SETUP in the read-out')
    for s in setups:
        errs += ['RF: CMD_PROP_RADIO_DIV_SETUP at 0x%08X: %s %d, expected %d'
                 % (s[0], ('frontEndMode', 'biasMode')[i - 1], s[i], v) for k, i, v in want if s[i] != v]
    return errs


# ---- Command line --------------------------------------------------------------------------------
def parse_slot(s):
    s = s.upper()
    if s not in ('A', 'B', '0', '1'):
        raise argparse.ArgumentTypeError('slot must be A or B')
    return 0 if s in ('A', '0') else 1


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('image', help='build a slot image from a raw binary')
    a.add_argument('bin')
    a.add_argument('--slot', type=parse_slot, required=True)
    a.add_argument('--version', type=lambda x: int(x, 0), required=True, help='fw_version (u32)')
    a.add_argument('--build-time', type=lambda x: int(x, 0), help='unix seconds (default: SOURCE_DATE_EPOCH, commit time, now)')
    a.add_argument('--build-id', help='up to 16 ASCII chars (default: git hash, + if modified)')
    a.add_argument('-o', '--output', required=True)
    b = sub.add_parser('bundle', help='build the station bundle from the two slot images')
    b.add_argument('image_a')
    b.add_argument('image_b')
    b.add_argument('-o', '--output', required=True)
    f = sub.add_parser('factory', help='build the JTAG factory HEX')
    f.add_argument('--boot', required=True, help='bootloader Intel HEX including the CCFG')
    f.add_argument('--image', required=True, help='slot A image')
    f.add_argument('--seq', type=lambda x: int(x, 0), default=1)
    f.add_argument('-o', '--output', required=True)
    def expect_args(x):
        x.add_argument('--sclk-lf', choices=('XOSC_LF', 'RCOSC_LF'), help='required CCFG LF clock source')
        x.add_argument('--dcdc', choices=('on', 'off'), help='required CCFG DC/DC use (active and recharge)')
    i = sub.add_parser('info', help='describe files')
    i.add_argument('files', nargs='+')
    v = sub.add_parser('verify', help='describe files, exit 1 on any error')
    v.add_argument('files', nargs='+')
    expect_args(v)
    d = sub.add_parser('dump', help='analyse a flash or RAM read-out of a module (CCFG, RF setup)')
    d.add_argument('file', help='Intel HEX (flash addresses) or raw binary')
    d.add_argument('--base', type=lambda x: int(x, 0), default=0,
                   help='address of the first byte of a raw binary (default 0, the flash; 0x20000000 for RAM)')
    expect_args(d)
    d.add_argument('--rf-frontend', type=int, choices=sorted(FRONT_END), help='required frontEndMode of every RF setup')
    d.add_argument('--rf-bias', type=int, choices=(0, 1), help='required biasMode of every RF setup')
    sub.add_parser('buildinfo', help='print the default build time and build id')
    args = p.parse_args(argv)
    try:
        if args.cmd == 'image':
            body = Path(args.bin).read_bytes()
            bt = default_build_time() if args.build_time is None else args.build_time
            bid = default_build_id() if args.build_id is None else args.build_id
            bid = '' if bid == '-' else bid
            img = make_image(args.slot, args.version, body, bt & 0xFFFFFFFF, bid)
            Path(args.output).write_bytes(img)
            print('%s: slot %s, fw_version %d, body %d bytes (%.1f%% of %d)'
                  % (args.output, slot_name(args.slot), args.version, len(body), 100.0 * len(body) / BODY_MAX, BODY_MAX))
        elif args.cmd == 'bundle':
            out = make_bundle(Path(args.image_a).read_bytes(), Path(args.image_b).read_bytes())
            Path(args.output).write_bytes(out)
            print('%s: %d bytes' % (args.output, len(out)))
        elif args.cmd == 'factory':
            if not 1 <= args.seq < ERASED:
                raise ImageError('seq must be 1..0xFFFFFFFE')
            fl = make_factory(read_hex(args.boot), Path(args.image).read_bytes(), args.seq)
            write_hex(fl, args.output)
            print('%s: bootloader + CCFG + slot A (seq %d, confirmed)' % (args.output, args.seq))
        elif args.cmd == 'buildinfo':
            print(default_build_time(), default_build_id() or '-')
        elif args.cmd == 'dump':
            errs = dump_report(args.file, args.base, dict(sclk_lf=args.sclk_lf, dcdc=args.dcdc,
                                                          rf_frontend=args.rf_frontend, rf_bias=args.rf_bias))
            for e in errs:
                print('  ERROR: ' + e)
            return 1 if errs else 0
        else:
            expect = dict(sclk_lf=getattr(args, 'sclk_lf', None), dcdc=getattr(args, 'dcdc', None))
            bad = 0
            for path in args.files:
                errs = report(path, expect=expect)
                for e in errs:
                    print('  ERROR: ' + e)
                bad += bool(errs)
                if not errs:
                    print('  OK')
            if args.cmd == 'verify' and bad:
                return 1
    except (ImageError, OSError, ValueError) as e:
        print('mkimage: error: %s' % e, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
