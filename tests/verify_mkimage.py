"""Check firmware/probe_cc1310/tools/mkimage.py against ProbeImageFormat.h, and the probe's
platform layer (app/main.c, bootloader/boot.c) on a host model of the CC13x0 SDK.

Builds slot images, a station bundle and a factory HEX from synthetic binaries, checks every
header field, and runs the C validators (tests/probe_bundle_wasm.cpp -> probe_bundle.wasm) on
the produced files. The wasm is built here with Zig/Clang if scripts/test.py has not built it.

Section 8 compiles app/main.c and bootloader/boot.c against the host model in
firmware/probe_cc1310/check/host (fake driverlib, PIN, RF, Power, ClockP; time, watchdog,
radio and contact input simulated) and checks the watchdog, the fault handler (reset, or the
BOARD_FAULT_HALT halt loop), the bootloader's trial boot and shutdown, the contact edge
timestamps, the battery reading under TX load, the debug UART pin, and the protocol 4 hooks (the
AWAKE directive holding the power constraints, the SIM directive driving the contact simulator). It proves the platform logic against the model, not the TI drivers or the hardware.

Section 8 also holds the version 11 equivalence: golden digests of seven scenarios recorded from
the version 11 firmware (`--record-v11` prints them), which the builds with power mode 2, the
trial confirmed at the first reply and no boot HELLO phase must reproduce.

Section 9 checks the diagnostics: the journal in SRAM across modelled resets (states, boot count,
raw reset registers, planned causes), the DC/DC bits cleared at the start, the stats lines and
their timing, the post-mortem ring, the ClockP guard (period, boot race, a lost tick, service
latency) and the bench test variants BOARD_TEST_RESETS and BOARD_TEST_CLOCKP_DROP.

Section 10 checks version 12: power modes 0 and 1 (BOARD_POWER_MODE: the constraints held for good
or idle only, the watchdog fed in 1 s chunks, the JTAG domain left on, an AWAKE, no window), the
uncapped debug window, deferred and never-confirm trials (BOARD_TRIAL_CONFIRM_S: lines, planned
resets, journal causes, a closure cut 60 s after the expiry), the bootloader's trial cap end to end,
the boot HELLO phase of the default build (BOARD_BOOT_HELLO_S; also a station's SLEEP ending it) and of
the plan's bench option sets (power modes 0 and 1, 120 s), and the options record of every build.

Section 11 checks version 17, the DC/DC converter switched on the fly (BOARD_DCDC_RUNTIME 1 dry run, 2 real):
the boot gate (every reset source, lost and other-layout journals, an open attempt, DC/DC bits found set, the
failure record and its reflash rule, RUNTIME=0 images passing the journal words on), the enable conditions, every
revert trigger with the model's PWRCTL watch and DC/DC / radio faults (no inductor, a converter that does not switch
off or on), the dry run (no PWRCTL change, the schedule of the RUNTIME=0 build), BOARD_TEST_RESET_REASON, the log
lines, the stats line, the ring records, the power modes, the field build and the bootloader's trial cap end to end.
"""
from pathlib import Path
import hashlib
import importlib.util
import json
import os
import random
import re
import struct
import subprocess
import sys
import tempfile
import zlib

import wasmtime

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / 'firmware/probe_cc1310'
HDR = ROOT / 'firmware/station/ProbeImageFormat.h'
WASM = ROOT / 'build/tests/probe_bundle.wasm'
SRC = ROOT / 'tests/probe_bundle_wasm.cpp'
EXPORTS = ['buf', 'buf_size', 'pbundle_parse', 'bundle_info', 'pbundle_images_ok', 'pimg_header_ok',
           'pimg_image_ok', 'crc32', 'select_boot']

sys.dont_write_bytecode = True  # keep the source tree clean
sys.path.insert(0, str(FW / 'tools'))
import mkimage as mk  # noqa: E402


def build_wasm():
    if WASM.is_file() and WASM.stat().st_mtime >= max(SRC.stat().st_mtime, HDR.stat().st_mtime):
        return
    spec = importlib.util.find_spec('ziglang')
    if spec is None:
        raise SystemExit('ziglang is required to build %s (pip install -r requirements-dev.txt)' % WASM.name)
    zigroot = Path(spec.origin).parent
    zig = zigroot / ('zig.exe' if os.name == 'nt' else 'zig')
    WASM.parent.mkdir(parents=True, exist_ok=True)
    obj = WASM.with_suffix('.o')
    subprocess.run([str(zig), 'clang', '-target', 'wasm32', '-ffreestanding', '-ffunction-sections', '-fdata-sections',
                    '-fno-exceptions', '-fno-rtti', '-isystem', str(zigroot / 'lib/include'),
                    '-I', str(ROOT / 'firmware/station'), '-std=c++17', '-O2', '-c', str(SRC), '-o', str(obj)], check=True)
    subprocess.run([str(zig), 'wasm-ld', '--no-entry', '--export-memory'] + ['--export=' + e for e in EXPORTS] +
                   [str(obj), '-o', str(WASM)], check=True)


build_wasm()
engine = wasmtime.Engine()
store = wasmtime.Store(engine)
inst = wasmtime.Instance(store, wasmtime.Module.from_file(engine, str(WASM)), [])
ex = inst.exports(store)
mem = ex['memory']


def call(name, *args):
    return ex[name](store, *args) & 0xFFFFFFFF  # wasm i32 results arrive signed


BUF, BUF_SIZE = call('buf'), call('buf_size')


def load(data):
    assert len(data) <= BUF_SIZE
    mem.write(store, bytes(data), BUF)


# ---- 1. Constants against the C header --------------------------------------------------------
defs = {m.group(1): int(m.group(2), 0) for m in
        re.finditer(r'#define\s+(P(?:IMG|BUNDLE)_\w+)\s+\(?(0x[0-9A-Fa-f]+|\d+)u?\)?', HDR.read_text())}
expect = {
    'PIMG_FLASH_SIZE': mk.FLASH_SIZE, 'PIMG_SECTOR_SIZE': mk.SECTOR_SIZE, 'PIMG_BOOT_SIZE': mk.BOOT_SIZE,
    'PIMG_SLOT_A_BASE': mk.SLOT_BASE[0], 'PIMG_SLOT_B_BASE': mk.SLOT_BASE[1], 'PIMG_SLOT_SIZE': mk.SLOT_SIZE,
    'PIMG_NV_BASE': mk.NV_BASE, 'PIMG_CCFG_SECTOR': mk.CCFG_SECTOR, 'PIMG_HEADER_SIZE': mk.HEADER_SIZE,
    'PIMG_MAGIC': mk.MAGIC, 'PIMG_HEADER_VERSION': mk.HEADER_VERSION, 'PIMG_MAX_TRIALS': mk.MAX_TRIALS,
    'PIMG_HEADER_CRC_SPAN': mk.HEADER_CRC_SPAN, 'PBUNDLE_MAGIC': mk.BUNDLE_MAGIC,
    'PBUNDLE_VERSION': mk.BUNDLE_VERSION, 'PBUNDLE_HEADER_SIZE': mk.BUNDLE_HEADER_SIZE,
}
expect.update({'PIMG_OFF_' + k.upper(): v for k, v in mk.OFF.items() if k not in ('body_crc', 'link_addr')})
expect.update({'PIMG_OFF_BODY_CRC': mk.OFF['body_crc'], 'PIMG_OFF_LINK_ADDR': mk.OFF['link_addr']})
expect.update({'PBUNDLE_OFF_' + k.upper(): v for k, v in mk.BOFF.items()})
for name, value in expect.items():
    assert defs.get(name) == value, '%s: header %r, mkimage %r' % (name, defs.get(name), value)
assert call('crc32', BUF, 0) == 0
load(b'123456789')
assert call('crc32', 0, 9) == 0xCBF43926 == zlib.crc32(b'123456789')
print('PASS: mkimage constants match ProbeImageFormat.h (%d values), CRC-32 check value.' % len(expect))


# ---- 2. Synthetic application binaries ---------------------------------------------------------
def app_bin(slot, size, seed):
    vt = mk.SLOT_BASE[slot] + mk.HEADER_SIZE
    rnd = random.Random(seed)
    body = bytearray(rnd.getrandbits(8) for _ in range(size))
    struct.pack_into('<II', body, 0, mk.SRAM_BASE + mk.SRAM_SIZE, vt + 0xC9)  # SP, Thumb reset handler
    return bytes(body)


def ccfg(image_valid=0, bl=0x0001FFFF, tap0=0xFFC5C5C5, erase=0xFFFFFFFF, sclk=2, prot=0x7FFFFFFC, dcdc=0, cap=None):
    """dcdc: MODE_CONF bits 27 (DCDC_RECHARGE) and 26 (DCDC_ACTIVE) that are 0 (= use the DC/DC): 0 none,
    3 both, 2 recharge only. cap: XOSC_CAPARRAY_DELTA byte applied (XOSC_CAP_MOD 0), None = TI default."""
    c = bytearray(b'\xff' * mk.CCFG_SIZE)
    mode = (0xFFFFFFFF & ~(3 << 22) & ~(dcdc << 26)) | sclk << 22
    if cap is not None:
        mode = mode & ~(1 << 17) & ~(0xFF << 8) | cap << 8
    struct.pack_into('<I', c, mk.CCFG['mode_conf'], mode)
    for k, v in (('bl_config', bl), ('tap_dap_0', tap0), ('erase_conf', erase), ('image_valid', image_valid),
                 ('prot_31_0', prot)):
        struct.pack_into('<I', c, mk.CCFG[k], v)
    return bytes(c)


def boot_hex(path, code_size=3000, extra=None, **kw):
    fl = mk.Flash()
    code = bytearray(random.Random(7).getrandbits(8) for _ in range(code_size))
    struct.pack_into('<II', code, 0, mk.SRAM_BASE + mk.SRAM_SIZE, 0x101)
    fl.put(0, code, 'boot')
    fl.put(mk.CCFG_BASE, ccfg(**kw), 'ccfg')
    if extra:
        fl.put(extra[0], extra[1], 'extra')
    mk.write_hex(fl, path)


def run_cli(*args, ok=True):
    r = subprocess.run([sys.executable, str(FW / 'tools/mkimage.py'), *map(str, args)], capture_output=True, text=True)
    assert (r.returncode == 0) == ok, (args, r.stdout, r.stderr)
    return r.stdout + r.stderr


def u32(b, o):
    return struct.unpack_from('<I', b, o)[0]


with tempfile.TemporaryDirectory() as tmp:
    t = Path(tmp)
    bins = {}
    for s, size in ((0, 23456), (1, 23461)):
        bins[s] = t / ('app_%s.bin' % 'ab'[s])
        bins[s].write_bytes(app_bin(s, size, 100 + s))
    bt, bid = 1767225600, 'abcdef123456+'
    for s in range(2):
        run_cli('image', bins[s], '--slot', 'AB'[s], '--version', 42, '--build-time', bt, '--build-id', bid,
                '-o', t / ('img_%s.img' % 'ab'[s]))
    img = {s: (t / ('img_%s.img' % 'ab'[s])).read_bytes() for s in range(2)}

    # ---- 3. Every header field -------------------------------------------------------------------
    for s in range(2):
        h, body = img[s][:256], img[s][256:]
        assert body == bins[s].read_bytes() and len(img[s]) == 256 + len(body)
        assert u32(h, 0x00) == 0x4950484D and h[0:4] == b'MHPI'
        assert struct.unpack_from('<H', h, 0x04)[0] == 1 and h[0x06] == s and h[0x07] == 0xFF
        assert u32(h, 0x08) == 42 and u32(h, 0x0C) == len(body)
        assert u32(h, 0x10) == zlib.crc32(body) & 0xFFFFFFFF
        assert u32(h, 0x14) == (0x2100, 0x10100)[s] and u32(h, 0x18) == bt
        assert h[0x1C:0x2C] == bid.encode() + bytes(16 - len(bid))
        assert u32(h, 0x2C) == zlib.crc32(h[:0x2C]) & 0xFFFFFFFF
        assert h[0x30:0x40] == b'\xff' * 16 and h[0x40:0x54] == b'\xff' * 20 and h[0x54:] == b'\xff' * 172
        load(img[s])
        assert call('pimg_header_ok', 0, s) == 1 and call('pimg_image_ok', 0, s) == 1
        assert call('pimg_header_ok', 0, 1 - s) == 0 and call('pimg_image_ok', 0, 1 - s) == 0
        assert mk.image_errors(img[s], s) == []
    print('PASS: slot images: every header field, body, and the C header/image validators.')

    # ---- 4. Bundle ---------------------------------------------------------------------------------
    run_cli('bundle', t / 'img_a.img', t / 'img_b.img', '-o', t / 'bundle.bin')
    bun = (t / 'bundle.bin').read_bytes()
    off_b = (64 + len(img[0]) + 15) & ~15
    assert len(bun) == off_b + len(img[1]) <= 64 + 2 * mk.SLOT_SIZE
    assert u32(bun, 0) == 0x4250484D and struct.unpack_from('<HH', bun, 4) == (1, 2) and u32(bun, 8) == 42
    assert struct.unpack_from('<6I', bun, 0x0C) == (64, off_b, len(img[0]), len(img[1]),
                                                    zlib.crc32(img[0]) & 0xFFFFFFFF, zlib.crc32(img[1]) & 0xFFFFFFFF)
    assert bun[0x24:0x3C] == b'\xff' * 24 and u32(bun, 0x3C) == zlib.crc32(bun[:0x3C]) & 0xFFFFFFFF
    assert bun[64:64 + len(img[0])] == img[0] and bun[off_b:] == img[1]
    assert bun[64 + len(img[0]):off_b] == b'\xff' * (off_b - 64 - len(img[0]))
    load(bun)
    assert call('pbundle_parse', len(bun)) == 1 and call('pbundle_images_ok') == 1
    assert [call('bundle_info', i) for i in range(7)] == [42, 64, off_b, len(img[0]), len(img[1]),
                                                          zlib.crc32(img[0]) & 0xFFFFFFFF, zlib.crc32(img[1]) & 0xFFFFFFFF]
    assert call('pimg_image_ok', 64, 0) == 1 and call('pimg_image_ok', off_b, 1) == 1
    assert call('pbundle_parse', len(bun) - 1) == 0  # truncated upload
    assert 'OK' in run_cli('verify', t / 'bundle.bin')
    # Corruptions: the C parser (station) and mkimage verify must both reject them.
    for where, what in ((5, 'bundle header'), (64 + 0x10, 'image A header'), (64 + 300, 'image A body'),
                        (off_b + 1000, 'image B body'), (len(bun) - 1, 'last byte')):
        bad = bytearray(bun)
        bad[where] ^= 0x01
        load(bad)
        c_ok = call('pbundle_parse', len(bad)) and call('pbundle_images_ok')
        assert not c_ok, what
        (t / 'bad.bin').write_bytes(bad)
        run_cli('verify', t / 'bad.bin', ok=False)
    print('PASS: bundle layout and fields; C pbundle_parse/pbundle_images_ok accept it and reject 5 corruptions.')

    # ---- 5. Factory HEX -----------------------------------------------------------------------------
    boot_hex(t / 'boot.hex')
    run_cli('factory', '--boot', t / 'boot.hex', '--image', t / 'img_a.img', '-o', t / 'factory.hex')
    out = run_cli('verify', t / 'factory.hex')
    assert 'boot selection: NORMAL slot A' in out and 'OK' in out, out
    fl = mk.read_hex(t / 'factory.hex')
    runs = list(fl.runs())
    assert runs == [(0, 3000), (0x2000, 0x2000 + len(img[0])), (mk.CCFG_BASE, 0x20000)], runs
    a = bytes(fl.data[0x2000:0x2000 + len(img[0])])
    assert a[:0x40] == img[0][:0x40] and a[0x54:] == img[0][0x54:]
    assert struct.unpack_from('<5I', a, 0x40) == (1, 0xFFFFFFFF, 0xFFFFFFFF, 0, 0xFFFFFFFF)
    assert fl.data[mk.CCFG_BASE:] == ccfg()
    load(bytes(fl.data))
    assert call('pimg_image_ok', 0x2000, 0) == 1 and call('pimg_image_ok', 0x10000, 1) == 0
    assert call('select_boot') == (1 | 0 << 8 | 0xFF << 16)  # PIMG_BOOT_NORMAL, slot A, no reject
    # Intel HEX syntax: checksums and extended linear address records.
    lines = (t / 'factory.hex').read_text().split()
    assert lines[-1] == ':00000001FF' and ':020000040001F9' in lines
    assert all(sum(bytes.fromhex(x[1:])) & 0xFF == 0 for x in lines)
    print('PASS: factory HEX: bootloader + CCFG + slot A (seq 1, confirmed), C boot selection = NORMAL slot A.')

    # ---- 6. Refusals ------------------------------------------------------------------------------------
    def refuses(args, text):
        msg = run_cli(*args, ok=False)
        assert text in msg, (args, msg)

    refuses(('image', bins[0], '--slot', 'B', '--version', 1, '-o', t / 'x'), 'linked for the other slot')
    (t / 'tiny.bin').write_bytes(b'\0' * 4)
    refuses(('image', t / 'tiny.bin', '--slot', 'A', '--version', 1, '-o', t / 'x'), 'body size')
    (t / 'huge.bin').write_bytes(app_bin(0, mk.BODY_MAX + 1, 1))
    refuses(('image', t / 'huge.bin', '--slot', 'A', '--version', 1, '-o', t / 'x'), 'body size')
    run_cli('image', bins[1], '--slot', 'B', '--version', 43, '-o', t / 'img_b43.img')
    refuses(('bundle', t / 'img_a.img', t / 'img_b43.img', '-o', t / 'x'), 'fw_version differs')
    refuses(('bundle', t / 'img_b.img', t / 'img_a.img', '-o', t / 'x'), 'slot A image')
    for kw, text in ((dict(image_valid=0x2100), 'IMAGE_VALID'), (dict(tap0=0xFF00C5C5), 'CPU debug'),
                     (dict(bl=0xC501FFC5), 'backdoor'), (dict(bl=0xC501FFC5), 'ROM serial bootloader enabled'),
                     (dict(bl=0xC500FFFF), 'ROM serial bootloader enabled'), (dict(bl=0x0000FFC5), 'backdoor'),
                     (dict(prot=0x7FFFFFF8), 'write protected'),
                     (dict(erase=0xFFFFFEFF), 'chip erase'), (dict(sclk=0), 'SCLK_LF'),
                     (dict(extra=(0x2000, b'\0' * 16)), 'bootloader code beyond'),
                     (dict(code_size=0x2001), 'bootloader code beyond')):
        boot_hex(t / 'badboot.hex', **kw)
        refuses(('factory', '--boot', t / 'badboot.hex', '--image', t / 'img_a.img', '-o', t / 'x'), text)
    refuses(('factory', '--boot', t / 'boot.hex', '--image', t / 'img_b.img', '-o', t / 'x'), 'slot A image')
    (t / 'trunc.hex').write_text((t / 'factory.hex').read_text().replace(':00000001FF\n', ''))
    run_cli('verify', t / 'trunc.hex', ok=False)
    print('PASS: mkimage refuses wrong-slot links, bad sizes, mixed versions, swapped slots, bad CCFG/bootloader.')

    # ---- 6b. CCFG build options (verify --sclk-lf/--dcdc) and module read-outs (dump) -----------------
    # The Makefile passes the board.h options: a SET_CCFG_ name TI's ccfg.c ignores keeps TI's default.
    boot_hex(t / 'rc.hex', sclk=3)  # RCOSC_LF, DC/DC bits 1 (global LDO): the E70 defaults
    out = run_cli('verify', '--sclk-lf', 'RCOSC_LF', '--dcdc', 'off', t / 'rc.hex')
    assert 'SCLK_LF RCOSC_LF, DC/DC off' in out and 'OK' in out, out
    assert 'SCLK_LF is RCOSC_LF, the build options say XOSC_LF' in run_cli('verify', '--sclk-lf', 'XOSC_LF', t / 'rc.hex',
                                                                           ok=False)
    assert 'DC/DC off, the build options say on' in run_cli('verify', '--dcdc', 'on', t / 'rc.hex', ok=False)
    boot_hex(t / 'dcdc.hex', dcdc=3)
    assert 'DC/DC on' in run_cli('info', t / 'dcdc.hex')
    run_cli('verify', '--sclk-lf', 'XOSC_LF', '--dcdc', 'on', t / 'dcdc.hex')
    run_cli('verify', '--dcdc', 'off', t / 'dcdc.hex', ok=False)
    boot_hex(t / 'half.hex', dcdc=2)
    assert 'DC/DC recharge only' in run_cli('verify', '--dcdc', 'on', t / 'half.hex', ok=False)
    run_cli('verify', '--dcdc', 'off', t / 'half.hex', ok=False)
    run_cli('factory', '--boot', t / 'rc.hex', '--image', t / 'img_a.img', '-o', t / 'factory_rc.hex')
    run_cli('verify', '--sclk-lf', 'RCOSC_LF', '--dcdc', 'off', t / 'factory_rc.hex')
    run_cli('verify', '--sclk-lf', 'RCOSC_LF', t / 'factory.hex', ok=False)  # XOSC_LF CCFG
    run_cli('verify', '--sclk-lf', 'RCOSC_LF', t / 'img_a.img')  # images carry no CCFG: nothing to require

    # Read-out of a module: CCFG with a locked CPU DAP and chip erase disabled (the worst case
    # for a factory image), XOSC_LF, DC/DC on; the RF setup commands in the data.
    def div_setup(fe, bias, freq=433, lodiv=10):
        c = bytearray(40)
        struct.pack_into('<HH', c, 0, mk.CMD_PROP_RADIO_DIV_SETUP, 0)
        struct.pack_into('<H', c, 14, 100 << 3 | 1)                # GFSK, deviation 100 x 250 Hz
        struct.pack_into('<I', c, 16, 15 | 0x8000 << 8)            # preScale 15, rateWord 0x8000: 50 kbps
        c[20] = 0x24
        struct.pack_into('<HHI', c, 24, fe | bias << 3, 0x38D3, 0x20000080)
        struct.pack_into('<HHB', c, 32, freq, 0x8000, lodiv)
        return bytes(c)

    def cmd_fs(freq, fract):
        c = bytearray(20)
        struct.pack_into('<HH', c, 0, mk.CMD_FS, 0)
        struct.pack_into('<HH', c, 14, freq, fract)
        return bytes(c)

    rnd = random.Random(11)
    flash_ro = bytearray(rnd.getrandbits(8) for _ in range(0x20000))
    flash_ro[0x5000:0x5028] = div_setup(1, 0)
    flash_ro[0x5040:0x5054] = cmd_fs(433, 0xEB85)
    flash_ro[mk.CCFG_BASE:] = ccfg(tap0=0xFF00C5C5, erase=0xFFFFFEFF, sclk=2, dcdc=3)
    (t / 'readout.bin').write_bytes(flash_ro)
    out = run_cli('dump', '--sclk-lf', 'XOSC_LF', '--dcdc', 'on', '--rf-frontend', 1, '--rf-bias', 0, t / 'readout.bin')
    for want in ('SCLK_LF XOSC_LF, DC/DC on', 'CPU DAP off', 'chip erase DISABLED',
                 'NOTE: the CPU debug port is locked', 'can never be reprogrammed',
                 'CMD_PROP_RADIO_DIV_SETUP at 0x00005000: frontEndMode 1 (single-ended RF_P), biasMode 0 (internal)',
                 'centerFreq 433 MHz, loDivider 10', 'GFSK 50.00 kbps, deviation 25.00 kHz',
                 'CMD_FS at 0x00005040: 433.9200 MHz'):
        assert want in out, (want, out)
    assert out.count('CMD_PROP_RADIO_DIV_SETUP at') == 1 and out.count('CMD_FS at') == 1, out  # nothing in the noise
    assert 'crystal cap array: TI default (XOSC_CAP_MOD 1, no change)' in out, out
    # A module maker's 24 MHz crystal trim in the CCFG (XOSC_CAP_MOD 0, signed delta): shown with
    # the value to copy into ccfg.c.
    for cap, want in ((0xFC, 'MODIFIED, delta -4 (XOSC_CAP_MOD 0, XOSC_CAPARRAY_DELTA 0xFC)'),
                      (0x05, 'MODIFIED, delta +5 (XOSC_CAP_MOD 0, XOSC_CAPARRAY_DELTA 0x05)')):
        flash_ro[mk.CCFG_BASE:] = ccfg(tap0=0xFF00C5C5, erase=0xFFFFFEFF, sclk=2, dcdc=3, cap=cap)
        (t / 'trim.bin').write_bytes(flash_ro)
        out = run_cli('dump', '--sclk-lf', 'XOSC_LF', '--dcdc', 'on', t / 'trim.bin')
        assert 'crystal cap array: ' + want in out and 'SCLK_LF XOSC_LF, DC/DC on' in out, (cap, out)
    flash_ro[mk.CCFG_BASE:] = ccfg(tap0=0xFF00C5C5, erase=0xFFFFFEFF, sclk=2, dcdc=3)
    assert 'frontEndMode 1, expected 0' in run_cli('dump', '--rf-frontend', 0, t / 'readout.bin', ok=False)
    assert 'biasMode 0, expected 1' in run_cli('dump', '--rf-bias', 1, t / 'readout.bin', ok=False)
    assert 'SCLK_LF is XOSC_LF' in run_cli('dump', '--sclk-lf', 'RCOSC_LF', t / 'readout.bin', ok=False)
    # The same as Intel HEX (e.g. an UniFlash/J-Link read-out saved as HEX): addresses from the file.
    fl = mk.Flash()
    fl.put(0x4000, flash_ro[0x4000:0x6000], 'data')
    fl.put(mk.CCFG_BASE, flash_ro[mk.CCFG_BASE:], 'ccfg')
    mk.write_hex(fl, t / 'readout.hex')
    out = run_cli('dump', '--dcdc', 'on', '--rf-frontend', 1, t / 'readout.hex')
    assert 'DIV_SETUP at 0x00005000' in out and 'DC/DC on' in out, out
    # A RAM read-out (initialised data stored compressed in flash): no CCFG, addresses in SRAM.
    ram = bytearray(0x5000)
    ram[0x80:0xA8] = div_setup(2, 1)
    (t / 'ram.bin').write_bytes(ram)
    out = run_cli('dump', '--base', '0x20000000', '--rf-frontend', 2, '--rf-bias', 1, t / 'ram.bin')
    assert 'DIV_SETUP at 0x20000080: frontEndMode 2 (single-ended RF_N), biasMode 1 (external)' in out, out
    assert 'CCFG: not in the read-out' in out, out
    assert 'CCFG not in the read-out' in run_cli('dump', '--base', '0x20000000', '--dcdc', 'off', t / 'ram.bin', ok=False)
    (t / 'noise.bin').write_bytes(bytes(rnd.getrandbits(8) for _ in range(0x8000)))
    assert 'no CMD_PROP_RADIO_DIV_SETUP found' in run_cli('dump', t / 'noise.bin')
    assert 'no CMD_PROP_RADIO_DIV_SETUP in the read-out' in run_cli('dump', '--rf-bias', 1, t / 'noise.bin', ok=False)
    print('PASS: CCFG options: verify --sclk-lf/--dcdc pass and fail as required (DC/DC on, off, recharge only); dump '
          'decodes a module read-out (raw, HEX, RAM): LF clock, DC/DC, crystal cap-array trim, debug lock, chip erase, '
          'RF setup (front end, bias, rate, deviation, frequency), and checks --rf-frontend/--rf-bias.')

# ---- 7. Boot selection: Python mirror (used by "info") against pimg_select_boot ---------------------
flash = bytearray(b'\xff' * mk.FLASH_SIZE)
for s in range(2):
    flash[mk.SLOT_BASE[s]:mk.SLOT_BASE[s] + len(img[s])] = img[s]
KINDS = {'NONE': 0, 'NORMAL': 1, 'TRIAL': 2, 'FALLBACK': 3}
words = {'seq': (0xFFFFFFFF, 0, 1, 2), 'pending': (0xFFFFFFFF, 0, 0xFFFF0000), 'trial': (0xFFFFFFFF, 0xFFFFFFFE, 0xFFFFFFF8),
         'confirmed': (0xFFFFFFFF, 0), 'rejected': (0xFFFFFFFF, 0xFFFFFFFE)}
rnd = random.Random(5)
cases = 0
for _ in range(3000):
    st = [{k: rnd.choice(v) for k, v in words.items()} for _ in range(2)]
    valid = [rnd.random() > 0.15, rnd.random() > 0.15]
    for s in range(2):
        base = mk.SLOT_BASE[s]
        for k, v in st[s].items():
            struct.pack_into('<I', flash, base + mk.OFF[k], v)
        flash[base + 0x100 + 50] = img[s][0x100 + 50] ^ (0 if valid[s] else 0xFF)  # body CRC breaks if invalid
    load(flash)
    got = call('select_boot')
    hdr = [mk.parse_header(flash[mk.SLOT_BASE[s]:mk.SLOT_BASE[s] + 256]) for s in range(2)]
    kind, slot, rej = mk.select_boot(valid, hdr)
    assert got == (KINDS[kind] | (slot if kind != 'NONE' else 0) << 8 | rej << 16), (st, valid, kind, slot, rej, hex(got))
    cases += 1
print('PASS: boot selection mirror matches pimg_select_boot in %d random state combinations.' % cases)


# ---- 8. Platform layer (app/main.c, bootloader/boot.c) on the host model ----------------------------
HOST = FW / 'check/host'
HOST_SRCS = [HOST / 'host_model.c', HOST / 'host_app.c', HOST / 'host_boot.c', HOST / 'host_fault.c',
             HOST / 'host_ccfg.c', FW / 'board/board.c', FW / 'common/probe_core.c']
HOST_DEPS = (HOST_SRCS + sorted(HOST.rglob('*.h')) + sorted((FW / 'check/include').rglob('*.h')) +
             [FW / 'app/main.c', FW / 'app/smartrf_settings.h', FW / 'bootloader/boot.c', FW / 'bootloader/ccfg.c',
              FW / 'common/probe_core.h',
              FW / 'linker/startup_gcc.c',
              ROOT / 'firmware/station/LinkProtocol.h', HDR] + sorted((FW / 'board').glob('*.h')))
HOST_LINK = ['--no-entry', '--export-memory', '--global-base=196608', '-z', 'stack-size=65536',
             '--initial-memory=1048576']  # data above 0x30000: wasm addresses 0..0x1FFFF are the flash


def build_host(name, defines):
    """The module, rebuilt when a source is newer or its defines changed (kept in a .defs file
    next to it: a module whose defines changed would otherwise stay stale)."""
    out = ROOT / 'build/tests' / (name + '.wasm')
    defs = out.with_suffix('.defs')
    key = '\n'.join(defines) + '\n'
    if (out.is_file() and defs.is_file() and defs.read_text() == key and
            out.stat().st_mtime >= max(p.stat().st_mtime for p in HOST_DEPS)):
        return out
    zigroot = Path(importlib.util.find_spec('ziglang').origin).parent
    zig = zigroot / ('zig.exe' if os.name == 'nt' else 'zig')
    out.parent.mkdir(parents=True, exist_ok=True)
    objs = []
    for src in HOST_SRCS:
        obj = out.with_name('%s__%s.o' % (name, src.stem))
        subprocess.run([str(zig), 'clang', '-target', 'wasm32', '-ffreestanding', '-isystem', str(zigroot / 'lib/include'),
                        '-x', 'c', '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-fno-delete-null-pointer-checks',
                        '-DDeviceFamily_CC13X0'] + ['-D' + d for d in defines] +
                       [a for d in (HOST, HOST / 'include', FW / 'check/include', FW / 'board', FW / 'app', FW / 'common',
                                    ROOT / 'firmware/station') for a in ('-I', str(d))] +
                       ['-c', str(src), '-o', str(obj)], check=True)
        objs.append(str(obj))
    subprocess.run([str(zig), 'wasm-ld'] + HOST_LINK + objs + ['-o', str(out)], check=True)
    defs.write_text(key)
    return out


# BOARD_BOOT_HELLO_S=0: the boot HELLO phase (default 130 s) off, so these builds behave exactly as
# version 11 (power mode 2, trial confirmed at the first reply): the golden digests below prove it,
# and the tests of this section run on them unchanged. probe_host_hello is the default build.
NO_HELLO = 'BOARD_BOOT_HELLO_S=0'
# probe_host_v11 also leaves out the receiver diagnostics of version 13 (RSSI polling in the sniff
# window, "sniff:" lines, four more stats lines), which change the log and its timing on purpose.
HOST_BUILDS = (('probe_host', [NO_HELLO]),
               ('probe_host_v11', [NO_HELLO, 'BOARD_RX_DIAG=0']),
               ('probe_host_dbg', ['BOARD_DEBUG_UART=1', 'BOARD_EDGE_RTC_CAPTURE=0', 'BOARD_FAULT_HALT=1',
                                   'BOARD_LF_RCOSC=0', 'BOARD_DCDC=1', 'BOARD_CONTACT_NC=0', NO_HELLO]),
               ('probe_host_prod', ['BOARD_BRINGUP=0', NO_HELLO]))  # the build once bring-up mode is switched off
HOST_MODULES = {name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_BUILDS}
# Fuel-limited instances for code that may loop without advancing model time (fault handler).
FUEL_CONFIG = wasmtime.Config()
FUEL_CONFIG.consume_fuel = True
FUEL_ENGINE = wasmtime.Engine(FUEL_CONFIG)
FUEL_MODULES = {}
HALT = dict(none=0, sysreset=1, wdt=2, deep_sleep=3, handoff=4, idle_forever=5, model=6, time_limit=7, storm=8)
EV = dict(boot=0, wake=1, contact=2, tx_done=3, rx_frame=4, rx_timeout=5)
WDT_HZ = 48000000 // 32
PROBE_ID = 0x12345678


class Host:
    """One power-on of the probe: a fresh instance of the host model with the firmware."""

    def __init__(self, module='probe_host', flash=None, fuel=None, noinit=None):
        """noinit: the journal bytes (.noinit) a reset kept in SRAM, from the previous instance."""
        if fuel:
            if module not in FUEL_MODULES:
                FUEL_MODULES[module] = wasmtime.Module.from_file(FUEL_ENGINE, str(ROOT / 'build/tests' / (module + '.wasm')))
            self.store = wasmtime.Store(FUEL_ENGINE)
            self.store.set_fuel(fuel)
            self.ex = wasmtime.Instance(self.store, FUEL_MODULES[module], []).exports(self.store)
        else:
            self.store = wasmtime.Store(engine)
            self.ex = wasmtime.Instance(self.store, HOST_MODULES[module], []).exports(self.store)
        if flash:
            for addr, data in flash:
                self.ex['memory'].write(self.store, bytes(data), addr)
        if noinit is not None:
            assert len(noinit) == self.noinit_size()
            self.ex['memory'].write(self.store, bytes(noinit), self.noinit_addr())
        self.set_probe_id(PROBE_ID)

    def journal(self):
        """The journal as it is in SRAM now (what a reset that keeps SRAM hands to the next boot)."""
        return self.flash(self.noinit_addr(), self.noinit_size())

    def log(self):
        return bytes(self.uart_byte(i) for i in range(self.stat(14)))

    def run_to(self, t_ms):
        """Steps up to t_ms; returns the halt reason (HALT['none'] if it got there)."""
        try:
            self.app_run(t_ms, 1 << 30)
        except (wasmtime.Trap, wasmtime.WasmtimeError) as e:
            assert 'fuel' not in str(e)
            return self.stat(0)
        return HALT['none']

    def __getattr__(self, name):
        f = self.ex[name]
        return lambda *a: (lambda r: r & 0xFFFFFFFF if isinstance(r, int) and name not in ('time_us', 'tx_time', 'rx_time') else r)(
            f(self.store, *a))

    def halts(self, name, *args):
        """Runs an export that must end in a trap (reset, hand-off, deep sleep); returns the reason."""
        try:
            getattr(self, name)(*args)
        except (wasmtime.Trap, wasmtime.WasmtimeError) as e:
            assert 'fuel' not in str(e), '%s looped without advancing model time' % name
            return self.stat(0)
        raise AssertionError('%s returned instead of halting' % name)

    def flash(self, addr, n):
        return bytes(self.ex['memory'].read(self.store, addr, addr + n))

    def evd(self):
        return dict(zip(('kind', 'edge_seen', 'edge_first_us', 'edge_us', 'closed', 'now_us', 'at_arm'), map(self.ev, range(7))))

    def wdtd(self):
        keys = ('running', 'resen', 'stall', 'locked', 'reload', 'feeds', 'starts', 'locked_writes', 'resets',
                'last_feed_ms', 'reset_ms')
        return dict(zip(keys, map(self.wdt, range(len(keys)))))

    def txs(self, start=0):
        return [self.tx_type(i) for i in range(start, self.stat(2))]


def with_state(image, **words):
    b = bytearray(image)
    for k, v in words.items():
        struct.pack_into('<I', b, mk.OFF[k], v)
    return bytes(b)


factory_a = with_state(img[0], seq=1, confirmed=0)

# -- Watchdog in the application (PLAT1 / CORE3) --
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
awake_ms = h.board_setting(12)  # BOARD_BOOT_AWAKE_MS: debug window after start (WFI only)
DISALLOW_STANDBY, DISALLOW_IDLE = 2, 3  # PowerCC26XX.h constraint ids
held = lambda: (h.constraint(DISALLOW_STANDBY), h.constraint(DISALLOW_IDLE))
assert awake_ms == 120000 and held() == (1, 1), (awake_ms, held())  # bring-up mode: 120 s
w = h.wdtd()
assert w['running'] and w['resen'] and w['stall'] and w['locked'] and w['starts'] == 1 and w['locked_writes'] == 0, w
assert w['reload'] == 2 * WDT_HZ, w  # 2 s reload: reset 4 s after the last feed
steps = h.app_run(600000, 100000)  # 10 minutes: boot, 3 s of HELLOs, then sniff (60 s sleeps)
w = h.wdtd()
assert h.stat(0) == HALT['none'] and w['resets'] == 0 and w['feeds'] >= steps + 1 and h.mode() == 0, (w, steps)
# The debug window is spent in WFI (the sniff sleep that starts inside it is fed in 1 s chunks, so the
# watchdog never fires), the rest in standby; both constraints are released when the window ends.
assert held() == (0, 0), held()
assert h.stat(19) > 590000 - awake_ms and awake_ms <= h.stat(20) < 5000 + awake_ms, (h.stat(19), h.stat(20))
# A long sleep that cannot enter standby (a driver holding a standby constraint) is counted.
h.set_standby_blocked(1)
assert h.halts('app_run', 700000, 100000) == HALT['wdt']
w = h.wdtd()
assert w['resets'] == 1 and abs(w['reset_ms'] - w['last_feed_ms'] - 4000) <= 2, w
# A WDT that lost its configuration (not expected in standby; VERIFY on hardware) is started again.
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
h.wdt_forget()
h.app_step()
w = h.wdtd()
assert w['running'] and w['resen'] and w['locked'] and w['starts'] == 2 and w['reload'] == 2 * WDT_HZ, w
# Flash erases feed it before and after; the running slot is refused.
f0 = h.wdt(5)
assert h.flash_erase(mk.SLOT_BASE[1]) == 0 and h.stat(4) == 1 and h.wdt(5) == f0 + 2 and h.stat(5) == 0
assert h.wdt(9) == h.time_us() // 1000, (h.wdt(9), h.time_us())
assert h.flash(mk.SLOT_BASE[1], 4096) == b'\xff' * 4096
assert h.flash_erase(mk.SLOT_BASE[0]) == 0xFFFFFFFF and h.stat(4) == 1
print('PASS: watchdog: started before the drivers (2 s reload, reset, stall, locked), fed every step and around '
      'erases; 120 s bring-up debug window after start held in WFI without a reset (sniff fed in 1 s chunks), then '
      'standby for the rest of 10 min; resets 4 s after the last feed when standby is blocked, re-armed if lost.')

# -- Fault handler (linker/startup_gcc.c): reset, or halt for a debugger with BOARD_FAULT_HALT --
h = Host()
h.wdt_start()
assert h.halts('fault') == HALT['sysreset'] and h.wdt(8) == 0
# BOARD_FAULT_HALT=1 (probe_host_dbg): the CPU stays in the handler. A running watchdog
# (application, trial image) would reset the chip 4 s after the last feed, its stall mode
# only helps while a debugger has halted the CPU: it is fed. A stopped one (bootloader with
# a confirmed image) is not started.
for started in (True, False):
    h = Host('probe_host_dbg', fuel=200_000_000)
    if started:
        h.wdt_start()
    h.set_time_limit(60000)
    assert h.halts('fault') == HALT['time_limit'] and h.stat(1) == 0, h.stat(0)
    w = h.wdtd()
    assert w['resets'] == 0 and w['running'] == int(started) and w['starts'] == int(started), w
    assert (w['feeds'] >= 590 and w['last_feed_ms'] >= 59800) if started else w['feeds'] == 0, w
print('PASS: fault handler: resets by default; with BOARD_FAULT_HALT it halts for 60 s without a watchdog reset '
      '(a running watchdog fed every 100 ms, a stopped one left off).')

# -- Bootloader: watchdog before a trial boot, CC13x0 shutdown without an image (PLAT1, PLAT2) --
vt_a, vt_b = mk.SLOT_BASE[0] + 0x100, mk.SLOT_BASE[1] + 0x100
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
assert h.halts('boot_main') == HALT['handoff']
assert (h.stat(13), h.stat(11), h.stat(12)) == (vt_a, u32(img[0], 0x100), u32(img[0], 0x104))
assert h.wdt(0) == 0  # a confirmed image starts the watchdog itself
trial_b = with_state(img[1], seq=2, pending=0)
h = Host(flash=[(mk.SLOT_BASE[0], factory_a), (mk.SLOT_BASE[1], trial_b)])
assert h.halts('boot_main') == HALT['handoff'] and h.stat(13) == vt_b
w = h.wdtd()
assert w['running'] and w['resen'] and w['locked'] and w['reload'] == 2 * WDT_HZ, w
assert u32(h.flash(mk.SLOT_BASE[1], 0x100), mk.OFF['trial']) == 0xFFFFFFFE  # trial counted before the jump
# The only image is a trial whose trial bit cannot be written: booted as a last resort, with
# the watchdog (a hang resets and retries it instead of draining the cell).
h = Host(flash=[(mk.SLOT_BASE[1], trial_b)])
h.flash_refuse(mk.SLOT_BASE[1] + mk.OFF['trial'])
assert h.halts('boot_main') == HALT['handoff'] and h.stat(13) == vt_b
assert u32(h.flash(mk.SLOT_BASE[1], 0x100), mk.OFF['trial']) == 0xFFFFFFFF and h.wdt(0) and h.wdt(1)
h = Host()  # nothing bootable: SOS, then shutdown
assert h.halts('boot_main') == HALT['deep_sleep']
OPS = ['AON_SYNC', 'AUX_WAKE', 'AUX_ALLOW_SLEEP', 'AUX_POWER_OFF', 'SHUTDOWN_EN', 'MCU_POWER_OFF', 'DOMAINS_OFF',
       'DEEP_SLEEP', 'IO_UNFREEZE', 'IOC_UNLATCH']
ops = [OPS[h.op_at(i) - 1] for i in range(h.stat(6))]
assert ops == ['IO_UNFREEZE', 'IOC_UNLATCH', 'AUX_WAKE', 'AUX_POWER_OFF', 'AUX_ALLOW_SLEEP', 'AON_SYNC', 'SHUTDOWN_EN', 'AON_SYNC', 'MCU_POWER_OFF',
               'DOMAINS_OFF', 'DEEP_SLEEP'], ops
assert h.stat(7) == 0x1F and h.stat(8) == 1 and h.stat(21) == 0  # RFCORE|SERIAL|PERIPH|VIMS|CPU off, IOs latched, AUX off
assert h.stat(30) == 1  # shutdown holds the pads by I/O pad sleep
assert (h.stat(23), h.stat(24)) == (0x3F3F3F3F, 0x003F3F3F)  # no MCU / AUX wake-up source
assert h.stat(9) == 0 and h.stat(10) == 3 * (9 * 2 + 1) and h.wdt(0) == 0  # LED off after 3 x SOS
print('PASS: bootloader: confirmed image without watchdog, trial image counted then started with the watchdog '
      '(also as a last resort), no image: SOS then the CC13x0 shutdown sequence (AUX off, no wake-up source, IO '
      'latch, domains off, deep sleep).')

# -- E70 board: build option defaults, CCFG mapping (board.h, bootloader/ccfg.c, board.c) --
h = Host()
b = [h.board_setting(i) for i in range(14)]
# LF_RCOSC, DCDC, frontEndMode, biasMode, TX dBm, CONTACT, LED, UART TX, unused DIOs, parked by the
# application (DIO3 is the bring-up log's TX), RCOSC_LF calibration, RCOSC_HF calibration, debug
# window after start (ms, 120 s in bring-up mode), bring-up mode
assert b == [1, 0, 0, 1, 10, 0, 1, 3, 0x3F4, 0x3F4, 1, 1, 120000, 1], b
# SCLK_LF (3 = RCOSC_LF), DCDC_RECHARGE and DCDC_ACTIVE (1 = global LDO), CPU DAP, chip erase, ROM bootloader
assert [h.ccfg_setting(i) for i in range(6)] == [3, 1, 1, 0xC5, 1, 0], [h.ccfg_setting(i) for i in range(6)]
d = Host('probe_host_dbg')  # BOARD_LF_RCOSC=0 BOARD_DCDC=1 BOARD_DEBUG_UART=1
assert [d.board_setting(i) for i in (0, 1, 9, 10)] == [0, 1, 0x3F4, 0], [d.board_setting(i) for i in (0, 1, 9, 10)]
q = Host('probe_host_prod')  # BOARD_BRINGUP=0: DIO3 parked again, 30 s debug window
assert [q.board_setting(i) for i in (9, 12, 13)] == [0x3FC, 30000, 0], [q.board_setting(i) for i in (9, 12, 13)]
assert [d.ccfg_setting(i) for i in range(3)] == [2, 0, 0], [d.ccfg_setting(i) for i in range(3)]
print('PASS: E70 board defaults: RCOSC_LF (CCFG SCLK_LF 3, power driver calibrates it), DC/DC off (CCFG 1/1), front '
      'end 0/1, 10 dBm, CONTACT DIO0, LED DIO1, debug TX DIO3, DIO2/4-9 unused; LF_RCOSC=0 DCDC=1 map to 2/0/0.')

# -- E70 board IOs: unused DIOs parked by the bootloader and the application, IO latch --
PARKED = 2 << 2  # pin_state: pull-down only (input buffer off, not driven, no edge interrupt, GPIO)
UNUSED = (2, 4, 5, 6, 7, 8, 9)
pins = lambda h: [h.pin_state(dio) for dio in range(10)]
h = Host()
assert pins(h) == [0] * 10  # model reset state
# A wake-up from shutdown by an IO edge or a debugger: the boot ROM leaves I/O pad sleep on
# (RESETCTL.WU_FROM_SD), and the AON_IOC latch may be closed as well.
h.set_pad_sleep(1)
h.set_io_frozen(1)
assert h.halts('boot_main') == HALT['deep_sleep']
p = pins(h)
assert [p[dio] for dio in UNUSED] == [PARKED] * 7 and (p[0], p[1], p[3]) == (0, 1, 0), p  # LED: GPIO output, off
assert h.stat(10) == 57 and h.stat(29) == 0  # every SOS LED write reached the pad: both latches released first
assert h.stat(28) == 1 and h.stat(30) == 1  # the shutdown latched the IOs again
h = Host()
h.set_pad_sleep(1)  # pad sleep alone (the AON_IOC latch open): released as well
assert h.halts('boot_main') == HALT['deep_sleep'] and h.stat(10) == 57 and h.stat(29) == 0
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.set_pad_sleep(1)
assert h.halts('boot_main') == HALT['handoff']
p = pins(h)
assert [p[dio] for dio in UNUSED] == [PARKED] * 7 and (p[0], p[1], p[3]) == (0, 0, 0), p
assert h.stat(28) == 0 and h.stat(30) == 0  # the application starts with the pads released
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
p = pins(h)
assert h.stat(27) == 10, h.stat(27)  # PIN_init table: each DIO once
# Bring-up mode (default): DIO3 is the event log's TX, a high GPIO between lines.
assert [p[dio] for dio in UNUSED] == [PARKED] * 7 and p[3] & 0x103 == 3 and p[1] & 3 == 1 and p[0] & 0x11 == 0x10, p
h.app_run(600000, 100000)  # boot, HELLOs, sniff for 10 min
p = pins(h)
assert [p[dio] for dio in UNUSED] == [PARKED] * 7 and p[3] & 0x103 == 3 and p[1] & 3 == 1 and h.stat(28) == 0 and h.stat(30) == 0, p
q = Host('probe_host_prod', flash=[(mk.SLOT_BASE[0], factory_a)])  # BOARD_BRINGUP=0: DIO3 parked, no log
q.app_init()
p = pins(q)
assert q.stat(27) == 10 and [p[dio] for dio in UNUSED + (3,)] == [PARKED] * 8 and p[1] & 3 == 1 and p[0] & 0x11 == 0x10, p
q.app_run(600000, 100000)
p = pins(q)
assert [p[dio] for dio in UNUSED + (3,)] == [PARKED] * 8 and q.stat(14) == 0, (p, q.stat(14))
d = Host('probe_host_dbg', flash=[(mk.SLOT_BASE[0], factory_a)])
d.app_init()
p = pins(d)
assert d.stat(27) == 10 and [p[dio] for dio in UNUSED] == [PARKED] * 7 and p[3] & 0x103 == 3, p  # TX: high GPIO
print('PASS: E70 IOs: the bootloader parks DIO2/4-9 (pull-down, input off, not driven) and releases I/O pad sleep '
      'and the IO latch (as after a wake-up from shutdown) before '
      'the SOS; the application PIN_init table sets every DIO (LED low, CONTACT input, DIO3 the log TX high, or '
      'parked with BOARD_BRINGUP=0 and no debug UART) and the parked DIOs stay parked through 10 min of HELLOs and sniff.')

# -- Contact edge timestamps: RTC channel 1 capture (PLAT3), first/last edge (CORE8) --
RTC_US = 1e6 / 32768
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.set_edge_latency(600)  # callback 600 us after the edge (wake-up from standby)
h.app_init()  # armed at boot
t_edge = 400000  # 0.4 s after power-on: SEC = 0, the old compare-register read was 1 s off
h.standby(t_edge - h.time_us())
h.set_contact(1)
h.busy(1000)
h.make_event(EV['contact'])
e = h.evd()
assert e['edge_seen'] and e['closed'] and abs(e['edge_first_us'] - t_edge) <= RTC_US + 2, (e, t_edge)
assert e['edge_us'] == e['edge_first_us'] and not e['at_arm'], e
t_edge = 5000000
h.standby(t_edge - h.time_us())
h.set_contact(0)
h.busy(1000)
h.make_event(EV['contact'])
e = h.evd()
assert abs(e['edge_us'] - t_edge) <= RTC_US + 2 and not e['closed'], (e, t_edge)
# Bounces: three edges 100 us apart, each with its own interrupt: first and last edge kept.
t1 = 6000000
h.standby(t1 - h.time_us())
h.set_edge_latency(30)
for dt, c in ((0, 1), (100, 0), (200, 1)):
    h.busy(t1 + dt - h.time_us())
    h.set_contact(c)
    h.busy(60)
h.make_event(EV['contact'])
e = h.evd()
assert e['edge_seen'] and abs(e['edge_first_us'] - t1) <= RTC_US + 2 and abs(e['edge_us'] - t1 - 200) <= RTC_US + 2, (e, t1)
assert not e['at_arm'], e
h.make_event(EV['wake'])
assert not h.evd()['edge_seen']
# No capture for an edge (flag clear): the callback time is used, not a stale capture. A capture
# flag left from before arming (the pull-up's settling edge) is cleared by the arming.
h.contact_arm(0)
h.set_contact(0)
h.set_reg(0x40092000 + 0x28, h.rtc_capture_value(h.time_us() - 500000))  # CH1CAPT 0.5 s old
h.set_reg(0x40092000 + 0x04, 0x100)  # EVFLAGS.CH1
h.contact_arm(1)
assert h.reg(0x40092000 + 0x04) & 0x100 == 0
h.set_capture_disabled(1)
h.set_edge_latency(600)
t2 = h.time_us()
h.set_contact(1)
h.busy(1000)
h.make_event(EV['contact'])
e = h.evd()
assert 600 - RTC_US - 2 <= e['edge_us'] - t2 <= 650, (e, t2)  # callback time, RTC resolution
print('PASS: contact edges: RTC capture register used (edge 0.4 s after power-on and at 5 s within one RTC tick '
      'despite a 600 us callback delay), stale captures ignored, bounces report first and last edge.')

# -- Arming reports an already-closed contact as an edge (CORE4, platform side) --
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.set_contact(1)  # closed before power-on
h.app_init()
e = h.evd()
assert e['kind'] == EV['boot'] and e['edge_seen'] and e['closed'] and e['edge_first_us'] == e['edge_us'] and e['at_arm'], e
assert 0 <= e['now_us'] - e['edge_us'] < 1000, e
h.contact_arm(0)
h.make_event(EV['wake'])
h.standby(100000)
h.contact_arm(1)  # still closed: an edge at the arm time
t_arm = h.time_us()
h.make_event(EV['wake'])
e = h.evd()
assert e['edge_seen'] and e['closed'] and e['edge_first_us'] == e['edge_us'] and 0 <= t_arm - e['edge_us'] < 50, (e, t_arm)
assert e['at_arm'], e  # no real closure time: TRIGGERED will carry age_us 0xFFFF
# A real edge after an arm edge in the same event keeps the arm time as the first edge (still
# no closure time); the next event's edges are real again.
h.set_contact(0)
h.busy(200)
h.set_contact(1)
h.busy(200)
h.make_event(EV['contact'])
e = h.evd()
assert e['edge_seen'] and not e['at_arm'], e  # the arm edge was consumed by the previous event
h.contact_arm(0)
h.contact_arm(1)  # closed: arm edge
h.busy(500)
h.set_contact(0)
h.busy(200)  # opens: a real edge in the same batch
h.make_event(EV['contact'])
e = h.evd()
assert e['edge_seen'] and e['at_arm'] and e['edge_first_us'] != e['edge_us'] and not e['closed'], e
h.make_event(EV['wake'])
assert not h.evd()['at_arm']
h.contact_arm(0)
h.set_contact(0)
h.contact_arm(1)  # open: no edge
h.make_event(EV['wake'])
assert not h.evd()['edge_seen']
# A HELLO-like action (TX with a reply window, abort_on_contact) that arms a closed contact
# ends at once with CONTACT and transmits nothing.
h.contact_arm(0)
h.set_contact(1)
posts = h.stat(3)
h.execute(1, 1, 1, 3000, 0)
e = h.evd()
assert e['kind'] == EV['contact'] and e['edge_seen'] and e['closed'] and e['at_arm'] and h.stat(3) == posts, (e, h.stat(3), posts)
# End to end: the probe sleeps in sniff (input disarmed), the contact closes, a WAKE arrives:
# the first frame is TRIGGERED, not a HELLO that reports the contact open.
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
h.app_run(10000, 100000)
assert h.mode() == 0 and set(h.txs()) == {mk_t for mk_t in (0x01,)}, h.txs()  # HELLOs, then sniff
n0 = h.stat(2)
h.set_contact(1)
h.queue_wake(0)
h.app_run(80000, 100000)
after = h.txs(n0)
assert h.stat(22) == 0 and after and after[0] == 0x03 and 0x01 in after and after.index(0x01) > 0, after
ages = [h.tx_age(i) & 0xFFFF for i in range(n0, h.stat(2)) if h.tx_type(i) == 0x03]
assert len(ages) == 5 and set(ages) == {0xFFFF}, ages  # closed while asleep: no closure time
# A real closure whose edge interrupt comes just after the platform took an event (the level
# already reads closed, the edge only arrives with the next event) is timed, never 'unknown':
# scan the closure time across the wake-up of a HELLO slot, with a 3 and a 30 us interrupt latency.
def first_ages(t_close, latency):
    g = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
    g.set_edge_latency(latency)
    g.app_init()
    g.app_run(200, 1000000)
    g.contact_at(t_close, 1)
    g.app_run(400, 1000000)
    return [g.tx_age(i) & 0xFFFF for i in range(g.stat(2)) if g.tx_type(i) == 0x03]
g = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
g.app_init()
g.app_run(400, 1000000)
hello = [g.tx_time(i) for i in range(g.stat(2)) if g.tx_type(i) == 0x01 and g.tx_time(i) > 250000][0]
race = []
for latency in (3, 30):
    for t in range(hello - 1200, hello - 1000, 2):
        a = first_ages(t, latency)
        assert a, (latency, t)
        if 0xFFFF in a:
            race.append((latency, t - hello, a))
assert not race, race[:5]
print('PASS: arming: a closed contact is an edge at the arm time, flagged edge_at_arm (no closure time; real edges, also '
      'in the same event, are not) (boot, sniff -> active), an abortable action ends with CONTACT before transmitting, '
      'and after a WAKE the probe sends TRIGGERED (age_us 0xFFFF) before HELLO; a closure whose edge interrupt comes '
      'just after an event is timed (200 closure times across a wake-up, 3 and 30 us interrupt latency).')

# -- Battery voltage under TX load (LOWBAT) --
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
h.set_vdds(3000, 2300)  # idle reading fine, sagging to 2.3 V while the radio draws about 20 mA (10 dBm, LDO)
assert abs(h.battery_mv() - 3000) <= 4
h.execute(1, 0, 0, 0, 0)  # one TX
assert h.evd()['kind'] == EV['tx_done']
assert abs(h.battery_mv() - 2300) <= 4  # lowest VDDS at a TX end since the last call
assert abs(h.battery_mv() - 3000) <= 4  # no TX since: the idle reading
h.set_vdds(3000, 2800)
h.execute(1, 0, 0, 0, 0)
h.set_vdds(3000, 2500)
h.execute(1, 0, 0, 0, 0)
h.set_vdds(3000, 2900)
h.execute(1, 0, 0, 0, 0)
assert abs(h.battery_mv() - 2500) <= 4
print('PASS: battery: the lowest VDDS seen at the end of a TX since the previous reading (idle reading without TX).')

# -- Debug UART build: TX pin idles high between lines (PLAT6); edge time without RTC capture --
h = Host('probe_host_dbg', flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
log = bytes(h.uart_byte(i) for i in range(h.stat(14)))
assert log.startswith(b'[0.') and b'] mh20 probe boot: fw ' in log and h.stat(15) == 0, log
assert h.stat(16) == 0 and h.stat(17) == 1 and h.stat(18) == 0, [h.stat(i) for i in (16, 17, 18)]
h.app_run(4000, 100)
h.log_msg(0x1234)
log = bytes(h.uart_byte(i) for i in range(h.stat(14)))
assert b'test 00001234\r\n' in log and log.count(b'\r\n') >= 30, log[-200:]
assert h.stat(15) == 0 and h.stat(16) == 0 and h.stat(17) == 1 and h.stat(18) == 0, [h.stat(i) for i in (15, 16, 17, 18)]
h.contact_arm(1)  # the run ended in sniff (input disarmed)
h.set_edge_latency(600)
t3 = h.time_us()
h.set_contact(1)
h.busy(1000)
h.make_event(EV['contact'])
assert 600 - RTC_US - 2 <= h.evd()['edge_us'] - t3 <= 650, (h.evd(), t3)
print('PASS: debug UART build: every byte sent while muxed to a powered UART, TX a high GPIO between lines (no '
      'break); without RTC capture the edge time is the callback time.')

# -- Bring-up event log (BOARD_BRINGUP, the default build): one timestamped line per event --
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
log = bytes(h.uart_byte(i) for i in range(h.stat(14)))
assert log.startswith(b'[0.') and b'] mh20 probe boot: fw 0000' in log and b', slot A, reset: power-on, id ' in log, log
assert b'] vdds ' in log and b' mV, chip id ' in log and b'] debug window: no standby for 120 s' in log, log
h.contact_at(1050000, 1)  # a touch during the HELLOs: TRIGGERED, then RELEASING (a few steps only)
h.contact_at(1650000, 0)
h.app_run(200000, 100000)  # HELLOs with no station, sniff (60 s sleeps), the window closes at 120 s
log = bytes(h.uart_byte(i) for i in range(h.stat(14)))
lines = [l for l in log.split(b'\r\n') if l]
for want in (b'mode ACTIVE, not linked', b'mode TRIGGERED, not linked', b'mode RELEASING, not linked',
             b'mode SNIFF, not linked', b'] sleep ', b' ms\r\n', b'wake: timer',
             b', JTAG power domain on\r\n',  # banner: the model starts as after flashing
             b'debug window closed: standby allowed, JTAG power domain was on (debugger session since power-on): off'):
    assert want in log, (want, log)
# Events only, no line per step (the 8 stats lines per minute are counted apart).
assert all(l.startswith(b'[') for l in lines) and len([l for l in lines if b'] stats ' not in l]) < 30, lines
stamps = [float(l[1:l.index(b']')]) for l in lines]
assert stamps == sorted(stamps), lines  # every line carries its event's time, in order
closed = next(s for s, l in zip(stamps, lines) if b'debug window closed' in l)
assert 119.9 <= closed <= 121.0, lines  # stamped when the window ended, not when it was printed
assert h.stat(15) == 0 and h.stat(16) == 0 and h.stat(17) == 1 and h.stat(18) == 0, [h.stat(i) for i in (15, 16, 17, 18)]
print('PASS: bring-up event log: boot banner (version, slot, reset reason, id, VDDS, chip id), debug window open and '
      'closed, mode and link changes, long sleeps and wake-ups; one timestamped line per event (%d lines for 200 s), '
      'every byte sent while muxed to a powered UART.' % len(lines))

# -- RC LF clock (E70: no 32.768 kHz crystal, BOARD_LF_RCOSC): what an SCLK_LF error does --
# The power driver calibrates RCOSC_LF at each radio start (every <= 100 ms while active, once per
# sniff); TI rates the calibrated clock at +-500 ppm. 2000 ppm is a stress value. Sleeps and
# timeouts (ClockP on the RTC) scale by 1 / (1 + e); RX windows and the TX/RX chain run on the
# radio timer and stay exact; TRIGGERED.age_us gains e * age.
RTC_TICK = 1e6 / 32768
for ppm in (0, 500, -500, 2000, -2000):
    e = ppm * 1e-6
    h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
    h.set_lf_ppm(ppm)
    h.app_init()
    t_edge = 1050000
    h.contact_at(t_edge, 1)
    h.contact_at(t_edge + 600000, 0)
    h.app_run(200000, 100000)  # HELLOs, TRIGGERED burst, no station: sniff after 3 s, three sniffs
    tx = [(h.tx_type(i), h.tx_time(i), h.tx_age(i)) for i in range(h.stat(2))]
    rx = [(h.rx_time(i), h.rx_window(i)) for i in range(h.stat(26))]
    hello = [t for k, t, _ in tx if k == 1 and t < t_edge]
    gaps = [b - a for a, b in zip(hello[1:], hello[2:])]
    assert len(gaps) >= 7 and all(abs(g - 100000 / (1 + e)) <= 2 * RTC_TICK for g in gaps), (ppm, gaps)
    assert {w for _, w in rx} == {3000, 12000}, (ppm, rx)  # reply / sniff windows: radio timer
    sniff = [t for t, w in rx if w == 12000]
    assert len(sniff) == 3 and all(abs(b - a - 60e6 / (1 + e)) <= 2 * RTC_TICK for a, b in zip(sniff, sniff[1:])), \
        (ppm, sniff)
    trig = [(t - t_edge, a) for k, t, a in tx if k == 3 and a != 0xFFFF]
    res = [a - age - e * age for age, a in trig]  # what is left after the LF error e * age
    # The first frame is scheduled (exact start); the second carries the first hot TX lead
    # estimate; otherwise the residual is RTC quantisation (edge capture and now).
    assert len(trig) == 5 and abs(res[1]) <= 170 and all(abs(r) <= 2 * RTC_TICK for r in res[:1] + res[2:]), \
        (ppm, [round(r) for r in res])
print('PASS: RC LF clock: with SCLK_LF off by 0 / +-500 / +-2000 ppm, HELLO and sniff periods scale by 1/(1+e), reply '
      'and sniff windows stay 3.000 / 12.000 ms, TRIGGERED.age_us errs by e * age within two RTC ticks (the first, '
      'scheduled frame too; the second, which carries the first hot TX lead estimate, within 170 us).')

# -- Protocol 4 on the platform (main.c): the AWAKE directive holds the debug window's power
#    constraints (boot_awake_poll), the SIM directive drives the contact simulator --
sys.path.insert(0, str(ROOT / 'tests'))
import probe_testlib as pl  # noqa: E402

HOST_P4 = (('probe_host_noawake', ['BOARD_BRINGUP=0', 'BOARD_BOOT_AWAKE_MS=0', NO_HELLO]),
           ('probe_host_sim', ['BOARD_CONTACT_SIM=1']))  # the rig build: default options (boot HELLO phase 130 s)
HOST_MODULES.update({name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_P4})


def deliver(h, dir_id, op, args=b'', limit_ms=3000):
    """Queues a DIRECTIVE for the next RX window and steps until the probe has handled it.
    Returns (model time, dir_res)."""
    f = pl.directive(PROBE_ID, 1, dir_id, op, args)
    h.ex['memory'].write(h.store, f, h.frame_buf())
    h.queue_frame(len(f))
    end = h.time_us() + limit_ms * 1000
    while h.time_us() < end:
        h.app_step()
        st = h.awake_state(4)
        if st & 0xFF == dir_id:
            return h.time_us(), st >> 8 & 0xFF
    raise AssertionError('directive %d not handled' % dir_id)


def held_by(h):
    return h.constraint(DISALLOW_STANDBY), h.constraint(DISALLOW_IDLE)


# -- Version 11 equivalence: golden digests of the v11 firmware (power mode 2, trial confirmed at the
#    first reply, no boot HELLO phase) on this model --
# Each scenario's trace: every TX (time, type), every RX window (time, length), the halt (reason, time),
# standby / idle time and the JTAG power domain, the watchdog (feeds, resets, last feed, reset time), the
# power constraints and their event log, the firmware statistics and the SHA-256 of the whole UART log
# and of the journal. The model charges 1 us per AON RTC read and 87 us per UART character, so a build
# that made one RTC read more or printed one character more moves every later time stamp. Recorded
# with `verify_mkimage.py --record-v11` from the version 11 sources (8355183, which ignore the new -D
# options) with this model; the builds with BOARD_POWER_MODE=2, BOARD_TRIAL_CONFIRM_S=0,
# BOARD_BOOT_HELLO_S=0 and BOARD_RX_DIAG=0 must give the same digests.
def v11_trace(h, halt):
    n_tx, n_rx, n_cons = h.stat(2), h.stat(26), h.cons_log_n()
    t = dict(tx=[(h.tx_time(i), h.tx_type(i)) for i in range(n_tx)],
             rx=[(h.rx_time(i), h.rx_window(i)) for i in range(n_rx)],
             halt=(halt, h.time_us()), stat=[h.stat(19), h.stat(20), h.stat(39)],
             wdt=[h.wdt(i) for i in (5, 8, 9, 10)], cons=[h.constraint(i) for i in range(8)],
             cons_log=[n_cons] + [[h.cons_log(i, k) for k in range(3)] for i in range(min(n_cons, 256))],
             app=[h.app_stat(i) for i in range(19)],
             log=hashlib.sha256(h.log()).hexdigest(), jnl=hashlib.sha256(h.journal()).hexdigest())
    return (hashlib.sha256(json.dumps(t, sort_keys=True).encode()).hexdigest(),
            dict(n_tx=n_tx, standby_ms=h.stat(19), idle_ms=h.stat(20), feeds=h.wdt(5)))


def v11_scenarios():
    trial_img = with_state(img[0], seq=2, pending=0)
    ack = pl.ack(PROBE_ID)
    out = {}

    def boot(module='probe_host_v11', image=None):
        b = Host(module, flash=[(mk.SLOT_BASE[0], image or factory_a)])
        b.app_init()
        return b
    h = boot()  # A: no station for 10 min (HELLOs, sniff, the window ends at 120 s)
    out['A'] = v11_trace(h, h.run_to(600000))
    h = boot()  # B: linked by an ACK in every reply window, five 80 ms closures
    for t in (5012300, 40300000, 90700000, 130200000, 200050000):
        h.contact_at(t, 1)
        h.contact_at(t + 80000, 0)
    while h.time_us() < 300000000:
        if not h.stat(22):
            h.ex['memory'].write(h.store, ack, h.frame_buf())
            h.queue_frame(len(ack))
        h.app_step()
    out['B'] = v11_trace(h, HALT['none'])
    h = boot()  # C: AWAKE 300 s at boot, then unlinked HELLOs, check-in, sniff
    deliver(h, 1, pl.D_AWAKE, bytes([30]))
    out['C'] = v11_trace(h, h.run_to(430000))
    h = boot(image=trial_img)  # D: a trial image without a station: reset at 120 s
    out['D'] = v11_trace(h, h.run_to(200000))
    h = boot('probe_host_prod')  # E: the field build (30 s window, no log), no station
    out['E'] = v11_trace(h, h.run_to(300000))
    h = boot('probe_host_noawake')  # F: no window, an AWAKE 30 s alone
    deliver(h, 1, pl.D_AWAKE, bytes([3]))
    out['F'] = v11_trace(h, h.run_to(120000))
    h = boot()  # G: a driver blocks standby after 200 s: the watchdog resets 4 s after the last feed
    assert h.run_to(200000) == HALT['none']
    h.set_standby_blocked(1)
    out['G'] = v11_trace(h, h.run_to(400000))
    return out


V11_DIGESTS = {  # (trace digest, summary)
    'A': ('7efa274226e4dd7606a1e4ee51d2be767d88aba19546897124c6c3a01c826223',
          {'n_tx': 31, 'standby_ms': 482596, 'idle_ms': 120464, 'feeds': 244}),
    'B': ('a73abaee213496c4496ee764080b19f111fc9cfa838586405e68fb828d35109e',
          {'n_tx': 3033, 'standby_ms': 170201, 'idle_ms': 129838, 'feeds': 7725}),
    'C': ('3523cffe846f5c741fb718f442f243da83d048832ec75c9295430c857d10a0bf',
          {'n_tx': 3002, 'standby_ms': 179927, 'idle_ms': 300234, 'feeds': 10566}),
    'D': ('cf5edc0574b47f67312492c2d5af13149b5913046c9acb95dab2bc868842ad2f',
          {'n_tx': 31, 'standby_ms': 37, 'idle_ms': 120028, 'feeds': 226}),
    'E': ('621f59e2a6d6e3ba4f4eaa9f88ba5d7f796cc7de567b3dbf78a22b3409277c96',
          {'n_tx': 31, 'standby_ms': 272957, 'idle_ms': 30052, 'feeds': 148}),
    'F': ('d9380efa972a70b6d19902fc698eeb1c14b5f830d7f53e7838252e3016dc7134',
          {'n_tx': 302, 'standby_ms': 120076, 'idle_ms': 30032, 'feeds': 1056}),
    'G': ('a200b2901f1bae59fa847e83543122097be9b6fd7a993fa21fe19389a5f0d43e',
          {'n_tx': 31, 'standby_ms': 122927, 'idle_ms': 180134, 'feeds': 234}),
}


if '--record-v11' in sys.argv:
    print('V11_DIGESTS = %r' % v11_scenarios())
    sys.exit(0)
got = v11_scenarios()
for k in sorted(V11_DIGESTS):
    assert got[k] == V11_DIGESTS[k], (k, got[k], V11_DIGESTS[k])
print('PASS: version 11 equivalence: the builds with power mode 2, the trial confirmed at the first reply and no boot '
      'HELLO phase give the version 11 golden digests in all %d scenarios (no station 10 min, linked with 5 closures, '
      'AWAKE 300 s, trial expiry, field build, AWAKE without a window, standby blocked: every TX and RX window, halt, '
      'standby/idle time, watchdog feeds, constraints and their event log, statistics, UART log and journal).'
      % len(V11_DIGESTS))


# AWAKE 30 (300 s) in the boot HELLO's window of the bring-up build (120 s window): both
# constraints stay held past the window until the AWAKE ends; the sleeps between the HELLOs (the
# station is gone: unlinked, a HELLO every slot) are WFI with the watchdog fed; released once.
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
t_dir, res = deliver(h, 1, pl.D_AWAKE, bytes([30]))
assert res == pl.D_AWAKE << 4 | pl.DR_APPLIED and h.awake_state(0) and held_by(h) == (1, 1), (res, held_by(h))
h.app_run(200000, 10000000)
assert h.awake_state(0) and not h.awake_state(2) and h.awake_state(1) and held_by(h) == (1, 1)
assert h.stat(19) == 0 and not h.awake_state(5)  # no standby so far; unlinked after the 30 s link timeout
h.app_run(t_dir // 1000 + 299000, 10000000)
assert held_by(h) == (1, 1) and h.stat(19) == 0
h.app_run(t_dir // 1000 + 305000, 10000000)
w = h.wdtd()
assert held_by(h) == (0, 0) and not h.awake_state(0) and h.mode() == 0 and h.stat(0) == HALT['none'], (held_by(h), h.mode())
assert w['resets'] == 0 and w['feeds'] > 2900, w  # fed at every step and sleep chunk
h.app_run(t_dir // 1000 + 430000, 10000000)
assert h.stat(19) > 100000 and h.stat(0) == HALT['none'] and held_by(h) == (0, 0)  # standby from then on, no second release
log = bytes(h.uart_byte(i) for i in range(h.stat(14)))
closed = [l for l in log.split(b'\r\n') if b'debug window closed' in l]
assert len(closed) == 1 and 299.0 <= float(closed[0][1:closed[0].index(b']')]) <= 302.0, closed
# AWAKE 0 releases them within one sleep chunk; the probe goes on (linked by that reply).
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
deliver(h, 1, pl.D_AWAKE, bytes([30]))
h.app_run(150000, 10000000)
assert held_by(h) == (1, 1) and not h.awake_state(5)
t0, res = deliver(h, 2, pl.D_AWAKE, bytes([0]))
assert res == pl.D_AWAKE << 4 | pl.DR_APPLIED and not h.awake_state(0)
h.app_step()
assert held_by(h) == (0, 0) and h.time_us() - t0 <= 1000000 and h.awake_state(5) and h.stat(0) == HALT['none']
# Without a debug window (BOARD_BOOT_AWAKE_MS=0) and in the field build (30 s window) an AWAKE alone
# takes and releases both constraints.
for module, units, window in (('probe_host_noawake', 3, 0), ('probe_host_prod', 6, 30000)):
    h = Host(module, flash=[(mk.SLOT_BASE[0], factory_a)])
    h.app_init()
    assert held_by(h) == ((1, 1) if window else (0, 0)) and h.awake_state(2) == (1 if window else 0)
    t0, res = deliver(h, 1, pl.D_AWAKE, bytes([units]))
    h.app_step()
    assert res == pl.D_AWAKE << 4 | pl.DR_APPLIED and held_by(h) == (1, 1), (module, held_by(h))
    h.app_run(t0 // 1000 + units * 10000 - 500, 10000000)
    assert held_by(h) == (1, 1), module
    h.app_run(t0 // 1000 + units * 10000 + 500, 10000000)
    assert held_by(h) == (0, 0) and h.stat(0) == HALT['none'] and h.wdt(8) == 0, (module, held_by(h))
# SIM without the simulator (default build): UNSUPPORTED (build), and the tail says so.
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
n0 = h.stat(31)
t0, res = deliver(h, 9, pl.D_SIM, bytes([3]))
assert res == pl.D_SIM << 4 | pl.DR_UNSUPPORTED and h.awake_state(4) >> 16 == pl.DU_BUILD
h.app_run(t0 // 1000 + 150, 100000)  # the forced window 100 ms later carries the result
tail = [h.tail_byte(i) for i in range(8)]
assert h.stat(31) > n0 and tail[5:] == [9, pl.D_SIM << 4 | pl.DR_UNSUPPORTED, pl.DU_BUILD] and not tail[4] & pl.P_SIM, tail
print('PASS: AWAKE directive on the platform: the constraints of the debug window stay held past its end until the '
      'AWAKE ends (300 s of WFI with the watchdog fed, unlinked HELLOs), released once ("debug window closed" at the '
      'AWAKE end); AWAKE 0 releases them at the next step; with no window (BOARD_BOOT_AWAKE_MS=0) and in the field '
      'build an AWAKE alone takes and releases them; SIM without the simulator answers UNSUPPORTED in the tail.')

# BOARD_CONTACT_SIM=1: stop releases the contact (DIO0 output off) until select or resume; both
# start touches again after the 3 s pause.
SIM_PAUSE_US = 3000000  # deliver() returns after the step that handled the directive has run its next action (<= 0.1 s)


def triggered_since(h, t):
    return [h.tx_time(i) for i in range(h.stat(2)) if h.tx_type(i) == 0x03 and h.tx_time(i) >= t]


h = Host('probe_host_sim', flash=[(mk.SLOT_BASE[0], factory_a)])
h.app_init()
t0, res = deliver(h, 1, pl.D_SIM, bytes([pl.SIM_STOP]))
assert res == pl.D_SIM << 4 | pl.DR_APPLIED and not h.pin_state(0) & 1
h.app_run(20000, 10000000)  # the first touch would come 15 s after the start
assert not triggered_since(h, 0) and not h.pin_state(0) & 1 and h.awake_state(5)
assert [h.tail_byte(i) for i in range(5, 8)] == [1, pl.D_SIM << 4 | pl.DR_APPLIED, 0] and h.tail_byte(4) & pl.P_SIM
assert deliver(h, 2, pl.D_SIM, bytes([250]))[1] == pl.D_SIM << 4 | pl.DR_RANGE  # no such scenario
t1, res = deliver(h, 3, pl.D_SIM, bytes([3]))
assert res == pl.D_SIM << 4 | pl.DR_APPLIED
h.app_run(t1 // 1000 + 8000, 10000000)
trig = triggered_since(h, t1)
assert trig and SIM_PAUSE_US - 150000 <= trig[0] - t1 <= SIM_PAUSE_US + 200000, (trig[:2], t1)
for _ in range(5):  # stop again (BUSY while a simulated touch is on: retried)
    t2, res = deliver(h, 4, pl.D_SIM, bytes([pl.SIM_STOP]))
    if res & 15 == pl.DR_APPLIED:
        break
    h.app_run(h.time_us() // 1000 + 700, 10000000)
assert res & 15 == pl.DR_APPLIED
h.app_run(t2 // 1000 + 6000, 10000000)
assert not triggered_since(h, t2 + 50000) and not h.pin_state(0) & 1
t3, res = deliver(h, 5, pl.D_SIM, bytes([pl.SIM_RESUME]))
assert res == pl.D_SIM << 4 | pl.DR_APPLIED
h.app_run(t3 // 1000 + 8000, 10000000)
trig = triggered_since(h, t3)
assert trig and SIM_PAUSE_US - 150000 <= trig[0] - t3 <= SIM_PAUSE_US + 200000 and h.stat(0) == HALT['none'], (trig[:2], t3)
print('PASS: SIM directive with the contact simulator: stop releases the contact and no touch follows (also past the '
      '15 s first touch), an unknown scenario is RANGE, select 3 and resume start touches after the 3 s pause; the '
      'tail carries the result and the SIM flag.')


# ---- 9. Journal, reset diagnostics, stats, post-mortem ring, ClockP guard, bench test variants ------
# The journal (app/main.c, .noinit at 0x20003000 on the target) is a variable of the host build; a
# reset that keeps SRAM is modelled by handing its bytes to the next instance (Host(noinit=...)),
# with the reset source in AON_SYSCTL RESETCTL.
HOST_J = (('probe_host_tr', ['BOARD_TEST_RESETS=1', NO_HELLO]),
          ('probe_host_drop', ['BOARD_TEST_CLOCKP_DROP=1', 'BOARD_BOOT_AWAKE_MS=2147483u', NO_HELLO]))
HOST_MODULES.update({name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_J})

RESETCTL, PWRCTL, CTL1, WARMRESET = 0x40090004, 0x40090000, 0x40091024, 0x40082110
EVFLAGS, CH2CMPINC, EVTOMCUSEL, MCUWUSEL = 0x40092004, 0x40092024, 0x40093008, 0x40093000
INT_AON_PROG0 = 45
JNL_MAGIC, JNL_SIZE = 0x4C4E524A, 1096
JNL_HDR = ('magic', 'magic_inv', 'layout', 'size', 'boot', 'fw_version', 'up_s', 'cause', 'prev_cause', 'test_state',
           'test_count', 'detail', 'prev_up_s', 'resetctl', 'ctl1', 'warmreset', 'pwrctl_boot', 'rtc_boot',
           'evflags_boot', 'dcdc0', 'dcdc1', 'crc')
JNL_HDR_FMT = '<IIHHIII4B11I'
PM_FIELDS = ('seq', 'rtc', 'ch0cmp', 'a', 'b', 'c', 'kind', 'evf', 'pwr', 'vdds', 'chk')
PM_FMT = '<6I4BI'
PM_KIND = dict(boot=1, sleep=2, stby=3, rescue=4, due=5, reset=6, drop=7)
JNL = dict(cold=0, lost=1, valid=2, valid_por=3)
CAUSE = dict(none=0, ota=1, station_reset=2, trial=3, init_fail=4, wdt_test=5, test=6, reboot=7, trial_end=8, trial_cut=9)
SEC = 65536  # RTC compare units per second
assert struct.calcsize(JNL_HDR_FMT) == 72 and struct.calcsize(PM_FMT) == 32


def jnl_header(b):
    return dict(zip(JNL_HDR, struct.unpack_from(JNL_HDR_FMT, b, 0)))


def jnl_valid(b):
    h = jnl_header(b)
    return ((h['magic'], h['magic_inv'], h['layout'], h['size']) == (JNL_MAGIC, ~JNL_MAGIC & 0xFFFFFFFF, 1, JNL_SIZE) and
            h['crc'] == zlib.crc32(bytes(b[:68])) & 0xFFFFFFFF)


def pm_chk(r):
    return ~(r['seq'] ^ r['rtc'] ^ r['ch0cmp'] ^ r['a'] ^ r['b'] ^ r['c'] ^
             (r['kind'] | r['evf'] << 8 | r['pwr'] << 16 | r['vdds'] << 24) ^ 0x504D5231) & 0xFFFFFFFF


def pm_records(b):
    """The intact post-mortem records, oldest first."""
    recs = [dict(zip(PM_FIELDS, struct.unpack_from(PM_FMT, b, 72 + 32 * i))) for i in range(32)]
    return sorted((r for i, r in enumerate(recs) if r['seq'] and r['seq'] % 32 == i and r['chk'] == pm_chk(r)),
                  key=lambda r: r['seq'])


def boot_host(module='probe_host', noinit=None, src=0, image=None, jtag=None, guard=None, regs=(), pre_us=0, vdds=None):
    """One boot: a fresh instance with the journal a reset kept (noinit), reset source src, extra
    registers, the JTAG power domain, the guard model (JTAG event level) and the battery (idle, TX
    mV) set; then app_init."""
    h = Host(module, flash=[(mk.SLOT_BASE[0], image or factory_a)], noinit=noinit)
    h.set_reg(RESETCTL, src << 1)
    for addr, v in regs:
        h.set_reg(addr, v)
    if jtag is not None:
        h.set_jtag_pd(jtag)
    if guard is not None:
        h.set_guard_model(1, guard)
    if vdds is not None:
        h.set_vdds(*vdds)
    while pre_us > 0:  # the RTC kept running since the previous boot
        h.busy(min(pre_us, 4000000000))
        pre_us -= min(pre_us, 4000000000)
    h.app_init()
    return h


def t16(v):
    """An RTC compare value (16.16 s) as the log prints it (log_t16)."""
    return b'%d.%03d' % (v >> 16, ((v & 0xFFFF) * 1000) >> 16)


def jnl_with(b, **fields):
    """The journal b with header fields changed and its CRC made valid again."""
    hd = jnl_header(b)
    hd.update(fields)
    out = bytearray(b)
    struct.pack_into(JNL_HDR_FMT, out, 0, *[hd[k] for k in JNL_HDR])
    struct.pack_into('<I', out, 68, zlib.crc32(bytes(out[:68])) & 0xFFFFFFFF)
    return bytes(out)


def run_collect(h, t_end_ms, kinds, step_ms=1000, until=None):
    """Runs to t_end_ms in steps short enough that the 32-record ring cannot move past a record,
    collecting the records of these kinds (by seq). until(h): stop early once it is true.
    Returns (records oldest first, the journal at the end)."""
    got = {}
    t = h.time_us() // 1000
    while t < t_end_ms:
        t = min(t + step_ms, t_end_ms)
        assert h.run_to(t) == HALT['none']
        for r in pm_records(h.journal()):
            if r['kind'] in kinds:
                got[r['seq']] = r
        if until and until(h):
            break
    return [got[s] for s in sorted(got)], h.journal()


def lines_of(log, key):
    return [l for l in log.split(b'\r\n') if key in l]


def line_of(log, key):
    """The one line containing key, without its time stamp."""
    m = lines_of(log, key)
    assert len(m) == 1, (key, m, log[-3000:])
    return m[0][m[0].index(b'] ') + 2:]


def expect_reset(h, fn, *args):
    try:
        fn(*args)
    except (wasmtime.Trap, wasmtime.WasmtimeError):
        return h.stat(0)
    raise AssertionError('no reset')


trial_a = with_state(img[0], seq=2, pending=0)  # pending, not confirmed: a trial image

# -- J1: journal states and the boot counter --
h = boot_host()
log = h.log()
assert line_of(log, b'journal: ') == b'journal: cold boot=1' and h.app_stat(13) == JNL['cold'], log
assert line_of(log, b'post-mortem') == b'post-mortem: none (journal cold)'
j1 = h.journal()
hd = jnl_header(j1)
assert jnl_valid(j1) and (hd['boot'], hd['fw_version'], hd['cause'], hd['up_s']) == (1, 42, 0, 0), hd
recs = pm_records(j1)
assert len(recs) == 1 and recs[0]['seq'] == 1 and recs[0]['kind'] == PM_KIND['boot'] and recs[0]['c'] == 1, recs
h = boot_host(noinit=j1, src=1)  # pin reset: SRAM kept
log = h.log()
assert line_of(log, b'journal: ') == b'journal: valid boot=2 prev_cause=none prev_up>=0 (unplanned)', log
assert line_of(log, b'post-mortem: ') == b'post-mortem: 1 records, seq 1..1'
assert line_of(log, b'] pm 1 ') == b'pm 1 boot t=0.000 resetctl=0x00000000 rtc_start=0.000 boot=1 jnl=cold'
j2 = h.journal()
assert jnl_header(j2)['boot'] == 2 and [r['seq'] for r in pm_records(j2)] == [1, 2] and h.app_stat(13) == JNL['valid']
garbage = bytes(random.Random(3).getrandbits(8) for _ in range(JNL_SIZE))
h = boot_host(noinit=garbage, src=1)  # SRAM not kept
assert line_of(h.log(), b'journal: ') == b'journal: lost boot=1' and jnl_header(h.journal())['boot'] == 1
assert line_of(h.log(), b'post-mortem') == b'post-mortem: none (journal lost)'
h = boot_host(noinit=j2, src=0)  # a power-on that kept SRAM (short power cut)
assert line_of(h.log(), b'journal: ') == b'journal: valid-por boot=3 prev_cause=none prev_up>=0'
bad = bytearray(j2)
bad[13] ^= 1  # the boot count changes: the CRC no longer matches
h = boot_host(noinit=bytes(bad), src=1)
assert line_of(h.log(), b'journal: ') == b'journal: lost boot=1'
other = bytearray(j2)  # a journal of another layout, with a valid CRC
struct.pack_into('<H', other, 8, 2)
struct.pack_into('<I', other, 68, zlib.crc32(bytes(other[:68])) & 0xFFFFFFFF)
h = boot_host(noinit=bytes(other), src=1)
assert line_of(h.log(), b'journal: ') == b'journal: lost boot=1 (other layout 2)'
print('PASS: journal: cold at power-on, valid across a reset that keeps SRAM (boot count, previous boot printed), lost '
      'with SRAM garbage, a corrupt CRC or another layout (named), valid-por after a power-on that kept it.')

# -- J2: raw reset registers verbatim; the existing banner lines unchanged --
h = boot_host(src=6, regs=((RESETCTL, 0x0000300C), (CTL1, 0x5), (WARMRESET, 0x4)), pre_us=1234567)
ls = [l[l.index(b'] ') + 2:] for l in h.log().split(b'\r\n') if l]
assert ls[0] == b'mh20 probe boot: fw 0000002a, slot A, reset: system reset, id 12345678', ls
assert ls[1].startswith(b'vdds 3000 mV, chip id ') and ls[1].endswith(b', JTAG power domain on'), ls
assert ls[2] == b'debug window: no standby for 120 s, a debugger can connect without RST', ls
assert ls[3] == b'reset: src=6 resetctl=0x0000300c ctl1=0x00000005 warmreset=0x00000004 rtc_start=1.234', ls
assert ls[4] == b'power: pwrctl_boot=0x00000000 pwrctl=0x00000000 jtag_pd=1', ls
assert ls[5] == b'journal: lost boot=1' and ls[6].startswith(b'opts: ') and ls[7] == b'post-mortem: none (journal lost)', ls
hd = jnl_header(h.journal())
assert (hd['resetctl'], hd['ctl1'], hd['warmreset']) == (0x300C, 5, 4) and abs(hd['rtc_boot'] / SEC - 1.2346) < 0.001, hd
print('PASS: reset diagnostics: RESETCTL, AON_WUC CTL1, PRCM WARMRESET and the RTC of the previous boot printed raw '
      'and kept in the journal, after the unchanged banner lines.')

# -- J3: planned reset causes and what the reset source says about them --
h = boot_host()
assert expect_reset(h, deliver, h, 1, pl.D_RESET) == HALT['sysreset']
j = h.journal()
hd = jnl_header(j)
assert jnl_valid(j) and (hd['cause'], hd['detail']) == (CAUSE['station_reset'], 2), hd
assert lines_of(h.log(), b'] reboot with the JTAG power domain on')  # the reboot warning stays
g = boot_host(noinit=j, src=6)
log = g.log()
assert re.fullmatch(rb'journal: valid boot=2 prev_cause=station-reset prev_up=\d', line_of(log, b'journal: ')), log
assert re.search(rb'\] pm \d+ reset t=[\d.]+ cause=station-reset detail=2 up=\d\r\n', log), log
g = boot_host(noinit=j, src=1)  # planned, but a pin reset (or the watchdog) came first
assert line_of(g.log(), b'journal: ').endswith(b' (planned reset did not complete: src 1)')
h = boot_host(image=trial_a)  # a trial image without a station: reset at 120 s
assert h.run_to(130000) == HALT['sysreset']
hd = jnl_header(h.journal())
assert (hd['cause'], hd['detail'], hd['up_s']) == (CAUSE['trial'], 3, 120), hd
g = boot_host(noinit=h.journal(), src=6)
assert line_of(g.log(), b'journal: ') == b'journal: valid boot=2 prev_cause=trial-expiry prev_up=120'
g = boot_host(noinit=j1, src=6)  # system reset without a planned cause
assert line_of(g.log(), b'journal: ') == b'journal: valid boot=2 prev_cause=none prev_up>=0 (unplanned: fault handler or debugger)'
# The core's other reboot reasons, through plat_reboot() as the core calls it: the reboot after an
# OTA update, and a reboot without a reason (not expected; recorded as "reboot").
for why, cause, name in ((1, CAUSE['ota'], b'ota'), (0, CAUSE['reboot'], b'reboot')):
    h = boot_host()
    assert h.run_to(2000) == HALT['none'] and h.time_us() < 2200000  # HELLO slots of the first 3 s
    assert expect_reset(h, h.reboot_with, why) == HALT['sysreset']
    hd = jnl_header(h.journal())
    assert jnl_valid(h.journal()) and (hd['cause'], hd['detail'], hd['up_s']) == (cause, why, 2), (why, hd)
    log = boot_host(noinit=h.journal(), src=6).log()
    assert line_of(log, b'journal: ') == b'journal: valid boot=2 prev_cause=' + name + b' prev_up=2', log
    assert re.search(rb'\] pm \d+ reset t=2\.\d{3} cause=' + name + rb' detail=%d up=2\r\n' % why, log), log
# -- J4: an init failure (PIN_open) is a planned reset too --
h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
h.fail_pin_open(1)
assert h.halts('app_init') == HALT['sysreset']
hd = jnl_header(h.journal())
assert (hd['cause'], hd['detail']) == (CAUSE['init_fail'], 2), hd
g = boot_host(noinit=h.journal(), src=6)
log = g.log()
assert line_of(log, b'journal: ') == b'journal: valid boot=2 prev_cause=init-fail prev_up=0', log
assert re.search(rb'\] pm 2 reset t=0\.000 cause=init-fail detail=2 up=0\r\n', log), log
print('PASS: planned resets: the station\'s RESET (station-reset, with the JTAG warning), a trial expiry at 120 s '
      '(trial-expiry, prev_up=120), the reboot after an OTA update (ota), a core reboot without a reason (reboot) and '
      'an init failure (init-fail, detail 2) are recorded before the reset and printed at the next boot; a planned '
      'cause with the wrong reset source and a system reset without one are flagged.')

# -- F2b: the DC/DC bits are cleared at the start --
h = boot_host(regs=((PWRCTL, 7),))
assert h.reg(PWRCTL) == 2 and jnl_header(h.journal())['pwrctl_boot'] == 7
assert line_of(h.log(), b'power: ') == b'power: pwrctl_boot=0x00000007 pwrctl=0x00000002 jtag_pd=1 (DC/DC bits cleared)'
assert h.run_to(70000) == HALT['none']
assert re.fullmatch(rb'stats idle=0 wfi=\d+ pwrctl=0x00000002', line_of(h.log(), b'] stats idle=')), h.log()[-2000:]
print('PASS: PWRCTL 0x7 at the start: DCDC_ACTIVE and DCDC_EN cleared, EXT_REG_MODE kept (0x2), logged in the banner '
      'and the stats.')

# -- S1: stats lines every minute, counts per interval --
STATS_KEYS = (b'stats up=', b'stats stby=', b'stats idle=', b'stats wake_t=', b'stats sw_guard=', b'stats rescue=',
              b'stats rf_post=', b'stats rf_guard=', b'stats vdds_min=', b'stats rx_win=', b'stats rx_fgn=',
              b'stats snf_win=', b'stats snf_rssi=', b'stats rq_win=', b'stats rq_sil=', b'stats rq_rssi=',
              b'stats gap_ms=')
STATS_MAX = 62  # characters per line without its CRLF: 64 on the wire, about 5.6 ms


def stats_snapshots(log):
    """[(time, {name: value}, lines)] per snapshot, in order."""
    groups = {}
    for l in lines_of(log, b'] stats '):
        groups.setdefault(l[1:l.index(b']')], []).append(l)
    out = []
    for t, ls in sorted(groups.items(), key=lambda kv: float(kv[0])):
        assert [l[l.index(b'] ') + 2:].split(b'=')[0] + b'=' for l in ls] == list(STATS_KEYS), ls
        assert all(len(l) <= STATS_MAX for l in ls), ls
        out.append((float(t), {k.decode(): v.decode() for k, v in re.findall(rb'(\w+)=(\S+)', b' '.join(ls))}, ls))
    return out


# No station: HELLOs in the first 3 s, then sniff (an RX every 60 s, no TX); every TX sags the cell to
# 2500 mV. The sniff RX at 123 s starts the radio in 1.6 ms instead of 1 ms. At about 243 s a WAKE and
# an AWAKE 300 s: a HELLO every slot, standby held off.
h = boot_host(vdds=(3000, 2500))
assert h.run_to(100000) == HALT['none']
h.set_rf_powerup(1600)
assert h.run_to(150000) == HALT['none']
h.set_rf_powerup(1000)
assert h.run_to(200000) == HALT['none']
h.queue_wake(0)
while h.mode() == 0:
    h.app_step()
assert deliver(h, 1, pl.D_AWAKE, bytes([30]))[1] == pl.D_AWAKE << 4 | pl.DR_APPLIED
assert h.run_to(600000) == HALT['none']
snaps = stats_snapshots(h.log())
ts = [t for t, _, _ in snaps]  # at the first sleep with room after each minute (sniff: 63 s, 123 s, ...; AWAKE: 300 s, ...)
assert len(ts) >= 9 and all(0 <= t - 60 * (i + 1) < 5 for i, t in enumerate(ts)), ts
v = dict((round(t / 60), v) for t, v, _ in snaps)
assert (v[1]['up'], v[1]['boot'], v[1]['jnl'], v[1]['skip'], v[1]['stby'], v[1]['stby_ms'], v[1]['idle'],
        v[1]['jtag_pd'], v[1]['rescue'], v[1]['stack'], v[1]['vdds_min']) == (
    str(int(ts[0])), '1', 'cold', '0', '0', '0', '0', '1', '0', '512/2048', '2500'), v[1]
assert int(v[1]['wfi']) > 0 and int(v[1]['wake_t']) > 0 and 1000 <= int(v[1]['fs_max']) < 1600, v[1]
for m in range(2, 5):  # sniff (the window ends at 120 s): standby; no TX, so the minimum is the idle reading
    assert int(v[m]['stby']) >= 1 and v[m]['sw_rtc'] == v[m]['stby'] and v[m]['jtag_pd'] == '0', (m, v[m])
    assert v[m]['vdds_min'] == ('3000' if m < 4 else '2500'), (m, v[m])  # 4: the HELLO after the WAKE
    assert int(v[m]['stby_max']) <= int(v[m]['stby_ms']), (m, v[m])
assert 2500 <= int(v[2]['stby_ms']) <= 3500 and int(v[2]['fs_max']) >= 1600, v[2]  # 120..123 s; the slow start
assert all(59000 <= int(v[m]['stby_ms']) <= 61000 for m in (3, 4)), (v[3], v[4])  # per interval, not a total
assert 1000 <= int(v[3]['fs_max']) < 1600, v[3]  # the slow start of the minute before is not carried over
for m in range(5, 9):  # the AWAKE: a HELLO every slot (TX: 2500 mV); standby held off
    assert v[m]['vdds_min'] == '2500' and int(v[m]['stby_max']) < 1000, (m, v[m])  # not the 60 s of minute 4
    assert 550 <= int(v[m]['wake_t']) <= 610 and int(v[m]['wfi']) >= int(v[m]['wake_t']), (m, v[m])
    assert m == 5 or (v[m]['stby'], v[m]['stby_ms'], v[m]['stby_max']) == ('0', '0', '0'), (m, v[m])
for m, x in v.items():
    assert int(x['up']) == int(ts[m - 1]) and x['rescue'] == '0' and x['stack'] == '512/2048', (m, x)
    assert all(x[k] == '0' for k in ('rf_post', 'rf_fs', 'rf_guard', 'rf_retry', 'tx_late', 'skip')), (m, x)
    # The sniff RX polls the RSSI (BOARD_RX_DIAG) and ends up to 250 us after the radio command, which
    # moves the sniff sleep against ClockP's tick: its last few ms may be one TI idle call.
    assert int(x['idle']) <= 1, (m, x)
assert sum(int(x['stby']) for x in v.values()) <= h.app_stat(0)  # the intervals add up to the total
assert h.app_stat(0) == h.stat(32) == h.stat(33) == h.stat(34) > 0  # one notify pair per model standby
# Receiver lines: windows and frames per interval; the model's channel reads -100 dBm in every RX.
for m, x in v.items():
    assert x['temp'] == '25' and (x['rx_bad'], x['rx_fgn'], x['rx_stop']) == ('0', '0', '0'), (m, x)
    assert int(x['rx_frm']) <= int(x['rx_sync']) and int(x['snf_frm']) <= int(x['snf_win']) <= int(x['rx_win']), (m, x)
for m in (2, 3):  # sniff without a station: one RX-only window a minute, nothing received
    assert (v[m]['snf_win'], v[m]['snf_frm'], v[m]['rx_frm'], v[m]['snf_rssi']) == ('1', '0', '0', '-100/-100'), (m, v[m])
for m in range(6, 9):  # the AWAKE: a HELLO with a reply window every slot, no sniff
    assert int(v[m]['rx_win']) >= 550 and (v[m]['snf_win'], v[m]['snf_rssi']) == ('0', 'none'), (m, v[m])
# RX quality lines (the core's counts of the station's replies): the 31 boot HELLO windows silent, the
# check-in a loss, the 3 s first-link gap; nothing while sniffing (the gap frozen); the AWAKE directive
# the one reply (-60 dBm, a link) right after the WAKE; then silent HELLO windows with the gap running.
assert (v[1]['rq_win'], v[1]['rq_ok'], v[1]['rq_bad'], v[1]['rq_sil'], v[1]['loss'], v[1]['chk'], v[1]['link']) == \
    ('31', '0', '0', '31', '1', '1', '0'), v[1]
assert (v[1]['rq_rssi'], v[1]['bad_rssi']) == ('none', 'none') and re.fullmatch(r'30\d\d/30\d\d', v[1]['gap_ms']), v[1]
for m in (2, 3):
    assert (v[m]['rq_win'], v[m]['loss'], v[m]['link'], v[m]['rq_rssi']) == ('0', '0', '0', 'none'), (m, v[m])
    assert v[m]['gap_ms'] == '0/' + v[1]['gap_ms'].split('/')[1], (m, v[m])  # frozen in sniff
assert (v[4]['rq_win'], v[4]['rq_sil'], v[4]['link'], v[4]['rq_rssi']) == ('1', '1', '0', 'none'), v[4]  # the first HELLO
gap4, boot4 = map(int, v[4]['gap_ms'].split('/'))
assert gap4 < 1000 and boot4 == int(v[1]['gap_ms'].split('/')[1]), v[4]  # the WAKE restarted the gap
assert (v[5]['rq_ok'], v[5]['link'], v[5]['rq_rssi']) == ('1', '1', '-60/-60/-60'), v[5]  # the AWAKE directive
for m in range(6, 9):
    w = int(v[m]['rq_win'])
    assert w >= 550 and v[m]['rq_sil'] == str(w) and v[m]['rq_ok'] == '0' and v[m]['rq_rssi'] == 'none', (m, v[m])
    assert int(v[m]['gap_ms'].split('/')[0]) >= (m - 5) * 60000, (m, v[m])  # the ongoing gap since the last reply
sn = lines_of(h.log(), b'] sniff: ')
assert len(sn) >= 3 and all(re.fullmatch(rb'\[\d+\.\d{3}\] sniff: nothing, sync 0 bad 0, rssi -100\.\.-100 dBm \(\d+\)', l)
                            for l in sn[:-1]), sn
assert re.fullmatch(rb'\[\d+\.\d{3}\] sniff: frame, sync 1 bad 0, rssi -100\.\.-100 dBm \(\d+\)', sn[-1]), sn
assert all(30 <= int(l.split(b'(')[1][:-1]) <= 60 for l in sn[:-1]), sn  # a reading about every 250 us of 12 ms
print('PASS: stats: 17 lines of at most %d characters at every minute, counts per interval: in the window stby=0 '
      'idle=0 jtag_pd=1, then standbys (all woken by ClockP, about 60000 ms per sniff minute) and jtag_pd=0; '
      'stby_max, fs_max and vdds_min restart every minute (a slow radio start and TX sags do not stick); none in an '
      'AWAKE; stack=512/2048, no rescue, no radio error; receiver: one sniff window a minute with its RSSI '
      '(snf_rssi=-100/-100), a reply window per AWAKE HELLO, a "sniff:" line per sniff window (nothing, then the WAKE); '
      'RX quality: 31 silent boot HELLO windows, a loss and a check-in, gaps (3 s at boot, frozen in sniff, 240 s to '
      'the AWAKE reply, then running), the reply\'s RSSI.' % STATS_MAX)

# -- S2: the stats never move a slot or hold up a touch more than one line --


def awake_probe():
    """Bring-up build with AWAKE 300 s: linked by the directive, unlinked after 30 s (a HELLO every slot)."""
    a = boot_host()
    deliver(a, 1, pl.D_AWAKE, bytes([30]))
    return a


h = awake_probe()
assert h.run_to(130000) == HALT['none']
hello = [h.tx_time(i) for i in range(h.stat(2)) if h.tx_type(i) == 0x01]
for mark in (60e6, 120e6):
    near = [t for t in hello if mark - 2e6 <= t <= mark + 3e6]
    gaps = [b - a for a, b in zip(near, near[1:])]
    assert len(gaps) >= 45 and all(abs(g - 100000) <= 2 * RTC_TICK for g in gaps), (mark, gaps)
t_snap = int(float(lines_of(h.log(), b'] stats up=')[0][1:].split(b']')[0]) * 1e6)
delays = []
for d in range(-4000, 48001, 2500):
    g = awake_probe()
    te = t_snap + d
    g.contact_at(te, 1)
    g.contact_at(te + 30000, 0)
    assert g.run_to(te // 1000 + 400) == HALT['none']
    tr = [g.tx_time(i) for i in range(g.stat(2)) if g.tx_type(i) == 0x03 and g.tx_time(i) >= te]
    delays.append(tr[0] - te)
assert max(delays) <= 2600 + 320 + 5600 and max(delays) > 3600, delays
print('PASS: stats print: unlinked HELLO slots stay on the 100 ms grid across the 60 s and 120 s marks; a touch during '
      'the printing waits for at most one line (first TRIGGERED %d..%d us after the edge, 21 edges across the window).'
      % (min(delays), max(delays)))

# -- S4: the lines stay short however long the probe runs --
# 46 days of uptime (7-digit stamps), boot 999999, the totals preloaded with 5000000 (the standby time
# past the 32-bit wrap of its milliseconds), rescue and skip 99999; then an AWAKE (a HELLO every slot,
# the busiest minutes) and sniff minutes.
h = boot_host(noinit=jnl_with(j2, boot=999998), src=1, pre_us=4000000 * 10**6)
h.stats_preload(5000000, 99999)
h.rxq_preload(60000, -127, 2000000000)  # the widest RX quality lines: 5-digit counts, a 7-digit gap, 4-character dBm
deliver(h, 1, pl.D_AWAKE, bytes([30]))
t0 = h.time_us() / 1e6
assert h.run_to(int(t0 * 1000) + 545000) == HALT['none']
snaps = stats_snapshots(h.log())  # every line at most STATS_MAX characters
assert len(snaps) >= 9 and all(len(b'%d' % t) == 7 for t, _, _ in snaps), [t for t, _, _ in snaps]
assert all((x['boot'], x['rescue'], x['skip']) == ('999999', '99999', '99999') for _, x, _ in snaps), snaps[0]
x = snaps[0][1]
assert len(x['rq_win']) == len(x['rq_ok']) == len(x['rq_bad']) == len(x['rq_sil']) == 5, x
assert x['gap_ms'] == '2000000/2000000' and x['rq_rssi'].startswith('-127/') and x['bad_rssi'] == '-127', x
awake = [x for t, x, _ in snaps if t0 + 70 < t < t0 + 290]
assert len(awake) >= 3 and all(550 <= int(x['wake_t']) <= 610 and x['stby'] == '0' for x in awake), awake
sniff = [x for t, x, _ in snaps if t > t0 + 400]  # the AWAKE ends at 300 s: a check-in, then sniff
assert len(sniff) >= 2 and all(59000 <= int(x['stby_ms']) <= 61000 and int(x['stby']) <= 2 for x in sniff), sniff
longest = max(len(l) for _, _, ls in snaps for l in ls)
print('PASS: stats width: at %d s of uptime with boot 999999 and totals of 5000000 (standby past the 32-bit '
      'millisecond wrap) the lines carry the counts of the interval (about 600 sleeps per AWAKE minute, 60000 ms of '
      'standby per sniff minute); longest line %d characters (at most %d).' % (t0, longest, STATS_MAX))

# -- S5: more recorded lines than one sleep can print: the rest waits for the next sleeps --
h = awake_probe()
assert h.run_to(40000) == HALT['none']  # unlinked since 30 s: a HELLO every slot
t_push, n_log = h.time_us(), h.stat(14)
h.log_events(40)  # about 6 ms each: 13 fit in a 95 ms sleep before the 12 ms margin
counts = []
while h.time_us() < t_push + 1500000:
    h.app_step()
    counts.append(len(lines_of(h.log()[n_log:], b'] test event, ')))
ev = lines_of(h.log()[n_log:], b'] test event, ')
assert [int(l[-8:], 16) for l in ev] == list(range(40)), ev  # all of them, in order
assert all(abs(float(l[1:l.index(b']')]) - t_push / 1e6) < 0.002 for l in ev), ev[:2]  # stamped when recorded
partial = sorted({c for c in counts if 0 < c < 40})
assert len(partial) >= 2, counts  # printed over at least three sleeps
hello = [h.tx_time(i) for i in range(h.stat(2)) if h.tx_type(i) == 0x01 and t_push - 500000 <= h.tx_time(i) <= t_push + 1500000]
gaps = [b - a for a, b in zip(hello, hello[1:])]
assert len(gaps) >= 18 and all(abs(g - 100000) <= 2 * RTC_TICK for g in gaps), gaps
print('PASS: 40 recorded lines at once: each sleep prints until 12 ms before its end (%s of 40 after the first '
      'sleeps), the rest follows in order with the time they were recorded; the HELLO slots stay on the 100 ms grid.'
      % '/'.join(str(c) for c in partial))

# -- S6: RX quality on the platform (version 16): receiver counts per window in the core's events, the
#    RX quality stats lines, the link event lines, the dump locator, the sniff RSSI fix --
def answer_windows(h, frame, until_us):
    """Queues frame (None: nothing) for every reply window until model time until_us (not while the
    probe sniffs: a frame left queued would go to its next sniff window)."""
    while h.time_us() < until_us:
        if frame and not h.stat(22) and h.mode() != 0:
            h.ex['memory'].write(h.store, frame, h.frame_buf())
            h.queue_frame(len(frame))
        h.app_step()


def answer_once(h, frame):
    """frame for the next RX window; steps until that window has taken it, and once more (the core
    takes the window's event)."""
    h.ex['memory'].write(h.store, frame, h.frame_buf())
    h.queue_frame(len(frame))
    while h.stat(22):
        h.app_step()
    h.app_step()


def flipped(f, *bits):
    """f with the given bits (byte << 3 | bit) flipped."""
    g = bytearray(f)
    for p in bits:
        g[p >> 3] ^= 1 << (p & 7)
    return bytes(g)


ACK = pl.ack(PROBE_ID)
h = boot_host()
# Per minute: an ACK in every window, then ACKs with byte 1 bit 3 flipped (rejected: bad, -60 dBm; the
# check-in 30 s after the last valid one, then sniff), then no station.
answer_windows(h, ACK, 60000000)
answer_windows(h, flipped(ACK, 1 << 3 | 3), 120000000)
answer_windows(h, None, 152000000)  # the stats lines of the sniff come after its window at about 150 s
log = h.log()
sn = stats_snapshots(log)
x0, x1 = sn[0][1], sn[1][1]
assert (h.rxq(4), h.rxq(5), h.mode()) == (1, 1, 0)  # one check-in, one loss
w = int(x0['rq_win'])
assert w >= 115 and int(x0['rq_ok']) >= w - 1 and x0['rq_sil'] == '0' and x0['rq_rssi'] == '-60/-60/-60', x0
assert int(x0['gap_ms'].split('/')[0]) in range(495, 506), x0  # a reply every 500 ms
w = int(x1['rq_win'])
assert w >= 55 and int(x1['rq_bad']) >= w - 2 and int(x1['rq_ok']) <= 1 and x1['rq_sil'] == '0', x1
assert (x1['bad_rssi'], x1['loss'], x1['chk']) == ('-60', '1', '1'), x1
# rx_bad: the same entries (one more if the frame queued after the check-in window reached the sniff window).
assert int(x1['rx_bad']) - int(x1['rq_bad']) in (0, int(x1['snf_win'])), x1
assert int(x1['gap_ms'].split('/')[0]) >= 29000, x1  # folded at the sniff entry
bad = lines_of(log, b'] rx bad: ')
assert len(bad) >= 3 and all(l.endswith(b' fix=1.3') and b' 8a 78 56 34 12 ' in l for l in bad), bad
# The link event lines: up at the first reply, lost at the check-in (no reply 30 s, the counts since the
# last stats lines).
up = lines_of(log, b'] link up: ')
lost = lines_of(log, b'] link lost: ')
assert len(up) == 1 and re.fullmatch(rb'\[0\.\d{3}\] link up: down - s, first reply 0\.0\d\d s, rssi -60, win 1 ok 1 bad 0 sil 0', up[0]), up
assert len(lost) == 1 and re.search(rb'link lost: no reply 3[01]\.\d{3} s, rssi -60, win \d+ ok [01] bad \d+ sil 0$', lost[0]), lost
# A WAKE: up again, "down" since the loss record.
h.queue_wake(0)
while h.mode() == 0:
    h.app_step()
answer_windows(h, ACK, h.time_us() + 2000000)
h.app_run(h.time_us() // 1000 + 3000, 100000)
up = lines_of(h.log(), b'] link up: ')
t_lost = float(lost[0][1:lost[0].index(b']')])
m = re.fullmatch(rb'\[(\d+\.\d{3})\] link up: down (\d+\.\d{3}) s, first reply 0\.\d{3} s, rssi -60, win \d+ ok \d+ bad \d+ sil 0', up[1])
assert len(up) == 2 and m and abs(float(m.group(2)) - (float(m.group(1)) - t_lost)) < 0.01, up
# A SLEEP and a WAKE: no loss since the last link, so "down -" (not the time since the old loss).
answer_once(h, pl.sleep(PROBE_ID))
assert h.mode() == 0
h.queue_wake(0)
while h.mode() == 0:
    h.app_step()
answer_windows(h, ACK, h.time_us() + 2000000)
h.app_run(h.time_us() // 1000 + 3000, 100000)
up = lines_of(h.log(), b'] link up: ')
assert len(up) == 3 and re.fullmatch(rb'\[\d+\.\d{3}\] link up: down - s, first reply 0\.\d{3} s, rssi -60, win \d+ ok \d+ bad \d+ sil 0', up[2]), up
assert len(lines_of(h.log(), b'] link lost: ')) == 1
print('PASS: RX quality on the platform: a minute of ACKs (rq_ok = rq_win, -60 dBm, 500 ms gaps), then ACKs with one '
      'flipped bit (rq_bad = rq_win = rx_bad, bad_rssi -60, "rx bad:" dumps ending fix=1.3) until the check-in (a loss); '
      '"link up" at the first reply and after the WAKE (down %s s), "link lost" at the check-in; after a SLEEP and a '
      'WAKE "down -".' % m.group(2).decode())
# The dump locator: one flip (fix=1.3), two flips (fix=none: never one bit), the length byte (fix=0.0, the
# whole frame in the dump: 11 bytes of the ACK and one more).
h = boot_host()
answer_once(h, ACK)
n0 = len(h.log())
for f in (flipped(ACK, 1 << 3 | 3), flipped(ACK, 1 << 3 | 3, 4 << 3), flipped(ACK + b'\x5a', 0)):
    answer_once(h, f)
h.app_run(h.time_us() // 1000 + 2000, 100000)
bad = lines_of(h.log()[n0:], b'] rx bad: ')
assert [l.rsplit(b' ', 1)[1] for l in bad] == [b'fix=1.3', b'fix=none', b'fix=0.0'], bad
assert bad[2].split(b': ', 2)[2].startswith(b'0b 82 78 56 34 12'), bad[2]
# Entries longer than the dump (a CONFIG DIRECTIVE, L 30; 15 bytes kept): the locator works from the
# syndrome kept at capture, for a flip beyond the dump and one inside it; the CRC pair as computed.
h = boot_host()
answer_once(h, ACK)
n0 = len(h.log())
cfg = pl.directive(PROBE_ID, op=pl.D_CONFIG, args=pl.cfg_block(trigger_burst=3))
long_bad = [flipped(cfg, 20 << 3 | 5), flipped(cfg, 6 << 3 | 2)]
assert cfg[0] == 30 and [pl.crc_fix_reference(f) for f in long_bad] == [20 << 3 | 5, 6 << 3 | 2]
for f in long_bad:
    answer_once(h, f)
h.app_run(h.time_us() // 1000 + 2000, 100000)
bad = lines_of(h.log()[n0:], b'] rx bad: ')
assert [l.rsplit(b' ', 1)[1] for l in bad] == [b'fix=20.5', b'fix=6.2'], bad
for l, f in zip(bad, long_bad):
    crc = b'crc %04x/%04x rssi ' % (pl.crc16(f[:f[0] - 1]), f[f[0] - 1] << 8 | f[f[0]])
    assert crc in l and l.split(b': ', 2)[2].startswith(b' '.join(b'%02x' % x for x in f[:15]) + b' fix='), l
print('PASS: dump locator: "rx bad:" lines end with fix=1.3 (one flipped bit), fix=none (two), fix=0.0 (the length byte, '
      'with the whole frame in the dump); a CONFIG DIRECTIVE (L 30, longer than the dump) from the syndrome kept at '
      'capture: fix=20.5 (beyond the dump) and fix=6.2, with the computed / received CRC pair.')
# Sniff RSSI: the first reading of each RX (the receiver start) is skipped, a reading of 0 dBm dropped.
h = boot_host()
h.set_rssi_first(1, 0)
assert h.run_to(130000) == HALT['none']
sn = lines_of(h.log(), b'] sniff: ')
assert sn and all(re.fullmatch(rb'\[\d+\.\d{3}\] sniff: nothing, sync 0 bad 0, rssi -100\.\.-100 dBm \(\d+\)', l) for l in sn), sn
h.set_rssi_air(0)
assert h.run_to(190000) == HALT['none']
sn = lines_of(h.log(), b'] sniff: ')
m = re.fullmatch(rb'\[\d+\.\d{3}\] sniff: nothing, sync 0 bad 0, rssi none \((\d+) dropped\)', sn[-1])
assert m and 30 <= int(m.group(1)) <= 60, sn
assert stats_snapshots(h.log())[-1][1]['snf_rssi'] == 'none'
print('PASS: sniff RSSI: the receiver start (a first reading of 0 dBm) does not reach the maximum (-100..-100); a '
      'window of 0 dBm readings gives "rssi none (%s dropped)" and snf_rssi=none.' % m.group(1).decode())
# The field build (no log): an ACK with LINK_R_RXQ, and the next ACKWIN heartbeat is L 44 with the block.
q = boot_host('probe_host_prod')
answer_once(q, ACK)  # the first HELLO: linked
answer_once(q, pl.ack(PROBE_ID, rflags=pl.R_RXQ))
assert q.stat(40) == 0 and q.rxq(8) == 1
answer_once(q, ACK)  # the next window: its heartbeat carries the block, the reply delivers it
blk = [i for i in range(q.stat(2)) if q.tx_len(i) == 44]
assert q.stat(40) >= 1 and blk and q.tx_type(blk[0]) == pl.HEARTBEAT and q.stat(14) == 0, (q.stat(40), blk)
r = pl.decode_rxq(bytes(q.rxq_byte(i) for i in range(pl.RXQ_LEN)))
assert (r['layout'], r['rseq'], r['links'], r['silent'], r['bad'], r['losses']) == (1, 0, 1, 0, 0, 0), r
assert r['ok'] == r['win'] >= 2 and r['rssi_min'] == r['rssi_max'] == -60 and (q.rxq(7), q.rxq(8), q.rxq(9)) == (1, 0, 1), r
print('PASS: field build: an ACK with LINK_R_RXQ, the next window\'s heartbeat is L 44 with the block (win = ok = %d, '
      '-60 dBm, one link), delivered by the reply (rseq 1); no UART byte.' % r['win'])

# -- S3: the field build: no UART, the journal and the ring are kept anyway --
q = boot_host('probe_host_prod')
assert q.run_to(200000) == HALT['none'] and q.stat(14) == 0
j = q.journal()
hd = jnl_header(j)
recs = pm_records(j)
assert jnl_valid(j) and 180 <= hd['up_s'] <= 200 and hd['boot'] == 1, hd
assert len(recs) >= 8 and {PM_KIND['sleep'], PM_KIND['stby']} <= {r['kind'] for r in recs}, recs
print('PASS: field build (BOARD_BRINGUP=0): no UART byte; the journal uptime updated every minute and the ring written.')

# -- R1, R2: standby records, a hang in standby, a corrupt record --
h = boot_host()
assert h.run_to(300000) == HALT['none']
stby = [r for r in pm_records(h.journal()) if r['kind'] == PM_KIND['stby']]
assert stby and all(r['evf'] & 0x80 and r['b'] != 0xFFFFFFFF and 0 < (r['b'] - r['rtc']) & 0xFFFFFFFF < 61 * SEC
                    for r in stby), stby
assert h.app_stat(0) == h.stat(32) > 0
h = boot_host()
h.set_time_limit(250000)  # the model stops in the middle of the sniff standby that started at 244 s
assert h.run_to(300000) == HALT['time_limit']
j = h.journal()
recs = pm_records(j)
assert recs[-1]['kind'] == PM_KIND['stby'] and not recs[-1]['evf'] & 0x80, recs[-1]
assert recs[-2]['kind'] == PM_KIND['sleep'] and not recs[-2]['evf'] & 0x80, recs[-2]
g = boot_host(noinit=j, src=1)
log = g.log()
assert re.search(rb'\] pm %d stby t=24\d\.\d{3} cmp=[\d.]+ wusel=0x[0-9a-f]{8} out=open evf=\d/- rech=0x[0-9a-f]{8} '
                 rb'pwr=0x[0-9a-f]{2} vdds=3000\r\n' % recs[-1]['seq'], log), log[-2000:]
assert re.search(rb'\] pm %d sleep t=24\d\.\d{3} plan=\d+ end=open cmp=' % recs[-2]['seq'], log)
assert re.search(rb'\] pm \d+ sleep t=[\d.]+ plan=\d+ end=[\d.]+ timer chunks=\d+ cmp=[\d.]+ evf=\d/\d pwr=0x', log)
n_pm = len(lines_of(log, b'] pm '))
# The new boot's BOOT record takes the oldest slot before the print: 31 of a full ring are printed.
assert len(recs) == 32 and n_pm == 31 and line_of(log, b'post-mortem: ') == (
    b'post-mortem: 31 records, seq %d..%d' % (recs[1]['seq'], recs[-1]['seq'])), (len(recs), n_pm)
victim = recs[-3]
bad = bytearray(j)
bad[72 + 32 * (victim['seq'] % 32) + 12] ^= 0x40  # its a word
g = boot_host(noinit=bytes(bad), src=1)
log = g.log()
assert not lines_of(log, b'] pm %d ' % victim['seq']) and len(lines_of(log, b'] pm ')) == n_pm - 1, log[-3000:]
# A standby whose exit never came, closed by the next entry (written as the notification does).
stb = dict(recs[-1], b=0xFFFFFFFF, c=0, evf=recs[-1]['evf'] | 0x80 | 0x10)
stb['chk'] = pm_chk(stb)
ab = bytearray(j)
struct.pack_into(PM_FMT, ab, 72 + 32 * (stb['seq'] % 32), *[stb[k] for k in PM_FIELDS])
log = boot_host(noinit=bytes(ab), src=1).log()
assert re.search(rb'\] pm %d stby t=%s cmp=%s wusel=0x%08x out=aborted evf=%d/1 rech=0x00000000 pwr=0x%02x vdds=3000\r\n'
                 % (stb['seq'], t16(stb['rtc']), t16(stb['ch0cmp']), stb['a'], stb['evf'] & 7, stb['pwr']), log), log[-2000:]
print('PASS: post-mortem ring: one closed record per standby (as many as the model\'s standbys); a hang in standby '
      'leaves the standby and its sleep open, printed at the next boot (%d of the 32 records: the new boot record takes '
      'the oldest slot); a standby closed by the next entry prints out=aborted; a corrupt record is skipped.' % n_pm)

# -- G1..G4: the ClockP guard --
h = boot_host(guard=0)
assert h.run_to(600000) == HALT['none']
assert h.reg(CH2CMPINC) == 67961 and h.reg(EVTOMCUSEL) & 0x3F == 37 and h.reg(MCUWUSEL) >> 16 & 0x3F == 37
calls = h.app_stat(11)  # one call per period since the start (the run ends in a sniff sleep, past 600 s)
assert abs(calls - h.time_us() / (67961e6 / SEC)) <= 1.5 and calls == h.stat(35), (calls, h.time_us(), h.stat(35))
assert h.app_stat(9) == 0 and h.app_stat(6) > 400, (h.app_stat(9), h.app_stat(6))  # no rescue; most wake standby
assert stats_snapshots(h.log())[-1][1]['rescue'] == '0'
# Boot race: the routing and channel 2 survive a warm reset (stale event flag), or AON_PROG0 carries
# its reset default (the JTAG event, high), and its pending bit latched since the reset.
for sel, flags, jtag in ((0x002B2B25, 0x10000, 0), (0x002B2B2B, 0, 1)):
    h = Host(flash=[(mk.SLOT_BASE[0], factory_a)])
    h.set_guard_model(1, jtag)
    h.set_reg(EVTOMCUSEL, sel)
    h.set_reg(EVFLAGS, flags)
    h.irq_pend(INT_AON_PROG0)
    h.app_init()
    assert h.app_stat(11) == 0 and h.stat(35) == 0 and h.stat(38) == 3, (sel, h.app_stat(11), h.stat(38))
    assert jnl_header(h.journal())['evflags_boot'] == flags
    assert h.run_to(2900) == HALT['none'] and h.time_us() < 3000000 and h.app_stat(11) == 2 and h.app_stat(9) == 0, \
        (sel, h.time_us(), h.app_stat(11))  # then the guard runs normally (HELLOs until 3 s)
# A ClockP tick that never comes (the hang): rescued within one guard period, no reset.


def rescue_line_ok(log, r):
    """The rescue's event line and its post-mortem record line as printed at the next boot."""
    ms = r['a'] * 1000 >> 16
    return (lines_of(log, b'] clockp rescue: overdue %d ms' % ms) and
            re.search(rb'\] pm %d rescue t=%s cmp=%s overdue=%d evf=%d icsr=0x%08x n=%d\r\n'
                      % (r['seq'], t16(r['rtc']), t16(r['ch0cmp']), ms, r['evf'] & 7, r['b'], r['c']), log))


h = boot_host(guard=0)
assert h.run_to(200000) == HALT['none']
h.clockp_drop_next()  # the next tick is the end of the sniff sleep at 244 s
assert h.run_to(246000) == HALT['none'] and h.app_stat(9) == 1
j_rescue = h.journal()
rescue = [r for r in pm_records(j_rescue) if r['kind'] == PM_KIND['rescue']]
assert len(rescue) == 1 and 131 < rescue[0]['a'] <= int(1.04 * SEC) and rescue[0]['c'] == 1, rescue
assert rescue[0]['rtc'] - rescue[0]['ch0cmp'] == rescue[0]['a']
# The event flags as the guard found them, before it cleared anything: its own channel 2 event, and
# no channel 0 event (the stall signature: the compare passed without one).
assert rescue[0]['evf'] & 4 and not rescue[0]['evf'] & 1, rescue
assert h.run_to(400000) == HALT['none'] and h.app_stat(9) == 1 and h.wdt(8) == 0
log = h.log() + boot_host(noinit=j_rescue, src=1).log()
assert rescue_line_ok(log, rescue[0]), log[-3000:]
# A tick merely in service (1.5 ms from the RTC interrupt to ClockP's work) is "due", never a rescue.
# The guard meets that 1.5 ms window about once in 100 s: the records are collected as the run goes.
h = boot_host(guard=0)
h.clockp_service_latency(1500)
deliver(h, 1, pl.D_AWAKE, bytes([30]))  # a HELLO every slot: a ClockP tick every 100 ms
due, j_due = run_collect(h, 300000, (PM_KIND['due'], PM_KIND['rescue']), until=lambda x: x.app_stat(10) >= 1)
assert due and h.app_stat(9) == 0 and all(r['kind'] == PM_KIND['due'] for r in due), due
n_due0 = due[-1]
assert all(r['a'] <= 101 and r['b'] & 0x10000000 and r['evf'] & 4 for r in due), due  # within 1.5 ms (+ RTC steps), PendSV set
log = boot_host(noinit=j_due, src=1).log()
assert re.search(rb'\] pm %d due t=%s cmp=%s overdue=%dus evf=%d icsr=0x%08x\r\n'
                 % (n_due0['seq'], t16(n_due0['rtc']), t16(n_due0['ch0cmp']), n_due0['a'] * 1000000 >> 16,
                    n_due0['evf'] & 7, n_due0['b']), log), log[-2000:]
more, _ = run_collect(h, 300000, (PM_KIND['due'], PM_KIND['rescue']))
due = sorted({r['seq']: r for r in due + more}.values(), key=lambda r: r['seq'])
assert h.app_stat(10) == len(due) >= 2 and h.app_stat(9) == 0, (h.app_stat(10), h.app_stat(9), due)
assert all(r['kind'] == PM_KIND['due'] and r['a'] <= 101 and r['b'] & 0x10000000 and r['evf'] & 4 for r in due), due
# 5 ms in service: past the 2 ms threshold it counts as a rescue (overdue up to 5 ms), below it as due.
h = boot_host(guard=0)
h.clockp_service_latency(5000)
deliver(h, 1, pl.D_AWAKE, bytes([30]))
near, _ = run_collect(h, 300000, (PM_KIND['due'], PM_KIND['rescue']))
res5 = [r for r in near if r['kind'] == PM_KIND['rescue']]
due5 = [r for r in near if r['kind'] == PM_KIND['due']]
assert h.app_stat(9) == len(res5) >= 2 and h.app_stat(10) == len(due5), (h.app_stat(9), h.app_stat(10), near)
assert all(131 < r['a'] <= 5000 * SEC // 10**6 + 4 and r['evf'] & 4 for r in res5), res5
assert all(r['a'] <= 131 for r in due5), due5
print('PASS: ClockP guard: channel 2 every 1.037 s (67961), routed to AON_PROG0 and WU2, %d calls in 10 min, no '
      'rescue; no call during start-up with a stale channel 2 event or the JTAG event pending; a lost tick rescued '
      '(overdue %.0f ms, at most 1.04 s, the event flags taken before the clear) without a reset, its event line and '
      'record printed in ms; a tick in its 1.5 ms service latency counted as due (%d, each record within 1.5 ms with '
      'PendSV pending, printed in us), never as a rescue; 5 ms in service: %d rescues of 2..5 ms, %d due below 2 ms.'
      % (calls, rescue[0]['a'] * 1000 / SEC, len(due), len(res5), len(due5)))

# -- T1..T3: test resets (BOARD_TEST_RESETS) --


def tr_boot(noinit, src, jtag=0, image=None, until_ms=70000):
    b = boot_host('probe_host_tr', noinit=noinit, src=src, jtag=jtag, image=image)
    return b, b.run_to(until_ms)


b1, r = tr_boot(None, 0)  # power-on, cold journal: armed only
assert r == HALT['none'] and line_of(b1.log(), b'test resets: ') == (
    b'test resets: armed (power-on, cold journal): test 1 (watchdog) at 60 s of the next boot that is not a power-on')
b2, r = tr_boot(b1.journal(), 1)  # one deliberate RST: test 1, the watchdog
log = b2.log()
assert r == HALT['wdt'] and line_of(log, b'test resets: ') == b'test resets: test 1 at 60 s', (r, log[-2000:])
assert lines_of(log, b'] test 1: watchdog test, feeding stopped, reset expected within 4 s') and 64000 <= b2.wdt(10) <= 69000
b3, r = tr_boot(b2.journal(), 1)  # the watchdog reset reads as a pin reset: test 2
log = b3.log()
assert r == HALT['sysreset'] and re.fullmatch(rb'journal: valid boot=3 prev_cause=wdt-test prev_up=6\d',
                                               line_of(log, b'journal: ')), log
assert line_of(log, b'test resets: ') == b'test resets: test 2 at 60 s' and lines_of(log, b'] test 2: system reset, cause test')
b4, r = tr_boot(b3.journal(), 6)
log = b4.log()
assert r == HALT['none'] and re.fullmatch(rb'journal: valid boot=4 prev_cause=test prev_up=6\d', line_of(log, b'journal: '))
assert line_of(log, b'test resets: ') == b'test resets: done (2 test resets since the power-on)'
b5, r = tr_boot(b4.journal(), 1)  # a later RST: nothing more
assert r == HALT['none'] and line_of(b5.log(), b'test resets: ') == b'test resets: done (2 test resets since the power-on)'
# Random sequences: any reset source, SRAM kept or garbage. At most 2 test resets per arming; an
# arming boot and a power-on never reset.
rnd = random.Random(17)
seqs = resets = armings = 0
for _ in range(300):
    prev, since_arm = None, None
    for _ in range(8):
        src = rnd.choice((0, 1, 6))
        kept = prev is not None and rnd.random() < 0.7
        b, r = tr_boot(prev if kept else bytes(rnd.getrandbits(8) for _ in range(JNL_SIZE)), src)
        assert r in (HALT['none'], HALT['wdt'], HALT['sysreset']), r
        if b.app_stat(13) == JNL['cold']:  # a power-on with a cold journal: the arming boot
            assert r == HALT['none'] and src == 0 and jnl_header(b.journal())['test_state'] == 1
            since_arm, armings = 0, armings + 1
        if src == 0:
            assert r == HALT['none']
        if r != HALT['none']:
            assert since_arm is not None
            since_arm += 1
            resets += 1
            assert since_arm <= 2
        prev = b.journal()
    seqs += 1
assert armings > 100 and resets > 50, (armings, resets)
# A debugger session (JTAG power domain on) or a trial image: skipped and disarmed.
b, r = tr_boot(b1.journal(), 1, jtag=1)
assert r == HALT['none'] and line_of(b.log(), b'test resets: ') == (
    b'test resets: skipped and disarmed (JTAG power domain on: debugger session since power-on)')
assert jnl_header(b.journal())['test_state'] == 0
b, r = tr_boot(b1.journal(), 1, image=trial_a)
assert r == HALT['none'] and line_of(b.log(), b'test resets: ') == b'test resets: skipped and disarmed (trial image)'
b, r = tr_boot(b1.journal(), 1, until_ms=30000)  # a debugger connects after the start
b.set_jtag_pd(1)
assert b.run_to(70000) == HALT['none'] and jnl_header(b.journal())['test_state'] == 0
assert len(lines_of(b.log(), b'test resets: skipped and disarmed (JTAG power domain on')) == 1
b, r = tr_boot(garbage, 6)
assert r == HALT['none'] and line_of(b.log(), b'test resets: ') == (
    b'test resets: disarmed (journal lost on reset source 6) until the next power-on')
b, r = tr_boot(b4.journal(), 0)
assert r == HALT['none'] and line_of(b.log(), b'test resets: ') == b'test resets: disarmed (power-on with a valid journal)'
print('PASS: test resets: power-on arms, RST -> watchdog test at 60 s -> system reset test -> done (4 boots, no 5th '
      'reset); %d random 8-boot sequences: at most 2 test resets per arming (%d armings, %d resets), arming and '
      'power-on boots never reset; skipped and disarmed with the JTAG domain on (also when it comes on later) or a '
      'trial image; disarmed by a lost journal or a power-on with a valid one.' % (seqs, armings, resets))

# -- D1: ClockP drop (BOARD_TEST_CLOCKP_DROP): one CH0 event dropped at 300 s, rescued --
DROPPED = rb'\] clockp drop \(test\): CH0 event of this sleep dropped, tick in \d+ ms\r\n'


def drop_line(log):
    return line_of(log, b'clockp drop: ')


h = boot_host('probe_host_drop', guard=0, jtag=0)  # power-on, cold journal: armed for this boot
assert drop_line(h.log()) == b'clockp drop: armed (power-on, cold journal): one ClockP event dropped at 300 s of this boot'
assert h.run_to(330000) == HALT['none']
j_drop = h.journal()
recs = pm_records(j_drop)
drop = [r for r in recs if r['kind'] == PM_KIND['drop']]
resc = [r for r in recs if r['kind'] == PM_KIND['rescue']]
assert len(drop) == 1 and drop[0]['rtc'] >= 300 * SEC and len(resc) == 1 and resc[0]['seq'] > drop[0]['seq'], (drop, resc)
assert resc[0]['evf'] & 4 and not resc[0]['evf'] & 1 and jnl_header(j_drop)['test_state'] == 3, (resc, jnl_header(j_drop))
late = (resc[0]['rtc'] - drop[0]['a']) & 0xFFFFFFFF  # the guard's call after the real tick
assert 0 < late <= int(1.04 * SEC) and h.app_stat(9) == 1, (late, h.app_stat(9))
assert h.run_to(420000) == HALT['none'] and h.app_stat(9) == 1 and h.wdt(8) == 0
log = h.log()
assert re.search(DROPPED, log), log[-2000:]
assert len(lines_of(log, b'] clockp rescue: overdue ')) == 1
g = boot_host('probe_host_drop', noinit=j_drop, src=1)  # a later RST: printed, not repeated
log += g.log()
assert rescue_line_ok(log, resc[0]), log[-3000:]
assert re.search(rb'\] pm %d drop t=%s tick=%s cmp=%s\r\n' % (drop[0]['seq'], t16(drop[0]['rtc']), t16(drop[0]['a']),
                                                              t16(drop[0]['b'])), log), log[-3000:]
assert drop_line(g.log()).startswith(b'clockp drop: done ')
# The guard fails (no channel 2 in this model run): the chunk never ends, the watchdog resets 4 s
# later. The journal said "done" before the drop: the next boots never drop again.
h = boot_host('probe_host_drop', jtag=0)
assert h.run_to(330000) == HALT['wdt'] and 300000 < h.wdt(10) <= h.wdt(9) + 4100, (h.wdt(9), h.wdt(10))
j_fail = h.journal()
assert jnl_header(j_fail)['test_state'] == 3 and [r['kind'] for r in pm_records(j_fail)][-1] == PM_KIND['drop']
g = boot_host('probe_host_drop', noinit=j_fail, src=1)  # the watchdog reset reads as a pin reset
log = g.log()
assert drop_line(log) == (b'clockp drop: done (dropped since the power-on), not repeated before a power-on with a '
                          b'cold journal'), log
assert line_of(log, b'journal: ').endswith(b' (unplanned)') and re.search(rb'\] pm \d+ drop t=30\d\.', log)
assert g.run_to(330000) == HALT['none'] and not re.search(DROPPED, g.log()) and g.wdt(8) == 0
g2 = boot_host('probe_host_drop', noinit=g.journal(), src=1)
assert drop_line(g2.log()).startswith(b'clockp drop: done ')
# Disarmed: a power-on that kept a valid journal, a lost journal, the JTAG power domain on (at the
# start, or a debugger connected before the drop).
g = boot_host('probe_host_drop', noinit=j_fail, src=0, jtag=0)
assert drop_line(g.log()) == b'clockp drop: disarmed (power-on with a valid journal)'
assert g.run_to(310000) == HALT['none'] and not re.search(DROPPED, g.log())
g = boot_host('probe_host_drop', noinit=garbage, src=1, jtag=0)
assert drop_line(g.log()) == b'clockp drop: disarmed (journal lost on reset source 1) until the next power-on'
g = boot_host('probe_host_drop', jtag=1)
assert drop_line(g.log()) == (b'clockp drop: skipped and disarmed (JTAG power domain on: debugger session since '
                              b'power-on)') and jnl_header(g.journal())['test_state'] == 0
g = boot_host('probe_host_drop', guard=0, jtag=0)
assert g.run_to(200000) == HALT['none']
g.set_jtag_pd(1)
assert g.run_to(310000) == HALT['none'] and not re.search(DROPPED, g.log()) and g.app_stat(9) == 0
assert len(lines_of(g.log(), b'] clockp drop: skipped and disarmed (JTAG power domain on')) == 1
assert jnl_header(g.journal())['test_state'] == 0
print('PASS: ClockP drop test: armed only by a power-on with a cold journal; the compare of a sleep chunk moved behind '
      'the counter at 300 s, rescued %.0f ms after the real tick (at most 1.04 s), once, no reset by 420 s, the drop '
      'and the rescue printed at the next boot; if the guard fails, one watchdog reset and no second drop (journal '
      '"done" first); disarmed by a power-on with a valid journal, a lost journal or the JTAG domain on (also when it '
      'comes on before the drop).' % (late * 1000 / SEC))

# ---- 10. Power modes 0/1, the uncapped window, deferred and never-confirm trials, the boot HELLO phase ----
HOST_V12 = (('probe_host_m0', ['BOARD_POWER_MODE=0', NO_HELLO]),
            ('probe_host_m1', ['BOARD_POWER_MODE=1', NO_HELLO]),
            ('probe_host_m0_nowin', ['BOARD_POWER_MODE=0', 'BOARD_BOOT_AWAKE_MS=0', NO_HELLO]),
            ('probe_host_m1_nowin', ['BOARD_POWER_MODE=1', 'BOARD_BOOT_AWAKE_MS=0', NO_HELLO]),
            ('probe_host_longwin', ['BOARD_BOOT_AWAKE_MS=2400000u', NO_HELLO]),
            ('probe_host_t300', ['BOARD_TRIAL_CONFIRM_S=300', NO_HELLO]),
            ('probe_host_never', ['BOARD_TRIAL_CONFIRM_S=NEVER', 'BOARD_TRIAL_EXPIRE_S=600', NO_HELLO]),
            ('probe_host_never60', ['BOARD_TRIAL_CONFIRM_S=NEVER', 'BOARD_TRIAL_EXPIRE_S=60', NO_HELLO]),
            ('probe_host_never60_m0', ['BOARD_TRIAL_CONFIRM_S=NEVER', 'BOARD_TRIAL_EXPIRE_S=60', 'BOARD_POWER_MODE=0',
                                       NO_HELLO]),
            ('probe_host_hello', []),  # the real default options: boot HELLO phase 130 s
            # The plan's bench option sets with the phase: P10 / KG-S0 (mode 0), S1 (mode 1), S9 (120 s: the phase
            # ends with the window).
            ('probe_host_m0_hello', ['BOARD_POWER_MODE=0']),
            ('probe_host_m1_hello', ['BOARD_POWER_MODE=1']),
            ('probe_host_hello120', ['BOARD_BOOT_HELLO_S=120']))
HOST_MODULES.update({name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_V12})

# -- D2: the options record per build --
for module, want in (('probe_host', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_sim', b'window=120000 mode=2 sim=1 dcdc=0/0 trial=0 hello=130 test_resets=0 clockp_drop=0 '
                                        b'jtag_pd_off=1'),
                     ('probe_host_dbg', b'window=120000 mode=2 sim=0 dcdc=1/0 trial=0 test_resets=0 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_tr', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=0 test_resets=1 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_drop', b'window=2147483 mode=2 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=1 jtag_pd_off=1'),
                     ('probe_host_m0', b'window=120000 mode=0 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_m1', b'window=120000 mode=1 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_m1_nowin', b'window=0 mode=1 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_longwin', b'window=2400000 mode=2 sim=0 dcdc=0/0 trial=0 test_resets=0 clockp_drop=0 '
                                            b'jtag_pd_off=1'),
                     ('probe_host_t300', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=300 test_resets=0 clockp_drop=0 '
                                         b'jtag_pd_off=1'),
                     ('probe_host_never', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=never/600 test_resets=0 clockp_drop=0 '
                                          b'jtag_pd_off=1'),
                     ('probe_host_never60_m0', b'window=120000 mode=0 sim=0 dcdc=0/0 trial=never/60 test_resets=0 '
                                               b'clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_hello', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=0 hello=130 test_resets=0 clockp_drop=0 '
                                          b'jtag_pd_off=1'),
                     ('probe_host_m0_hello', b'window=120000 mode=0 sim=0 dcdc=0/0 trial=0 hello=130 test_resets=0 '
                                             b'clockp_drop=0 jtag_pd_off=1'),
                     ('probe_host_hello120', b'window=120000 mode=2 sim=0 dcdc=0/0 trial=0 hello=120 test_resets=0 '
                                             b'clockp_drop=0 jtag_pd_off=1')):
    assert line_of(boot_host(module).log(), b'opts: ') == b'opts: ' + want + b' guard_ms=1037', module
assert [Host(m).board_setting(i) for m in ('probe_host_hello', 'probe_host_never', 'probe_host_t300', 'probe_host_m1')
        for i in (14, 15, 16, 17)] == [2, 130, 0, 0, 2, 0, 1, 600, 2, 0, 0, 300, 1, 0, 0, 0]
print('PASS: options record: window, power mode, simulator, DC/DC, trial (0, T, never/E), boot HELLO phase (only when on), '
      'test variants, JTAG domain off and guard period per build; the board settings agree.')


def ack_loop(h, until_us, closures=(), every=None):
    """Steps to until_us with an ACK queued whenever none is queued (the station answers every reply
    window); every(h) runs after each step."""
    ack = pl.ack(PROBE_ID)
    for t, d in closures:
        h.contact_at(t, 1)
        h.contact_at(t + d, 0)
    while h.time_us() < until_us:
        if not h.stat(22):
            h.ex['memory'].write(h.store, ack, h.frame_buf())
            h.queue_frame(len(ack))
        h.app_step()
        if every:
            every(h)


def wake_up(h):
    """A WAKE in the next sniff window, stepped until the probe is active."""
    h.queue_wake(0)
    while h.mode() == 0:
        h.app_step()


def sleep_recs(recs):
    return [r for r in recs if r['kind'] == PM_KIND['sleep'] and r['evf'] & 0x80]


# -- F1, power mode 0: both constraints held for good (the window never closes), WFI only, chunked and fed --
h = boot_host('probe_host_m0')
log = h.log()
assert line_of(log, b'debug window: ') == b'debug window: no standby, window held (mode 0), a debugger can connect without RST'
assert held_by(h) == (1, 1) and h.awake_state(6) and h.awake_state(7) and h.awake_state(1)
seen = []
recs, _ = run_collect(h, 45 * 60 * 1000, (PM_KIND['sleep'],), step_ms=60000,
                      until=lambda g: seen.append(held_by(g)) and False)
log = h.log()
assert set(seen) == {(1, 1)} and len(seen) == 45 and h.stat(0) == HALT['none'], set(seen)
assert h.stat(19) == 0 and h.app_stat(0) == 0 and h.app_stat(1) == 0 and h.app_stat(2) > 2600  # no standby, no TI idle: WFI
assert h.wdt(8) == 0 and h.wdt(12) <= 1100, (h.wdt(8), h.wdt(12))
assert h.stat(39) == 1 and h.cons_log_n() == 2  # the JTAG domain never switched off; no constraint change after the start
assert not lines_of(log, b'debug window closed') and line_of(log, b'opts: ').startswith(b'opts: window=120000 mode=0 ')
snaps = stats_snapshots(log)
assert len(snaps) >= 44 and all((x['stby'], x['idle'], x['jtag_pd']) == ('0', '0', '1') for _, x, _ in snaps), snaps[-1]
sniff = [r for r in sleep_recs(recs) if r['a'] >= 59000000]
assert len(sniff) >= 40 and all(59 <= r['c'] >> 8 <= 62 for r in sniff), [r['c'] >> 8 for r in sniff]  # 1 s chunks
late = [r for r in sleep_recs(recs) if r['rtc'] > 125 * SEC]
early = [r for r in sleep_recs(recs) if r['rtc'] < 115 * SEC]
assert late and all(r['pwr'] & 0xD0 == 0xC0 for r in late) and all(r['pwr'] & 0xD0 == 0x10 for r in early), (late[0], early)
h.set_standby_blocked(1)  # nothing changes: standby is never used
assert h.run_to(50 * 60 * 1000) == HALT['none'] and h.wdt(8) == 0 and h.wdt(12) <= 1100
# An AWAKE (after a WAKE from sniff) leaves the constraints alone: no change, no window line at its end.
h = boot_host('probe_host_m0')
assert h.run_to(200000) == HALT['none']
wake_up(h)
deliver(h, 1, pl.D_AWAKE, bytes([3]))
assert h.awake_state(0) and h.awake_state(1) and held_by(h) == (1, 1)
assert h.run_to(h.time_us() // 1000 + 40000) == HALT['none'] and not h.awake_state(0) and not h.awake_state(1)
assert held_by(h) == (1, 1) and h.cons_log_n() == 2 and not lines_of(h.log(), b'debug window closed')
assert lines_of(h.log(), b'] stay-awake: ') and h.wdt(12) <= 1100
# Without a window (BOARD_BOOT_AWAKE_MS=0): held from the start.
h = boot_host('probe_host_m0_nowin')
assert line_of(h.log(), b'debug window: ') == b'debug window: no standby, window held (mode 0), a debugger can connect without RST'
assert held_by(h) == (1, 1) and not h.awake_state(1) and h.run_to(200000) == HALT['none'] and held_by(h) == (1, 1)
assert h.stat(19) == 0 and h.app_stat(1) == 0 and h.wdt(12) <= 1100 and h.wdt(8) == 0
print('PASS: power mode 0: both constraints held for 50 min (window line "window held (mode 0)", never "debug window '
      'closed", no constraint change after the start, the JTAG domain left on), no standby and no TI idle (WFI only, '
      'stats stby=0 idle=0), sniff sleeps in 59..62 chunks of 1 s, the longest watchdog-counted time without a feed '
      '%d ms, no reset, also with standby blocked; ring pwr 0x40|0x80 after the window; an AWAKE changes nothing; the '
      'same without a window.' % h.wdt(12))

# -- F1, power mode 1: DISALLOW_STANDBY for good, DISALLOW_IDLE released after the window: TI idle, chunked and fed --
h = boot_host('probe_host_m1')
assert line_of(h.log(), b'debug window: ') == (b'debug window: no standby for 120 s, a debugger can connect without RST; '
                                                b'then idle only, never standby (mode 1)')
assert h.run_to(60000) == HALT['none'] and h.time_us() < 119e6 and held_by(h) == (1, 1) and h.app_stat(1) == 0
assert h.run_to(600000) == HALT['none'] and held_by(h) == (1, 0) and (h.awake_state(6), h.awake_state(7)) == (1, 0)
cons = [[h.cons_log(i, k) for k in range(3)] for i in range(min(h.cons_log_n(), 256))]
assert cons[:2] == [[cons[0][0], 2, 1], [cons[0][0], 3, 1]] and cons[0][0] < 100, cons[:3]
assert cons[2][1:] == [3, 0] and 120000 <= cons[2][0] <= 121100, cons[2]  # IDLE released at the window end
assert not [c for c in cons if c[1] == 2 and c[2] == 0]  # STANDBY never released
assert h.app_stat(1) > 0 and h.stat(19) == 0 and h.app_stat(0) == 0 and h.wdt(12) <= 1100 and h.wdt(8) == 0
assert h.stat(39) == 1  # the JTAG domain left as it is: standby never comes
closed = lines_of(h.log(), b'debug window closed')
assert len(closed) == 1 and closed[0].endswith(b'] debug window closed: idle allowed, standby stays off (mode 1), JTAG power '
                                               b'domain on') and 120.0 <= float(closed[0][1:closed[0].index(b']')]) <= 121.1
snaps = stats_snapshots(h.log())
assert all(x['stby'] == '0' for _, x, _ in snaps) and int(snaps[-1][1]['idle']) > 0 and snaps[0][1]['idle'] == '0'
# An AWAKE after the window takes DISALLOW_IDLE again and gives it back at its end (a second mode 1 line).
wake_up(h)
t0, _ = deliver(h, 1, pl.D_AWAKE, bytes([3]))
h.app_step()
assert held_by(h) == (1, 1)
assert h.run_to(t0 // 1000 + 35000) == HALT['none'] and held_by(h) == (1, 0) and h.wdt(8) == 0
assert len(lines_of(h.log(), b'debug window closed: idle allowed, standby stays off (mode 1)')) == 2
h = boot_host('probe_host_m1_nowin')
assert line_of(h.log(), b'debug window: ') == b'debug window: none; idle only, never standby (mode 1)'
assert held_by(h) == (1, 0) and h.run_to(200000) == HALT['none'] and held_by(h) == (1, 0)
assert h.stat(19) == 0 and h.app_stat(1) > 0 and h.wdt(12) <= 1100 and not lines_of(h.log(), b'debug window closed')
print('PASS: power mode 1: both held in the window, then DISALLOW_IDLE released at 120.0 s (constraint log) and '
      'DISALLOW_STANDBY never: TI idle after the window, no standby, fed in 1 s chunks (longest unfed %d ms), the JTAG '
      'domain left on, one "idle allowed, standby stays off (mode 1)" line; an AWAKE takes idle back and releases it '
      'with a second line; without a window idle only from the start.' % h.wdt(12))

# -- F1, the uncapped window (2400 s, past the old 2147.5 s cap of the signed 32-bit microsecond difference) --
h = boot_host('probe_host_longwin')
assert h.run_to(2200000) == HALT['none'] and held_by(h) == (1, 1) and h.awake_state(2) and h.stat(19) == 0
n2200 = h.app_stat(2)  # WFI calls by 2200 s
assert h.wdt(8) == 0 and h.wdt(12) <= 1100 and n2200 <= 2200 * 11 // 10 + 200, n2200  # no chunk storm
assert h.time_us() < 2399e6 and h.cons_log_n() == 2  # (a run stops after a whole sniff sleep)
assert h.run_to(2600000) == HALT['none'] and held_by(h) == (0, 0) and not h.awake_state(2) and h.stat(19) > 150000
closed = lines_of(h.log(), b'debug window closed')
assert len(closed) == 1 and 2400.0 <= float(closed[0][1:closed[0].index(b']')]) <= 2401.0, closed
assert line_of(h.log(), b'debug window: ') == b'debug window: no standby for 2400 s, a debugger can connect without RST'
cons = [[h.cons_log(i, k) for k in range(3)] for i in range(min(h.cons_log_n(), 256))]
assert [c[1:] for c in cons[2:4]] == [[3, 0], [2, 0]] and all(2400000 <= c[0] <= 2401000 for c in cons[2:4]), cons[:5]
print('PASS: uncapped debug window (2400 s): both constraints still held at 2200 s (past the old 2147.5 s cap), no reset, '
      '%d WFI calls by 2200 s (1 s chunks, no storm), released at 2400 s with one "debug window closed" line, then '
      'standby.' % n2200)

# -- F5: deferred (T = 300 s) and never-confirm (E = 600 s) trials on the platform --
CONFIRMED = mk.SLOT_BASE[0] + mk.OFF['confirmed']
h = boot_host('probe_host_t300', image=trial_a)
log = h.log()
assert line_of(log, b'trial: expire') == b'trial: expire at 420 s unless confirmed (from 300 s, at a station reply)'
assert line_of(log, b'trial: JTAG') == (b'trial: JTAG power domain on (debugger session since the last pin reset): the planned '
                                        b'reboot stops in the boot ROM until a pin reset')
ack_loop(h, 299900000)
assert u32(h.flash(CONFIRMED, 4), 0) == 0xFFFFFFFF and h.awake_state(9) and h.awake_state(5)
ack_loop(h, 300600000)
assert u32(h.flash(CONFIRMED, 4), 0) == 0 and not h.awake_state(9)
ack_loop(h, 500000000)
log = h.log()
assert h.stat(0) == HALT['none'] and h.stat(1) == 0 and re.fullmatch(rb'\[300\.[0-5]\d\d\] trial: confirmed at 300 s',
                                                                     lines_of(log, b'trial: confirmed')[0]), log[-1500:]
h = boot_host('probe_host_t300', image=trial_a, jtag=0)  # no station: the expiry at T + 120 s from sniff
assert not lines_of(h.log(), b'trial: JTAG') and h.run_to(500000) == HALT['sysreset']
hd = jnl_header(h.journal())
assert (hd['cause'], hd['detail'], hd['up_s']) == (CAUSE['trial'], 3, 420) and h.time_us() // 1000000 == 420, hd
assert line_of(h.log(), b'trial: expired') == b'trial: expired at 420 s, not confirmed'
h = boot_host('probe_host_never', image=trial_a)  # linked the whole time: never confirmed, the planned end at E
assert line_of(h.log(), b'trial: expire') == b'trial: expire at 600 s (never confirmed)'
assert expect_reset(h, ack_loop, h, 700000000) == HALT['sysreset'] and h.time_us() // 1000000 == 600
hd = jnl_header(h.journal())
assert (hd['cause'], hd['detail'], hd['up_s']) == (CAUSE['trial_end'], 4, 600) and u32(h.flash(CONFIRMED, 4), 0) == 0xFFFFFFFF
assert line_of(h.log(), b'trial: end') == b'trial: end at 600 s, never confirmed' and h.stat(5) == 0
g = boot_host('probe_host_never', noinit=h.journal(), src=6, image=trial_a)
assert line_of(g.log(), b'journal: ') == b'journal: valid boot=2 prev_cause=trial-end prev_up=600'
assert re.search(rb'\] pm \d+ reset t=600\.\d{3} cause=trial-end detail=4 up=600\r\n', g.log())
h = boot_host('probe_host_never', image=trial_a)  # the contact closed from 590 s: the reset cuts it 60 s after E
h.contact_at(590000000, 1)
assert expect_reset(h, ack_loop, h, 700000000) == HALT['sysreset'] and 660 <= h.time_us() / 1e6 <= 660.2, h.time_us()
hd = jnl_header(h.journal())
assert (hd['cause'], hd['detail'], hd['up_s']) == (CAUSE['trial_cut'], 5, 660), hd
assert line_of(h.log(), b'trial: expired') == b'trial: expired at 600 s, a closure cut after 60 s (now 660 s)'
g = boot_host('probe_host_never', noinit=h.journal(), src=6, image=trial_a)
assert line_of(g.log(), b'journal: ') == b'journal: valid boot=2 prev_cause=trial-cut prev_up=660'
for module in ('probe_host_t300', 'probe_host_never'):  # a confirmed image: no trial lines, no reset
    h = boot_host(module)
    ack_loop(h, 700000000)
    assert h.stat(0) == HALT['none'] and h.stat(1) == 0 and not lines_of(h.log(), b'trial:'), module
print('PASS: deferred trial on the platform (T = 300 s): boot lines "expire at 420 s unless confirmed" and the JTAG-domain '
      'warning, the confirmation written by the first ACK from 300 s ("trial: confirmed at 300 s"), no reset by 500 s; '
      'without a station a planned reset at 420 s (trial-expiry, up 420); never-confirm (E = 600 s): reset at 600 s while '
      'linked, nothing written (trial-end, detail 4, printed at the next boot), with a closure from 590 s cut at 660 s '
      '(trial-cut); a confirmed image of either build: no trial line, no reset.')

# -- F5 end to end: the bootloader's cap of 3 trial boots returns to the confirmed image --
vt_a, vt_b = mk.SLOT_BASE[0] + 0x100, mk.SLOT_BASE[1] + 0x100
for module, stuck in (('probe_host_never60', False), ('probe_host_never60_m0', True)):
    flash = bytearray(0x20000)
    flash[mk.SLOT_BASE[0]:mk.SLOT_BASE[0] + len(img[0])] = with_state(img[0], seq=2, pending=0)
    flash[mk.SLOT_BASE[1]:mk.SLOT_BASE[1] + len(img[1])] = with_state(img[1], seq=1, confirmed=0)
    jnl, src, ups, causes = None, 0, [], []
    for k in range(4):
        bl = Host(module, flash=[(0, flash)])
        assert bl.halts('boot_main') == HALT['handoff']
        flash = bytearray(bl.flash(0, 0x20000))
        if k == 3:
            assert bl.stat(13) == vt_b and u32(flash, mk.SLOT_BASE[0] + mk.OFF['rejected']) == 0, (module, hex(bl.stat(13)))
            break
        assert bl.stat(13) == vt_a and u32(flash, mk.SLOT_BASE[0] + mk.OFF['trial']) == 0xFFFFFFFF << (k + 1) & 0xFFFFFFFF
        a = Host(module, flash=[(0, flash)], noinit=jnl)
        a.set_reg(RESETCTL, src << 1)
        # The bench rule: armed only with jtag_pd=0 in the banner (a power cycle, or the pin reset the bench
        # tools end a debugger session with); in mode 0 nothing switches the domain off later.
        a.set_jtag_pd(0)
        a.app_init()
        assert b' jtag_pd=0' in line_of(a.log(), b'power: ') and not lines_of(a.log(), b'trial: JTAG'), module
        if stuck:  # linked, the contact closed from 5 s: the reset cuts the closure at E + 60 s
            a.contact_at(5000000, 1)
            assert expect_reset(a, ack_loop, a, 200000000) == HALT['sysreset']
        else:
            assert a.run_to(200000) == HALT['sysreset']
        jnl, src = a.journal(), 6
        flash = bytearray(a.flash(0, 0x20000))
        hd = jnl_header(jnl)
        ups.append(hd['up_s'])
        causes.append((hd['cause'], hd['prev_cause'], hd['boot']))
    want = CAUSE['trial_cut'] if stuck else CAUSE['trial_end']
    assert causes == [(want, 0, 1), (want, want, 2), (want, want, 3)], (module, causes)
    assert ups == ([120] * 3 if stuck else [60] * 3) and u32(flash, mk.SLOT_BASE[0] + mk.OFF['confirmed']) == 0xFFFFFFFF, ups
print('PASS: trial cap end to end (bootloader + application): a never-confirm image (E = 60 s) in slot A boots as a trial '
      '3 times (trial bits counted), each ending in a planned reset (trial-end at 60 s; power mode 0, linked, a contact '
      'stuck closed: trial-cut at 120 s), journal kept across them; the 4th boot rejects it and starts the confirmed '
      'image in slot B.')

# -- F6: the boot HELLO phase on the platform (the default build, 130 s) --
h = boot_host('probe_host_hello', jtag=0)
assert h.run_to(118000) == HALT['none'] and h.time_us() < 120e6 and h.stat(19) == 0 and h.awake_state(8)
stby, _ = run_collect(h, 260000, (PM_KIND['stby'],), step_ms=5000)
tx = [(h.tx_time(i), h.tx_type(i)) for i in range(h.stat(2))]
rx = [(h.rx_time(i), h.rx_window(i)) for i in range(h.stat(26))]
assert {k for _, k in tx} == {0x01}
t = [x for x, _ in tx]
fast, slow = t[:31], t[30:]
assert all(abs(b - a - 100000) <= 2 * RTC_TICK for a, b in zip(fast, fast[1:]))
gaps = [b - a for a, b in zip(slow, slow[1:])]
assert all(900000 - 2 * RTC_TICK <= g <= 1100000 + 2 * RTC_TICK for g in gaps[:-1]) and len(set(gaps)) > 20, gaps
assert abs(t[-1] - t[0] - 130000000) <= 2 * RTC_TICK + 100, t[-1] - t[0]  # the check-in at boot + 130 s
assert [w for _, w in rx] == [3000] * len(tx) + [12000] * 2 and abs(rx[-1][0] - rx[-2][0] - 60e6) <= 2 * RTC_TICK
assert rx[-2][0] - t[-1] > 59e6 and h.mode() == 0
log = h.log()
start, over = lines_of(log, b'boot hello: no station'), lines_of(log, b'boot hello: over')
assert len(start) == 1 and start[0].endswith(b'] boot hello: no station reply yet, a HELLO about every 1 s until 130 s')
assert 3.0 <= float(start[0][1:start[0].index(b']')]) <= 3.1 and len(over) == 1 and over[0].endswith(b' over at 130 s, check-in')
assert 130.0 <= float(over[0][1:over[0].index(b']')]) <= 130.1 and not h.awake_state(8)
in_phase = [r for r in stby if 120 * SEC < r['rtc'] < 130 * SEC and r['evf'] & 0x80]
# Standby between the HELLOs (the first starts at the window end, the last before the clamped check-in slot).
assert len(in_phase) >= 8 and all(0.8 * SEC < r['b'] - r['rtc'] < 1.1 * SEC for r in in_phase[1:-1]), in_phase
# ACKs from 60 s: linked within 1.1 s; then normal heartbeats.
h = boot_host('probe_host_hello')
assert h.run_to(60000) == HALT['none']
t_on = h.time_us()
ack_loop(h, t_on + 1100000)
assert h.awake_state(5) and not h.awake_state(8) and lines_of(h.log(), b'boot hello: linked')
ack_loop(h, t_on + 3000000)
hb = [h.tx_time(i) for i in range(h.stat(2)) if h.tx_type(i) == 0x02]
assert hb and all(abs(b - a - 100000) <= 2 * RTC_TICK for a, b in zip(hb, hb[1:]))
# A closure in the phase (asleep between HELLOs): the first TRIGGERED scheduled exactly, its age_us exact.
h = boot_host('probe_host_hello')
assert h.run_to(20000) == HALT['none']
n0 = h.stat(2)
te = h.time_us() + 345678
h.contact_at(te, 1)
h.contact_at(te + 30000, 0)
assert h.run_to(te // 1000 + 1000) == HALT['none']
tr = [(h.tx_time(i), h.tx_age(i)) for i in range(n0, h.stat(2)) if h.tx_type(i) == 0x03]
assert len(tr) == 5 and abs(tr[0][1] - (tr[0][0] - te)) <= 2 * RTC_TICK and tr[0][0] - te <= 2600 + 320 + 200, tr[0]
assert h.awake_state(8) and not h.awake_state(5)
# A station's SLEEP answering a HELLO of the phase (probe sleep pending at its power-up): one "ended by the station's
# SLEEP" line, sniff at once, no other boot hello end line.
h = boot_host('probe_host_hello')
assert h.run_to(60000) == HALT['none'] and h.awake_state(8)
f = pl.sleep(PROBE_ID)
h.ex['memory'].write(h.store, f, h.frame_buf())
h.queue_frame(len(f))
t_sl = h.time_us()
assert h.run_to(200000) == HALT['none'] and h.mode() == 0 and not h.awake_state(8) and not h.awake_state(5)
ended = lines_of(h.log(), b'boot hello: ended')
assert len(ended) == 1 and ended[0].endswith(b"] boot hello: ended by the station's SLEEP"), ended
assert t_sl / 1e6 <= float(ended[0][1:ended[0].index(b']')]) <= t_sl / 1e6 + 1.15, (t_sl, ended)  # at the next HELLO
assert lines_of(h.log(), b'] mode SNIFF')[0][1:].startswith(ended[0][1:ended[0].index(b']')])  # sniff at once
assert not lines_of(h.log(), b'boot hello: over') and not lines_of(h.log(), b'boot hello: linked')
assert h.stat(2) == len([i for i in range(h.stat(2)) if h.tx_time(i) <= t_sl + 1150000])  # nothing sent after it
print('PASS: boot HELLO phase on the platform (default build): 31 HELLOs 100 ms apart, then one every 0.9..1.1 s, the check-in '
      '130 s after the first, 3 ms windows, then sniff (60 s windows); "boot hello" lines at 3 s and 130 s; WFI in the '
      'window, standby between the HELLOs from 120 s; linked within 1.1 s of ACKs from 60 s; a closure in the phase: '
      'first TRIGGERED %d us after the edge with an exact age_us; a SLEEP in the phase: sniff, "ended by the station\'s '
      'SLEEP".' % (tr[0][0] - te))


def hello_phase_run(module, n_s):
    """A station-less boot of a build with the boot HELLO phase (n_s), run to n_s + 130 s with its sleep records
    collected and the constraints sampled every 2 s. Checks the HELLO timing (31 every 100 ms, then one every
    0.9..1.1 s, the check-in n_s after the first, 3 ms windows, then two 60 s sniff windows), the two "boot hello"
    lines, no reset; returns (host, closed sleep records, [(time_us, held_by)])."""
    h = boot_host(module, jtag=0)
    seen = []
    recs, _ = run_collect(h, (n_s + 130) * 1000, (PM_KIND['sleep'],), step_ms=2000,
                          until=lambda g: seen.append((g.time_us(), held_by(g))) and False)
    tx = [(h.tx_time(i), h.tx_type(i)) for i in range(h.stat(2))]
    rx = [(h.rx_time(i), h.rx_window(i)) for i in range(h.stat(26))]
    t = [x for x, _ in tx]
    assert {k for _, k in tx} == {0x01}, module
    assert all(abs(b - a - 100000) <= 2 * RTC_TICK for a, b in zip(t[:31], t[1:31])), module
    gaps = [b - a for a, b in zip(t[30:], t[31:])]
    assert all(900000 - 2 * RTC_TICK <= g <= 1100000 + 2 * RTC_TICK for g in gaps[:-1]) and len(set(gaps)) > 20, (module, gaps)
    assert abs(t[-1] - t[0] - n_s * 1000000) <= 2 * RTC_TICK + 100, (module, t[-1] - t[0])
    assert [w for _, w in rx] == [3000] * len(tx) + [12000] * 2 and rx[-2][0] - t[-1] > 59e6 and h.mode() == 0, module
    log = h.log()
    start, over = lines_of(log, b'boot hello: no station'), lines_of(log, b'boot hello: over')
    assert len(start) == 1 and 3.0 <= float(start[0][1:start[0].index(b']')]) <= 3.1, (module, start)
    assert len(over) == 1 and over[0].endswith(b' over at %d s, check-in' % n_s), (module, over)
    assert n_s <= float(over[0][1:over[0].index(b']')]) <= n_s + 0.1 and not h.awake_state(8), (module, over)
    assert h.stat(0) == HALT['none'] and h.wdt(8) == 0 and h.stat(1) == 0, module
    return h, sleep_recs(recs), seen


def phase_chunks(sl, t0_s, t1_s):
    """(planned us, chunks) of the sleeps between the HELLOs of the phase from t0_s to t1_s (the RX windows and
    the turnarounds are shorter)."""
    return [(r['a'], r['c'] >> 8) for r in sl if t0_s * SEC < r['rtc'] < t1_s * SEC and r['a'] >= 500000]


def bad_chunks(ch):
    """The phase sleeps that break the rule: every one split into chunks of at most 1 s (one longer than 1 s: at
    least 2), no chunk storm (a timer that ends a tick early adds a short chunk for the rest, as in version 11)."""
    return [(a, c) for a, c in ch if not (2 if a > 1010000 else 1) <= c <= 8]


# -- F6 with power mode 0 (P10 / KG-S0): the phase in WFI only, every sleep chunked to 1 s and fed, also after the window --
h, sl, seen = hello_phase_run('probe_host_m0_hello', 130)
assert {v for _, v in seen} == {(1, 1)} and h.cons_log_n() == 2, set(seen)
assert h.stat(19) == 0 and h.app_stat(0) == 0 and h.app_stat(1) == 0 and h.wdt(12) <= 1010, (h.stat(19), h.app_stat(1), h.wdt(12))
ch = phase_chunks(sl, 4, 129)
assert len(ch) >= 100 and not bad_chunks(ch), (len(ch), bad_chunks(ch))
assert [1 for a, c in ch if a > 1010000] and [1 for a, c in phase_chunks(sl, 121, 129) if a > 1010000], ch
late, early = [r for r in sl if r['rtc'] > 121 * SEC], [r for r in sl if r['rtc'] < 119 * SEC]
assert late and all(r['pwr'] & 0xD0 == 0xC0 for r in late) and all(r['pwr'] & 0xD0 == 0x10 for r in early)
assert not lines_of(h.log(), b'debug window closed')
m0_unfed = h.wdt(12)
# -- F6 with power mode 1 (S1): WFI in the window, TI idle after it, chunked and fed --
h, sl, seen = hello_phase_run('probe_host_m1_hello', 130)
assert {v for t, v in seen if t < 119e6} == {(1, 1)} and {v for t, v in seen if t > 122e6} == {(1, 0)}, seen
assert h.stat(19) == 0 and h.app_stat(0) == 0 and h.app_stat(1) > 0 and h.wdt(12) <= 1010, (h.stat(19), h.app_stat(1), h.wdt(12))
ch = phase_chunks(sl, 121, 129)
assert len(ch) >= 6 and not bad_chunks(ch), (len(ch), bad_chunks(ch))
late = [r for r in sl if r['rtc'] > 121 * SEC]
assert late and all(r['pwr'] & 0xD0 == 0x40 for r in late)
closed = lines_of(h.log(), b'debug window closed')
assert len(closed) == 1 and b'(mode 1)' in closed[0] and 120.0 <= float(closed[0][1:closed[0].index(b']')]) <= 121.1, closed
# -- F6 with 120 s (S9): the phase ends with the window; then standby and sniff --
h, sl, seen = hello_phase_run('probe_host_hello120', 120)
assert {v for t, v in seen if t > 122e6} == {(0, 0)} and h.stat(19) > 100000 and h.wdt(12) <= 1010, (h.stat(19), h.wdt(12))
closed = lines_of(h.log(), b'debug window closed')
assert len(closed) == 1 and 120.0 <= float(closed[0][1:closed[0].index(b']')]) <= 120.1, closed
ch = phase_chunks(sl, 4, 119)
assert len(ch) >= 100 and not bad_chunks(ch), (len(ch), bad_chunks(ch))
print('PASS: boot HELLO phase with the bench option sets: power mode 0 (P10: both constraints held throughout, WFI only, '
      'every phase sleep in 1 s chunks also after the window, longest unfed %d ms, ring pwr 0x40|0x80 after it, no '
      '"debug window closed"), power mode 1 (S1: idle allowed from 120 s, standby never, the phase sleeps chunked and fed '
      'in TI idle) and 120 s (S9: the check-in with the window end, then standby); the same HELLO timing, lines and sniff '
      'in each.' % m0_unfed)


# ---- 11. F8: the DC/DC converter switched on the fly (BOARD_DCDC_RUNTIME) --------------------------------------
# The controller of app/main.c on the host model: the boot gate (default deny, the failure record, the reflash
# rule), the enable conditions, every revert trigger, the dry run (PWRCTL never changes), the bench variant
# BOARD_TEST_RESET_REASON, the log lines, the stats line and the ring records, the power modes, the field build,
# the RUNTIME=0 builds passing the journal words on, and the bootloader's trial cap end to end. The model watches
# PWRCTL (every change: at an AON sync or not, while a radio command ran or not) and injects DC/DC faults (no
# inductor: a VDDR loss reset; a converter that does not switch off, or on) and radio faults.
HOST_DC = (('probe_host_dc1', ['BOARD_DCDC_RUNTIME=1', 'BOARD_POWER_MODE=0', 'BOARD_BOOT_HELLO_S=130']),  # D0a
           ('probe_host_dc1_tr', ['BOARD_DCDC_RUNTIME=1', 'BOARD_POWER_MODE=0', 'BOARD_BOOT_HELLO_S=130',
                                  'BOARD_TEST_RESET_REASON=1']),  # D0a, the reset reason variant
           ('probe_host_dc1_m2', ['BOARD_DCDC_RUNTIME=1', 'BOARD_POWER_MODE=2', 'BOARD_BOOT_HELLO_S=120']),  # D0b
           ('probe_host_dc2', ['BOARD_DCDC_RUNTIME=2', 'BOARD_POWER_MODE=0', NO_HELLO]),  # D1b/c
           ('probe_host_dc2_l10n', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_LEASE_S=10', 'BOARD_TRIAL_CONFIRM_S=NEVER',
                                    'BOARD_TRIAL_EXPIRE_S=600', 'BOARD_POWER_MODE=0', NO_HELLO]),  # D1a
           ('probe_host_dc2_never', ['BOARD_DCDC_RUNTIME=2', 'BOARD_TRIAL_CONFIRM_S=NEVER', 'BOARD_TRIAL_EXPIRE_S=600',
                                     'BOARD_POWER_MODE=0', NO_HELLO]),
           ('probe_host_dc2_m1', ['BOARD_DCDC_RUNTIME=2', 'BOARD_POWER_MODE=1', NO_HELLO]),  # D2
           ('probe_host_dc2_m2', ['BOARD_DCDC_RUNTIME=2', 'BOARD_POWER_MODE=2', 'BOARD_BOOT_HELLO_S=120']),  # D3
           ('probe_host_dc2_keep', ['BOARD_DCDC_RUNTIME=2', 'BOARD_POWER_MODE=2', 'BOARD_BOOT_HELLO_S=120',
                                    'BOARD_DCDC_KEEP_IN_SNIFF=1']),  # D4
           ('probe_host_dc2_t300', ['BOARD_DCDC_RUNTIME=2', 'BOARD_TRIAL_CONFIRM_S=300', NO_HELLO]),
           ('probe_host_dc2_prod', ['BOARD_DCDC_RUNTIME=2', 'BOARD_BRINGUP=0', NO_HELLO]))
HOST_MODULES.update({name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_DC})
HALT['vddr_loss'] = 9
PM_KIND['dcdc'] = 8
CAUSE['dcdc_stuck'] = 10
DC_ATT = dict(none=0, open=1, closed=2, broken=3)  # journal dcdc0 bits 0-1
DC_OFF = dict(lease=1, link=2, sniff=3, vdds=4, rf=5, ota=6, flash=7, reboot=8, trial=9, readback=10, unexpected=11,
              lost=12, stuck=13)  # dcdc0 bits 4-7, ring "off" reason
DC_REF = dict(src=1, lost=2, open=3, pwrctl=4, vdds=5, rf=6, readback=7, unexpected=8, stuck=9)  # dcdc1 bits 0-3
DC_ST = dict(refused=1, armed=2, on=3, done=4)  # dcdc_state(0)
DC_EV = dict(on=1, off=2, refused=3, refused_rec=4, unexpected=5)  # ring record a & 0xFF
DC_REFUSED = b'): LDO until a power-on or a reflash'
DC_STATS_KEYS = STATS_KEYS + (b'stats pwr=',)
DC_NAMES = {0: b'power-on', 1: b'pin or watchdog', 2: b'VDDS loss', 3: b'VDD loss', 4: b'VDDR loss', 5: b'clock loss',
            6: b'system reset', 7: b'warm reset', 8: b'wake-up from shutdown'}
DC_GARBAGE = bytes(random.Random(11).getrandbits(8) for _ in range(JNL_SIZE))


def dc_att(w):
    """The journal's dcdc0, the attempt record."""
    return dict(att=w & 3, dry=w >> 2 & 1, why=w >> 4 & 15, boot=w >> 8 & 255, at_s=w >> 16)


def dc_rec(w):
    """The journal's dcdc1, the failure record."""
    return dict(ref=w & 15, src=w >> 4 & 15, boot=w >> 8 & 255, fp=w >> 16)


def dc_words(b):
    hd = jnl_header(b)
    return hd['dcdc0'], hd['dcdc1']


def dc_fp(h):
    """The image fingerprint of the flash in h (dcdc_fp() of main.c in Python; the host application runs as slot A)."""
    a = u32(h.flash(mk.SLOT_BASE[0] + 0x2C, 4), 0)
    return (a ^ a >> 16) & 0xFFFF


def dc_boot(module='probe_host_dc2', noinit=None, src=0, image=None, slot_b=None, regs=(), vdds=None, jtag=None,
            fault=None, flash=None):
    """boot_host() with an optional image in slot B (or the whole flash), and a DC/DC fault set before app_init."""
    h = Host(module, flash=[(0, flash)] if flash else
             [(mk.SLOT_BASE[0], image or factory_a)] + ([(mk.SLOT_BASE[1], slot_b)] if slot_b else []), noinit=noinit)
    h.set_reg(RESETCTL, src << 1)
    for addr, v in regs:
        h.set_reg(addr, v)
    if vdds is not None:
        h.set_vdds(*vdds)
    if jtag is not None:
        h.set_jtag_pd(jtag)
    if fault:
        h.set_dcdc_fault(*fault)
    h.app_init()
    return h


def relabeled(image, version):
    """image with another fw_version and its header CRC made valid again: another image in the same slot."""
    b = bytearray(image)
    struct.pack_into('<I', b, 0x08, version)
    struct.pack_into('<I', b, 0x2C, zlib.crc32(bytes(b[:0x2C])) & 0xFFFFFFFF)
    return bytes(b)


def this_boot(h, recs):
    """The ring records written in this boot (after the post-mortem's last record)."""
    return [r for r in recs if r['seq'] > h.app_stat(16)]


def pwr_changes(h):
    """The model's PWRCTL changes (the first 32)."""
    keys = ('t_ms', 'old', 'new', 'synced', 'busy', 'erases', 't_us')
    return [dict(zip(keys, (h.pwr_log(i, k) for k in range(7)))) for i in range(min(h.stat(41), 32))]


def dc_rises(h):
    return [c['t_us'] / 1e6 for c in pwr_changes(h) if not c['old'] & 4 and c['new'] & 4]


def dc_falls(h):
    return [c for c in pwr_changes(h) if c['old'] & 4 and not c['new'] & 4]


def dc_model_ok(h, wdt=True):
    """The model invariants of every run of the real controller: each PWRCTL change at an AON sync, none while a
    radio command ran, DCDC_EN never set; no watchdog reset (power modes 0/1: never more than 1.1 s unfed)."""
    assert h.stat(42) == 0 and h.stat(43) == 0 and h.stat(45) == 0, (h.stat(41), pwr_changes(h))
    assert h.wdt(8) == 0 and (not wdt or h.wdt(12) <= 1100), (h.wdt(8), h.wdt(12))


def stamp(l):
    return float(l[1:l.index(b']')])


def dc_line(log, key):
    """(time stamp, text) of the one line containing key."""
    m = lines_of(log, key)
    assert len(m) == 1, (key, m, log[-3000:])
    return stamp(m[0]), m[0][m[0].index(b'] ') + 2:]


def dc_texts(log, key):
    return [l[l.index(b'] ') + 2:] for l in lines_of(log, key)]


def dc_snapshots(log):
    """[(time, {name: value})] of the stats snapshots of a controller build: 18 lines, the last pwr=..."""
    groups = {}
    for l in lines_of(log, b'] stats '):
        groups.setdefault(l[1:l.index(b']')], []).append(l)
    out = []
    for t, ls in sorted(groups.items(), key=lambda kv: float(kv[0])):
        assert [l[l.index(b'] ') + 2:].split(b'=')[0] + b'=' for l in ls] == list(DC_STATS_KEYS), ls
        assert all(len(l) <= STATS_MAX for l in ls), ls
        out.append((float(t), {k.decode(): v.decode() for k, v in re.findall(rb'(\w+)=(\S+)', b' '.join(ls))}))
    return out


def dc_ring(h, kind='dcdc'):
    return [r for r in pm_records(h.journal()) if r['kind'] == PM_KIND[kind]]


def queue(h, f):
    h.ex['memory'].write(h.store, f, h.frame_buf())
    h.queue_frame(len(f))


def ota_offer(h):
    """An OTA offer of img[1] (slot B, version 43) in the next reply window; its body CRC is wrong, so a transfer
    that ran to its end would fail (no reboot)."""
    answer_once(h, pl.offer(PROBE_ID, 1, 43, len(img[1]), zlib.crc32(img[1][256:]) & 0xFFFFFFFF ^ 1))


def snap_at(sn, t0):
    """The stats snapshot taken within 2 s after t0 s."""
    m = [x for t, x in sn if t0 <= t < t0 + 2]
    assert len(m) == 1, (t0, [t for t, _ in sn])
    return m[0]


def ota_feed(h, until_us):
    """While the probe is in OTA mode, each of its windows gets the next 48 bytes of img[1], until until_us."""
    off = 0
    while h.time_us() < until_us and h.mode() == 4:
        if not h.stat(22):
            queue(h, pl.data(PROBE_ID, off, img[1][off:off + 48]))
            off += 48
        h.app_step()


def allowed_line(src, last=b'none'):
    return (b'dcdc: allowed (reset src %d ' % src + DC_NAMES[src] + b', journal valid, no open attempt, no failure '
            b'record; last attempt: ' + last + b')')


# -- DC-C2: the options record and the controller's boot lines --
for module, opts, cfg in (
        ('probe_host_dc1', b'window=120000 mode=0 sim=0 dcdc=0/1 trial=0 hello=130 test_resets=0',
         b'dcdc: runtime=1 dry run (sets no PWRCTL bit), enable at 180 s, lease none, keep_in_sniff=0, vdds_min=2400 mV'),
        ('probe_host_dc2', b'window=120000 mode=0 sim=0 dcdc=0/2 trial=0 test_resets=0',
         b'dcdc: runtime=2, enable at 180 s, lease none, keep_in_sniff=0, vdds_min=2400 mV'),
        ('probe_host_dc2_l10n', b'window=120000 mode=0 sim=0 dcdc=0/2 trial=never/600 test_resets=0',
         b'dcdc: runtime=2, enable at 180 s, lease 10 s, keep_in_sniff=0, vdds_min=2400 mV'),
        ('probe_host_dc2_keep', b'window=120000 mode=2 sim=0 dcdc=0/2 trial=0 hello=120 test_resets=0',
         b'dcdc: runtime=2, enable at 180 s, lease none, keep_in_sniff=1, vdds_min=2400 mV')):
    log = dc_boot(module).log()
    assert line_of(log, b'opts: ') == b'opts: ' + opts + b' clockp_drop=0 jtag_pd_off=1 guard_ms=1037', (module, log)
    assert line_of(log, b'dcdc: runtime=') == cfg, (module, log)
    ls = [l[l.index(b'] ') + 2:] for l in log.split(b'\r\n') if l]
    i = [k for k, l in enumerate(ls) if l.startswith(b'opts: ')][0]
    assert ls[i + 1] == cfg and ls[i + 2] == b'dcdc: allowed (power-on, cold journal)', (module, ls)
assert Host('probe_host_dc2').dcdc_state(0) == 0 and Host('probe_host').dcdc_state(0) == 0xFFFFFFFF
print('PASS: DC/DC options record (dcdc=0/1, 0/2) and the controller\'s boot lines (runtime, dry run, enable time, lease, '
      'keep_in_sniff, vdds minimum; the gate) right after it.')

# -- DC-G1..G13: the boot gate --
h = dc_boot()  # G1: a power-on with a cold journal
FP = dc_fp(h)
assert line_of(h.log(), b'dcdc: allowed') == b'dcdc: allowed (power-on, cold journal)'
assert h.dcdc_state(0) == DC_ST['armed'] and dc_words(h.journal()) == (0, 0) and h.dcdc_state(6) == FP
j0 = h.journal()  # valid, boot 1, both words 0
h = dc_boot(noinit=j0, src=1)  # G2
assert line_of(h.log(), b'dcdc: allowed') == allowed_line(1) and h.dcdc_state(0) == DC_ST['armed'] and h.dcdc_state(7) == 1
CLOSED_LEASE = DC_ATT['closed'] | DC_OFF['lease'] << 4 | 1 << 8 | 180 << 16
h = dc_boot(noinit=jnl_with(j0, dcdc0=CLOSED_LEASE), src=6)  # G3
assert line_of(h.log(), b'dcdc: allowed') == allowed_line(6, b'boot 1 at 180 s, closed: lease')
assert dc_words(h.journal()) == (CLOSED_LEASE, 0) and h.dcdc_state(0) == DC_ST['armed']
for src in (2, 3, 4, 5, 7):  # G4, G5: every other reset source refuses (default deny; the model has no source 8)
    h = dc_boot(noinit=j0, src=src)
    assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (reset src %d ' % src + DC_NAMES[src] + DC_REFUSED, src
    d0, d1 = dc_words(h.journal())
    assert d0 == 0 and dc_rec(d1) == dict(ref=DC_REF['src'], src=src, boot=2, fp=FP) and h.dcdc_state(0) == DC_ST['refused']
    r = dc_ring(h)
    assert len(r) == 1 and r[0]['a'] == DC_EV['refused'] | DC_REF['src'] << 8 | src << 16 and r[0]['c'] == 0, r
    assert jnl_valid(h.journal()) and h.dcdc_state(1) == DC_REF['src']
h = dc_boot(noinit=DC_GARBAGE, src=1)  # G6: the journal lost (SRAM not kept), or of another layout
assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (journal lost, reset src 1' + DC_REFUSED
assert dc_rec(dc_words(h.journal())[1]) == dict(ref=DC_REF['lost'], src=1, boot=1, fp=FP)
other = bytearray(j0)
struct.pack_into('<H', other, 8, 2)
struct.pack_into('<I', other, 68, zlib.crc32(bytes(other[:68])) & 0xFFFFFFFF)
h = dc_boot(noinit=bytes(other), src=6)
assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (journal lost: other layout 2, reset src 6' + DC_REFUSED
OPEN_180 = DC_ATT['open'] | 1 << 8 | 180 << 16
h = dc_boot(noinit=jnl_with(j0, dcdc0=OPEN_180), src=1)  # G7: an attempt left open (a reset while on)
assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (open attempt from boot 1 at 180 s: reset while on' + DC_REFUSED
d0, d1 = dc_words(h.journal())
assert dc_att(d0) == dict(att=DC_ATT['broken'], dry=0, why=0, boot=1, at_s=180)
assert dc_rec(d1) == dict(ref=DC_REF['open'], src=1, boot=2, fp=FP)
h = dc_boot(noinit=j0, src=4)  # G8: the record refuses every later boot that keeps SRAM, unchanged
j, rec = h.journal(), dc_words(h.journal())[1]
for k in range(3):
    h = dc_boot(noinit=j, src=1)
    assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 2: reset src 4 VDDR loss' + DC_REFUSED
    j = h.journal()
    r = dc_ring(h)
    assert dc_words(j)[1] == rec and h.dcdc_state(1) == 0x10 | DC_REF['src'] and h.dcdc_state(0) == DC_ST['refused']
    assert len(r) == 2 + k and r[-1]['a'] == DC_EV['refused_rec'] | DC_REF['src'] << 8 | 1 << 16, r  # (older boots' too)
j_rec = j
REC_REFUSED = b'dcdc: refused (failure record from boot 2: reset src 4 VDDR loss' + DC_REFUSED
h = dc_boot(noinit=j_rec, src=1, image=relabeled(factory_a, 43))  # G9: another image running clears the record
log = h.log()
assert dc_fp(h) != FP and h.dcdc_state(6) == dc_fp(h)
assert line_of(log, b'dcdc: failure record cleared') == b'dcdc: failure record cleared (written by another image at boot 2)'
assert line_of(log, b'dcdc: allowed') == allowed_line(1) and dc_words(h.journal())[1] == 0 and h.dcdc_state(0) == DC_ST['armed']
for b_img in (img[1], with_state(img[1], seq=2, pending=0, rejected=0)):  # G9b: the other slot changed (a rollback
    h = dc_boot(noinit=j_rec, src=6, slot_b=b_img)  # to the failed image): the record of the failed image holds
    assert dc_fp(h) == FP and line_of(h.log(), b'dcdc: refused') == REC_REFUSED and h.dcdc_state(1) == 0x10 | DC_REF['src']
h = dc_boot(noinit=j_rec, src=1)  # G9c: an OTA of another image aborted after its first erase, then a pin reset
ack_loop(h, 5000000)
e0 = h.stat(4)
ota_offer(h)
ota_feed(h, h.time_us() + 1000000)
answer_once(h, pl.abort(PROBE_ID))
assert h.mode() != 4 and h.stat(4) > e0 and h.flash(mk.SLOT_BASE[1], 16) == img[1][:16]  # slot B: erased, header written
g = dc_boot(noinit=h.journal(), src=1, flash=h.flash(0, 0x20000))
assert line_of(g.log(), b'dcdc: refused') == REC_REFUSED and g.dcdc_state(1) == 0x10 | DC_REF['src']
h = dc_boot(noinit=j_rec, src=0)  # G10: a power-on that kept SRAM keeps the record; one that lost it starts clean
assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 2: reset src 4 VDDR loss' + DC_REFUSED
h = dc_boot(noinit=DC_GARBAGE, src=0)
assert line_of(h.log(), b'dcdc: allowed') == b'dcdc: allowed (power-on, cold journal)'
for v, after in ((4, 0), (7, 2)):  # G11: DC/DC bits found set (cleared by F2b)
    h = dc_boot(noinit=j0, src=1, regs=((PWRCTL, v),))
    assert h.reg(PWRCTL) == after and jnl_header(h.journal())['pwrctl_boot'] == v
    assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (DC/DC bits set at start: pwrctl_boot=0x%08x' % v + DC_REFUSED
    assert dc_rec(dc_words(h.journal())[1]) == dict(ref=DC_REF['pwrctl'], src=1, boot=2, fp=FP)
h = dc_boot(noinit=jnl_with(j0, dcdc0=OPEN_180), src=4)  # G12: the first reason is primary, an open attempt is added
assert line_of(h.log(), b'dcdc: refused') == (b'dcdc: refused (reset src 4 VDDR loss; open attempt from boot 1 at 180 s' +
                                               DC_REFUSED)
assert dc_att(dc_words(h.journal())[0])['att'] == DC_ATT['broken'] and dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['src']
jx = jnl_with(j0, dcdc0=OPEN_180, dcdc1=rec)  # G13: a RUNTIME=0 image passes both words on untouched
g = boot_host('probe_host', noinit=jx, src=1)
assert dc_words(g.journal()) == (OPEN_180, rec) and not lines_of(g.log(), b'dcdc:')
assert g.run_to(70000) == HALT['none'] and dc_words(g.journal()) == (OPEN_180, rec) and jnl_valid(g.journal())
h = dc_boot(noinit=g.journal(), src=1)
assert line_of(h.log(), b'dcdc: refused') == b'dcdc: refused (open attempt from boot 1 at 180 s: reset while on' + DC_REFUSED
print('PASS: DC/DC gate: allowed after a power-on with a cold journal, after src 1 or 6 with a valid clean journal (last '
      'attempt named); refused for src 2, 3, 4, 5, 7, a lost or other-layout journal, an open attempt (then broken), '
      'DC/DC bits found set (0x4, 0x7: F2b clears them), and by the failure record of the running image through every '
      'later boot that keeps SRAM, also a power-on that kept it, another image in slot B (a rollback to the failed '
      'image) and an OTA aborted after its first erase; another image running clears it; a RUNTIME=0 image passes the '
      'words on, and the next controller boot refuses.')

# -- DC-E1..E9: the enable --
h = dc_boot()  # E1
ack_loop(h, 179900000)
assert h.dcdc_state(0) == DC_ST['armed'] and h.stat(41) == 0 and not lines_of(h.log(), b'dcdc: waiting')
ring = {}
ack_loop(h, 181000000, every=lambda g: ring.update((r['seq'], r) for r in dc_ring(g)) if g.dcdc_state(0) == DC_ST['on'] and not ring else None)
t_on = dc_rises(h)[0]
assert 180.0 <= t_on <= 180.6 and h.reg(PWRCTL) == 4 and h.dcdc_state(0) == DC_ST['on'] and h.dcdc_state(8) > 300, t_on
t, l = dc_line(h.log(), b'dcdc: on ')
assert l == b'dcdc: on pwrctl=0x00000004 at 180 s: reply 0 ms ago, vdds 3000 mV, image confirmed' and abs(t - t_on) < 0.002, (t, l)
assert dc_att(dc_words(h.journal())[0]) == dict(att=DC_ATT['open'], dry=0, why=0, boot=1, at_s=180)
ch = pwr_changes(h)
assert len(ch) == 1 and (ch[0]['old'], ch[0]['new'], ch[0]['synced'], ch[0]['busy']) == (0, 4, 1, 0), ch
nxt = min(h.tx_time(i) for i in range(h.stat(2)) if h.tx_time(i) > ch[0]['t_us'])
assert nxt - ch[0]['t_us'] >= 20000, nxt - ch[0]['t_us']  # the radio sleeps right after the switch
r = list(ring.values())  # written before the switch: b the value to be written, pwr the value before
assert len(r) == 1 and (r[0]['a'], r[0]['b'], r[0]['c']) == (DC_EV['on'], 4, 180) and r[0]['pwr'] & 7 == 0, r
dc_model_ok(h)
h = dc_boot()  # E2: no station
assert h.run_to(300000) == HALT['none']
log = h.log()
assert dc_texts(log, b'dcdc: waiting') == [b'dcdc: waiting: no station reply for 2 s'] and h.stat(41) == 0
sn = dc_snapshots(log)
assert [x['st'] for _, x in sn[:2]] == ['arm', 'arm'] and sn[-1][1]['st'] == 'wait' and {x['pwr'] for _, x in sn} == {'LDO'}
assert stamp(lines_of(log, b'dcdc: waiting')[0]) >= 180.0
h = dc_boot()  # E3: a station from 300 s (the WAKE in the sniff window after it)
assert h.run_to(300000) == HALT['none']
wake_up(h)
t_w = h.time_us() / 1e6
ack_loop(h, h.time_us() + 3000000)
assert dc_rises(h) and t_w <= dc_rises(h)[0] <= t_w + 0.6 and h.dcdc_state(0) == DC_ST['on'], (t_w, dc_rises(h))
dc_model_ok(h)
mv = lambda v: ((v << 8) // 1000 * 1000) >> 8  # BATMON's 3.8 fixed point (the model rounds down)
h = dc_boot(vdds=(2390, 2390))  # E4: VDDS low (idle and under TX load)
ack_loop(h, 250000000)
assert dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: vdds %d mV < 2400 mV' % mv(2390)] and h.stat(44) == 0
h.set_vdds(3000, 3000)
ack_loop(h, 251000000)
assert 250.0 <= dc_rises(h)[0] <= 250.6, dc_rises(h)
h = dc_boot(vdds=(3000, 2350))  # a sag under TX load only
ack_loop(h, 250000000)
assert dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: vdds %d mV < 2400 mV' % mv(2350)] and h.stat(44) == 0
h = dc_boot('probe_host_dc2_t300', image=trial_a)  # E5: trial images; T = 300 s: on at a reply 10 s after the
ack_loop(h, 299900000)  # confirmation (a flash write), never in its step
assert dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: trial image, confirmation pending or under 10 s ago']
assert h.stat(44) == 0
ack_loop(h, 309900000)
t_c = stamp(lines_of(h.log(), b'trial: confirmed at 300 s')[0])
assert 300.0 <= t_c <= 300.6 and h.stat(44) == 0 and h.awake_state(9) == 0, t_c
ack_loop(h, 312000000)
assert t_c + 9.98 <= dc_rises(h)[0] <= t_c + 10.6, (dc_rises(h), t_c)
assert line_of(h.log(), b'dcdc: on ').endswith(b' mV, image confirmed') and len(dc_texts(h.log(), b'dcdc: waiting')) == 1
for module, how in (('probe_host_dc2', b'image confirmed'), ('probe_host_dc2_l10n', b'never-confirm trial')):
    h = dc_boot(module, image=trial_a)  # T = 0: confirmed at the first reply; NEVER: never confirmed
    ack_loop(h, 182000000)
    assert 180.0 <= dc_rises(h)[0] <= 180.6 and line_of(h.log(), b'dcdc: on ').endswith(b' mV, ' + how), module
h = dc_boot()  # E6: an OTA from 175 s; on at the next reply after its abort
ack_loop(h, 175000000)
ota_offer(h)
assert h.mode() == 4
ota_feed(h, 181000000)
assert h.mode() == 4 and h.stat(44) == 0 and h.stat(4) > 0
t_ab = h.time_us()
answer_once(h, pl.abort(PROBE_ID))  # the abort is a station reply too: on in its step
assert h.mode() != 4
ack_loop(h, t_ab + 1500000)
assert dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: mode OTA'] and t_ab / 1e6 < dc_rises(h)[0] <= t_ab / 1e6 + 0.7, (
    dc_texts(h.log(), b'dcdc'), t_ab, dc_rises(h))
h = dc_boot()  # E7: a closure from 179.5 s to 181 s: on at a reply in mode ACTIVE
ack_loop(h, 185000000, closures=((179500000, 1500000),))
assert 181.0 <= dc_rises(h)[0] <= 182.0 and dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: mode TRIGGERED'], dc_rises(h)
dc_model_ok(h)
h = dc_boot()  # E8: the station's RESET while a closure delays the reboot: never on
ack_loop(h, 178000000, closures=((176000000, 30000000),))
deliver(h, 1, pl.D_RESET)
assert expect_reset(h, ack_loop, h, 230000000) == HALT['sysreset'] and 206.0 <= h.time_us() / 1e6 <= 207.0
assert h.stat(44) == 0 and dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: reboot pending'] and dc_words(h.journal())[0] == 0
h = dc_boot()  # E9: one attempt per boot
ack_loop(h, 200000000)
assert h.run_to(210000) == HALT['none']
ack_loop(h, 300000000)
t, l = dc_line(h.log(), b'dcdc: off ')
assert re.fullmatch(rb'dcdc: off reason=link pwrctl=0x00000000 after 2[45] s, LDO until the next boot', l) and 204.5 <= t <= 205.6, (t, l)
assert h.stat(44) == 1 and h.dcdc_state(0) == DC_ST['done'] and dc_snapshots(h.log())[-1][1]['st'] == 'done'
dc_model_ok(h)


def ack_step(h):
    """One step of ack_loop()."""
    if not h.stat(22):
        queue(h, pl.ack(PROBE_ID))
    h.app_step()


def dc_ring_run(h, until_us):
    """ack_loop() to until_us, collecting this boot's dcdc ring records before the 32-record ring moves past them."""
    got, seen = {}, h.app_stat(15)
    got.update((r['seq'], r) for r in this_boot(h, dc_ring(h)))
    while h.time_us() < until_us:
        ack_step(h)
        if h.app_stat(15) - seen >= 16:
            got.update((r['seq'], r) for r in this_boot(h, dc_ring(h)))
            seen = h.app_stat(15)
    got.update((r['seq'], r) for r in this_boot(h, dc_ring(h)))
    return [got[s] for s in sorted(got)]


ref = dc_boot()  # E10: a contact edge arrives in the step of the first reply from 180 s, after that step's event was
t_step = 0  # made: no enable in that step (the radio would sleep into a closure); on at a reply after the closure
while not ref.stat(44):
    t_step = ref.time_us()
    ack_step(ref)
h = dc_boot()
h.set_edge_latency(0)
while h.time_us() < t_step:
    ack_step(h)
assert h.time_us() == t_step and not h.stat(44)  # the model is deterministic: the same step as in ref
h.contact_at(t_step, 1)
h.contact_at(t_step + 1500000, 0)
ack_step(h)
assert h.stat(44) == 0 and h.dcdc_state(8) == ref.dcdc_state(8) and h.ev(0) == 2, (h.stat(44), h.ev(0))  # the sleep ended
ack_loop(h, t_step + 3000000)  # at once by the edge
assert t_step / 1e6 + 1.5 < dc_rises(h)[0] <= t_step / 1e6 + 2.6, (t_step, dc_rises(h))
assert dc_texts(h.log(), b'dcdc: waiting') == [b'dcdc: waiting: mode TRIGGERED']
dc_model_ok(h)
h = dc_boot()  # E11: the first reply from 180 s is an OTA offer the probe refuses (for its own slot): the next action
ack_loop(h, 179800000)  # is the OTA_RESULT frame, a TX, so no enable in that step; on at the next reply
while h.time_us() < 180000000:
    h.app_step()
answer_once(h, pl.offer(PROBE_ID, 0, 43, len(img[0]), zlib.crc32(img[0][256:]) & 0xFFFFFFFF))
assert h.stat(44) == 0 and h.mode() == 1 and h.ev(0) == 3 and h.dcdc_state(0) == DC_ST['armed'], (h.mode(), h.ev(0))
t_o = h.time_us()
ack_loop(h, t_o + 1500000)
assert t_o / 1e6 < dc_rises(h)[0] <= t_o / 1e6 + 1.2 and not lines_of(h.log(), b'dcdc: waiting'), (t_o, dc_rises(h))
dc_model_ok(h)
print('PASS: DC/DC enable at the first station reply from 180 s (%.3f s; PWRCTL 0x4 at an AON sync with the radio idle and '
      'sleeping, journal open and ring record first, exact line), not without a station ("waiting: no station reply"), '
      'at the first reply after a WAKE, not with VDDS low idle or under TX load, not before a deferred trial is confirmed '
      'nor in its step (10 s later), with T = 0 and a never-confirm trial, not in OTA mode (on after the abort), not in a '
      'closure, not with a reboot pending, not with a contact edge pending in the reply step, not when the reply step '
      'sends a frame next; one attempt per boot.' % t_on)

# -- DC-R1..R15: the revert triggers --
h = dc_boot('probe_host_dc2_l10n')  # R1: the lease
ack_loop(h, 195000000)
t_on, off = dc_rises(h)[0], dc_falls(h)
assert len(off) == 1 and abs(off[0]['t_us'] / 1e6 - t_on - 10.0) <= 0.2, (t_on, off)
assert dc_line(h.log(), b'dcdc: off ')[1] == b'dcdc: off reason=lease pwrctl=0x00000000 after 10 s, LDO until the next boot'
d0, d1 = dc_words(h.journal())
assert dc_att(d0) == dict(att=DC_ATT['closed'], dry=0, why=DC_OFF['lease'], boot=1, at_s=180) and d1 == 0
dc_model_ok(h)
g = dc_boot('probe_host_dc2_l10n', noinit=h.journal(), src=1)
assert line_of(g.log(), b'dcdc: allowed') == allowed_line(1, b'boot 1 at 180 s, closed: lease')
h = dc_boot()  # R2: the station stops at 200 s: link
ack_loop(h, 200000000)
assert h.run_to(300000) == HALT['none']
t, l = dc_line(h.log(), b'dcdc: off ')
assert re.fullmatch(rb'dcdc: off reason=link pwrctl=0x00000000 after 2[45] s, LDO until the next boot', l) and 204.5 <= t <= 205.6
assert h.reg(PWRCTL) == 0 and h.mode() == 0 and dc_words(h.journal())[1] == 0
dc_model_ok(h)
h = dc_boot()  # R3: the station's SLEEP: back to the LDO before the first sniff sleep
ack_loop(h, 200000000)
answer_once(h, pl.sleep(PROBE_ID))
recs = pm_records(h.journal())
offs = [r for r in recs if r['kind'] == PM_KIND['dcdc'] and r['a'] == DC_EV['off'] | DC_OFF['sniff'] << 8]
sniff = [r for r in recs if r['kind'] == PM_KIND['sleep'] and r['a'] >= 59000000]
assert len(offs) == 1 and offs[0]['b'] == 0 and sniff and offs[0]['seq'] < sniff[0]['seq'] and sniff[0]['pwr'] & 7 == 0, recs[-4:]
assert re.fullmatch(rb'dcdc: off reason=sniff pwrctl=0x00000000 after (19|20) s, LDO until the next boot',
                    dc_line(h.log(), b'dcdc: off ')[1])
dc_model_ok(h)
h = dc_boot('probe_host_dc2_keep', jtag=0)  # R4: KEEP_IN_SNIFF: on through sniff
ack_loop(h, 200000000)
answer_once(h, pl.sleep(PROBE_ID))
recs, _ = run_collect(h, 390000, (PM_KIND['stby'],), step_ms=5000)
stby = [r for r in recs if r['rtc'] > 181 * SEC and r['evf'] & 0x80]
assert len(stby) >= 2 and all(r['pwr'] & 7 == 4 for r in stby), stby
assert h.reg(PWRCTL) == 4 and h.stat(41) == 1 and h.dcdc_state(0) == DC_ST['on'] and not lines_of(h.log(), b'dcdc: off ')
wake_up(h)  # a WAKE with replies: stays on
ack_loop(h, h.time_us() + 10000000)
assert h.dcdc_state(0) == DC_ST['on']
answer_once(h, pl.sleep(PROBE_ID))
wake_up(h)  # a WAKE nobody answers: sniff again after the first-link timeout, still on
assert h.run_to(h.time_us() // 1000 + 8000) == HALT['none'] and h.mode() == 0 and h.dcdc_state(0) == DC_ST['on']
wake_up(h)  # answered once, then silent: link, 5 s after the sniff exit
t_w = h.time_us() / 1e6
answer_once(h, ACK)
assert h.run_to(h.time_us() // 1000 + 8000) == HALT['none']
t, l = dc_line(h.log(), b'dcdc: off ')
assert l.startswith(b'dcdc: off reason=link pwrctl=0x00000000 after ') and t_w + 4.8 <= t <= t_w + 5.4, (t_w, t, l)
assert h.stat(41) == 2
dc_model_ok(h, wdt=False)
for vdds in ((2350, 2350), (3000, 2350)):  # R5: VDDS low, idle or under TX load: a failure
    h = dc_boot()
    ack_loop(h, 200000000)
    h.set_vdds(*vdds)
    ack_loop(h, 201000000)
    t, l = dc_line(h.log(), b'dcdc: off ')
    assert re.fullmatch(rb'dcdc: off reason=vdds pwrctl=0x00000000 after (19|20) s, failure record written', l) and 200.0 <= t <= 200.2
    assert dc_rec(dc_words(h.journal())[1]) == dict(ref=DC_REF['vdds'], src=0, boot=1, fp=FP)
    g = dc_boot(noinit=h.journal(), src=1)
    assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 1: vdds' + DC_REFUSED
h = dc_boot()  # R6: 3 rf errors within 60 s: a failure
ack_loop(h, 200000000)
h.set_rf_fault(2, 3)  # the next 3 CMD_FS fail: one "rf fs" each
ack_loop(h, 202000000)
t, l = dc_line(h.log(), b'dcdc: off ')
assert l.startswith(b'dcdc: off reason=rf ') and l.endswith(b', failure record written') and 200.0 <= t <= 200.6 and h.app_stat(17) == 3
assert dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['rf']
h = dc_boot()
ack_loop(h, 200000000)
h.set_rf_fault(2, 2)  # 2 errors: stays on
ack_loop(h, 230000000)
h.set_rf_fault(2, 1)  # the third 30 s later: within 60 s of the first two
ack_loop(h, 231000000)
assert h.app_stat(17) == 3 and dc_line(h.log(), b'dcdc: off ')[1].startswith(b'dcdc: off reason=rf ')
h = dc_boot()
ack_loop(h, 200000000)
for t_f in (200, 230, 261.5):  # 3 errors spread over 61.5 s: stays on; a fourth 0.5 s later: off
    ack_loop(h, int(t_f * 1e6))
    h.set_rf_fault(2, 1)
ack_loop(h, 261900000)
assert h.app_stat(17) == 3 and h.dcdc_state(0) == DC_ST['on']
h.set_rf_fault(2, 1)
ack_loop(h, 263000000)
assert h.app_stat(17) == 4 and dc_line(h.log(), b'dcdc: off ')[1].startswith(b'dcdc: off reason=rf ')
h = dc_boot()
ack_loop(h, 200000000)
h.set_rf_fault(1, 2)  # posts that fail ("rf post" and "rf fs" or "rf guard" each)
ack_loop(h, 202000000)
assert dc_line(h.log(), b'dcdc: off ')[1].startswith(b'dcdc: off reason=rf ')
h = dc_boot()  # R7: an OTA offer accepted at 200 s: off in its step, before the first erase
ack_loop(h, 200000000)
e0 = h.stat(4)
ota_offer(h)
t_ota = h.time_us() / 1e6
ota_feed(h, 203000000)
answer_once(h, pl.abort(PROBE_ID))
ack_loop(h, h.time_us() + 2000000)
t, l = dc_line(h.log(), b'dcdc: off ')
assert re.fullmatch(rb'dcdc: off reason=ota pwrctl=0x00000000 after (19|20) s, LDO until the next boot', l) and t <= t_ota, (t, t_ota)
off = dc_falls(h)
assert len(off) == 1 and off[0]['erases'] == e0 and h.stat(4) > e0 and h.stat(44) == 1, off
dc_model_ok(h)
h = dc_boot()  # R8: a flash erase while on: off before it
ack_loop(h, 190000000)
e0 = h.stat(4)
assert h.flash_erase(mk.SLOT_BASE[1]) == 0 and h.stat(4) == e0 + 1
off = dc_falls(h)
assert len(off) == 1 and off[0]['erases'] == e0 and h.dcdc_state(2) == DC_OFF['flash'], off
ack_loop(h, 191000000)
assert re.fullmatch(rb'dcdc: off reason=flash pwrctl=0x00000000 after (9|10) s, LDO until the next boot', dc_line(h.log(), b'dcdc: off ')[1])
h = dc_boot()  # R9: the station's RESET: off before the reset
ack_loop(h, 200000000)
assert expect_reset(h, deliver, h, 1, pl.D_RESET) == HALT['sysreset']
assert re.fullmatch(rb'dcdc: off reason=reboot pwrctl=0x00000000 after (19|20) s, LDO until the next boot', dc_line(h.log(), b'dcdc: off ')[1])
hd = jnl_header(h.journal())
assert hd['cause'] == CAUSE['station_reset'] and dc_att(hd['dcdc0'])['why'] == DC_OFF['reboot'] and hd['dcdc1'] == 0
recs = pm_records(h.journal())
assert [(r['kind'], r['a']) for r in recs[-2:]] == [(PM_KIND['dcdc'], DC_EV['off'] | DC_OFF['reboot'] << 8),
                                                     (PM_KIND['reset'], CAUSE['station_reset'])], recs[-2:]
g = dc_boot(noinit=h.journal(), src=6)
assert line_of(g.log(), b'dcdc: allowed') == allowed_line(6, b'boot 1 at 180 s, closed: reboot')
assert re.search(rb'\] pm \d+ dcdc t=200\.\d{3} off reason=reboot pwrctl=0x00000000 up=200\r\n', g.log()), g.log()[-2500:]
h = dc_boot('probe_host_dc2_never', image=trial_a)  # R10: the planned end of a never-confirm trial
assert expect_reset(h, ack_loop, h, 700000000) == HALT['sysreset'] and h.time_us() // 1000000 == 600
log = h.log()
assert re.fullmatch(rb'dcdc: off reason=trial pwrctl=0x00000000 after 4[12]\d s, LDO until the next boot', dc_line(log, b'dcdc: off ')[1])
assert log.index(b'dcdc: off reason=trial') < log.index(b'trial: end at 600 s, never confirmed')
hd = jnl_header(h.journal())
assert hd['cause'] == CAUSE['trial_end'] and dc_att(hd['dcdc0'])['why'] == DC_OFF['trial'] and hd['dcdc1'] == 0
dc_model_ok(h)
h = dc_boot()  # R11: the set does not take: readback, a failure
h.set_dcdc_fault(3, 0)
ack_loop(h, 182000000)
assert dc_texts(h.log(), b'dcdc: o') == [b'dcdc: on pwrctl=0x00000000 at 180 s: reply 0 ms ago, vdds 3000 mV, image confirmed',
                                        b'dcdc: off reason=readback pwrctl=0x00000000 after 0 s, failure record written']
assert h.stat(41) == 0 and dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['readback'] and h.dcdc_state(0) == DC_ST['done']
for module, how in (('probe_host_dc2_l10n', None), ('probe_host_dc2', pl.sleep(PROBE_ID))):  # R12: the clear does not take
    h = dc_boot(module)
    h.set_dcdc_fault(2, 0)
    if how:
        ack_loop(h, 200000000)
        assert expect_reset(h, answer_once, h, how) == HALT['sysreset']
    else:
        assert expect_reset(h, ack_loop, h, 200000000) == HALT['sysreset'] and 190.0 <= h.time_us() / 1e6 <= 190.3
    log = h.log()
    assert line_of(log, b'dcdc: off failed') == b'dcdc: off failed: pwrctl=0x00000004 after a retry, failure record written, system reset'
    hd = jnl_header(h.journal())
    assert (hd['cause'], hd['detail'], dc_rec(hd['dcdc1'])['ref']) == (CAUSE['dcdc_stuck'], 4, DC_REF['stuck']), hd
    assert dc_att(hd['dcdc0'])['att'] == DC_ATT['closed'] and dc_att(hd['dcdc0'])['why'] == DC_OFF['stuck']
    assert h.stat(41) == 1 and h.reg(PWRCTL) == 4 and lines_of(log, b'] reboot with the JTAG power domain on')
    g = dc_boot(module, noinit=h.journal(), src=6, regs=((PWRCTL, 4),))
    assert g.reg(PWRCTL) == 0 and line_of(g.log(), b'dcdc: refused') == (b'dcdc: refused (DC/DC bits set at start: '
                                                                        b'pwrctl_boot=0x00000004' + DC_REFUSED)
    assert re.fullmatch(rb'journal: valid boot=2 prev_cause=dcdc-stuck prev_up=\d+', line_of(g.log(), b'journal: '))
    g = dc_boot(module, noinit=h.journal(), src=6)
    assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 1: stuck' + DC_REFUSED
    # R12b: the converter still stuck on after the reset (F2b's clear does not take either): refused, one plain clear
    # in the first steps that does not take, recorded once, and never a second reset (one would raise here).
    g = dc_boot(module, noinit=h.journal(), src=6, regs=((PWRCTL, 4),), fault=(2, 0))
    recs = dc_ring_run(g, 200000000)
    log = g.log()
    assert line_of(log, b'dcdc: refused') == b'dcdc: refused (DC/DC bits set at start: pwrctl_boot=0x00000004' + DC_REFUSED
    assert line_of(log, b'dcdc: unexpected') == (b'dcdc: unexpected pwrctl=0x00000004 (state off): not cleared, failure '
                                                b'record written'), log[-2000:]
    assert stamp(lines_of(log, b'dcdc: unexpected')[0]) < 1.0 and g.stat(1) == 0 and g.stat(44) == 0
    assert g.reg(PWRCTL) == 4 and g.dcdc_state(0) == DC_ST['refused'] and dc_rec(g.dcdc_state(5))['ref'] == DC_REF['unexpected']
    assert [(r['a'] & 0xFF, r['b']) for r in recs] == [(DC_EV['refused'], 4), (DC_EV['unexpected'], 4)], recs
    sn = dc_snapshots(log)
    assert len(sn) >= 3 and {x['pwr'] for _, x in sn} == {'ERR'} and {x['st'] for _, x in sn} == {'ref'}, sn
h = dc_boot()  # R13: DCDC_EN found set while on: unexpected, cleared, a failure
ack_loop(h, 190000000)
h.set_reg(PWRCTL, 5)
ack_loop(h, 191000000)
assert line_of(h.log(), b'dcdc: unexpected') == b'dcdc: unexpected pwrctl=0x00000005 (state on): cleared, failure record written'
assert h.reg(PWRCTL) == 0 and not lines_of(h.log(), b'dcdc: off ') and h.dcdc_state(2) == DC_OFF['unexpected']
assert dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['unexpected']
dc_model_ok(h)
h = dc_boot()  # R14: DCDC_ACTIVE cleared by something else: lost, benign
ack_loop(h, 190000000)
h.set_reg(PWRCTL, 0)
ack_loop(h, 191000000)
assert re.fullmatch(rb'dcdc: off reason=lost pwrctl=0x00000000 after (9|10) s \(DCDC_ACTIVE cleared outside the controller\)',
                    dc_line(h.log(), b'dcdc: off ')[1])
assert dc_words(h.journal())[1] == 0 and h.dcdc_state(2) == DC_OFF['lost']
h = dc_boot()  # R15: no inductor: the enable resets (VDDR loss) with the attempt open and sealed
h.set_dcdc_fault(1, 0)
assert expect_reset(h, ack_loop, h, 200000000) == HALT['vddr_loss'] and 180.0 <= h.time_us() / 1e6 <= 180.6
j = h.journal()
assert jnl_valid(j) and dc_att(dc_words(j)[0]) == dict(att=DC_ATT['open'], dry=0, why=0, boot=1, at_s=180)
for noinit, src, want in ((j, 4, b'reset src 4 VDDR loss; open attempt from boot 1 at 180 s'),
                          (j, 1, b'open attempt from boot 1 at 180 s: reset while on'), (DC_GARBAGE, 4, b'reset src 4 VDDR loss')):
    assert line_of(dc_boot(noinit=noinit, src=src).log(), b'dcdc: refused') == b'dcdc: refused (' + want + DC_REFUSED, src
assert line_of(dc_boot(noinit=DC_GARBAGE, src=0).log(), b'dcdc: allowed') == b'dcdc: allowed (power-on, cold journal)'
h = dc_boot()  # DC-PM1: the ring records in the post-mortem; the on record is written before the switch, so a VDDR loss
h.set_dcdc_fault(1, 0)  # at the switch itself still leaves it
assert expect_reset(h, ack_loop, h, 200000000) == HALT['vddr_loss']
g = dc_boot(noinit=h.journal(), src=4)
assert re.search(rb'\] pm \d+ dcdc t=180\.\d{3} on pwrctl=0x00000004 up=180\r\n', g.log()), g.log()[-2500:]
g2 = dc_boot(noinit=g.journal(), src=1)
assert re.search(rb'\] pm \d+ dcdc t=0\.\d{3} refused reason=src src=4 up=0\r\n', g2.log()), g2.log()[-2500:]
g3 = dc_boot(noinit=g2.journal(), src=1)
assert re.search(rb'\] pm \d+ dcdc t=0\.\d{3} refused record=src src=1 up=0\r\n', g3.log()), g3.log()[-2500:]
h = dc_boot()  # R16: on, the station silent from 190 s and a closure held from 4 s after its last reply: the link
t_r = 0  # revert (5 s after that reply) waits over the steps whose action is a closure frame, and comes in a sleep step
for k in range(2):  # k 1: no more ACKs, the one still queued is taken and handled (the last reply)
    while (h.time_us() < 190000000) if k == 0 else (h.stat(22) or t_r < 190000000):
        n, t0 = h.dcdc_state(8), h.time_us()
        ack_step(h) if k == 0 else h.app_step()
        if h.dcdc_state(8) != n:
            t_r = t0
assert h.dcdc_state(0) == DC_ST['on'] and 190000000 <= t_r < 191000000 and not h.stat(22), t_r
h.contact_at(t_r + 4050000, 1)  # the CONTACT heartbeats (every 100 ms from the edge) at 4.95 and 5.05 s: the link
h.contact_at(t_r + 7000000, 0)  # time falls into the sleep before a heartbeat
deferred = 0
while h.dcdc_state(0) == DC_ST['on']:
    t0 = h.time_us()
    h.app_step()
    if h.dcdc_state(0) == DC_ST['on'] and t0 >= t_r + 5001000 and h.ev(0) >= 3:
        deferred += 1  # a step past the link time whose action was a TX (TX_DONE, RX_FRAME, RX_TIMEOUT)
assert h.dcdc_state(2) == DC_OFF['link'] and h.mode() == 2 and h.ev(0) in (1, 2), (h.dcdc_state(2), h.mode(), h.ev(0))
assert deferred >= 1 and t_r + 4999000 <= t0 <= t_r + 5200000, (deferred, t0 - t_r)
dc_model_ok(h)
h = dc_boot()  # R17: the station's RESET while on during a held closure: off reason=reboot in the RESET's step, the
ack_loop(h, 185000000)  # reset itself only after the closure
ack_loop(h, 187000000, closures=((185500000, 30000000),))
assert h.dcdc_state(0) == DC_ST['on'] and h.mode() == 2
t_d, _ = deliver(h, 1, pl.D_RESET)
assert h.dcdc_state(0) == DC_ST['done'] and h.dcdc_state(2) == DC_OFF['reboot'] and h.mode() == 2
assert expect_reset(h, ack_loop, h, 230000000) == HALT['sysreset'] and 215.5 <= h.time_us() / 1e6 <= 216.5, h.time_us()
t, l = dc_line(h.log(), b'dcdc: off ')
assert re.fullmatch(rb'dcdc: off reason=reboot pwrctl=0x00000000 after [67] s, LDO until the next boot', l), l
assert t <= t_d / 1e6, (t, t_d)
dc_model_ok(h)
print('PASS: DC/DC revert: lease (10 s), link (no reply 5 s), sniff (before the first sniff sleep, ring order), kept '
      'through 3 sniff periods with KEEP_IN_SNIFF (STBY pwr 0x4) and a WAKE, link 5 s after a sniff exit; vdds idle and '
      'under TX load, 3 rf errors within 60 s (not 2, not spread over 61.5 s) as failures refused at the next boot; OTA '
      'and a flash erase before the first erase; the station\'s RESET and a trial end before the reset, a RESET during '
      'a held closure in its own step; readback, a converter that does not switch off (one retry, planned reset '
      'dcdc-stuck, refused after it; still stuck on after it: one plain clear recorded once, never a second reset), '
      'DCDC_EN set (unexpected), DCDC_ACTIVE lost (benign); the link revert never in a closure frame\'s step; no '
      'inductor: the reset finds the attempt open and the on record in the ring; ring records decoded.')

# -- DC-D1..D4: the dry run --
h = dc_boot('probe_host_dc1')  # D1
ack_loop(h, 250000000)
assert h.run_to(600000) == HALT['none']
log = h.log()
t, l = dc_line(log, b'dcdc: would enable')
assert l == (b'dcdc: would enable at 180 s (dry run): up 180 >= 180 s, reply 0 ms ago, vdds 3000 mV, image confirmed, no OTA, '
             b'no reboot pending, radio idle') and 180.0 <= t <= 180.6, (t, l)
t, l = dc_line(log, b'dcdc: would revert')
assert re.fullmatch(rb'dcdc: would revert reason=link after 7[45] s \(dry run\)', l) and 254.5 <= t <= 255.6, (t, l)
assert h.stat(41) == 0 and h.stat(44) == 0 and h.reg(PWRCTL) == 0 and h.dcdc_state(0) == DC_ST['done']
assert dc_att(dc_words(h.journal())[0]) == dict(att=DC_ATT['closed'], dry=1, why=DC_OFF['link'], boot=1, at_s=180)
sn = dc_snapshots(log)
v1, v4, vz = snap_at(sn, 60), snap_at(sn, 240), sn[-1][1]
assert (v1['pwr'], v1['st'], v4['pwr'], v4['st'], vz['pwr'], vz['st']) == ('LDO', 'arm', 'DRY', 'on', 'LDO', 'done'), sn
assert 59000 <= int(v4['on_ms']) <= 61000 and all(x['pwr'] in ('LDO', 'DRY') for _, x in sn)
h = dc_boot('probe_host_dc1')  # D2: a pin reset while virtually on
ack_loop(h, 190000000)
assert line_of(dc_boot('probe_host_dc1', noinit=h.journal(), src=1).log(), b'dcdc: refused') == (
    b'dcdc: refused (open attempt from boot 1 at 180 s: reset while on' + DC_REFUSED)
assert line_of(dc_boot('probe_host_dc1', noinit=DC_GARBAGE, src=0).log(), b'dcdc: allowed') == b'dcdc: allowed (power-on, cold journal)'
h = dc_boot('probe_host_dc1')  # D3: a DC/DC bit set in a dry run: unexpected
ack_loop(h, 190000000)
h.set_reg(PWRCTL, 4)
ack_loop(h, 191000000)
assert line_of(h.log(), b'dcdc: unexpected') == b'dcdc: unexpected pwrctl=0x00000004 (state dry): cleared, failure record written'
assert h.reg(PWRCTL) == 0 and dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['unexpected'] and h.dcdc_state(0) == DC_ST['done']
h = dc_boot('probe_host_dc1')
ack_loop(h, 100000000)
h.set_reg(PWRCTL, 4)
ack_loop(h, 200000000)
assert line_of(h.log(), b'dcdc: unexpected') == b'dcdc: unexpected pwrctl=0x00000004 (state off): cleared, failure record written'
assert h.dcdc_state(0) == DC_ST['refused'] and not lines_of(h.log(), b'would enable') and h.reg(PWRCTL) == 0
h = dc_boot('probe_host_dc1')  # D5: a bit that stays set (its clear does not take): recorded once, not every step
ack_loop(h, 100000000)
h.set_dcdc_fault(2, 0)
h.set_reg(PWRCTL, 4)
recs = dc_ring_run(h, 130000000)
assert dc_texts(h.log(), b'dcdc: unexpected') == [b'dcdc: unexpected pwrctl=0x00000004 (state off): not cleared, failure '
                                                 b'record written'] and h.reg(PWRCTL) == 4
assert [r['a'] & 0xFF for r in recs] == [DC_EV['unexpected']] and snap_at(dc_snapshots(h.log()), 120)['pwr'] == 'ERR'
h.set_dcdc_fault(0, 0)
h.set_reg(PWRCTL, 5)  # another value: recorded again, and cleared
ack_loop(h, 131000000)
h.set_reg(PWRCTL, 5)  # the same value back: cleared again, silently
ack_loop(h, 132000000)
assert dc_texts(h.log(), b'dcdc: unexpected')[1:] == [b'dcdc: unexpected pwrctl=0x00000005 (state off): cleared, failure '
                                                     b'record written'] and h.reg(PWRCTL) == 0
for v in (1, 4, 5, 1, 4, 5):  # at most 4 recorded per boot, whatever the values
    h.set_reg(PWRCTL, v)
    ack_loop(h, h.time_us() + 300000)
assert len(dc_texts(h.log(), b'dcdc: unexpected')) == 4 and h.reg(PWRCTL) == 0 and h.dcdc_state(0) == DC_ST['refused']


def dc_sched(h):
    return ([(h.tx_time(i), h.tx_type(i)) for i in range(h.stat(2))], [(h.rx_time(i), h.rx_window(i)) for i in range(h.stat(26))])


for linked in (False, True):  # D4: power mode 2 as the RUNTIME=0 build: no station, and linked with a SLEEP at 200 s
    runs = []
    for module in ('probe_host_hello120', 'probe_host_dc1_m2'):
        h = dc_boot(module, jtag=0)
        if linked:
            ack_loop(h, 200000000)
            answer_once(h, pl.sleep(PROBE_ID))
        assert h.run_to(600000) == HALT['none']
        runs.append((dc_sched(h), h.app_stat(0), h))
    (tx0, rx0), n0, _ = runs[0]
    (tx1, rx1), n1, h = runs[1]
    assert [k for _, k in tx0] == [k for _, k in tx1] and [w for _, w in rx0] == [w for _, w in rx1], linked
    # The controller's two boot lines (about 14.6 ms of UART at the start) move the whole schedule: compared from the
    # first frame on.
    o0, o1 = tx0[0][0], tx1[0][0]
    dt = [(a, b - o1 - a + o0) for (a, _), (b, _) in zip(tx0 + rx0, tx1 + rx1) if abs(b - o1 - a + o0) > 200]
    assert 10000 <= o1 - o0 <= 20000 and not dt and abs(n0 - n1) <= 1, (linked, o1 - o0, n0, n1, dt[:10], len(dt))
    assert h.stat(41) == 0 and (lines_of(h.log(), b'would revert reason=sniff') if linked else lines_of(h.log(), b'waiting'))
print('PASS: DC/DC dry run: every line of the real controller ("would enable" naming every condition, "would revert"), '
      'the journal (dry bit), stats pwr=DRY while virtually on, and not one PWRCTL change; a pin reset while virtually on '
      'refuses, a DC/DC bit set while virtually on or off is unexpected (cleared, recorded; a bit that stays set is '
      'recorded once, the same value back is cleared silently, at most 4 per boot); in power mode 2 the same TX '
      'and RX schedule and standbys as the RUNTIME=0 build, with and without a station.')

# -- DC-T1..T3: the bench variant BOARD_TEST_RESET_REASON --
h = dc_boot('probe_host_dc1_tr')
log = h.log()
assert line_of(log, b'dcdc test:') == (b'dcdc test: armed (power-on, cold journal): reset reasons 2, 3, 4, 5 injected at the '
                                       b'next 4 boots that are not a power-on')
assert line_of(log, b'dcdc: allowed') == b'dcdc: allowed (power-on, cold journal)'
assert h.run_to(600000) == HALT['none'] and h.stat(1) == 0
j = h.journal()
for k in range(4):  # T1
    n = 2 + k
    g = dc_boot('probe_host_dc1_tr', noinit=j, src=1)
    log = g.log()
    assert line_of(log, b'dcdc test:') == b'dcdc test: reset src %d %s injected (real src 1), %d of 4' % (n, DC_NAMES[n], k + 1)
    assert line_of(log, b'dcdc: refused') == b'dcdc: refused (reset src %d ' % n + DC_NAMES[n] + DC_REFUSED
    assert line_of(log, b'mh20 probe boot').endswith(b', reset: ' + DC_NAMES[n] + b' (injected), id 12345678')
    assert line_of(log, b'reset: src=').startswith(b'reset: src=1 ') and g.dcdc_state(7) == n
    g.app_step()  # the HELLO
    assert g.hello_reset_reason() == n
    assert g.run_to(600000) == HALT['none'] and g.stat(1) == 0
    j = g.journal()
g = dc_boot('probe_host_dc1_tr', noinit=j, src=1)  # T2
log = g.log()
assert line_of(log, b'dcdc test:') == b'dcdc test: done (4 reasons injected since the power-on)'
assert line_of(log, b'dcdc: refused') == b'dcdc: refused (failure record from boot 5: reset src 5 clock loss' + DC_REFUSED
assert line_of(log, b'mh20 probe boot').endswith(b', reset: pin or watchdog, id 12345678')
g.app_step()
assert g.hello_reset_reason() == 1
g = dc_boot('probe_host_dc1_tr', noinit=j, src=0)  # T3
assert line_of(g.log(), b'dcdc test:') == b'dcdc test: disarmed (power-on with a valid journal)'
assert g.run_to(600000) == HALT['none'] and g.stat(1) == 0
g = dc_boot('probe_host_dc1_tr', noinit=DC_GARBAGE, src=1)
assert line_of(g.log(), b'dcdc test:') == b'dcdc test: disarmed (journal lost on reset source 1) until the next power-on'
assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (journal lost, reset src 1' + DC_REFUSED
assert g.run_to(600000) == HALT['none'] and g.stat(1) == 0
print('PASS: BOARD_TEST_RESET_REASON: armed by a power-on with a cold journal (allowed), then 4 pin resets refused with the '
      'injected reset sources 2, 3, 4, 5 (gate, banner "(injected)", HELLO reset_reason; the raw src stays 1), the fifth '
      'refused by the failure record of boot 5 (clock loss); disarmed by a power-on with a valid journal and a lost '
      'journal; never a reset of its own.')

# -- DC-L1, DC-S1: the stats line --
h = dc_boot()
ack_loop(h, 300000000)
assert h.run_to(420000) == HALT['none']
sn = dc_snapshots(h.log())
v1, v2, v4, v5, vz = snap_at(sn, 60), snap_at(sn, 120), snap_at(sn, 240), snap_at(sn, 300), sn[-1][1]
assert (v1['st'], v2['st'], v1['pwr'], v2['pwr']) == ('arm', 'arm', 'LDO', 'LDO'), sn
assert (v4['st'], v4['pwr'], v5['st'], v5['pwr'], vz['st'], vz['pwr']) == ('on', 'DCA', 'on', 'DCA', 'done', 'LDO'), sn
assert 59000 <= int(v4['on_ms']) <= 61000 and v1['on_ms'] == '0' and v1['on_s'] == '0'
total = h.dcdc_state(3)
assert 124000 <= total <= 126000 and abs(sum(int(x['on_ms']) for _, x in sn) - total) <= 1000, (total, sn)
assert int(sn[-1][1]['on_s']) == total // 1000
h = dc_boot()  # the widest line: 999999 s on before
ack_loop(h, 250000000)
h.dcdc_preload(999999)
ack_loop(h, 310000000)
x = dc_snapshots(h.log())[-1][1]
assert int(x['on_s']) >= 999999 and 59000 <= int(x['on_ms']) <= 61000 and x['st'] == 'on', x
print('PASS: DC/DC stats line (the 18th, at most %d characters also with 999999 s on): pwr=LDO/DCA, on_ms per minute adding '
      'up to the time on (%d ms) within 1 s, on_s, st=arm, on, done.' % (STATS_MAX, total))

# -- DC-P1..P4: power modes and the field build --
h = dc_boot()  # P1: mode 0
ack_loop(h, 200000000)
assert held_by(h) == (1, 1) and h.cons_log_n() == 2 and h.reg(PWRCTL) == 4 and h.dcdc_state(0) == DC_ST['on']
dc_model_ok(h)
h = dc_boot('probe_host_dc2_m1', jtag=0)  # P2: mode 1, TI idle with the DC/DC on
ack_loop(h, 181000000)
i0 = h.app_stat(1)
ack_loop(h, 200000000)
assert h.reg(PWRCTL) == 4 and h.app_stat(1) > i0 and h.stat(19) == 0 and held_by(h) == (1, 0)
dc_model_ok(h)
h = dc_boot('probe_host_dc2_m2', jtag=0)  # P3: mode 2, linked standby with PWRCTL kept, until the sniff revert
ack_loop(h, 181000000)
stby = {}
for t in range(182, 200):
    ack_loop(h, t * 1000000)
    stby.update((r['seq'], r) for r in pm_records(h.journal()) if r['kind'] == PM_KIND['stby'] and r['evf'] & 0x80)
stby = {s: r for s, r in stby.items() if r['rtc'] > 181 * SEC}  # (the enable is at 180.0..180.6 s)
assert len(stby) >= 100 and all(r['pwr'] & 7 == 4 for r in stby.values()), len(stby)
answer_once(h, pl.sleep(PROBE_ID))
assert h.reg(PWRCTL) == 0 and h.dcdc_state(2) == DC_OFF['sniff']
assert h.run_to(h.time_us() // 1000 + 1000) == HALT['none']
last = [r for r in pm_records(h.journal()) if r['kind'] == PM_KIND['stby']][-1]
assert last['pwr'] & 7 == 0, last
dc_model_ok(h, wdt=False)
h = dc_boot('probe_host_dc2_prod')  # P4: the field build: no log, the journal words
ack_loop(h, 200000000)
assert h.stat(14) == 0 and dc_att(dc_words(h.journal())[0]) == dict(att=DC_ATT['open'], dry=0, why=0, boot=1, at_s=180)
assert h.reg(PWRCTL) == 4 and h.run_to(260000) == HALT['none']
assert dc_att(dc_words(h.journal())[0])['why'] == DC_OFF['link'] and h.stat(14) == 0 and h.reg(PWRCTL) == 0
dc_model_ok(h, wdt=False)
print('PASS: DC/DC with the power modes: mode 0 (window held, no constraint change), mode 1 (TI idle with PWRCTL 0x4, fed), '
      'mode 2 (%d linked standbys with PWRCTL 0x4 kept, LDO again at the sniff); the field build: no UART byte, the '
      'journal words open, then closed by link.' % len(stby))

# -- DC-X1: end to end with the bootloader's trial cap (every app runs as slot A, as in F5) --


def dc_trial_cap(fault, src_vddr=None, module='probe_host_dc2_l10n'):
    """A never-confirm trial image with the controller (lease 10 s, E = 600 s) in slot A, the confirmed image in slot B:
    bootloader, then the application, up to 4 boots, an ACK in every window. fault: no inductor; src_vddr: the reset
    source the VDDR loss reads (None: SRAM lost and src 0). Returns (bit-2 rises, gate lines, journal, flash)."""
    flash = bytearray(0x20000)
    flash[mk.SLOT_BASE[0]:mk.SLOT_BASE[0] + len(img[0])] = with_state(img[0], seq=2, pending=0)
    flash[mk.SLOT_BASE[1]:mk.SLOT_BASE[1] + len(img[1])] = with_state(img[1], seq=1, confirmed=0)
    jnl, src, rises, gates = None, 0, 0, []
    for k in range(4):
        bl = Host(module, flash=[(0, flash)])
        assert bl.halts('boot_main') == HALT['handoff']
        flash = bytearray(bl.flash(0, 0x20000))
        if k == 3:
            assert bl.stat(13) == mk.SLOT_BASE[1] + 0x100, hex(bl.stat(13))
            break
        assert bl.stat(13) == mk.SLOT_BASE[0] + 0x100
        a = Host(module, flash=[(0, flash)], noinit=jnl)
        a.set_reg(RESETCTL, src << 1)
        a.set_jtag_pd(0)
        if fault:
            a.set_dcdc_fault(1, 0)
        a.app_init()
        halt = expect_reset(a, ack_loop, a, 700000000)
        rises += a.stat(44)
        gates.append(lines_of(a.log(), b'dcdc: allowed') + lines_of(a.log(), b'dcdc: refused'))
        if halt == HALT['vddr_loss']:
            assert 180.0 <= a.time_us() / 1e6 <= 180.6
            src, jnl = (src_vddr, a.journal()) if src_vddr is not None else (0, None)
        else:
            assert halt == HALT['sysreset'] and a.time_us() // 1000000 == 600 and jnl_header(a.journal())['cause'] == CAUSE['trial_end']
            src, jnl = 6, a.journal()
        flash = bytearray(a.flash(0, 0x20000))
    return rises, [g[0][g[0].index(b'] ') + 2:] for g in gates], jnl, flash


rises, gates, _, _ = dc_trial_cap(False)  # (A) healthy: on at 180 s, off at 190 s, the trial end at 600 s, 3 times
assert rises == 3 and gates == [b'dcdc: allowed (power-on, cold journal)'] + [allowed_line(6, b'boot %d at 180 s, closed: lease' % b)
                                                                              for b in (1, 2)], gates
for src_vddr, why in ((4, b'reset src 4 VDDR loss; open attempt from boot 1 at 180 s'),  # (B) no inductor, reads src 4
                      (1, b'open attempt from boot 1 at 180 s: reset while on')):  # (C) reads src 1
    rises, gates, jnl, flash = dc_trial_cap(True, src_vddr)
    assert rises == 1 and gates == [b'dcdc: allowed (power-on, cold journal)', b'dcdc: refused (' + why + DC_REFUSED,
                                    b'dcdc: refused (failure record from boot 2: ' +
                                    (b'reset src 4 VDDR loss' if src_vddr == 4 else b'open attempt') + DC_REFUSED], gates
    # The final journal and flash, the host application as slot A (the failed image's slot, its header unchanged by
    # the rollback): the record still refuses it.
    h = Host('probe_host_dc1', flash=[(0, flash)], noinit=jnl)
    h.set_reg(RESETCTL, 6 << 1)
    h.app_init()
    assert h.dcdc_state(0) == DC_ST['refused'] and h.dcdc_state(1) & 0x10, h.log()[-1500:]
rises, gates, _, _ = dc_trial_cap(True, None)  # (D) worst case: every reset reads a power-on with SRAM lost
assert rises == 3 and gates == [b'dcdc: allowed (power-on, cold journal)'] * 3, gates
print('PASS: DC/DC end to end with the trial cap (bootloader + application, a never-confirm image with the controller in '
      'slot A): healthy, 3 trial boots each on at 180 s and off by the lease, then the confirmed image; no inductor read as '
      'src 4 or 1 with SRAM kept: one VDDR loss, then refused (src 4 / open attempt, then the record) until the cap returns '
      'to slot B, and the record on that journal still refuses the failed image; every reset a power-on with SRAM '
      'lost: 3 VDDR losses, '
      'bounded by the trial cap (the residual risk).')


# ---- 12. D7: the DC/DC converter switched by the station (BOARD_DCDC_REMOTE, protocol 6) ------------------------
# The station-commanded controller of app/main.c on the host model: the probe never switches on by itself; the
# station's DCDC directive (queued into a reply window here) is accepted only with the gate open and every run-time
# condition met, the switch follows in the directive's own step, "no" (off) is applied in every state, a benign
# close re-arms and a failure refuses for the boot; the DC/DC block, its reports, the log and stats lines, the
# journal (station-commanded bit, close reason 14) and the F8 reverts, faults and invariants in this mode.
HOST_DR = (('probe_host_dr1', ['BOARD_DCDC_RUNTIME=1', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=0', 'BOARD_BOOT_HELLO_S=130']),
           ('probe_host_dr1_m2', ['BOARD_DCDC_RUNTIME=1', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=2', 'BOARD_BOOT_HELLO_S=120']),
           ('probe_host_dr2', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=2', 'BOARD_BOOT_HELLO_S=120']),
           ('probe_host_dr2_m0', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=0', NO_HELLO]),
           ('probe_host_dr2_keep', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=0', NO_HELLO,
                                    'BOARD_DCDC_KEEP_IN_SNIFF=1']),
           ('probe_host_dr2_cap', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_POWER_MODE=0', NO_HELLO,
                                   'BOARD_DCDC_LEASE_S=600']),
           ('probe_host_dr2_prod', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_BRINGUP=0', NO_HELLO]),
           ('probe_host_dr2_t300', ['BOARD_DCDC_RUNTIME=2', 'BOARD_DCDC_REMOTE=1', 'BOARD_TRIAL_CONFIRM_S=300', NO_HELLO]))
HOST_MODULES.update({name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_DR})
DR = 'probe_host_dr2_m0'
DC_ST['req'] = 5
DC_OFF['station'] = 14
DC_ATT_REMOTE = 8
DR_STATS_KEYS = STATS_KEYS + (b'stats pwr=', b'stats id=')
DR_ON = b'dcdc: on pwrctl=0x00000004 at %d s: reply 0 ms ago, vdds 3000 mV, image confirmed, station id %d, lease %s'


def dr_dir(h, dir_id, mode=1, lease=0, flags=0, args=None, limit_ms=3000):
    """A DCDC directive in the next reply window; steps until the probe has handled it. Returns (the event time of
    the step that handled it, 32-bit us; result; det)."""
    queue(h, pl.directive(PROBE_ID, 1, dir_id, pl.D_DCDC, pl.dcdc_args(mode, lease, flags) if args is None else args))
    end = h.time_us() + limit_ms * 1000
    while h.time_us() < end:
        t_ev = h.ev(5)
        h.app_step()
        st = h.awake_state(4)
        if st & 0xFF == dir_id and st >> 12 & 15 == pl.D_DCDC:
            return t_ev, st >> 8 & 15, st >> 16 & 0xFF
    raise AssertionError('DCDC directive %d not handled' % dir_id)


def dr_block(h):
    """The DC/DC block of the last frame with LINK_P_DCDC."""
    return pl.decode_dcdc(bytes(h.dcdc_block(i) for i in range(8)))


def dr_window(h):
    """Steps (an ACK in every window) up to and including the next reply window's frame and its ACK."""
    n = h.stat(31)
    while h.stat(31) == n:
        ack_step(h)
    ack_step(h)


def dr_snapshots(log):
    """[(time, {name: value})] of the stats snapshots of a station-commanded build: the F8 keys, then pwr= and id=."""
    groups = {}
    for l in lines_of(log, b'] stats '):
        groups.setdefault(l[1:l.index(b']')], []).append(l)
    out = []
    for t, ls in sorted(groups.items(), key=lambda kv: float(kv[0])):
        assert [l[l.index(b'] ') + 2:].split(b'=')[0] + b'=' for l in ls] == list(DR_STATS_KEYS), ls
        assert all(len(l) <= STATS_MAX for l in ls), ls
        out.append((float(t), {k.decode(): v.decode() for k, v in re.findall(rb'(\w+)=(\S+)', b' '.join(ls))}))
    return out


def dr_on(h, dir_id, at_us=190000000, lease=0, flags=0):
    """ACKs to at_us, then a station on: accepted and switched in the directive's step."""
    ack_loop(h, at_us)
    t, res, det = dr_dir(h, dir_id, 1, lease, flags)
    assert (res, det) == (pl.DR_ACCEPTED, 0) and h.dcdc_state(0) == DC_ST['on'], (res, det, h.dcdc_state(0))
    return t


# -- DR-T1: the options record, the boot lines, the block in the HELLO (REMOTE=0 builds unchanged) --
for module, opts, cfg in (
        ('probe_host_dr1', b'window=120000 mode=0 sim=0 dcdc=0/1 dcdc_remote=1 trial=0 hello=130 test_resets=0',
         b'dcdc: runtime=1 remote dry run (sets no PWRCTL bit), earliest at 180 s, lease cap none, keep_in_sniff allowed=0, '
         b'vdds_min=2400 mV'),
        ('probe_host_dr2', b'window=120000 mode=2 sim=0 dcdc=0/2 dcdc_remote=1 trial=0 hello=120 test_resets=0',
         b'dcdc: runtime=2 remote (station-commanded), earliest at 180 s, lease cap none, keep_in_sniff allowed=0, '
         b'vdds_min=2400 mV'),
        ('probe_host_dr2_cap', b'window=120000 mode=0 sim=0 dcdc=0/2 dcdc_remote=1 trial=0 test_resets=0',
         b'dcdc: runtime=2 remote (station-commanded), earliest at 180 s, lease cap 600 s, keep_in_sniff allowed=0, '
         b'vdds_min=2400 mV'),
        ('probe_host_dr2_keep', b'window=120000 mode=0 sim=0 dcdc=0/2 dcdc_remote=1 trial=0 test_resets=0',
         b'dcdc: runtime=2 remote (station-commanded), earliest at 180 s, lease cap none, keep_in_sniff allowed=1, '
         b'vdds_min=2400 mV')):
    log = dc_boot(module).log()
    assert line_of(log, b'opts: ') == b'opts: ' + opts + b' clockp_drop=0 jtag_pd_off=1 guard_ms=1037', (module, log)
    ls = [l[l.index(b'] ') + 2:] for l in log.split(b'\r\n') if l]
    i = [k for k, l in enumerate(ls) if l.startswith(b'opts: ')][0]
    assert ls[i + 1] == cfg and ls[i + 2] == b'dcdc: allowed (power-on, cold journal)', (module, ls[i:i + 3])
h = dc_boot(DR)
h.app_step()  # the boot HELLO: tail + block (WAIT, uptime, 180 s to go), L 35
assert h.tx_type(0) == pl.HELLO and h.tx_len(0) == 35 and h.stat(47) == 1, (h.tx_len(0), h.stat(47))
assert dr_block(h) == dict(state=pl.DCS_WAIT, dry=False, wait=pl.DCW_UPTIME, close=0, refusal=0, attempt=0, flags=0, src=0,
                           on_s=0, left=180, length=8), dr_block(h)
assert h.tail_byte(4) == pl.P_BOOT | pl.P_RXQ | pl.P_DCDC
ack_loop(h, 20000000)
answer_once(h, pl.ack(PROBE_ID, rflags=pl.R_RXQ))  # tail + RX quality + block: L 52, the block last
n0 = h.stat(2)
dr_window(h)
lens = [h.tx_len(i) for i in range(n0, h.stat(2))]
assert 52 in lens and h.stat(40) == 1 and h.rxq_byte(0) == 1 and dr_block(h)['state'] == pl.DCS_WAIT, lens
assert dr_block(h)['left'] <= 180 - 20, dr_block(h)
g = dc_boot('probe_host_dc2')  # F8 and RUNTIME=0 builds: no flag, no block, the version 17 lengths (HELLO L 27)
g.app_step()
assert g.tx_len(0) == 27 and g.stat(47) == 0 and g.tail_byte(4) == pl.P_BOOT | pl.P_RXQ
g = boot_host('probe_host')
g.app_step()
assert g.tx_len(0) == 27 and g.stat(47) == 0
print('PASS: D7 options record (dcdc=0/1 and 0/2 with dcdc_remote=1) and the remote boot lines (earliest time, lease cap, '
      'keep_in_sniff permission) before the gate; the HELLO carries LINK_P_DCDC and the block (WAIT, uptime, 180 s to go; '
      'L 35), with the RX quality block L 52 (block last); F8 and RUNTIME=0 builds keep the version 17 frames.')

# -- DR-T2, T3: nothing before the earliest time, READY reported once, inert without a directive --
h = dc_boot(DR)
ack_loop(h, 95000000)
t, res, det = dr_dir(h, 1)
assert (res, det) == (pl.DR_BUSY, pl.DCW_UPTIME) and h.stat(41) == 0 and h.dcdc_state(0) == DC_ST['armed']
assert re.fullmatch(rb'dcdc: station on id=1: busy \(uptime 9[56] s < 180 s\)', dc_line(h.log(), b'station on id=1')[1])
n_tail = h.stat(31)
tails = {}
ack_loop(h, 181000000, every=lambda g: tails.setdefault(g.stat(31), g.time_us()))
rep = sorted(t for n, t in tails.items() if n > n_tail and t >= 150000000)
assert len(rep) >= 1 and 180000000 <= rep[0] <= 180600000 and len([t for t in rep if t < 181000000]) == 1, rep
assert dr_block(h)['state'] == pl.DCS_READY and dr_block(h)['left'] == 0 and h.dcdc_state(14) == 0
ack_loop(h, 1800000000)  # 30 minutes: never a PWRCTL change without a directive (the inert default)
assert h.stat(41) == 0 and h.dcdc_state(0) == DC_ST['armed'] and h.dcdc_state(12) == 0 and not lines_of(h.log(), b'dcdc: on ')
sn = dr_snapshots(h.log())
assert sn[0][1]['st'] == 'wait' and sn[-1][1]['st'] == 'arm' and {x['pwr'] for _, x in sn} == {'LDO'}, sn[:2]
assert sn[-1][1]['id'] == '0' and sn[-1][1]['n'] == '0' and sn[-1][1]['close'] == '-'
dc_model_ok(h)
print('PASS: D7 inert: an on before 180 s is BUSY/uptime (logged, no PWRCTL change); at 180 s the block turns READY and '
      'exactly one tailed heartbeat reports it within 0.6 s; 30 simulated minutes linked without a directive: no PWRCTL '
      'change (stats st=wait, then arm, pwr=LDO).')

# -- DR-T4: the station's on: accepted, switched in the directive's own step --
h = dc_boot(DR)
ack_loop(h, 190000000)
t_ev, res, det = dr_dir(h, 5)
assert (res, det) == (pl.DR_ACCEPTED, 0) and h.reg(PWRCTL) == 4 and h.dcdc_state(0) == DC_ST['on']
ch = pwr_changes(h)
assert len(ch) == 1 and (ch[0]['old'], ch[0]['new'], ch[0]['synced'], ch[0]['busy']) == (0, 4, 1, 0), ch
assert (ch[0]['t_us'] - t_ev) % 2**32 < 1000, (ch[0]['t_us'], t_ev)  # in the step of the frame that carried it
d0 = dc_words(h.journal())[0]
assert dc_att(d0) == dict(att=DC_ATT['open'], dry=0, why=0, boot=1, at_s=190) and d0 & DC_ATT_REMOTE, hex(d0)
r = [x for x in dc_ring(h) if x['a'] == DC_EV['on']]
assert len(r) == 1 and r[0]['b'] == 4 and r[0]['pwr'] & 7 == 0, r  # the ring record before the store
dr_window(h)  # the forced window: tail (ACCEPTED, op 6) and the block ON, attempt 5
assert (h.tail_byte(5), h.tail_byte(6), h.tail_byte(7)) == (5, pl.D_DCDC << 4 | pl.DR_ACCEPTED, 0)
b = dr_block(h)
assert (b['state'], b['attempt'], b['flags'], b['dry']) == (pl.DCS_ON, 5, 0, False), b
log = h.log()
assert dc_line(log, b'dcdc: station on id=5')[1] == b'dcdc: station on id=5 lease none keep_in_sniff=0: accepted'
assert dc_line(log, b'dcdc: on ')[1] == DR_ON % (190, 5, b'none')
assert h.dcdc_state(9) == 5 and h.dcdc_state(12) == 1 and h.dcdc_state(10) == 0
dc_model_ok(h)
print('PASS: D7 on: ACCEPTED, PWRCTL 0x4 in the directive\'s step (< 1 ms after its frame, at an AON sync, radio idle), '
      'journal open with the station-commanded bit sealed and the ring record first, the forced window\'s tail '
      '(op 6 ACCEPTED) and block (ON, attempt 5), both log lines.')

# -- DR-T5: off ("no"), the gap, a second attempt; off while pending; off while off --
t_off, res, det = dr_dir(h, 6, 0)
assert (res, det) == (pl.DR_APPLIED, 0) and h.reg(PWRCTL) == 0 and h.dcdc_state(0) == DC_ST['armed']
fall = dc_falls(h)
assert len(fall) == 1 and (fall[0]['t_us'] - t_off) % 2**32 < 1000 and fall[0]['synced'] and not fall[0]['busy'], fall
d0 = dc_words(h.journal())[0]
assert dc_att(d0)['att'] == DC_ATT['closed'] and dc_att(d0)['why'] == DC_OFF['station'] and dc_words(h.journal())[1] == 0
assert h.dcdc_state(13) == DC_OFF['station']
dr_window(h)
b = dr_block(h)
assert (b['state'], b['wait'], b['close'], b['attempt']) == (pl.DCS_WAIT, pl.DCW_GAP, pl.DCO['station'], 5), b
t, res, det = dr_dir(h, 7)  # within 10 s of the off
assert (res, det) == (pl.DR_BUSY, pl.DCW_GAP) and h.reg(PWRCTL) == 0
ack_loop(h, h.time_us() + 11000000)
assert dr_block(h)['state'] == pl.DCS_READY
t, res, det = dr_dir(h, 8)
assert res == pl.DR_ACCEPTED and h.reg(PWRCTL) == 4 and h.dcdc_state(12) == 2 and h.dcdc_state(9) == 8
dr_dir(h, 9, 0)
t, res, det = dr_dir(h, 10, 0)  # off while off: applied, nothing changes
assert (res, det) == (pl.DR_APPLIED, 0) and h.stat(41) == 4
log = h.log()
assert dc_line(log, b'station off id=6')[1] == b'dcdc: station off id=6: was on'
assert dc_line(log, b'station off id=10')[1] == b'dcdc: station off id=10: already off'
assert re.fullmatch(rb'dcdc: station on id=7: busy \([0-9] s after the last switch, 10 s apart\)', dc_line(log, b'station on id=7')[1])
assert re.fullmatch(rb'dcdc: off reason=station pwrctl=0x00000000 after \d+ s, LDO until the next station request',
                    dc_texts(log, b'dcdc: off ')[0])
dc_model_ok(h)
# Off while pending: an accepted on whose step has a contact edge waiting stays REQ (no switch); the off cancels
# it; without one it lapses after 2 s (a closure held the reply steps).
ref = dc_boot(DR)
ack_loop(ref, 190000000)
t_ref = ref.time_us()
queue(ref, pl.directive(PROBE_ID, 1, 11, pl.D_DCDC, pl.dcdc_args()))
while not ref.stat(41):
    t_step = ref.time_us()
    ref.app_step()
for k in (0, 1):
    h = dc_boot(DR)
    h.set_edge_latency(0)
    ack_loop(h, 190000000)
    assert h.time_us() == t_ref
    queue(h, pl.directive(PROBE_ID, 1, 11, pl.D_DCDC, pl.dcdc_args()))
    while h.time_us() < t_step:
        h.app_step()
    h.contact_at(t_step, 1)
    h.contact_at(t_step + 3000000, 0)
    h.app_step()
    assert h.dcdc_state(0) == DC_ST['req'] and h.stat(41) == 0 and h.dcdc_state(15) == 1, (h.dcdc_state(0), h.time_us())
    if k == 0:  # the off in the next CONTACT window: pending cancelled
        t, res, det = dr_dir(h, 12, 0)
        assert (res, det) == (pl.DR_APPLIED, 0) and h.dcdc_state(0) == DC_ST['armed'] and h.stat(41) == 0
        assert dc_line(h.log(), b'station off id=12')[1] == b'dcdc: station off id=12: was pending'
    else:  # nothing: the closure holds every reply step, the request lapses after 2 s
        ack_loop(h, t_step + 2600000)
        assert h.dcdc_state(0) == DC_ST['armed'] and h.stat(41) == 0
        assert dc_line(h.log(), b'lapsed')[1] == b'dcdc: station on id=11: lapsed (no quiet reply step in 2 s: mode TRIGGERED)'
print('PASS: D7 off: APPLIED with PWRCTL 0 in its step, close station (journal reason 14), the block WAIT/gap then READY '
      '10 s later (an on meanwhile BUSY/gap), a second attempt (n=2), off while off applied without a change; an '
      'accepted on held by a contact edge in its step stays pending: the off cancels it, without one it lapses after 2 s.')

# -- DR-T6: the lease, the cap, an on while on --
h = dc_boot(DR)
t0 = dr_on(h, 20, lease=10)
assert h.dcdc_state(10) == 10
dr_window(h)
assert dr_block(h)['flags'] == pl.DCB_LEASE
ack_loop(h, 205000000)
on, off = dc_rises(h)[0], dc_falls(h)
assert len(off) == 1 and abs(off[0]['t_us'] / 1e6 - on - 10.0) <= 0.2 and h.dcdc_state(13) == DC_OFF['lease'], (on, off)
h = dc_boot('probe_host_dr2_cap')
dr_on(h, 21)  # lease 0: the cap of 600 s applies
assert h.dcdc_state(10) == 600
ack_loop(h, 795000000)
on, off = dc_rises(h)[0], dc_falls(h)
assert len(off) == 1 and abs(off[0]['t_us'] / 1e6 - on - 600.0) <= 0.2 and h.dcdc_state(13) == DC_OFF['lease'], (on, off)
h = dc_boot('probe_host_dr2_cap')
dr_on(h, 22, lease=900)  # longer than the cap: the cap
assert h.dcdc_state(10) == 600
h = dc_boot(DR)
dr_on(h, 23, lease=30)
ack_loop(h, 210000000)
t, res, det = dr_dir(h, 24, 1, 30)  # again while on: accepted, the attempt moves to 24, the lease restarts now
assert (res, det) == (pl.DR_ACCEPTED, 0) and h.dcdc_state(9) == 24 and h.stat(41) == 1 and h.dcdc_state(12) == 1
assert re.fullmatch(rb'dcdc: station on id=24: already on \(attempt 23\), lease 30 s from now', dc_line(h.log(), b'station on id=24')[1])
ack_loop(h, 238000000)
assert h.dcdc_state(0) == DC_ST['on']  # 48 s after the switch, 28 s after the second on
ack_loop(h, 243000000)
assert h.dcdc_state(13) == DC_OFF['lease'] and 240.0 <= dc_falls(h)[0]['t_us'] / 1e6 <= 240.7, dc_falls(h)
dr_window(h)
assert dr_block(h)['attempt'] == 24 and dr_block(h)['close'] == pl.DCO['lease']
print('PASS: D7 lease: 10 s (closed at 10 s +- one step), the 600 s cap with lease 0 and with a longer lease, an on while on '
      'moves the attempt to its id and restarts the lease from its arrival.')

# -- DR-T7, T8: refusals, busy reasons, argument errors --
j0 = dc_boot(DR).journal()
for src in (2, 3, 4, 5):
    h = dc_boot(DR, noinit=j0, src=src)
    ack_loop(h, 190000000)
    t, res, det = dr_dir(h, 30)
    b = dr_block(h)
    assert (res, det) == (pl.DR_REFUSED, pl.DCR['src']) and h.stat(41) == 0, (src, res, det)
    assert (b['state'], b['refusal'], b['src'], b['flags']) == (pl.DCS_REFUSED, pl.DCR['src'], src, 0), (src, b)
    assert dc_line(h.log(), b'station on id=30')[1] == b'dcdc: station on id=30: refused (at boot: reset src %d %s)' % (src, DC_NAMES[src])
    assert dr_snapshots(h.log())[-1][1]['st'] == 'ref'
h = dc_boot(DR, noinit=jnl_with(j0, dcdc0=OPEN_180), src=1)  # an attempt left open
ack_loop(h, 190000000)
assert dr_dir(h, 31)[1:] == (pl.DR_REFUSED, pl.DCR['open'])
b = dr_block(h)
assert (b['state'], b['refusal'], b['src'], b['flags']) == (pl.DCS_REFUSED, pl.DCR['open'], 1, pl.DCB_OPEN_AT_BOOT), b
h = dc_boot(DR, noinit=j0, src=1, regs=((PWRCTL, 4),))  # DC/DC bits found set
ack_loop(h, 190000000)
assert dr_dir(h, 32)[1:] == (pl.DR_REFUSED, pl.DCR['pwrctl'])
rec_j = jnl_with(j0, dcdc1=DC_REF['vdds'] | 1 << 8 | dc_fp(dc_boot(DR)) << 16)  # a failure record of this image
h = dc_boot(DR, noinit=rec_j, src=1)
ack_loop(h, 190000000)
assert dr_dir(h, 33)[1:] == (pl.DR_REFUSED, pl.DCR['vdds'])
b = dr_block(h)
assert (b['state'], b['refusal'], b['flags']) == (pl.DCS_REFUSED, pl.DCR['vdds'], pl.DCB_REC), b
assert dc_line(h.log(), b'station on id=33')[1] == b'dcdc: station on id=33: refused (failure record from boot 1: vdds)'
h = dc_boot('probe_host_dr2_t300', image=trial_a)  # a trial image: busy until 10 s after its confirmation
ack_loop(h, 250000000)
assert dr_dir(h, 34)[1:] == (pl.DR_BUSY, pl.DCW_TRIAL) and dr_block(h)['wait'] == pl.DCW_TRIAL
ack_loop(h, 305000000)
assert h.awake_state(9) == 0 and dr_dir(h, 35)[1:] == (pl.DR_BUSY, pl.DCW_TRIAL)  # confirmed at 300 s: < 10 s ago
ack_loop(h, 312000000)
assert dr_dir(h, 36)[1:] == (pl.DR_ACCEPTED, 0) and h.reg(PWRCTL) == 4
assert dc_line(h.log(), b'station on id=34')[1] == b'dcdc: station on id=34: busy (trial image)'
h = dc_boot(DR, vdds=(2390, 2390))  # VDDS low (idle), then under TX load only
ack_loop(h, 190000000)
assert dr_dir(h, 37)[1:] == (pl.DR_BUSY, pl.DCW_VDDS) and dr_block(h)['wait'] == pl.DCW_VDDS
assert dc_line(h.log(), b'station on id=37')[1] == b'dcdc: station on id=37: busy (vdds %d mV < 2400 mV)' % mv(2390)
h.set_vdds(3000, 2350)
ack_loop(h, 200000000)
assert dr_dir(h, 38)[1:] == (pl.DR_BUSY, pl.DCW_VDDS) and h.stat(41) == 0
h = dc_boot(DR)  # a closure (and a RESET accepted meanwhile): the closure first
ack_loop(h, 191000000, closures=((190500000, 5000000),))
assert dr_dir(h, 39)[1:] == (pl.DR_BUSY, pl.DCW_MODE)
deliver(h, 40, pl.D_RESET)
assert dr_dir(h, 41)[1:] == (pl.DR_BUSY, pl.DCW_MODE) and h.stat(41) == 0
assert dc_line(h.log(), b'station on id=39')[1] == b'dcdc: station on id=39: busy (mode TRIGGERED)'
h = dc_boot(DR)  # OTA active
ack_loop(h, 190000000)
ota_offer(h)
ota_feed(h, 191000000)
assert h.mode() == 4 and dr_dir(h, 42)[1:] == (pl.DR_BUSY, pl.DCW_OTA) and h.stat(41) == 0
h = dc_boot(DR)  # argument errors
ack_loop(h, 190000000)
for k, (args, want) in enumerate(((pl.dcdc_args()[:3], (pl.DR_FORMAT, 0)), (pl.dcdc_args(2), (pl.DR_RANGE, 0)),
                                  (pl.dcdc_args(1, 2001), (pl.DR_RANGE, 1)), (pl.dcdc_args(1, 0, 2), (pl.DR_RANGE, 3)),
                                  (pl.dcdc_args(1, 0, 1), (pl.DR_UNSUPPORTED, pl.DU_BUILD)), (b'', (pl.DR_FORMAT, 0)),
                                  (b'\x00', (pl.DR_APPLIED, 0)))):
    assert dr_dir(h, 50 + k, args=args)[1:] == want, (k, args, want)
assert h.stat(41) == 0
log = h.log()
assert dc_line(log, b'station on id=50')[1] == b'dcdc: station on id=50: format (3 argument bytes, 4 needed)'
assert dc_line(log, b'station id=51')[1] == b'dcdc: station id=51: range (mode 2; 0 off, 1 on)'
assert dc_line(log, b'station on id=52')[1] == b'dcdc: station on id=52: range (lease 2001 s > 2000)'
assert dc_line(log, b'station on id=53')[1] == b'dcdc: station on id=53: range (flags 0x02)'
assert dc_line(log, b'station on id=54')[1] == b'dcdc: station on id=54: unsupported (keep_in_sniff not allowed by this build)'
assert dr_dir(h, 57, args=pl.dcdc_args(1, 0, 0) + b'\x99\x98')[1:] == (pl.DR_ACCEPTED, 0)  # longer arguments accepted
print('PASS: D7 refusals: the gate (reset src 2..5, an open attempt with OPEN_AT_BOOT, DC/DC bits set, the failure record '
      'with REC) answers REFUSED with its reason and the block says so; BUSY: a trial image (until 10 s after its '
      'confirmation), VDDS idle and under TX load, a closure (also with a RESET accepted), OTA; FORMAT (3 bytes, none), '
      'RANGE (mode 2, lease 2001, flag bit 1), keep_in_sniff UNSUPPORTED/BUILD, off with 1 byte, longer arguments.')

# -- DR-T9: failure closes refuse for the boot (and later boots) --
h = dc_boot(DR)
dr_on(h, 60)
ack_loop(h, 200000000)
h.set_vdds(2350, 2350)
ack_loop(h, 201000000)
h.set_vdds(3000, 3000)
assert h.dcdc_state(13) == DC_OFF['vdds'] and h.dcdc_state(0) == DC_ST['refused'] and h.dcdc_state(16) == 1
assert dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['vdds']
assert re.fullmatch(rb'dcdc: off reason=vdds pwrctl=0x00000000 after (9|10) s, failure record written, refused for this boot',
                    dc_line(h.log(), b'dcdc: off ')[1]), dc_line(h.log(), b'dcdc: off ')
assert dr_dir(h, 61)[1:] == (pl.DR_REFUSED, pl.DCR['vdds'])
assert dc_line(h.log(), b'station on id=61')[1] == b'dcdc: station on id=61: refused (failed in this boot: vdds)'
ack_loop(h, 262000000)
b = dr_block(h)
assert (b['state'], b['refusal'], b['close'], b['attempt']) == (pl.DCS_REFUSED, pl.DCR['vdds'], pl.DCO['vdds'], 60), b
assert dr_snapshots(h.log())[-1][1]['st'] == 'fail' and dr_snapshots(h.log())[-1][1]['close'] == 'vdds'
g = dc_boot(DR, noinit=h.journal(), src=1)
assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 1: vdds' + DC_REFUSED
h = dc_boot(DR)  # 3 rf errors
dr_on(h, 62)
h.set_rf_fault(2, 3)
ack_loop(h, 193000000)
assert h.dcdc_state(13) == DC_OFF['rf'] and h.dcdc_state(0) == DC_ST['refused']
h = dc_boot(DR)  # readback: the set does not take
ack_loop(h, 190000000)
h.set_dcdc_fault(3, 0)
t, res, det = dr_dir(h, 63)
assert res == pl.DR_ACCEPTED and h.dcdc_state(13) == DC_OFF['readback'] and h.dcdc_state(0) == DC_ST['refused'] and h.stat(41) == 0
h = dc_boot(DR)  # stuck: the clear does not take (the station's off): planned reset, refused at the next boot
dr_on(h, 64)
h.set_dcdc_fault(2, 0)
assert expect_reset(h, dr_dir, h, 65, 0) == HALT['sysreset']
hd = jnl_header(h.journal())
assert (hd['cause'], dc_rec(hd['dcdc1'])['ref']) == (CAUSE['dcdc_stuck'], DC_REF['stuck'])
g = dc_boot(DR, noinit=h.journal(), src=6)
assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 1: stuck' + DC_REFUSED
h = dc_boot(DR)  # no inductor: the switch resets (VDDR loss) with the attempt open; refused at the next boot
ack_loop(h, 190000000)
h.set_dcdc_fault(1, 0)
assert expect_reset(h, dr_dir, h, 66) == HALT['vddr_loss']
d0 = dc_words(h.journal())[0]
assert dc_att(d0)['att'] == DC_ATT['open'] and d0 & DC_ATT_REMOTE
g = dc_boot(DR, noinit=h.journal(), src=4)
ack_loop(g, 2000000)
b = dr_block(g)
assert (b['state'], b['refusal'], b['src'], b['flags']) == (pl.DCS_REFUSED, pl.DCR['src'], 4, pl.DCB_OPEN_AT_BOOT), b
assert line_of(g.log(), b'dcdc: refused') == (b'dcdc: refused (reset src 4 VDDR loss; open attempt from boot 1 at 190 s' +
                                               DC_REFUSED)
h = dc_boot(DR)  # lost (DCDC_ACTIVE cleared outside the controller): a failure in this mode, recorded as unexpected
dr_on(h, 67)
ack_loop(h, 200000000)
h.set_reg(PWRCTL, 0)
ack_loop(h, 201000000)
assert h.dcdc_state(13) == DC_OFF['lost'] and h.dcdc_state(0) == DC_ST['refused'] and h.dcdc_state(16) == 1
assert dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['unexpected']
assert re.fullmatch(rb'dcdc: off reason=lost pwrctl=0x00000000 after (9|10) s \(DCDC_ACTIVE cleared outside the controller\), '
                    rb'failure record written, refused for this boot', dc_line(h.log(), b'dcdc: off ')[1]), dc_line(h.log(), b'dcdc: off ')
assert dr_dir(h, 68)[1:] == (pl.DR_REFUSED, pl.DCR['unexpected'])
dr_window(h)
b = dr_block(h)
assert (b['state'], b['refusal'], b['close'], b['attempt']) == (pl.DCS_REFUSED, pl.DCR['unexpected'], pl.DCO['lost'], 67), b
g = dc_boot(DR, noinit=h.journal(), src=1)
assert line_of(g.log(), b'dcdc: refused') == b'dcdc: refused (failure record from boot 1: unexpected' + DC_REFUSED
print('PASS: D7 failure closes: VDDS low (record, REFUSED for the boot, stats st=fail close=vdds, the next on REFUSED '
      'vdds, the next boot refused by the record), 3 rf errors, readback, a converter that does not switch off at the '
      'station\'s off (planned reset dcdc-stuck, refused after it), no inductor (VDDR loss with the attempt open: the '
      'next boot refuses src 4 with OPEN_AT_BOOT), lost (DCDC_ACTIVE cleared outside the controller: record '
      'unexpected, REFUSED for the boot and by the record after it).')

# -- DR-T10..T13: link, sniff (and keep), RESET, OTA while on --
h = dc_boot(DR)  # no reply for 5 s: link, benign on the probe (armed again after the gap)
dr_on(h, 70)
ack_loop(h, 195000000)
assert h.run_to(201500000 // 1000) == HALT['none']
assert h.dcdc_state(13) == DC_OFF['link'] and h.dcdc_state(0) == DC_ST['armed'] and h.dcdc_state(16) == 0
assert re.fullmatch(rb'dcdc: off reason=link pwrctl=0x00000000 after \d+ s, LDO until the next station request',
                    dc_line(h.log(), b'dcdc: off ')[1])
h = dc_boot(DR)  # the station's SLEEP: off (sniff) before the first sniff sleep
dr_on(h, 71)
answer_once(h, pl.sleep(PROBE_ID))
assert h.dcdc_state(13) == DC_OFF['sniff'] and h.reg(PWRCTL) == 0
recs = pm_records(h.journal())
offs = [r for r in recs if r['kind'] == PM_KIND['dcdc'] and r['a'] == DC_EV['off'] | DC_OFF['sniff'] << 8]
assert len(offs) == 1 and not [r for r in recs if r['kind'] == PM_KIND['sleep'] and r['seq'] < offs[0]['seq'] and r['a'] >= 59000000]
h = dc_boot('probe_host_dr2_keep')  # keep_in_sniff: on through sniff; the VDDS trigger still applies there
dr_on(h, 72, flags=1)
assert h.dcdc_state(11) == 1
answer_once(h, pl.sleep(PROBE_ID))
assert h.run_to(h.time_us() // 1000 + 70000) == HALT['none'] and h.mode() == 0 and h.reg(PWRCTL) == 4
h.set_vdds(2300, 2300)
assert h.run_to(h.time_us() // 1000 + 70000) == HALT['none'] and h.dcdc_state(13) == DC_OFF['vdds'] and h.reg(PWRCTL) == 0
h = dc_boot(DR)  # the station's RESET while on: close reboot before the reset; the next boot is allowed
dr_on(h, 73)
assert expect_reset(h, deliver, h, 74, pl.D_RESET) == HALT['sysreset']
assert dc_att(dc_words(h.journal())[0])['why'] == DC_OFF['reboot']
g = dc_boot(DR, noinit=h.journal(), src=6)
assert line_of(g.log(), b'dcdc: allowed') == allowed_line(6, b'boot 1 at 190 s, closed: reboot')
h = dc_boot(DR)  # an OTA offer while on: off (ota) before the first erase
dr_on(h, 75)
e0 = h.stat(4)
ota_offer(h)
ota_feed(h, h.time_us() + 1000000)
off = dc_falls(h)
assert len(off) == 1 and off[0]['erases'] == e0 and h.stat(4) > e0 and h.dcdc_state(13) == DC_OFF['ota'], off
dc_model_ok(h)
print('PASS: D7 reverts: no reply for 5 s (link, benign on the probe: armed again), the station\'s SLEEP (sniff before the '
      'first sniff sleep), keep_in_sniff (on through a sniff period, the VDDS trigger still acts), the station\'s RESET '
      '(close reboot, the next boot allowed), an OTA offer (off before the first erase).')

# -- DR-T14: the dry run --
h = dc_boot('probe_host_dr1')
ack_loop(h, 190000000)
t, res, det = dr_dir(h, 80)
assert res == pl.DR_ACCEPTED and h.dcdc_state(0) == DC_ST['on'] and h.stat(41) == 0
dr_window(h)
b = dr_block(h)
assert (b['state'], b['dry'], b['attempt']) == (pl.DCS_ON, True, 80), b
dr_dir(h, 81, 0)
log = h.log()
assert dc_line(log, b'would enable')[1] == (b'dcdc: would enable at 190 s (dry run): up 190 >= 180 s, reply 0 ms ago, vdds 3000 '
                                            b'mV, image confirmed, no OTA, no reboot pending, radio idle, station id 80, lease none')
assert re.fullmatch(rb'dcdc: would revert reason=station after \d+ s \(dry run\), LDO until the next station request',
                    dc_line(log, b'would revert')[1])
assert h.stat(41) == 0 and h.stat(44) == 0 and dc_att(dc_words(h.journal())[0])['dry'] == 1
for linked in (False, True):  # power mode 2: the schedule of the RUNTIME=0 build up to the earliest time and without a
    runs = []                  # directive (the boot lines move it; the longer tailed frames carry the block)
    for module in ('probe_host_hello120', 'probe_host_dr1_m2'):
        g = dc_boot(module, jtag=0)
        if linked:
            ack_loop(g, 170000000)
        assert g.run_to(170000) == HALT['none']
        runs.append(([g.tx_type(i) for i in range(g.stat(2))], [g.rx_window(i) for i in range(g.stat(26))], g))
    (tx0, rx0, _), (tx1, rx1, g) = runs
    n, k = min(len(tx0), len(tx1)), min(len(rx0), len(rx1))  # (the end at 170 s may cut one frame)
    assert tx0[:n] == tx1[:n] and rx0[:k] == rx1[:k] and abs(len(tx0) - len(tx1)) <= 1 and g.stat(41) == 0, linked
print('PASS: D7 dry run: accepted and virtually on (block ON with the dry bit), "would enable ... station id 80" and '
      '"would revert reason=station" lines, the journal\'s dry bit, never a PWRCTL change; power mode 2 keeps the '
      'TX/RX schedule of the RUNTIME=0 build, with and without a station.')

# -- DR-T15, T16: the stats lines, the widest one, the field build --
h = dc_boot(DR)
dr_on(h, 90, at_us=200000000)
ack_loop(h, 245000000)
sn = dr_snapshots(h.log())
x = snap_at(sn, 240)
assert (x['pwr'], x['st'], x['id'], x['n'], x['close']) == ('DCA', 'on', '90', '1', '-'), x
dr_dir(h, 91, 0)
ack_loop(h, 305000000)
x = snap_at(dr_snapshots(h.log()), 300)
assert (x['pwr'], x['st'], x['id'], x['n'], x['close']) == ('LDO', 'arm', '90', '1', 'station'), x
h.dcdc_preload(999999)
ack_loop(h, 363000000)  # the widest F8 line (st=arm) with on_s 999999 and the id line
assert int(dr_snapshots(h.log())[-1][1]['on_s']) >= 999999, dr_snapshots(h.log())[-1]
h = dc_boot('probe_host_dr2_prod')  # the field build: no log, the journal, the block
ack_loop(h, 190000000)
assert dr_dir(h, 92)[1:] == (pl.DR_ACCEPTED, 0) and h.reg(PWRCTL) == 4 and h.stat(14) == 0
assert dc_words(h.journal())[0] & DC_ATT_REMOTE and h.run_to(260000) == HALT['none']
assert h.dcdc_state(13) == DC_OFF['link'] and h.reg(PWRCTL) == 0 and h.stat(14) == 0
dc_model_ok(h, wdt=False)
h = dc_boot('probe_host_dr2', jtag=0)  # power mode 2 (the field mode): linked standby with PWRCTL kept until the off
dr_on(h, 93)
stby = {}
for t in range(192, 200):
    ack_loop(h, t * 1000000)
    stby.update((r['seq'], r) for r in pm_records(h.journal()) if r['kind'] == PM_KIND['stby'] and r['evf'] & 0x80)
stby = {s: r for s, r in stby.items() if r['rtc'] > 191 * SEC}
assert len(stby) >= 40 and all(r['pwr'] & 7 == 4 for r in stby.values()), len(stby)
dr_dir(h, 94, 0)
assert h.reg(PWRCTL) == 0
dc_model_ok(h, wdt=False)
print('PASS: D7 stats: pwr=DCA st=on id=90 n=1 close=-, then pwr=LDO st=arm close=station, every line at most %d characters '
      '(also with 999999 s on); the field build (no UART byte, the journal\'s station bit, link revert); power mode 2: '
      '%d linked standbys with PWRCTL 0x4 kept until the station\'s off; the model invariants (every change at an AON '
      'sync, none while the radio runs, DCDC_EN never set, no watchdog reset) in every D7 run.' % (STATS_MAX, len(stby)))

# -- DR-T17: the end of a stay-awake hold, a pending on cancelled by a flash write or a planned reboot, an unexpected
#    bit while pending, no report for a closure --
h = dc_boot('probe_host_dr2')  # power mode 2: within 10 s of the end of an AWAKE (before and after it): busy, awake
ack_loop(h, 190000000)
t_aw, res = deliver(h, 100, pl.D_AWAKE, bytes([1]))  # 10 s
assert res == pl.D_AWAKE << 4 | pl.DR_APPLIED and h.awake_state(0), res
ack_loop(h, t_aw + 1000000)
assert h.awake_state(1) and h.dcdc_state(14) == pl.DCW_AWAKE, (h.awake_state(1), h.dcdc_state(14))
assert dr_dir(h, 101)[1:] == (pl.DR_BUSY, pl.DCW_AWAKE) and h.stat(41) == 0
assert re.fullmatch(rb'dcdc: station on id=101: busy \(stay-awake end [0-9] s away, 10 s apart\)',
                    dc_line(h.log(), b'station on id=101')[1]), dc_line(h.log(), b'station on id=101')
ack_loop(h, t_aw + 15000000)  # the hold ended about 5 s ago
assert not h.awake_state(1) and dr_dir(h, 102)[1:] == (pl.DR_BUSY, pl.DCW_AWAKE) and h.stat(41) == 0
ack_loop(h, t_aw + 21000000)
assert dr_dir(h, 103)[1:] == (pl.DR_ACCEPTED, 0) and h.reg(PWRCTL) == 4
dc_model_ok(h, wdt=False)
ref = dc_boot(DR)  # a pending on: accepted in a step with a contact edge waiting (as in DR-T5)
ack_loop(ref, 190000000)
t_ref = ref.time_us()
queue(ref, pl.directive(PROBE_ID, 1, 11, pl.D_DCDC, pl.dcdc_args()))
while not ref.stat(41):
    t_step = ref.time_us()
    ref.app_step()


def dr_pending():
    h = dc_boot(DR)
    h.set_edge_latency(0)
    ack_loop(h, 190000000)
    assert h.time_us() == t_ref
    queue(h, pl.directive(PROBE_ID, 1, 11, pl.D_DCDC, pl.dcdc_args()))
    while h.time_us() < t_step:
        h.app_step()
    h.contact_at(t_step, 1)
    h.contact_at(t_step + 3000000, 0)
    h.app_step()
    assert h.dcdc_state(0) == DC_ST['req'] and h.dcdc_state(15) == 1, (h.dcdc_state(0), h.time_us())
    return h


h = dr_pending()  # a flash write (inside the core step of an OTA_DATA, here called directly): cancelled
assert h.flash_erase(mk.SLOT_BASE[1]) == 0 and h.dcdc_state(0) == DC_ST['armed'] and h.dcdc_state(15) == 0
ack_loop(h, t_step + 4000000)
assert dc_line(h.log(), b'cancelled')[1] == b'dcdc: station on id=11: cancelled (flash write)' and h.stat(41) == 0
h = dr_pending()  # a planned reboot (the station's RESET): cancelled before the reset
assert expect_reset(h, h.reboot_with, 2) == HALT['sysreset']
assert h.dcdc_state(0) == DC_ST['armed'] and h.dcdc_state(15) == 0 and h.stat(41) == 0
assert dc_line(h.log(), b'cancelled')[1] == b'dcdc: station on id=11: cancelled (reboot)'
h = dr_pending()  # a DC/DC bit set while pending: unexpected, cleared, refused for the boot, never switched
h.set_reg(PWRCTL, 4)
h.app_step()
assert h.dcdc_state(0) == DC_ST['refused'] and h.dcdc_state(16) == 1 and h.reg(PWRCTL) == 0, (h.dcdc_state(0), h.reg(PWRCTL))
assert dc_rec(dc_words(h.journal())[1])['ref'] == DC_REF['unexpected']
ack_loop(h, t_step + 4000000)
assert h.reg(PWRCTL) == 0 and not [c for c in pwr_changes(h) if c['new'] & 4]
h = dc_boot(DR)  # closures on a READY probe: WAIT/mode is no report (no tailed heartbeat after the releases)
ack_loop(h, 190000000)
assert dr_block(h)['state'] == pl.DCS_READY
n_tail = h.stat(31)
ack_loop(h, 230000000, closures=((195000000, 300000), (200000000, 2000000), (212000000, 300000)))
assert h.stat(31) == n_tail and h.stat(2) > 0, (h.stat(31), n_tail)
assert dr_dir(h, 104)[1:] == (pl.DR_ACCEPTED, 0)
dr_window(h)
assert h.stat(31) == n_tail + 1 and dr_block(h)['state'] == pl.DCS_ON
print('PASS: D7 review cases: power mode 2, an AWAKE ending within 10 s: BUSY/awake (block wait awake, logged), still '
      '5 s after its end, accepted 11 s after it; a pending on cancelled by a flash write and by a planned reboot (log '
      'lines, no switch); a DC/DC bit set while pending: unexpected, refused for the boot, never on; three closures on a '
      'READY probe report nothing (no tailed heartbeat), the next tail comes with the directive\'s result.')
