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
"""
from pathlib import Path
import importlib.util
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
    out = ROOT / 'build/tests' / (name + '.wasm')
    if out.is_file() and out.stat().st_mtime >= max(p.stat().st_mtime for p in HOST_DEPS):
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
    return out


HOST_BUILDS = (('probe_host', []),
               ('probe_host_dbg', ['BOARD_DEBUG_UART=1', 'BOARD_EDGE_RTC_CAPTURE=0', 'BOARD_FAULT_HALT=1',
                                   'BOARD_LF_RCOSC=0', 'BOARD_DCDC=1', 'BOARD_CONTACT_NC=0']),
               ('probe_host_prod', ['BOARD_BRINGUP=0']))  # the build once bring-up mode is switched off
HOST_MODULES = {name: wasmtime.Module.from_file(engine, str(build_host(name, defs))) for name, defs in HOST_BUILDS}
# Fuel-limited instances for code that may loop without advancing model time (fault handler).
FUEL_CONFIG = wasmtime.Config()
FUEL_CONFIG.consume_fuel = True
FUEL_ENGINE = wasmtime.Engine(FUEL_CONFIG)
FUEL_MODULES = {}
HALT = dict(none=0, sysreset=1, wdt=2, deep_sleep=3, handoff=4, idle_forever=5, model=6, time_limit=7)
EV = dict(boot=0, wake=1, contact=2, tx_done=3, rx_frame=4, rx_timeout=5)
WDT_HZ = 48000000 // 32
PROBE_ID = 0x12345678


class Host:
    """One power-on of the probe: a fresh instance of the host model with the firmware."""

    def __init__(self, module='probe_host', flash=None, fuel=None):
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
        self.set_probe_id(PROBE_ID)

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
assert all(l.startswith(b'[') for l in lines) and len(lines) < 30, lines  # events only: no line per step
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

HOST_P4 = (('probe_host_noawake', ['BOARD_BRINGUP=0', 'BOARD_BOOT_AWAKE_MS=0']), ('probe_host_sim', ['BOARD_CONTACT_SIM=1']))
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