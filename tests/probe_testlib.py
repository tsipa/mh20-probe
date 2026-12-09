"""Reference helpers for the CC1310 probe tests: CRCs, link frames, firmware images and
update bundles. Written from docs/probe-link.md independently of LinkProtocol.h and
ProbeImageFormat.h, so the C code is checked against a second implementation."""
import struct
import zlib

# ---- Link frames ------------------------------------------------------------------------
HELLO, HEARTBEAT, TRIGGERED, RELEASED, OTA_REQ, OTA_RESULT = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
WAKE, ACK, SLEEP, OTA_OFFER, OTA_DATA, OTA_ABORT = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86
F_CONTACT, F_TRIAL, F_SLOT_B, F_LOWBAT, F_ACKWIN, F_LINKED, F_OTA = 1, 2, 4, 8, 16, 32, 64
F_RFLAGS = 128  # protocol 2 probes: accept longer bodies (ACK reply flags), set in every frame
OTA_OK, OTA_CRC, OTA_HEADER, OTA_FLASH, OTA_TIMEOUT, OTA_SAME, OTA_BUSY, OTA_SLOT = range(8)
BROADCAST = 0xFFFFFFFF
RSSI_NONE = -128
US_PER_BYTE = 160


def crc16(data):
    """CRC-16/CCITT-FALSE."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data):
    return zlib.crc32(bytes(data)) & 0xFFFFFFFF


def airtime(frame):
    """Preamble (4) + sync (4) + length byte + L bytes, 160 us per byte."""
    return (9 + frame[0]) * US_PER_BYTE


def frame(kind, ident, seq, body):
    f = bytes([6 + len(body) + 2, kind]) + struct.pack('<IB', ident, seq & 0xFF) + bytes(body)
    c = crc16(f)
    return f + bytes([c >> 8, c & 0xFF])


def wake(target, seq=0):
    return frame(WAKE, target, seq, [1 if target == BROADCAST else 0])


R_SERVICE = 0x01  # ACK reply flag: the station's Wi-Fi service mode is on


def ack(target, seq=0, rssi=-60, ack_seq=0, rflags=None):
    """ACK body: rssi, ack_seq (2 bytes); with rflags given, the third byte (protocol 2)."""
    body = struct.pack('<bB', rssi, ack_seq) + (bytes([rflags]) if rflags is not None else b'')
    return frame(ACK, target, seq, body)


def sleep(target, seq=0, reason=0):
    return frame(SLEEP, target, seq, [reason])


def offer(target, slot, version, size, body_crc, seq=0):
    return frame(OTA_OFFER, target, seq, struct.pack('<BIII', slot, version, size, body_crc))


def data(target, offset, chunk, seq=0):
    return frame(OTA_DATA, target, seq, struct.pack('<I', offset)[:3] + bytes(chunk))


def abort(target, seq=0, reason=0):
    return frame(OTA_ABORT, target, seq, [reason])


# ---- Protocol 4: status tail, DIRECTIVE, remote parameters (docs/probe-link.md) ---------------
PROTO = 6
DIRECTIVE = 0x87
R_QUERY = 0x02  # ACK reply flag: "send your status tail"
R_RXQ = 0x04    # ACK reply flag (protocol 5): "send your RX quality block"
D_CONFIG, D_DEFAULTS, D_RESET, D_AWAKE, D_SIM, D_DCDC = 1, 2, 3, 4, 5, 6
DR_NONE, DR_APPLIED, DR_ACCEPTED, DR_BUSY, DR_RANGE, DR_FORMAT, DR_UNSUPPORTED, DR_REFUSED = range(8)
DU_OP, DU_LAYOUT, DU_BUILD = 0, 1, 2
SRC_DEFAULTS, SRC_PROBATION, SRC_CONFIRMED = 0, 1, 2
RV_NONE, RV_LINK_LOST, RV_LINK_TIMEOUT, RV_SLEEP, RV_DEFAULTS = range(5)
P_CHECKIN, P_BOOT, P_AWAKE, P_SIM, P_RXQ, P_DCDC = 1, 2, 4, 8, 16, 32  # P_RXQ: protocol 5, in every tail; P_DCDC: 6
SIM_RESUME, SIM_STOP = 0xFE, 0xFF
CFG_LAYOUT, CFG_DEFAULT, PROBATION_US = 1, 0xFFFF, 10_000_000
AWAKE_UNIT_S, AWAKE_MAX_UNITS = 10, 180
TAIL_LEN = 8
# Parameter table, layout 1: (name, unit, default, min, max, zero_ok, scale, probe_config_t word).
CFG = (
    ('link_timeout', 's', 30, 5, 300, False, 1_000_000, 7),
    ('trigger_burst', 'frames', 5, 2, 5, False, 1, 8),
    ('release_debounce', 'ms', 2, 1, 10, False, 1000, 11),
    ('release_repeats', 'frames', 3, 1, 5, False, 1, 12),
    ('led_period', 'ms', 1000, 200, 10000, False, 1000, 14),
    ('led_closed_period', 'ms', 200, 100, 2000, False, 1000, 15),
    ('battery_period', 's', 60, 10, 1800, False, 1_000_000, 16),
    ('service_blink_period', 'ms', 200, 100, 2000, True, 1000, 18),
    ('service_blink_time', 's', 120, 10, 1800, True, 1_000_000, 19),
)
CFG_INDEX = {c[0]: i for i, c in enumerate(CFG)}


def cfg_value_ok(i, v):
    _, _, _, lo, hi, zero_ok, _, _ = CFG[i]
    return v == CFG_DEFAULT or (v == 0 and zero_ok) or lo <= v <= hi


def cfg_block(gen=0, layout=CFG_LAYOUT, **fields):
    """CONFIG argument: layout, gen, 9 x u16 LE (unnamed fields 0xFFFF = the probe's default)."""
    vals = [CFG_DEFAULT] * len(CFG)
    for k, v in fields.items():
        vals[CFG_INDEX[k]] = v
    return bytes([layout, gen]) + struct.pack('<9H', *vals)


def cfg_id(block):
    """CRC-16 over the 20-byte block; 0 is reserved for "the compiled defaults"."""
    c = crc16(bytes(block[:20]))
    return c or 1


def tail(layout=CFG_LAYOUT, cfg_id=0, src=SRC_DEFAULTS, reason=RV_NONE, pflags=0, dir_id=0, op=0, res=0, det=0):
    return bytes([layout]) + struct.pack('<H', cfg_id) + bytes([src | reason << 2, pflags, dir_id,
                                                                (op & 15) << 4 | res, det])


# ---- Protocol 5: RX quality block (docs/probe-link.md), 23 bytes after the status tail ----------
RXQ_LEN, RXQ_LAYOUT, RXQ_GAP_UNIT_US = 23, 1, 10_000
RXQ_FMT = '<BBHHHHbbbbHHBBBBB'
RXQ_NAMES = ('layout', 'rseq', 'win', 'ok', 'bad', 'silent', 'rssi_min', 'rssi_avg', 'rssi_max', 'bad_rssi', 'gap',
             'gap_boot', 'losses', 'checkins', 'links', 'snf', 'snf_bad')
assert struct.calcsize(RXQ_FMT) == RXQ_LEN


def rxq(layout=RXQ_LAYOUT, rseq=0, win=0, ok=0, bad=0, silent=0, rssi_min=RSSI_NONE, rssi_avg=RSSI_NONE,
        rssi_max=RSSI_NONE, bad_rssi=RSSI_NONE, gap=0, gap_boot=0, losses=0, checkins=0, links=0, snf=0, snf_bad=0):
    """The block's bytes (counters wrap as on the probe)."""
    return struct.pack(RXQ_FMT, layout, rseq & 0xFF, win & 0xFFFF, ok & 0xFFFF, bad & 0xFFFF, silent & 0xFFFF, rssi_min,
                       rssi_avg, rssi_max, bad_rssi, gap, gap_boot, losses & 0xFF, checkins & 0xFF, links & 0xFF, snf,
                       snf_bad)


def decode_rxq(b):
    return dict(zip(RXQ_NAMES, struct.unpack(RXQ_FMT, bytes(b[:RXQ_LEN]))))


# ---- Protocol 6: the DC/DC block (docs/probe-link.md), the last bytes of a frame with the tail and P_DCDC ----
DCDC_LEN, DCDC_LEASE_MAX = 8, 2000
DCS_REFUSED, DCS_WAIT, DCS_READY, DCS_PENDING, DCS_ON = 1, 2, 3, 4, 5
DCW_UPTIME, DCW_TRIAL, DCW_VDDS, DCW_MODE, DCW_REBOOT, DCW_OTA, DCW_GAP, DCW_AWAKE = range(1, 9)
DCO = {n: i + 1 for i, n in enumerate('lease link sniff vdds rf ota flash reboot trial readback unexpected lost stuck '
                                      'station'.split())}
DCR = {n: i + 1 for i, n in enumerate('src lost open pwrctl vdds rf readback unexpected stuck'.split())}
DCB_OPEN_AT_BOOT, DCB_REC, DCB_KEEP, DCB_LEASE = 1, 2, 4, 8


def dcdc_block(state=DCS_WAIT, wait=0, close=0, refusal=0, attempt=0, flags=0, src=0, on_s=0, left=0, dry=False, length=DCDC_LEN):
    """The block's bytes (wait only in WAIT, refusal only in REFUSED, as the encoder writes them); length > 8: a
    later version's longer block (extra bytes 0xEE before the length byte)."""
    b = bytes([(state & 7) | (8 if dry else 0) | ((wait & 15) << 4 if state == DCS_WAIT else 0),
               (close & 15) | ((refusal & 15) << 4 if state == DCS_REFUSED else 0), attempt & 0xFF,
               (flags & 15) | (src & 15) << 4]) + struct.pack('<H', on_s) + bytes([left & 0xFF])
    return b + b'\xee' * (length - DCDC_LEN) + bytes([length])


def decode_dcdc(b):
    b = bytes(b)
    return dict(state=b[0] & 7, dry=bool(b[0] & 8), wait=b[0] >> 4, close=b[1] & 15, refusal=b[1] >> 4, attempt=b[2],
                flags=b[3] & 15, src=b[3] >> 4, on_s=struct.unpack_from('<H', b, 4)[0], left=b[6], length=b[-1])


def dcdc_args(mode=1, lease=0, flags=0):
    """DCDC directive arguments: mode, lease_s u16 LE, flags."""
    return bytes([mode]) + struct.pack('<H', lease) + bytes([flags])


def crc_fix_reference(f):
    """The single flipped bit that makes the entry f valid, found by brute force (every bit of every
    byte flipped in turn, the length byte included): byte << 3 | bit, 'ok', or None (no single bit,
    or more than one position)."""
    f = bytes(f)

    def valid(g):
        n = g[0]
        return 8 <= n <= 60 and len(g) >= n + 1 and crc16(g[:n - 1]) == (g[n - 1] << 8 | g[n])
    if valid(f):
        return 'ok'
    hits = []
    for i in range(len(f)):
        for b in range(8):
            g = bytearray(f)
            g[i] ^= 1 << b
            if valid(bytes(g)) and (i != 0 or g[0] + 1 <= len(f)):
                hits.append(i << 3 | b)
    return hits[0] if len(hits) == 1 else None


def hello(ident, seq=0, flags=F_RFLAGS | F_ACKWIN, trig=0, battery=3000, fw=0x01000001, reset=0, rssi=RSSI_NONE,
          proto=PROTO, tail_bytes=None):
    body = struct.pack('<BBHIBbB', flags, trig, battery, fw, reset, rssi, proto) + (tail_bytes or b'')
    return frame(HELLO, ident, seq, body)


def heartbeat(ident, seq=0, flags=F_RFLAGS, trig=0, battery=3000, rssi=-60, tail_bytes=None):
    return frame(HEARTBEAT, ident, seq, struct.pack('<BBHb', flags, trig, battery, rssi) + (tail_bytes or b''))


def directive(target, seq=0, dir_id=1, op=D_CONFIG, args=b''):
    return frame(DIRECTIVE, target, seq, bytes([dir_id, op]) + bytes(args))


encode_directive = directive


_PROBE_BODY = {
    HELLO: ('<BBHIBbB', ('flags', 'trig', 'battery', 'fw', 'reset', 'rssi', 'proto')),
    HEARTBEAT: ('<BBHb', ('flags', 'trig', 'battery', 'rssi')),
    TRIGGERED: ('<BBHB', ('flags', 'trig', 'age', 'burst')),
    RELEASED: ('<BBHBH', ('flags', 'trig', 'closed_ms', 'repeat', 'age')),  # protocol 3: + age_us
    OTA_RESULT: ('<BBI', ('flags', 'status', 'fw')),
}
_TAIL_NAMES = ('layout', 'cfg_id', 'cfg_state', 'pflags', 'dir_id', 'dir_res', 'dir_det')


def decode(f):
    """Decodes a probe -> station frame; asserts length, CRC and body size (HELLO and HEARTBEAT
    exactly the minimum, the minimum plus the 8-byte status tail (has_tail, tail fields), or that
    plus the 23-byte RX quality block (has_rxq, rxq fields)); with P_DCDC in the tail the DC/DC
    block must end the body (has_dcdc, dcdc fields, its length byte checked)."""
    f = bytes(f)
    n = f[0]
    assert 8 <= n <= 60 and len(f) == n + 1, f.hex()
    assert crc16(f[:n - 1]) == (f[n - 1] << 8 | f[n]), 'bad CRC ' + f.hex()
    m = {'type': f[1], 'id': struct.unpack_from('<I', f, 2)[0], 'seq': f[6], 'has_tail': False, 'has_rxq': False,
         'has_dcdc': False}
    body = f[7:n - 1]
    if f[1] == OTA_REQ:
        assert len(body) == 9
        m.update(flags=body[0], slot=body[1], offset=body[2] | body[3] << 8 | body[4] << 16,
                 fw=struct.unpack_from('<I', body, 5)[0])
    else:
        fmt, names = _PROBE_BODY[f[1]]
        size = struct.calcsize(fmt)
        if f[1] in (HELLO, HEARTBEAT) and len(body) >= size + TAIL_LEN and body[size + 4] & P_DCDC:
            k = body[-1]
            assert DCDC_LEN <= k < RXQ_LEN and len(body) - k >= size + TAIL_LEN, body.hex()
            m.update(has_dcdc=True, dcdc=decode_dcdc(body[-k:]))
            body = body[:-k]
        if f[1] in (HELLO, HEARTBEAT) and len(body) == size + TAIL_LEN + RXQ_LEN:
            m.update(has_rxq=True, rxq=decode_rxq(body[size + TAIL_LEN:]))
            assert m['rxq']['layout'] == RXQ_LAYOUT, m
            body = body[:size + TAIL_LEN]
        if f[1] in (HELLO, HEARTBEAT) and len(body) == size + TAIL_LEN:
            t = body[size:]
            m.update(has_tail=True, tail=dict(zip(_TAIL_NAMES, struct.unpack('<BHBBBBB', t))))
            m['tail'].update(src=t[3] & 3, reason=t[3] >> 2 & 7, op=t[6] >> 4, res=t[6] & 15)
            body = body[:size]
        assert len(body) == size, (f[1], len(body))
        m.update(zip(names, struct.unpack(fmt, body)))
    return m


def decode_station(f):
    """Station -> probe frame: type, id, seq and, for a DIRECTIVE, dir_id, op and its args."""
    f = bytes(f)
    n = f[0]
    assert 8 <= n <= 60 and len(f) == n + 1 and crc16(f[:n - 1]) == (f[n - 1] << 8 | f[n]), f.hex()
    m = {'type': f[1], 'id': struct.unpack_from('<I', f, 2)[0], 'seq': f[6], 'body': f[7:n - 1]}
    if f[1] == DIRECTIVE:
        b = m['body']
        assert len(b) >= 2
        m.update(dir_id=b[0], op=b[1], data=bytes(b[2:]))
    return m


# Pinned vectors (docs/probe-link.md): the CRC check value and one config ID.
assert crc16(b'123456789') == 0x29B1
assert cfg_block(link_timeout=60, trigger_burst=3) == bytes.fromhex('01003c000300') + b'\xff' * 14
assert cfg_id(cfg_block(link_timeout=60, trigger_burst=3)) == 0x47E5, hex(cfg_id(cfg_block(link_timeout=60, trigger_burst=3)))


# ---- Images and bundles -------------------------------------------------------------------
FLASH_SIZE, SECTOR = 0x20000, 0x1000
SLOT_BASE = (0x2000, 0x10000)
SLOT_SIZE, HEADER_SIZE = 0xE000, 0x100
IMG_MAGIC, BUNDLE_MAGIC = 0x4950484D, 0x4250484D
OFF_SEQ, OFF_PENDING, OFF_TRIAL, OFF_CONFIRMED, OFF_REJECTED = 0x40, 0x44, 0x48, 0x4C, 0x50


def make_image(slot, version, body, build_time=1767225600, build_id=b'probe-test'):
    """Header + body exactly as mkimage.py writes it (state words erased)."""
    h = bytearray(b'\xff' * HEADER_SIZE)
    struct.pack_into('<IHBBIIIII', h, 0, IMG_MAGIC, 1, slot, 0xFF, version, len(body), crc32(body),
                     SLOT_BASE[slot] + HEADER_SIZE, build_time)
    h[0x1C:0x2C] = build_id.ljust(16, b'\0')[:16]
    struct.pack_into('<I', h, 0x2C, crc32(h[:0x2C]))
    return bytes(h) + bytes(body)


def set_state(image, seq=None, pending=False, confirmed=False, trials=0, rejected=False):
    """Returns the image with its state words programmed as the probe/bootloader would."""
    img = bytearray(image)
    if seq is not None:
        struct.pack_into('<I', img, OFF_SEQ, seq)
    if pending:
        struct.pack_into('<I', img, OFF_PENDING, 0)
    struct.pack_into('<I', img, OFF_TRIAL, 0xFFFFFFFF & ~((1 << trials) - 1))
    if confirmed:
        struct.pack_into('<I', img, OFF_CONFIRMED, 0)
    if rejected:
        struct.pack_into('<I', img, OFF_REJECTED, 0)
    return bytes(img)


def body(size, seed=1):
    """Deterministic pseudo-random body starting with a plausible vector table."""
    x = seed * 2654435761 & 0xFFFFFFFF
    out = bytearray()
    while len(out) < size:
        x = (x * 1103515245 + 12345) & 0xFFFFFFFF
        out.append(x >> 16 & 0xFF)
    out[0:8] = struct.pack('<II', 0x20005000, 0x2101 | 1)[:min(8, size)]
    return bytes(out[:size])


def make_bundle(version, body_a, body_b, build_id=b'probe-test'):
    imgs = [make_image(0, version, body_a, build_id=build_id), make_image(1, version, body_b, build_id=build_id)]
    off_a = 64
    off_b = (off_a + len(imgs[0]) + 15) & ~15
    out = bytearray(64)
    struct.pack_into('<IHHI', out, 0, BUNDLE_MAGIC, 1, 2, version)
    struct.pack_into('<II', out, 0x0C, off_a, off_b)
    struct.pack_into('<II', out, 0x14, len(imgs[0]), len(imgs[1]))
    struct.pack_into('<II', out, 0x1C, crc32(imgs[0]), crc32(imgs[1]))
    out[0x24:0x3C] = b'\xff' * 0x18
    struct.pack_into('<I', out, 0x3C, crc32(out[:0x3C]))
    out += imgs[0]
    out += b'\xff' * (off_b - len(out))
    out += imgs[1]
    return bytes(out)


def reseal_bundle(b):
    """Recomputes the bundle header CRC after a test edited the header."""
    b = bytearray(b)
    struct.pack_into('<I', b, 0x3C, crc32(b[:0x3C]))
    return bytes(b)


def reseal_header(img):
    img = bytearray(img)
    struct.pack_into('<I', img, 0x2C, crc32(img[:0x2C]))
    return bytes(img)
