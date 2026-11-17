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


_PROBE_BODY = {
    HELLO: ('<BBHIBbB', ('flags', 'trig', 'battery', 'fw', 'reset', 'rssi', 'proto')),
    HEARTBEAT: ('<BBHb', ('flags', 'trig', 'battery', 'rssi')),
    TRIGGERED: ('<BBHB', ('flags', 'trig', 'age', 'burst')),
    RELEASED: ('<BBHBH', ('flags', 'trig', 'closed_ms', 'repeat', 'age')),  # protocol 3: + age_us
    OTA_RESULT: ('<BBI', ('flags', 'status', 'fw')),
}


def decode(f):
    """Decodes a probe -> station frame; asserts length, CRC and body size."""
    f = bytes(f)
    n = f[0]
    assert 8 <= n <= 60 and len(f) == n + 1, f.hex()
    assert crc16(f[:n - 1]) == (f[n - 1] << 8 | f[n]), 'bad CRC ' + f.hex()
    m = {'type': f[1], 'id': struct.unpack_from('<I', f, 2)[0], 'seq': f[6]}
    body = f[7:n - 1]
    if f[1] == OTA_REQ:
        assert len(body) == 9
        m.update(flags=body[0], slot=body[1], offset=body[2] | body[3] << 8 | body[4] << 16,
                 fw=struct.unpack_from('<I', body, 5)[0])
    else:
        fmt, names = _PROBE_BODY[f[1]]
        assert len(body) == struct.calcsize(fmt), (f[1], len(body))
        m.update(zip(names, struct.unpack(fmt, body)))
    return m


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
