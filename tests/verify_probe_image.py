"""Check firmware/station/ProbeImageFormat.h: CRC check values, header and image checks,
pimg_select_boot against a reference model written from the documented rules, and the
station update bundle parser with good and corrupted bundles."""
from pathlib import Path
import itertools
import random
import struct
import sys
import wasmtime

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_testlib as pl  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
engine = wasmtime.Engine()
store = wasmtime.Store(engine)
e = wasmtime.Instance(store, wasmtime.Module.from_file(engine, str(ROOT/'build/tests/probe_image.wasm')), []).exports(store)
mem = e['memory']
ERASED = 0xFFFFFFFF
NONE, NORMAL, TRIAL, FALLBACK = range(4)
BODY_MAX = pl.SLOT_SIZE - pl.HEADER_SIZE


def call(name, *args):
    return e[name](store, *args) & 0xFFFFFFFF


def put(data, off=0):
    mem.write(store, bytes(data), call('buf_ptr') + off)


# ---- CRCs ------------------------------------------------------------------------------
put(b'123456789')
assert call('crc32', 0, 0, 9) == 0xCBF43926 and call('crc16', 0, 9) == 0x29B1
assert call('crc32', 0, 0, 0) == 0 and call('crc16', 0, 0) == 0xFFFF
rng = random.Random(7)
blob = bytes(rng.randrange(256) for _ in range(3000))
put(blob)
for n in (1, 2, 15, 16, 17, 255, 256, 1000, 3000):
    assert call('crc32', 0, 0, n) == pl.crc32(blob[:n]) and call('crc16', 0, n) == pl.crc16(blob[:n]), n
for split in (0, 1, 7, 1500, 2999, 3000):  # streamable: crc(a + b) == crc(crc(a), b)
    assert call('crc32', call('crc32', 0, 0, split), split, 3000 - split) == pl.crc32(blob)
print('PASS: CRC-32 (zlib) and CRC-16/CCITT-FALSE check values, random data and streaming.')

# ---- Header and image checks ------------------------------------------------------------
assert [call('slot_base', s) for s in (0, 1)] == list(pl.SLOT_BASE) and call('other_slot', 0) == 1 and call('other_slot', 1) == 0


def field(img, fmt, off, value, reseal=True):
    img = bytearray(img)
    struct.pack_into(fmt, img, off, value)
    return pl.reseal_header(img) if reseal else bytes(img)


def ok(img, slot):
    put(img)
    return call('header_ok', 0, slot), call('image_ok', 0, slot)


for slot in (0, 1):
    body = pl.body(5000, slot)
    img = pl.make_image(slot, 0x00020001, body)
    assert ok(img, slot) == (1, 1) and ok(img, 1 - slot) == (0, 0)
    state = pl.set_state(img, seq=9, pending=True, confirmed=True, trials=2, rejected=True)
    assert ok(state, slot) == (1, 1)  # state words are outside the header CRC
    reserved = bytearray(img); reserved[0x30:0x40] = b'\0' * 16; reserved[0x60:0x100] = b'\x55' * 0xA0
    assert ok(reserved, slot) == (1, 1)
    bad_crc = bytearray(img); bad_crc[0x2C] ^= 0x80
    assert ok(bad_crc, slot) == (0, 0)
    for off in range(0x2C):  # any header byte change without resealing breaks the CRC
        x = bytearray(img); x[off] ^= 0x01
        assert ok(x, slot)[0] == 0, off
    for fmt, off, value in (('<I', 0, 0x4950484E), ('<H', 4, 2), ('<B', 6, 1 - slot),
                            ('<I', 0x14, pl.SLOT_BASE[slot]), ('<I', 0x14, pl.SLOT_BASE[slot] + 0x101),
                            ('<I', 0x0C, 7), ('<I', 0x0C, BODY_MAX + 1), ('<I', 0x0C, 0xFFFFFFFF)):
        assert ok(field(img, fmt, off, value), slot)[0] == 0, (fmt, off, value)
    for size in (8, 5000, BODY_MAX):
        x = field(img, '<I', 0x0C, size)
        assert ok(x, slot)[0] == 1
    x = field(img, '<I', 0x0C, 4999)  # header fine, body CRC over a different length
    assert ok(x, slot) == (1, 0)
    flip = bytearray(img); flip[pl.HEADER_SIZE + 4321] ^= 4
    assert ok(flip, slot) == (1, 0)
    assert ok(field(img, '<I', 0x10, pl.crc32(body) ^ 1), slot) == (1, 0)
    assert ok(field(img, '<B', 7, 0x00), slot) == (1, 1)  # reserved flags byte is not checked
    full = pl.make_image(slot, 1, pl.body(BODY_MAX, 3))
    assert ok(full, slot) == (1, 1)
    put(state)
    want = [pl.IMG_MAGIC, 1, slot, 0xFF, 0x00020001, 5000, pl.crc32(body), pl.SLOT_BASE[slot] + 0x100, 1767225600,
            *struct.unpack('<4I', b'probe-test'.ljust(16, b'\0')), pl.crc32(state[:0x2C]), 9, 0, 0xFFFFFFFC, 0, 0]
    assert [call('parse_field', 0, i) for i in range(19)] == want
print('PASS: pimg_header_ok / pimg_image_ok / pimg_parse: every field, CRCs, size limits, state words.')

# ---- Boot selection ------------------------------------------------------------------------
assert [call('trials_used', w) for w in (ERASED, 0xFFFFFFFE, 0xFFFFFFFC, 0xFFFFFFF8, 0xFFFFFFEF, 0xFFFFFF00, 0)] == \
    [0, 1, 2, 3, 1, 8, 8]
assert [call('seq_valid', w) for w in (ERASED, 0, 1, 0xFFFFFFFE)] == [0, 0, 1, 1]
assert [call('is_set', w) for w in (0, 1, 0x0000FFFF, ERASED)] == [1, 0, 0, 0]


def hdr(seq=ERASED, pending=ERASED, trial=ERASED, confirmed=ERASED, rejected=ERASED):
    h = bytearray(b'\xff' * pl.HEADER_SIZE)
    struct.pack_into('<5I', h, pl.OFF_SEQ, seq, pending, trial, confirmed, rejected)
    return dict(seq=seq, pending=pending, trial=trial, confirmed=confirmed, rejected=rejected, raw=bytes(h))


def select(va, a, vb, b):
    put(a['raw'] + b['raw'])
    r = call('select', int(va), int(vb))
    return r & 0xFF, r >> 8 & 0xFF, r >> 16 & 0xFF


def model(valid, h):
    """The documented rules (ProbeImageFormat.h, docs/probe-link.md), written declaratively."""
    def used(t):
        return sum(1 for i in range(8) if not t >> i & 1)

    def best(slots):  # highest valid seq wins; a valid seq beats an invalid one; A on a tie
        def key(s):
            v = h[s]['seq'] not in (0, ERASED)
            return (v, h[s]['seq'] if v else 0, -s)
        return max(slots, key=key) if slots else None
    alive = [s for s in (0, 1) if valid[s] and h[s]['rejected'] == ERASED]
    trialable = [s for s in alive if h[s]['pending'] == 0 and h[s]['confirmed'] != 0]
    exhausted = [s for s in trialable if used(h[s]['trial']) >= 3]
    reject = exhausted[-1] if exhausted else 0xFF
    s = best([s for s in trialable if s not in exhausted])
    if s is not None:
        return TRIAL, s, reject
    s = best([s for s in alive if s != reject and h[s]['confirmed'] == 0])
    if s is not None:
        return NORMAL, s, reject
    s = best([s for s in alive if s != reject]) if any(s != reject for s in alive) else best([s for s in (0, 1) if valid[s]])
    return (FALLBACK, s, reject) if s is not None else (NONE, 0, reject)


conf = lambda seq: hdr(seq=seq, confirmed=0)  # noqa: E731
pend = lambda seq, trials=0, **kw: hdr(seq=seq, pending=0, trial=ERASED & ~((1 << trials) - 1), **kw)  # noqa: E731
erased = hdr()
cases = [
    ('nothing valid', (0, erased, 0, erased), (NONE, 0, 0xFF)),
    ('only A', (1, conf(1), 0, erased), (NORMAL, 0, 0xFF)),
    ('only B', (0, erased, 1, conf(1)), (NORMAL, 1, 0xFF)),
    ('higher seq wins', (1, conf(1), 1, conf(2)), (NORMAL, 1, 0xFF)),
    ('higher seq wins (A)', (1, conf(5), 1, conf(2)), (NORMAL, 0, 0xFF)),
    ('seq 0 is invalid', (1, conf(0), 1, conf(1)), (NORMAL, 1, 0xFF)),
    ('erased seq is invalid', (1, conf(3), 1, conf(ERASED)), (NORMAL, 0, 0xFF)),
    ('equal seq: A', (1, conf(4), 1, conf(4)), (NORMAL, 0, 0xFF)),
    ('new image: trial', (1, conf(1), 1, pend(2)), (TRIAL, 1, 0xFF)),
    ('second trial', (1, conf(1), 1, pend(2, 1)), (TRIAL, 1, 0xFF)),
    ('third trial', (1, conf(1), 1, pend(2, 2)), (TRIAL, 1, 0xFF)),
    ('trials used up', (1, conf(1), 1, pend(2, 3)), (NORMAL, 0, 1)),
    ('trial bits beyond 2 count', (1, conf(1), 1, pend(2, 8)), (NORMAL, 0, 1)),
    ('trial even with lower seq', (1, conf(9), 1, pend(2)), (TRIAL, 1, 0xFF)),
    ('rejected never trials', (1, conf(1), 1, pend(2, rejected=0)), (NORMAL, 0, 0xFF)),
    ('one cleared rejected bit counts', (1, conf(1), 1, pend(2, rejected=0xFFFFFFFE)), (NORMAL, 0, 0xFF)),
    ('invalid pending image', (1, conf(1), 0, pend(2)), (NORMAL, 0, 0xFF)),
    ('half-written pending', (1, conf(1), 1, hdr(seq=2, pending=0x0000FFFF)), (NORMAL, 0, 0xFF)),
    ('pending and confirmed', (1, conf(1), 1, pend(2, 1, confirmed=0)), (NORMAL, 1, 0xFF)),
    ('half-written confirm', (1, conf(1), 1, pend(2, 1, confirmed=0xFFFF0000)), (TRIAL, 1, 0xFF)),
    ('both pending: newest', (1, pend(3), 1, pend(4)), (TRIAL, 1, 0xFF)),
    ('both pending: valid seq', (1, pend(3), 1, pend(ERASED)), (TRIAL, 0, 0xFF)),
    ('both pending, B used up', (1, pend(3), 1, pend(4, 3)), (TRIAL, 0, 1)),
    ('no confirmed: highest seq', (1, hdr(seq=3), 1, hdr(seq=4)), (FALLBACK, 1, 0xFF)),
    ('no confirmed: tie -> A', (1, hdr(seq=4), 1, hdr(seq=4)), (FALLBACK, 0, 0xFF)),
    ('no confirmed, no seq', (1, hdr(), 1, hdr()), (FALLBACK, 0, 0xFF)),
    ('non-rejected first', (1, hdr(seq=9, rejected=0), 1, hdr(seq=1)), (FALLBACK, 1, 0xFF)),
    ('only rejected left', (1, hdr(seq=9, rejected=0), 0, erased), (FALLBACK, 0, 0xFF)),
    ('confirmed but rejected', (1, hdr(seq=2, confirmed=0, rejected=0), 1, hdr(seq=1)), (FALLBACK, 1, 0xFF)),
    ('used up and alone', (0, erased, 1, pend(2, 3)), (FALLBACK, 1, 1)),
    ('used up beside unconfirmed', (1, hdr(seq=1), 1, pend(2, 3)), (FALLBACK, 0, 1)),
]
for name, (va, a, vb, b), want in cases:
    assert select(va, a, vb, b) == want == model((va, vb), (a, b)), (name, select(va, a, vb, b), want)

# Exhaustive over a grid of states, then random words including partial writes.
grid = [hdr(seq, p, t, c, r) for seq in (ERASED, 1, 2) for p in (ERASED, 0) for t in (ERASED, 0xFFFFFFFC, 0xFFFFFFF8)
        for c in (ERASED, 0) for r in (ERASED, 0)]
n = 0
for (va, a), (vb, b) in itertools.product(itertools.product((0, 1), grid), repeat=2):
    assert select(va, a, vb, b) == model((va, vb), (a, b)), (va, a, vb, b)
    n += 1
words = (ERASED, 0, 0x0000FFFF, 0xFFFF0000, 0xFFFFFFFE, 0xFFFFFFFC, 0xFFFFFFF8, 0xFFFFFF7F, 1, 2, 3)
for _ in range(20000):
    a = hdr(*(rng.choice(words) for _ in range(5)))
    b = hdr(*(rng.choice(words) for _ in range(5)))
    va, vb = rng.random() < 0.8, rng.random() < 0.8
    assert select(va, a, vb, b) == model((va, vb), (a, b)), (va, a, vb, b)
print('PASS: pimg_select_boot: %d named cases, %d grid pairs and 20000 random pairs match the rules.' % (len(cases), n))

# ---- Update bundle -----------------------------------------------------------------------
version = 0x00030007
body_a, body_b = pl.body(9001, 11), pl.body(9001, 12)
good = pl.make_bundle(version, body_a, body_b)


def parse(b, n=None):
    put(b)
    return call('bundle_parse', len(b) if n is None else n)


assert parse(good) == 1 and call('bundle_images_ok') == 1
img_a, img_b = pl.make_image(0, version, body_a), pl.make_image(1, version, body_b)
off_b = (64 + len(img_a) + 15) & ~15
assert [call('bundle_field', i) for i in range(7)] == [version, 64, off_b, len(img_a), len(img_b), pl.crc32(img_a), pl.crc32(img_b)]
assert good[64:64 + len(img_a)] == img_a and good[off_b:] == img_b and off_b % 16 == 0
assert parse(good + b'\0' * 100) == 1  # trailing bytes are ignored
assert parse(good, len(good) - 1) == 0 and parse(good[:63], 63) == 0 and parse(good, 0) == 0


def edit(fmt, off, value, reseal=True):
    b = bytearray(good)
    struct.pack_into(fmt, b, off, value)
    return pl.reseal_bundle(b) if reseal else bytes(b)


bad = {
    'magic': edit('<I', 0, 0x4250484E), 'version': edit('<H', 4, 2), 'count': edit('<H', 6, 1),
    'header crc': edit('<I', 0x3C, 0, reseal=False), 'unsealed edit': edit('<I', 8, version + 1, reseal=False),
    'fw differs from images': edit('<I', 8, version + 1), 'offset A unaligned': edit('<I', 0x0C, 72),
    'offset A in header': edit('<I', 0x0C, 48), 'offset B past end': edit('<I', 0x10, len(good) + 16),
    'size A too small': edit('<I', 0x14, 256 + 7), 'size B too big': edit('<I', 0x18, pl.SLOT_SIZE + 1),
    'size B past end': edit('<I', 0x18, len(img_b) + 16), 'size A != header': edit('<I', 0x14, len(img_a) - 1),
    'slots swapped': pl.reseal_bundle(struct.pack('<II', off_b, 64).join([good[:0x0C], good[0x14:]])),
}
for name, b in bad.items():
    assert parse(b) == 0, name
other = pl.make_bundle(version, body_a, body_b)
mixed = bytearray(other)
mixed[off_b:] = pl.make_image(1, version + 1, body_b)  # image B from another build
assert parse(bytes(mixed)) == 0
corrupt = bytearray(good); corrupt[64 + 300] ^= 1  # body byte of image A
assert parse(bytes(corrupt)) == 1 and call('bundle_images_ok') == 0
# Bundle CRC updated to the corrupted image: the image's own body CRC still catches it.
patched = bytearray(corrupt)
struct.pack_into('<I', patched, 0x1C, pl.crc32(patched[64:64 + len(img_a)]))
assert parse(pl.reseal_bundle(patched)) == 1 and call('bundle_images_ok') == 0
corrupt_b = bytearray(good); corrupt_b[-1] ^= 0x80
assert parse(bytes(corrupt_b)) == 1 and call('bundle_images_ok') == 0
big = pl.make_bundle(version, pl.body(BODY_MAX, 1), pl.body(BODY_MAX, 2))
assert len(big) <= call('buf_size') and parse(big) == 1 and call('bundle_images_ok') == 1
print('PASS: pbundle_parse / pbundle_images_ok: good, maximum-size and %d corrupted bundles.' % (len(bad) + 4))
