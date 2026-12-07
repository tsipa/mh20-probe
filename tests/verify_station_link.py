"""Station link logic: waking, pairing (by protocol), READY (also low under sleep and during an
update), contact rules, replies and their deadlines, the service flag in the ACK (2- and 3-byte
bodies, only to frames with RFLAGS: never to protocol 1 probes), tolerant decoding of longer bodies, the service gesture (contact held
60 s), commands, OTA server (also started from service mode), fixed-latency trips (also with
contact bounce), the late-trip error (READY low until 2 minutes after the release), touch-length
statistics, timer wrap, the
pairing save order (StationLink.h), probe bundle storage and the web upload's request state
(ProbeBundleStore.h).
Frames and bundles are built here independently from the C headers."""
from pathlib import Path
import json
import random
import struct
import zlib
import wasmtime

ROOT = Path(__file__).resolve().parents[1] / 'build/tests'
engine = wasmtime.Engine(); store = wasmtime.Store(engine)
inst = wasmtime.Instance(store, wasmtime.Module.from_file(engine, str(ROOT / 'station_link.wasm')), [])
e = inst.exports(store)
mem = e['memory']
def call(name, *args): return e[name](store, *args)
call('__wasm_call_ctors')

# ---- Protocol constants (docs/probe-link.md, LinkProtocol.h) ------------------------------
HELLO, HEARTBEAT, TRIGGERED, RELEASED, OTA_REQ, OTA_RESULT = 1, 2, 3, 4, 5, 6
WAKE, ACK, SLEEP, OTA_OFFER, OTA_DATA, OTA_ABORT = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86
CONTACT, TRIAL, SLOT_B, LOWBAT, ACKWIN, LINKED, OTA, RFLAGS = 1, 2, 4, 8, 16, 32, 64, 128
BROADCAST = 0xFFFFFFFF
US_PER_BYTE = 160
def airtime(L): return (4 + 4 + 1 + L) * US_PER_BYTE
WAKE_GAP, READY_TIMEOUT, REWAKE, TX_TIMEOUT = 3500, 350000, 1000000, 15000
CMD = dict(none=0, help=1, status=2, sleep=3, wake=4, hold=5, pair=6, update=7, update_off=8, latency=9, latency_off=10, invalid=11,
           stats_save=12, stats_reset=13)
RES_OK, RES_INFO, RES_NO_BUNDLE, RES_INVALID = 0, 1, 2, 3
OTA_IDLE, OTA_OFFERED, OTA_TRANSFER, OTA_VERIFY, OTA_DONE, OTA_FAILED = range(6)
ST_RESTARTED, ST_OLD_VERSION = 0xFE, 0xFD
ST = dict(no_link=0, ready=1, touch=2, hold=3, sleep=4, paused=5, update=6, late=7)  # StationLink::State
LATE, LATE_HOLD = 20000, 120_000_000  # LINK_STATION_LATE_US, LINK_STATION_LATE_HOLD_US
STAT = dict(framesOk=0, framesBad=1, foreign=2, wakes=3, acks=4, sleeps=5, offers=6, otaData=7, aborts=8,
            closures=9, losses=10, txTimeouts=11, lateTrips=12, updatesOk=13, updatesFailed=14, serviceHolds=15,
            lateErrors=16, firstLost=17,
            paired=20, pairedId=21, pairGeneration=22, waking=23, sleepMode=24, hold=25, suspended=26,
            armed=27, otaState=28, otaStatus=29, otaOffset=30, otaSize=31, otaSlot=32, lastLatency=33,
            quiet=34, txBusy=35, hasBundle=36, bundleVersion=37, fixedLatency=38, budget=39,
            versionKnown=40, fw=41, flags=42, trig=43, battery=44, rssi=45, probeRssi=46, proto=47, reset=48,
            service=49, serviceHeld=50, lateError=51, lateTrip=52, tripBurst=53)
def stat(name):
    v = call('stat', STAT[name])
    return v - 2**32 if name in ('rssi', 'probeRssi') and v >= 2**31 else v

def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
assert crc16(b'123456789') == 0x29B1

def frame(t, pid, seq, body):
    f = bytes([6 + len(body) + 2, t]) + pid.to_bytes(4, 'little') + bytes([seq & 0xFF]) + body
    return f + crc16(f).to_bytes(2, 'big')
def hello(pid, seq, flags, trig, fw=0x00010000, batt=2950, reset=1, rssi=-58, proto=2):
    return frame(HELLO, pid, seq, bytes([flags, trig]) + batt.to_bytes(2, 'little') + fw.to_bytes(4, 'little') + bytes([reset, rssi & 0xFF, proto]))
def heartbeat(pid, seq, flags, trig, batt=2950, rssi=-61):
    return frame(HEARTBEAT, pid, seq, bytes([flags, trig]) + batt.to_bytes(2, 'little') + bytes([rssi & 0xFF]))
def triggered(pid, seq, flags, trig, age, burst=0):
    return frame(TRIGGERED, pid, seq, bytes([flags, trig]) + age.to_bytes(2, 'little') + bytes([burst]))
def released(pid, seq, flags, trig, closed_ms=40, repeat=0, age=None):
    """age=None: the 5-byte body of protocol 1 and 2 probes; protocol 3 appends age_us."""
    tail = b'' if age is None else age.to_bytes(2, 'little')
    return frame(RELEASED, pid, seq, bytes([flags, trig]) + closed_ms.to_bytes(2, 'little') + bytes([repeat]) + tail)
def ota_req(pid, seq, flags, slot, offset, fw):
    return frame(OTA_REQ, pid, seq, bytes([flags, slot]) + offset.to_bytes(3, 'little') + fw.to_bytes(4, 'little'))
def ota_result(pid, seq, flags, status, fw):
    return frame(OTA_RESULT, pid, seq, bytes([flags, status]) + fw.to_bytes(4, 'little'))

def parse(f):
    """Decode a station frame and check length and CRC independently."""
    L = f[0]
    assert len(f) == L + 1 and 8 <= L <= 60, f.hex()
    assert crc16(f[:L - 1]) == int.from_bytes(f[L - 1:L + 1], 'big'), 'station frame CRC'
    t, pid, seq, b = f[1], int.from_bytes(f[2:6], 'little'), f[6], f[7:L - 1]
    m = dict(type=t, id=pid, seq=seq, L=L)
    if t == WAKE: assert len(b) == 1; m.update(wflags=b[0])
    elif t == ACK:  # 2-byte body, or 3 bytes with reply flags (never a 3-byte body with flags 0)
        assert len(b) in (2, 3) and (len(b) == 2 or b[2] != 0), b.hex()
        m.update(rssi=struct.unpack('b', b[:1])[0], ack_seq=b[1], rflags=b[2] if len(b) == 3 else 0)
    elif t == SLEEP: assert len(b) == 1; m.update(reason=b[0])
    elif t == OTA_OFFER:
        assert len(b) == 13; m.update(slot=b[0], fw=int.from_bytes(b[1:5], 'little'), size=int.from_bytes(b[5:9], 'little'), crc=int.from_bytes(b[9:13], 'little'))
    elif t == OTA_DATA: assert 4 <= len(b) <= 51; m.update(offset=int.from_bytes(b[:3], 'little'), data=bytes(b[3:]))
    elif t == OTA_ABORT: assert len(b) == 1; m.update(reason=b[0])
    else: raise AssertionError('unexpected station frame type %x' % t)
    return m

# ---- Bundle builder (ProbeImageFormat.h layout) -------------------------------------------
def image(slot, fw, body):
    h = bytearray(b'\xff' * 256)
    struct.pack_into('<IHBB', h, 0, 0x4950484D, 1, slot, 0xFF)
    struct.pack_into('<IIIII', h, 8, fw, len(body), zlib.crc32(body), (0x2000 if slot == 0 else 0x10000) + 0x100, 1767225600)
    h[0x1C:0x2C] = b'test-build'.ljust(16, b'\0')
    struct.pack_into('<I', h, 0x2C, zlib.crc32(bytes(h[:0x2C])))
    return bytes(h) + body
def make_bundle(fw, body_a, body_b):
    a, b = image(0, fw, body_a), image(1, fw, body_b)
    off_a = 64; off_b = (off_a + len(a) + 15) & ~15
    hdr = bytearray(64)
    struct.pack_into('<IHHI', hdr, 0, 0x4250484D, 1, 2, fw)
    struct.pack_into('<IIIIII', hdr, 0x0C, off_a, off_b, len(a), len(b), zlib.crc32(a), zlib.crc32(b))
    struct.pack_into('<I', hdr, 0x3C, zlib.crc32(bytes(hdr[:0x3C])))
    data = bytes(hdr) + a + b'\0' * (off_b - off_a - len(a)) + b
    return data, a, b

rng = random.Random(1310)
BODY_A = bytes(rng.randrange(256) for _ in range(3001))
BODY_B = bytes(rng.randrange(256) for _ in range(2503))
FW_OLD, FW_NEW, FW_NEXT = 0x00010000, 0x00020000, 0x00030000
BUNDLE, IMG_A, IMG_B = make_bundle(FW_NEW, BODY_A, BODY_B)

def load_bundle(data):
    mem.write(store, data, call('bundle'))
    return call('setBundle', len(data))

# ---- Station harness: times are relative to a base, so every scenario also runs across
# the 32-bit microsecond wrap. ---------------------------------------------------------------
class Station:
    """late=False turns the late-trip error off (Config::lateUs = 0): the scenarios of the other
    contact rules close the contact with CONTACT heartbeats and missed closures, which would
    latch it; late_trip() and the link co-simulation run with it on."""
    def __init__(s, base, paired=None, late=False):
        s.base = base
        call('init')
        if not late: call('lateCfg', 0, LATE_HOLD)
        if paired is not None: call('pair', 1, paired)
    def t(s, us): return (s.base + us) % 2**32
    def feed(s, f, end, rssi=-60):
        mem.write(store, f, call('rx'))
        n = call('feed', len(f), s.t(end), rssi)
        return parse(bytes(mem.read(store, call('tx'), call('tx') + n))) if n else None
    def lost(s, end): return call('feed', 0, s.t(end), -128)
    def poll(s, now):
        n = call('poll', s.t(now))
        return parse(bytes(mem.read(store, call('tx'), call('tx') + n))) if n else None
    def sync(s, now): call('sync', s.t(now))
    def done(s, now): call('txDone', s.t(now))
    def ready(s, now): return call('ready', s.t(now))
    def contact(s, now): return call('contact', s.t(now))
    def out(s, now): return call('outputs', s.t(now))
    def deadline(s, now): return call('deadline', s.t(now))
    def state(s, now): return call('state', s.t(now))
    def late_left(s, now): return call('lateLeft', s.t(now))
    def reply_by(s): return (call('replyBy') - s.base) % 2**32  # relative, like the times given

PID, OTHER = 0x1A2B3C4D, 0x55667788
BASES = (0, 2**32 - 1500000)  # the second run wraps during each scenario

def pairing_and_wake(base):
    s = Station(base)
    w = s.poll(0)
    assert w and w['type'] == WAKE and w['id'] == BROADCAST and w['wflags'] == 1 and w['L'] == 9 and w['seq'] == 0
    assert s.poll(1000) is None and stat('txBusy')                    # waiting for txDone
    s.done(2880 + 300)                                                # RX gap starts here
    assert s.deadline(3000) == 3680 and s.poll(6679) is None
    w = s.poll(6680); assert w['type'] == WAKE and w['seq'] == 1
    s.done(6680 + 3180)
    # A sync word 2 ms into the gap holds the next WAKE until the frame is in.
    s.sync(9860 + 2000)
    assert s.poll(9860 + 3500) is None and s.deadline(9860 + 3500) == 2000 + 10260 - 3500
    # Unpaired: heartbeats and HELLOs of an unknown protocol (0) do not pair.
    assert s.feed(heartbeat(PID, 1, ACKWIN, 0), 9860 + 6500) is None and not stat('paired')
    assert s.feed(hello(PID, 2, ACKWIN, 0, proto=0), 9860 + 6600) is None and not stat('paired')
    assert s.feed(hello(0, 3, ACKWIN, 0), 9860 + 6700) is None and not stat('paired')   # id 0 never pairs
    assert stat('foreign') == 3 and stat('framesOk') == 0
    # The first HELLO pairs and is answered at once with an ACK.
    end = 20000
    r = s.feed(hello(PID, 7, ACKWIN | SLOT_B, 3, rssi=-70), end, rssi=-55)
    assert r == dict(type=ACK, id=PID, seq=2, L=10, rssi=-55, ack_seq=7, rflags=0)
    assert stat('paired') and stat('pairedId') == PID and stat('pairGeneration') == 1
    assert stat('versionKnown') and stat('fw') == FW_OLD and stat('probeRssi') == -70 and stat('rssi') == -55
    assert s.ready(end) and s.out(end) == 3 and not stat('waking') and s.state(end) == ST['ready']
    assert s.reply_by() == end + 3000 - 1280 - 200            # the probe's 3 ms window, sync word inside
    # A frame stamped just after `now` counts; one "ahead" by 2^31 us (no poll() for 36
    # minutes, counter wrapped) does not.
    assert s.ready(end - 1000) and not s.ready(end + 2**31 + 1000) and not s.ready(end + 2**32 - 400000)
    s.done(end + 1700)
    assert s.poll(end + 5000) is None and stat('wakes') == 2           # linked: no WAKE
    # Frames without ACKWIN are not answered; every ACKWIN frame is.
    replies = [s.feed(heartbeat(PID, 8 + i, ACKWIN if i % 5 == 4 else 0, 3), end + 100000 * (i + 1)) for i in range(10)]
    assert [r is not None for r in replies] == [False] * 4 + [True] + [False] * 4 + [True]
    assert replies[4]['type'] == ACK and replies[4]['ack_seq'] == 12 and stat('quiet')
    for i in range(10): s.done(end + 100000 * (i + 1) + 1700)
    last = end + 1000000
    # READY holds for 350 ms after the last frame, WAKE resumes after 1 s of silence.
    assert s.ready(last + 349999) and s.poll(last + 349999) is None
    assert not s.ready(last + 350000) and s.out(last + 350000) == 4 and s.state(last + 350000) == ST['no_link']
    assert s.poll(last + 350000) is None and stat('losses') == 1
    assert s.poll(last + 999999) is None and not stat('waking')
    w = s.poll(last + 1000000)
    assert w['type'] == WAKE and w['id'] == PID and w['wflags'] == 0 and stat('waking')
    # Any valid frame from the paired probe stops the WAKE cycle.
    s.done(last + 1003180)
    assert s.feed(hello(PID, 30, ACKWIN, 3), last + 1005500)['type'] == ACK and not stat('waking')
    s.done(last + 1007000)
    assert s.poll(last + 1010000) is None
    # Foreign probes and corrupted frames are ignored.
    assert s.feed(heartbeat(OTHER, 1, ACKWIN | CONTACT, 9), last + 1100000) is None
    bad = bytearray(heartbeat(PID, 31, ACKWIN, 3)); bad[8] ^= 1
    assert s.feed(bytes(bad), last + 1100100) is None
    assert s.lost(last + 1100200) == 0
    assert stat('foreign') == 4 and stat('framesBad') == 2 and s.out(last + 1100300) == 3
    # A station frame from another station is not ours either.
    assert s.feed(frame(ACK, PID, 1, bytes([0, 0])), last + 1100400) is None and stat('foreign') == 5
    # TX timeout: no txDone for a WAKE -> retried after 15 ms.
    t0 = last + 3000000
    assert s.poll(t0)['type'] == WAKE
    assert s.poll(t0 + TX_TIMEOUT - 1) is None
    assert s.poll(t0 + TX_TIMEOUT)['type'] == WAKE and stat('txTimeouts') == 1

def contact_rules(base):
    s = Station(base, PID)
    t = 1000
    def hb(flags, trig, at):
        nonlocal t
        t = at
        return s.feed(heartbeat(PID, 0, flags, trig), at)
    hb(0, 5, 1000); assert s.out(1000) == 3 and stat('closures') == 0   # first frame: count learned
    s.feed(triggered(PID, 1, CONTACT, 6, age=900), 2000)
    assert s.contact(2000) and s.out(2000) == 5 and stat('closures') == 1
    assert stat('lastLatency') == airtime(13) + 900                      # edge -> output, no delay mode
    s.feed(triggered(PID, 2, CONTACT, 6, age=4800, burst=1), 5600); assert stat('closures') == 1
    s.feed(released(PID, 3, 0, 6), 50000); assert s.out(50000) == 3
    hb(CONTACT, 6, 150000); assert s.out(t) == 5 and stat('closures') == 2   # CONTACT flag closes
    hb(0, 6, 250000); assert s.out(t) == 3
    hb(0, 7, 350000); assert s.out(t) == 5 and stat('closures') == 3         # missed touch: new count
    hb(0, 7, 450000); assert s.out(t) == 3
    s.feed(released(PID, 4, 0, 8, repeat=1), 460000)                      # missed whole closure
    assert s.out(460000) == 5 and stat('closures') == 4
    s.feed(released(PID, 5, 0, 8, repeat=2), 463600); assert s.out(463600) == 3
    s.feed(hello(PID, 6, ACKWIN, 0), 500000); assert s.out(500000) == 3     # HELLO resyncs the count
    hb(0, 0, 600000); assert s.out(t) == 3 and stat('closures') == 4
    s.feed(hello(PID, 7, ACKWIN | CONTACT, 1), 700000); assert s.out(700000) == 5
    # Losing the link with the contact closed: READY low, loop open.
    assert s.out(700000 + READY_TIMEOUT) == 4
    s.poll(700000 + READY_TIMEOUT)
    s.feed(heartbeat(PID, 8, 0, 1), 1200000); assert s.out(1200000) == 3
    # Hold: frames keep coming and are answered, but the outputs stay inactive.
    assert call('command', CMD['hold'], 0) == RES_OK
    assert s.feed(heartbeat(PID, 9, ACKWIN, 1), 1300000)['type'] == ACK and s.out(1300000) == 4
    assert s.feed(triggered(PID, 10, CONTACT, 2, 500), 1310000) is None and s.out(1310000) == 4
    assert call('command', CMD['wake'], 0) == RES_OK and s.out(1310000) == 5
    # The first frame after READY dropped resyncs trig_count (a restarted probe whose HELLO
    # was lost in a WAKE collision counts from 0 again): a changed count does not trip.
    s.feed(released(PID, 11, 0, 2), 1320000); assert s.out(1320000) == 3
    n = stat('closures')
    t1 = 1320000 + READY_TIMEOUT + 1000
    s.poll(t1)
    hb(0, 0, t1); assert s.out(t) == 3 and stat('closures') == n
    hb(0, 1, t1 + 100000); assert s.out(t) == 5 and stat('closures') == n + 1   # linked: compared
    hb(0, 1, t1 + 200000); assert s.out(t) == 3
    t2 = t1 + 200000 + READY_TIMEOUT + 1000
    s.poll(t2)
    s.feed(released(PID, 12, 0, 4), t2); assert s.out(t2) == 3 and stat('closures') == n + 1

def commands(base):
    s = Station(base, PID)
    s.feed(hello(PID, 1, ACKWIN, 0), 1000); s.done(3000)
    # READY drops as soon as sleep is commanded (the probe disarms its contact input at the
    # SLEEP frame), not 350 ms after the probe's last frame.
    assert call('command', CMD['sleep'], 0) == RES_OK and stat('sleepMode')
    assert not s.ready(3000) and s.out(3000) == 4 and s.state(3000) == ST['sleep']
    assert call('command', CMD['wake'], 0) == RES_OK and s.ready(3000) and s.out(3000) == 3
    assert call('command', CMD['hold'], 0) == RES_OK and not s.ready(3000) and s.state(3000) == ST['hold']
    assert call('command', CMD['sleep'], 0) == RES_OK and not stat('hold') and not s.ready(3000)
    assert s.feed(heartbeat(PID, 2, 0, 0), 100000) is None
    r = s.feed(heartbeat(PID, 3, ACKWIN, 0), 200000)
    assert r['type'] == SLEEP and r['reason'] == 0 and stat('sleeps') == 1
    s.done(201700)
    # The probe sleeps: READY drops, and no WAKE follows while sleep is commanded.
    for at in (550000, 1200000, 5000000): assert s.poll(at) is None
    assert not stat('waking') and stat('wakes') == 0 and s.out(5000000) == 4
    assert call('command', CMD['wake'], 0) == RES_OK
    w = s.poll(5000001); assert w['type'] == WAKE and w['id'] == PID
    s.done(5003181)
    # Maintenance suspends waking (Link::setSuspended); frames are still answered.
    call('suspend', 1)
    assert s.poll(5010000) is None and not stat('waking') and s.state(5010000) == ST['paused']
    assert s.feed(hello(PID, 4, ACKWIN, 0), 5020000)['type'] == ACK; s.done(5022000)
    assert s.poll(5020000 + REWAKE) is None and not stat('waking')
    call('suspend', 0)
    assert s.poll(5020000 + REWAKE + 1)['type'] == WAKE
    s.done(5020000 + REWAKE + 3200)
    # Pair: the old probe is ignored, broadcast WAKE, the next HELLO pairs again.
    gen = stat('pairGeneration')
    assert call('command', CMD['pair'], 0) == RES_OK and not stat('paired') and stat('pairGeneration') == gen + 1
    t0 = 7000000
    assert s.feed(heartbeat(PID, 5, ACKWIN, 0), t0) is None and s.out(t0) == 4
    w = s.poll(t0 + 10); assert w['id'] == BROADCAST and w['wflags'] == 1
    s.done(t0 + 3200)
    assert s.feed(hello(OTHER, 1, ACKWIN, 4), t0 + 5000)['id'] == OTHER
    assert stat('pairedId') == OTHER and stat('pairGeneration') == gen + 2
    # UART parser.
    def parsed(text):
        mem.write(store, text.encode() + b'\0', call('line'))
        return call('parse'), call('arg')
    assert parsed('probe') == (CMD['help'], 0) and parsed('probe help') == (CMD['help'], 0)
    for word in ('status', 'sleep', 'wake', 'hold', 'pair', 'update'): assert parsed('probe ' + word)[0] == CMD[word]
    assert parsed('probe update off')[0] == CMD['update_off'] and parsed('probe latency off')[0] == CMD['latency_off']
    assert parsed('probe latency 6500') == (CMD['latency'], 6500)
    for text in ('probe latency 999', 'probe latency 60001', 'probe latency 12a', 'probe latency ', 'probe sleepy', 'probe  status'):
        assert parsed(text)[0] == CMD['invalid'], text
    for text in ('wifi status', 'prober', 'probes status', ''): assert parsed(text)[0] == CMD['none'], text
    assert call('command', CMD['status'], 0) == RES_INFO and call('command', CMD['invalid'], 0) == RES_INVALID
    # Pairing restored from NVS: id 0 (an interrupted save) and broadcast are no pairing.
    for pid in (0, BROADCAST):
        call('init'); call('pair', 1, pid); assert not stat('paired') and stat('pairedId') == 0
    call('init'); call('pair', 1, PID); assert stat('paired') and stat('pairedId') == PID

TOUCH_MAGIC = 0x31484354  # TouchStats::MAGIC
def touches(): return [call('touch', i) & 0xFFFFFFFF for i in range(5)]  # < 1, 1-4, 5-19, 20-99, >= 100 ms

def touch_stats(base):
    s = Station(base, PID)
    s.feed(hello(PID, 1, ACKWIN, 0), 1000); s.done(3000)
    assert touches() == [0] * 5 and call('touch', 6) == 0 and call('touch', 7) == 0
    t = 100000
    def closure(trig, ms, reps=(0, 1, 2), trig_frame=True):
        nonlocal t
        if trig_frame: s.feed(triggered(PID, 0, CONTACT, trig, age=900), t)
        for rep in reps: s.feed(released(PID, 0, 0, trig, closed_ms=ms, repeat=rep, age=1000 + 3600 * rep), t + 5000 + 3600 * rep)
        s.feed(heartbeat(PID, 0, 0, trig), t + 100000)
        assert s.out(t + 100000) == 3
        t += 200000
    # Each closure counts once, by its first RELEASED heard; bin edges 1, 5, 20 and 100 ms.
    for trig, ms in ((1, 0), (2, 1), (3, 4), (4, 5), (5, 19), (6, 20), (7, 99), (8, 100), (9, 65535)):
        closure(trig, ms)
    assert touches() == [1, 2, 2, 2, 2] and call('touch', 5) == 0 and call('touch', 6) == 9 and call('touch', 7) == 9
    closure(10, 3, reps=(1, 2))                       # the first RELEASED lost
    closure(11, 2, reps=(2,), trig_frame=False)        # the whole closure missed but its last RELEASED
    closure(12, 30, reps=())                           # every RELEASED lost: a closure, but no length
    assert touches() == [1, 4, 2, 2, 2] and stat('closures') == 12 and call('touch', 7) == 11
    # A restarted probe (HELLO) counts from 0 again: its closure 11 is new.
    s.feed(hello(PID, 2, ACKWIN, 0), t); s.done(t + 2000); t += 100000
    closure(11, 7)
    assert touches() == [1, 4, 3, 2, 2] and call('touch', 7) == 12
    # So does a newly paired probe.
    assert call('command', CMD['pair'], 0) == RES_OK
    s.feed(hello(PID, 3, ACKWIN, 10), t); s.done(t + 2000); t += 100000
    closure(11, 60)
    assert touches() == [1, 4, 3, 3, 2] and call('touch', 7) == 13
    # Reset clears it (the sketch then writes NVS); save changes nothing here.
    assert call('command', CMD['stats_save'], 0) == RES_OK and call('touch', 7) == 13
    assert call('command', CMD['stats_reset'], 0) == RES_OK and touches() == [0] * 5 and call('touch', 7) == 14
    closure(12, 1)
    assert touches() == [0, 1, 0, 0, 0] and call('touch', 5) == 1
    # Restored at boot from NVS: kept with the right layout, dropped otherwise; counts saturate.
    call('init'); assert touches() == [0] * 5 and call('touch', 7) == 0
    call('touchRestore', 5, 3, TOUCH_MAGIC)
    assert touches() == [5, 1, 1, 1, 1] and call('touch', 5) == 3 and call('touch', 7) == 0
    call('touchRestore', 5, 3, TOUCH_MAGIC + 1); assert touches() == [0] * 5 and call('touch', 5) == 0xFFFF
    call('touchRestore', 2**32 - 1, 3, TOUCH_MAGIC); call('pair', 1, PID)
    s.feed(hello(PID, 4, ACKWIN, 0), t); s.done(t + 2000); t += 100000
    closure(1, 0)
    assert touches() == [2**32 - 1, 1, 1, 1, 1] and call('touch', 5) == 0 and call('touch', 7) == 1
    assert stat('firstLost') == 0 and stat('tripBurst') == 0
    # A closure first heard in a later frame of the TRIGGERED burst: its first frame was lost.
    s.feed(triggered(PID, 0, CONTACT, 2, age=4500, burst=1), t)
    assert stat('firstLost') == 1 and stat('tripBurst') == 1 and stat('closures') == 2
    s.feed(triggered(PID, 0, CONTACT, 2, age=8100, burst=2), t + 3600)   # same closure
    assert stat('firstLost') == 1 and stat('tripBurst') == 1
    # UART parser.
    def parsed(text):
        mem.write(store, text.encode() + b'\0', call('line'))
        return call('parse')
    assert parsed('probe stats save') == CMD['stats_save'] and parsed('probe stats reset') == CMD['stats_reset']
    for text in ('probe stats', 'probe stats  reset', 'probe stats resets'): assert parsed(text) == CMD['invalid'], text

def ota_server(base):
    s = Station(base, PID)
    bad = bytearray(BUNDLE); bad[-5] ^= 0x40
    assert load_bundle(bytes(bad)) == 0 and not stat('hasBundle')       # body CRC
    assert load_bundle(BUNDLE[:-1]) == 0                                # truncated
    assert call('command', CMD['update'], 0) == RES_NO_BUNDLE
    assert load_bundle(BUNDLE) == 1 and stat('bundleVersion') == FW_NEW
    t = [1000]
    def at(dt=20000):
        t[0] += dt
        return t[0]
    def rep(f, dt=20000):
        r = s.feed(f, at(dt)); s.done(t[0] + 1500); return r
    assert rep(hello(PID, 1, ACKWIN, 0, fw=FW_OLD))['type'] == ACK      # not armed
    assert call('command', CMD['update'], 0) == RES_OK and stat('armed')
    assert rep(heartbeat(PID, 2, ACKWIN | CONTACT, 1))['type'] == ACK   # never while closed
    assert rep(heartbeat(PID, 3, ACKWIN, 1))['type'] == OTA_OFFER     # contact opened by this frame
    assert s.ready(t[0]) and s.out(t[0]) == 3                          # an offer alone keeps READY
    o = rep(heartbeat(PID, 4, ACKWIN, 1))                               # re-offered until a request
    assert o['type'] == OTA_OFFER and o['slot'] == 1 and o['fw'] == FW_NEW
    assert o['size'] == len(IMG_B) and o['crc'] == zlib.crc32(BODY_B) and stat('otaState') == OTA_OFFERED
    # Running slot B -> slot A is offered.
    o2 = rep(heartbeat(PID, 5, ACKWIN | SLOT_B, 1))
    assert o2['type'] == OTA_OFFER and o2['slot'] == 0 and o2['size'] == len(IMG_A) and o2['crc'] == zlib.crc32(BODY_A)
    # Transfer of image B, chunk by chunk, answered without ACKWIN.
    got = bytearray()
    for off in range(0, len(IMG_B), 48):
        d = rep(ota_req(PID, 6, OTA, 1, off, FW_NEW), 16000)
        assert d['type'] == OTA_DATA and d['offset'] == off and d['id'] == PID
        assert s.reply_by() == t[0] + 6000 - 1280 - 200            # 6 ms window after OTA_REQ
        # READY low during the transfer: the station is deaf during each 10.9 ms OTA_DATA.
        assert not s.ready(t[0]) and s.out(t[0]) == 4 and s.state(t[0]) == ST['update']
        got += d['data']
    assert bytes(got) == IMG_B and len(d['data']) == (len(IMG_B) % 48 or 48) and len(d['data']) < 48
    assert stat('otaState') == OTA_TRANSFER and stat('otaOffset') == len(IMG_B) and stat('otaSize') == len(IMG_B)
    # Heartbeats during OTA get ACK, never a new offer.
    assert rep(heartbeat(PID, 7, ACKWIN | OTA, 1))['type'] == ACK
    # Bad requests: past the end, active slot, wrong version, garbage slot.
    for f in (ota_req(PID, 8, OTA, 1, len(IMG_B), FW_NEW), ota_req(PID, 8, OTA, 0, 0, FW_NEW),
              ota_req(PID, 8, OTA, 1, 0, FW_NEXT), ota_req(PID, 8, OTA, 7, 0, FW_NEW),
              ota_req(PID, 8, OTA | SLOT_B, 1, 0, FW_NEW)):
        r = rep(f); assert r['type'] == OTA_ABORT and r['reason'] == 1, r
    # Slot A requested by a probe running B.
    assert rep(ota_req(PID, 9, OTA | SLOT_B, 0, 96, FW_NEW))['data'] == IMG_A[96:144]
    # Result OK (sent 3 times, from slot A), then the probe resets and returns with the new
    # image in slot B: a trial first, confirmed by our reply.
    for i in range(3): assert rep(ota_result(PID, 10 + i, OTA, 0, FW_NEW), 3600) is None
    assert stat('otaState') == OTA_VERIFY and stat('otaSlot') == 1
    assert not s.ready(t[0]) and s.state(t[0]) == ST['update']          # until the verdict
    assert rep(hello(PID, 0, ACKWIN | TRIAL | SLOT_B, 0, fw=FW_NEW), 300000)['type'] == ACK
    assert stat('otaState') == OTA_VERIFY and not s.ready(t[0])      # still unconfirmed
    assert rep(heartbeat(PID, 1, SLOT_B, 0), 100000) is None
    assert stat('otaState') == OTA_DONE and stat('updatesOk') == 1 and not stat('armed')
    assert s.ready(t[0]) and s.out(t[0]) == 3
    assert rep(heartbeat(PID, 2, ACKWIN | SLOT_B, 0))['type'] == ACK     # done: no new offer
    # Re-arming with the same version: nothing to offer.
    assert call('command', CMD['update'], 0) == RES_OK
    assert rep(heartbeat(PID, 3, ACKWIN | SLOT_B, 0))['type'] == ACK
    # A newer bundle; the probe comes back with the old version -> failed, remembered.
    nxt, _, nxt_b = make_bundle(FW_NEXT, BODY_A[::-1], BODY_B[::-1])
    assert load_bundle(nxt) == 1 and call('command', CMD['update'], 0) == RES_OK
    o = rep(heartbeat(PID, 4, ACKWIN, 0)); assert o['type'] == OTA_OFFER and o['fw'] == FW_NEXT and o['slot'] == 1
    assert rep(ota_req(PID, 5, OTA, 1, 0, FW_NEXT))['data'] == nxt_b[:48]
    rep(ota_result(PID, 6, OTA, 0, FW_NEXT))
    assert rep(hello(PID, 0, ACKWIN, 0, fw=FW_NEW), 400000)['type'] == ACK
    assert stat('otaState') == OTA_FAILED and stat('otaStatus') == ST_OLD_VERSION and stat('updatesFailed') == 1
    assert not stat('armed') and rep(heartbeat(PID, 1, ACKWIN, 0))['type'] == ACK and s.ready(t[0])
    # Without HELLO: old-slot frames after a restart (here the first frame after READY
    # dropped) also mean the old image runs again.
    assert call('command', CMD['update'], 0) == RES_OK and stat('otaState') == OTA_IDLE
    assert rep(heartbeat(PID, 2, ACKWIN, 0))['type'] == OTA_OFFER
    rep(ota_result(PID, 3, OTA, 0, FW_NEXT)); assert stat('otaState') == OTA_VERIFY
    rep(heartbeat(PID, 4, 0, 0), 400000); assert stat('otaState') == OTA_FAILED
    # Rollback after the new image was seen in its trial, old image relinked by a WAKE with
    # its HELLOs lost: heartbeats from the old slot -> failed (not a success).
    assert call('command', CMD['update'], 0) == RES_OK
    rep(heartbeat(PID, 5, ACKWIN, 0)); rep(ota_result(PID, 6, OTA, 0, FW_NEXT))
    rep(hello(PID, 0, ACKWIN | TRIAL | SLOT_B, 0, fw=FW_NEXT), 300000); assert stat('otaState') == OTA_VERIFY
    rep(heartbeat(PID, 1, ACKWIN | TRIAL | SLOT_B, 0)); assert stat('otaState') == OTA_VERIFY
    rep(heartbeat(PID, 2, 0, 0), 400000)
    assert stat('otaState') == OTA_FAILED and stat('otaStatus') == ST_OLD_VERSION and stat('updatesFailed') == 3
    # Closure during the OK results: the old image keeps running (reset deferred until the
    # contact opens) without failing the update; then the new image confirms.
    assert call('command', CMD['update'], 0) == RES_OK
    rep(heartbeat(PID, 3, ACKWIN, 0)); rep(ota_result(PID, 4, OTA, 0, FW_NEXT))
    rep(triggered(PID, 5, CONTACT, 1, 300)); rep(released(PID, 6, 0, 1)); rep(heartbeat(PID, 7, 0, 1))
    assert stat('otaState') == OTA_VERIFY
    # HELLO lost but TRIAL seen in a heartbeat from the new slot: success once confirmed.
    rep(heartbeat(PID, 0, ACKWIN | TRIAL | SLOT_B, 0), 400000); assert stat('otaState') == OTA_VERIFY
    rep(heartbeat(PID, 1, SLOT_B, 0)); assert stat('otaState') == OTA_DONE and stat('updatesOk') == 2
    # Probe-side failure results.
    assert load_bundle(BUNDLE) == 1
    for status, state in ((1, OTA_FAILED), (4, OTA_FAILED), (7, OTA_FAILED)):
        assert call('command', CMD['update'], 0) == RES_OK
        assert rep(heartbeat(PID, 2, ACKWIN, 0))['type'] == OTA_OFFER
        rep(ota_result(PID, 3, ACKWIN, status, FW_NEW))   # ACKWIN set: answered with ACK
        assert stat('otaState') == state and stat('otaStatus') == status and not stat('armed')
    # BUSY: offered again at a later window. SAME: the probe already runs it.
    assert call('command', CMD['update'], 0) == RES_OK
    rep(heartbeat(PID, 4, ACKWIN, 0)); rep(ota_result(PID, 5, 0, 6, FW_NEW))
    assert stat('otaState') == OTA_IDLE and stat('armed') and rep(heartbeat(PID, 6, ACKWIN, 0))['type'] == OTA_OFFER
    rep(ota_result(PID, 7, 0, 5, FW_NEW))
    assert stat('otaState') == OTA_DONE and not stat('armed') and stat('fw') == FW_NEW
    # Probe left OTA mode silently (contact closure): offer again once open.
    s2 = Station(base, PID); load_bundle(BUNDLE); call('command', CMD['update'], 0)
    t[0] = 1000
    assert rep(heartbeat(PID, 1, ACKWIN, 0))['type'] == OTA_OFFER     # unknown version: offered
    rep(ota_req(PID, 2, OTA, 1, 0, FW_NEW)); assert stat('otaState') == OTA_TRANSFER
    rep(triggered(PID, 3, CONTACT, 1, 300)); assert stat('otaState') == OTA_IDLE
    assert rep(heartbeat(PID, 4, ACKWIN | CONTACT, 1))['type'] == ACK
    rep(released(PID, 5, 0, 1))
    assert rep(heartbeat(PID, 6, ACKWIN, 1))['type'] == OTA_OFFER
    # Probe restart in the middle of a transfer.
    rep(ota_req(PID, 7, OTA, 1, 480, FW_NEW))
    assert rep(hello(PID, 0, ACKWIN, 0, fw=FW_OLD))['type'] == ACK
    assert stat('otaState') == OTA_FAILED and stat('otaStatus') == ST_RESTARTED
    # All three OTA_RESULT OK lost: the probe comes back with the bundle version (a trial in
    # the new slot). Judged as after OK, not as a failed restart; confirmed as usual.
    call('command', CMD['update'], 0)
    assert rep(ota_req(PID, 8, OTA, 1, len(IMG_B) - 7, FW_NEW))['type'] == OTA_DATA
    ok0, failed0 = stat('updatesOk'), stat('updatesFailed')
    assert rep(hello(PID, 0, ACKWIN | TRIAL | SLOT_B, 0, fw=FW_NEW), 300000)['type'] == ACK
    assert stat('otaState') == OTA_VERIFY and stat('updatesFailed') == failed0 and not s.ready(t[0])
    rep(heartbeat(PID, 1, SLOT_B, 0))
    assert stat('otaState') == OTA_DONE and stat('updatesOk') == ok0 + 1 and stat('updatesFailed') == failed0
    assert s.ready(t[0]) and stat('fw') == FW_NEW
    # `probe update off` also stops waiting for a verdict, which gives READY back.
    nxt, _, nxt_b = make_bundle(FW_NEXT, BODY_A[::-1], BODY_B[::-1])
    assert load_bundle(nxt) == 1 and call('command', CMD['update'], 0) == RES_OK
    assert rep(heartbeat(PID, 2, ACKWIN | SLOT_B, 0))['type'] == OTA_OFFER
    rep(ota_result(PID, 3, OTA | SLOT_B, 0, FW_NEXT)); rep(heartbeat(PID, 4, SLOT_B, 0))
    assert stat('otaState') == OTA_VERIFY and not s.ready(t[0])
    assert call('command', CMD['update_off'], 0) == RES_OK and stat('otaState') == OTA_IDLE and s.ready(t[0])
    assert load_bundle(BUNDLE) == 1
    # Probe frames in OTA mode hold READY low even when the station has no transfer running.
    Station(base, PID); t[0] = 1000
    rep(heartbeat(PID, 1, OTA, 0)); assert not s.ready(t[0]) and stat('otaState') == OTA_IDLE
    rep(heartbeat(PID, 2, 0, 0)); assert s.ready(t[0])
    load_bundle(BUNDLE)
    # Cancel and missing bundle.
    call('command', CMD['update'], 0)
    assert rep(ota_req(PID, 1, OTA, 1, 0, FW_NEW))['type'] == OTA_DATA
    assert call('command', CMD['update_off'], 0) == RES_OK
    r = rep(ota_req(PID, 2, OTA, 1, 48, FW_NEW)); assert r['type'] == OTA_ABORT and r['reason'] == 0
    call('clearBundle'); assert not stat('hasBundle') and not stat('armed')
    r = rep(ota_req(PID, 3, OTA, 1, 48, FW_NEW)); assert r['type'] == OTA_ABORT and r['reason'] == 2
    assert call('command', CMD['update'], 0) == RES_NO_BUNDLE
    # A transfer survives a station restart: requests are served from the armed bundle.
    Station(base, PID); load_bundle(BUNDLE); call('command', CMD['update'], 0)
    t[0] = 1000
    assert rep(ota_req(PID, 4, OTA, 1, 960, FW_NEW))['data'] == IMG_B[960:1008]

def fixed_latency(base):
    s = Station(base, PID)
    s.feed(heartbeat(PID, 1, 0, 0), 1000)
    assert call('command', CMD['latency'], 8000) == RES_OK and stat('fixedLatency') and stat('budget') == 8000
    E = 100000  # TRIGGERED L=13: air 3520 us; age 1000 -> edge E-4520 -> trip at E+3480
    s.feed(triggered(PID, 2, CONTACT, 1, age=1000), E)
    assert not s.contact(E) and s.out(E) == 3 and s.deadline(E) == 3480
    assert not s.contact(E + 3479) and s.contact(E + 3480) and s.out(E + 3480) == 5
    assert stat('lastLatency') == 8000 and stat('lateTrips') == 0
    s.poll(E + 3480)
    s.feed(triggered(PID, 3, CONTACT, 1, age=4600, burst=1), E + 3600)   # repeat: no new delay
    assert s.contact(E + 3600) and stat('closures') == 1
    s.feed(released(PID, 4, 0, 1), E + 60000); assert not s.contact(E + 60000)
    # Late frame (first TRIGGERED lost): trips at once.
    E = 300000
    s.feed(triggered(PID, 5, CONTACT, 2, age=6000, burst=2), E)
    assert s.contact(E) and stat('lateTrips') == 1 and stat('lastLatency') == airtime(13) + 6000
    s.feed(released(PID, 6, 0, 2), E + 50000)
    # Saturated age: unknown edge -> at once.
    E = 500000
    s.feed(triggered(PID, 7, CONTACT, 3, age=0xFFFF, burst=255), E); assert s.contact(E)
    s.feed(released(PID, 8, 0, 3), E + 50000)
    # Bounce: the release arrives before the delayed trip; the trip pulse still happens,
    # from the due time for at least minTripUs (2 ms).
    E = 700000  # age 500 -> due E+3980
    s.feed(triggered(PID, 9, CONTACT, 4, age=500), E)
    s.feed(released(PID, 10, 0, 4), E + 3600)
    assert not s.contact(E + 3600) and not s.contact(E + 3979)
    assert s.contact(E + 3980) and s.contact(E + 5979) and not s.contact(E + 5980)
    assert s.deadline(E + 3600) == 380 and s.deadline(E + 4000) == 0   # trip due: poll now
    s.poll(E + 3980); assert s.deadline(E + 4000) == 1980              # then the pulse end
    s.poll(E + 6000); assert not s.contact(E + 6000) and s.deadline(E + 6000) == 350000 - 2400
    # A release after the trip but within minTripUs is held to the minimum pulse too.
    E = 900000  # age 3000 -> due E+1480
    s.feed(triggered(PID, 11, CONTACT, 5, age=3000), E)
    s.feed(released(PID, 12, 0, 5), E + 2000)
    assert s.contact(E + 2000) and s.contact(E + 3479) and not s.contact(E + 3480)
    # Switching the mode off shows a pending trip at once.
    E = 1100000
    s.feed(triggered(PID, 13, CONTACT, 6, age=200), E); assert not s.contact(E)
    assert call('command', CMD['latency_off'], 0) == RES_OK and s.contact(E) and not stat('fixedLatency')
    assert call('command', CMD['latency'], 999) == RES_OK and stat('budget') == 8000  # out of range: kept
    s.feed(released(PID, 14, 0, 6), 1200000)
    # Bounce: closed, released and closed again while the first delayed trip is pending. The
    # trip stays at the first edge + budget; the second closure does not move it (20 ms).
    assert call('command', CMD['latency'], 20000) == RES_OK
    late, closures = stat('lateTrips'), stat('closures')
    E = 1300000  # TRIGGERED L=13 (air 3520) ends 4000 after its edge: age 480
    s.feed(triggered(PID, 15, CONTACT, 7, age=480), E + 4000)
    s.feed(released(PID, 16, 0, 7), E + 8000)
    s.feed(triggered(PID, 17, CONTACT, 8, age=480), E + 13000)      # second edge at E + 9000
    assert not s.contact(E + 19999) and s.contact(E + 20000) and s.deadline(E + 13000) == 7000
    assert stat('lastLatency') == 11000 and stat('closures') == closures + 2 and stat('lateTrips') == late
    s.poll(E + 20000); assert s.contact(E + 30000)
    s.feed(released(PID, 18, 0, 8), E + 40000); assert not s.contact(E + 40000)
    # The documented 12 ms budget with the probe's fastest re-closure (2 ms release debounce).
    assert call('command', CMD['latency'], 12000) == RES_OK
    E = 1500000
    s.feed(triggered(PID, 19, CONTACT, 9, age=480), E + 4000)       # due E + 12000
    s.feed(released(PID, 20, 0, 9), E + 7720)
    s.feed(triggered(PID, 21, CONTACT, 10, age=200), E + 11720)     # second edge at E + 8000
    assert not s.contact(E + 11999) and s.contact(E + 12000) and stat('lastLatency') == 4000
    s.poll(E + 12000); s.feed(released(PID, 22, 0, 10), E + 30000); assert not s.contact(E + 30000)

def late_trip(base):
    """Late-trip error (Link::lateError, LINK_STATION_LATE_US / LINK_STATION_LATE_HOLD_US): a new
    trip shown to the machine more than 20 ms after its contact edge, or without a known edge,
    drops READY until the contact has been seen open for 2 minutes."""
    TA = airtime(13)  # TRIGGERED
    def linked(s, t, trig=0):
        s.feed(heartbeat(PID, 1, 0, trig), t)
        assert s.ready(t) and not stat('lateError')
    # Timely: up to 20 ms from the edge (frame end - air time - age) to the output.
    s = Station(base, PID, late=True)
    linked(s, 1000)
    t = 100000
    for k, age in enumerate((900, LATE - TA)):
        s.feed(triggered(PID, 2, CONTACT, k + 1, age=age), t)
        assert s.out(t) == 5 and not stat('lateError') and stat('lastLatency') == TA + age, age
        s.feed(released(PID, 3, 0, k + 1), t + 50000); assert s.out(t + 50000) == 3
        t += 100000
    # 1 us later: latched at the trip, READY drops with it (loop open, trip shown).
    s.feed(triggered(PID, 4, CONTACT, 3, age=LATE - TA + 1), t)
    assert stat('lateError') and stat('lateErrors') == 1 and stat('lateTrip') == LATE + 1 and stat('closures') == 3
    assert not s.ready(t) and s.out(t) == 4 and s.state(t) == ST['late'] and s.late_left(t) == 0
    # Frames are still answered; more frames of the same closure change nothing.
    assert s.feed(triggered(PID, 5, CONTACT, 3, age=0xFFFF, burst=1), t + 3800) is None
    assert s.feed(heartbeat(PID, 6, CONTACT | ACKWIN, 3), t + 100000)['type'] == ACK; s.done(t + 101700)
    assert stat('lateErrors') == 1 and s.out(t + 100000) == 4
    # The 2 minutes run from the first frame that shows the contact open, also while the link
    # lapses (the second base wraps the 32-bit clock during them).
    tr = t + 200000
    s.feed(released(PID, 7, 0, 3), tr)
    assert s.out(tr) == 4 and s.late_left(tr) == LATE_HOLD and s.late_left(tr + 1000) == LATE_HOLD - 1000
    s.poll(tr + 1000)
    s.poll(tr + READY_TIMEOUT); assert stat('losses') == 1 and s.state(tr + READY_TIMEOUT) == ST['no_link']
    s.feed(heartbeat(PID, 8, 0, 3), tr + LATE_HOLD - 2000)                   # link back, contact open
    s.poll(tr + LATE_HOLD - 1)
    assert stat('lateError') and not s.ready(tr + LATE_HOLD - 1) and s.state(tr + LATE_HOLD - 1) == ST['late']
    assert s.late_left(tr + LATE_HOLD - 1) == 1
    s.poll(tr + LATE_HOLD)
    assert not stat('lateError') and s.ready(tr + LATE_HOLD) and s.out(tr + LATE_HOLD) == 3
    assert s.state(tr + LATE_HOLD) == ST['ready'] and s.late_left(tr + LATE_HOLD) == 0
    # A new closure during the wait (here a timely one) stops it; it restarts from that
    # closure's release. Shorter hold time for this part; poll() deadline included.
    s = Station(base, PID, late=True)
    call('lateCfg', LATE, 200000)
    linked(s, 1000)
    s.feed(heartbeat(PID, 2, CONTACT, 0), 100000)                            # no edge time: latched
    assert stat('lateError') and stat('lateTrip') == 0
    s.feed(heartbeat(PID, 3, 0, 0), 200000)
    assert s.late_left(200000) == 200000 and s.deadline(200000) == 200000
    s.feed(triggered(PID, 4, CONTACT, 1, age=900), 300000)
    assert s.late_left(300000) == 0 and stat('lateErrors') == 1 and stat('lateError')
    s.poll(400000); assert stat('lateError')
    s.feed(released(PID, 5, 0, 1), 350000 + 100000)
    assert s.late_left(450000) == 200000
    s.feed(heartbeat(PID, 6, 0, 1), 640000)
    s.poll(649999); assert stat('lateError')
    s.poll(650000); assert not stat('lateError') and s.ready(650000)
    # A closure the station could not hear (during a link lapse) restarts the wait: the first
    # frame after the lapse shows a changed trig_count (resynced, not counted as a closure).
    s = Station(base, PID, late=True)
    call('lateCfg', LATE, 2_000_000)
    linked(s, 1000)
    s.feed(heartbeat(PID, 2, CONTACT, 0), 100000)
    s.feed(heartbeat(PID, 3, 0, 0), 200000)
    assert s.late_left(200000) == 2_000_000
    s.poll(200000 + READY_TIMEOUT); assert stat('losses') == 1
    t = 1_500_000
    s.feed(heartbeat(PID, 4, 0, 1), t)                                       # back, trig_count 1
    assert stat('closures') == 1 and s.late_left(t) == 2_000_000
    s.poll(2_200_000); assert stat('lateError')                               # the old wait ended here
    s.feed(heartbeat(PID, 5, 0, 1), t + 1_900_000)
    s.poll(t + 2_000_000 - 1); assert stat('lateError')
    s.poll(t + 2_000_000); assert not stat('lateError') and s.ready(t + 2_000_000)
    # So does a HELLO of a probe that restarted (count from 0 again); an unchanged count does not.
    s = Station(base, PID, late=True)
    call('lateCfg', LATE, 2_000_000)
    linked(s, 1000, trig=7)
    s.feed(heartbeat(PID, 2, CONTACT, 7), 100000)
    s.feed(heartbeat(PID, 3, 0, 7), 200000)
    s.feed(hello(PID, 4, ACKWIN, 7), 1_000_000); s.done(1_001_700)
    assert s.late_left(1_000_000) == 1_200_000                                # same count: wait goes on
    s.feed(hello(PID, 5, ACKWIN, 0), 1_100_000); s.done(1_101_700)
    assert s.late_left(1_100_000) == 2_000_000 and stat('closures') == 1
    # Every closure without a known edge time latches it (lateTrip 0).
    cases = (
        ('CONTACT heartbeat', heartbeat(PID, 9, CONTACT, 0)),
        ('trig_count change', heartbeat(PID, 9, 0, 1)),
        ('saturated age', triggered(PID, 9, CONTACT, 1, age=0xFFFF)),
        ('HELLO with CONTACT', hello(PID, 9, ACKWIN | CONTACT, 1)),
        ('missed closure', released(PID, 9, 0, 1)),
        ('OTA_RESULT with CONTACT', ota_result(PID, 9, CONTACT, 0, FW_NEW)),
        ('OTA_REQ with CONTACT', ota_req(PID, 9, CONTACT | OTA, 1, 0, FW_NEW)),
    )
    for name, f in cases:
        s = Station(base, PID, late=True)
        linked(s, 1000)
        s.feed(f, 100000)
        assert stat('closures') == 1 and stat('lateError') and stat('lateTrip') == 0, name
        assert not s.ready(100000) and s.out(100000) == 4, name
    # A missed closure (its only TRIGGERED lost) seen in RELEASED: protocol 3 probes append
    # age_us, so its trip is timed like a TRIGGERED; a 5-byte RELEASED (protocol 1, 2) or a
    # saturated age is not.
    RA = airtime(15)  # RELEASED with age_us
    for age, late in ((5000, False), (LATE - RA, False), (LATE - RA + 1, True), (0xFFFF, True), (None, True)):
        s = Station(base, PID, late=True)
        linked(s, 1000)
        s.feed(released(PID, 2, 0, 1, age=age), 100000)
        assert stat('closures') == 1 and bool(stat('lateError')) == late, age
        if not late:
            assert s.out(100000) == 5 and stat('lastLatency') == RA + age, age
            s.feed(released(PID, 3, 0, 1, repeat=1, age=age + RA + 200), 100000 + RA + 200)
            assert s.out(100000 + RA + 200) == 3, age                         # the next repeat opens
    # A closure first seen after the link lapsed (contact open before) has no edge time; one
    # that was already closed before the lapse is no new closure.
    s = Station(base, PID, late=True)
    linked(s, 1000)
    s.poll(1000 + READY_TIMEOUT)
    s.feed(heartbeat(PID, 2, CONTACT, 0), 1000 + READY_TIMEOUT + 1000)
    assert stat('closures') == 1 and stat('lateError')
    s = Station(base, PID, late=True)
    linked(s, 1000)
    s.feed(triggered(PID, 2, CONTACT, 1, age=900), 100000)
    s.poll(100000 + READY_TIMEOUT)
    s.feed(heartbeat(PID, 3, CONTACT, 1), 100000 + READY_TIMEOUT + 1000)
    assert stat('closures') == 1 and not stat('lateError') and s.out(100000 + READY_TIMEOUT + 1000) == 5
    # Fixed latency: the limit is the budget if that is longer than 20 ms.
    s = Station(base, PID, late=True)
    assert call('command', CMD['latency'], 8000) == RES_OK
    linked(s, 1000)
    s.feed(triggered(PID, 2, CONTACT, 1, age=12000 - TA), 100000)            # late for the budget: counted
    assert s.contact(100000) and stat('lateTrips') == 1 and not stat('lateError') and s.out(100000) == 5
    s.feed(released(PID, 3, 0, 1), 150000)
    s.feed(triggered(PID, 4, CONTACT, 2, age=LATE + 1 - TA), 250000)
    assert stat('lateTrips') == 2 and stat('lateError') and stat('lateTrip') == LATE + 1
    s = Station(base, PID, late=True)
    assert call('command', CMD['latency'], 30000) == RES_OK
    linked(s, 1000)
    s.feed(triggered(PID, 2, CONTACT, 1, age=25000 - TA), 100000)            # delayed to the 30 ms budget
    assert not s.contact(100000) and s.contact(105000) and not stat('lateError') and stat('lastLatency') == 30000
    s.poll(105000); s.feed(released(PID, 3, 0, 1), 150000); s.poll(160000)
    s.feed(triggered(PID, 4, CONTACT, 2, age=31000 - TA), 250000)
    assert stat('lateError') and stat('lateTrip') == 31000
    # A re-closure while the previous trip is still shown (pending delayed trip) is no new edge
    # for the machine: not judged, even without an edge time.
    s = Station(base, PID, late=True)
    assert call('command', CMD['latency'], 8000) == RES_OK
    linked(s, 1000)
    s.feed(triggered(PID, 2, CONTACT, 1, age=900), 100000)                   # trip due at 103580
    s.feed(released(PID, 3, 0, 1), 101000)
    s.feed(heartbeat(PID, 4, CONTACT, 2), 102000)
    assert stat('closures') == 2 and not stat('lateError')
    # Unpairing keeps the error; its wait restarts at the next frame showing the contact open.
    s = Station(base, PID, late=True)
    linked(s, 1000)
    s.feed(heartbeat(PID, 2, CONTACT, 0), 100000)
    s.feed(released(PID, 3, 0, 0), 200000); assert s.late_left(200000) == LATE_HOLD
    assert call('command', CMD['pair'], 0) == RES_OK and not stat('paired') and stat('lateError')
    assert s.late_left(250000) == 0
    s.feed(hello(PID, 4, ACKWIN, 0), 300000); s.done(301700)
    assert stat('paired') and stat('lateError') and s.late_left(300000) == LATE_HOLD and not s.ready(300000)
    # Hold and sleep show their own state; the error stays under them.
    assert call('command', CMD['hold'], 0) == RES_OK and s.state(300000) == ST['hold']
    assert call('command', CMD['sleep'], 0) == RES_OK and s.state(300000) == ST['sleep']
    assert call('command', CMD['wake'], 0) == RES_OK and s.state(300000) == ST['late'] and stat('lateError')
    # Only a station restart clears it at once.
    call('init'); assert not stat('lateError') and stat('lateErrors') == 0
    # lateUs = 0: off.
    s = Station(base, PID)
    linked(s, 1000)
    s.feed(heartbeat(PID, 2, CONTACT, 0), 100000)
    assert stat('closures') == 1 and not stat('lateError') and s.out(100000) == 5


def bundle_store():
    call('flashReset')
    assert call('storeWrite', 0, 16) == 0                               # not started
    mem.write(store, BUNDLE, call('bundle'))
    assert call('storeBegin') == 1 and call('flashStat', 4) == 1 and call('flashStat', 3) == 0
    for off in range(0, len(BUNDLE), 1436):
        assert call('storeWrite', off, min(1436, len(BUNDLE) - off)) == 1
    assert call('storeFinish') == FW_NEW and call('flashStat', 3) == 1
    sectors = (len(BUNDLE) + 4095) // 4096
    assert call('flashStat', 0) == sectors and call('flashStat', 1) == 0 and call('flashStat', 2) == 0
    assert bytes(mem.read(store, call('flashMem'), call('flashMem') + len(BUNDLE))) == BUNDLE
    assert call('storeLoad') == FW_NEW                                  # boot path
    # A new upload invalidates the stored bundle at once (first sector erased).
    assert call('storeBegin') == 1 and call('storeLoad') == 0
    # Truncated upload: validated over the bytes received only.
    for off in range(0, len(BUNDLE) - 100, 1000):
        assert call('storeWrite', off, min(1000, len(BUNDLE) - 100 - off)) == 1
    assert call('storeFinish') == 0
    # Corrupted image byte.
    bad = bytearray(BUNDLE); bad[2000] ^= 1; mem.write(store, bytes(bad), call('bundle'))
    assert call('storeBegin') == 1 and call('storeWrite', 0, len(bad)) == 1 and call('storeFinish') == 0
    # Oversize upload is refused.
    max_size = 64 + 2 * 0xE000
    assert call('storeBegin') == 1
    assert call('storeWrite', 0, 8192) == 1
    mem.write(store, bytes(max_size + 100), call('bundle'))
    pos = 8192
    while pos + 8192 <= max_size: assert call('storeWrite', pos, 8192) == 1; pos += 8192
    assert call('storeWrite', pos, max_size - pos + 1) == 0 and call('flashStat', 4) == 0
    assert call('storeFinish') == 0 and call('flashStat', 2) == 0 and call('flashStat', 1) == 0
    # Upload again after the failures.
    mem.write(store, BUNDLE, call('bundle'))
    assert call('storeBegin') == 1 and call('storeWrite', 0, len(BUNDLE)) == 1 and call('storeFinish') == FW_NEW

def pairing_save():
    """The pairing is saved as two NVS writes (StationLink::savePairing). Power lost before,
    between or after them leaves the old pairing, the new one or none, never paired with id 0
    (STA6) and never a pairing nobody asked for."""
    def nv(): return tuple(call('nvsStat', k) for k in range(6))
    cases = losses = 0
    for start in ((0, 0), (1, PID), (0, PID)):          # (0, PID): left by an interrupted unpair
        start_restored = start if start[0] else (0, 0)
        for target in ((1, OTHER), (0, 0)):
            for fail in (0, 1, 2, 3):                   # 0: no power loss; n: write n and later fail
                call('nvsInit', start[0], start[1], fail)
                ok = call('nvsSave', *target)
                paired, pid, writes, bad, rp, rid = nv()
                assert bad == 0 and writes == (2 if fail in (0, 3) else fail), (start, target, fail, writes)
                assert not (paired and pid == 0), (start, target, fail, paired, pid)
                assert (rp, rid) in (start_restored, target, (0, 0)), (start, target, fail, rp, rid)
                if ok:
                    assert fail in (0, 3) and (paired, pid) == target and (rp, rid) == target
                else:
                    assert fail in (1, 2)
                    if fail == 1: assert (paired, pid) == start
                cases += 1; losses += fail != 0
    # The order itself: unpairing clears the flag first, pairing writes the id first.
    call('nvsInit', 1, PID, 2); assert not call('nvsSave', 0, 0) and nv()[:2] == (0, PID) and nv()[4:] == (0, 0)
    call('nvsInit', 0, 0, 2); assert not call('nvsSave', 1, OTHER) and nv()[:2] == (0, OTHER) and nv()[4:] == (0, 0)
    return cases, losses


def upload_messages():
    """/probe-bundle request state (BundleUpload, used by ServiceWeb.h, STA11): the handler
    sequence of ServiceWeb.h replayed here. A request rejected before the store was touched
    reports the stored bundle unchanged; one that reached the store's begin() reports it gone."""
    def text():
        n = call('upl', 9, 0)
        return bytes(mem.read(store, call('line'), call('line') + n)).decode()
    def request(files, bundle_end_ok=True):
        """files: list of (allowed, begin_ok, chunk results, total bytes, aborted). Returns
        (ok, message or None, store calls)."""
        calls = []
        for allowed, begin_ok, chunks, total, aborted in files:
            if call('upl', 1, int(allowed)):
                calls.append('begin'); call('upl', 2, int(begin_ok))
            for good in chunks:
                if call('upl', 3, 0):
                    calls.append('write'); call('upl', 4, int(good))
            if aborted:
                if call('upl', 6, 0): calls.append('abort')
                continue
            call('upl', 5, total)
        ok = bool(call('upl', 7, 0)) and bundle_end_ok
        started = call('upl', 8, 0) & 1
        if not ok and started: calls.append('abort')
        msg = None if ok else text()
        call('upl', 0, 0)
        return ok, msg, calls
    UNCHANGED = 'Upload rejected; the stored bundle is unchanged.'
    GONE = 'Probe bundle upload failed. The previous bundle is no longer valid; upload again.'
    call('upl', 0, 0)
    assert request([(True, True, [True, True], 9000, False)]) == (True, None, ['begin', 'write', 'write'])
    # Rejected before the store (not .bin, maintenance, update or restart pending, network off).
    assert request([(False, True, [True], 9000, False)]) == (False, UNCHANGED, ['abort'])
    assert request([]) == (False, UNCHANGED, [])                                    # no file part
    # The store was reached: the old bundle is invalid from begin() on.
    assert request([(True, False, [True], 9000, False)]) == (False, GONE, ['begin', 'abort'])
    assert request([(True, True, [True, False, True], 9000, False)]) == (False, GONE, ['begin', 'write', 'write', 'abort'])
    assert request([(True, True, [], 0, False)]) == (False, GONE, ['begin', 'abort'])          # empty file
    assert request([(True, True, [True], 0, True)]) == (False, GONE, ['begin', 'write', 'abort'])  # client abort
    assert request([(True, True, [True], 9000, False)], bundle_end_ok=False)[1:] == (GONE, ['begin', 'write', 'abort'])
    # A second file in one request fails it; a rejected second file after a good one too.
    assert request([(True, True, [True], 9000, False), (True, True, [True], 9000, False)]) == \
        (False, GONE, ['begin', 'write', 'abort'])
    # Each request starts clean: a rejection after a failed upload says unchanged again.
    assert request([(False, True, [], 0, False)]) == (False, UNCHANGED, ['abort'])


def service_flag(base):
    """LINK_R_SERVICE (LinkProtocol.h): with service mode on, ACKs carry the 3-byte body with the
    flag, but only in reply to a frame with RFLAGS (protocol 2 probes set it in every frame,
    protocol 1 probes never: they keep the 2-byte ACK, also without a HELLO since the station
    started); other replies are unchanged; off again, the 2-byte ACK means "no flags"."""
    s = Station(base, PID)
    assert not stat('service')
    r = s.feed(heartbeat(PID, 1, ACKWIN | RFLAGS, 0), 100000); s.done(101700)
    assert r['type'] == ACK and r['L'] == 10 and r['rflags'] == 0             # flag off: plain ACK
    call('service', 1); assert stat('service')
    # No HELLO since the station started (a probe that stayed linked across a restart): the
    # frame alone decides.
    assert stat('proto') == 0
    r = s.feed(heartbeat(PID, 2, ACKWIN | RFLAGS, 0), 200000); s.done(201700)
    assert r['type'] == ACK and r['L'] == 11 and r['rflags'] == 1 and r['ack_seq'] == 2   # protocol 2 probe
    assert s.reply_by() == 200000 + 3000 - 1280 - 200                         # same reply deadline
    r = s.feed(heartbeat(PID, 3, ACKWIN, 0), 250000); s.done(251700)
    assert r['type'] == ACK and r['L'] == 10 and r['rflags'] == 0 and r['ack_seq'] == 3   # protocol 1 probe
    assert s.feed(heartbeat(PID, 4, RFLAGS, 0), 300000) is None               # no window, no reply
    # HELLO of either protocol, then its heartbeats: the frames, not the HELLO, decide.
    for k, (proto, fl, length) in enumerate(((2, RFLAGS, 11), (1, 0, 10), (3, RFLAGS, 11), (2, 0, 10), (1, RFLAGS, 11))):
        t = 400000 + k * 200000
        r = s.feed(hello(PID, 4, ACKWIN | fl, 0, proto=proto), t); s.done(t + 1700)
        assert r['type'] == ACK and r['L'] == length and r['rflags'] == (length == 11) and stat('proto') == proto, proto
        r = s.feed(heartbeat(PID, 5, ACKWIN | fl, 0), t + 100000); s.done(t + 101700)
        assert r['L'] == length and r['rflags'] == (length == 11), proto
    # SLEEP and OTA replies carry no flags and keep their size.
    call('command', CMD['sleep'], 0)
    r = s.feed(heartbeat(PID, 6, ACKWIN | RFLAGS, 0), 1400000); s.done(1401700)
    assert r['type'] == SLEEP and r['L'] == 6 + 1 + 2                         # header + body + CRC
    call('command', CMD['wake'], 0)
    assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK
    r = s.feed(heartbeat(PID, 7, ACKWIN | RFLAGS, 0, batt=3000), 1500000); s.done(1501700)
    assert r['type'] == OTA_OFFER and r['L'] == 6 + 13 + 2
    call('command', CMD['update_off'], 0); call('clearBundle')
    call('service', 0)
    r = s.feed(heartbeat(PID, 8, ACKWIN | RFLAGS, 0), 1600000); s.done(1601700)
    assert r['type'] == ACK and r['L'] == 10 and r['rflags'] == 0
    # Pairing by protocol: 0 never, 1 (oldest supported), 2, 3 (this version) and newer do.
    for proto, pairs in ((0, False), (1, True), (2, True), (3, True), (255, True)):
        s = Station(base)
        s.poll(0); s.done(3000)
        r = s.feed(hello(PID, 1, ACKWIN, 0, proto=proto), 9000)
        assert bool(stat('paired')) == pairs and (r is not None) == pairs, proto
        if pairs: assert r['type'] == ACK and r['L'] == 10                    # flag off: plain ACK
    # Tolerant decoding: a body longer than the type's minimum (fields appended by a newer
    # probe) is accepted and the known fields are used; a shorter one is not.
    s = Station(base, PID)
    long_hb = frame(HEARTBEAT, PID, 1, bytes([ACKWIN, 0]) + (2950).to_bytes(2, 'little') + bytes([0xC4, 0x55, 0x66]))
    r = s.feed(long_hb, 100000); s.done(101700)
    assert r['type'] == ACK and stat('framesOk') == 1 and stat('battery') == 2950 and stat('probeRssi') == -60
    long_hello = hello(PID, 2, ACKWIN, 0, fw=FW_NEW)
    long_hello = frame(HELLO, PID, 2, long_hello[7:-2] + b'\x01\x02')
    r = s.feed(long_hello, 200000); s.done(201700)
    assert r['type'] == ACK and stat('framesOk') == 2 and stat('fw') == FW_NEW and stat('proto') == 2
    long_trig = frame(TRIGGERED, PID, 3, bytes([CONTACT, 1]) + (900).to_bytes(2, 'little') + bytes([0, 9]))
    assert s.feed(long_trig, 300000) is None and s.contact(300000) and stat('framesOk') == 3
    short_hb = frame(HEARTBEAT, PID, 4, bytes([ACKWIN, 1, 0, 0]))
    assert s.feed(short_hb, 400000) is None and stat('framesBad') == 1 and stat('framesOk') == 3


def service_gesture(base):
    """Stats::serviceHolds: the paired probe's contact held closed for 60 s (judged on frame
    end times), once per hold; a release, a link loss or unpairing restarts it. Raw contact
    state, also in fixed-latency mode."""
    HOLD = 60_000_000
    def hold(s, t0, until, trig):
        """TRIGGERED at t0, CONTACT heartbeats every 100 ms up to `until` (exclusive)."""
        s.feed(triggered(PID, 1, CONTACT, trig, age=900), t0); s.poll(t0)
        t, k = t0 + 100000, 0
        while t < until:
            k += 1
            if s.feed(heartbeat(PID, 2, CONTACT | (ACKWIN if k % 5 == 0 else 0), trig), t): s.done(t + 1700)
            s.poll(t)
            t += 100000
        return t
    for fixed in (False, True):
        s = Station(base, PID)
        if fixed: call('command', CMD['latency'], 12000)
        s.feed(heartbeat(PID, 0, 0, 0), 50000)
        t0 = 100000
        hold(s, t0, t0 + 59_900_001, 1)
        assert stat('serviceHolds') == 0 and stat('serviceHeld') == 59_900_000, fixed
        s.feed(released(PID, 3, 0, 1), t0 + 59_902_000)
        assert stat('serviceHeld') == 0 and stat('serviceHolds') == 0
        t1 = t0 + 61_000_000
        hold(s, t1, t1 + HOLD, 2)
        s.feed(heartbeat(PID, 4, CONTACT, 2), t1 + HOLD - 1)
        assert stat('serviceHolds') == 0 and stat('serviceHeld') == HOLD - 1
        s.feed(heartbeat(PID, 4, CONTACT, 2), t1 + HOLD)
        assert stat('serviceHolds') == 1 and stat('serviceHeld') == 0, fixed
        end = hold(s, t1 + HOLD + 100000, t1 + HOLD + 70_000_000, 2)           # still the same hold
        assert stat('serviceHolds') == 1
        s.feed(released(PID, 5, 0, 2), end)
        # A new closure counts again, also while the flag is already set (service mode on).
        call('service', 1)
        t2 = end + 1_000_000
        hold(s, t2, t2 + HOLD + 1, 3)
        assert stat('serviceHolds') == 2, fixed
        s.feed(released(PID, 6, 0, 3), t2 + HOLD + 50000)
        call('service', 0)
    # Link loss in the middle (seen by poll): the hold restarts with the next frame.
    s = Station(base, PID)
    t0 = 100000
    last = hold(s, t0, t0 + 30_000_000, 1) - 100000
    s.poll(last + 400000); assert stat('losses') == 1 and stat('serviceHeld') == 0
    resume = last + 500000
    hold(s, resume, resume + HOLD, 1)                         # the same closure, CONTACT on resume
    assert stat('serviceHolds') == 0 and stat('serviceHeld') == HOLD - 100000
    s.feed(heartbeat(PID, 7, CONTACT, 1), resume + HOLD); assert stat('serviceHolds') == 1
    # A frame without CONTACT (and the same count) opens the contact: the hold is over.
    s = Station(base, PID)
    hold(s, t0, t0 + 30_000_000, 1)
    s.feed(heartbeat(PID, 8, 0, 1), t0 + 30_000_000)
    hold(s, t0 + 30_100_000, t0 + 30_100_000 + HOLD, 2)
    assert stat('serviceHolds') == 0
    # Unpairing ends it; the newly paired probe starts from zero.
    s = Station(base, PID)
    hold(s, t0, t0 + 59_000_000, 1)
    call('command', CMD['pair'], 0)
    assert stat('serviceHeld') == 0
    s.feed(hello(PID, 1, ACKWIN | CONTACT, 1), t0 + 59_500_000)                # pairs again
    s.feed(heartbeat(PID, 2, CONTACT, 1), t0 + 59_800_000)
    assert stat('paired') and stat('serviceHolds') == 0 and stat('serviceHeld') == 300_000


def service_update(base):
    """S5: with the station in service mode (flag on) and the probe linked, a bundle stored and
    armed from the web page is offered in the probe's next reply window; the transfer then runs
    as usual (READY low) and the ACKs keep the flag."""
    s = Station(base, PID)
    call('service', 1)
    r = s.feed(hello(PID, 1, ACKWIN | RFLAGS, 0, fw=FW_OLD), 100000); s.done(101700)
    assert r['type'] == ACK and r['rflags'] == 1
    assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK  # bundleEnd(arm)
    o = s.feed(heartbeat(PID, 2, ACKWIN, 0), 200000); s.done(201700)
    assert o['type'] == OTA_OFFER and o['fw'] == FW_NEW and o['slot'] == 1
    d = s.feed(ota_req(PID, 3, OTA, 1, 0, FW_NEW), 220000); s.done(231000)
    assert d['type'] == OTA_DATA and d['data'] == IMG_B[:48] and not s.ready(231000) and s.state(231000) == ST['update']
    r = s.feed(heartbeat(PID, 4, ACKWIN | OTA | RFLAGS, 0), 300000); s.done(301700)
    assert r['type'] == ACK and r['rflags'] == 1
    call('command', CMD['update_off'], 0); call('clearBundle'); call('service', 0)


for base in BASES:
    pairing_and_wake(base)
print('PASS: broadcast WAKE cycle, sync hold, pairing by HELLO (never id 0), replies and their deadline, READY 350 ms '
      '(a frame stamped 2^31 us ahead is not linked), re-wake 1 s, foreign/bad frames, TX timeout.')
for base in BASES:
    contact_rules(base)
print('PASS: contact rules (TRIGGERED, RELEASED, CONTACT flag, trig_count change, HELLO and link-loss resync), link loss, hold.')
for base in BASES:
    commands(base)
print('PASS: sleep (READY low at once)/wake/hold, waking suspended (maintenance), pair, UART command parser, NVS pairing guard.')
for base in BASES:
    touch_stats(base)
print('PASS: touch-length statistics: each closure once by its first RELEASED heard (repeats, lost first RELEASED, '
      'missed closure; none without a RELEASED), bin edges, probe restart and new pairing, reset, NVS restore '
      '(layout check), saturation, parser; closures tripped by a later burst frame (first TRIGGERED lost).')
for base in BASES:
    service_flag(base)
    service_gesture(base)
    service_update(base)
print('PASS: service flag in ACKs (3-byte body only while on and only to frames with RFLAGS, never to protocol 1 '
      'probes, also without a HELLO since the start; other replies unchanged), '
      'pairing by protocol (1 and newer), tolerant decoding of longer bodies, service gesture (60 s on frame times, '
      'release at 59.9 s, once per hold, link loss, CONTACT-less frame, unpair, fixed latency), update armed in '
      'service mode offered at the next reply window.')
n, n_loss = pairing_save()
print('PASS: pairing saved as two NVS writes: %d cases (%d without power loss, %d with the power lost before, between '
      'or after the writes) leave the old pairing, the new one or none, never paired with id 0.' % (n, n - n_loss, n_loss))
upload_messages()
print('PASS: web bundle upload: a request rejected before the store reports the stored bundle unchanged, one that '
      'reached it (begin/write failure, empty file, client abort, second file) reports it gone.')
for base in BASES:
    ota_server(base)
print('PASS: OTA offer by slot, chunked image transfer, aborts, result handling, verify/fail/success, re-arm, '
      'READY low from transfer to verdict, lost OK results, update off ends the wait.')
for base in BASES:
    fixed_latency(base)
print('PASS: fixed-latency trips, late frames, minimum trip pulse, mode switch, re-closure during a pending trip.')
for base in BASES + (2**32 - 60_000_000,):
    late_trip(base)
print('PASS: late-trip error: trips up to 20 ms after the contact edge are fine, 1 us more latches it (READY low, loop '
      'open, state LATE); so does every closure without a known edge (CONTACT heartbeat, trig_count change, saturated '
      'age, HELLO, missed closure, OTA frames, a closure first seen after the link lapsed); held until the contact has '
      'been seen open for 2 minutes (each new closure restarts the wait, also one the station could not hear during a '
      'link lapse, seen by a changed trig_count; across a link loss and the 32-bit wrap); '
      'fixed-latency budget, a trip still shown, unpairing, hold/sleep states, off with lateUs = 0, cleared by a restart.')
bundle_store()
print('PASS: bundle storage: streamed erase/write, validation, invalidation, truncation, oversize.')
result = {'passed': True, 'timer_bases': list(BASES),
          'scope': 'StationLink and ProbeBundleStore logic with simulated radio timing and NOR flash; CC1101, ESP32 tasks and real probe untested.'}
(ROOT / 'station-link-validation.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
