"""Station link logic: waking, pairing (by protocol), READY (also low under sleep and during an
update), contact rules, replies and their deadlines, the service flag in the ACK (2- and 3-byte
bodies, only to frames with RFLAGS: never to protocol 1 probes), tolerant decoding of longer bodies, the service gesture (contact held
60 s), commands, OTA server (also started from service mode), fixed-latency trips (also with
contact bounce), the late-trip error (READY low until 2 minutes after the release), touch-length
statistics, timer wrap, the
pairing save order (StationLink.h), probe bundle storage and the web upload's request state
(ProbeBundleStore.h); protocol 4: the status tail and DIRECTIVE codecs, the probe config / reset /
awake / sim parser, the desired-set NVS blob, the parameter push and its gating, budgets, failure
marks, restart strikes and conflicts, READY in PROBE_SETUP, LINK_R_QUERY, the one-shot slots and the
reboot detection, and the operator text of ProbeParamText.h (table, replies, event lines, /status JSON);
protocol 5: the link metrics (window counts, sequence losses, the RX quality poll and report
decomposition, loss and relink records) and the text of LinkStatsText.h.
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
           stats_save=12, stats_reset=13, rxq=22)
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
    elif t == DIRECTIVE: assert len(b) >= 2; m.update(dir_id=b[0], op=b[1], args=bytes(b[2:]))
    else: raise AssertionError('unexpected station frame type %x' % t)
    return m

# ---- Protocol 4: status tail, DIRECTIVE, remote parameters ------------------------------------
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_testlib as pl  # noqa: E402  (cfg_block, cfg_id and the table mirror)
DIRECTIVE, R_QUERY = 0x87, 0x02
D_CONFIG, D_DEFAULTS, D_RESET, D_AWAKE, D_SIM = 1, 2, 3, 4, 5
DR_NONE, DR_APPLIED, DR_ACCEPTED, DR_BUSY, DR_RANGE, DR_FORMAT, DR_UNSUPPORTED = range(7)
SRC_DEFAULTS, SRC_PROBATION, SRC_CONFIRMED = 0, 1, 2
RV_NONE, RV_LINK_LOST, RV_LINK_TIMEOUT, RV_SLEEP, RV_DEFAULTS = range(5)
P_CHECKIN, P_BOOT, P_AWAKE, P_SIM = 1, 2, 4, 8
PS = {n: i for i, n in enumerate('disabled unknown old_proto old_layout defaults pending sent probation in_sync '
                                 'failed_no_answer failed_link failed_restart rejected layout conflict unknown_set'.split())}
PT_NONE, PT_DESIRED, PT_DEFAULTS = 0, 1, 2
PM = {n: i for i, n in enumerate('none no_answer link restart rejected layout conflict defaults_failed'.split())}
SL = {n: i for i, n in enumerate('none pending sent accepted running done ended failed rejected unsupported expired '
                                 'cancelled'.split())}
SU = {n: i for i, n in enumerate('none reading sending conflict reset unknown_set'.split())}
CMD.update(config_show=14, config_set=15, config_default=16, config_retry=17, config_error=18, reset=19, awake=20, sim=21)
RES_UNCHANGED = 4
CE = {n: i for i, n in enumerate('none unknown_name not_a_number out_of_range missing_value'.split())}
STAT.update(directives=54, configs=55, checkins=56, oneWay=57, queries=58)
ST['setup'] = 8
PI = {n: i for i, n in enumerate('state target mark field sends desiredId strikes watchId overrides suspect cfgGen evGen '
                                 'matched tailKnown oldKnown queries nextId inflight inflightId inflightOp lastSentId '
                                 'evKind evState evOp setupHold match gen idSeeded evResult'.split())}
def pi(name): return call('paramInfo', PI[name]) & 0xFFFFFFFF
def slot(op, k=0): return call('slotInfo', op, k) & 0xFFFFFFFF
def tl(cfg_id=0, src=SRC_DEFAULTS, reason=RV_NONE, pflags=0, dir_id=0, op=0, res=0, det=0, layout=1):
    return pl.tail(layout, cfg_id, src, reason, pflags, dir_id, op, res, det)

class P4:
    """A protocol 4 probe as the station sees it (written from docs/probe-link.md, independently of
    probe_core.c): frames with the status tail where the probe sends it (HELLO always; a heartbeat
    with a window, the contact open and a check-in or a pending report), and what it does with the
    station's replies. Knobs: busy (BUSY to CONFIG/DEFAULTS/SIM), deaf (ignores every reply),
    sim (simulator result, None = no simulator), refuse (answer RANGE to CONFIG), other_layout
    (answer UNSUPPORTED/layout to CONFIG), trig (trig_count in its frames)."""
    def __init__(p, s, t0=1000, pid=None, reset=1):
        p.s, p.pid, p.t, p.reset = s, PID if pid is None else pid, t0, reset
        p.seq = 0
        p.trig = 0
        p.cfg_id, p.src, p.reason = 0, SRC_DEFAULTS, RV_NONE
        p.boot, p.awake, p.report, p.tail_out, p.force = True, False, False, False, False
        p.dir = (0, 0, 0, 0)  # dir_id, op, result, det
        p.busy = p.deaf = p.refuse = p.other_layout = False
        p.sim = None
        p.replies = []
    def tail(p, checkin=False):
        pf = (P_BOOT if p.boot else 0) | (P_CHECKIN if checkin else 0) | (P_AWAKE if p.awake else 0) | (P_SIM if p.sim is not None else 0)
        return tl(p.cfg_id, p.src, p.reason, pf, *p.dir)
    def frame(p, kind='hb', win=True, contact=False, checkin=False, tail=None, flags=0, seq=None):
        fl = RFLAGS | flags | (ACKWIN if win or checkin or p.force else 0) | (CONTACT if contact else 0)
        if tail is None:
            tail = kind == 'hello' or (bool(fl & ACKWIN) and not contact and (checkin or p.report))
        tb = p.tail(checkin) if tail else b''
        p.tail_out = bool(tb)
        p.force = False
        sq = p.seq if seq is None else seq
        p.seq = (sq + 1) & 0xFF
        if kind == 'hello':
            return frame(HELLO, p.pid, sq, bytes([fl, p.trig]) + (2950).to_bytes(2, 'little') + (0x00010000).to_bytes(4, 'little') +
                         bytes([p.reset, 0xC4, 4]) + tb)
        return frame(HEARTBEAT, p.pid, sq, bytes([fl, p.trig]) + (2950).to_bytes(2, 'little') + bytes([0xC4]) + tb)
    def send(p, kind='hb', dt=100000, lost=False, **kw):
        """Sends one frame dt after the last one; returns the station's reply (parsed) or None."""
        p.t += dt
        f = p.frame(kind, **kw)
        if lost:  # the station did not hear it
            return None
        r = p.s.feed(f, p.t)
        if r:
            p.s.done(p.t + 1700)
            p.replies.append(r)
            if not p.deaf:
                p.take(r)
        return r
    def take(p, r):
        if p.tail_out: p.report = False
        p.tail_out = False
        p.boot = False
        if r['type'] == ACK and r['rflags'] & R_QUERY: p.report = True
        if r['type'] == SLEEP:
            p.awake = False
            if p.src != SRC_DEFAULTS: p.cfg_id, p.src, p.reason = 0, SRC_DEFAULTS, RV_SLEEP
        if r['type'] != DIRECTIVE or not r['dir_id']:
            return
        op, a = r['op'], r['args']
        res, det = DR_APPLIED, 0
        if op == D_CONFIG:
            if p.busy: res = DR_BUSY
            elif p.other_layout or not a or a[0] != 1: res, det = DR_UNSUPPORTED, 1
            elif len(a) < 20: res = DR_FORMAT
            elif p.refuse: res, det = DR_RANGE, 2
            else:
                nid = pl.cfg_id(a)
                if not (p.src != SRC_DEFAULTS and nid == p.cfg_id): p.cfg_id, p.src, p.reason = nid, SRC_PROBATION, RV_NONE
        elif op == D_DEFAULTS:
            if p.busy: res = DR_BUSY
            elif p.src != SRC_DEFAULTS: p.cfg_id, p.src, p.reason = 0, SRC_DEFAULTS, RV_DEFAULTS
        elif op == D_RESET: res = DR_ACCEPTED
        elif op == D_AWAKE:
            if not a: res = DR_FORMAT
            elif a[0] > 180: res = DR_RANGE
            else: p.awake = a[0] > 0
        elif op == D_SIM:
            if p.busy: res = DR_BUSY
            elif p.sim is None: res, det = DR_UNSUPPORTED, 2
            else: res = p.sim
        else: res = DR_UNSUPPORTED
        p.dir = (r['dir_id'], op, res, det)
        p.report = p.force = True
    def confirm(p):  # the probation is over at the next reply (the probe's clock)
        if p.src == SRC_PROBATION: p.src = SRC_CONFIRMED; p.report = True
    def sniff(p, reason=None):  # a probe-initiated sniff: back to defaults
        if p.src != SRC_DEFAULTS:
            p.cfg_id, p.reason = 0, reason if reason is not None else (RV_LINK_LOST if p.src == SRC_PROBATION else RV_LINK_TIMEOUT)
            p.src = SRC_DEFAULTS
        p.awake = False
    def became(p, cfg_id, src, reason=RV_NONE):  # its set changed without us (another station): reported
        p.cfg_id, p.src, p.reason, p.report = cfg_id, src, reason, True
    def restart(p, reset=1):
        p.cfg_id, p.src, p.reason, p.boot, p.awake, p.report, p.dir, p.seq = 0, SRC_DEFAULTS, RV_NONE, True, False, False, (0, 0, 0, 0), 0
        p.reset = reset
    def tick(p, **kw):
        """The next heartbeat (100 ms grid): a reply window every 5th, or out of turn after a
        directive. Returns (window?, reply)."""
        win = p.force or getattr(p, 'hb', 0) >= 4 or kw.get('checkin', False)  # a check-in forces the window
        r = p.send('hb', win=win, **kw)
        p.hb = 0 if win else getattr(p, 'hb', 0) + 1
        return win, r
    def window(p, **kw):
        """Heartbeats up to and including the next one with a reply window; returns its reply."""
        while True:
            win, r = p.tick(**kw)
            if win:
                return r
    def hello(p, dt=100000, **kw):
        p.hb = 0
        return p.send('hello', dt=dt, **kw)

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
    # No HELLO since the station started (a probe that stayed linked across a restart): the
    # frame alone decides. A frame with RFLAGS and no status tail is also asked for the tail
    # (LINK_R_QUERY, protocol 4) until the probe turns out to be older (a frame without RFLAGS
    # here).
    r = s.feed(heartbeat(PID, 1, ACKWIN | RFLAGS, 0), 100000); s.done(101700)
    assert r['type'] == ACK and r['L'] == 11 and r['rflags'] == R_QUERY       # service off: only the query
    call('service', 1); assert stat('service')
    assert stat('proto') == 0
    r = s.feed(heartbeat(PID, 2, ACKWIN | RFLAGS, 0), 200000); s.done(201700)
    assert r['type'] == ACK and r['L'] == 11 and r['rflags'] == 1 | R_QUERY and r['ack_seq'] == 2   # protocol 2+ probe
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


# ---- Protocol 4: remote parameters and directives ------------------------------------------------
BLK = pl.cfg_block(link_timeout=60, trigger_burst=3)  # ID 0x47E5 (the pinned vector)
def set_desired(**fields):
    for k, v in fields.items():
        assert call('cfgSet', pl.CFG_INDEX[k], v) in (RES_OK, RES_UNCHANGED), k

# ProbeParamText.h, formatted by the station's link state (station_link_wasm.cpp paramText()).
def ptext(kind, now=0, a=0, b=0, size=0):
    n = call('paramText', kind, now % 2**32, a, b, size)
    return bytes(mem.read(store, call('text'), call('text') + n)).decode('ascii')
def run_cmd(text, now, saved=1):
    """What station.ino probeExtraCommand() replies: parse, Link::apply(), the reply text
    (saved = the NVS write of a changed desired set succeeded)."""
    mem.write(store, text.encode() + b'\0', call('line'))
    c = call('parse2', 9)
    if c == CMD['config_error']: return ptext(6)
    if c == CMD['config_show']: return ptext(1, now)
    r = call('command', c, call('parse2', 4))
    if c in (CMD['config_set'], CMD['config_default'], CMD['config_retry']): return ptext(4, now, r, saved)
    assert c in (CMD['reset'], CMD['awake'], CMD['sim']), (text, c)
    return ptext(5, now, r)
SLOT_TEXT = 'none pending sent accepted running done ended failed rejected unsupported expired cancelled'.split()
def status_json(now, size=2560):
    """The fragment statusJson() appends to /status (station.ino: a 2048-byte buffer), parsed the way
    the service page does (r.json()); its structure as the page reads it: params.rows by index
    [name, unit, desired|null, default, min, max, zeroOk, probe|null]. Returns the parsed object."""
    frag = ptext(0, now, size=size)
    assert frag.startswith(',') and len(frag) < size - 1, (len(frag), frag[-40:])  # never cut
    d = json.loads('{' + frag[1:] + '}')
    assert set(d) == {'setup', 'params', 'directives', 'checkins', 'oneWay', 'dcdc'}, sorted(d)
    pr = d['params']
    assert set(pr) == {'state', 'reason', 'desired', 'probe', 'source', 'revert', 'layout', 'sends', 'rows'}, sorted(pr)
    assert isinstance(pr['state'], str) and isinstance(pr['sends'], int) and len(pr['rows']) == 9
    for row, (name, unit, dflt, lo, hi, zok, scale, word) in zip(pr['rows'], pl.CFG):
        assert len(row) == 8 and row[:2] == [name, unit] and row[3:7] == [dflt, lo, hi, bool(zok)], row
        assert (row[2] is None or isinstance(row[2], int)) and (row[7] is None or isinstance(row[7], int)), row
    assert set(d['directives']) == {'reset', 'awake', 'sim', 'dcdc'}
    for v in d['directives'].values():
        assert v['state'] in SLOT_TEXT, v
    assert set(d['dcdc']) == {'support', 'dry', 'state', 'wait', 'left', 'attempt', 'onS', 'keep', 'lease', 'close', 'refused', 'src',
                              'openAtBoot', 'auto', 'failed', 'fail', 'last'}, sorted(d['dcdc'])
    return d

def decode_tail():
    def dec(f, k):
        mem.write(store, f, call('rx'))
        return call('decode', len(f), 0) and call('decode', len(f), k)
    t = tl(0x47E5, SRC_CONFIRMED, RV_LINK_LOST, P_BOOT | P_AWAKE, 9, D_CONFIG, DR_APPLIED, 0)
    h4 = hello(PID, 1, ACKWIN | RFLAGS, 0, proto=4)
    h4 = frame(HELLO, PID, 1, h4[7:-2] + t)
    hb4 = frame(HEARTBEAT, PID, 2, heartbeat(PID, 2, ACKWIN | RFLAGS, 0)[7:-2] + t)
    for f, n in ((h4, 19), (hb4, 13)):
        assert f[0] == 6 + n + 2 and dec(f, 1) == 1
        assert [dec(f, k) for k in range(2, 9)] == [1, 0x47E5, SRC_CONFIRMED | RV_LINK_LOST << 2, P_BOOT | P_AWAKE, 9,
                                                     D_CONFIG << 4 | DR_APPLIED, 0]
    for f in (hello(PID, 1, ACKWIN, 0), heartbeat(PID, 2, 0, 0), released(PID, 3, 0, 1, age=5)):  # protocol 3 frames
        assert dec(f, 0) and not dec(f, 1)
    # A body between the minimum and minimum + 8 carries no tail (only appended fields of a later version).
    assert dec(frame(HEARTBEAT, PID, 2, bytes([0, 0, 0, 0, 0, 1, 2, 3])), 0) and not dec(frame(HEARTBEAT, PID, 2, bytes(12)), 1)
    for n in range(0, 51):
        d = frame(DIRECTIVE, PID, 4, bytes([7, D_AWAKE]) + bytes(range(n)))
        assert dec(d, 9) == DIRECTIVE and dec(d, 10) == 7 and dec(d, 11) == D_AWAKE and dec(d, 12) == n and dec(d, 13) == 9
    assert not dec(frame(DIRECTIVE, PID, 4, bytes([7])), 0)
    # link_append_tail: length byte and CRC rewritten.
    base = heartbeat(PID, 5, ACKWIN | RFLAGS, 3)
    mem.write(store, base + bytes(16), call('rx'))
    n = call('appendTail', 1, 0x1234, SRC_PROBATION, P_CHECKIN, 7 | (D_SIM << 4 | DR_RANGE) << 8 | 4 << 16)
    out = bytes(mem.read(store, call('rx'), call('rx') + n))
    assert out == frame(HEARTBEAT, PID, 5, base[7:-2] + tl(0x1234, SRC_PROBATION, 0, P_CHECKIN, 7, D_SIM, DR_RANGE, 4)), out.hex()

def parse_commands():
    def p(text):
        mem.write(store, text.encode() + b'\0', call('line'))
        return tuple(call('parse2', k) & 0xFFFFFFFF for k in (9, 4, 0, 1, 2))
    assert p('probe config')[0] == CMD['config_show'] and p('probe config retry')[0] == CMD['config_retry']
    assert p('probe config default')[:2] == (CMD['config_default'], 0xFF)
    assert p('probe reset')[0] == CMD['reset']
    for i, (name, unit, d, lo, hi, zok, scale, word) in enumerate(pl.CFG):
        assert p('probe config default ' + name)[:2] == (CMD['config_default'], i), name
        for v in (lo, hi) + ((0,) if zok else ()):
            assert p('probe config set %s %d' % (name, v))[:2] == (CMD['config_set'], i << 16 | v), (name, v)
        for v in (lo - 1, hi + 1, 65535) + (() if zok else (0,)):
            if v == 0 and zok or (v == lo - 1 and zok and v == 0):
                continue
            r = p('probe config set %s %d' % (name, v))
            assert r[0] == CMD['config_error'] and r[2:] == (CE['out_of_range'], i, v), (name, v, r)
    r = p('probe config set trigger_burst 12345678')  # 8 digits
    assert r[0] == CMD['config_error'] and r[2] == CE['out_of_range'] and r[4] == 0xFFFFFFFF
    assert p('probe config set trigger_burst 6x')[2:4] == (CE['not_a_number'], 1)
    assert p('probe config set trigger_burst -3')[2] == CE['not_a_number']
    assert p('probe config set burst 3')[2] == CE['unknown_name'] and call('parse2', 3) == len('probe config set ')
    assert p('probe config set trigger_burstx 3')[2] == CE['unknown_name']
    assert p('probe config set trigger_burst')[2:4] == (CE['missing_value'], 1)
    assert p('probe config set trigger_burst ')[2] == CE['missing_value']
    assert p('probe config set')[2] == CE['missing_value'] and p('probe config set ')[2] == CE['unknown_name']
    assert p('probe config default burst')[:3] == (CMD['config_error'], 0, CE['unknown_name'])
    assert p('probe config default trigger_burst x')[2] == CE['unknown_name']
    for text, arg in (('1', 1), ('10', 1), ('11', 2), ('45', 5), ('600', 60), ('1800', 180), ('off', 0)):
        assert p('probe awake ' + text)[:2] == (CMD['awake'], arg), text
    for text in ('0', '1801', '99999', 'x', '', ' 5'):
        assert p('probe awake ' + text)[0] == CMD['invalid'], text
    for text, arg in (('0', 0), ('253', 253), ('on', 0xFE), ('off', 0xFF)):
        assert p('probe sim ' + text)[:2] == (CMD['sim'], arg), text
    for text in ('254', '255', '1000', 'x', ''):
        assert p('probe sim ' + text)[0] == CMD['invalid'], text
    for text in ('probe configs', 'probe config sets', 'probe resets', 'probe awake', 'probe sim'):
        assert p(text)[0] == CMD['invalid'], text
    # The older commands keep their codes.
    for word in ('status', 'sleep', 'wake', 'hold', 'pair', 'update'): assert p('probe ' + word)[0] == CMD[word]
    assert p('probe latency 6500')[:2] == (CMD['latency'], 6500) and p('probe stats reset')[0] == CMD['stats_reset']
    assert p('probe rxq')[0] == CMD['rxq'] and p('probe rxq 1')[0] == CMD['invalid'] and p('probe rxqs')[0] == CMD['invalid']

def desired_blob():
    call('init')
    assert call('desiredBlob') == 28
    blob = bytes(mem.read(store, call('line'), call('line') + 28))
    assert blob == (0x31474643).to_bytes(4, 'little') + bytes([1, 0]) + b'\xff' * 18 + bytes(4)  # the default object
    assert call('paramInfo', PI['desiredId']) == 0 and pi('cfgGen') == 0
    # Set and default bump cfgGeneration; the same value again, retry and a restore do not.
    assert call('cfgSet', 0, 60) == RES_OK and call('cfgSet', 1, 3) == RES_OK and pi('cfgGen') == 2
    assert pi('desiredId') == 0x47E5 and pi('gen') == 0
    assert call('cfgSet', 1, 3) == RES_UNCHANGED and pi('cfgGen') == 2
    assert call('cfgSet', 1, 6) == RES_INVALID and call('cfgSet', 9, 3) == RES_INVALID and pi('cfgGen') == 2
    assert call('cfgRetry') == RES_INFO and pi('cfgGen') == 2  # nothing to retry
    call('desiredBlob')
    good = bytes(mem.read(store, call('line'), call('line') + 28))
    assert good[4:24] == BLK
    call('init')
    mem.write(store, good, call('line'))
    assert call('desiredLoad', 28) == 1 and pi('desiredId') == 0x47E5 and pi('cfgGen') == 0
    assert call('cfgDefault', 1) == RES_OK and call('desiredValue', 1) == 0xFFFF and pi('cfgGen') == 1
    assert call('cfgDefault', 1) == RES_UNCHANGED and call('cfgDefault', 0xFF) == RES_OK and pi('desiredId') == 0
    assert call('cfgDefault', 0xFF) == RES_UNCHANGED and pi('cfgGen') == 2
    # Anything else gives the defaults: bad magic, layout, reserved byte, a value out of range, 0
    # where it is not allowed, a wrong size.
    bad = []
    for off, val in ((0, 0x44), (4, 2), (24, 1), (27, 9)):
        b = bytearray(good); b[off] = val; bad.append(bytes(b))
    b = bytearray(good); b[6:8] = (301).to_bytes(2, 'little'); bad.append(bytes(b))
    b = bytearray(good); b[8:10] = (0).to_bytes(2, 'little'); bad.append(bytes(b))
    for b in bad:
        call('init'); call('cfgSet', 4, 500)
        mem.write(store, b, call('line'))
        assert call('desiredLoad', 28) == 0 and pi('desiredId') == 0 and call('desiredValue', 4) == 0xFFFF, b.hex()
    b = bytearray(good); b[20:22] = (0).to_bytes(2, 'little')  # service_blink_period 0: allowed
    call('init'); mem.write(store, bytes(b), call('line'))
    assert call('desiredLoad', 28) == 1 and call('desiredValue', 7) == 0
    assert call('desiredLoad', 27) == 0

def gen_clash():
    """Two blocks with equal CRC found by linear algebra over GF(2) (the CRC is affine in the
    message bits); the station must give the second one gen 1 when the probe runs the first."""
    def block(a, b): return pl.cfg_block(link_timeout=a, led_period=b)
    b0 = 1000
    cols = [pl.crc16(block(60, b0 ^ (1 << k))) ^ pl.crc16(block(60, b0)) for k in range(16)]
    def solve(target):  # the b with crc16(block(a, b)) == target for a fixed a (Gaussian elimination)
        rows = [(cols[k], 1 << k) for k in range(16)]
        basis = []
        for v, m in rows:
            for bv, bm in basis:
                if v ^ bv < v: v, m = v ^ bv, m ^ bm
            if v: basis.append((v, m)); basis.sort(reverse=True)
        x, mask = target, 0
        for bv, bm in basis:
            if x ^ bv < x: x, mask = x ^ bv, mask ^ bm
        return None if x else mask
    X = block(60, b0)
    found = None
    for a in range(5, 301):
        if a == 60: continue
        d = solve(pl.crc16(block(a, b0)) ^ pl.crc16(X))
        if d is not None and 200 <= (b0 ^ d) <= 10000:
            found = (a, b0 ^ d); break
    assert found, 'no clash found'
    a2, b2 = found
    assert pl.cfg_id(block(a2, b2)) == pl.cfg_id(X) and block(a2, b2) != X
    # The probe runs X (confirmed); the operator moves to Y in two single-field steps.
    s = Station(0, PID)
    set_desired(link_timeout=60, led_period=b0)
    assert pi('desiredId') == pl.cfg_id(X) and pi('gen') == 0
    p = P4(s); p.cfg_id, p.src = pl.cfg_id(X), SRC_CONFIRMED
    p.hello()
    assert pi('match')
    assert call('cfgSet', 0, a2) == RES_OK and pi('gen') == 0                          # one field: never a clash
    assert call('cfgSet', 4, b2) == RES_OK and pi('gen') == 1 and pi('desiredId') != pl.cfg_id(X)
    assert not pi('match') and pi('desiredId') == pl.cfg_id(pl.cfg_block(gen=1, link_timeout=a2, led_period=b2))
    # One-field changes from gen 0 always keep gen 0 (CRC-16 detects every 16-bit burst).
    call('init')
    rng2 = random.Random(16)
    for _ in range(300):
        i = rng2.randrange(9); _, _, d, lo, hi, zok, _, _ = pl.CFG[i]
        v = rng2.randint(lo, hi)
        r = call('cfgSet', i, v)
        assert r in (RES_OK, RES_UNCHANGED) and pi('gen') == 0, (i, v)

def config_push(base):
    s = Station(base, PID)
    set_desired(link_timeout=60, trigger_burst=3)
    p = P4(s)
    p.dir = (41, D_SIM, DR_UNSUPPORTED, 2)  # what it reported before the station restarted
    assert not s.ready(p.t)
    r = p.hello()
    assert r['type'] == DIRECTIVE and r['op'] == D_CONFIG and r['args'] == BLK and r['dir_id'] == 42 and r['L'] == 6 + 22 + 2
    assert s.reply_by() == p.t + 3000 - 1280 - 200 and stat('directives') == 1 and stat('configs') == 1
    assert not s.ready(p.t) and s.state(p.t) == ST['setup'] and call('setupReason') == SU['sending']
    d = status_json(s.t(p.t))
    assert d['setup'] == 'sending probe parameters' and d['params']['state'] == 'sent 1/6' and d['params']['probe'] is None
    assert d['params']['source'] == 'defaults' and d['params']['rows'][0][2] == 60 and d['params']['rows'][0][7] == 30
    win, r = p.tick()  # forced window: the report with the new ID
    assert win and r['type'] == ACK and s.ready(p.t) and pi('state') == PS['probation'] and pi('watchId') == 0x47E5
    p.confirm(); r = p.window()
    assert r['type'] == ACK and s.ready(p.t)
    r = p.window()
    assert pi('state') == PS['in_sync'] and pi('watchId') == 0 and s.ready(p.t) and pi('evState') == PS['in_sync']
    assert stat('directives') == 1  # one packet
    assert ptext(2) == 'Probe parameters 47E5 confirmed (2 changed from the defaults).'
    d = status_json(s.t(p.t))
    assert d['setup'] is None and d['params']['state'] == 'in sync' and d['params']['desired'] == d['params']['probe'] == '47E5'
    assert d['params']['source'] == 'confirmed' and [r[7] for r in d['params']['rows'][:3]] == [60, 3, 2]
    assert ptext(3, s.t(p.t)) == ('Parameters desired=47E5 probe=47E5 confirmed revert=none state=in sync sends=0/6 | reset=- '
                                  'awake=- sim=- dcdc=- | checkins=0 one_way=0 directives=1 queries=0')
    # `probe config` as documented in docs/probe-link.md.
    t = ptext(1, s.t(p.t)).split('\n')
    assert t[:5] == ['Probe parameters (layout 1): desired 47E5 (2 changed), probe 47E5 confirmed, state in sync, sends 0/6.',
                     'name                  unit    desired   probe   default  range',
                     'link_timeout          s       60 *      60      30       5-300',
                     'trigger_burst         frames  3 *       3       5        2-5',
                     'release_debounce      ms      default   2       2        1-10'], t[:5]
    assert t[10:] == ['service_blink_time    s       default   120     120      0 (while the service flag is set) or 10-1800',
                      "* = set by you; default = the probe's built-in value; probe ? = not known.",
                      'Directives: reset -, awake -, sim -, dcdc -.'], t[10:]
    # All-default desired, probe on its defaults: no push, READY at once.
    s = Station(base, PID); p = P4(s)
    assert p.hello()['type'] == ACK and s.ready(p.t) and pi('state') == PS['defaults'] and stat('directives') == 0
    # A probe on a station set with the target DEFAULTS: one DEFAULTS op.
    s = Station(base, PID); p = P4(s); p.cfg_id, p.src = 0x1234, SRC_CONFIRMED
    r = p.hello()
    assert r['type'] == DIRECTIVE and r['op'] == D_DEFAULTS and r['args'] == b'' and r['L'] == 10 and not s.ready(p.t)
    win, r = p.tick()
    assert win and r['type'] == ACK and s.ready(p.t) and pi('state') == PS['defaults']

def config_gating(base):
    def fresh_pair(**probe):
        s = Station(base, PID); set_desired(trigger_burst=3)
        p = P4(s)
        for k, v in probe.items(): setattr(p, k, v)
        return s, p
    # No DIRECTIVE to a frame with CONTACT, OTA or TRIAL (the probe's trial is confirmed by a plain ACK).
    for flags in (CONTACT, OTA, TRIAL):
        s, p = fresh_pair()
        r = p.send('hello', flags=flags)
        assert r['type'] == ACK and stat('directives') == 0, flags
    # With the contact closed at the station although the frame has no CONTACT: a window heartbeat
    # whose trig_count changed (a closure missed in full) closes it; the next one opens it again.
    s, p = fresh_pair()
    p.hello(); p.tick()
    assert pi('match') and stat('directives') == 1
    set_desired(trigger_burst=4)  # a push is wanted
    p.trig = 1
    r = p.send('hb', win=True)
    assert r['type'] == ACK and s.contact(p.t) and stat('directives') == 1 and stat('closures') == 1
    r = p.send('hb', win=True)
    assert not s.contact(p.t) and r['type'] == DIRECTIVE and r['op'] == D_CONFIG and stat('directives') == 2
    # Not linked by a tail yet, an older probe, another layout, directives off.
    s, p = fresh_pair()
    assert p.send('hb', tail=False)['type'] == ACK and stat('directives') == 0
    s, p = fresh_pair()
    assert s.feed(hello(PID, 1, ACKWIN | RFLAGS, 0, proto=3), 5000)['type'] == ACK and pi('oldKnown') and stat('directives') == 0
    s, p = fresh_pair()
    r = s.feed(frame(HELLO, PID, 0, hello(PID, 0, ACKWIN | RFLAGS, 0, proto=4)[7:-2] + tl(layout=2, pflags=P_BOOT)), 5000)
    assert r['type'] == ACK and pi('state') == PS['old_layout'] and s.ready(5000)
    s, p = fresh_pair(); call('directives', 0)
    r = p.hello()
    assert r['type'] == ACK and r['rflags'] == 0 and stat('directives') == 0 and pi('state') == PS['disabled'] and s.ready(p.t)
    # OTA_TRANSFER / OTA_VERIFY: no DIRECTIVE.
    for st in (OTA_TRANSFER, OTA_VERIFY):
        s, p = fresh_pair()
        assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK
        p.hello(); s.done(p.t + 2000)  # the OFFER goes first (OFFER > params)
        assert p.replies[-1]['type'] == OTA_OFFER
        s.feed(ota_req(PID, 3, OTA | RFLAGS, 1, 0, FW_NEW), p.t + 20000); s.done(p.t + 31000)
        if st == OTA_VERIFY:
            for i in range(3): s.feed(ota_result(PID, 4, OTA | RFLAGS, 0, FW_NEW), p.t + 40000 + 3600 * i)
        assert stat('otaState') == st
        p.t += 50000
        # A probe still transferring says OTA (a frame without it ends OTA_TRANSFER); in OTA_VERIFY
        # the old image's frame before its reset carries no flag that gates.
        r = p.send('hb', flags=OTA if st == OTA_TRANSFER else 0)
        assert r['type'] in (ACK,) and stat('directives') == 0 and stat('otaState') == st, (st, r)
        call('clearBundle')
    # Priority: one-shot > SLEEP > OFFER > params > ACK. A RESET waits for a frame without BOOT
    # (see directives()); nothing goes before it meanwhile: not SLEEP, which would swallow it.
    s, p = fresh_pair()
    assert call('command', CMD['reset'], 0) == RES_OK and call('command', CMD['sleep'], 0) == RES_OK
    r = p.hello()
    assert r['type'] == ACK and slot(D_RESET) == SL['pending'] and stat('sleeps') == 0
    r = p.window()
    assert r['type'] == DIRECTIVE and r['op'] == D_RESET and slot(D_RESET) == SL['sent']
    assert p.send('hb', win=True)['type'] == SLEEP  # the next window: SLEEP before the push (sniff reverts anyway)
    s, p = fresh_pair()
    assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK
    assert p.hello()['type'] == OTA_OFFER and stat('directives') == 0
    call('clearBundle')
    # One per window, RESET > AWAKE > SIM.
    s, p = fresh_pair(sim=DR_APPLIED)
    for c, a in (('sim', 3), ('awake', 6), ('reset', 0)): assert call('command', CMD[c], a) == RES_OK
    r = p.hello(); assert r['type'] == ACK and stat('directives') == 0  # BOOT: neither the RESET nor what it would undo
    r = p.window(); assert r['op'] == D_RESET
    win, r = p.tick(); assert win and r['op'] == D_AWAKE
    win, r = p.tick(); assert win and r['op'] == D_SIM
    win, r = p.tick(); assert win and r['op'] == D_CONFIG
    win, r = p.tick(); assert win and r['type'] == ACK

def config_lost_and_budget(base):
    s = Station(base, PID); set_desired(trigger_burst=3)
    p = P4(s); p.deaf = True  # the probe never hears our replies
    r = p.hello(); assert r['op'] == D_CONFIG
    first = r['dir_id']
    # CONTACT frames are not judged; the next eligible frame without the result proves the loss.
    p.send('hb', contact=True); assert pi('inflight') and pi('sends') == 1
    n = 1
    while n < 6:
        r = p.window()
        assert r['type'] == DIRECTIVE and r['op'] == D_CONFIG, n
        n += 1
        assert pi('sends') == n and r['dir_id'] != first or n == 1
    r = p.window()
    assert r['type'] == ACK and pi('mark') == PM['no_answer'] and pi('target') == PT_DEFAULTS and s.ready(p.t)
    assert pi('state') == PS['failed_no_answer'] and stat('configs') == 6 and pi('evState') == PS['failed_no_answer']
    assert ptext(2) == "Probe parameters FAILED: no answer after 6 tries; trying again at the probe's next wake."
    d = status_json(s.t(p.t))
    assert d['params']['reason'] == 'no answer' and d['setup'] is None and d['params']['state'] == 'FAILED: no answer after 6 tries'
    for _ in range(10): r = p.window(); assert r['type'] == ACK
    # A new session (a HELLO after the link lapsed) gets one more episode.
    p.deaf = False
    p.t += 2 * 1000000; s.poll(p.t)
    r = p.hello()
    assert r['op'] == D_CONFIG and pi('mark') == PM['none'] and pi('sends') == 1
    win, r = p.tick(); assert win and r['type'] == ACK and pi('state') == PS['probation']
    # BUSY is pushed again (counted), and an operator change or retry resets the budget.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.busy = True
    p.hello()
    for _ in range(5): r = p.window(); assert r['op'] == D_CONFIG
    r = p.window(); assert r['type'] == ACK and pi('mark') == PM['no_answer']
    assert call('cfgRetry') == RES_OK and pi('mark') == PM['none'] and pi('sends') == 0 and pi('cfgGen') == 1
    p.busy = False
    r = p.window(); assert r['op'] == D_CONFIG
    win, r = p.tick(); assert win and pi('match')
    # (The resend of a one-shot keeps its id; a CONFIG push takes a new id each time.)
    # One episode per probe session, not per HELLO: a probe that never hears us repeats its HELLO
    # with BOOT every slot (same boot, seq counting on); 6 pushes, then NO_ANSWER and only ACKs.
    # Its next boot (seq back to 0) is a new session with one more episode.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.deaf = True
    ops = [p.hello()['type'] for _ in range(12)]
    assert ops == [DIRECTIVE] * 6 + [ACK] * 6 and stat('configs') == 6 and pi('mark') == PM['no_answer'], ops
    p.restart(1)
    assert p.hello()['op'] == D_CONFIG and pi('sends') == 1 and pi('strikes') == 0

def config_rejected(base):
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.refuse = True
    r = p.hello(); assert r['op'] == D_CONFIG
    win, r = p.tick()
    assert win and pi('mark') == PM['rejected'] and pi('field') == 2 and pi('state') == PS['rejected']
    assert r['type'] == ACK and s.ready(p.t)  # the probe is on its defaults: READY high
    assert ptext(2) == 'Probe parameters REJECTED by the probe: release_debounce out of its range; it runs its defaults.'
    d = status_json(s.t(p.t))
    assert d['params']['reason'] == 'rejected: release_debounce' and d['params']['state'] == "REJECTED: release_debounce out of the probe's range"
    for _ in range(5): assert p.window()['type'] == ACK
    # A probe still on another set gets DEFAULTS.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.cfg_id, p.src = 0x2222, SRC_CONFIRMED; p.refuse = True
    r = p.hello(); assert r['op'] == D_CONFIG and not s.ready(p.t)
    win, r = p.tick(); assert win and pi('mark') == PM['rejected'] and r['op'] == D_DEFAULTS
    win, r = p.tick(); assert win and r['type'] == ACK and s.ready(p.t) and pi('state') == PS['rejected']

def config_layout(base):
    """The probe answers CONFIG with UNSUPPORTED/layout (an image with another parameter layout that
    still reports layout 1, or a bug): mark LAYOUT, target DEFAULTS, never another CONFIG; READY high
    with the probe on its defaults; a probe still on another set gets DEFAULTS; a change retries."""
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.other_layout = True
    r = p.hello(); assert r['op'] == D_CONFIG
    win, r = p.tick()
    assert win and r['type'] == ACK and pi('mark') == PM['layout'] and pi('field') == 1 and pi('target') == PT_DEFAULTS
    assert pi('state') == PS['layout'] and pi('evState') == PS['layout'] and s.ready(p.t) and call('setupReason') == SU['none']
    assert ptext(2) == 'Probe parameters not supported by the probe (another parameter layout); it runs its defaults.'
    d = status_json(s.t(p.t))
    assert d['params']['reason'] == 'other layout' and d['params']['state'] == 'not supported (layout)'
    for _ in range(5): assert p.window()['type'] == ACK
    p.t += 2 * 1000000; s.poll(p.t)
    assert p.hello()['type'] == ACK and stat('configs') == 1  # a new session does not retry it either
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.cfg_id, p.src = 0x2222, SRC_CONFIRMED
    p.other_layout = True
    r = p.hello(); assert r['op'] == D_CONFIG and not s.ready(p.t)
    win, r = p.tick(); assert win and pi('mark') == PM['layout'] and r['op'] == D_DEFAULTS and not s.ready(p.t)
    win, r = p.tick(); assert win and r['type'] == ACK and s.ready(p.t) and pi('state') == PS['layout']
    set_desired(trigger_burst=4)
    assert pi('mark') == PM['none'] and p.window()['op'] == D_CONFIG

def config_link_failure(base):
    def pushed():
        s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
        p.hello(); p.tick()
        assert pi('watchId') == pl.cfg_id(pl.cfg_block(trigger_burst=3))
        return s, p
    # Watched on probation, then reverted by a link loss: FAILED(LINK), no more pushes.
    s, p = pushed()
    p.sniff(); p.t += 61 * 1000000; s.poll(p.t)
    r = p.hello()
    assert r['type'] == ACK and pi('mark') == PM['link'] and pi('state') == PS['failed_link'] and s.ready(p.t)
    assert ptext(2) == ('Probe parameters FAILED: the link was lost within 10 s of applying them; the probe runs its defaults. '
                        'Change a value or use probe config retry.')
    assert status_json(s.t(p.t))['params']['revert'] == 'link lost'
    for _ in range(3):
        p.t += 61 * 1000000; s.poll(p.t)
        assert p.hello()['type'] == ACK
    assert stat('configs') == 1
    # LINK_LOST that no watch of this station boot covers (a fresh station): ignored, pushed again.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.reason = RV_LINK_LOST
    assert p.hello()['op'] == D_CONFIG and pi('mark') == PM['none']
    # LINK_TIMEOUT (after the confirmation) is no failure.
    s, p = pushed()
    p.confirm(); p.window(); p.window()
    assert pi('watchId') == 0
    p.sniff(); p.t += 61 * 1000000; s.poll(p.t)
    assert p.hello()['op'] == D_CONFIG and pi('mark') == PM['none']
    # The desired set changed meanwhile: not this set's failure.
    s, p = pushed()
    set_desired(trigger_burst=4)
    p.sniff(); p.t += 61 * 1000000; s.poll(p.t)
    r = p.hello()
    assert r['op'] == D_CONFIG and pi('mark') == PM['none'] and r['args'] == pl.cfg_block(trigger_burst=4)

def config_restart_strikes(base):
    def taken(reset=1):
        s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s, reset=reset)
        p.hello(); p.tick()
        assert pi('suspect')
        return s, p
    # Two resets (not power-on) within 10 minutes of taking the set: FAILED(RESTART).
    s, p = taken()
    p.restart(1); r = p.hello(dt=50000)
    assert pi('strikes') == 1 and r['op'] == D_CONFIG
    p.tick()
    p.restart(1); r = p.hello(dt=50000)
    assert pi('strikes') == 2 and pi('mark') == PM['restart'] and r['type'] == ACK and s.ready(p.t)
    assert pi('state') == PS['failed_restart']
    assert ptext(2) == ('Probe parameters FAILED: the probe restarted twice after taking them; it runs its defaults. Change a '
                        'value or use probe config retry.')
    # Not counted: a power-on (battery change), after our RESET, during an update's reboot, after 10 minutes.
    s, p = taken()
    p.restart(0); p.hello(dt=50000); p.tick(); p.restart(0); p.hello(dt=50000)
    assert pi('strikes') == 0 and pi('mark') == PM['none']
    s, p = taken()
    assert call('command', CMD['reset'], 0) == RES_OK
    r = p.window(); assert r['op'] == D_RESET
    p.restart(6); r = p.hello(dt=50000)
    assert pi('strikes') == 0 and slot(D_RESET) == SL['done']
    s, p = taken()
    p.window()
    p.t += 601 * 1000000
    for k in range(0, 601 * 1000000, 5000000): s.poll(p.t - 601 * 1000000 + k)
    s.poll(p.t)
    assert not pi('suspect')
    p.restart(1); p.hello(dt=50000)
    assert pi('strikes') == 0
    s, p = taken()
    assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK
    r = p.window(); assert r['type'] == OTA_OFFER
    for i in range(3): s.feed(ota_result(PID, 9, OTA | RFLAGS, 0, FW_NEW), p.t + 20000 + 3600 * i)
    assert stat('otaState') == OTA_VERIFY
    p.restart(6); p.t += 100000; s.feed(p.frame('hello', flags=TRIAL | SLOT_B), p.t); s.done(p.t + 2000)
    assert pi('strikes') == 0
    call('clearBundle')
    # A crash while taking it (the HELLO with BOOT and seq 0 while our CONFIG is in flight) counts too.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.deaf = True
    p.hello()
    p.restart(1); p.hello(dt=50000)
    p.restart(1); r = p.hello(dt=50000)
    assert pi('mark') == PM['restart'] and r['type'] == ACK
    # ... but a HELLO repeated because our reply to a BOOT HELLO was lost (seq not 0) does not,
    # whatever the reply was (here an ACK: the HELLOs carry CONTACT, no push).
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.deaf = True
    p.hello(); p.hello(); p.hello()
    assert pi('strikes') == 0 and pi('sends') == 3
    s, p = taken()
    p.restart(1); p.deaf = True
    assert p.send('hello', dt=50000, contact=True)['type'] == ACK and pi('strikes') == 1
    assert p.send('hello', contact=True)['type'] == ACK and p.send('hello', contact=True)['type'] == ACK
    assert pi('strikes') == 1 and pi('mark') == PM['none']

def config_conflict(base):
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.window()
    assert pi('matched')
    other = pl.cfg_id(pl.cfg_block(trigger_burst=2))
    p.became(other, SRC_PROBATION)  # another station pushed its set (reported by the probe)
    r = p.window()
    assert pi('overrides') == 1 and r['op'] == D_CONFIG and pi('mark') == PM['none']
    p.tick()
    p.became(other, SRC_PROBATION)
    r = p.window()
    assert pi('overrides') == 2 and pi('mark') == PM['conflict'] and r['type'] == ACK
    assert not s.ready(p.t) and s.state(p.t) == ST['setup'] and call('setupReason') == SU['conflict']
    assert pi('state') == PS['conflict'] and pi('evState') == PS['conflict']
    assert ptext(2) == ('Probe parameters CONFLICT: another station is paired to this probe (it answers it or changed its '
                        'parameters). READY stays low. Pair only one station (probe pair).')
    d = status_json(s.t(p.t))
    assert d['setup'] == 'probe parameters conflict' and d['params']['state'] == 'CONFLICT' and d['params']['reason'] == 'conflict'
    for _ in range(5): assert p.window()['type'] == ACK
    assert call('cfgRetry') == RES_OK and pi('mark') == PM['none'] and p.window()['op'] == D_CONFIG
    # Frames of another station for our probe (we never hear our own transmissions): CONFLICT after
    # two within 10 minutes, also when both stations want the same set, because the other one's
    # replies can clear the probe's pending report before we hear its tail (our view goes stale).
    # A WAKE (sent blind), a frame for another probe, or no tail known yet (nothing to protect)
    # does not count.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.window()
    assert pi('matched') and s.ready(p.t)
    assert s.feed(frame(WAKE, PID, 9, bytes([0])), p.t + 5000) is None
    assert s.feed(frame(ACK, OTHER, 9, bytes([0xC4, 3])), p.t + 6000) is None and pi('overrides') == 0
    assert s.feed(frame(ACK, PID, 10, bytes([0xC4, 3])), p.t + 7000) is None
    assert pi('overrides') == 1 and pi('mark') == PM['none'] and s.ready(p.t + 7000)
    assert s.feed(frame(DIRECTIVE, PID, 11, bytes([5, D_AWAKE, 1])), p.t + 8000) is None
    assert pi('mark') == PM['conflict'] and not s.ready(p.t + 8000) and pi('evState') == PS['conflict']
    assert stat('foreign') == 4 and p.window()['type'] == ACK
    s = Station(base, PID)
    for k in range(3): s.feed(frame(ACK, PID, k, bytes([0, 0])), 1000 + 100 * k)
    assert pi('overrides') == 0 and pi('mark') == PM['none']
    # A DEFAULTS by someone else counts too; reverts by sniff (SLEEP, LINK_*) and reboots never do.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.window()
    p.became(0, SRC_DEFAULTS, RV_DEFAULTS)
    p.window()
    assert pi('overrides') == 1
    for reason in (RV_SLEEP, RV_LINK_LOST, RV_LINK_TIMEOUT):
        s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
        p.hello(); p.tick(); p.window()
        p.became(0, SRC_DEFAULTS, reason)
        p.window()
        assert pi('overrides') == 0, reason
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.window()
    p.restart(1); p.hello(dt=50000)
    assert pi('overrides') == 0
    # Two overrides more than 10 minutes apart: no conflict.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.window()
    p.became(other, SRC_PROBATION); p.window(); p.tick()
    for _ in range(6050): p.tick()  # 10 min 5 s of heartbeats (the station pushes and the probe takes it)
    s.poll(p.t)
    p.became(other, SRC_PROBATION); p.window()
    assert pi('overrides') == 1 and pi('mark') == PM['none']

def config_ready(base):
    # Unknown parameters after a station restart (heartbeats with RFLAGS, no tail yet): READY low.
    s = Station(base, PID); p = P4(s); p.boot = False
    win, r = p.tick()
    assert not s.ready(p.t) and s.state(p.t) == ST['setup'] and call('setupReason') == SU['reading']
    d = status_json(s.t(p.t))
    assert d['setup'] == 'reading probe parameters' and d['params']['state'] == "unknown (reading the probe's status)"
    assert d['params']['probe'] is None and d['params']['source'] is None and d['params']['layout'] is None
    assert all(row[7] is None for row in d['params']['rows'])
    r = p.window()
    assert r['rflags'] == R_QUERY
    r = p.window()
    assert pi('tailKnown') and s.ready(p.t) and r['rflags'] == 0
    # Protocol 1-3 (no tail): READY as before.
    for f in (heartbeat(PID, 1, ACKWIN, 0), hello(PID, 1, ACKWIN | RFLAGS, 0, proto=3), hello(PID, 1, ACKWIN, 0, proto=1)):
        s = Station(base, PID); set_desired(trigger_burst=3)
        r = s.feed(f, 1000)
        assert r['type'] == ACK and s.ready(1000) and pi('oldKnown') and pi('state') == PS['old_proto'] and stat('directives') == 0
    # On defaults READY stays high with every failure mark; low in DEFAULTS_FAILED and CONFLICT.
    s = Station(base, PID); p = P4(s); p.cfg_id, p.src = 0x2222, SRC_CONFIRMED; p.busy = True
    p.hello()
    for _ in range(5): p.window()
    r = p.window()
    assert pi('mark') == PM['defaults_failed'] and not s.ready(p.t) and call('setupReason') == SU['unknown_set']
    assert pi('state') == PS['unknown_set']
    assert ptext(2) == ('Probe keeps unknown parameters and does not take its defaults: READY stays low. Use probe reset or '
                        'remove the battery.')
    d = status_json(s.t(p.t))
    assert d['setup'] == 'probe runs unknown parameters' and d['params']['probe'] == '2222' and d['params']['reason'] == 'defaults refused'
    # The state codes.
    s = Station(base, PID); p = P4(s)
    assert call('command', CMD['reset'], 0) == RES_OK
    p.hello()
    assert not s.ready(p.t) and call('setupReason') == SU['reset'] and s.state(p.t) == ST['setup']
    d = status_json(s.t(p.t))
    assert d['setup'] == 'probe reset pending' and d['directives']['reset'] == dict(state='pending', id=0, tries=0, arg=0, det=0)

def query(base):
    s = Station(base, PID); call('service', 1)
    p = P4(s); p.boot = False; p.deaf = True  # QUERY and SERVICE together, until the budget is used up
    for k in range(6):
        r = p.window()
        assert r['rflags'] == R_QUERY | 1 and r['L'] == 11 and not s.ready(p.t), k
    assert stat('queries') == 6 and p.window()['rflags'] == 1 and s.ready(p.t)
    # A protocol 4 probe answers the first QUERY with its tail at its next window: READY.
    s = Station(base, PID); p = P4(s); p.boot = False
    assert p.window()['rflags'] == R_QUERY and not s.ready(p.t)
    assert p.window()['rflags'] == 0 and pi('tailKnown') and s.ready(p.t) and stat('queries') == 1
    s = Station(base, PID); p = P4(s); p.boot = False
    p.deaf = True  # an older probe ignores the bit: after 6 queries it counts as protocol 3
    for k in range(6): assert p.window()['rflags'] == R_QUERY
    r = p.window()
    assert r['rflags'] == 0 and pi('oldKnown') and s.ready(p.t)
    # A late tail flips it back; a HELLO resets the count.
    p.deaf = False; p.report = True
    p.window()
    assert pi('tailKnown') and not pi('oldKnown')
    # A frame without RFLAGS: protocol 1, never a QUERY.
    s = Station(base, PID)
    r = s.feed(heartbeat(PID, 1, ACKWIN, 0), 1000)
    assert r['L'] == 10 and pi('oldKnown') and stat('queries') == 0
    s = Station(base, PID); p = P4(s); p.boot = False; p.deaf = True
    for k in range(3): p.window()
    p.deaf = False
    p.send('hello', tail=False)  # a protocol 3 HELLO: old
    assert pi('oldKnown') and pi('queries') == 0

def directives(base):
    s = Station(base, PID); p = P4(s); p.sim = DR_APPLIED
    p.hello(); p.tick()
    # RESET: READY low at the command, sent at the next eligible window, DONE on the HELLO with BOOT.
    assert call('command', CMD['reset'], 0) == RES_OK and not s.ready(p.t) and slot(D_RESET) == SL['pending']
    r = p.window()
    assert r['op'] == D_RESET and r['args'] == b'' and slot(D_RESET) == SL['sent'] and slot(D_RESET, 2) == 1
    p.restart(6); p.hello(dt=40000)
    assert slot(D_RESET) == SL['done'] and s.ready(p.t) and pi('evOp') == D_RESET and pi('evState') == SL['done']
    rid = slot(D_RESET, 1)
    assert ptext(2) == 'Probe directive %d reset: done (probe restarted).' % rid
    # AWAKE given under probe sleep: sleep mode stays; the station answers ACK instead of SLEEP
    # while the AWAKE runs, SLEEP once it is over. RUNNING with its estimated end; ended by the
    # estimate, a HELLO with BOOT, probe sleep, a tail without the AWAKE flag.
    assert call('command', CMD['sleep'], 0) == RES_OK
    assert call('command', CMD['awake'], 60) == RES_OK and stat('sleepMode')
    r = p.window()
    assert r['op'] == D_AWAKE and r['args'] == bytes([60])
    win, r = p.tick()
    assert win and r['type'] == ACK and slot(D_AWAKE) == SL['running'] and call('awakeLeft', s.t(p.t)) > 590 * 1000000
    aid = slot(D_AWAKE, 1)
    assert ptext(2) == 'Probe directive %d awake 600 s: running.' % aid
    d = status_json(s.t(p.t))
    assert d['directives']['awake']['state'] == 'running' and d['directives']['awake']['units'] == 60
    assert 590 <= d['directives']['awake']['left'] <= 600
    assert p.window()['type'] == ACK and not s.ready(p.t) and stat('sleeps') == 0  # running: no SLEEP; READY low (sleep mode)
    s.poll(p.t + 600 * 1000000)
    assert slot(D_AWAKE) == SL['ended']
    assert p.window()['type'] == SLEEP and stat('sleepMode')  # over: sleep mode applies again
    call('command', CMD['wake'], 0)
    call('command', CMD['awake'], 60); p.window(); p.tick()
    assert slot(D_AWAKE) == SL['running']
    p.awake = False; p.report = True; p.window()  # a tail without AWAKE: over
    assert slot(D_AWAKE) == SL['ended']
    call('command', CMD['awake'], 60); p.window(); p.tick()
    call('command', CMD['sleep'], 0)
    assert p.window()['type'] == SLEEP and slot(D_AWAKE) == SL['ended']
    call('command', CMD['wake'], 0)
    p.t += 2000000; s.poll(p.t); p.restart(1); p.hello()
    call('command', CMD['awake'], 60); p.window(); p.tick()
    p.restart(1); p.hello(dt=40000)
    assert slot(D_AWAKE) == SL['ended']
    # probe sleep cancels a pending AWAKE.
    call('command', CMD['awake'], 3); call('command', CMD['sleep'], 0)
    assert slot(D_AWAKE) == SL['cancelled']
    assert ptext(2) == 'Probe directive awake 30 s: cancelled (probe sleep).'  # never sent: no id yet
    call('command', CMD['wake'], 0)
    # SIM: unsupported and range answers.
    p.sim = None
    call('command', CMD['sim'], 3); p.window(); p.tick()
    assert slot(D_SIM) == SL['unsupported'] and slot(D_SIM, 4) == 2
    assert ptext(2) == 'Probe directive %d sim 3: unsupported (no simulator in this probe image).' % slot(D_SIM, 1)
    p.sim = DR_RANGE
    call('command', CMD['sim'], 99); p.window(); p.tick()
    assert slot(D_SIM) == SL['rejected']
    # Lost: the same id again; at most 6 sends, then FAILED; a replaced command takes a new id.
    p.deaf = True
    call('command', CMD['sim'], 4)
    ids = [p.window()['dir_id'] for _ in range(6)]
    assert len(set(ids)) == 1 and slot(D_SIM, 2) == 6
    assert p.window()['type'] == ACK and slot(D_SIM) == SL['failed'] and slot(D_SIM, 3) == DR_NONE
    assert ptext(2) == 'Probe directive %d sim 4: failed (no answer after 6 tries).' % ids[0]
    call('command', CMD['sim'], 5)
    assert p.window()['dir_id'] != ids[0]
    call('command', CMD['sim'], 6)  # replaced while in flight
    assert not pi('inflight') and p.window()['args'] == bytes([6])
    p.deaf = False
    # Expiry: not delivered within 120 s; that releases the READY hold of a RESET.
    call('command', CMD['reset'], 0)
    p.t += 1000; s.poll(p.t)
    assert slot(D_RESET) == SL['pending'] and slot(D_RESET, 8) == 1 and not s.ready(p.t)
    p.t += 120 * 1000000; s.poll(p.t)
    assert slot(D_RESET) == SL['expired'] and pi('evState') == SL['expired']
    assert not pi('setupHold') and call('setupReason') == SU['none']
    # (The SIM sent to the deaf probe above expired in the same poll: the last event.)
    assert slot(D_SIM) == SL['expired'] and ptext(2) == 'Probe directive %d sim 6: expired (not delivered within 120 s).' % slot(D_SIM, 1)
    # An AWAKE in flight across a HELLO with BOOT is sent again.
    call('command', CMD['awake'], 2)
    r = p.window(); assert r['op'] == D_AWAKE
    p.deaf = True; p.restart(1); p.deaf = False
    r = p.hello(dt=40000)
    assert r['op'] == D_AWAKE and slot(D_AWAKE, 2) == 2
    # Unpair clears the slots; an older probe refuses commands.
    call('command', CMD['sim'], 3)
    assert call('command', CMD['pair'], 0) == RES_OK and slot(D_SIM) == SL['none'] and not pi('tailKnown')
    s = Station(base, PID); s.feed(hello(PID, 1, ACKWIN, 0, proto=3), 1000)
    assert call('command', CMD['reset'], 0) == RES_INVALID and call('command', CMD['awake'], 3) == RES_INVALID
    # ... and one that turns out to be protocol 1-3 only after the command: unsupported at once
    # (READY is not held until the expiry while nothing will happen).
    s = Station(base, PID)
    assert call('command', CMD['reset'], 0) == RES_OK and call('command', CMD['awake'], 6) == RES_OK and not s.ready(0)
    r = s.feed(hello(PID, 1, ACKWIN | RFLAGS, 0, proto=3), 1000)
    assert r['type'] == ACK and pi('oldKnown') and slot(D_RESET) == SL['unsupported'] and slot(D_AWAKE) == SL['unsupported']
    assert slot(D_RESET, 3) == DR_UNSUPPORTED and slot(D_RESET, 4) == 0 and not pi('setupHold') and s.ready(1000)
    assert ptext(2) == 'Probe directive awake 60 s: unsupported by the probe.'

def reset_rules(base):
    """RESET corner cases. (a) It answers no HELLO with BOOT: the probe has not heard us since its
    reset, and a reboot answered there could not be told from a repeat of the same boot if the next
    HELLO were lost. That window gets an ACK (ending BOOT), the RESET follows in the next one, and
    its reboot is recognized even with the first HELLO of the new boot lost: never a second RESET.
    (b) A one-way run of BOOT HELLOs longer than 255 frames: the wrapped seq is the same boot (no
    restart strike, no new push episode). (c) A RESET that may be armed on the probe never expires:
    sent to a heartbeat, then a closure that outlasts the 120 s (CONTACT frames are not judged):
    still SENT and READY low; the first eligible frame without its result shows it lost: EXPIRED
    then (too late to send again), READY back. Accepted: still held after 120 s, done at the
    reboot."""
    # (a)
    s = Station(base, PID); p = P4(s)
    assert call('command', CMD['reset'], 0) == RES_OK
    r = p.hello()
    assert r['type'] == ACK and slot(D_RESET) == SL['pending'] and slot(D_RESET, 2) == 0 and not s.ready(p.t)
    r = p.window()
    assert r['op'] == D_RESET and slot(D_RESET, 2) == 1
    p.restart(6)
    p.send('hello', dt=40000, lost=True)  # seq 0 of the new boot: lost at the station
    r = p.hello()                          # seq 1
    assert slot(D_RESET) == SL['done'] and r['type'] == ACK and stat('directives') == 1 and s.ready(p.t)
    # The same after a send judged lost and not sent again yet (PENDING, here because the window
    # frame showed a closure missed in full): the probe restarted after the command.
    s = Station(base, PID); p = P4(s); p.hello(); p.tick()
    call('command', CMD['reset'], 0)
    p.deaf = True
    assert p.window()['op'] == D_RESET
    p.trig = 1
    r = p.send('hb', win=True)
    assert r['type'] == ACK and slot(D_RESET) == SL['pending'] and slot(D_RESET, 2) == 1
    p.deaf = False
    p.restart(0); r = p.hello(dt=40000)
    assert slot(D_RESET) == SL['done'] and r['type'] == ACK and stat('directives') == 1
    # A HELLO with BOOT of a boot older than the command (BOOT lasts until a station reply) does not
    # complete a RESET never sent.
    s = Station(base, PID); p = P4(s)
    call('command', CMD['reset'], 0)
    p.seq = 77; p.hello()
    assert slot(D_RESET) == SL['pending']
    # (b)
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.deaf = True
    p.seq = 250
    ops = [p.hello()['type'] for _ in range(12)]  # seq 250..255, 0..5
    assert ops == [DIRECTIVE] * 6 + [ACK] * 6 and pi('strikes') == 0 and pi('mark') == PM['no_answer'], (ops, pi('strikes'))
    # (c)
    s = Station(base, PID); p = P4(s); p.hello(); p.tick()
    call('command', CMD['reset'], 0)
    p.deaf = True
    r = p.window(); assert r['op'] == D_RESET and slot(D_RESET) == SL['sent']
    p.send('hb', win=True, contact=True)
    p.t += 125 * 1000000 - 100000
    p.send('hb', win=True, contact=True); s.poll(p.t + 1000)
    assert slot(D_RESET) == SL['sent'] and pi('setupHold') and call('setupReason') == SU['reset']
    p.deaf = False
    r = p.send('hb', win=True)
    assert r['type'] == ACK and slot(D_RESET) == SL['expired'] and not pi('setupHold') and s.ready(p.t)
    assert stat('directives') == 1
    s = Station(base, PID); p = P4(s); p.hello(); p.tick()
    call('command', CMD['reset'], 0)
    r = p.window(); assert r['op'] == D_RESET
    win, r = p.tick()
    assert win and slot(D_RESET) == SL['accepted']
    assert ptext(2) == 'Probe directive %d reset: accepted, the probe restarts once its contact is open.' % slot(D_RESET, 1)
    p.t += 125 * 1000000; s.poll(p.t)
    assert slot(D_RESET) == SL['accepted'] and pi('setupHold')
    p.restart(6); p.hello(dt=40000)
    assert slot(D_RESET) == SL['done'] and s.ready(p.t)

def hello_count(base):
    """A protocol 4 HELLO without BOOT from a probe the station hears all along (a stay-awake whose
    downlink died: unlinked, it sends a HELLO in every slot) is no restart: a changed trig_count is
    a closure missed in full, so it trips with the late-trip error, as a HEARTBEAT would. A HELLO
    with BOOT, without a tail (protocol 1-3) or after a lapse resyncs the count. In OTA_VERIFY only a
    restarted probe gives the verdict."""
    s = Station(base, PID, late=True); p = P4(s)
    p.hello(); p.tick()
    p.awake = True; p.deaf = True
    assert p.send('hello')['type'] == ACK and not s.contact(p.t) and stat('closures') == 0
    p.trig = 1
    p.send('hello')
    assert s.contact(p.t) and stat('closures') == 1 and stat('lateErrors') == 1 and not s.ready(p.t)
    p.send('hello')
    assert not s.contact(p.t) and stat('closures') == 1
    # Resynced: BOOT, a lapse, no tail.
    for how in ('boot', 'lapse', 'old'):
        s = Station(base, PID, late=True); p = P4(s)
        p.hello(); p.tick()
        p.trig = 7
        if how == 'boot':
            p.restart(1); p.hello()
        elif how == 'lapse':
            p.t += 2 * 1000000; s.poll(p.t); p.hello()
        else:
            p.send('hello', tail=False)
        assert not s.contact(p.t) and stat('closures') == 0 and stat('lateErrors') == 0, how
    s = Station(base, PID); p = P4(s)
    assert load_bundle(BUNDLE) == 1 and call('command', CMD['update'], 0) == RES_OK
    p.hello(); s.done(p.t + 2000)
    assert p.replies[-1]['type'] == OTA_OFFER
    s.feed(ota_req(PID, 3, OTA | RFLAGS, 1, 0, FW_NEW), p.t + 20000); s.done(p.t + 31000)
    for i in range(3): s.feed(ota_result(PID, 4, OTA | RFLAGS, 0, FW_NEW), p.t + 40000 + 3600 * i)
    assert stat('otaState') == OTA_VERIFY
    p.t += 50000
    p.send('hello')  # the old image (slot A), BOOT clear: its reset still waits
    assert stat('otaState') == OTA_VERIFY
    p.restart(1); p.send('hello')  # back after a reset, still the old image: failed
    assert stat('otaState') == OTA_FAILED and stat('otaStatus') == ST_OLD_VERSION
    call('clearBundle')

def awake_sleep(base):
    """probe awake under probe sleep: the station wakes the sleeping probe (WAKE cycle) for the AWAKE
    and lets it sleep again afterwards; probe awake off never wakes it; probe sleep ends a running
    AWAKE (SLEEP in the next window); an AWAKE never delivered ends the waking at its expiry."""
    s = Station(base, PID); p = P4(s); p.hello(); p.tick()
    call('command', CMD['sleep'], 0)
    assert p.window()['type'] == SLEEP
    p.t += 2000000
    assert s.poll(p.t) is None and not stat('waking')                 # sleep mode: no WAKE
    assert call('command', CMD['awake'], 0) == RES_OK and s.poll(p.t + 1000) is None and stat('sleepMode')
    assert call('command', CMD['awake'], 3) == RES_OK
    w = s.poll(p.t + 2000)
    assert w and w['type'] == WAKE and w['id'] == PID and stat('sleepMode')
    s.done(p.t + 5000)
    r = p.hello()
    assert r['op'] == D_AWAKE and r['args'] == bytes([3])
    win, r = p.tick()
    assert win and r['type'] == ACK and slot(D_AWAKE) == SL['running']
    call('command', CMD['sleep'], 0)
    assert slot(D_AWAKE) == SL['ended'] and p.window()['type'] == SLEEP
    call('command', CMD['awake'], 3)
    p.t += 2000000
    assert s.poll(p.t)['type'] == WAKE
    s.done(p.t + 3000)
    p.t += 121 * 1000000
    s.poll(p.t)
    assert slot(D_AWAKE) == SL['expired'] and s.poll(p.t + 10000) is None and not stat('waking')

def param_text(base):
    """The operator text of ProbeParamText.h as the sketch prints it (docs/probe-link.md and the
    spec's exact messages), and the /status fragment at its largest within the sketch's buffer."""
    assert ptext(7, 0, 42, 0xBEEF) == '[   42|ab  |BEEF|xy|-7|q%]'  # the host formatter itself
    assert call('paramText', 7, 0, 42, 0xBEEF, 8) == 26  # C99: the full length, the output cut and terminated
    assert bytes(mem.read(store, call('text'), call('text') + 8)) == b'[   42|\0'
    SAVED = (' Saved (READY is held low for the write); the probe takes it in its next reply window and READY returns '
             'when it reports it. Change parameters while the machine is not probing.')
    LATER = ' Saved; sent when the station next hears the probe (it wakes a sleeping probe within a minute).'
    s = Station(base, PID); p = P4(s); p.hello(); p.tick()
    now = s.t(p.t)
    assert run_cmd('probe config set trigger_burst 3', now) == 'trigger_burst = 3 frames (default 5, range 2-5).' + SAVED
    assert run_cmd('probe config set trigger_burst 3', now) == 'trigger_burst is already 3 frames. Nothing changed.'
    assert run_cmd('probe config set trigger_burst 9', now) == 'trigger_burst: 9 frames is outside 2-5 frames. Nothing changed.'
    assert run_cmd('probe config set service_blink_time 5', now) == \
        'service_blink_time: 5 s is outside 0 (while the service flag is set) or 10-1800 s. Nothing changed.'
    assert run_cmd('probe config set trigger_burst 6x', now) == "trigger_burst: '6x' is not a whole number of frames."
    assert run_cmd('probe config set burst 3', now) == (
        "Unknown parameter 'burst'. Parameters: link_timeout trigger_burst release_debounce release_repeats led_period "
        "led_closed_period battery_period service_blink_period service_blink_time.")
    assert run_cmd('probe config set trigger_burst 4', now, saved=0) == (
        'trigger_burst = 4 frames (default 5, range 2-5). Could not save the probe parameters; the new value applies '
        'until the station restarts.')
    assert run_cmd('probe config set service_blink_period 0', now).startswith('service_blink_period = 0 (no service blink) ')
    assert run_cmd('probe config default trigger_burst', now) == 'trigger_burst = probe default (5 frames).' + SAVED
    assert run_cmd('probe config default trigger_burst', now) == 'trigger_burst is already the probe default (5 frames). Nothing changed.'
    assert run_cmd('probe config default', now) == \
        'All probe parameters = probe defaults. Saved; the probe returns to its built-in values in its next reply window.'
    assert run_cmd('probe config default', now) == 'All probe parameters are already the probe defaults. Nothing changed.'
    assert run_cmd('probe config retry', now) == 'Nothing to retry (state: defaults (nothing set, probe on its defaults)).'
    assert run_cmd('probe reset', now) == ('Probe reset: READY drops now; the probe restarts in its next reply window with '
                                           'the contact open and comes back with its defaults.')
    assert run_cmd('probe awake 600', now) == (
        'Probe awake 600 s: sent in the next reply window. The probe stays out of sniff and standby (a debugger can connect '
        'without RST) until then, probe awake off or probe sleep.')
    assert run_cmd('probe awake off', now) == 'Probe awake off: sent in the next reply window; the probe may sleep again.'
    assert run_cmd('probe sim 3', now) == 'Probe sim 3: sent in the next reply window (rig images only; others answer unsupported).'
    assert run_cmd('probe sim off', now).startswith('Probe sim off: ') and run_cmd('probe sim on', now).startswith('Probe sim on: ')
    call('command', CMD['sleep'], 0)
    assert run_cmd('probe awake 45', now).endswith(
        'probe sleep. probe sleep stays on: the station wakes the probe for this and lets it sleep again afterwards.')
    # In sync and with a failure mark: retry.
    s = Station(base, PID); set_desired(link_timeout=60, trigger_burst=3); p = P4(s)
    p.hello(); p.tick(); p.confirm(); p.window(); p.window()
    assert run_cmd('probe config retry', s.t(p.t)) == 'Nothing to retry (state: in sync).'
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.refuse = True
    p.hello(); p.tick()
    assert run_cmd('probe config retry', s.t(p.t)) == 'Probe parameters: failure mark cleared, sending again in the next reply window.'
    # Not linked; a protocol 3 probe.
    s = Station(base, PID)
    assert run_cmd('probe config set trigger_burst 3', s.t(0)) == 'trigger_burst = 3 frames (default 5, range 2-5).' + LATER
    assert run_cmd('probe config default trigger_burst', s.t(0)) == 'trigger_burst = probe default (5 frames).' + LATER
    s.feed(hello(PID, 1, ACKWIN | RFLAGS, 0, proto=3), 1000)
    assert run_cmd('probe config set trigger_burst 3', s.t(1000)) == (
        'trigger_burst = 3 frames (default 5, range 2-5). Saved, but the paired probe (protocol 3) has no remote parameters: '
        'it runs its built-in values.')
    assert run_cmd('probe reset', s.t(1000)) == 'The paired probe (protocol 3) does not support this; remove its battery to restart it.'
    assert run_cmd('probe awake 60', s.t(1000)) == 'The paired probe (protocol 3) does not support this.'
    d = status_json(s.t(1000))
    assert d['params']['state'] == 'not supported (probe protocol 3)' and d['setup'] is None
    s = Station(base, PID); call('directives', 0)
    assert run_cmd('probe sim 1', s.t(0)) == 'Directives are off on this station.'
    assert status_json(s.t(0))['params']['state'] == 'disabled'
    # The largest /status fragment: every field at its widest (maximum) value, the probe's values
    # known, all three slots busy: it fits statusJson()'s 2048-byte buffer with room to spare.
    s = Station(base, PID); p = P4(s); p.sim = DR_APPLIED
    p.hello(); p.tick()
    for i, (name, unit, dflt, lo, hi, zok, scale, word) in enumerate(pl.CFG):
        assert call('cfgSet', i, hi) == RES_OK, name
    p.deaf = True
    call('command', CMD['awake'], 180); p.window()
    call('command', CMD['sim'], 253); call('command', CMD['reset'], 0)
    d = status_json(s.t(p.t))
    big = len(ptext(0, s.t(p.t)))
    assert d['directives']['awake']['state'] == 'sent' and d['directives']['reset']['state'] == 'pending', d['directives']
    assert all(r[2] == r[5] for r in d['params']['rows']) and big < 2559 - 200, big  # keep a margin for longer texts
    return big

def result_repeat(base):
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s)
    r = p.hello(); assert r['op'] == D_CONFIG
    # The frame with the result is lost at the station: nothing judged, the next one carries it.
    p.tick(lost=True)
    assert pi('inflight') and pi('sends') == 1
    r = p.window()
    assert r['type'] == ACK and not pi('inflight') and pi('match') and pi('sends') == 0 and stat('configs') == 1

def id_seeding(base):
    s = Station(base, PID); p = P4(s); p.dir = (200, D_SIM, DR_APPLIED, 0)
    call('command', CMD['sim'], 1)
    assert p.hello()['dir_id'] == 201 and pi('idSeeded')
    s = Station(base, PID); p = P4(s); p.dir = (255, D_SIM, DR_APPLIED, 0)
    call('command', CMD['sim'], 1)
    assert p.hello()['dir_id'] == 1  # 0 skipped at the wrap
    # The probe's last reported id is skipped: seeded to 6, then the probe reports 6 (another
    # station's directive, say): the next command takes 7.
    s = Station(base, PID); p = P4(s); p.dir = (5, D_SIM, DR_APPLIED, 0)
    p.hello()
    assert pi('nextId') == 6
    p.dir = (6, D_SIM, DR_APPLIED, 0); p.report = True
    p.window()
    call('command', CMD['sim'], 1)
    assert p.window()['dir_id'] == 7
    # Stale results are not ours: wrong op nibble, wrong cfg_id.
    s = Station(base, PID); set_desired(trigger_burst=3); p = P4(s); p.deaf = True
    r = p.hello(); i = r['dir_id']
    p.dir = (i, D_DEFAULTS, DR_APPLIED, 0); p.report = True
    p.window()  # the op does not match: lost, pushed again
    assert pi('sends') == 2
    p.dir = (pi('inflightId'), D_CONFIG, DR_APPLIED, 0); p.cfg_id, p.src = 0x1111, SRC_PROBATION; p.report = True
    r = p.window()
    assert pi('sends') == 3 and r['op'] == D_CONFIG

def checkins(base):
    s = Station(base, PID); p = P4(s)
    p.hello(); p.tick()
    p.window(checkin=True)
    assert stat('checkins') == 1 and stat('oneWay') == 1  # we heard it all along: our replies did not reach it
    p.t += 2000000; s.poll(p.t)
    p.send('hello', checkin=True)
    assert stat('checkins') == 2 and stat('oneWay') == 1
    # The answer follows the normal priority: a pending one-shot, SLEEP, the push, ACK.
    call('command', CMD['awake'], 30)
    assert p.window(checkin=True)['op'] == D_AWAKE

# ---- Link metrics (protocol 5: the RX quality report, the station's counts, LinkStatsText.h) -------------
MET = {n: i for i, n in enumerate(
    'lastFeed discarded seqLost seqJumps relinks windowsHeard replies repliesDropped rxqPolls rxqReports gapMaxUs '
    'probeWin probeHeard probeSent probeOk probeBad probeSilent upLost notSent downLost rxqWant prxKnown prxBaseline '
    'prxAt prxHeard prxSent prxRseq lqi lossKnown lossCause lossAt lossType lossSeq lossFrames lossSeqLost lossBad '
    'lossWakes relinkKnown relinkType relinkRestarted relinkReset relinkWakes relinkRssi relinkLqi relinkAt windowStart '
    'lossLqi lossRssi lossPOk lossPWin'.split())}
WIN = {n: i for i, n in enumerate(
    'startUs durUs frames foreign bad discarded seqLost rssiMin rssiMax rssiSum rssiN lqiBest lqiWorst lqiSum lqiN '
    'badRssiMax gapMaxUs losses relinks polls reports pWin pHeard pSent pOk pBad pSilent pUpLost pNotSent pDownLost '
    'pRssiMin pRssiMax pRssiSumW pRssiW pBadRssi pGapMax pLosses pCheckins pLinks'.split())}
FEED_OK, FEED_FOREIGN, FEED_BAD, FEED_DISCARDED = range(4)
LOSS_SILENT, LOSS_CHECKIN, LOSS_SLEEP, LOSS_RESTART = range(4)
R_RXQ, P_RXQ, R_SERVICE = 0x04, 0x10, 0x01
def met(k): return call('metric', MET[k])
def win(k, last=False): return call('win', int(last), WIN[k])
def ltext(kind, now=0, ts=0, a=0, size=0):
    n = call('linkText', kind, now % 2**32, ts, a, size)
    return bytes(mem.read(store, call('text'), call('text') + n)).decode('ascii')

class M5:
    """A protocol 5 probe as the station sees it: heartbeats every 100 ms (t), a window every 5th, the
    status tail with LINK_P_RXQ where given, and an RX quality block where given."""
    def __init__(m, s, t0=1000):
        m.s, m.t, m.seq = s, t0, 0
    def feed(m, f, rssi=-60, lqi=0x20):
        mem.write(store, f, call('rx'))
        n = call('feedq', len(f), m.s.t(m.t), rssi, lqi)
        r = parse(bytes(mem.read(store, call('tx'), call('tx') + n))) if n else None
        if r: m.s.done(m.t + 1700)
        return r
    def hb(m, win=False, tail=None, block=b'', dt=100000, lost=False, flags=0, rssi=-60, lqi=0x20):
        m.t += dt
        sq = m.seq; m.seq = (m.seq + 1) & 0xFF
        if lost: return None
        f = frame(HEARTBEAT, PID, sq, bytes([RFLAGS | (ACKWIN if win else 0) | flags, 0]) + (2950).to_bytes(2, 'little') +
                  bytes([0xC4]) + (tail or b'') + block)
        return m.feed(f, rssi, lqi)
    def hello(m, pf=P_BOOT, block=b'', reset=1, dt=100000, rssi=-60, lqi=0x20, rxq=True, seq=None):
        m.t += dt
        if seq is not None: m.seq = seq
        sq = m.seq; m.seq = (m.seq + 1) & 0xFF
        f = frame(HELLO, PID, sq, bytes([RFLAGS | ACKWIN, 0]) + (2950).to_bytes(2, 'little') + (0x00010000).to_bytes(4, 'little') +
                  bytes([reset, 0xC4, 5]) + tl(pflags=(P_RXQ if rxq else 0) | pf) + block)
        return m.feed(f, rssi, lqi)
T5 = tl(pflags=P_RXQ)

def link_metrics(base):
    s = Station(base, PID)
    m = M5(s)
    # The first HELLO of a protocol 5 probe: its ACK asks for the block (no report yet), and again in the
    # next window; the window's frames: RSSI and LQI (best = lowest).
    r = m.hello(rssi=-50, lqi=12)
    assert r['type'] == ACK and r['rflags'] == R_RXQ and met('rxqPolls') == 1 and met('lastFeed') == FEED_OK
    assert (met('windowsHeard'), met('replies'), met('lqi'), met('relinks')) == (1, 1, 12, 0)
    for _ in range(4):
        assert m.hb(rssi=-55, lqi=20) is None
    assert m.hb(win=True, rssi=-65, lqi=30)['rflags'] == R_RXQ and met('rxqPolls') == 2 and win('polls') == 2
    assert (win('frames'), win('rssiMin'), win('rssiMax'), win('rssiSum'), win('rssiN')) == (6, -65, -50, -50 - 220 - 65, 6)
    assert (win('lqiBest'), win('lqiWorst'), win('lqiSum'), win('lqiN'), win('gapMaxUs')) == (12, 30, 12 + 80 + 30, 6, 100000)
    # A sequence gap (one frame missing), a gap of 200 ms.
    m.hb(lost=True)
    m.hb(); m.hb(); m.hb()
    assert met('seqLost') == 1 and win('seqLost') == 1 and win('gapMaxUs') == 200000 == met('gapMaxUs')
    # The first block: a baseline only; the reply no longer asks.
    b1 = pl.rxq(rseq=0, win=2, ok=2, rssi_min=-62, rssi_avg=-61, rssi_max=-60, gap=50, gap_boot=60, links=1)
    r = m.hb(win=True, tail=T5, block=b1)
    assert r['rflags'] == 0 and (met('rxqReports'), met('prxKnown'), met('prxBaseline'), met('prxHeard'), met('prxSent')) == (1, 1, 1, 2, 2)
    assert (met('rxqWant'), win('reports'), win('pWin'), win('pRssiMin'), win('pRssiMax'), win('pGapMax')) == (0, 1, 0, -62, -60, 50)
    t_b1 = m.t
    # 20 windows in 10 s: one we did not hear (also a frame missing from the sequence), 19 answered, one of
    # them dropped (decided too late); the probe saw 18 valid replies and one corrupted. The ACK after
    # 10 s asks again.
    asked = []
    for k in range(100):
        w = k % 5 == 4
        r = m.hb(win=w, lost=k == 49)
        assert (r is not None) == (w and k != 49)
        if r:
            asked.append(bool(r['rflags'] & R_RXQ))
            if k == 24: call('replyDropped')
    assert asked == [False] * 18 + [True] and m.t - t_b1 == 10000000
    assert (met('windowsHeard'), met('replies'), met('repliesDropped'), met('seqLost')) == (22, 22, 1, 2)
    b2 = pl.rxq(rseq=1, win=23, ok=20, bad=1, silent=2, rssi_min=-70, rssi_avg=-64, rssi_max=-58, bad_rssi=-45, gap=120,
                gap_boot=120, checkins=1, links=1, snf=3, snf_bad=1)
    r = m.hb(win=True, tail=T5, block=b2)
    assert r['rflags'] == 0
    dec = [win(k) for k in ('pWin', 'pHeard', 'pSent', 'pOk', 'pBad', 'pSilent', 'pUpLost', 'pNotSent', 'pDownLost')]
    assert dec == [21, 20, 19, 18, 1, 2, 1, 1, 1], dec
    assert [met(k) for k in ('probeWin', 'probeHeard', 'probeSent', 'probeOk', 'probeBad', 'probeSilent', 'upLost', 'notSent',
                             'downLost')] == dec
    assert (win('pRssiMin'), win('pRssiMax'), win('pBadRssi'), win('pGapMax'), win('pRssiSumW'), win('pRssiW')) == (-70, -58, -45, 120, -64 * 18, 18)
    assert (win('pCheckins'), win('pLinks'), win('pLosses'), met('prxRseq'), met('rxqReports')) == (1, 0, 0, 1, 2)
    # The same period repeated (our reply was lost: one more window, silent): only that window counts; the
    # extremes do not move.
    b2r = pl.rxq(rseq=1, win=24, ok=20, bad=1, silent=3, rssi_min=-70, rssi_avg=-64, rssi_max=-58, bad_rssi=-45, gap=120,
                 gap_boot=120, checkins=1, links=1, snf=3, snf_bad=1)
    for _ in range(4): m.hb()
    m.hb(win=True, tail=T5, block=b2r)
    assert [win(k) for k in ('pWin', 'pHeard', 'pSent', 'pOk', 'pSilent', 'pDownLost')] == [22, 21, 20, 18, 3, 2]
    assert (win('pRssiMin'), win('pRssiMax'), win('pGapMax'), win('reports')) == (-70, -58, 120, 3)
    # Inconsistent (more ok + bad + silent than windows) or a counter that went back: a new baseline only.
    for bad_block in (pl.rxq(rseq=2, win=25, ok=23, bad=1, silent=3), pl.rxq(rseq=2, win=10, ok=9, bad=1, silent=0)):
        for _ in range(4): m.hb()
        m.hb(win=True, tail=T5, block=bad_block)
        assert win('pWin') == 22 and met('prxBaseline')
    # Bad, discarded and foreign frames.
    m.t += 50000
    bad = bytearray(frame(HEARTBEAT, PID, 7, bytes([RFLAGS, 0, 0x86, 0x0B, 0xC4]))); bad[3] ^= 0x10
    mem.write(store, bytes(bad), call('rx')); call('feedq', len(bad), s.t(m.t), -41, 50)
    assert met('lastFeed') == FEED_BAD and win('bad') == 1 and win('badRssiMax') == -41
    call('feedq', 0, s.t(m.t + 10), -128, 0xFF)
    assert met('lastFeed') == FEED_DISCARDED and win('discarded') == 1 == met('discarded') and stat('framesBad') == 2
    mem.write(store, heartbeat(OTHER, 1, 0, 0), call('rx')); call('feedq', len(heartbeat(OTHER, 1, 0, 0)), s.t(m.t + 20), -70, 9)
    assert met('lastFeed') == FEED_FOREIGN and win('foreign') == 1
    # The window closes: last = cur with its length, cur starts again.
    frames = win('frames')
    call('closeWindow', s.t(m.t + 30))
    assert win('frames', True) == frames and win('durUs', True) & 0xFFFFFFFF == s.t(m.t + 30) == met('windowStart') & 0xFFFFFFFF
    assert win('frames') == 0 and win('reports') == 0 and win('pWin') == 0 and win('pWin', True) == 22
    # A loss (silence): cause silent; then the WAKE cycle and a HELLO without BOOT: a relink whose ACK asks
    # for the block at once (the last report is only seconds old).
    t_last = m.t
    s.poll(t_last + READY_TIMEOUT + 1)
    assert stat('losses') == 1 and met('lossKnown') and met('lossCause') == LOSS_SILENT and met('lossType') == HEARTBEAT
    assert (met('lossFrames'), met('lossSeqLost'), met('lossBad')) == (win('frames'), 0, 0) and win('losses') == 1
    wakes0 = stat('wakes')
    t = t_last + REWAKE
    for _ in range(3):
        w = s.poll(t)
        assert w and w['type'] == WAKE
        s.done(t + 1500); t += WAKE_GAP + 1500
    m.t = t
    r = m.hello(pf=0, rssi=-48, lqi=7, dt=1000)
    assert r['rflags'] == R_RXQ and met('relinks') == 1 and win('relinks') == 1 and met('relinkKnown')
    assert (met('relinkType'), met('relinkRestarted'), met('relinkReset'), met('relinkWakes'), met('relinkRssi'), met('relinkLqi')) == \
        (HELLO, 0, 1, stat('wakes') - wakes0, -48, 7) and stat('wakes') - wakes0 == 3
    assert met('seqLost') == 2  # a frame after a loss does not count against the old sequence
    # A probe restart (HELLO with BOOT): the next block is a baseline; the ACK asks at once.
    m.hb(win=True, tail=T5, block=pl.rxq(rseq=5, win=40, ok=30))
    for _ in range(4): m.hb()
    r = m.hello(pf=P_BOOT, seq=0)
    assert r['rflags'] == R_RXQ and not met('prxKnown') and met('seqLost') == 2  # a restart's HELLO starts the sequence
    m.hb(win=True, tail=T5, block=pl.rxq(rseq=0, win=1, ok=1))
    assert met('prxKnown') and win('pWin') == 0
    # Sequence: wrap 255 -> 0 counts nothing, a jump > 64 is a jump.
    while m.seq != 254: m.hb()
    for _ in range(3): m.hb()
    assert met('seqLost') == 2 and met('seqJumps') == 0 and m.seq == 1
    m.seq = (m.seq + 100) & 0xFF
    m.hb()
    assert met('seqLost') == 2 and met('seqJumps') == 1
    # Loss causes: a check-in heard (our answer did not reach it), SLEEP, a pending RESET.
    m.hb(win=True, tail=tl(pflags=P_RXQ | P_CHECKIN))
    s.poll(m.t + READY_TIMEOUT + 1)
    assert met('lossCause') == LOSS_CHECKIN and stat('checkins') >= 1
    for cmd, cause in (('sleep', LOSS_SLEEP), ('reset', LOSS_RESTART)):
        m.t += 2 * REWAKE
        s.poll(m.t)
        if s.poll(m.t + 1): pass
        m.hello(pf=0, dt=10000)
        call('command', CMD[cmd], 0)
        for _ in range(5): m.hb(win=_ == 4)
        s.poll(m.t + READY_TIMEOUT + 1)
        assert met('lossCause') == cause, (cmd, met('lossCause'))
        call('command', CMD['wake'], 0)

def rxq_poll_rules(base):
    # Never with rxqPeriodUs 0, never for a protocol 4 tail (no LINK_P_RXQ), a protocol 3 HELLO (no tail) or
    # a protocol 1 probe (no RFLAGS); with SERVICE in the same ACK; QUERY first after a station restart.
    for setup in ('period0', 'proto4', 'proto3', 'proto1'):
        s = Station(base, PID)
        m = M5(s)
        if setup == 'period0':
            call('rxqPeriod', 0)
            r = m.hello()
        elif setup == 'proto4':
            r = m.hello(rxq=False)
        elif setup == 'proto3':
            m.t += 100000
            r = m.feed(hello(PID, 0, RFLAGS | ACKWIN, 0, proto=3))
        else:
            m.t += 100000
            r = m.feed(hello(PID, 0, ACKWIN, 0, proto=1))
        for _ in range(30):
            for _ in range(4): m.hb()
            r2 = m.hb(win=True, flags=0 if setup != 'proto1' else 0)
            assert r2 is None or not r2['rflags'] & R_RXQ, (setup, r2)
        assert not r['rflags'] & R_RXQ and met('rxqPolls') == 0, setup
    s = Station(base, PID)
    call('service', 1)
    m = M5(s)
    assert m.hello()['rflags'] == R_RXQ | R_SERVICE
    call('service', 0)
    s = Station(base, PID)  # a station that restarted under a running probe: QUERY, then the tail, then RXQ
    m = M5(s)
    r = m.hb(win=True)
    assert r['rflags'] == R_QUERY
    r = m.hb(win=True, tail=T5, dt=500000)
    assert r['rflags'] == R_RXQ and met('rxqPolls') == 1
    # Repeated in every ACK until a block arrives, then every rxqPeriodUs.
    call('rxqPeriod', 2000000)
    asked = []
    for k in range(60):
        r = m.hb(win=k % 5 == 4, tail=T5 if k == 14 else None, block=pl.rxq(win=3, ok=3) if k == 14 else b'')
        if r: asked.append(bool(r['rflags'] & R_RXQ))
    assert asked == [True, True, False, False, False, False, True, True, True, True, True, True], asked
    # Fixed-latency mode: never on our own (a cut block heartbeat can cost two TRIGGEREDs, beyond the
    # budget): not at the first HELLO, not after 15 s, not after a relink. `probe rxq` asks in every ACK
    # until a block arrives, then no more; latency off resumes the period.
    s = Station(base, PID)
    assert call('command', CMD['rxq'], 0) == RES_INFO  # no tail with LINK_P_RXQ seen yet
    s = Station(base, PID)
    assert call('command', CMD['latency'], 9000) == RES_OK
    m = M5(s)
    asked = [m.hello()['rflags'] & R_RXQ]
    for k in range(150):
        r = m.hb(win=k % 5 == 4)
        if r: asked.append(r['rflags'] & R_RXQ)
    t_last = m.t  # a link loss, the WAKE cycle, then a relink
    s.poll(t_last + READY_TIMEOUT + 1)
    t = t_last + REWAKE
    for _ in range(3):
        assert s.poll(t)['type'] == WAKE
        s.done(t + 1500); t += WAKE_GAP + 1500
    m.t = t
    asked.append(m.hello(pf=0, dt=1000)['rflags'] & R_RXQ)
    for k in range(10):
        r = m.hb(win=k % 5 == 4)
        if r: asked.append(r['rflags'] & R_RXQ)
    assert not any(asked) and met('rxqPolls') == 0 and met('relinks') == 1 and len(asked) == 34, asked
    assert call('command', CMD['rxq'], 0) == RES_OK
    asked = []
    for k in range(20):
        r = m.hb(win=k % 5 == 4, tail=T5 if k == 14 else None, block=pl.rxq(win=3, ok=3) if k == 14 else b'')
        if r: asked.append(bool(r['rflags'] & R_RXQ))
    assert asked == [True, True, False, False] and met('rxqPolls') == 2 and met('rxqReports') == 1, asked
    for k in range(150):
        r = m.hb(win=k % 5 == 4)
        assert not r or not r['rflags'] & R_RXQ, k
    assert call('command', CMD['latency_off'], 0) == RES_OK
    r = m.hb(win=True)
    assert r['rflags'] == R_RXQ and met('rxqPolls') == 3  # the last block is 15 s old

def link_text(base):
    s = Station(base, PID)
    call('radioSet', 99, 0)  # a fresh radio window
    m = M5(s)
    now = lambda: s.t(m.t)
    fresh = json.loads('{' + ltext(6, now())[1:] + '}')
    assert fresh['probeRx'] is None and fresh['lastLoss'] is None and fresh['linkMin']['rssi'] is None and fresh['linkMin']['warn'] == []
    assert fresh['linkMin']['lqi'] is None and fresh['linkMin']['noise'] is None and fresh['linkMin']['freqKhz'] is None
    assert ltext(1, now(), 5) == ''  # no report: no PROBERX line
    m.hello(rssi=-50, lqi=12)
    for k in range(9):
        m.hb(win=k == 3, rssi=-60 - k, lqi=20 + k)
    m.hb(win=True, tail=T5, block=pl.rxq(rseq=0, win=2, ok=2))
    for k in range(4): m.hb(lost=k == 1)
    blk = pl.rxq(rseq=1, win=40, ok=30, bad=6, silent=4, rssi_min=-71, rssi_avg=-66, rssi_max=-61, bad_rssi=-44, gap=1234,
                 gap_boot=2345, losses=1, checkins=2, links=1, snf=5, snf_bad=3)
    m.hb(win=True, tail=T5, block=blk)
    call('closeWindow', now())
    for k, v in ((0, 30), (1, 2), (2, 25), (3, 1), (4, 2), (5, 4), (6, -3), (7, 5), (9, 1), (10, -101), (11, -88), (12, -950), (13, 10)):
        call('radioSet', k, v)
    w = lambda k: win(k, True)
    rssi = '%d/%d/%d' % (w('rssiMin'), int(w('rssiSum') / w('rssiN')), w('rssiMax'))
    lqi = '%d/%d/%d' % (w('lqiBest'), w('lqiSum') // w('lqiN'), w('lqiWorst'))
    frames, lost = w('frames'), w('seqLost')
    assert (frames, lost) == (15, 1)
    syncs = 30 - 2
    want = ('LINKSTATS t=77 frames=%d lost=1 bad=0 bad_id=4 disc=0 skip=1 rxerr=2 syncs=%d false_sync=%d rssi=%s lqi=%s '
            'bad_rssi=- freq=-5..8kHz noise=-101/-95/-88(10) gap=%d gap_boot=%d losses=0 relinks=0 polls=%d reports=2 '
            'warn=uplink,corrupt,noise,gap' % (frames, syncs, syncs - frames, rssi, lqi, w('gapMaxUs') // 1000, met('gapMaxUs') // 1000,
                                    w('polls')))
    assert ltext(0, now(), 77) == want, (ltext(0, now(), 77), want)
    d = [w(k) for k in ('pWin', 'pHeard', 'pSent', 'pOk', 'pBad', 'pSilent', 'pUpLost', 'pNotSent', 'pDownLost')]
    assert d[0] == 38 and d[3] == 28
    want = ('PROBERX t=77 win=%d heard=%d sent=%d ok=%d bad=%d silent=%d up_lost=%d not_sent=%d down_lost=%d rssi=-71/-66/-61 '
            'bad_rssi=-44 gap=12.3s gap_boot=23.4s losses=1 checkins=2 links=1 sniff=5/3 report=#1 0s warn=uplink,gap' % tuple(d))
    assert d[6] >= 2 and ltext(1, now(), 77) == want, (ltext(1, now(), 77), want)
    j = json.loads('{' + ltext(6, now())[1:] + '}')
    assert j['linkMin']['frames'] == frames and j['linkMin']['rssi'] == [w('rssiMin'), int(w('rssiSum') / w('rssiN')), w('rssiMax')]
    assert j['linkMin']['noise'] == [-101, -95, -88] and j['linkMin']['freqKhz'] == [-5, 8] and j['linkMin']['warn'] == ['uplink', 'corrupt', 'noise', 'gap']
    assert j['probeRx']['rseq'] == 1 and j['probeRx']['gapMs'] == 12340 and j['probeRx']['min']['win'] == 38 and j['lastLoss'] is None
    assert j['linkTotal']['lost'] == 1 and j['linkTotal']['frames'] == stat('framesOk')
    # Loss and relink lines; a bad frame line (one flipped bit, then none).
    s.poll(m.t + READY_TIMEOUT + 1)
    want = ('LINK LOST t=80 cause=silent last=HEARTBEAT flags=0x90 seq=%d rssi=-60 lqi=32 freq=3 | minute: frames=0 lost=0 bad=0 '
            '| probe: ok=0/0 bad=0 silent=0 gap=12s (report 0s old)' % met('lossSeq'))
    assert ltext(2, s.t(m.t + READY_TIMEOUT + 1), 80, 2) == want, ltext(2, s.t(m.t + READY_TIMEOUT + 1), 80, 2)
    assert ltext(2, s.t(m.t + READY_TIMEOUT + 1), 80, 1000).split(' | ')[0].endswith(' freq=-')
    m.t += 2 * REWAKE
    m.hello(pf=0, reset=6, rssi=-47, lqi=9)
    assert ltext(3, now(), 82, 1234) == 'LINK UP t=82 down=1.234s first=HELLO restarted=0 reset=6 wakes=0 rssi=-47 lqi=9'
    assert ltext(3, now(), 82, -1).startswith('LINK UP t=82 down=- first=HELLO')
    ack = frame(ACK, PID, 3, bytes([0xC4, 0]))
    bad1 = bytearray(ack); bad1[1] ^= 0x08
    mem.write(store, bytes(bad1), call('rx')); call('badSet', len(bad1), 0, -52, 17, 1)
    assert ltext(4, 0, 90) == 'BADFRAME t=90 len=10 rssi=-52 lqi=17 id=paired fix=1.3: ' + ' '.join('%02x' % b for b in bad1)
    bad1[4] ^= 1
    mem.write(store, bytes(bad1), call('rx')); call('badSet', len(bad1), 0, -52, 0xFF, 0)
    assert ltext(4, 0, 90).startswith('BADFRAME t=90 len=10 rssi=-52 lqi=- id=other fix=none: 0a 8a')
    st = ltext(5, now())
    lines = st.split('\n')
    assert len(lines) == 5 and lines[0].startswith('Link last minute (') and lines[1].startswith('Link totals frames=')
    assert lines[2].startswith('Probe report #1 (') and ' sniff=5/3 | totals win=38 ' in lines[2]
    assert lines[3].startswith('Last loss 1 s ago: cause=silent last=HEARTBEAT') and lines[4].startswith('Last relink 0 s ago: first=HELLO')
    assert 'not polled' not in st
    call('command', CMD['latency'], 9000)
    lines = ltext(5, now()).split('\n')
    assert len(lines) == 5 and lines[2].endswith(' (not polled in fixed-latency mode: probe rxq asks once)'), lines[2]
    call('command', CMD['latency_off'], 0)
    j = json.loads('{' + ltext(6, now())[1:] + '}')
    assert j['lastLoss'] == {'ageS': 1, 'cause': 'silent', 'lastType': 'HEARTBEAT', 'rssi': -60, 'lqi': 32}  # 2 s - 350 ms ago
    # Cut to the buffer like the sketch's: always terminated.
    assert len(ltext(0, now(), 77, size=40)) == 39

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
decode_tail()
parse_commands()
desired_blob()
gen_clash()
print('PASS: protocol 4 frames (status tail on HELLO 19 / HEARTBEAT 13 bytes, none on shorter bodies, DIRECTIVE '
      'bodies 2..52, link_append_tail), probe config/reset/awake/sim parser (boundaries, errors with field and value, '
      'rounding), desired-set NVS blob (28 bytes, validity, generation counting), gen against CRC clashes.')
for base in BASES:
    config_push(base)
    config_gating(base)
    config_lost_and_budget(base)
    config_rejected(base)
    config_layout(base)
    config_link_failure(base)
    config_restart_strikes(base)
    config_conflict(base)
    config_ready(base)
print('PASS: remote parameters: one CONFIG at the HELLO, READY low until the probe reports the target; gating (CONTACT, '
      'OTA, TRIAL, a closure seen by trig_count only, OTA_TRANSFER/VERIFY, no tail, older probe, other layout, directives '
      'off) and priority (one-shot > SLEEP > OFFER > push > ACK); 6 sends per episode (also over repeated HELLOs of one '
      'boot) then NO_ANSWER (READY high on defaults), a new session retries; REJECTED; LAYOUT; FAILED(LINK) only for a '
      'set watched on probation; restart strikes (not power-on, our RESET, an update, after 10 min); CONFLICT after two '
      'overrides or frames of another station in 10 min; READY rules and state PROBE_SETUP.')
for base in BASES:
    query(base)
    directives(base)
    reset_rules(base)
    hello_count(base)
    awake_sleep(base)
    result_repeat(base)
    id_seeding(base)
    checkins(base)
print('PASS: LINK_R_QUERY after a station restart (at most 6, then protocol 3), one-shot directives (RESET holds READY '
      'until the HELLO with BOOT, never answers a HELLO with BOOT, never a second reboot with the first new HELLO lost, '
      'never expires while it may be armed; AWAKE running/ended and under probe sleep; SIM unsupported/rejected; same id '
      'resent at most 6 times; expiry after 120 s releases READY; replace; unpair; an older probe found later), the 8-bit '
      'seq wrap in a BOOT run, a HELLO without BOOT compares trig_count (late trip), a lost result is not resent, ids '
      'seeded from the probe, check-in counting.')
big = 0
for base in BASES:
    big = param_text(base)
print('PASS: operator text (ProbeParamText.h): the probe config table as documented, command replies and event lines '
      'word for word, the /status fragment valid JSON in every state with the rows the page reads by index (largest '
      '%d bytes of the 2560-byte buffer).' % big)
for base in BASES:
    link_metrics(base)
    rxq_poll_rules(base)
    link_text(base)
print('PASS: link metrics (protocol 5): the window\'s frames, RSSI, LQI (best = lowest), gaps, sequence losses (a missing '
      'frame, wrap 255 -> 0, a jump > 64, not after a loss or a restart\'s HELLO), bad / discarded / foreign verdicts; '
      'the RX quality poll (repeated until a block, then every period, at once after a relink or a probe restart, with '
      'SERVICE, after QUERY; never with period 0 or for protocol 1, 3 or 4 probes); the report decomposed (20 heard of '
      '21 windows, 19 sent, 18 received: one each lost up, not sent, lost down), a repeated period, inconsistent or '
      'decreasing counters and a restart only a baseline; replyDropped; loss causes (silent, check-in, sleep, restart) '
      'and the relink record; LinkStatsText lines word for word and the JSON in every state.')
# ---- Protocol 6: the probe's DC/DC (DC/DC block, DCDC directive, failure rules, auto, NVS record, texts) -----
CMD.update(dcdc_show=23, dcdc_on=24, dcdc_off=25, dcdc_rearm=26, dcdc_auto=27)
RES_BLOCKED = 5
DC = {n: i for i, n in enumerate('phase id lease keep slept offWanted leaseOff sessionPushed autoTries retryTimer restartCheck '
                                 'recInvalid failKind failReason recGen probeId recId mode recLease outcome reason flags startBoot '
                                 'onS startS known state wait close refusal attempt bflags src left dry on_s autoSlot upS failed '
                                 'auto sendable failSrc failId failOnS dOnS wasOn evidenceKey boot'.split())}
DP = dict(none=0, starting=1, on=2)
DO = dict(none=0, open=1, ok=2, interrupted=3, not_run=4, failed=5)
DF = dict(none=0, reboot=1, link=2, revert=3, probe=4, quality=5)
EV_SLOT, EV_DCDC = 2, 3
def dc(name): return call('dcdcInfo', DC[name]) & 0xFFFFFFFF
D_DCDC = pl.D_DCDC

class P6(P4):
    """A protocol 6 probe with the remote DC/DC controller as the station sees it (docs/probe-link.md, written
    independently of main.c): LINK_P_RXQ | LINK_P_DCDC in every tail, the DC/DC block at the end of every tailed
    frame (a change of it is reported), HELLO protocol 6, and its DCDC answers: off applied in every state (closes
    an on with reason station), on REFUSED / BUSY by its block, ACCEPTED and switched at once (switch False: stays
    PENDING), an on while on moves the attempt. res: a one-shot forced answer (result, det) for the next on.
    dcdc=False: a version 18 image without the controller (protocol 6, no flag, no block)."""
    def __init__(p, s, t0=1000, pid=None, reset=1, dcdc=True, **blk):
        super().__init__(s, t0, pid, reset)
        p.dcdc, p.switch, p.res, p.ons = dcdc, True, None, []
        p.dc = dict(state=pl.DCS_READY, wait=0, close=0, refusal=0, attempt=0, flags=0, src=0, on_s=0)
        p.dc.update(blk)
    def blk(p):
        d = p.dc
        return pl.dcdc_block(d['state'], d['wait'], d['close'], d['refusal'], d['attempt'], d['flags'], d['src'], d['on_s'],
                             d.get('left', 0))
    def tail(p, checkin=False):
        t = bytearray(super().tail(checkin))
        t[4] |= pl.P_RXQ | (pl.P_DCDC if p.dcdc else 0)
        return bytes(t)
    def frame(p, kind='hb', win=True, contact=False, checkin=False, tail=None, flags=0, seq=None):
        fl = RFLAGS | flags | (ACKWIN if win or checkin or p.force else 0) | (CONTACT if contact else 0)
        if tail is None:
            tail = kind == 'hello' or (bool(fl & ACKWIN) and not contact and (checkin or p.report))
        tb = p.tail(checkin) + (p.blk() if p.dcdc else b'') if tail else b''
        p.tail_out = p.last_tail = bool(tb)  # last_tail: the last frame carried the tail (take() keeps it)
        p.force = False
        sq = p.seq if seq is None else seq
        p.seq = (sq + 1) & 0xFF
        if kind == 'hello':
            return frame(HELLO, p.pid, sq, bytes([fl, p.trig]) + (2950).to_bytes(2, 'little') + (0x00010000).to_bytes(4, 'little') +
                         bytes([p.reset, 0xC4, 6]) + tb)
        return frame(HEARTBEAT, p.pid, sq, bytes([fl, p.trig]) + (2950).to_bytes(2, 'little') + bytes([0xC4]) + tb)
    def set_dc(p, **kw):
        p.dc.update(kw)
        p.report = True
    def close(p, why):
        p.set_dc(state=pl.DCS_WAIT, wait=pl.DCW_GAP, close=why, flags=p.dc['flags'] & ~(pl.DCB_KEEP | pl.DCB_LEASE))
    def take(p, r):
        if r['type'] == SLEEP and p.dc['state'] == pl.DCS_ON and not p.dc['flags'] & pl.DCB_KEEP:
            p.close(pl.DCO['sniff'])
        if not (r['type'] == DIRECTIVE and r['dir_id'] and r['op'] == D_DCDC):
            return super().take(r)
        if p.tail_out: p.report = False
        p.tail_out = p.boot = False
        a, d, i = r['args'], p.dc, r['dir_id']
        p.ons.append((i, a))
        if not p.dcdc: res, det = DR_UNSUPPORTED, 2
        elif not a: res, det = DR_FORMAT, 0
        elif a[0] > 1: res, det = DR_RANGE, 0
        elif a[0] == 0:
            res, det = DR_APPLIED, 0
            if d['state'] == pl.DCS_ON: p.close(pl.DCO['station'])
            elif d['state'] == pl.DCS_PENDING: p.set_dc(state=pl.DCS_READY)
        elif p.res:
            (res, det), p.res = p.res, None
        elif d['state'] == pl.DCS_REFUSED: res, det = pl.DR_REFUSED, d['refusal']
        elif d['state'] == pl.DCS_WAIT: res, det = DR_BUSY, d['wait']
        else:
            res, det = DR_ACCEPTED, 0
            if d['state'] not in (pl.DCS_ON, pl.DCS_PENDING):
                p.set_dc(state=pl.DCS_ON if p.switch else pl.DCS_PENDING, on_s=0,
                         flags=(pl.DCB_LEASE if a[1] | a[2] else 0) | (pl.DCB_KEEP if a[3] & 1 else 0))
            p.dc['attempt'] = i
        p.dir = (i, D_DCDC, res, det)
        p.report = p.force = True
    def restart(p, reset=1, **blk):
        super().restart(reset)
        p.dc = dict(state=pl.DCS_WAIT, wait=pl.DCW_UPTIME, close=0, refusal=0, attempt=0, flags=0, src=0, on_s=0)
        p.dc.update(blk)

def p6_pair(base, **kw):
    s = Station(base, PID); p = P6(s, **kw)
    r = p.hello(); p.tick()
    assert r['type'] == ACK and s.ready(p.t), r
    return s, p

def p6_on(p, lease=0, auto=False):
    """An on (the operator's, or auto already queued) through to RUNNING; returns its dir_id."""
    if not auto: assert call('command', CMD['dcdc_on'], lease) == RES_OK
    p.report = True
    r = p.window()
    assert r['type'] == DIRECTIVE and r['op'] == D_DCDC and r['args'] == pl.dcdc_args(1, lease), r
    p.window()
    assert slot(D_DCDC) == SL['running'] and dc('phase') == DP['on'] and dc('id') == r['dir_id'], (slot(D_DCDC), dc('phase'))
    return r['dir_id']

def dcdc_decode():
    def dec(f, k):
        mem.write(store, f, call('rx'))
        return call('decodeDcdc', len(f), k) & 0xFFFFFFFF
    def old_rxq(f, n):  # the protocol 5 station's rule: body >= tail end + 23 and a layout >= 1 at the tail end
        b = f[7:-2]
        return len(b) >= n + 8 + 23 and b[n + 8] >= 1
    t6, t5 = tl(pflags=pl.P_RXQ | pl.P_DCDC), tl(pflags=pl.P_RXQ)
    blk = pl.dcdc_block(pl.DCS_ON, close=pl.DCO['lease'], attempt=17, flags=pl.DCB_KEEP | pl.DCB_LEASE, src=3, on_s=1234, left=7)
    want = [pl.DCS_ON, 0, pl.DCO['lease'], 0, 17, pl.DCB_KEEP | pl.DCB_LEASE, 3, 7, 0, 1234]
    q = pl.rxq(win=300, ok=290)
    hb, h6 = heartbeat(PID, 2, ACKWIN | RFLAGS, 0)[7:-2], hello(PID, 1, ACKWIN | RFLAGS, 0, proto=6)[7:-2]
    for body, n, L, flags in ((hb + t6 + blk, 5, 29, 0b1011), (h6 + t6 + blk, 11, 35, 0b1011), (hb + t6 + q + blk, 5, 52, 0b1111),
                              (h6 + t6 + q + blk, 11, 58, 0b1111)):
        f = frame(HEARTBEAT if n == 5 else HELLO, PID, 3, body)
        assert f[0] == L and dec(f, 0) == flags and [dec(f, k) for k in range(1, 11)] == want, (L, dec(f, 0))
        assert old_rxq(f, n) == bool(flags & 4) and (not flags & 4 or dec(f, 11) == 1 and dec(f, 12) == 300)
    f = frame(HEARTBEAT, PID, 3, hb + t5 + q)  # the RX quality block without the flag: unchanged
    assert dec(f, 0) == 0b0111 and dec(f, 12) == 300
    f = frame(HEARTBEAT, PID, 3, hb + t6 + pl.dcdc_block(pl.DCS_WAIT, wait=pl.DCW_GAP, attempt=9, length=10))  # a later version
    assert dec(f, 0) == 0b1011 and dec(f, 1) == pl.DCS_WAIT and dec(f, 2) == pl.DCW_GAP and dec(f, 5) == 9 and not old_rxq(f, 5)
    for bad in (blk[:-1] + bytes([23]), blk[:-1] + bytes([7]), blk[:-1] + bytes([0]), blk[2:]):  # malformed lengths
        f = frame(HEARTBEAT, PID, 3, hb + t6 + bad)
        assert dec(f, 0) & 0b1011 == 0b0011, bad.hex()
    base = heartbeat(PID, 5, ACKWIN | RFLAGS, 3)[7:-2] + t6
    mem.write(store, frame(HEARTBEAT, PID, 5, base) + bytes(16), call('rx'))
    n = call('appendDcdc', pl.DCS_REFUSED, 5, pl.DCO['vdds'], pl.DCR['open'], 4, pl.DCB_OPEN_AT_BOOT, 1, 0, 1, 70000)
    out = bytes(mem.read(store, call('rx'), call('rx') + n))
    assert out == frame(HEARTBEAT, PID, 5, base + pl.dcdc_block(pl.DCS_REFUSED, close=pl.DCO['vdds'], refusal=pl.DCR['open'],
                                                                 attempt=4, flags=pl.DCB_OPEN_AT_BOOT, src=1, on_s=70000 & 0xFFFF,
                                                                 dry=True)), out.hex()
    # The parser.
    def p(text):
        mem.write(store, text.encode() + b'\0', call('line'))
        return call('parse2', 9), call('parse2', 4)
    assert p('probe dcdc') == (CMD['dcdc_show'], 0) and p('probe dcdc on') == (CMD['dcdc_on'], 0)
    for v in (0, 1, 2000):
        assert p('probe dcdc on %d' % v) == (CMD['dcdc_on'], v)
    for bad in ('probe dcdc on 2001', 'probe dcdc on x', 'probe dcdc on ', 'probe dcdc auto', 'probe dcdcx', 'probe dcdc onn'):
        assert p(bad)[0] == CMD['invalid'], bad
    assert p('probe dcdc off')[0] == CMD['dcdc_off'] and p('probe dcdc rearm')[0] == CMD['dcdc_rearm']
    assert p('probe dcdc auto on') == (CMD['dcdc_auto'], 1) and p('probe dcdc auto off') == (CMD['dcdc_auto'], 0)

def dcdc_slot(base):
    # Held while the probe waits, sent at READY, ACCEPTED and RUNNING in the same frame, ended by the station's off.
    s, p = p6_pair(base, state=pl.DCS_WAIT, wait=pl.DCW_UPTIME, left=60)
    assert call('command', CMD['dcdc_on'], 0) == RES_OK and slot(D_DCDC) == SL['pending'] and slot(D_DCDC, 10) == 4
    for _ in range(3):
        p.report = True
        assert p.window()['type'] == ACK and slot(D_DCDC) == SL['pending']
    assert dc('known') and dc('state') == pl.DCS_WAIT and not dc('sendable')
    p.set_dc(state=pl.DCS_READY, wait=0)
    i = p6_on(p, auto=True)
    assert ptext(2) == 'Probe DC/DC on (id %d): on.' % i and s.ready(p.t)
    assert (dc('outcome'), dc('recId'), dc('mode'), dc('recLease')) == (DO['open'], i, 1, 0)
    p.dc['on_s'] = 75
    assert call('command', CMD['dcdc_off'], 0) == RES_OK and slot(D_DCDC) == SL['pending'] and slot(D_DCDC, 5) == 0
    r = p.window()
    assert r['op'] == D_DCDC and r['args'] == pl.dcdc_args(0) and r['dir_id'] != i
    p.window()  # APPLIED: DONE; the block shows close station for our attempt: ended, benign
    assert slot(D_DCDC) == SL['done'] and dc('phase') == DP['none'] and (dc('outcome'), dc('reason')) == (DO['ok'], pl.DCO['station'])
    assert ptext(2) == 'Probe DC/DC ended (id %d): station, on 75 s.' % i and not dc('failed') and s.ready(p.t)
    # Lapse: accepted, never ON within 5 s (the probe's request lapsed): sent again when READY.
    p.switch = False
    p.set_dc(state=pl.DCS_READY, wait=0)
    call('command', CMD['dcdc_on'], 0)
    r = p.window(); i = r['dir_id']
    assert r['op'] == D_DCDC
    p.window()
    assert slot(D_DCDC) == SL['accepted'] and dc('phase') == DP['starting'] and dc('state') == pl.DCS_PENDING
    p.t += 5000000; s.poll(p.t)
    assert dc('phase') == DP['none'] and slot(D_DCDC) == SL['pending'] and dc('outcome') == DO['not_run']
    p.set_dc(state=pl.DCS_READY); p.switch = True
    r = p.window(); assert r['op'] == D_DCDC and r['dir_id'] == i and slot(D_DCDC, 2) == 2
    p.window(); assert slot(D_DCDC) == SL['running']
    call('command', CMD['dcdc_off'], 0); p.window(); p.window()
    # BUSY (a race): sent again; REFUSED: rejected; RANGE: rejected.
    p.t += 11000000; p.set_dc(state=pl.DCS_READY, wait=0)
    p.res = (DR_BUSY, pl.DCW_GAP)
    call('command', CMD['dcdc_on'], 0)
    i = p.window()['dir_id']
    r = p.window()  # BUSY judged: sent again (same id) in the same window, the block still READY
    assert r['dir_id'] == i and slot(D_DCDC) == SL['sent'] and slot(D_DCDC, 2) == 2 and slot(D_DCDC, 3) == DR_BUSY
    p.window(); assert slot(D_DCDC) == SL['running']
    call('command', CMD['dcdc_off'], 0); p.window(); p.window()
    p.set_dc(state=pl.DCS_READY, wait=0)
    p.res = (pl.DR_REFUSED, pl.DCR['pwrctl'])
    call('command', CMD['dcdc_on'], 0); i = p.window()['dir_id']; p.window()
    assert slot(D_DCDC) == SL['rejected'] and (slot(D_DCDC, 3), slot(D_DCDC, 4)) == (pl.DR_REFUSED, pl.DCR['pwrctl'])
    assert ptext(2) == 'Probe DC/DC on (id %d): refused by the probe for its boot (pwrctl).' % i
    # Expiry: pending for 600 s (the probe never ready).
    p.set_dc(state=pl.DCS_WAIT, wait=pl.DCW_VDDS)
    call('command', CMD['dcdc_on'], 0); p.window()
    p.t += 599000000; s.poll(p.t)
    assert slot(D_DCDC) == SL['pending']
    p.t += 2000000; s.poll(p.t)
    assert slot(D_DCDC) == SL['expired'] and ptext(2) == 'Probe DC/DC on (id 0): expired (not delivered within 600 s).'
    # The lease watchdog: still ON 10 s after its lease: the station sends off.
    s, p = p6_pair(base)
    i = p6_on(p, lease=20)
    assert (dc('lease'), slot(D_DCDC, 9)) == (20, 0x00001401)
    for _ in range(280):  # 28 s of heartbeats (the probe-side lease never closes it: a probe bug)
        p.tick()
    s.poll(p.t)
    assert slot(D_DCDC) == SL['running']
    for _ in range(25):
        p.tick()
    s.poll(p.t)  # lease + 10 s: off
    assert dc('leaseOff') and slot(D_DCDC) == SL['pending'] and slot(D_DCDC, 5) == 0
    assert p.window()['args'] == pl.dcdc_args(0)
    # Priority: RESET > DCDC off > AWAKE > SIM > DCDC on (an off is queued only while the probe may be on).
    s, p = p6_pair(base); p.sim = DR_APPLIED
    p6_on(p)
    call('command', CMD['awake'], 6); call('command', CMD['sim'], 2); call('command', CMD['dcdc_off'], 0); call('command', CMD['reset'], 0)
    assert p.window()['op'] == D_RESET
    s, p = p6_pair(base); p.sim = DR_APPLIED
    p6_on(p)
    call('command', CMD['awake'], 6); call('command', CMD['sim'], 2); call('command', CMD['dcdc_off'], 0)
    ops = [p.window()['op'] for _ in range(3)]
    assert ops == [D_DCDC, D_AWAKE, D_SIM], ops
    s, p = p6_pair(base)
    assert call('command', CMD['dcdc_off'], 0) == RES_OK and slot(D_DCDC) == SL['none']  # not on: only auto off
    s, p = p6_pair(base); p.sim = DR_APPLIED
    call('command', CMD['dcdc_on'], 0); call('command', CMD['sim'], 2)
    p.report = True
    ops = [p.window()['op'], p.window()['op']]
    assert ops == [D_SIM, D_DCDC], ops
    # Unsupported: a protocol 4 probe (the command refused; given before its tail: unsupported/op at once), a
    # version 18 image without the controller (unsupported/build); nothing is sent.
    s = Station(base, PID); p = P4(s)
    assert call('command', CMD['dcdc_on'], 0) == RES_OK
    p.hello()
    assert slot(D_DCDC) == SL['unsupported'] and slot(D_DCDC, 4) == 0 and call('command', CMD['dcdc_on'], 0) == RES_INVALID
    assert ptext(2) == 'Probe DC/DC on (id 0): unsupported by the probe (protocol 5 or older).'
    s = Station(base, PID); p = P6(s, dcdc=False)
    call('command', CMD['dcdc_on'], 0)
    p.hello()
    assert slot(D_DCDC) == SL['unsupported'] and slot(D_DCDC, 4) == 2 and not p.ons and not dc('known')
    assert call('command', CMD['dcdc_on'], 0) == RES_INVALID and s.ready(p.t)

def dcdc_failures(base):
    # F1: a probe restart during an attempt (also a send in flight); not our RESET, not an update.
    s, p = p6_pair(base)
    i = p6_on(p)
    p.dc['on_s'] = 40
    p.report = True; p.window()
    p.restart(4); p.hello(dt=40000)
    assert dc('failed') and (dc('failKind'), dc('failReason'), dc('failId')) == (DF['reboot'], 4, i) and dc('phase') == DP['none']
    assert (dc('outcome'), dc('reason')) == (DO['failed'], DF['reboot'] << 4 | 4) and slot(D_DCDC) == SL['ended']
    assert ptext(2) == ('Probe DC/DC FAILED: probe restarted during attempt %d (reset src 4). DC/DC stays off until probe dcdc '
                        'rearm.' % i)
    assert call('command', CMD['dcdc_on'], 0) == RES_BLOCKED and s.ready(p.t)
    assert call('command', CMD['dcdc_auto'], 1) == RES_OK
    p.set_dc(state=pl.DCS_READY, wait=0); p.window()
    assert slot(D_DCDC) == SL['ended'] and stat('directives') == 1  # the mark: no auto push
    assert call('command', CMD['dcdc_rearm'], 0) == RES_OK and not dc('failed') and call('command', CMD['dcdc_rearm'], 0) == RES_UNCHANGED
    assert ptext(2) == 'Probe DC/DC: failure mark cleared; on again only by probe dcdc on or auto.'
    r = p.window()  # rearm + auto: the push in the next window, on the block already known (no new tail)
    assert not p.last_tail and r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(1, 0) and slot(D_DCDC) == SL['sent'], r
    s, p = p6_pair(base)  # the send in flight: lost, then the probe restarts
    call('command', CMD['dcdc_on'], 0); p.report = True
    p.deaf = True; p.window(); p.deaf = False
    assert slot(D_DCDC) == SL['sent']
    p.restart(1); p.hello(dt=40000)
    assert dc('failed') and dc('failKind') == DF['reboot'] and slot(D_DCDC) == SL['cancelled']
    s, p = p6_pair(base)  # our RESET: benign (outcome ok, reboot)
    i = p6_on(p)
    call('command', CMD['reset'], 0)
    assert p.window()['op'] == D_RESET
    p.restart(6); p.hello(dt=40000)
    assert not dc('failed') and (dc('outcome'), dc('reason')) == (DO['ok'], pl.DCO['reboot']) and dc('phase') == DP['none']
    s, p = p6_pair(base)  # an update's reboot (offered): benign
    assert load_bundle(BUNDLE)
    i = p6_on(p)
    call('command', CMD['update'], 0)
    assert p.window()['type'] == OTA_OFFER
    p.restart(6); p.hello(dt=40000)
    assert not dc('failed') and dc('reason') == pl.DCO['ota']
    call('clearBundle')
    # F2: READY lost during the attempt (not after our SLEEP, not during an update or with a RESET pending). A probe
    # that stayed on reports nothing new (its block did not change: no tail), so the first reply after the relink is
    # the off, also in fixed-latency mode (no RX quality poll there); a probe that went off meanwhile reports it first.
    for fixed in (False, True):
        s, p = p6_pair(base)
        if fixed: assert call('command', CMD['latency'], 8000) == RES_OK
        i = p6_on(p)
        p.t += 400000; s.poll(p.t)
        assert dc('failed') and dc('failKind') == DF['link'] and not s.ready(p.t)
        assert ptext(2) == 'Probe DC/DC FAILED: link lost during attempt %d (on 0 s). DC/DC stays off until probe dcdc rearm.' % i
        r = p.window()
        assert not p.last_tail and r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(0), (fixed, r)
        p.window()  # APPLIED; the block shows the station's close: no further off
        assert slot(D_DCDC) == SL['done'] and p.dc['close'] == pl.DCO['station'] and dc('phase') == DP['none'], fixed
        assert [p.window()['type'] for _ in range(5)] == [ACK] * 5, fixed
    s, p = p6_pair(base)  # the probe went off meanwhile (its own link revert): it reports that, no off
    p6_on(p)
    p.t += 400000; s.poll(p.t)
    p.close(pl.DCO['link'])
    r = p.window()
    assert p.last_tail and r['type'] == ACK and dc('phase') == DP['none'] and slot(D_DCDC) == SL['ended'], (r, slot(D_DCDC))
    # "No" holds until the probe shows it: F5 during an auto attempt (lease 0) with every off lost (the probe deaf to
    # the station, the station hearing it): an off in every reply window, also after its slot failed (6 sends: a new
    # off), until one gets through and the block shows the probe off.
    s, p = p6_pair(base)
    call('command', CMD['dcdc_auto'], 1)
    i = p6_on(p, auto=True)
    for k in range(31):
        p.seq = (p.seq + 1) & 0xFF; p.tick()
    call('closeWindow', s.t(p.t))
    assert dc('failed') and dc('failKind') == DF['quality'] and slot(D_DCDC) == SL['pending']
    p.deaf = True
    offs = [p.window() for _ in range(9)]
    p.deaf = False
    assert all(r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(0) for r in offs), offs
    assert len({r['dir_id'] for r in offs}) == 2 and slot(D_DCDC, 2) == 3 and p.dc['state'] == pl.DCS_ON
    p.window(); p.window()
    assert p.dc['close'] == pl.DCO['station'] and slot(D_DCDC) == SL['done'] and dc('phase') == DP['none']
    assert [p.window()['type'] for _ in range(5)] == [ACK] * 5
    s, p = p6_pair(base)  # the operator's "no" holds the same way (an attempt of ours, no mark)
    p6_on(p)
    assert call('command', CMD['dcdc_off'], 0) == RES_OK and dc('offWanted')
    p.deaf = True
    offs = [p.window() for _ in range(8)]
    p.deaf = False
    assert all(r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(0) for r in offs) and len({r['dir_id'] for r in offs}) == 2
    p.window(); p.window()
    assert slot(D_DCDC) == SL['done'] and not dc('offWanted') and not dc('failed') and p.dc['close'] == pl.DCO['station']
    assert [p.window()['type'] for _ in range(5)] == [ACK] * 5
    s, p = p6_pair(base)
    p6_on(p)
    call('command', CMD['sleep'], 0)
    assert p.window()['type'] == SLEEP and dc('slept')
    p.t += 400000; s.poll(p.t)
    assert not dc('failed')
    call('command', CMD['wake'], 0)
    p.hello(dt=40000)  # the next session: the block shows close sniff after our SLEEP: benign
    assert not dc('failed') and (dc('outcome'), dc('reason')) == (DO['ok'], pl.DCO['sniff'])
    # F3: every failure close reason ends the attempt with a mark; sniff without our SLEEP too; benign ones do not.
    for why in ('link', 'vdds', 'rf', 'readback', 'unexpected', 'lost', 'stuck', 'sniff'):
        s, p = p6_pair(base)
        i = p6_on(p)
        p.close(pl.DCO[why]); p.window()
        assert dc('failed') and (dc('failKind'), dc('failReason')) == (DF['revert'], pl.DCO[why]) and slot(D_DCDC) == SL['ended'], why
    assert ptext(2).startswith('Probe DC/DC FAILED: the probe ended attempt %d with sniff' % i)
    for why in ('lease', 'station', 'ota', 'flash', 'reboot', 'trial'):
        s, p = p6_pair(base)
        p6_on(p)
        p.close(pl.DCO[why]); p.window()
        assert not dc('failed') and (dc('outcome'), dc('reason')) == (DO['ok'], pl.DCO[why]), why
    # F4: the probe's evidence, also without an attempt of ours.
    for refusal, src, flags, fail in (('open', 1, pl.DCB_OPEN_AT_BOOT, True), ('pwrctl', 1, 0, True), ('vdds', 0, pl.DCB_REC, True),
                                      ('rf', 0, 0, True), ('readback', 0, 0, True), ('unexpected', 0, 0, True), ('stuck', 0, 0, True),
                                      ('src', 3, 0, True), ('src', 4, 0, True), ('src', 2, 0, False), ('src', 5, 0, False),
                                      ('lost', 1, 0, False), ('lost', 1, pl.DCB_OPEN_AT_BOOT, True)):
        s = Station(base, PID)
        p = P6(s, state=pl.DCS_REFUSED, refusal=pl.DCR[refusal], src=src, flags=flags)
        p.hello(); p.tick()
        assert dc('failed') == fail and s.ready(p.t), (refusal, src, flags)
        if fail:
            assert (dc('failKind'), dc('failReason'), dc('outcome')) == (DF['probe'], pl.DCR[refusal], DO['none'])
        else:
            assert pi('evKind') == EV_DCDC and dc('evidenceKey')
    assert ptext(2).startswith('Probe DC/DC FAILED: the probe reports a DC/DC failure (journal lost; reset src 1 pin or watchdog)')
    s = Station(base, PID); p = P6(s, state=pl.DCS_REFUSED, refusal=pl.DCR['src'], src=2); p.hello()
    assert ptext(2) == ('Probe DC/DC refused by the probe this boot: reset src 2 VDDS loss (not counted as a DC/DC failure).')
    ev = pi('evGen'); p.report = True; p.window()
    assert pi('evGen') == ev  # reported once per probe boot
    s = Station(base, PID); p = P6(s, state=pl.DCS_REFUSED, refusal=pl.DCR['vdds'], flags=pl.DCB_REC); p.hello()
    assert ptext(2) == 'Probe DC/DC FAILED: the probe reports a DC/DC failure (failure record: vdds). DC/DC stays off until probe dcdc rearm.'
    # F5: 30 uplink frames lost in a station minute while on: a mark and an off.
    s, p = p6_pair(base)
    i = p6_on(p)
    for k in range(31):
        p.seq = (p.seq + 1) & 0xFF  # one lost before each
        p.tick()
    call('closeWindow', s.t(p.t))
    assert dc('failed') and (dc('failKind'), dc('failReason')) == (DF['quality'], 31) and slot(D_DCDC) == SL['pending']
    assert ptext(2) == ('Probe DC/DC FAILED: 31 uplink frames lost in a minute during attempt %d. DC/DC stays off until probe '
                        'dcdc rearm.' % i)
    s, p = p6_pair(base)
    p6_on(p)
    for k in range(29):
        p.seq = (p.seq + 1) & 0xFF; p.tick()
    call('closeWindow', s.t(p.t))
    assert not dc('failed')

def dcdc_restart(base):
    # A station restart with an attempt open: INTERRUPTED; the probe's block at the relink decides.
    for close, fail in ((pl.DCO['link'], False), (pl.DCO['sniff'], False), (pl.DCO['vdds'], True), (None, False)):
        s, p = p6_pair(base)
        call('dcdcBoot', 12)
        i = p6_on(p)
        assert (dc('outcome'), dc('startBoot')) == (DO['open'], 12)
        n = call('dcdcBlob'); blob = bytes(mem.read(store, call('line'), call('line') + n))
        s = Station(base, PID)  # restarted: the record from NVS
        mem.write(store, blob, call('line'))
        assert call('dcdcLoad', n) == 1 and dc('outcome') == DO['interrupted'] and dc('restartCheck')
        if close is None:  # the probe restarted meanwhile (a clean gate): its attempt 0
            p.restart(1, state=pl.DCS_READY, wait=0)
        else:
            p.close(close)
        p.hello(dt=40000)
        assert dc('failed') == fail and not dc('restartCheck'), (close, fail)
        assert dc('outcome') == (DO['failed'] if fail else DO['interrupted']), close
    # Reconcile: an ON this station session did not start: adopted with auto on, else "no" (off).
    for auto in (True, False):
        s = Station(base, PID); p = P6(s, state=pl.DCS_ON, attempt=33, on_s=500)
        if auto: call('command', CMD['dcdc_auto'], 1)
        r = p.hello()
        if auto:
            assert r['type'] == ACK and dc('phase') == DP['on'] and dc('id') == 33 and dc('sessionPushed') and dc('outcome') == DO['open']
            assert ptext(2) == 'Probe DC/DC: attempt 33 found on (not started in this station session): kept (auto on).'
        else:
            assert r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(0) and dc('phase') == DP['none']
            p.tick(); p.window()
            assert p.dc['close'] == pl.DCO['station'] and not dc('failed')

def dcdc_auto(base):
    s, p = p6_pair(base, state=pl.DCS_WAIT, wait=pl.DCW_UPTIME, left=30)
    assert call('command', CMD['dcdc_auto'], 1) == RES_OK and dc('auto') and call('command', CMD['dcdc_auto'], 1) == RES_UNCHANGED
    p.report = True; p.window()
    assert slot(D_DCDC) == SL['none']  # not before READY
    p.set_dc(state=pl.DCS_READY, wait=0)
    r = p.window()  # the READY block: the push in the same frame's reply
    assert r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(1, 0) and dc('autoSlot')
    p.window()
    assert slot(D_DCDC) == SL['running'] and dc('sessionPushed')
    p.close(pl.DCO['lease']); p.window()
    p.t += 11000000; p.set_dc(state=pl.DCS_READY, wait=0); p.window(); p.report = True; p.window()
    assert slot(D_DCDC) == SL['ended'] and stat('directives') == 1  # once per probe session
    p.t += 31000000; s.poll(p.t)  # a new session (a wake): one more
    p.hello(dt=0)
    assert slot(D_DCDC) in (SL['pending'], SL['sent']) and not dc('sessionPushed')
    # 3 tries per session, 30 s apart: a probe that answers BUSY every time.
    s, p = p6_pair(base)
    call('command', CMD['dcdc_auto'], 1)
    sends = []
    for k in range(120):
        p.res = (DR_BUSY, pl.DCW_GAP)
        p.report = True
        r = p.window()
        if r['type'] == DIRECTIVE: sends.append(p.t)
        p.t += 1000000; s.poll(p.t)
    assert len(sends) == 18 and dc('autoTries') == 3 and not dc('sessionPushed'), (len(sends), dc('autoTries'))
    gaps = [b - a for a, b in zip(sends, sends[1:])]
    assert sorted(gaps)[-2:][0] >= 30000000, gaps  # two backoffs of at least 30 s
    # Auto is judged before every reply on the block already known: `probe dcdc auto on` with the probe READY and
    # its block unchanged (no tail since the HELLO), and the end of a backoff (no tail since the failed slot).
    s, p = p6_pair(base)
    assert call('command', CMD['dcdc_auto'], 1) == RES_OK
    r = p.window()
    assert not p.last_tail and r['type'] == DIRECTIVE and r['args'] == pl.dcdc_args(1, 0), r
    s, p = p6_pair(base)
    call('command', CMD['dcdc_auto'], 1)
    seen = []
    for _ in range(80):
        p.res = (DR_BUSY, pl.DCW_GAP)
        seen.append((p.window()['type'], p.last_tail))
        s.poll(p.t)
    ons = [k for k, (t, _) in enumerate(seen) if t == DIRECTIVE]
    assert ons[:6] == list(range(6)) and 65 <= ons[6] <= 68 and not seen[ons[6]][1], ons
    # Not under probe sleep, an update, a RESET, CONFLICT or the mark; never for a newly paired probe.
    for setup in ('sleep', 'reset', 'conflict', 'mark'):
        s, p = p6_pair(base)
        call('command', CMD['dcdc_auto'], 1)
        if setup == 'sleep': call('command', CMD['sleep'], 0)
        elif setup == 'reset': call('command', CMD['reset'], 0); p.deaf = True
        elif setup == 'conflict':
            s.feed(frame(ACK, PID, 0, bytes([0xC4, 1])), p.t + 2000); s.feed(frame(ACK, PID, 0, bytes([0xC4, 2])), p.t + 3000)
            assert pi('mark') == PM['conflict']
        else:
            p.restart(4); p.hello(dt=40000)  # no attempt: a restart is no mark; give one
            p.set_dc(state=pl.DCS_REFUSED, refusal=pl.DCR['stuck'])
        p.report = True; p.window()
        assert not (slot(D_DCDC) in (SL['pending'], SL['sent']) and slot(D_DCDC, 5) == 1), setup
    s, p = p6_pair(base)
    call('command', CMD['dcdc_auto'], 1)
    call('command', CMD['pair'], 0)
    q = P6(s, pid=OTHER); q.hello(); q.tick()
    assert pi('tailKnown') and stat('pairedId') == OTHER and not dc('auto') and dc('probeId') == OTHER and slot(D_DCDC) == SL['none']

def dcdc_nvs(base):
    s, p = p6_pair(base)
    g0 = dc('recGen')
    call('dcdcBoot', 7)
    call('command', CMD['dcdc_auto'], 1)
    assert dc('recGen') == g0 + 1
    i = p6_on(p, lease=60)
    assert dc('recGen') > g0 + 1 and (dc('startBoot'), dc('recLease'), dc('recId')) == (7, 60, i)
    n = call('dcdcBlob'); blob = bytes(mem.read(store, call('line'), call('line') + n))
    assert n == 24 and struct.unpack_from('<IIBBHBBBBHHI', blob)[:4] == (0x31444344, PID, i, 1)
    s = Station(base, PID)
    mem.write(store, blob, call('line'))
    assert call('dcdcLoad', 24) == 1 and dc('auto') and dc('recId') == i and dc('outcome') == DO['interrupted']
    for k, v in ((0, 0x31444345), (15, 1), (12, 9), (9, 2), (10, 0xD1), (14, 8)):  # magic, reserved, outcome, mode, lease, flags
        b = bytearray(blob)
        if k == 10: struct.pack_into('<H', b, 10, 2001)
        else: b[k] = v & 0xFF
        s = Station(base, PID)
        mem.write(store, bytes(b), call('line'))
        assert call('dcdcLoad', 24) == 0 and dc('recInvalid') and not dc('auto') and dc('recId') == 0, k
    assert call('dcdcLoad', 23) == 2
    # Another probe's first frame: a fresh record (auto off, no mark), bound to it; the old probe again: fresh too.
    s = Station(base, PID)
    mem.write(store, blob, call('line')); call('dcdcLoad', 24)
    call('command', CMD['pair'], 0)
    q = P6(s, pid=OTHER); q.hello()
    assert dc('probeId') == OTHER and not dc('auto') and dc('recId') == 0
    # An F5 mark across a restart: the record keeps 4 bits of the count (15), the text names the threshold.
    s, p = p6_pair(base)
    i = p6_on(p)
    for k in range(42):
        p.seq = (p.seq + 1) & 0xFF; p.tick()
    call('closeWindow', s.t(p.t))
    assert (dc('failKind'), dc('failReason'), dc('reason')) == (DF['quality'], 42, DF['quality'] << 4 | 15)
    assert 'FAILED: 42 uplink frames lost in a minute during attempt %d. DC/DC stays off' % i in ptext(8)
    n = call('dcdcBlob'); blob = bytes(mem.read(store, call('line'), call('line') + n))
    s = Station(base, PID)
    mem.write(store, blob, call('line'))
    assert call('dcdcLoad', 24) == 1 and dc('failed') and dc('failKind') == DF['none']
    assert 'FAILED: 30 or more uplink frames lost in a minute during attempt %d. DC/DC stays off' % i in ptext(8), ptext(8)

def dcdc_old_station(base):
    # A protocol 5 station (Config::dcdc false): the block ignored, never op 6, RX quality decoded as before.
    s = Station(base, PID); call('dcdcCfg', 0)
    p = P6(s); p.hello(); p.tick()
    assert not dc('known') and call('command', CMD['dcdc_on'], 0) == RES_INVALID and call('command', CMD['dcdc_auto'], 1) in (RES_OK, RES_UNCHANGED)
    p.report = True
    for _ in range(5):
        assert p.window()['type'] == ACK
    rx0 = met('rxqReports')
    f = frame(HEARTBEAT, PID, p.seq, heartbeat(PID, 0, ACKWIN | RFLAGS, 0)[7:-2] + p.tail() + pl.rxq(win=10, ok=9) + p.blk())
    p.seq += 1; p.t += 100000
    assert s.feed(f, p.t)['type'] == ACK and met('rxqReports') == rx0 + 1 and stat('directives') == 0 and s.ready(p.t)

def dcdc_text(base):
    s, p = p6_pair(base)
    call('dcdcBoot', 12)
    p.t += 345000000; s.poll(p.t)
    i = p6_on(p)
    p.set_dc(on_s=1234); p.window()
    assert ptext(8).split('\n') == [
        'DC/DC: probe image remote (real); state on, attempt %d, on 1234 s, lease none, keep_in_sniff off; last close -; refused -.' % i,
        'Station: auto off, failure mark none. Last attempt %d: on, lease none, started at station boot 12 +%d s, outcome open (on 1234 s).'
        % (i, dc('startS')),
        'probe dcdc | probe dcdc on [1-2000 s] | probe dcdc off | probe dcdc rearm | probe dcdc auto on|off']
    assert 345 <= dc('startS') <= 347
    assert ptext(10) == 'DC/DC probe=on id=%d on_s=1234 lease=none close=- refused=- | auto=0 failed=0 slot=running last=%d/open' % (i, i)
    assert ' dcdc=on 1234 s |' in ptext(3, s.t(p.t))
    d = status_json(s.t(p.t))['dcdc']
    assert d == {'support': 'remote', 'dry': False, 'state': 'on', 'wait': None, 'left': 0, 'attempt': i, 'onS': 1234, 'keep': False,
                 'lease': False, 'close': None, 'refused': None, 'src': None, 'openAtBoot': False, 'auto': False, 'failed': False,
                 'fail': None, 'last': {'id': i, 'mode': 'on', 'lease': 0, 'outcome': 'open', 'reason': None, 'boot': 12,
                                        'startS': dc('startS'), 'onS': 1234}}, d
    d = status_json(s.t(p.t))['directives']['dcdc']
    assert d['state'] == 'running' and d['id'] == i
    # Replies.
    def cmd(text, saved=1):
        mem.write(store, text.encode() + b'\0', call('line'))
        c = call('parse2', 9)
        return ptext(9, s.t(p.t), call('command', c, call('parse2', 4)), saved)
    assert cmd('probe dcdc auto on') == ('DC/DC auto on: the station switches the probe\'s DC/DC on once per probe session when the '
                                         'probe reports ready.')
    assert cmd('probe dcdc auto on') == 'DC/DC auto is already on.'
    assert cmd('probe dcdc off') == 'Probe DC/DC off: auto off; off sent in the next reply window.' and not dc('auto')
    assert cmd('probe dcdc rearm') == 'No DC/DC failure mark.'
    assert cmd('probe dcdc on 600', saved=0) == ('Probe DC/DC on (lease 600 s): sent when the probe reports ready (at most 600 s from '
                                                 'now); auto stays off. Could not save the DC/DC setting; it applies until the '
                                                 'station restarts.')
    # The failed state.
    s = Station(base, PID); p = P6(s, state=pl.DCS_REFUSED, refusal=pl.DCR['open'], src=4, flags=pl.DCB_OPEN_AT_BOOT)
    call('command', CMD['dcdc_auto'], 1)
    p.hello(); p.tick()
    t = ptext(8).split('\n')
    assert t[0] == 'DC/DC: probe image remote (real); state refused (open attempt at boot: reset while on; reset src 4 VDDR loss).'
    assert t[1] == ('Station: auto on, FAILED: the probe reports a DC/DC failure (open attempt at boot: reset while on; reset src 4 '
                    'VDDR loss). DC/DC stays off until probe dcdc rearm. No attempt yet.'), t[1]
    assert cmd('probe dcdc on').startswith('DC/DC failure mark set: probe dcdc rearm first (')
    d = status_json(s.t(p.t))['dcdc']
    assert (d['state'], d['refused'], d['src'], d['openAtBoot'], d['failed'], d['fail'], d['last']) == \
        ('refused', 'open', 4, True, True, 'probe open', None), d
    # Every state within the buffer, valid JSON (unknown, old station, protocol 4 probe, wait, pending, failed kinds).
    s = Station(base, PID); assert status_json(0)['dcdc']['support'] is None
    s = Station(base, PID); P4(s).hello(); assert status_json(0)['dcdc']['support'] == 'none'
    s, p = p6_pair(base, state=pl.DCS_WAIT, wait=pl.DCW_UPTIME, left=99); d = status_json(s.t(p.t))['dcdc']
    assert (d['state'], d['wait'], d['left']) == ('wait', 'uptime', 99)
    for kind in ('reboot', 'link', 'quality'):
        s, p = p6_pair(base); i = p6_on(p)
        if kind == 'reboot': p.restart(4); p.hello(dt=40000)
        elif kind == 'link': p.t += 400000; s.poll(p.t)
        else:
            for _ in range(31): p.seq = (p.seq + 1) & 0xFF; p.tick()
            call('closeWindow', s.t(p.t))
        assert status_json(s.t(p.t))['dcdc']['fail'] == kind and len(ptext(0, s.t(p.t))) < 2559 - 200

for base in BASES:
    dcdc_decode() if base == BASES[0] else None
    dcdc_slot(base)
    dcdc_failures(base)
    dcdc_restart(base)
    dcdc_auto(base)
    dcdc_nvs(base)
    dcdc_old_station(base)
    dcdc_text(base)
print('PASS: protocol 6 DC/DC at the station: block decoding (tail + block, tail + RX quality + block up to L 58, a later '
      'longer block, malformed lengths ignored, the protocol 5 rule never takes the block for an RX quality block, '
      'link_append_dcdc), the probe dcdc parser; the DCDC slot (held while WAIT, sent at READY, ACCEPTED and RUNNING in one '
      'frame, lapse and BUSY resent, REFUSED rejected, 600 s expiry, the lease watchdog, priority RESET > off > AWAKE > SIM > '
      'on, unsupported for protocol 4 and a version 18 image without the controller); failure marks F1 (a restart during an '
      'attempt or a send, not our RESET or update), F2 (READY lost, not after SLEEP; the off is the first reply after the '
      'relink with no new tail, also in fixed-latency mode; none to a probe that reports it went off), F3 (every failure '
      'close, sniff without SLEEP; benign closes), F4 (every refusal reason and source, benign ones reported once), F5 (30 '
      'losses a minute); "no" held until the probe shows it (F5 during an auto attempt and the operator\'s off: an off in '
      'every window past 6 lost sends, none once it took); the mark blocks on and auto until rearm; a station restart '
      '(INTERRUPTED, then the block decides), reconcile (adopt with auto, else off), auto (at READY, judged before every '
      'reply on the known block: after auto on, a rearm and a backoff with no new tail; once per session, 3 tries 30 s '
      'apart, never in sleep, RESET, CONFLICT, with the mark or for a newly paired probe), the 24-byte NVS record (round '
      'trip, invalid blobs, per probe, an F5 count after a restart), READY never held, a protocol 5 station unaffected, the '
      'operator texts and JSON.')
result = {'passed': True, 'timer_bases': list(BASES),
          'scope': 'StationLink and ProbeBundleStore logic with simulated radio timing and NOR flash; CC1101, ESP32 tasks and real probe untested.'}
(ROOT / 'station-link-validation.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
