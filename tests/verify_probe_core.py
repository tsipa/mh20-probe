"""Exercise the CC1310 probe core (firmware/probe_cc1310/common/probe_core.c) on a simulated
platform: boot and first link, sniff and WAKE, heartbeat cadence and reply windows, link
timeout, SLEEP, TRIGGERED latency and burst, CONTACT heartbeats, bounce, chatter and release, LED
pattern (also the fast blink while the station reports service mode), battery, trial
confirmation and timeout, the OTA client with real images (happy path, rollback and every
failure), malformed frames, longer bodies of newer stations and 32-bit clock wrap-around."""
from pathlib import Path
import struct
import sys
import wasmtime

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_testlib as pl  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
ENGINE = wasmtime.Engine()
MODULE = wasmtime.Module.from_file(ENGINE, str(ROOT/'build/tests/probe_core.wasm'))
WRAP = 2**32
S, MS = 1_000_000, 1000
ID, OTHER = 0x12345678, 0x12345679
SLEEP_A, TX_A, RX_A = 0, 1, 2
EV_BOOT, EV_WAKE, EV_CONTACT, EV_TX_DONE, EV_RX_FRAME, EV_RX_TIMEOUT = range(6)
M_SNIFF, M_ACTIVE, M_TRIGGERED, M_RELEASING, M_OTA = range(5)
B_LED, B_IRQ, B_ABORT, B_LONG, B_ABORTED, B_GOT, B_SCHED = 1, 2, 4, 8, 16, 32, 64
(P_LEAD_COLD, P_LEAD_HOT, P_RX_LEAD, P_IRQ_LAT, P_BATTERY, P_ERASE_US, P_ERASE_FAIL_AT,
 P_PROG_FAIL_ADDR, P_STUCK_ADDR, P_PROBE_ID, P_PROG_FAIL_SKIP, P_FIRST_SKEW,
 P_CHATTER_T0, P_CHATTER_T1, P_CHATTER_PERIOD, P_CHATTER_WIDTH, P_SCHED_HOT, P_SCHED_COLD) = range(18)
# probe_config_t word indices for set_cfg (see test_default_config)
CFG_LINK_TIMEOUT, CFG_TRIAL_CONFIRM = 7, 13
LEAD_COLD, LEAD_HOT, RX_LEAD, IRQ, ERASE_US = 900, 150, 300, 25, 8000
ENTRY = struct.Struct('<QQQIIIBBBBBBBB64s4x')  # 112 bytes, see Entry
HB_AIR, HELLO_AIR, TRIG_AIR, REQ_AIR, ACK_AIR = 3520, 4480, 3520, 4160, 3040
V1, V2, V3 = 0x01000001, 0x01000002, 0x01000003
# Bases that put the 32-bit wrap before, during boot heartbeats, the trigger burst, the
# release debounce and the sniff period.
BASES = (0, WRAP - 1_500_000, WRAP - 2_300_000, WRAP - 14_348_000, WRAP - 40 * S)


def i32(x):
    x &= 0xFFFFFFFF
    return x - WRAP if x >= 2**31 else x


class Act:
    """One action returned by probe_step and how it ended (see Entry in the harness)."""

    def __init__(self, raw):
        (self.t, self.ts, self.te, self.now32, self.wake, self.win, self.kind, self.ev, n, self.bits,
         self.mode, self.trig, self.rx_type, _, tx) = ENTRY.unpack(raw)
        self.tx = bytes(tx[:n])
        self.m = pl.decode(self.tx) if self.kind == TX_A else None
        self.type = self.m['type'] if self.m else None
        self.flags = self.m['flags'] if self.m else 0
        # Protocol 2: every probe frame says it accepts the ACK reply flags (LINK_F_RFLAGS).
        assert self.kind != TX_A or self.flags & pl.F_RFLAGS, self.tx.hex()
        self.led = bool(self.bits & B_LED)
        self.aborted = bool(self.bits & B_ABORTED)

    def __repr__(self):
        return 'Act(t=%d kind=%d type=%s ev=%d win=%d bits=%x)' % (self.t, self.kind, self.type, self.ev, self.win, self.bits)


class Sim:
    def __init__(self, base=0, closed=False):
        self.store = wasmtime.Store(ENGINE)
        self.e = wasmtime.Instance(self.store, MODULE, []).exports(self.store)
        self.mem = self.e['memory']
        self.base = base % WRAP
        self.call('reset', i32(self.base), int(closed))
        self.acts = []
        self.sseq = 0
        self.reboot_t = None

    def call(self, name, *args):
        return self.e[name](self.store, *args)

    def u(self, name, *args):
        return self.call(name, *args) & 0xFFFFFFFF

    def clock(self, t):
        return (self.base + t) % WRAP

    def param(self, i, v):
        self.call('set_param', i, i32(v))

    def cfg(self, i, v):
        """Changes a probe_config_t word; takes effect at the next boot()."""
        self.call('set_cfg', i, i32(v))

    def write_flash(self, addr, data):
        self.mem.write(self.store, bytes(data), self.u('flash_ptr') + addr)

    def flash(self, addr=0, n=pl.FLASH_SIZE):
        p = self.u('flash_ptr') + addr
        return bytes(self.mem.read(self.store, p, p + n))

    def install(self, slot, image):
        self.write_flash(pl.SLOT_BASE[slot], image)

    def edge(self, *ts):
        for t in ts:
            assert self.call('edge', t) == 1, t

    def chatter(self, t0, t1, period, width):
        """Pulses of `width` us (two edges) every `period` us from t0 to t1; returns the
        time of the last edge."""
        for i, v in ((P_CHATTER_WIDTH, width), (P_CHATTER_PERIOD, period), (P_CHATTER_T1, t1), (P_CHATTER_T0, t0)):
            self.param(i, v)
        return t0 + (t1 - 1 - t0) // period * period + width

    def scratch(self, data):
        self.mem.write(self.store, bytes(data), self.u('scratch_ptr'))

    def cycle(self, t0, t1, period, frame, rssi=-70):
        self.scratch(frame)
        self.call('cycle', t0, t1, period, len(frame), rssi)

    def now(self):
        return self.call('now') % 2**64

    def stat(self, i):
        return self.u('stat', i)

    def erases(self):
        n, p = self.u('erase_count'), self.u('erase_ptr')
        raw = self.mem.read(self.store, p, p + 16 * n)
        return [struct.unpack_from('<QI', raw, 16 * i) for i in range(n)]

    def sync(self):
        n, p = self.u('log_count'), self.u('log_ptr')
        if n > 1:
            raw = self.mem.read(self.store, p, p + (n - 1) * ENTRY.size)
            self.acts += [Act(raw[i * ENTRY.size:(i + 1) * ENTRY.size]) for i in range(n - 1)]
            self.call('log_clear')

    def pending(self):
        p = self.u('log_ptr') + (self.u('log_count') - 1) * ENTRY.size
        return Act(self.mem.read(self.store, p, p + ENTRY.size))

    def all(self):
        """Finished actions plus the pending one (not yet executed: t_end is unknown)."""
        return self.acts + [self.pending()]

    def boot(self, slot=0, reason=0):
        self.sync()
        self.call('init', slot, reason)

    def run(self, until, station=None):
        """Runs to `until`; station(sim, act) answers each reply window with None or
        (delay after the probe frame end, frame bytes[, rssi])."""
        while True:
            r = self.call('run', until)
            self.sync()
            if r == 2:
                self.reboot_t = self.now()
            if r != 1:
                assert r in (0, 2), r
                return r
            self.answer(station)

    def answer(self, station):
        a = self.pending()
        ans = station(self, a) if station else None
        if ans:
            self.scratch(ans[1])
            self.call('reply', ans[0], len(ans[1]), ans[2] if len(ans) > 2 else -60)
        else:
            self.call('reply', 0, 0, 0)

    def ff(self, until, station=None):
        """Like run(), but drops the action log (long simulations; s.acts is not extended)."""
        while True:
            r = self.call('run', until)
            if r == 1:
                self.answer(station)
                continue
            self.call('log_clear')
            if r == 2:
                self.reboot_t = self.now()
            if r != 3:
                return r

    def step(self, station=None):
        """Executes exactly one pending action (answering its reply window if any)."""
        r = self.call('step1')
        if r == 1:
            self.answer(station)
            r = self.call('step1')
        self.sync()
        if r == 2:
            self.reboot_t = self.now()
        return r

    def tx(self, *types, since=0):
        return [a for a in self.acts if a.kind == TX_A and not a.aborted and a.t >= since and (not types or a.type in types)]

    def check_clock(self):
        for a in self.acts:
            assert a.now32 == self.clock(a.t), a


def acker(delay=600, rssi=-47, target=ID, frame=None):
    """Station answering every reply window with an ACK (or a fixed frame)."""
    def station(sim, a):
        sim.sseq += 1
        return delay, frame or pl.ack(target, sim.sseq, -40, a.m['seq']), rssi
    return station


def confirmed_image(slot=0, version=V1, seq=1, size=4000):
    return pl.set_state(pl.make_image(slot, version, pl.body(size, slot + 1)), seq=seq, confirmed=True)


def new_sim(base=0, closed=False, image=None, slot=0):
    s = Sim(base, closed)
    s.install(slot, image or confirmed_image(slot))
    return s


# ---- Boot, heartbeats, first-link timeout, sniff ---------------------------------------
def test_boot_first_link(base):
    s = new_sim(base)
    s.boot(0, reason=3)
    s.run(130 * S)
    s.check_clock()
    hello = s.acts[0]
    assert hello.type == pl.HELLO and hello.t == 0 and hello.ts == LEAD_COLD and hello.win == 3000
    assert hello.bits & B_IRQ and hello.bits & B_ABORT and not hello.led
    m = hello.m
    assert m['id'] == ID and m['flags'] == pl.F_RFLAGS | pl.F_ACKWIN and m['trig'] == 0 and m['battery'] == 3000
    assert m['fw'] == V1 and m['reset'] == 3 and m['rssi'] == pl.RSSI_NONE and m['proto'] == 3
    # No station frame yet: every heartbeat slot repeats the HELLO with a reply window.
    hellos = s.tx(pl.HELLO)
    assert [a.t for a in hellos] == [k * 100 * MS for k in range(30)]  # first-link timeout at 3 s
    assert not s.tx(pl.HEARTBEAT)
    for k, a in enumerate(hellos):
        assert a.ts == a.t + LEAD_COLD and a.win == 3000 and a.flags == pl.F_RFLAGS | pl.F_ACKWIN
        assert a.m['rssi'] == pl.RSSI_NONE and a.m['fw'] == V1 and a.m['reset'] == 3
        assert a.led == (k % 10 == 1)  # 1 Hz; the first HELLO does not flash
        assert a.bits & B_ABORT and a.bits & B_IRQ
    seqs = [a.m['seq'] for a in s.tx()]
    assert seqs == [(seqs[0] + i) % 256 for i in range(len(seqs))]
    sleeps = [a for a in s.acts if a.kind == SLEEP_A and a.t < 3 * S]
    assert all(a.bits & B_IRQ and not a.bits & B_LONG for a in sleeps)
    sniff = [a for a in s.acts if a.t >= 3 * S]
    assert sniff[0].kind == SLEEP_A and sniff[0].t == 3 * S and sniff[0].bits == B_LONG and sniff[0].mode == M_SNIFF
    assert sniff[0].wake == s.clock(63 * S)
    rxs = [a for a in sniff if a.kind == RX_A]
    assert [a.t for a in rxs] == [63 * S, 123 * S] and all(a.win == 12000 and a.bits == 0 for a in rxs)
    assert all(a.ts == a.t + RX_LEAD and a.ev == EV_RX_TIMEOUT and a.te == a.ts + 12000 for a in rxs)
    assert all(a.kind != TX_A for a in sniff) and s.stat(0) == 1  # battery read once (boot)
    assert s.u('mode') == M_SNIFF and not s.u('linked')


def test_sniff_and_wake(base):
    s = new_sim(base)
    s.boot()
    s.run(4 * S)
    s.edge(10 * S, 10 * S + 500 * MS)  # contact is disarmed in sniff: ignored
    period = 2880 + 3500  # station WAKE cycle: frame + RX gap
    bad_crc = bytearray(pl.wake(ID)); bad_crc[-1] ^= 1
    short_body = pl.frame(pl.WAKE, ID, 0, [])
    trunc = pl.wake(ID)[:-2]
    too_long = bytes([61]) + pl.wake(ID)[1:]
    ignored = [pl.wake(OTHER), bytes(bad_crc), short_body, trunc, too_long, pl.frame(0x90, ID, 0, [0]),
               pl.frame(pl.HEARTBEAT, ID, 0, [0, 0, 0, 0, 0]), pl.ack(ID), pl.sleep(ID)]
    t = 63 * S
    for f in ignored:
        s.cycle(t - 2 * S + 777, t + S, period, f)
        s.run(t + 30 * MS)
        rx = [a for a in s.acts if a.kind == RX_A][-1]
        assert rx.t == t and rx.ev == EV_RX_FRAME and rx.bits & B_GOT, f.hex()
        nxt = s.all()[-1]
        assert nxt.kind == SLEEP_A and nxt.t == rx.te and nxt.wake == s.clock(t + 60 * S) and nxt.bits == B_LONG
        t += 60 * S
    assert s.tx()[-1].t < 4 * S and s.u('trig') == 0 and all(not a.bits & B_IRQ for a in s.acts if a.t >= 3 * S)
    # A WAKE with a longer body (fields appended by a newer station) still wakes the probe.
    long_wake = pl.frame(pl.WAKE, ID, 0, [0, 0x5A])
    for target, rssi, f in ((ID, -71, pl.wake(ID)), (pl.BROADCAST, -82, pl.wake(pl.BROADCAST)), (ID, -64, long_wake)):
        phase = 1234 if target == ID else 4321
        s.cycle(t - 3 * S + phase, t + S, period, f, rssi)
        s.run(t + 200 * MS)
        rx = [a for a in s.acts if a.kind == RX_A][-1]
        hello = s.tx(pl.HELLO, since=t)[0]
        assert rx.ev == EV_RX_FRAME and hello.t == rx.te and hello.ts == rx.te + LEAD_HOT
        assert hello.ts + 1280 - rx.te <= 3500  # HELLO sync inside the station's RX gap
        assert hello.m['rssi'] == rssi and hello.flags == pl.F_RFLAGS | pl.F_ACKWIN and hello.win == 3000
        again = s.tx(pl.HELLO, since=t)[1]  # not linked yet: the next slot repeats HELLO
        assert again.t == hello.t + 100 * MS and again.m['rssi'] == rssi and again.win == 3000
        assert not s.tx(pl.HEARTBEAT, since=t)
        s.run(t + 4 * S)  # no station: first-link timeout again
        back = [a for a in s.all() if a.t > t and a.mode == M_SNIFF][0]
        assert back.t == hello.t + 3 * S and back.bits == B_LONG
        assert s.stat(0) == (2 if rssi == -71 else 3 if rssi == -82 else 4)  # battery read at every wake
        t = back.t + 60 * S
    s.check_clock()
    # A contact that closed during sniff is an edge at the moment the input is armed again:
    # the HELLO after the WAKE is aborted before it starts, TRIGGERED goes first (never a
    # HELLO without CONTACT) and HELLO takes the first CONTACT heartbeat slot, as at boot.
    # When the contact closed is unknown: age_us is saturated (0xFFFF), so the station
    # cannot take it for a timely trip.
    s = new_sim(base)
    s.boot()
    s.run(4 * S)
    t = 63 * S
    s.edge(t - 5 * S)
    s.cycle(t - 2 * S, t + S, period, pl.wake(ID))
    s.run(t + 200 * MS)
    rx = [a for a in s.acts if a.kind == RX_A][-1]
    armed = s.acts[s.acts.index(rx) + 1]
    assert rx.ev == EV_RX_FRAME and armed.type == pl.HELLO and armed.t == rx.te and armed.bits & B_IRQ
    assert armed.aborted and armed.ev == EV_CONTACT and armed.te == rx.te
    trig = s.tx(pl.TRIGGERED, since=t)
    assert trig[0].t == rx.te and trig[0].m['trig'] == 1 and trig[0].m['burst'] == 0
    assert len(trig) == 5 and all(a.m['age'] == 0xFFFF for a in trig)  # no real edge time
    assert trig[0].flags & pl.F_CONTACT and s.u('trig') == 1 and not s.tx(pl.HELLO, since=t)[0].t < trig[-1].te
    s.run(t + 14 * S)
    hello = s.tx(pl.HELLO, since=t)
    assert 0 <= hello[0].t - (rx.te + 100 * MS) < TRIG_AIR + LEAD_COLD and len(hello) == 30
    assert all(a.flags == pl.F_RFLAGS | pl.F_CONTACT | pl.F_ACKWIN and a.m['rssi'] == -70 for a in hello)
    back = [a for a in s.all() if a.t > t and a.mode == M_SNIFF][0]
    assert back.t == rx.te + 3100 * MS  # edge + 100 ms + first-link timeout


# ---- Link, reply windows, malformed frames, SLEEP ---------------------------------------
def test_link_and_timeout(base):
    s = new_sim(base)
    s.boot()
    s.run(40 * S, acker(rssi=-47))
    hbs = s.tx(pl.HEARTBEAT)
    assert s.u('linked') and s.u('mode') == M_ACTIVE
    assert all(a.flags & pl.F_LINKED and a.m['rssi'] == -47 for a in hbs)
    assert [a.t for a in hbs] == [k * 100 * MS for k in range(1, len(hbs) + 1)]
    assert [a.win for a in hbs[:10]] == [0, 0, 0, 0, 3000] * 2  # linked: every 5th heartbeat
    assert all(a.flags & pl.F_ACKWIN == (pl.F_ACKWIN if a.win else 0) for a in hbs)
    assert [a.led for a in hbs[:20]] == [k % 10 == 1 for k in range(1, 21)]
    wins = [a for a in s.acts if a.kind == TX_A and a.win]
    assert all(a.bits & B_GOT and a.ev == EV_RX_FRAME for a in wins)
    last_ack = wins[-1].te
    s.run(80 * S)
    to_sniff = [a for a in s.all() if a.mode == M_SNIFF][0]
    expect = -(-(last_ack + 30 * S) // (100 * MS)) * 100 * MS  # first heartbeat slot after 30 s
    assert to_sniff.t == expect and s.tx()[-1].t == expect - 100 * MS
    s.check_clock()


def test_reply_window_edge():
    for delay, linked in ((1720, True), (1721, False)):  # sync must end inside the 3 ms window
        s = new_sim()
        s.boot()
        s.run(5 * S, acker(delay=delay))
        assert (s.u('mode') == M_SNIFF) != linked, delay
        wins = [a for a in s.acts if a.kind == TX_A and a.win]
        assert all(a.ev == (EV_RX_FRAME if linked else EV_RX_TIMEOUT) for a in wins), delay


def test_malformed_replies():
    good = pl.ack(ID)
    bad_crc = bytearray(good); bad_crc[-2] ^= 0x10
    frames = [pl.ack(OTHER), bytes(bad_crc), good[:-1], bytes([5]) + good[1:6], bytes([61]) + good[1:],
              pl.frame(pl.ACK, ID, 0, [0]), pl.frame(0x7F, ID, 0, [0] * 5), pl.frame(0x99, ID, 0, [1]),
              pl.frame(pl.HEARTBEAT, ID, 0, [0] * 5), pl.wake(pl.BROADCAST), pl.sleep(OTHER),
              pl.offer(OTHER, 1, V2, 9000, 0),
              pl.wake(ID)]  # sent blind, not a reply: does not link (see test_wake_in_reply_window)
    for f in frames:
        s = new_sim()
        s.boot()
        s.run(5 * S, acker(frame=f))
        assert all(a.ev == EV_RX_FRAME for a in s.acts if a.kind == TX_A and a.win), f.hex()
        assert not any(a.flags & pl.F_LINKED for a in s.tx()), f.hex()
        assert [a for a in s.all() if a.mode == M_SNIFF][0].t == 3 * S, f.hex()
        assert not s.tx(pl.OTA_RESULT, pl.OTA_REQ)


def test_wake_in_reply_window():
    """The station repeats WAKE blind while it hears nothing, so a WAKE can land in a reply
    window. Only replies (ACK, SLEEP, OTA_*) prove that the station hears the probe: a WAKE
    must neither keep a one-way link alive nor confirm a trial image (a TX-broken image
    would otherwise never be rolled back)."""
    def waker(sim, a):
        return 600, pl.wake(ID), -50
    # Linked by ACKs, then only WAKEs: the link times out as if nothing were heard.
    s = linked_sim()
    last_ack = [a for a in s.acts if a.kind == TX_A and a.win][-1].te
    s.run(40 * S, waker)
    wins = [a for a in s.acts if a.kind == TX_A and a.win and a.t > last_ack]
    assert wins and all(a.ev == EV_RX_FRAME and a.rx_type == pl.WAKE for a in wins)
    to_sniff = [a for a in s.all() if a.mode == M_SNIFF][0]
    assert to_sniff.t == -(-(last_ack + 30 * S) // (100 * MS)) * 100 * MS and not s.u('linked')
    # A trial image that hears only WAKEs is not confirmed and resets at 120 s.
    s = new_sim(image=trial_image())
    s.boot()
    assert s.run(200 * S, waker) == 2 and s.reboot_t == 120 * S
    assert [a.rx_type for a in s.acts if a.kind == TX_A and a.win] == [pl.WAKE] * 30
    assert s.u('trial') and s.stat(2) == 0 and all(a.flags & pl.F_TRIAL and not a.flags & pl.F_LINKED for a in s.tx())
    assert s.flash(pl.SLOT_BASE[0] + pl.OFF_CONFIRMED, 4) == b'\xff' * 4
    assert s.u('boot') == 2 | 0 << 8 | 0xFF << 16  # still unconfirmed: the next boot is another trial
    # During OTA a WAKE answering a request is a miss: the same offset is asked again.
    img = new_image()
    st = OtaStation(img, after=lambda sim, a, n: pl.wake(ID) if n == 5 else None)
    s = run_ota(st, until=2 * S)
    assert st.reqs[4] == st.reqs[5] == 4 * 48 and s.u('mode') == M_OTA


def test_sleep_command(base):
    s = new_sim(base)
    s.boot()
    s.run(2 * S, acker())

    def sleeper(sim, a):
        return 500, pl.sleep(ID, 9, 0), -50
    s.run(4 * S, sleeper)
    win = [a for a in s.acts if a.kind == TX_A and a.win and a.t >= 2 * S][0]
    after = s.all()[s.acts.index(win) + 1]
    assert win.rx_type == pl.SLEEP and after.kind == SLEEP_A and after.t == win.te and after.bits == B_LONG
    assert after.wake == s.clock(win.te + 60 * S) and after.mode == M_SNIFF and not s.u('linked')
    assert not s.tx(since=win.te)


# ---- Contact: trigger, burst, heartbeats with CONTACT, release -------------------------
def linked_sim(base=0, until=2050 * MS, **kw):
    s = new_sim(base, **kw)
    s.boot()
    s.run(until, acker())
    assert s.u('linked')
    return s


def run_to_sleep(s, station=None):
    """Steps until the pending action is a SLEEP (s.now() is then its start)."""
    station = station or acker()
    while s.pending().kind != SLEEP_A:
        s.step(station)


def test_trigger_cycle(base):
    s = linked_sim(base)
    T = 2050 * MS + 37  # between heartbeats: the probe is asleep
    s.edge(T)
    s.run(T + 12 * S, acker())
    trig = s.tx(pl.TRIGGERED)
    first = trig[0]
    assert first.t == T + IRQ and first.ts == T + IRQ + LEAD_COLD
    assert first.m['age'] == first.ts - T == 925 and first.m['burst'] == 0 and first.m['trig'] == 1
    assert first.ts + TRIG_AIR - T < 5 * MS  # contact -> end of frame at the station
    assert first.led and first.flags == pl.F_RFLAGS | pl.F_CONTACT | pl.F_LINKED
    assert all(a.win == 0 and not a.bits & B_ABORT and a.bits & B_IRQ for a in trig)
    # LINK_TRIGGER_BURST_FRAMES back to back (radio stays on), within 20 ms of the edge, and
    # no TRIGGERED after them (the coin cell cannot carry more).
    assert len(trig) == 5 and [a.m['burst'] for a in trig] == list(range(5)) and trig[-1].te - T < 20 * MS
    for prev, a in zip(trig, trig[1:]):
        assert a.t == prev.te and a.ts == a.t + LEAD_HOT
    # age_us is exact once the start-up delay is measured; frame 1 is the first TX with the
    # radio already on, so it still uses the default guess (200 us vs 150 us simulated).
    assert trig[1].m['age'] == trig[1].ts - T + 50
    assert all(a.m['age'] == a.ts - T for a in trig[:1] + trig[2:])
    hbs = s.tx(pl.HEARTBEAT, since=T)
    # Then heartbeats with CONTACT on a 100 ms grid from the edge (the probe sleeps between).
    assert [a.t for a in hbs] == [T + k * 100 * MS for k in range(1, len(hbs) + 1)] and len(hbs) == 119
    assert all(a.flags & pl.F_CONTACT and a.m['trig'] == 1 for a in hbs)
    assert not [a for a in s.acts if trig[-1].te < a.t < T + 100 * MS and a.kind != SLEEP_A]
    assert [bool(a.win) for a in hbs] == [(k + 1) % 5 == 0 for k in range(len(hbs))]
    lit = [a for a in s.acts if a.led]
    assert all(a.kind == TX_A and a.type in (pl.TRIGGERED, pl.HEARTBEAT) for a in lit)
    for sec in range(12):  # about 5 Hz while closed
        n = len([a for a in lit if T + sec * S <= a.t < T + (sec + 1) * S])
        assert 4 <= n <= 6, (sec, n)
    lit_hb = [a.t for a in lit if a.type == pl.HEARTBEAT and a.t >= T]  # every 2nd CONTACT heartbeat
    assert len(lit_hb) >= 59 and all(b - a == 200 * MS for a, b in zip(lit_hb, lit_hb[1:]))
    assert s.u('mode') == M_TRIGGERED and s.u('trig') == 1
    # Release: 2 ms debounce, RELEASED x3, heartbeats 100 ms later.
    R = T + 12_345_678
    s.edge(R)
    s.run(R + 3 * S, acker())
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == R + 2000 and [a.m['repeat'] for a in rel] == [0, 1, 2]
    assert rel[1].t == rel[0].te and rel[2].t == rel[1].te and all(a.bits & B_ABORT for a in rel)
    assert all(a.m['closed_ms'] == (R - T) // 1000 and not a.flags & pl.F_CONTACT and a.m['trig'] == 1 for a in rel)
    assert all(a.m['age'] == 0xFFFF for a in rel)  # 12 s after the edge: saturated
    debounce = [a for a in s.acts if R <= a.t < R + 2000]
    assert debounce[0].kind == SLEEP_A and debounce[0].wake == s.clock(R + 2000) and debounce[0].mode == M_RELEASING
    hbs = s.tx(pl.HEARTBEAT, since=R)
    assert [a.t for a in hbs] == [rel[2].t + 100 * MS * (k + 1) for k in range(len(hbs))]
    assert [bool(a.win) for a in hbs[:10]] == [k % 5 == 4 for k in range(10)]
    assert [a.led for a in hbs[:21]] == [k % 10 == 0 for k in range(21)]
    assert all(not a.flags & pl.F_CONTACT for a in hbs) and s.u('mode') == M_ACTIVE
    s.check_clock()


def test_bounces(base):
    s = linked_sim(base)
    T = 2050 * MS
    s.edge(T, T + 300, T + 700)  # bounce while the first TRIGGERED is on air: same closure
    s.run(T + 1500 * MS, acker())
    assert s.u('trig') == 1 and not s.tx(pl.RELEASED) and s.tx(pl.TRIGGERED)[0].t == T + IRQ
    assert not any(a.aborted for a in s.acts if a.t >= T)
    run_to_sleep(s)  # between two CONTACT heartbeats
    last = s.tx(pl.HEARTBEAT)[-1]
    B = s.now() + 1000
    s.edge(B, B + 1500)  # open shorter than the 2 ms debounce: still the same closure
    s.run(B + 100 * MS, acker())
    assert s.u('trig') == 1 and not s.tx(pl.RELEASED) and s.u('mode') == M_TRIGGERED
    wait = [a for a in s.acts if a.t >= B][0]
    assert wait.kind == SLEEP_A and wait.t == B + IRQ and wait.wake == s.clock(B + 2000) and wait.mode == M_RELEASING
    assert s.tx(pl.HEARTBEAT, since=B)[0].t == last.t + 100 * MS and len(s.tx(pl.TRIGGERED)) == 5  # grid unchanged
    run_to_sleep(s)
    C = s.now() + 1000
    s.edge(C, C + 500, C + 900)  # chatter on release: debounce restarts at the last edge
    s.run(C + 50 * MS, acker())
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == C + 900 + 2000 and s.u('trig') == 1
    s.check_clock()


def test_glitch_and_aborts():
    s = linked_sim()
    G = 2050 * MS
    s.edge(G, G + 10)  # closure shorter than the interrupt latency: one TRIGGERED, then release
    s.run(G + 200 * MS, acker())
    trig, rel = s.tx(pl.TRIGGERED), s.tx(pl.RELEASED)
    assert len(trig) == 1 and trig[0].t == G + IRQ and trig[0].m['age'] == IRQ + LEAD_COLD  # from the closing edge
    assert len(rel) == 3 and rel[0].t == trig[0].te and s.u('trig') == 1 and rel[0].m['closed_ms'] == 0
    # RELEASED carries the closure's age too (protocol 3): a station that lost the only TRIGGERED
    # times the closure by it (the first one still uses the default hot start-up guess).
    assert all(0 <= a.m['age'] - (a.ts - G) <= 50 for a in rel) and rel[2].m['age'] == rel[2].ts - G
    # A new closure during RELEASED aborts it and goes straight to TRIGGERED.
    s.edge(G + 300 * MS, G + 305 * MS)
    while s.pending().type != pl.RELEASED:
        s.step(acker())
    first = s.pending()
    lead = LEAD_COLD if s.acts[-1].kind == SLEEP_A else LEAD_HOT
    k = first.t + lead + TRIG_AIR + LEAD_HOT + 1000  # inside the second RELEASED
    s.edge(k)
    s.run(k + 50 * MS, acker())
    aborted = [a for a in s.acts if a.aborted]
    assert aborted[-1].type == pl.RELEASED and aborted[-1].te == k + IRQ
    t2 = s.tx(pl.TRIGGERED, since=k)[0]
    assert t2.t == k + IRQ and t2.ts == t2.t + LEAD_HOT and t2.m['trig'] == 3 and s.u('trig') == 3
    # Closures aborting a heartbeat TX and an ACKWIN reply window.
    for where in ('tx', 'rx'):
        s = linked_sim(until=2400 * MS)
        s.run(2500 * MS - 1, acker())  # the heartbeat at 2.5 s has ACKWIN
        hb_t = 2500 * MS
        k = hb_t + LEAD_COLD + (1000 if where == 'tx' else HB_AIR + 1500)
        s.edge(k)
        s.run(hb_t + 30 * MS, acker())
        hb = [a for a in s.acts if a.t == hb_t][0]
        assert hb.aborted and hb.ev == EV_CONTACT and hb.te == k + IRQ, where
        tr = s.tx(pl.TRIGGERED)[0]
        assert tr.t == k + IRQ and tr.ts == tr.t + LEAD_HOT
        assert abs(tr.m['age'] - (tr.ts - k)) <= 50  # hot start-up not measured yet: default guess
        assert all(a.m['age'] == a.ts - k for a in s.tx(pl.TRIGGERED)[1:5])  # learned after one frame


SCHED_HOT, SCHED_COLD = 600, 2300  # the CC1310 platform's TX_SCHED_HOT_US / TX_SCHED_COLD_US


def sched_sim(base=0, hot=SCHED_HOT, cold=SCHED_COLD, link=True, **kw):
    """A platform that schedules TX starts (probe_platform_t.tx_sched_us)."""
    s = new_sim(base, **kw)
    s.param(P_SCHED_HOT, hot)
    s.param(P_SCHED_COLD, cold)
    s.boot()
    if link:
        s.run(2050 * MS, acker())
        assert s.u('linked')
    return s


def test_scheduled_tx(base):
    """probe_platform_t.tx_sched_us: the first TRIGGERED of a closure starts exactly at the
    core step + the lead (from sleep: cold; after an aborted heartbeat or reply window: hot)
    and carries the exact age_us; the rest of the burst and RELEASED start at once with the
    learned lead, which a scheduled TX does not change; a closure without an edge time is not
    scheduled; a schedule the platform misses leaves age_us short (the platform logs it)."""
    s = sched_sim(base)
    T = 2050 * MS + 37  # asleep between heartbeats
    s.edge(T, T + 40 * MS)  # 40 ms closure: RELEASED still carries an unsaturated age
    s.run(T + 300 * MS, acker())
    trig = s.tx(pl.TRIGGERED)
    first = trig[0]
    assert first.bits & B_SCHED and first.t == T + IRQ and first.ts == first.t + SCHED_COLD
    assert first.m['age'] == first.ts - T == IRQ + SCHED_COLD and first.m['burst'] == 0
    assert len(trig) == 5 and not any(a.bits & B_SCHED for a in trig[1:])
    for prev, a in zip(trig, trig[1:]):
        assert a.t == prev.te and a.ts == a.t + LEAD_HOT
    # Frame 1 is the first hot TX (default guess, 50 us off), then the learned lead is exact.
    assert trig[1].m['age'] == trig[1].ts - T + 50 and all(a.m['age'] == a.ts - T for a in trig[2:])
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and not any(a.bits & B_SCHED for a in rel)
    # The first RELEASED starts from sleep (debounce): the cold lead learned from the heartbeats
    # (900 us simulated), not the scheduled 2.3 ms of the first TRIGGERED.
    cold = [a for a in rel if s.acts[s.acts.index(a) - 1].kind == SLEEP_A]
    assert cold and all(a.ts == a.t + LEAD_COLD and a.m['age'] == a.ts - T for a in cold)
    s.check_clock()
    # A closure that aborts a heartbeat TX (radio on): scheduled with the hot lead.
    s = sched_sim(base)
    s.run(2500 * MS - 1, acker())
    hb_t = 2500 * MS  # this heartbeat has ACKWIN
    k = hb_t + LEAD_COLD + 1000
    s.edge(k)
    s.run(hb_t + 30 * MS, acker())
    hb = [a for a in s.acts if a.t == hb_t][0]
    assert hb.aborted and hb.te == k + IRQ
    tr = s.tx(pl.TRIGGERED)[0]
    assert tr.bits & B_SCHED and tr.t == k + IRQ and tr.ts == tr.t + SCHED_HOT and tr.m['age'] == tr.ts - k
    # A contact closed at boot has no edge time (age_us 0xFFFF): sent at once, not scheduled.
    s = sched_sim(base, closed=True, link=False)
    s.run(200 * MS, acker())
    tr = s.tx(pl.TRIGGERED)
    assert tr and tr[0].m['age'] == 0xFFFF and not any(a.bits & B_SCHED for a in tr)
    # A lead shorter than the platform's start-up: the TX starts late and age_us is short by
    # that much (the CC1310 platform logs "tx late"; its leads cover the measured start-up).
    s = sched_sim(base, cold=100)
    s.edge(T)
    s.run(T + 100 * MS, acker())
    tr = s.tx(pl.TRIGGERED)[0]
    assert tr.bits & B_SCHED and tr.ts == tr.t + LEAD_COLD and tr.m['age'] == tr.t + 100 - T


def test_first_and_last_edge():
    """One event can carry several edges (interrupt latency, actions that are not aborted).
    A new closure is timed from the first edge, the release debounce from the last."""
    s = linked_sim()
    s.param(P_IRQ_LAT, 500)
    T = 2050 * MS + 37  # asleep between heartbeats
    s.edge(T, T + 200, T + 300)  # closes, bounces open and closed again within the latency
    s.run(T + 3 * S, acker())
    tr = s.tx(pl.TRIGGERED)
    assert tr[0].t == T + 500 and tr[0].ts == tr[0].t + LEAD_COLD and tr[0].m['age'] == tr[0].ts - T
    assert len(tr) == 5 and all(a.m["age"] == a.ts - T for a in tr[2:]) and s.u('trig') == 1 and not s.tx(pl.RELEASED)
    run_to_sleep(s)
    R = s.now() + 1000
    s.edge(R, R + 100, R + 250)  # opens, bounces closed and open again within the latency
    s.run(R + 50 * MS, acker())
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == R + 250 + 2000 and s.u('trig') == 1
    assert all(a.m['closed_ms'] == (R + 250 - T) // 1000 for a in rel)
    # A first-edge time after the last edge cannot be right: the core uses the last one.
    s = linked_sim()
    s.param(P_FIRST_SKEW, 5000)
    s.edge(T)
    s.run(T + 100 * MS, acker())
    tr = s.tx(pl.TRIGGERED)[0]
    assert tr.t == T + IRQ and tr.m['age'] == tr.ts - T


def test_release_chatter():
    """Continuous chatter on the input after a closure (e.g. noise on an open contact) must
    not silence the probe or hold off the link timeout: 20 ms after the contact first opened
    without a debounced release, the closed-contact schedule goes on (the rest of the TRIGGERED
    burst, CONTACT heartbeats that the chatter does not abort, reply windows, link timeout),
    and the release follows once the input is quiet for 2 ms. A single sub-latency glitch is
    still a closure (test_glitch_and_aborts)."""
    G = 2050 * MS + 37
    P = 1900  # pulse period: never 2 ms quiet
    for width in (10, 1000):  # every sample reads open / samples alternate
        s = linked_sim()
        END = G + 12 * S
        last_edge = s.chatter(G, END, P, width)
        s.run(END + 50 * MS, acker())
        assert s.u('trig') == 1 and s.u('linked'), width
        tr = s.tx(pl.TRIGGERED)
        assert tr[0].t == G + IRQ, width
        if width == 10:  # no closed sample: plain debounce for 20 ms after the opening edge
            assert 20 * MS <= tr[1].t - G < 20 * MS + P and s.tx(since=G + IRQ + 1)[0].t == tr[1].t
        assert len(tr) == 5 and all(b.t == a.te for a, b in zip(tr[1:], tr[2:])), width  # the rest back to back
        hbs = s.tx(pl.HEARTBEAT, since=G)
        assert len(hbs) == 120, (width, len(hbs))
        assert all(0 <= a.t - (G + (k + 1) * 100 * MS) <= IRQ for k, a in enumerate(hbs)), width
        assert all(a.flags & pl.F_CONTACT and a.flags & pl.F_LINKED and not a.bits & B_ABORT for a in hbs), width
        wins = [a for a in hbs if a.win]
        assert len(wins) >= 4 and all(a.ev == EV_RX_FRAME and a.bits & B_GOT for a in wins), width
        assert not any(a.aborted for a in s.acts if a.t >= G), width
        # The heartbeat due at G + 12 s is on air when the 2 ms of quiet end: RELEASED follows it.
        rel = s.tx(pl.RELEASED)
        assert len(rel) == 3 and rel[0].t == hbs[-1].te and hbs[-1].t < last_edge + 2000 < hbs[-1].te, width
        assert s.u('mode') == M_ACTIVE, width
        s.check_clock()
    # The station stops answering at the closure: the link times out during the chatter.
    s = new_sim()
    s.cfg(CFG_LINK_TIMEOUT, 5 * S)
    s.boot()
    s.run(2050 * MS, acker())
    last_ack = [a for a in s.acts if a.kind == TX_A and a.win][-1].te
    s.chatter(G, G + 14 * S, P, 10)
    s.run(G + 14 * S)
    to_sniff = [a for a in s.all() if a.mode == M_SNIFF][0]
    # The reply windows go on from edge + 500 ms, so the closure moves the deadline no further
    # than edge + 100 ms + the first-link time (3.1 s): the 5 s link timeout from the last ACK.
    slot = G + -(-(last_ack + 5 * S - G) // (100 * MS)) * 100 * MS
    assert 0 <= to_sniff.t - slot <= IRQ and not s.u('linked') and s.u('trig') == 1, (to_sniff.t, slot)
    n = (slot - G) // (100 * MS) - 1
    assert len(s.tx(pl.HEARTBEAT, since=G)) == n and not any(a.bits & B_IRQ for a in s.all() if a.t >= to_sniff.t)
    # Chatter that outlasts the 2^31 us reach of a clock difference (35.8 min), the station
    # answering: CONTACT heartbeats still go out at the end.
    s = linked_sim()
    END = G + 37 * 60 * S
    s.chatter(G, END, P, 10)
    assert s.ff(END - 5 * S, acker()) == 0 and s.u('linked') and s.u('trig') == 1
    s.run(END - 4 * S, acker())
    hbs = s.tx(pl.HEARTBEAT, since=END - 5 * S)
    assert len(hbs) >= 9 and all(a.flags & pl.F_CONTACT and not a.bits & B_ABORT for a in hbs)
    assert all(a.ev == EV_RX_FRAME for a in hbs if a.win) and s.u('mode') == M_RELEASING


def test_long_closure():
    """A closure longer than the 2^31 us reach of a clock difference (35.8 min)."""
    s = linked_sim(WRAP - 20 * 60 * S)
    T = 2050 * MS
    s.edge(T)
    s.run(T + 11 * S, acker())
    s.acts = []
    for chunk in range(8):  # 40 minutes in 5-minute chunks, wrap after 20 minutes
        end = T + 11 * S + (chunk + 1) * 300 * S
        s.run(end, acker())
        assert not s.tx(pl.TRIGGERED) and s.u('mode') == M_TRIGGERED, chunk
        hbs = s.tx(pl.HEARTBEAT)
        assert all(b.t - a.t == 100 * MS and b.flags & pl.F_CONTACT for a, b in zip(hbs, hbs[1:])), chunk
        assert len(hbs) >= 2999 and s.u('linked')
        s.check_clock()
        s.acts = []
    run_to_sleep(s)
    R = s.now() + 1000
    s.edge(R)
    s.run(R + 200 * MS, acker())
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == R + 2000 and all(a.m['closed_ms'] == 65535 for a in rel)
    assert all(a.m['age'] == 0xFFFF for a in rel)  # saturated, not wrapped, after 40 minutes
    assert s.u('trig') == 1 and s.u('mode') == M_ACTIVE


def test_boot_closed():
    """Contact already closed at reset: TRIGGERED at once, with age_us saturated (when it
    closed is unknown: a reset during a touch must not look like a timely trip); HELLO takes
    the first CONTACT heartbeat slot at 100 ms and the station gets the first-link time after
    that."""
    s = new_sim(closed=True)
    s.boot()
    s.run(14 * S)
    tr = s.tx(pl.TRIGGERED)
    assert tr[0].t == 0 and tr[0].m['trig'] == 1 and len(tr) == 5 and all(a.m['age'] == 0xFFFF for a in tr)
    hello = s.tx(pl.HELLO)  # repeated in every heartbeat slot: no station frame yet
    assert len(hello) == 30 and not s.tx(pl.HEARTBEAT)
    assert all(a.flags == pl.F_RFLAGS | pl.F_CONTACT | pl.F_ACKWIN for a in hello)
    assert [a.t for a in hello] == [k * 100 * MS for k in range(1, 31)]
    back = [a for a in s.all() if a.mode == M_SNIFF][0]
    assert back.t == 3100 * MS  # edge + 100 ms + first-link timeout
    # Released 30 ms after boot: the RELEASED repeats carry 0xFFFF too (still no closure time).
    s = new_sim(closed=True)
    s.edge(30 * MS)
    s.boot()
    s.run(1 * S)
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and all(a.m['age'] == 0xFFFF for a in rel), [a.m['age'] for a in rel]
    # A closure after boot has a real edge again: timed as usual.
    s = linked_sim()
    T = 2050 * MS + 37
    s.edge(T)
    s.run(T + 100 * MS, acker())
    assert s.tx(pl.TRIGGERED)[0].m['age'] == s.tx(pl.TRIGGERED)[0].ts - T


def test_age_saturation():
    """age_us saturates at 0xFFFF and never wraps: with a slow repeat phase configured
    (trigger_slow_us, off by default) the TRIGGERED of a long closure pass 65.535 ms."""
    s = new_sim()
    s.cfg(10, 300 * MS)  # trigger_slow_us
    s.boot()
    s.run(2050 * MS, acker())
    T = 2050 * MS + 37
    s.edge(T)
    s.run(T + 500 * MS, acker())
    tr = s.tx(pl.TRIGGERED)
    assert len(tr) > 15 and any(a.ts - T > 65535 for a in tr)
    for a in tr[2:]:
        assert a.m['age'] == min(a.ts - T, 0xFFFF), (a.ts - T, a.m['age'])
    hbs = s.tx(pl.HEARTBEAT, since=T)
    assert hbs and hbs[0].t >= T + 300 * MS  # CONTACT heartbeats after the slow phase


def test_trig_count_wrap():
    s = linked_sim(until=1 * S)
    t = s.now() + 10 * MS
    for i in range(256):
        s.edge(t, t + 5 * MS)
        s.run(t + 150 * MS, acker())
        t += 200 * MS
    trig = [a.m['trig'] for a in s.tx(pl.TRIGGERED)]
    firsts = [a.m['trig'] for a in s.tx(pl.TRIGGERED) if a.m['burst'] == 0]
    assert firsts == [(i + 1) % 256 for i in range(256)] and s.u('trig') == 0
    assert len(s.tx(pl.RELEASED)) == 3 * 256 and set(trig) == set(range(256))


# ---- Battery, trial ------------------------------------------------------------------------
def test_battery():
    s = new_sim()
    s.boot()
    s.run(30 * S, acker())
    assert s.stat(0) == 1
    s.call('set_param', P_BATTERY, 2399)
    s.run(90 * S, acker())
    hb = s.tx(pl.HEARTBEAT)
    assert s.stat(0) == 2
    assert all(not a.flags & pl.F_LOWBAT and a.m['battery'] == 3000 for a in hb if a.t < 60 * S)
    assert all(a.flags & pl.F_LOWBAT and a.m['battery'] == 2399 for a in hb if a.t >= 60 * S)
    s.call('set_param', P_BATTERY, 2400)
    s.run(125 * S, acker())
    hb = s.tx(pl.HEARTBEAT, since=90 * S)
    assert s.stat(0) == 3 and all(bool(a.flags & pl.F_LOWBAT) == (a.t < 120 * S) for a in hb)


def trial_image(slot=0, version=V2, seq=2):
    return pl.set_state(pl.make_image(slot, version, pl.body(3000, 9)), seq=seq, pending=True, trials=1)


def test_trial(base):
    s = new_sim(base, image=trial_image())
    s.boot()
    assert s.u('trial')
    s.run(3 * S, acker())
    assert s.tx()[0].flags & pl.F_TRIAL and not s.u('trial')
    assert all(not a.flags & pl.F_TRIAL for a in s.tx()[1:])
    hdr = s.flash(pl.SLOT_BASE[0], 0x100)
    assert hdr[pl.OFF_CONFIRMED:pl.OFF_CONFIRMED + 4] == b'\0' * 4 and hdr[pl.OFF_PENDING:pl.OFF_PENDING + 4] == b'\0' * 4
    assert s.stat(2) == 1 and s.stat(3) == 0
    s.run(200 * S, acker())
    assert s.reboot_t is None
    # No station: sniff at 3 s, reset exactly 120 s after boot (sniff sleep is cut short).
    s = new_sim(base, image=trial_image())
    s.boot()
    assert s.run(200 * S) == 2 and s.reboot_t == 120 * S and s.u('trial')
    assert [a.t for a in s.acts if a.kind == RX_A] == [63 * S]
    assert s.acts[-1].wake == s.clock(120 * S)
    # Confirmation write fails: at most 3 attempts, then the trial timeout resets while linked.
    s = new_sim(base, image=trial_image())
    s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[0] + pl.OFF_CONFIRMED)
    s.boot()
    assert s.run(200 * S, acker()) == 2 and s.reboot_t == 120 * S
    assert s.stat(2) == 3 and s.tx()[-1].flags & pl.F_TRIAL and s.tx()[-1].flags & pl.F_LINKED
    s.check_clock()


def test_trial_reset_deferred():
    """The trial reset at 120 s waits for the end of a closure and of its RELEASED (or
    OTA_RESULT) repeats, as the reset after an OTA does: the probe never goes blind while
    the station may be using it."""
    def unconfirmable():  # linked, but the confirmation cannot be written: stays a trial
        s = new_sim(image=trial_image())
        s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[0] + pl.OFF_CONFIRMED)
        return s
    # Closed from 119 s to 125 s: the CONTACT heartbeats go on past 120 s; reset after RELEASED.
    s = unconfirmable()
    s.boot()
    s.run(119 * S, acker())
    C = 119 * S + 37
    s.edge(C)
    assert s.run(125 * S, acker()) == 0
    run_to_sleep(s)  # between two CONTACT heartbeats
    R = s.now() + 1000
    s.edge(R)
    assert s.run(130 * S, acker()) == 2
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == R + 2000 and s.reboot_t == rel[2].te
    assert len([a for a in s.tx(pl.HEARTBEAT) if 120 * S <= a.t < R and a.flags & pl.F_CONTACT]) >= 49 and s.u('trial')
    # Opened just before 120 s (during the TRIGGERED burst): the debounce and the RELEASED
    # repeats end after 120 s and still go out first.
    s = unconfirmable()
    s.boot()
    s.run(119 * S, acker())
    R = 119_998 * MS + 37
    s.edge(119_990 * MS + 37, R)
    assert s.run(121 * S, acker()) == 2
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and 120 * S < rel[0].t <= R + 2000 + LEAD_HOT + TRIG_AIR and s.reboot_t == rel[2].te
    # Time up between the BUSY results answering an offer: all three go out first.
    def busy_sim():
        s = unconfirmable()
        s.slot_a = s.flash(pl.SLOT_BASE[0], pl.SLOT_SIZE)
        return s
    st = OtaStation(new_image(), max_offers=1000)
    s = busy_sim()
    s.boot()
    s.run(6 * S, st)
    res = [a for a in s.tx(pl.OTA_RESULT) if a.t >= 5 * S][:3]
    assert [a.m['status'] for a in res] == [pl.OTA_BUSY] * 3
    s = busy_sim()
    s.cfg(CFG_TRIAL_CONFIRM, res[0].te)  # expires at the end of the first of the three
    s.boot()
    assert s.run(6 * S, OtaStation(new_image(), max_offers=1000)) == 2 and s.reboot_t == res[2].te
    assert [a.t for a in s.tx(pl.OTA_RESULT)][-3:] == [a.t for a in res]
    # A closure that outlasts the 2^31 us reach of a clock difference: the expired trial
    # is remembered and the reset still follows the release.
    s = unconfirmable()
    s.boot()
    s.run(119 * S, acker())
    s.edge(C)
    end = C + 37 * 60 * S
    t = s.now()
    while t < end:
        t = min(t + 300 * S, end)
        assert s.run(t, acker()) == 0 and s.u('mode') == M_TRIGGERED
        s.acts = []
    run_to_sleep(s)
    R = s.now() + 1000
    s.edge(R)
    assert s.run(R + S, acker()) == 2
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and rel[0].t == R + 2000 and s.reboot_t == rel[2].te


# ---- OTA --------------------------------------------------------------------------------------
class OtaStation:
    """Answers reply windows with OTA_OFFER (up to max_offers times) and OTA_REQ with
    OTA_DATA from `served` (padded with 0xFF past its end)."""

    def __init__(self, image, version=V2, slot=1, size=None, crc=None, served=None, delay=700,
                 drop=None, max_offers=1, data_id=ID, shift=0, after=None):
        self.image, self.version, self.slot = image, version, slot
        self.size = len(image) if size is None else size
        self.crc = pl.crc32(image[pl.HEADER_SIZE:]) if crc is None else crc
        self.served = (served or image) + b'\xff' * 256
        self.delay, self.drop, self.max_offers, self.data_id, self.shift = delay, drop, max_offers, data_id, shift
        self.after = after  # optional hook(sim, act, request_count) -> frame or None
        self.offers = 0
        self.reqs = []

    def __call__(self, sim, a):
        sim.sseq += 1
        if a.type == pl.OTA_REQ:
            off = a.m['offset']
            self.reqs.append(off)
            if self.after:
                f = self.after(sim, a, len(self.reqs))
                if f is not None:
                    return (self.delay, f) if f else None
            if self.drop and self.drop(off, len(self.reqs)):
                return None
            off += self.shift
            return self.delay, pl.data(self.data_id, off, self.served[off:off + 48]), -52
        if self.offers < self.max_offers:
            self.offers += 1
            return 700, pl.offer(ID, self.slot, self.version, self.size, self.crc, sim.sseq), -52
        return 600, pl.ack(ID, sim.sseq), -52


def ota_sim(base=0, running_seq=7):
    s = new_sim(base, image=confirmed_image(0, V1, running_seq))
    s.slot_a = s.flash(pl.SLOT_BASE[0], pl.SLOT_SIZE)
    return s


def new_image(slot=1, version=V2, size=20000, seed=5):
    return pl.make_image(slot, version, pl.body(size, seed))


def last_chunk(img):
    return (len(img) - 1) // 48 * 48


def results(s, since=0):
    return [(a.m['status'], a.m['fw']) for a in s.tx(pl.OTA_RESULT, since=since)]


def assert_untouched(s):
    """Running slot, bootloader, NV and CCFG sectors unchanged; still boots slot A."""
    f = s.flash()
    assert f[pl.SLOT_BASE[0]:pl.SLOT_BASE[0] + pl.SLOT_SIZE] == s.slot_a
    assert f[:pl.SLOT_BASE[0]] == b'\xff' * pl.SLOT_BASE[0] and f[0x1E000:] == b'\xff' * 0x2000
    assert all(pl.SLOT_BASE[1] <= addr < pl.SLOT_BASE[1] + pl.SLOT_SIZE for _, addr in s.erases())
    assert s.stat(3) == 0 and s.stat(4) == 0  # no 0 -> 1 programming, no out-of-range access


def test_ota_happy(base):
    s = ota_sim(base)
    img = new_image()
    st = OtaStation(img)
    s.boot(0)
    assert s.run(20 * S, st) == 2
    reqs = s.tx(pl.OTA_REQ)
    n_chunks = -(-len(img) // 48)
    assert [a.m['offset'] for a in reqs] == [48 * i for i in range(n_chunks)]
    assert all(a.win == 6000 and a.flags & pl.F_OTA and a.m['slot'] == 1 and a.m['fw'] == V2 for a in reqs)
    assert all(a.mode == M_OTA and a.bits & B_ABORT and a.ev == EV_RX_FRAME for a in reqs)
    hello = s.acts[0]
    assert hello.type == pl.HELLO and hello.rx_type == pl.OTA_OFFER and reqs[0].t == hello.te
    # Lazy erase: sector k is erased in the step that receives its first byte.
    er = s.erases()
    assert [addr for _, addr in er] == [pl.SLOT_BASE[1] + k * pl.SECTOR for k in range(-(-len(img) // pl.SECTOR))]
    for k, (t, _) in enumerate(er):
        req = [a for a in reqs if a.m['offset'] <= k * pl.SECTOR < a.m['offset'] + 48][0]
        assert t == req.te, k
    rounds = [b.t - a.t for a, b in zip(reqs, reqs[1:])]
    assert 15500 <= sorted(rounds)[len(rounds) // 2] <= 16500  # about 16 ms per 48 bytes
    # The LED keeps its 1 Hz flash during the transfer (on the request closest to the grid).
    lit = [a.t for a in reqs if a.led]
    assert len(lit) >= (reqs[-1].t - reqs[0].t) // S and lit[0] - hello.t <= S + max(rounds)
    assert all(S - max(rounds) < b - a < S + max(rounds) for a, b in zip(lit, lit[1:]))
    assert max(rounds) - sorted(rounds)[0] >= ERASE_US
    res = s.tx(pl.OTA_RESULT)
    assert [(a.m['status'], a.m['fw']) for a in res] == [(pl.OTA_OK, V2)] * 3
    assert res[0].t == reqs[-1].te + 2 * 19 + 118 and res[1].t == res[0].te and res[2].t == res[1].te
    assert s.reboot_t == res[2].te
    want = pl.set_state(img, seq=8, pending=True)
    slot_b = s.flash(pl.SLOT_BASE[1], pl.SLOT_SIZE)
    assert slot_b[:len(want)] == want and slot_b[len(want):-(-len(want) // pl.SECTOR) * pl.SECTOR] == b'\xff' * (
        -(-len(want) // pl.SECTOR) * pl.SECTOR - len(want))
    assert_untouched(s)
    # The bootloader trial-boots the new image; the first station frame confirms it.
    assert s.u('boot') == 2 | 1 << 8 | 0xFF << 16
    s.boot(1, reason=1)
    s.run(s.now() + 2 * S, acker())
    hello = s.tx(pl.HELLO)[-1]
    assert hello.m['fw'] == V2 and hello.flags & pl.F_TRIAL and hello.flags & pl.F_SLOT_B and hello.m['reset'] == 1
    assert not s.u('trial') and not s.tx()[-1].flags & pl.F_TRIAL and s.tx()[-1].flags & pl.F_SLOT_B
    assert s.u('boot') == 1 | 1 << 8 | 0xFF << 16  # confirmed, seq 8 > 7
    s.check_clock()


def test_ota_rollback():
    s = ota_sim()
    img = new_image()
    s.boot(0)
    assert s.run(20 * S, OtaStation(img)) == 2
    t0 = s.now()
    for trial in range(3):  # never confirmed: three trial boots, each reset after 120 s
        assert s.u('boot') == 2 | 1 << 8 | 0xFF << 16, trial
        start = s.now()
        s.boot(1)
        assert s.run(start + 200 * S) == 2 and s.reboot_t == start + 120 * S
    assert s.now() - t0 == 360 * S  # about 6 minutes without a station
    assert s.u('boot') == 1 | 0 << 8 | 1 << 16  # B rejected, back to A
    assert s.flash(pl.SLOT_BASE[1] + pl.OFF_REJECTED, 4) == b'\0' * 4
    s.boot(0)
    s.run(s.now() + S)
    assert s.tx(pl.HELLO)[-1].m['fw'] == V1 and not s.tx(pl.HELLO)[-1].flags & pl.F_TRIAL


def run_ota(station, setup=None, until=20 * S):
    s = ota_sim()
    if setup:
        setup(s)
    s.boot(0)
    s.run(until, station)
    return s


def test_ota_offer_rejections():
    img = new_image()
    for kw, status in (({'slot': 0}, pl.OTA_SLOT), ({'size': pl.SLOT_SIZE + 1}, pl.OTA_SLOT),
                       ({'size': pl.HEADER_SIZE + 7}, pl.OTA_SLOT), ({'version': V1}, pl.OTA_SAME)):
        s = run_ota(OtaStation(img, **kw), until=3 * S)
        res = s.tx(pl.OTA_RESULT)
        assert [r.m['status'] for r in res] == [status] * 3, kw
        assert res[0].t == s.acts[0].te and res[1].t == res[0].te and res[2].t == res[1].te
        assert res[0].m['fw'] == kw.get('version', V2) and not s.tx(pl.OTA_REQ) and not s.erases()
        assert s.tx(pl.HEARTBEAT)[0].t == res[2].t + 100 * MS and s.u('mode') == M_ACTIVE
        assert_untouched(s)
    # Busy: the contact is closed (offer in a CONTACT heartbeat window).
    s = ota_sim()
    s.boot(0)
    s.run(2 * S, acker())
    s.edge(2050 * MS)
    s.run(12 * S, acker())
    st = OtaStation(img)
    s.run(14 * S, st)
    res = s.tx(pl.OTA_RESULT)
    assert st.offers == 1 and [r.m['status'] for r in res] == [pl.OTA_BUSY] * 3
    assert all(r.flags & pl.F_CONTACT for r in res) and not s.tx(pl.OTA_REQ) and s.u('mode') == M_TRIGGERED
    # Busy: running a trial image whose confirmation cannot be written.
    s = new_sim(image=trial_image(0, V1, 3))
    s.slot_a = s.flash(pl.SLOT_BASE[0], pl.SLOT_SIZE)
    s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[0] + pl.OFF_CONFIRMED)
    s.boot(0)
    s.run(3 * S, OtaStation(img))
    assert [r.m['status'] for r in s.tx(pl.OTA_RESULT)] == [pl.OTA_BUSY] * 3 and s.u('trial')


def test_ota_timeouts():
    img = new_image()
    st = OtaStation(img, drop=lambda off, n: off >= 960)
    s = run_ota(st, until=5 * S)
    reqs = s.tx(pl.OTA_REQ)
    assert [a.m['offset'] for a in reqs].count(960) == 20 and reqs[-1].m['offset'] == 960
    stuck = [a for a in reqs if a.m['offset'] == 960]
    assert all(b.t == a.te for a, b in zip(stuck, stuck[1:])) and all(a.ev == EV_RX_TIMEOUT for a in stuck)
    assert all(a.te == a.ts + REQ_AIR + 6000 for a in stuck)
    res = s.tx(pl.OTA_RESULT)
    assert [r.m['status'] for r in res] == [pl.OTA_TIMEOUT] * 3 and res[0].t == stuck[-1].te
    hb = s.tx(pl.HEARTBEAT, since=res[0].t)
    assert hb[0].t == res[2].t + 100 * MS and hb[0].flags & pl.F_LINKED and s.u('mode') == M_ACTIVE
    assert_untouched(s)
    # Unanswered requests are retried; the counter resets on every answer.
    misses = {}

    def drop(off, n):  # every 4th request, and 19 in a row at offset 4800 (limit is 20)
        misses[off] = misses.get(off, 0) + 1
        return n % 4 == 0 or (off == 4800 and misses[off] <= 19)
    st = OtaStation(img, drop=drop)
    s = run_ota(st)
    assert results(s) == [(pl.OTA_OK, V2)] * 3 and s.reboot_t is not None
    assert st.reqs.count(4800) == 20 and len(st.reqs) > len(img) // 48 * 4 // 3
    # Answers with the wrong offset or for another probe count as unanswered.
    for kw in ({'shift': 48}, {'data_id': OTHER}):
        s = run_ota(OtaStation(img, **kw), until=4 * S)
        reqs = s.tx(pl.OTA_REQ)
        assert len(reqs) == 20 and all(a.m['offset'] == 0 for a in reqs), kw
        assert results(s) == [(pl.OTA_TIMEOUT, V2)] * 3 and not s.erases()
        assert_untouched(s)


def fail_after_header(offset):
    """Fails the program call that writes a state word after verification (the header
    chunk, written as received, covers the same address first)."""
    def setup(s):
        s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[1] + offset)
        s.param(P_PROG_FAIL_SKIP, 1)
    return setup


def test_ota_verify_failures():
    img = new_image()
    corrupt = bytearray(img); corrupt[pl.HEADER_SIZE + 12345] ^= 0x40
    wrong_slot = new_image(slot=0)
    other_version = new_image(version=V3)
    preset = pl.set_state(img, seq=3)
    bad_hcrc = bytearray(img); bad_hcrc[0x2C] ^= 1
    stuck = next(i for i in range(7777, len(img)) if not img[i] & 1)  # a 0 bit that cannot be programmed
    cases = [
        ('body', OtaStation(img, served=bytes(corrupt)), pl.OTA_CRC),
        ('offer crc', OtaStation(img, crc=pl.crc32(img[pl.HEADER_SIZE:]) ^ 1), pl.OTA_CRC),
        ('slot', OtaStation(wrong_slot), pl.OTA_HEADER),
        ('version', OtaStation(other_version, version=V2), pl.OTA_HEADER),
        ('size', OtaStation(img, size=len(img) + 48), pl.OTA_HEADER),
        ('state', OtaStation(preset), pl.OTA_HEADER),
        ('header crc', OtaStation(bytes(bad_hcrc)), pl.OTA_HEADER),
    ]
    for name, st, status in cases:
        s = run_ota(st, until=15 * S)
        assert results(s) == [(status, V2)] * 3, name
        assert s.reboot_t is None and s.u('mode') == M_ACTIVE and s.u('boot') == 1 | 0 << 8 | 0xFF << 16, name
        assert s.flash(pl.SLOT_BASE[1] + pl.OFF_PENDING, 4) == b'\xff' * 4, name
        assert s.flash(pl.SLOT_BASE[1] + pl.OFF_SEQ, 4) == (b'\xff' * 4 if name != 'state' else struct.pack('<I', 3))
        assert_untouched(s)
    for name, setup in (('erase', lambda s: s.param(P_ERASE_FAIL_AT, 2)),
                        ('program', lambda s: s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[1] + 5000)),
                        ('stuck bit', lambda s: s.param(P_STUCK_ADDR, pl.SLOT_BASE[1] + stuck)),
                        ('seq write', fail_after_header(pl.OFF_SEQ)),
                        ('pending write', fail_after_header(pl.OFF_PENDING + 2))):
        s = run_ota(OtaStation(img), setup=setup, until=15 * S)
        assert results(s) == [(pl.OTA_FLASH, V2)] * 3, name
        assert s.reboot_t is None and s.u('boot') == 1 | 0 << 8 | 0xFF << 16, name
        assert_untouched(s)
        if name.endswith('write'):  # failed only after the whole image was received
            assert [a.m['offset'] for a in s.tx(pl.OTA_REQ)][-1] == last_chunk(img), name
    assert s.flash(pl.SLOT_BASE[1] + pl.OFF_SEQ, 4) == struct.pack('<I', 8)  # seq landed, pending did not
    assert s.flash(pl.SLOT_BASE[1] + pl.OFF_PENDING, 4) == b'\xff' * 4


def test_ota_interruptions():
    img = new_image()
    # Station abort: back to heartbeats, no result.
    st = OtaStation(img, after=lambda sim, a, n: pl.abort(ID) if n == 30 else None)
    s = run_ota(st, until=4 * S)
    req30 = s.tx(pl.OTA_REQ)[29]
    assert len(s.tx(pl.OTA_REQ)) == 30 and not s.tx(pl.OTA_RESULT) and s.u('mode') == M_ACTIVE
    assert s.tx(pl.HEARTBEAT, since=req30.t)[0].t == req30.te + 100 * MS
    assert_untouched(s)
    # SLEEP in an OTA window: straight to sniff.
    s = run_ota(OtaStation(img, after=lambda sim, a, n: pl.sleep(ID) if n == 10 else None), until=4 * S)
    after = s.all()[s.acts.index(s.tx(pl.OTA_REQ)[9]) + 1]
    assert after.kind == SLEEP_A and after.bits == B_LONG and s.u('mode') == M_SNIFF and not s.tx(pl.OTA_RESULT)
    # Contact closure during OTA: abort at once, TRIGGERED; a later offer restarts from 0.
    s = ota_sim()
    st = OtaStation(img, max_offers=2)
    s.boot(0)
    s.run(1 * S, st)
    assert s.u('mode') == M_OTA and 0 < s.u('ota_offset') < len(img)
    k = s.now() + 3000
    s.edge(k, k + 50 * MS)
    s.run(k + 10 * MS, st)
    ab = [a for a in s.acts if a.aborted][0]
    assert ab.type == pl.OTA_REQ and ab.te == k + IRQ
    tr = s.tx(pl.TRIGGERED)[0]
    assert tr.t == k + IRQ and tr.m['trig'] == 1 and not tr.flags & pl.F_OTA and not s.tx(pl.OTA_RESULT)
    n_erased = len(s.erases())
    assert s.run(30 * S, st) == 2 and st.offers == 2
    offs = [a.m['offset'] for a in s.tx(pl.OTA_REQ, since=k)]
    assert offs[0] == 0 and offs[-1] == last_chunk(img)
    assert [addr for _, addr in s.erases()[n_erased:]][0] == pl.SLOT_BASE[1]
    assert results(s) == [(pl.OTA_OK, V2)] * 3
    assert s.flash(pl.SLOT_BASE[1], len(img) + 0)[pl.HEADER_SIZE:] == img[pl.HEADER_SIZE:]
    assert_untouched(s)


def test_ota_lead_after_erase():
    """A step that erases or programs flash issues its TX late. That busy time is not radio
    start-up and must not be learned as such: a closure in the OTA round after a sector erase
    would report age_us about 8 ms too high."""
    s = ota_sim()
    st = OtaStation(new_image())
    s.boot(0)
    while len(s.erases()) < 2:
        s.step(st)
    slow = s.pending()  # issued by the step that erased the second sector
    assert slow.type == pl.OTA_REQ and slow.t >= s.erases()[1][0] + ERASE_US
    s.step(st)
    nxt = s.pending()
    assert nxt.type == pl.OTA_REQ and nxt.m['offset'] == slow.m['offset'] + 48
    k = nxt.t + LEAD_HOT + 1000  # closes while the next request is on air
    s.edge(k)
    s.run(k + 10 * MS, st)
    ab = [a for a in s.acts if a.aborted][-1]
    tr = s.tx(pl.TRIGGERED)[0]
    assert ab.t == nxt.t and tr.t == k + IRQ and tr.ts == tr.t + LEAD_HOT
    assert tr.m['age'] == tr.ts - k  # learned from the first request (its step used no flash)


def test_ota_reboot_deferred():
    """A closure during the OK results: TRIGGERED first; the three OK results start again
    after the RELEASED repeats (or with CONTACT at the first CONTACT heartbeat slot, edge +
    100 ms, if the contact is still closed then), and the reset follows the release and the
    results."""
    slot = 100 * MS  # first CONTACT heartbeat slot after the edge
    for hold in (30 * MS, 12 * S):
        s = ota_sim()
        img = new_image()
        st = OtaStation(img)
        s.boot(0)
        while s.pending().type != pl.OTA_RESULT:
            s.step(st)
        k = s.pending().t + 1000
        s.edge(k, k + hold)
        assert s.run(k + hold + 2 * S, st) == 2
        assert [a for a in s.acts if a.aborted][0].type == pl.OTA_RESULT  # the first OK, on air
        tr, rel, res = s.tx(pl.TRIGGERED), s.tx(pl.RELEASED), s.tx(pl.OTA_RESULT)
        assert tr[0].t == k + IRQ and len(rel) == 3 and [r.m['status'] for r in res] == [pl.OTA_OK] * 3
        assert res[1].t == res[0].te and res[2].t == res[1].te and res[0].m['fw'] == V2
        if hold < slot:
            # Released first: the results do not delay the RELEASED repeats.
            assert res[0].t == rel[2].te and s.reboot_t == res[2].te
            assert not any(r.flags & pl.F_CONTACT for r in res)
        else:
            # Still closed at the first CONTACT heartbeat slot: the results go out with
            # CONTACT, the reset still waits for the release.
            assert k + slot <= res[0].t < k + slot + 200 * MS and res[2].te < rel[0].t
            assert len(tr) == 5 and tr[-1].te < res[0].t
            assert all(r.flags & pl.F_CONTACT for r in res) and s.reboot_t == rel[2].te
        assert s.u('boot') == 2 | 1 << 8 | 0xFF << 16  # the verified image is pending: trial boot
        assert_untouched(s)


def test_hello_until_linked(base):
    """HELLO repeats in every heartbeat slot until the first station frame (a HELLO lost in
    the station's WAKE cycle costs 100 ms, not a sniff period), then normal heartbeats."""
    s = new_sim(base)
    s.boot()
    station = acker()
    s.run(2 * S, lambda sim, a: station(sim, a) if a.t >= 300 * MS else None)
    assert [a.t for a in s.tx(pl.HELLO)] == [0, 100 * MS, 200 * MS, 300 * MS]
    assert all(a.win == 3000 and a.flags & pl.F_ACKWIN for a in s.tx(pl.HELLO))
    hbs = s.tx(pl.HEARTBEAT)
    assert hbs[0].t == 400 * MS and all(a.flags & pl.F_LINKED for a in hbs)
    assert [a.win for a in hbs[:10]] == [0, 0, 0, 0, 3000] * 2
    assert s.u('linked') and s.u('mode') == M_ACTIVE
    s.check_clock()


# ---- Service mode: LINK_R_SERVICE in the station's ACKs -> fast blink ---------------------------
CFG_LED_SERVICE, CFG_SERVICE_BLINK = 18, 19
SERVICE_BLINK = 120 * S  # default service_blink_us


def flagged_acker(on=lambda t: True, rflags=pl.R_SERVICE, delay=600):
    """ACK in every reply window; while on(t), with reply flags (3-byte body, protocol 2)."""
    def station(sim, a):
        sim.sseq += 1
        return delay, pl.ack(ID, sim.sseq, -40, a.m['seq'], rflags=rflags if on(a.t) else None), -47
    return station


def led_intervals(acts, t0, t1):
    """LED level as (start, end, lit) from the actions' issue times, clipped to [t0, t1)."""
    out = []
    for a, b in zip(acts, acts[1:]):
        lo, hi = max(a.t, t0), min(b.t, t1)
        if lo < hi:
            if out and out[-1][2] == a.led and out[-1][1] == lo:
                out[-1] = (out[-1][0], hi, a.led)
            else:
                out.append((lo, hi, a.led))
    return out


def radio_view(acts):
    """What the radio and the station see of a run, without the LED: every transmission (time,
    start, bytes, reply window, abort/arm bits) and every sleep's wake time. A sleep that
    follows a reply window starts 160 us later after a 3-byte ACK (one more byte received),
    so sleep start times are left out."""
    return [(a.kind, a.t, a.ts, a.win, a.tx, a.bits & ~B_LED, a.mode, a.trig) if a.kind != SLEEP_A else
            (a.kind, a.wake, a.bits & ~B_LED, a.mode, a.trig) for a in acts]


def test_service_blink(base):
    F = 2 * S  # the first flagged ACK answers the reply window of the heartbeat at 2.0 s
    s = new_sim(base)
    s.boot()
    s.run(6 * S, flagged_acker(lambda t: t >= F))
    plain = new_sim(base)
    plain.boot()
    plain.run(6 * S, acker(delay=600, rssi=-47))
    # Same radio behaviour and contact handling: only led_on differs (no extra wake-up).
    assert radio_view(s.acts) == radio_view(plain.acts)
    assert s.u('service') and not plain.u('service') and s.u('linked')
    win = [a for a in s.acts if a.kind == TX_A and a.win and a.t == F][0]
    assert win.rx_type == pl.ACK and not win.led
    first = s.acts[s.acts.index(win) + 1]
    assert first.kind == SLEEP_A and first.t == win.te and first.led  # on at once, through the sleep
    hbs = [a for a in s.acts if a.kind == TX_A and a.type == pl.HEARTBEAT and a.t > F]
    assert [a.led for a in hbs] == [k % 2 == 1 for k in range(len(hbs))]  # 2.1 s off, 2.2 s on, ...
    for a, b in zip(hbs, hbs[1:]):  # the level holds from one heartbeat to the next
        assert all(x.led == a.led for x in s.acts if a.t <= x.t < b.t), a
    iv = led_intervals(s.all(), F + 100 * MS, hbs[-1].t)
    assert all(abs((hi - lo) - 100 * MS) <= 0 for lo, hi, _ in iv[1:-1]) and len(iv) >= 30
    lit = sum(hi - lo for lo, hi, on in iv if on)
    assert abs(lit / (iv[-1][1] - iv[0][0]) - 0.5) < 0.04
    # Without the flag: the 1 Hz flash of one frame, never lit through a sleep.
    assert not any(a.led for a in plain.acts if a.kind == SLEEP_A)
    s.check_clock()


def test_service_flag_clears():
    # A plain 2-byte ACK (service mode over, or an older station) clears it at once.
    s = new_sim()
    s.boot()
    s.run(7 * S, flagged_acker(lambda t: 2 * S <= t < 4 * S))
    clear = [a for a in s.acts if a.kind == TX_A and a.win and a.t >= 4 * S][0]
    after = [a for a in s.all() if a.t >= clear.te]
    assert not s.u('service') and not any(a.led for a in after if a.kind == SLEEP_A)
    lit = [a.t for a in after if a.led]
    assert all(b - a == S for a, b in zip(lit, lit[1:])) and 2 <= len(lit) <= 3  # 1 Hz again
    # A 3-byte body with flags 0 clears it too; a longer body (fields appended by a newer
    # station) is accepted and its flags used.
    for f, want in ((lambda sq, a: pl.ack(ID, sq, -40, a, rflags=0), 0),
                    (lambda sq, a: pl.frame(pl.ACK, ID, sq, struct.pack('<bBBB', -40, a, pl.R_SERVICE, 0x77)), 1)):
        s = new_sim()
        s.boot()
        s.run(2 * S, flagged_acker())
        assert s.u('service')
        s.run(3 * S, lambda sim, a: (600, f(sim.sseq, a.m['seq']), -47))
        assert s.u('service') == want and s.u('linked')
    # Link lost (no reply for 30 s): sniff clears it, and the LED stays off there.
    s = new_sim()
    s.boot()
    s.run(3 * S, flagged_acker())
    s.run(20 * S)  # no replies: the flag stays until the link times out
    assert s.u('service') and s.u('linked')
    s.run(40 * S)
    sniff = [a for a in s.all() if a.mode == M_SNIFF]
    assert sniff and not s.u('service') and not any(a.led for a in sniff)
    # SLEEP clears it (sniff).
    s = new_sim()
    s.boot()
    s.run(2 * S, flagged_acker())
    s.run(3 * S, lambda sim, a: (500, pl.sleep(ID, 9, 0), -50))
    assert s.u('mode') == M_SNIFF and not s.u('service')
    # led_period_service_us = 0: no service blink (normal pattern), the flag is still kept.
    s = new_sim()
    s.cfg(CFG_LED_SERVICE, 0)
    s.boot()
    s.run(4 * S, flagged_acker())
    assert s.u('service') and not any(a.led for a in s.acts if a.kind == SLEEP_A)


def check_fast(acts, t0, t1):
    """100 ms on / 100 ms off over [t0, t1) (complete intervals only), 50 % lit."""
    iv = led_intervals(acts, t0, t1)
    assert len(iv) >= (t1 - t0) // (100 * MS) - 2, len(iv)
    assert all((hi - lo) == 100 * MS for lo, hi, _ in iv[1:-1]), [x for x in iv if x[1] - x[0] != 100 * MS][:5]
    lit = sum(hi - lo for lo, hi, on in iv if on)
    assert abs(lit / (iv[-1][1] - iv[0][0]) - 0.5) < 0.04


def check_flashes(acts, t0, t1):
    """The normal pattern of an open contact: one lit frame per second, never lit in a sleep."""
    part = [a for a in acts if t0 <= a.t < t1]
    assert not any(a.led for a in part if a.kind == SLEEP_A)
    lit = [a.t for a in part if a.led]
    assert all(b - a == S for a, b in zip(lit, lit[1:])) and len(lit) >= (t1 - t0) // S - 1, lit[:8]


def test_service_blink_limit(base):
    """The fast blink confirms the gesture: it lasts 2 minutes from the rise of the flag, then the
    normal flashes return while the flag stays set (a forgotten service page keeps the station in
    service mode for hours: 50 % LED duty all that time would multiply the active current). A drop
    and rise of the flag starts a new blink time; hours later the blink does not come back when
    the 32-bit microsecond clock wraps relative to the rise (latched)."""
    F = 2 * S
    s = new_sim(base)
    s.boot()
    s.run(F + SERVICE_BLINK + 8 * S, flagged_acker(lambda t: t >= F))
    win = [a for a in s.acts if a.kind == TX_A and a.win and a.t == F][0]
    rise = win.te  # the flagged ACK arrived: the step at win.te starts the blink time
    assert win.rx_type == pl.ACK and s.u('service') and s.u('linked')
    check_fast(s.acts, rise, rise + SERVICE_BLINK - 100 * MS)
    assert any(a.led for a in s.acts if a.kind == SLEEP_A and rise + SERVICE_BLINK - S <= a.t < rise + SERVICE_BLINK)
    check_flashes(s.acts, rise + SERVICE_BLINK, s.now())  # flag still set: normal flashes again
    # The radio does exactly the same as without the flag.
    plain = new_sim(base)
    plain.boot()
    plain.run(F + SERVICE_BLINK + 8 * S, acker(delay=600, rssi=-47))
    assert radio_view(s.acts) == radio_view(plain.acts)
    # One plain ACK (the station left service mode, here only for one reply window), then the flag
    # again: a new blink time.
    T1 = F + SERVICE_BLINK + 10 * S
    s.run(T1 + 6 * S, flagged_acker(lambda t: not T1 <= t < T1 + 400 * MS))
    rise2 = [a for a in s.acts if a.kind == TX_A and a.win and a.t == T1 + 500 * MS][0].te
    check_flashes(s.acts, rise + SERVICE_BLINK, rise2)  # the plain ACK changed nothing visible
    check_fast(s.acts, rise2, s.now() - 100 * MS)
    # The new blink time is 2 minutes too: fast until then, the normal flashes after it.
    s.run(rise2 + SERVICE_BLINK + 8 * S, flagged_acker())
    check_fast(s.acts, rise2, rise2 + SERVICE_BLINK - 100 * MS)
    assert any(a.led for a in s.acts if a.kind == SLEEP_A and rise2 + SERVICE_BLINK - S <= a.t < rise2 + SERVICE_BLINK)
    check_flashes(s.acts, rise2 + SERVICE_BLINK, s.now())
    # The flag stays set for 40 minutes, longer than the 2^31 us reach of since(): still the
    # normal flashes after the wrap.
    s.ff(rise2 + 40 * 60 * S, flagged_acker())
    t2 = s.now()
    s.run(t2 + 4 * S, flagged_acker())
    assert s.u('service') and s.u('linked')
    check_flashes(s.acts, t2, s.now())
    # service_blink_us = 0: the blink lasts as long as the flag.
    s = new_sim(base)
    s.cfg(CFG_SERVICE_BLINK, 0)
    s.boot()
    s.ff(F + SERVICE_BLINK + 5 * S, flagged_acker(lambda t: t >= F))
    t3 = s.now()
    s.run(t3 + 3 * S, flagged_acker())
    check_fast(s.all(), t3 + 200 * MS, s.now() - 100 * MS)
    s.check_clock()


def test_service_contact_and_ota():
    # A closure in service mode: TRIGGERED at once, exactly as without the flag; the LED keeps
    # blinking 100 ms on / 100 ms off over the burst and the CONTACT heartbeats.
    runs = []
    for flag in (True, False):
        s = new_sim()
        s.boot()
        s.run(2050 * MS, flagged_acker(lambda t: flag))
        T = 3 * S + 37
        s.edge(T, T + 4 * S)
        s.run(T + 6 * S, flagged_acker(lambda t: flag))
        runs.append(s)
    s, plain = runs
    assert radio_view(s.acts) == radio_view(plain.acts)
    trig = s.tx(pl.TRIGGERED)
    assert trig[0].t == 3 * S + 37 + IRQ and len(s.tx(pl.RELEASED)) == 3
    T = 3 * S + 37
    iv = led_intervals(s.all(), T + 200 * MS, T + 3800 * MS)
    flips = [lo for lo, _, _ in iv[1:]]
    assert all(100 * MS <= b - a <= 125 * MS for a, b in zip(flips, flips[1:])), flips
    lit = sum(hi - lo for lo, hi, on in iv if on)
    assert abs(lit / (iv[-1][1] - iv[0][0]) - 0.5) < 0.08
    # OTA in service mode: the 1 Hz update flash stays (no service blink over the requests).
    s = ota_sim()
    img = new_image()
    st = OtaStation(img)
    s.boot(0)
    s.run(2 * S, flagged_acker())
    assert s.u('service')
    assert s.run(20 * S, st) == 2
    reqs = s.tx(pl.OTA_REQ)
    lit = [a.t for a in reqs if a.led]
    assert reqs and 1 <= len(lit) <= (reqs[-1].t - reqs[0].t) // S + 1
    assert not any(a.led for a in s.acts if a.mode == M_OTA and a.kind == SLEEP_A)


def test_default_config():
    s = Sim()
    defaults = [s.u('get_cfg', i) for i in range(20)]
    assert defaults == [100000, 5, 3000, 6000, 60 * S, 12000, 3 * S, 30 * S, 5, 20000, 0, 2000, 3,
                        120 * S, S, 200000, 60 * S, 20, 200000, SERVICE_BLINK]


def main():
    test_default_config()
    for base in BASES:
        test_boot_first_link(base)
        test_link_and_timeout(base)
        test_hello_until_linked(base)
        test_sleep_command(base)
        test_trigger_cycle(base)
        test_bounces(base)
        test_scheduled_tx(base)
    print('PASS: boot HELLO (repeated until linked), heartbeat cadence, reply windows, LED, first-link and link timeouts, SLEEP, '
          'TRIGGERED latency, 5-frame burst, CONTACT heartbeats, bounce, debounce and RELEASED across clock wrap; '
          'scheduled first TRIGGERED (exact age_us, cold and hot lead, not for the rest of the burst, RELEASED or a '
          'closure without an edge time, learned lead untouched, a missed schedule).')
    for base in BASES:
        test_service_blink(base)
    test_service_flag_clears()
    test_service_contact_and_ota()
    for base in (0, WRAP - 100 * S):
        test_service_blink_limit(base)
    print('PASS: service mode (LINK_R_SERVICE in the ACK): 100 ms on / 100 ms off through the sleeps with unchanged '
          'radio timing, also over a closure; cleared by a plain ACK, flags 0, SLEEP and link loss; longer ACK bodies '
          'accepted; OTA keeps its 1 Hz flash; the blink lasts 2 minutes from each rise of the flag, then the normal '
          'flashes return while the flag stays set (also after 40 minutes; 0 = no limit).')
    for base in (0, WRAP - 100 * S, WRAP - 63 * S - 5000):
        test_sniff_and_wake(base)
    test_reply_window_edge()
    test_malformed_replies()
    test_wake_in_reply_window()
    test_glitch_and_aborts()
    test_first_and_last_edge()
    test_release_chatter()
    test_trig_count_wrap()
    test_age_saturation()
    test_long_closure()
    test_boot_closed()
    print('PASS: sniff windows, WAKE for own/broadcast/other ids (ignored in reply windows), closure on arming, '
          'malformed frames, glitches, aborts, first/last edge, chatter, trig_count wrap, 40-minute closure, age_us saturating (never wrapping) in TRIGGERED and RELEASED.')
    test_battery()
    for base in (0, WRAP - 60 * S):
        test_trial(base)
    test_trial_reset_deferred()
    print('PASS: battery period and LOWBAT, trial flag, confirmation, 120 s trial reset (deferred during a closure) '
          'and write-failure limit.')
    for base in (0, WRAP - 3 * S):
        test_ota_happy(base)
    test_ota_rollback()
    test_ota_offer_rejections()
    test_ota_timeouts()
    test_ota_verify_failures()
    test_ota_interruptions()
    test_ota_lead_after_erase()
    test_ota_reboot_deferred()
    print('PASS: OTA happy path with lazy erase, LED and trial boot/confirm, rollback, offer rejections, timeouts, '
          'CRC/header/flash failures, station abort, SLEEP, contact closure during transfer or results.')


if __name__ == '__main__':
    main()
