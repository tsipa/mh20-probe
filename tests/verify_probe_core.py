"""Exercise the CC1310 probe core (firmware/probe_cc1310/common/probe_core.c) on a simulated
platform: boot and first link, sniff and WAKE, heartbeat cadence and reply windows, link
timeout, SLEEP, TRIGGERED latency and burst, CONTACT heartbeats, bounce, chatter and release, LED
pattern (also the fast blink while the station reports service mode), battery, trial
confirmation and timeout (also deferred to T s, never-confirm with a planned reset at E s, the
bounded wait for a closure after the expiry and the bootloader's 3-trial cap), the boot HELLO phase
(a HELLO about every second until 130 s while no station replies), the OTA client with real images
(happy path, rollback and every failure), malformed frames, longer bodies of newer stations and
32-bit clock wrap-around; protocol 4: the status tail and report delivery, the check-in before every
sniff the probe starts itself, remote parameters (apply, refuse, busy, probation, confirm, revert,
limits, the trip path unchanged) and the AWAKE, RESET and SIM directives; protocol 5: the RX quality
counts, the report block and its delivery, the block codec and the single-bit locator."""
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
CFG_HELLO, CFG_HELLO_PERIOD, CFG_HELLO_JITTER, CFG_TRIAL_DEFER, CFG_TRIAL_HOLD = 20, 21, 22, 23, 24
TRIAL_NEVER = 0xFFFFFFFF  # PROBE_TRIAL_NEVER
REBOOT_TRIAL, REBOOT_TRIAL_END, REBOOT_TRIAL_CUT = 3, 4, 5
LEAD_COLD, LEAD_HOT, RX_LEAD, IRQ, ERASE_US = 900, 150, 300, 25, 8000
ENTRY = struct.Struct('<QQQIIIBBBBBBBB64s4x')  # 112 bytes, see Entry
HB_AIR, HELLO_AIR, TRIG_AIR, REQ_AIR, ACK_AIR = 3520, 5760, 3520, 4160, 3040  # HELLO: 19-byte body with the status tail
TAIL_HB_AIR = 4800  # HEARTBEAT with the status tail
V1, V2, V3 = 0x01000001, 0x01000002, 0x01000003
# A check-in HELLO from sleep (cold start) and its 3 ms reply window: the probe sniffs at its end.
CHECKIN_WIN = LEAD_COLD + HELLO_AIR + 3000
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
    assert m['fw'] == V1 and m['reset'] == 3 and m['rssi'] == pl.RSSI_NONE and m['proto'] == 6
    assert m['has_tail'] and hello.tx[0] == 6 + 19 + 2 and pl.airtime(hello.tx) == HELLO_AIR  # 19-byte body: 5.76 ms
    # No station frame yet: every heartbeat slot repeats the HELLO with a reply window; the slot
    # at the first-link timeout (3 s) is the check-in: the 31st HELLO, with CHECKIN in its tail.
    hellos = s.tx(pl.HELLO)
    assert [a.t for a in hellos] == [k * 100 * MS for k in range(31)]
    assert not s.tx(pl.HEARTBEAT)
    for k, a in enumerate(hellos):
        assert a.ts == a.t + LEAD_COLD and a.win == 3000 and a.flags == pl.F_RFLAGS | pl.F_ACKWIN
        assert a.m['rssi'] == pl.RSSI_NONE and a.m['fw'] == V1 and a.m['reset'] == 3
        assert a.led == (k % 10 == 1)  # 1 Hz; the first HELLO does not flash
        assert a.bits & B_ABORT and a.bits & B_IRQ
        assert a.m['tail']['pflags'] == pl.P_BOOT | pl.P_RXQ | (pl.P_CHECKIN if k == 30 else 0), (k, a.m['tail'])
    seqs = [a.m['seq'] for a in s.tx()]
    assert seqs == [(seqs[0] + i) % 256 for i in range(len(seqs))]
    sleeps = [a for a in s.acts if a.kind == SLEEP_A and a.t < 3 * S]
    assert all(a.bits & B_IRQ and not a.bits & B_LONG for a in sleeps)
    checkin = hellos[-1]
    assert checkin.te == 3 * S + CHECKIN_WIN and checkin.ev == EV_RX_TIMEOUT
    sniff = [a for a in s.acts if a.t > checkin.t]
    assert sniff[0].kind == SLEEP_A and sniff[0].t == checkin.te and sniff[0].bits == B_LONG and sniff[0].mode == M_SNIFF
    assert sniff[0].wake == s.clock(checkin.te + 60 * S)
    rxs = [a for a in sniff if a.kind == RX_A]
    assert [a.t for a in rxs] == [checkin.te + 60 * S, checkin.te + 120 * S] and all(a.win == 12000 and a.bits == 0 for a in rxs)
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
               pl.frame(pl.HEARTBEAT, ID, 0, [0, 0, 0, 0, 0]), pl.ack(ID), pl.sleep(ID),
               pl.directive(ID, 0, 1, pl.D_AWAKE, b'\x05')]  # (only a WAKE wakes a sniffing probe)
    t = 63 * S + CHECKIN_WIN  # the first sniff window: 60 s after the check-in that ended the first-link time
    for f in ignored:
        s.cycle(t - 2 * S + 777, t + S, period, f)
        s.run(t + 30 * MS)
        rx = [a for a in s.acts if a.kind == RX_A][-1]
        assert rx.t == t and rx.ev == EV_RX_FRAME and rx.bits & B_GOT, f.hex()
        nxt = s.all()[-1]
        assert nxt.kind == SLEEP_A and nxt.t == rx.te and nxt.wake == s.clock(t + 60 * S) and nxt.bits == B_LONG
        t += 60 * S
    assert s.tx()[-1].t < 4 * S and s.u('trig') == 0 and all(not a.bits & B_IRQ for a in s.acts if a.t > 3 * S)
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
        s.run(t + 4 * S)  # no station: first-link timeout again, after its check-in HELLO
        back = [a for a in s.all() if a.t > t and a.mode == M_SNIFF][0]
        assert back.t == hello.t + 3 * S + CHECKIN_WIN and back.bits == B_LONG
        assert s.tx(pl.HELLO, since=t)[-1].m['tail']['pflags'] & pl.P_CHECKIN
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
    assert 0 <= hello[0].t - (rx.te + 100 * MS) < TRIG_AIR + LEAD_COLD and len(hello) == 31
    assert all(a.flags == pl.F_RFLAGS | pl.F_CONTACT | pl.F_ACKWIN and a.m['rssi'] == -70 for a in hello)
    back = [a for a in s.all() if a.t > rx.te and a.mode == M_SNIFF][0]
    assert back.t == rx.te + 3100 * MS + CHECKIN_WIN  # edge + 100 ms + first-link timeout, then the check-in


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
    # That slot's heartbeat is the check-in: a reply window out of turn and the status tail with
    # CHECKIN; unanswered, the probe sniffs at the end of the window.
    checkin = s.tx()[-1]
    assert checkin.t == expect and checkin.type == pl.HEARTBEAT and checkin.win == 3000 and checkin.flags & pl.F_ACKWIN
    assert checkin.m['tail']['pflags'] == pl.P_CHECKIN | pl.P_RXQ and pl.airtime(checkin.tx) == TAIL_HB_AIR
    assert to_sniff.t == checkin.te == expect + LEAD_COLD + TAIL_HB_AIR + 3000
    assert s.tx()[-2].t == expect - 100 * MS and not s.tx()[-2].m['has_tail']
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
              pl.wake(ID),  # sent blind, not a reply: does not link (see test_wake_in_reply_window)
              pl.frame(pl.DIRECTIVE, ID, 0, [1]),  # DIRECTIVE below its 2-byte minimum
              pl.directive(OTHER, 0, 1, pl.D_AWAKE, b'\x05')]  # for another probe
    for f in frames:
        s = new_sim()
        s.boot()
        s.run(5 * S, acker(frame=f))
        assert all(a.ev == EV_RX_FRAME for a in s.acts if a.kind == TX_A and a.win), f.hex()
        assert not any(a.flags & pl.F_LINKED for a in s.tx()), f.hex()
        checkin = s.tx(pl.HELLO)[-1]  # the 31st HELLO at 3 s, answered by the same frame: sniff after it
        assert checkin.t == 3 * S and checkin.m['tail']['pflags'] & pl.P_CHECKIN, f.hex()
        assert [a for a in s.all() if a.mode == M_SNIFF][0].t == checkin.te, f.hex()
        assert not s.tx(pl.OTA_RESULT, pl.OTA_REQ) and s.u('dir_state') == 0 and not s.u('awake_on')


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
    slot = -(-(last_ack + 30 * S) // (100 * MS)) * 100 * MS
    checkin = wins[-1]  # a WAKE in the check-in window is no answer either
    assert checkin.t == slot and checkin.m['tail']['pflags'] == pl.P_CHECKIN | pl.P_RXQ and to_sniff.t == checkin.te
    assert not s.u('linked')
    # A trial image that hears only WAKEs is not confirmed and resets at 120 s.
    s = new_sim(image=trial_image())
    s.boot()
    assert s.run(200 * S, waker) == 2 and s.reboot_t == 120 * S
    assert [a.rx_type for a in s.acts if a.kind == TX_A and a.win] == [pl.WAKE] * 31  # 30 HELLOs and the check-in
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


SCHED_HOT, SCHED_COLD = 800, 2600  # the CC1310 platform's TX_SCHED_HOT_US / TX_SCHED_COLD_US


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
    # That slot's CONTACT heartbeat is the check-in (a reply window, no tail while closed);
    # unanswered, the probe sniffs at the end of its window.
    slot = G + -(-(last_ack + 5 * S - G) // (100 * MS)) * 100 * MS
    n = (slot - G) // (100 * MS)
    hbs = s.tx(pl.HEARTBEAT, since=G)
    assert len(hbs) == n and not any(a.bits & B_IRQ for a in s.all() if a.t >= to_sniff.t)
    assert hbs[-1].win == 3000 and hbs[-1].flags & pl.F_CONTACT and not hbs[-1].m['has_tail'] and 0 <= hbs[-1].t - slot <= IRQ
    assert to_sniff.t == hbs[-1].te and not s.u('linked') and s.u('trig') == 1, (to_sniff.t, slot)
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
    assert len(hello) == 31 and not s.tx(pl.HEARTBEAT)
    assert all(a.flags == pl.F_RFLAGS | pl.F_CONTACT | pl.F_ACKWIN for a in hello)
    assert [a.t for a in hello] == [k * 100 * MS for k in range(1, 32)]
    back = [a for a in s.all() if a.mode == M_SNIFF][0]
    assert back.t == 3100 * MS + CHECKIN_WIN  # edge + 100 ms + first-link timeout, then the check-in HELLO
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
    # No station: sniff at 3 s (after the check-in), reset exactly 120 s after boot (sniff sleep
    # is cut short).
    s = new_sim(base, image=trial_image())
    s.boot()
    assert s.run(200 * S) == 2 and s.reboot_t == 120 * S and s.u('trial')
    assert [a.t for a in s.acts if a.kind == RX_A] == [63 * S + CHECKIN_WIN]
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


# ---- Deferred and never-confirm trials (the platform's BOARD_TRIAL_CONFIRM_S / _EXPIRE_S) ---------
TRIAL_T, TRIAL_E, TRIAL_HOLD = 300 * S, 600 * S, 60 * S


def trial_cfg(s, defer=TRIAL_T, never=False, expire=TRIAL_E, hold=TRIAL_HOLD):
    """As the platform maps it: T -> confirm from T, expire at T + 120 s; NEVER -> expire at E."""
    s.cfg(CFG_TRIAL_DEFER, TRIAL_NEVER if never else defer)
    s.cfg(CFG_TRIAL_CONFIRM, expire if never else defer + 120 * S)
    s.cfg(CFG_TRIAL_HOLD, hold)


def deferred_sim(base=0, failing=False, slot=0, image=None, **kw):
    s = new_sim(base, image=image or trial_image(slot), slot=slot)
    trial_cfg(s, **kw)
    if failing:
        s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[slot] + pl.OFF_CONFIRMED)
    s.boot(slot)
    return s


def confirmed_word(s, slot=0):
    return s.flash(pl.SLOT_BASE[slot] + pl.OFF_CONFIRMED, 4)


def test_trial_deferred(base):
    """Deferred confirmation (T = 300 s): the replies before T link and refresh but do not confirm
    (no flash write, TRIAL in every frame; CONFIG, OTA_OFFER BUSY; an AWAKE does not confirm); the
    first reply from T confirms (header written), and the confirmed image never resets."""
    s = deferred_sim(base)
    s.run(100 * S, acker())
    assert s.u('trial') and s.u('linked') and s.stat(2) == 0
    w = send(s, dirf(pl.D_AWAKE, b'\x00', 3))
    assert dir_state(s) == (3, pl.D_AWAKE, pl.DR_APPLIED, 0) and s.u('trial') and w.flags & pl.F_TRIAL
    send(s, dirf(pl.D_CONFIG, BLK, 4))
    assert dir_state(s)[1:3] == (pl.D_CONFIG, pl.DR_BUSY) and s.u('cfg_id') == 0
    st = OtaStation(new_image(slot=1))
    s.run(s.now() + 2 * S, st)
    assert st.offers == 1 and results(s)[-3:] == [(pl.OTA_BUSY, V2)] * 3 and not s.tx(pl.OTA_REQ)
    s.run(TRIAL_T + 2 * S, acker())
    conf = [a for a in s.tx() if a.ev == EV_RX_FRAME and a.te >= TRIAL_T][0]
    assert TRIAL_T <= conf.te <= TRIAL_T + 500 * MS and conf.flags & pl.F_TRIAL, conf
    assert all(a.flags & pl.F_TRIAL for a in s.tx() if a.t <= conf.t)
    assert all(not a.flags & pl.F_TRIAL for a in s.tx(since=conf.te))
    assert not s.u('trial') and s.stat(2) == 1 and confirmed_word(s) == b'\0' * 4
    assert s.ff(1000 * S, acker()) == 0 and s.reboot_t is None and s.u('linked')
    s.check_clock()


def test_trial_deferred_expiry():
    """T = 300 s, expiry 420 s: without a reply from T the image resets at exactly 420 s (trial
    expiry, unconfirmed); a reply at 419.9 s still confirms, one after 420 s (a closure keeps the
    probe up) does not, nor one heard in the step that crosses the expiry (its window opened
    before it); SLEEP before T sniffs without confirming (reset at 420 s), SLEEP as the first reply
    from T confirms; a failing write is tried 3 times from T; a WAKE at 350 s confirms at the reply
    that follows."""
    s = deferred_sim()
    station = acker()
    assert s.run(600 * S, lambda sim, a: station(sim, a) if a.t < 290 * S else None) == 2
    assert s.reboot_t == 420 * S and s.u('reboot_cause') == REBOOT_TRIAL and s.u('trial') and s.stat(2) == 0
    assert s.acts[-1].kind == SLEEP_A and s.acts[-1].wake == s.clock(420 * S)  # from sniff: the sleep cut short
    assert confirmed_word(s) == b'\xff' * 4

    def awake_then(t_reply):  # an AWAKE (no confirmation before T) keeps the probe up, unlinked; ACKs from t_reply
        def station(sim, a):
            if a.t < 1 * S:
                return 600, dirf(pl.D_AWAKE, bytes([180]), 1), -50
            return (600, pl.ack(ID), -50) if a.t >= t_reply else None
        return station
    s = deferred_sim()
    s.run(450 * S, awake_then(419_850 * MS))
    w = [a for a in s.tx() if a.ev == EV_RX_FRAME and a.t > 1 * S][0]
    assert 419_850 * MS <= w.t and w.te < 420 * S and not s.u('trial') and s.stat(2) == 1 and s.reboot_t is None
    # A closure across the expiry keeps the probe up past it: a reply at 420.5 s does not confirm.
    s = deferred_sim()
    s.run(419 * S, awake_then(420_500 * MS))
    s.edge(419_500 * MS + 37, 425 * S)
    assert s.run(440 * S, awake_then(420_500 * MS)) == 2
    got = [a for a in s.tx() if a.ev == EV_RX_FRAME and a.t > 1 * S]
    assert got and got[0].te > 420 * S and s.u('trial') and s.stat(2) == 0 and s.u('reboot_cause') == REBOOT_TRIAL
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and s.reboot_t == rel[2].te
    # The expiry inside a reply window: the reply comes in the very step that crosses it, before the trial block
    # latches the expiry, so only the end of the confirmation span keeps it from confirming; the step resets.
    s = deferred_sim()
    s.run(419 * S, awake_then(10**13))
    w = [a for a in s.tx(pl.HELLO) if a.win][-1]  # a HELLO slot of the AWAKE: TX end = window end - 3 ms
    assert w.ev == EV_RX_TIMEOUT and w.te - w.win > 418 * S
    exp = w.te - w.win + 1000  # 1 ms into its window; the ACK (600 us after the frame) ends 3.64 ms into it
    s = new_sim(image=trial_image())
    trial_cfg(s)
    s.cfg(CFG_TRIAL_CONFIRM, exp)
    s.boot()
    station = awake_then(10**13)
    assert s.run(450 * S, lambda sim, a: (600, pl.ack(ID), -50) if a.ts == w.ts else station(sim, a)) == 2
    got = [a for a in s.tx() if a.ev == EV_RX_FRAME and a.t > 1 * S]
    assert len(got) == 1 and got[0].ts == w.ts and got[0].t < exp < got[0].te, (got, exp)  # issued before, heard after
    assert s.reboot_t == got[0].te and s.u('reboot_cause') == REBOOT_TRIAL and s.u('trial') and s.stat(2) == 0
    assert confirmed_word(s) == b'\xff' * 4

    def sleeper(t_sleep, quiet_from):  # ACKs until quiet_from, then SLEEP from t_sleep (a reply: it confirms only from T)
        ack = acker()
        return lambda sim, a: (500, pl.sleep(ID), -50) if a.t >= t_sleep else ack(sim, a) if a.t < quiet_from else None
    # SLEEP at 100 s (before T): sniff, nothing written, the reset at exactly 420 s from sniff.
    s = deferred_sim()
    assert s.run(600 * S, sleeper(100 * S, 100 * S)) == 2 and s.reboot_t == 420 * S and s.u('reboot_cause') == REBOOT_TRIAL
    w = [a for a in s.tx() if a.rx_type == pl.SLEEP]
    assert len(w) == 1 and 100 * S <= w[0].t <= 100_500 * MS and not s.tx(since=w[0].te), w
    assert s.u('trial') and s.stat(2) == 0 and confirmed_word(s) == b'\xff' * 4
    assert s.acts[-1].kind == SLEEP_A and s.acts[-1].wake == s.clock(420 * S)
    # SLEEP at 310 s, the first reply from T (silent from 290 s, still linked): it confirms, then sniff; no reset.
    s = deferred_sim()
    assert s.run(600 * S, sleeper(310 * S, 290 * S)) == 0 and s.reboot_t is None
    w = [a for a in s.tx() if a.rx_type == pl.SLEEP]
    assert len(w) == 1 and 310 * S <= w[0].t <= 310_500 * MS and not s.tx(since=w[0].te), w
    assert not s.u('trial') and s.stat(2) == 1 and confirmed_word(s) == b'\0' * 4 and s.u('mode') == M_SNIFF
    assert all(a.flags & pl.F_TRIAL for a in s.tx())  # the SLEEP's own frame still flagged TRIAL
    # A write that fails: 3 tries from T (at the replies), then the expiry while linked.
    s = deferred_sim(failing=True)
    assert s.run(600 * S, acker()) == 2 and s.reboot_t == 420 * S and s.stat(2) == 3 and s.u('trial')
    tries = [a for a in s.tx() if a.ev == EV_RX_FRAME and a.te >= TRIAL_T][:3]
    assert tries[0].te < TRIAL_T + 500 * MS and s.tx()[-1].flags & pl.F_TRIAL
    # Linked until 200 s, sniff, a WAKE at 350 s: the reply after it confirms.
    s = deferred_sim()
    station = acker()
    s.run(340 * S, lambda sim, a: station(sim, a) if a.t < 200 * S else None)
    assert s.u('mode') == M_SNIFF and s.u('trial') and s.stat(2) == 0
    nxt = [a for a in s.all() if a.mode == M_SNIFF][0].t + 60 * S  # the sniff windows: every 60 s from the entry
    while nxt < 345 * S:
        nxt += 60 * S
    s.cycle(nxt - 2 * S + 777, nxt + S, 2880 + 3500, pl.wake(ID))
    s.run(nxt + 2 * S, acker())
    rx = [a for a in s.acts if a.kind == RX_A][-1]
    assert rx.t == nxt < 420 * S and rx.ev == EV_RX_FRAME and not s.u('trial') and s.stat(2) == 1 and s.u('linked')


def test_trial_never(base):
    """Never-confirm trial (E = 600 s): linked the whole time it writes nothing, sends TRIAL in
    every frame and resets at exactly 600 s (trial end); without a station it resets at 600 s from
    sniff."""
    s = deferred_sim(base, never=True)
    assert s.ff(500 * S, acker()) == 0 and s.u('trial') and s.u('linked')
    assert s.run(700 * S, acker()) == 2 and s.reboot_t == TRIAL_E and s.u('reboot_cause') == REBOOT_TRIAL_END
    assert s.stat(2) == 0 and confirmed_word(s) == b'\xff' * 4 and all(a.flags & pl.F_TRIAL for a in s.tx())
    s = deferred_sim(base, never=True)
    assert s.run(700 * S) == 2 and s.reboot_t == TRIAL_E and s.u('reboot_cause') == REBOOT_TRIAL_END
    assert s.acts[-1].kind == SLEEP_A and s.acts[-1].wake == s.clock(TRIAL_E) and s.stat(2) == 0
    s.check_clock()


def test_trial_hold():
    """The reset after the expiry waits for a closure and its RELEASED repeats, at most
    trial_hold_us (60 s): a closure released within it delays the reset until the last RELEASED
    (trial expiry / trial end); one held longer is cut at the latch + 60 s (trial cut). With
    trial_hold_us 0 (the default) the wait has no limit."""
    for never, cause in ((False, REBOOT_TRIAL), (True, REBOOT_TRIAL_END)):
        exp = TRIAL_E if never else TRIAL_T + 120 * S
        s = deferred_sim(never=never, failing=True)
        s.ff(exp - 1 * S, acker())
        s.edge(exp - 500 * MS + 37, exp + 30 * S)
        assert s.run(exp + 40 * S, acker()) == 2
        rel = s.tx(pl.RELEASED)
        assert len(rel) == 3 and s.reboot_t == rel[2].te and s.u('reboot_cause') == cause, (never, s.reboot_t)
        s = deferred_sim(never=never, failing=True)
        s.ff(exp - 1 * S, acker())
        s.edge(exp - 500 * MS + 37, exp + 200 * S)
        assert s.run(exp + 120 * S, acker()) == 2 and s.u('reboot_cause') == REBOOT_TRIAL_CUT
        assert exp + TRIAL_HOLD <= s.reboot_t <= exp + TRIAL_HOLD + 200 * MS, (never, s.reboot_t - exp)
        assert not s.tx(pl.RELEASED) and s.tx()[-1].flags & pl.F_CONTACT and s.u('trial')  # cut mid-closure
    # trial_hold_us 0, deferred: a 100 s closure across the expiry, the reset after its release.
    s = deferred_sim(failing=True, hold=0)
    s.ff(419 * S, acker())
    s.edge(419_500 * MS + 37, 520 * S)
    assert s.run(530 * S, acker()) == 2 and s.u('reboot_cause') == REBOOT_TRIAL
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and s.reboot_t == rel[2].te > 520 * S


def test_trial_cap_rollback():
    """The bootloader's cap of 3 trial boots with images that never confirm: three trial boots,
    each ending at its expiry (deferred: T + 120 s, also with the station gone from 60 s;
    never-confirm: E, or E + 60 s with a contact stuck closed), then slot A boots NORMAL and slot B
    is rejected."""
    cases = (('deferred, no station', dict(defer=TRIAL_T), None, False, 420 * S),
             ('deferred, station gone at 60 s', dict(defer=TRIAL_T), 60 * S, False, 420 * S),
             ('never', dict(never=True), 10**12, False, TRIAL_E),
             ('never, stuck contact', dict(never=True), 10**12, True, TRIAL_E + TRIAL_HOLD))
    for name, kw, gone, stuck, life in cases:
        s = Sim()
        s.install(0, confirmed_image(0))
        s.install(1, pl.set_state(pl.make_image(1, V2, pl.body(3000, 9)), seq=2, pending=True))
        trial_cfg(s, **kw)
        t0 = s.now()
        for k in range(3):
            assert s.u('boot') == 2 | 1 << 8 | 0xFF << 16, (name, k)
            start = s.now()
            if stuck:
                s.edge(start + 2)  # closes right after the start (after the release below)
            s.boot(1, reason=6)
            station = acker()
            r = s.ff(start + life + 10 * S,
                     (lambda sim, a: station(sim, a) if sim.now() - start < gone else None) if gone else None)
            assert r == 2 and s.u('reboot_cause') in (REBOOT_TRIAL, REBOOT_TRIAL_END, REBOOT_TRIAL_CUT), (name, k, r)
            assert life <= s.reboot_t - start <= life + 200 * MS, (name, k, s.reboot_t - start)
            assert s.stat(2) == 0 and s.flash(pl.SLOT_BASE[1] + pl.OFF_CONFIRMED, 4) == b'\xff' * 4
            if stuck:
                s.edge(s.now() + 1)  # released while the bootloader runs
        assert s.u('boot') == 1 | 0 << 8 | 1 << 16, name  # B rejected, back to A
        assert s.flash(pl.SLOT_BASE[1] + pl.OFF_REJECTED, 4) == b'\0' * 4
        assert 3 * life <= s.now() - t0 <= 3 * life + 1 * S, (name, s.now() - t0)
        s.cfg(CFG_TRIAL_DEFER, 0)
        s.cfg(CFG_TRIAL_CONFIRM, 120 * S)
        s.boot(0)
        s.run(s.now() + S)
        assert s.tx(pl.HELLO)[-1].m['fw'] == V1 and not s.tx(pl.HELLO)[-1].flags & pl.F_TRIAL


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


# ---- Boot HELLO phase (probe_config_t.boot_hello_us, the platform's BOARD_BOOT_HELLO_S) ----------
HELLO_N = 130 * S


def hello_sim(base=0, n=HELLO_N, probe_id=None, jitter=None, period=None, sched=False, **kw):
    s = new_sim(base, **kw)
    s.cfg(CFG_HELLO, n)
    if jitter is not None:
        s.cfg(CFG_HELLO_JITTER, jitter)
    if period is not None:
        s.cfg(CFG_HELLO_PERIOD, period)
    if probe_id is not None:
        s.param(P_PROBE_ID, probe_id)
    if sched:
        s.param(P_SCHED_HOT, SCHED_HOT)
        s.param(P_SCHED_COLD, SCHED_COLD)
    s.boot()
    return s


def slow_gaps(s, n=HELLO_N):
    """Runs a station-less probe through the phase; the intervals of its slow HELLOs."""
    s.run(n + 1 * S)
    slow = [a.t for a in s.tx(pl.HELLO) if 3 * S <= a.t <= n]
    return [b - a for a, b in zip(slow, slow[1:])]


def test_boot_hello(base):
    """No station: the first 3 s unchanged (a HELLO every 100 ms), then a HELLO every 1 s +- 100 ms
    with its reply window, BOOT in the tail and the contact armed between them; the slot at the end
    of the phase is the one check-in, then sniff as before."""
    s = hello_sim(base)
    s.run(HELLO_N + 125 * S)
    s.check_clock()
    hellos = s.tx(pl.HELLO)
    assert [a.t for a in hellos if a.t < 3 * S] == [k * 100 * MS for k in range(30)]
    slow = [a for a in hellos if a.t >= 3 * S]
    assert slow[0].t == 3 * S and not tail_of(slow[0])['pflags'] & pl.P_CHECKIN  # the first-link slot: no check-in
    gaps = [b.t - a.t for a, b in zip(slow, slow[1:])]
    assert all(900 * MS <= g <= 1100 * MS for g in gaps[:-1]) and 0 < gaps[-1] <= 1100 * MS, gaps
    assert len(set(gaps)) > len(gaps) // 2 and 115 <= len(slow) <= 145, (len(set(gaps)), len(slow))
    for a in hellos:
        assert a.win == 3000 and a.flags & pl.F_ACKWIN and a.bits & B_ABORT and a.bits & B_IRQ and a.ev == EV_RX_TIMEOUT
        assert tail_of(a)['pflags'] & pl.P_BOOT and a.m['fw'] == V1
    assert not s.tx(pl.HEARTBEAT) and not [a for a in s.tx() if a.type != pl.HELLO]
    sleeps = [a for a in s.acts if a.kind == SLEEP_A and a.t < HELLO_N]
    assert sleeps and all(a.bits & B_IRQ and not a.bits & B_LONG and a.mode == M_ACTIVE for a in sleeps)
    lit = [a for a in slow if a.led]
    assert len(lit) >= len(slow) // 2  # the 1 Hz flash (led_due) on most of them
    ci = [a for a in hellos if tail_of(a)['pflags'] & pl.P_CHECKIN]
    assert len(ci) == 1 and ci[0] is slow[-1] and ci[0].t == HELLO_N, ci
    sniff = [a for a in s.all() if a.mode == M_SNIFF][0]
    assert sniff.t == ci[0].te == HELLO_N + CHECKIN_WIN and sniff.kind == SLEEP_A and sniff.bits == B_LONG
    assert [a.t for a in s.acts if a.kind == RX_A] == [ci[0].te + 60 * S, ci[0].te + 120 * S]
    assert s.stat(0) == 3  # battery at boot, then with the first HELLO after 60 s and after 120 s
    assert not s.u('boot_hello') and s.u('mode') == M_SNIFF
    # Deterministic per probe id, different for another one.
    assert slow_gaps(hello_sim(base)) == gaps
    assert slow_gaps(hello_sim(base, probe_id=0x12345679)) != gaps


def test_boot_hello_link():
    """A station that comes up in the phase links at the next HELLO (within 1.1 s); the first
    HEARTBEAT follows within 100 ms of the reply, then the normal cadence. The phase never comes
    back: a link loss before its end times out after 30 s (check-in, sniff); SLEEP sniffs."""
    for t0 in (5 * S, 64_300 * MS, 129_500 * MS):
        s = hello_sim()
        station = acker()
        s.run(t0 + 3 * S, lambda sim, a: station(sim, a) if a.t >= t0 else None)
        first = [a for a in s.tx(pl.HELLO) if a.t >= t0][0]
        assert first.ev == EV_RX_FRAME and first.t - t0 <= 1100 * MS and not s.tx(pl.HELLO, since=first.t + 1), t0
        hb = s.tx(pl.HEARTBEAT, since=first.t)
        assert 0 < hb[0].t - first.te <= 100 * MS, (t0, hb[0].t - first.te)
        assert all(b.t - a.t == 100 * MS for a, b in zip(hb, hb[1:])) and [a.win for a in hb[:10]] == [0, 0, 0, 0, 3000] * 2
        assert s.u('linked') and not s.u('boot_hello') and all(a.flags & pl.F_LINKED for a in hb)
    # Linked from 5 s, the station gone from 20 s: the link timeout (30 s), its check-in, sniff.
    s = hello_sim()
    station = acker()
    s.run(80 * S, lambda sim, a: station(sim, a) if 5 * S <= a.t < 20 * S else None)
    last = [a for a in s.tx() if a.ev == EV_RX_FRAME][-1].te
    first = [a for a in s.tx(pl.HELLO) if a.t >= 5 * S][0]
    assert first.ev == EV_RX_FRAME and not s.tx(pl.HELLO, since=first.t + 1)  # never back to the HELLO phase
    sniff = [a for a in s.all() if a.mode == M_SNIFF][0]
    ci = s.tx()[-1]
    assert tail_of(ci)['pflags'] == pl.P_CHECKIN | pl.P_RXQ and 30 * S <= ci.t - last <= 30 * S + 100 * MS and sniff.t == ci.te
    # SLEEP in the phase: sniff at once, nothing more sent.
    s = hello_sim()
    s.run(40 * S, lambda sim, a: (500, pl.sleep(ID), -50) if a.t >= 20 * S else None)
    w = [a for a in s.tx() if a.ev == EV_RX_FRAME][0]
    assert w.rx_type == pl.SLEEP and not s.tx(since=w.t + 1) and s.u('mode') == M_SNIFF and not s.u('boot_hello')


def test_boot_hello_contact():
    """The trip path is untouched: closures in the phase (asleep between HELLOs) give the first
    TRIGGERED exactly as closures while linked between heartbeats do, also with scheduled TX; the
    CONTACT heartbeats are HELLOs on the slow cadence, which resumes after RELEASED; a closure
    across the end of the phase moves the check-in, and its RELEASED repeats are never cut."""
    def closures(s, station=None):
        out = []
        for k in range(8):
            run_to_sleep(s, station or (lambda sim, a: None))
            T = s.now() + 1000 + 3777 * k % 50000
            s.edge(T, T + 30 * MS)
            s.run(T + 400 * MS, station)
            tr = s.tx(pl.TRIGGERED, since=T)
            out.append((tr[0].t - T, tr[0].ts - T, tr[0].m['age'], tr[0].m['burst'], len(tr)))
            assert len(s.tx(pl.RELEASED, since=T)) == 3
        return out
    for sched in (False, True):
        s = hello_sim(sched=sched)
        s.run(5 * S)
        phase = closures(s)
        assert s.u('boot_hello') and not s.u('linked')
        ref = sched_sim() if sched else linked_sim()
        assert phase == closures(ref, acker()), (phase, closures(ref, acker()))
    # A 3 s closure in the phase: CONTACT HELLOs (the first at edge + 100 ms), about 1 s apart; after
    # the release the slow cadence goes on 100 ms after the last RELEASED.
    s = hello_sim()
    s.run(10 * S)
    run_to_sleep(s, lambda sim, a: None)
    T = s.now() + 1000
    s.edge(T, T + 3 * S)
    s.run(T + 8 * S)
    contact = [a for a in s.tx(since=T) if a.flags & pl.F_CONTACT and a.type != pl.TRIGGERED]
    assert contact and all(a.type == pl.HELLO for a in contact) and contact[0].t == T + 100 * MS
    assert all(900 * MS <= b.t - a.t <= 1100 * MS for a, b in zip(contact, contact[1:]))
    rel = s.tx(pl.RELEASED, since=T)
    after = s.tx(pl.HELLO, since=rel[-1].te)
    assert len(rel) == 3 and after[0].t == rel[-1].t + 100 * MS and 900 * MS <= after[1].t - after[0].t <= 1100 * MS
    # A closure across the end of the phase: the check-in moves to edge + 3.1 s, RELEASED first.
    s = hello_sim()
    T = HELLO_N - 1500 * MS + 37
    s.edge(T, T + 2 * S)
    s.run(HELLO_N + 10 * S)
    rel = s.tx(pl.RELEASED)
    ci = [a for a in s.tx(pl.HELLO) if tail_of(a)['pflags'] & pl.P_CHECKIN]
    assert len(rel) == 3 and len(ci) == 1 and rel[-1].te < ci[0].t and T + 3100 * MS <= ci[0].t <= T + 3100 * MS + 100 * MS
    assert [a for a in s.all() if a.mode == M_SNIFF][0].t == ci[0].te


def test_boot_hello_latch():
    """The phase is latched off: a WAKE 40 minutes later starts no phase; boot_hello_us up to the
    3 s first-link time and 0 change nothing; without jitter the slots are exactly 1 s apart and
    the last is clamped to the end of the phase."""
    s = hello_sim()
    s.ff(40 * 60 * S)
    t = (40 * 60 * S - HELLO_N - CHECKIN_WIN) // (60 * S) * 60 * S + HELLO_N + CHECKIN_WIN + 60 * S  # a sniff window
    s.cycle(t - 2 * S + 777, t + S, 2880 + 3500, pl.wake(ID))
    s.run(t + 5 * S)
    rx = [a for a in s.acts if a.kind == RX_A and a.ev == EV_RX_FRAME][-1]
    hellos = s.tx(pl.HELLO, since=rx.t)
    assert [a.t - hellos[0].t for a in hellos] == [k * 100 * MS for k in range(31)] and hellos[0].t == rx.te
    assert tail_of(hellos[-1])['pflags'] & pl.P_CHECKIN and not s.u('boot_hello')
    assert [a for a in s.all() if a.t > rx.t and a.mode == M_SNIFF][0].t == hellos[-1].te

    def log(s):
        return [(a.t, a.kind, a.tx, a.wake, a.win, a.bits, a.ev, a.te) for a in s.acts]

    def run(s):
        s.edge(1234 * MS, 1300 * MS)
        s.run(200 * S)
        return log(s)
    s = new_sim()
    s.boot()
    ref = run(s)
    for n in (S, 2500 * MS, 3 * S):
        assert run(hello_sim(n=n)) == ref, n
    assert run(hello_sim(n=0, period=500 * MS, jitter=0)) == ref
    s = hello_sim(n=10_500 * MS, jitter=0)
    s.run(20 * S)
    assert [a.t for a in s.tx(pl.HELLO) if a.t >= 3 * S] == [k * S for k in range(3, 11)] + [10_500 * MS]
    assert tail_of(s.tx(pl.HELLO)[-1])['pflags'] & pl.P_CHECKIN


def test_boot_hello_trial():
    """A trial image (confirmed at the first reply, no station) resets at exactly 120 s inside the
    phase: its slots never pass the trial expiry."""
    s = hello_sim(image=trial_image())
    assert s.run(200 * S) == 2 and s.reboot_t == 120 * S and s.u('reboot_cause') == REBOOT_TRIAL
    assert s.u('boot_hello') and len(s.tx(pl.HELLO)) > 100 and s.stat(2) == 0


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
    defaults = [s.u('get_cfg', i) for i in range(25)]
    # ... then the boot HELLO phase (off, 1 s period, 100 ms jitter) and the trial confirmation at the
    # first reply with an unbounded closure wait (the platform sets other values).
    assert defaults == [100000, 5, 3000, 6000, 60 * S, 12000, 3 * S, 30 * S, 5, 20000, 0, 2000, 3,
                        120 * S, S, 200000, 60 * S, 20, 200000, SERVICE_BLINK, 0, S, 100000, 0, 0]
    # The shared parameter table (LinkProtocol.h) agrees with this mirror and with
    # probe_default_config(): default x scale is the compiled value of every remote field.
    for i, (name, unit, d, lo, hi, zok, scale, word) in enumerate(pl.CFG):
        assert [s.u('cfg_field', i, k) for k in range(5)] == [d, lo, hi, int(zok), scale], name
        assert d * scale == defaults[word], name
    assert s.u('cfg_field', len(pl.CFG), 0) == 0xDEADBEEF
    remote = {c[7] for c in pl.CFG}
    assert remote == {7, 8, 11, 12, 14, 15, 16, 18, 19}  # never heartbeat, windows, sniff, first-link, slow, trial, OTA


# ---- Protocol 4: status tail, check-in, remote parameters, directives ---------------------------
def tail_of(a):
    return a.m['tail'] if a.m and a.m['has_tail'] else None


def cfg_words(s):
    return [s.u('cfg_word', i) for i in range(20)]


def send(s, f, delay=600):
    """Steps to the next reply window, answers it with frame f (None: no answer) and executes it;
    returns the window's action (its frame carries the status tail, if any)."""
    while not (s.pending().kind == TX_A and s.pending().win):
        assert s.step() == 0
    t = s.pending().t
    s.step((lambda sim, a: (delay, f, -50)) if f else None)
    return [a for a in s.acts if a.kind == TX_A and a.t == t][-1]


def step_until(s, cond, station=None, limit=100000):
    for _ in range(limit):
        if cond(s.pending()):
            return s.pending()
        s.step(station or acker())
    raise AssertionError('condition not reached')


def dirf(op, args=b'', dir_id=1, target=ID):
    return pl.directive(target, 0, dir_id, op, args)


def dir_state(s):
    v = s.u('dir_state')
    return v & 0xFF, v >> 12 & 15, v >> 8 & 15, v >> 16 & 0xFF  # dir_id, op, result, det


BLK = pl.cfg_block(link_timeout=60, trigger_burst=3, release_debounce=5, release_repeats=1, led_period=500)


def test_tail_hello():
    s = new_sim()
    s.boot()
    s.run(50 * MS)
    h = s.tx(pl.HELLO)[0]
    t = tail_of(h)
    assert h.tx[0] == 27 and h.m['proto'] == 6 and t and pl.airtime(h.tx) == HELLO_AIR
    assert (t['layout'], t['cfg_id'], t['cfg_state'], t['pflags'], t['dir_id'], t['dir_res'], t['dir_det']) == \
        (1, 0, 0, pl.P_BOOT | pl.P_RXQ, 0, 0, 0)
    s = new_sim()
    s.call('sim_mode', 1, pl.DR_APPLIED)  # a rig image: the contact simulator is there
    s.boot()
    s.run(50 * MS)
    assert tail_of(s.tx(pl.HELLO)[0])['pflags'] == pl.P_BOOT | pl.P_SIM | pl.P_RXQ
    # Linked: plain heartbeats, also those with a reply window (no report pending).
    s = linked_sim()
    s.run(5 * S, acker())
    hbs = s.tx(pl.HEARTBEAT)
    assert len([a for a in hbs if a.win]) >= 8 and all(not a.m['has_tail'] and a.tx[0] == 13 for a in hbs)
    # SLEEP, then a WAKE: the HELLO after it has no BOOT (the probe has heard the station since reset).
    send(s, pl.sleep(ID))
    t0 = s.now()
    s.cycle(t0 + 50 * S, t0 + 70 * S, 6380, pl.wake(ID))
    s.run(t0 + 62 * S)
    h = s.tx(pl.HELLO, since=t0)[0]
    assert tail_of(h)['pflags'] == pl.P_RXQ and tail_of(h)['cfg_id'] == 0


def test_config_apply():
    s = linked_sim()
    win = send(s, dirf(pl.D_CONFIG, BLK, 7))
    t_apply = win.te
    assert cfg_words(s) == [100000, 5, 3000, 6000, 60 * S, 12000, 3 * S, 60 * S, 3, 20000, 0, 5000, 1,
                            120 * S, 500 * MS, 200000, 60 * S, 20, 200000, SERVICE_BLINK]  # the rest: defaults
    assert s.u('cfg_id') == pl.cfg_id(BLK) and s.u('cfg_state') == pl.SRC_PROBATION
    assert dir_state(s) == (7, pl.D_CONFIG, pl.DR_APPLIED, 0)
    # The next heartbeat, 100 ms later, opens a window out of turn and carries the result.
    s.run(t_apply + 150 * MS, acker())
    nxt = s.tx(pl.HEARTBEAT, since=t_apply)[0]
    t = tail_of(nxt)
    assert nxt.t == win.t + 100 * MS and nxt.win == 3000 and nxt.flags & pl.F_ACKWIN and pl.airtime(nxt.tx) == TAIL_HB_AIR
    assert t['src'] == pl.SRC_PROBATION and t['cfg_id'] == pl.cfg_id(BLK) and (t['dir_id'], t['op'], t['res']) == \
        (7, pl.D_CONFIG, pl.DR_APPLIED)
    # The station's reply to it delivered the report: windows are plain again, on a cadence
    # restarted by the forced one.
    s.run(t_apply + 3 * S, acker())
    later = s.tx(pl.HEARTBEAT, since=nxt.te)
    assert [a.win for a in later[:10]] == [0, 0, 0, 0, 3000] * 2 and all(not a.m['has_tail'] for a in later)
    # The pushed values act: a closure sends 3 TRIGGERED, the release is debounced 5 ms and sent
    # once; the LED flashes every 500 ms.
    lit = [a.t for a in later if a.led]
    assert len(lit) >= 4 and all(b - a == 500 * MS for a, b in zip(lit, lit[1:])), lit
    run_to_sleep(s)
    T = s.now() + 1000
    s.edge(T, T + 300 * MS)
    s.run(T + 500 * MS, acker())
    tr, rel = s.tx(pl.TRIGGERED, since=T), s.tx(pl.RELEASED, since=T)
    assert len(tr) == 3 and tr[0].t == T + IRQ and len(rel) == 1 and rel[0].t == T + 300 * MS + 5000
    assert t_apply + 10 * S > s.now()  # all of this on probation
    # A field left at 0xFFFF keeps this probe's own compiled default, not the station's idea of it.
    s = new_sim()
    s.cfg(CFG_LINK_TIMEOUT, 40 * S)
    s.boot()
    s.run(2050 * MS, acker())
    send(s, dirf(pl.D_CONFIG, pl.cfg_block(trigger_burst=3), 2))
    assert s.u('cfg_word', CFG_LINK_TIMEOUT) == 40 * S and s.u('cfg_word', 8) == 3
    send(s, dirf(pl.D_DEFAULTS, b'', 3))
    assert s.u('cfg_word', CFG_LINK_TIMEOUT) == 40 * S and s.u('cfg_word', 8) == 5 and s.u('cfg_id') == 0


def test_config_refused():
    s = linked_sim()
    n = 0
    for i, (name, unit, d, lo, hi, zok, scale, word) in enumerate(pl.CFG):
        for v in sorted({lo - 1, hi + 1} | ({0} if not zok else set())):
            if v == 0 and zok:
                continue
            n += 1
            send(s, dirf(pl.D_CONFIG, pl.cfg_block(**{name: v}), n % 250 + 1))
            assert dir_state(s) == (n % 250 + 1, pl.D_CONFIG, pl.DR_RANGE, i), (name, v, dir_state(s))
            assert s.u('cfg_id') == 0 and cfg_words(s) == [s.u('get_cfg', k) for k in range(20)], (name, v)
    # The whole block is checked before anything changes: a bad last field keeps fields 0..7.
    bad_last = pl.cfg_block(link_timeout=60, trigger_burst=2, release_debounce=4, release_repeats=2, led_period=300,
                            led_closed_period=150, battery_period=20, service_blink_period=150, service_blink_time=5)
    send(s, dirf(pl.D_CONFIG, bad_last, 200))
    assert dir_state(s) == (200, pl.D_CONFIG, pl.DR_RANGE, 8) and s.u('cfg_id') == 0
    assert cfg_words(s) == [s.u('get_cfg', k) for k in range(20)]
    send(s, dirf(pl.D_CONFIG, pl.cfg_block(layout=2, trigger_burst=3), 201))
    assert dir_state(s) == (201, pl.D_CONFIG, pl.DR_UNSUPPORTED, pl.DU_LAYOUT)
    send(s, dirf(pl.D_CONFIG, pl.cfg_block(trigger_burst=3)[:19], 202))
    assert dir_state(s) == (202, pl.D_CONFIG, pl.DR_FORMAT, 0) and s.u('cfg_id') == 0
    long_blk = pl.cfg_block(trigger_burst=3) + b'\x11\x22\x33\x44\x55'  # appended bytes: ignored
    send(s, dirf(pl.D_CONFIG, long_blk, 203))
    assert dir_state(s) == (203, pl.D_CONFIG, pl.DR_APPLIED, 0) and s.u('cfg_id') == pl.cfg_id(long_blk[:20])
    send(s, dirf(9, b'', 204))
    assert dir_state(s) == (204, 9, pl.DR_UNSUPPORTED, pl.DU_OP)
    assert s.u('linked') and n == 23


def contact_window(s, T):
    """Closes the contact at T and steps to the first CONTACT heartbeat with a reply window."""
    s.edge(T)
    return step_until(s, lambda a: a.kind == TX_A and a.win and a.flags & pl.F_CONTACT)


def test_config_busy():
    def busy(s, ops=((pl.D_CONFIG, BLK), (pl.D_DEFAULTS, b''), (pl.D_SIM, b'\x03'))):
        for k, (op, args) in enumerate(ops):
            before = cfg_words(s), s.u('cfg_id')
            win = send(s, dirf(op, args, 50 + k))
            assert dir_state(s)[1:3] == (op, pl.DR_BUSY), (op, dir_state(s))
            assert (cfg_words(s), s.u('cfg_id')) == before and s.u('sim_calls') == 0
        return win
    # In the window of a CONTACT heartbeat (contact closed); AWAKE and RESET are taken anyway.
    s = new_sim()
    s.call('sim_mode', 1, pl.DR_APPLIED)
    s.boot()
    s.run(2050 * MS, acker())
    contact_window(s, s.now() + 1000)
    busy(s)
    send(s, dirf(pl.D_AWAKE, b'\x02', 60))
    assert dir_state(s)[1:3] == (pl.D_AWAKE, pl.DR_APPLIED) and s.u('awake_on')
    send(s, dirf(pl.D_RESET, b'', 61))
    assert dir_state(s)[1:3] == (pl.D_RESET, pl.DR_ACCEPTED) and not s.reboot_t
    busy(s)  # reboot pending (and the contact still closed)
    send(s, dirf(pl.D_AWAKE, b'\x02', 62))
    assert dir_state(s)[1:3] == (pl.D_AWAKE, pl.DR_BUSY)
    # Chatter after a closure: the release is not debounced, edges arrive in the RX event of the
    # reply itself (the unsettled CONTACT heartbeats are not aborted): BUSY.
    s = linked_sim()
    G = s.now() + 1000
    s.chatter(G, G + 4 * S, 1900, 10)
    s.run(G + 1 * S, acker())
    w = busy(s)
    assert w.flags & pl.F_CONTACT and not w.bits & B_ABORT
    # OTA mode: BUSY, and the window counts as a miss of the transfer (the offset is asked again).
    st = OtaStation(new_image(), after=lambda sim, a, n: dirf(pl.D_CONFIG, BLK, 70) if n == 4 else None)
    s = run_ota(st, until=1 * S)
    assert st.reqs[3] == st.reqs[4] and dir_state(s)[1:3] == (pl.D_CONFIG, pl.DR_BUSY) and s.u('cfg_id') == 0
    # A trial image whose confirmation cannot be written stays a trial: BUSY.
    s = new_sim(image=trial_image())
    s.param(P_PROG_FAIL_ADDR, pl.SLOT_BASE[0] + pl.OFF_CONFIRMED)
    s.boot()
    s.run(2 * S, acker())
    assert s.u('trial')
    busy(s, ops=((pl.D_CONFIG, BLK), (pl.D_DEFAULTS, b'')))


def test_config_same():
    s = linked_sim()
    win = send(s, dirf(pl.D_CONFIG, BLK, 1))
    t0 = win.te
    s.run(t0 + 6 * S, acker())
    send(s, dirf(pl.D_CONFIG, BLK, 2))  # the active block again: APPLIED, no new probation
    assert dir_state(s) == (2, pl.D_CONFIG, pl.DR_APPLIED, 0) and s.u('cfg_state') == pl.SRC_PROBATION
    s.run(t0 + 10 * S + 600 * MS, acker())
    assert s.u('cfg_state') == pl.SRC_CONFIRMED  # at the first reply 10 s after the first apply


def test_config_probation():
    s = linked_sim()
    win = send(s, dirf(pl.D_CONFIG, pl.cfg_block(link_timeout=300), 4))
    t0 = win.te
    s.run(t0 + 9900 * MS, acker())
    assert s.u('cfg_state') == pl.SRC_PROBATION
    assert not any(tail_of(a) and tail_of(a)['src'] == pl.SRC_CONFIRMED for a in s.tx())
    s.run(t0 + 12 * S, acker())
    assert s.u('cfg_state') == pl.SRC_CONFIRMED
    wins = [a for a in s.tx(pl.HEARTBEAT, since=t0 + 10 * S) if a.win]
    first_reply = wins[0]  # the first reply at least 10 s after the apply confirms the set
    conf = wins[1]         # ... and the next regular window (no forced one) reports it
    assert conf.t == first_reply.t + 500 * MS and tail_of(conf)['src'] == pl.SRC_CONFIRMED and not tail_of(first_reply)
    assert not [a for a in s.tx(pl.HEARTBEAT, since=first_reply.te) if a.win and a.t < conf.t]
    # On probation the link timeout is capped at the compiled 30 s; confirmed it is 300 s.
    for confirm, limit in ((False, 30 * S), (True, 300 * S)):
        s = linked_sim()
        win = send(s, dirf(pl.D_CONFIG, pl.cfg_block(link_timeout=300), 4))
        if confirm:
            s.run(win.te + 10500 * MS, acker())
        last = [a for a in s.acts if a.kind == TX_A and a.win and a.ev == EV_RX_FRAME][-1].te
        s.ff(last + limit - 200 * MS)
        assert s.u('linked') and s.u('mode') == M_ACTIVE, (confirm, limit)
        s.run(last + limit + 200 * MS)
        ci = [a for a in s.tx(pl.HEARTBEAT) if tail_of(a) and tail_of(a)['pflags'] & pl.P_CHECKIN]
        assert ci and 0 <= ci[0].t - (last + limit) <= 100 * MS and s.u('mode') == M_SNIFF, (confirm, limit)
        assert tail_of(ci[0])['src'] == (pl.SRC_CONFIRMED if confirm else pl.SRC_PROBATION)


def test_config_revert():
    def silent_after_apply(confirm):
        s = linked_sim()
        win = send(s, dirf(pl.D_CONFIG, BLK, 9))
        if confirm:
            s.run(win.te + 10500 * MS, acker())
        s.run(s.now() + (70 if confirm else 40) * S)  # the station is gone: check-in, sniff (60 s once confirmed)
        ci = [a for a in s.tx() if tail_of(a) and tail_of(a)['pflags'] & pl.P_CHECKIN]
        assert len(ci) == 1 and s.u('mode') == M_SNIFF and s.u('cfg_id') == 0
        assert cfg_words(s) == [s.u('get_cfg', k) for k in range(20)]
        return s, ci[0]
    # (a) Silent after the apply: the check-in still shows the set on probation; sniff reverts it
    # with LINK_LOST, which the HELLO after the next WAKE reports.
    s, ci = silent_after_apply(False)
    assert tail_of(ci)['src'] == pl.SRC_PROBATION and ci.t - s.acts[0].t <= 33 * S
    assert s.u('cfg_state') == pl.SRC_DEFAULTS | pl.RV_LINK_LOST << 2
    t0 = s.now()
    s.cycle(t0, t0 + 65 * S, 6380, pl.wake(ID))
    s.run(t0 + 62 * S)
    h = s.tx(pl.HELLO, since=t0)[0]
    assert tail_of(h)['src'] == pl.SRC_DEFAULTS and tail_of(h)['reason'] == pl.RV_LINK_LOST and tail_of(h)['cfg_id'] == 0
    # (b) Confirmed, then silent: LINK_TIMEOUT.
    s, ci = silent_after_apply(True)
    assert tail_of(ci)['src'] == pl.SRC_CONFIRMED and s.u('cfg_state') == pl.RV_LINK_TIMEOUT << 2
    # (c) SLEEP on probation: reason SLEEP, sniff at once, no check-in frame.
    s = linked_sim()
    send(s, dirf(pl.D_CONFIG, BLK, 9))
    win = send(s, pl.sleep(ID))
    assert s.u('mode') == M_SNIFF and s.u('cfg_state') == pl.RV_SLEEP << 2 and s.u('cfg_id') == 0
    s.run(win.te + 65 * S)  # (send() stops after the window: run on, through the first sniff windows)
    assert not s.tx(since=win.te + 1) and [a.t - win.te for a in s.acts if a.kind == RX_A] == [60 * S]
    # (d) DEFAULTS op: id 0, reason DEFAULTS, the link timeout from the defaults again.
    s = linked_sim()
    send(s, dirf(pl.D_CONFIG, BLK, 9))
    send(s, dirf(pl.D_DEFAULTS, b'', 10))
    assert s.u('cfg_id') == 0 and s.u('cfg_state') == pl.RV_DEFAULTS << 2 and dir_state(s) == (10, pl.D_DEFAULTS, pl.DR_APPLIED, 0)
    assert cfg_words(s) == [s.u('get_cfg', k) for k in range(20)]
    # (e) A new apply clears the reason.
    send(s, dirf(pl.D_CONFIG, BLK, 11))
    assert s.u('cfg_state') == pl.SRC_PROBATION
    # (f) Sniff timing is identical with and without a pushed set (never remote).
    runs = []
    for push in (False, True):
        s = linked_sim()
        if push:
            send(s, dirf(pl.D_CONFIG, pl.cfg_block(link_timeout=5, trigger_burst=2, led_period=200,
                                                   battery_period=10), 12))
        else:
            send(s, pl.ack(ID))
        s.run(s.now() + 40 * S)
        enter = [a for a in s.all() if a.mode == M_SNIFF][0]
        s.run(enter.t + 200 * S)
        rx = [(a.t - enter.t, a.win) for a in s.acts if a.kind == RX_A]
        runs.append(rx)
    assert runs[0] == runs[1] and runs[0][0] == (60 * S, 12000), runs


def test_checkin():
    def linked_then_silent(base=0):
        s = linked_sim(base)
        last = [a for a in s.acts if a.kind == TX_A and a.win and a.ev == EV_RX_FRAME][-1].te
        slot = -(-(last + 30 * S) // (100 * MS)) * 100 * MS
        s.run(slot - 50 * MS)
        return s, slot
    for base in (0, WRAP - 31 * S, WRAP - 30 * S - 2050 * MS):
        # Link timeout: exactly one extra frame (the slot's heartbeat with a window and CHECKIN)
        # and one 3 ms window, then sniff.
        s, slot = linked_then_silent(base)
        n0 = len(s.tx())
        s.run(slot + 1 * S)
        new = s.tx()[n0:]
        assert len(new) == 1 and new[0].t == slot and new[0].win == 3000 and tail_of(new[0])['pflags'] == pl.P_CHECKIN | pl.P_RXQ
        assert [a for a in s.all() if a.mode == M_SNIFF][0].t == new[0].te
        s.check_clock()
    # The answer decides (checked right after the window).
    answers = {
        'ack': (pl.ack(ID), lambda s: s.u('linked') and s.u('mode') == M_ACTIVE),
        'sleep': (pl.sleep(ID), lambda s: s.u('mode') == M_SNIFF and s.pending().kind == SLEEP_A),
        'awake': (dirf(pl.D_AWAKE, b'\x0c'), lambda s: s.u('awake_on') and s.u('mode') == M_ACTIVE),
        'config': (dirf(pl.D_CONFIG, BLK), lambda s: s.u('cfg_id') == pl.cfg_id(BLK) and s.u('mode') == M_ACTIVE),
        'reset': (dirf(pl.D_RESET), lambda s: s.reboot_t is not None),
        'offer': (pl.offer(ID, 1, V2, 9000, 0), lambda s: s.u('mode') == M_OTA),
        'wake': (pl.wake(ID), lambda s: s.u('mode') == M_SNIFF),
        'foreign': (pl.ack(OTHER), lambda s: s.u('mode') == M_SNIFF),
        'bad crc': (pl.ack(ID)[:-1] + b'\x00', lambda s: s.u('mode') == M_SNIFF),
    }
    for name, (f, ok) in answers.items():
        s, slot = linked_then_silent()
        s.run(slot - 1)
        ci = send(s, f)
        assert ci.t == slot and tail_of(ci)['pflags'] == pl.P_CHECKIN | pl.P_RXQ, name
        assert ok(s), name
        if name == 'ack':  # linked for another link timeout, then the next check-in
            s.run(ci.te + 29 * S)
            assert s.u('linked') and len(s.tx(since=ci.te)) > 250
            s.run(ci.te + 31 * S)
            assert s.u('mode') == M_SNIFF
        if name == 'sleep':
            s.run(ci.te + 5 * S)
            assert not s.tx(since=ci.te)  # SLEEP is its own answer: no second check-in
    # A closure aborting the check-in: the TRIGGERED path, no sniff during the closure, a check-in
    # again at the moved deadline (edge + 100 ms + 3 s).
    s, slot = linked_then_silent()
    s.edge(slot + LEAD_COLD + 1000)
    s.run(slot + 2 * S)
    assert s.tx(pl.TRIGGERED)[0].t == slot + LEAD_COLD + 1000 + IRQ and s.u('mode') == M_TRIGGERED
    s.run(slot + 6 * S)
    edge = slot + LEAD_COLD + 1000
    ci = [a for a in s.tx(pl.HEARTBEAT, since=slot + 1) if a.win and a.flags & pl.F_CONTACT][-1]
    assert abs(ci.t - (edge + 3100 * MS)) <= IRQ and not ci.m['has_tail'] and s.u('mode') == M_SNIFF
    assert [a for a in s.all() if a.mode == M_SNIFF][0].t == ci.te
    # The first-link timeout after boot: the 31st HELLO carries CHECKIN (test_boot_first_link).


def test_report_delivery():
    s = linked_sim()
    w = send(s, dirf(pl.D_SIM, b'\x01', 5))  # no simulator: UNSUPPORTED, reported
    # Nobody answers: the report rides on every frame with a window until a reply follows one.
    t0 = s.now()
    s.run(t0 + 2 * S)
    wins = [a for a in s.tx(pl.HEARTBEAT, since=t0) if a.win]
    assert len(wins) >= 4 and all(tail_of(a) and (tail_of(a)['dir_id'], tail_of(a)['res'], tail_of(a)['dir_det']) ==
                                  (5, pl.DR_UNSUPPORTED, pl.DU_BUILD) for a in wins)
    assert wins[0].t == w.t + 100 * MS  # the forced window is one-shot: then every 5th again
    assert all(b.t - a.t == 500 * MS for a, b in zip(wins, wins[1:]))
    assert all(not a.m['has_tail'] for a in s.tx(pl.HEARTBEAT, since=t0) if not a.win)
    # A WAKE or a foreign frame in the window does not count as a reply.
    send(s, pl.wake(ID))
    send(s, pl.ack(OTHER))
    assert tail_of(send(s, pl.ack(ID)))  # this one carried it and is answered
    nxt = send(s, pl.ack(ID))
    assert not nxt.m['has_tail']
    # QUERY (a station that restarted): the tail at the next window; with SERVICE both honoured.
    send(s, pl.ack(ID, rflags=pl.R_QUERY | pl.R_SERVICE))
    assert s.u('service')
    q = send(s, pl.ack(ID, rflags=pl.R_SERVICE))
    assert tail_of(q) and q.win and s.u('service') and not send(s, pl.ack(ID, rflags=pl.R_SERVICE)).m['has_tail']
    # Never on CONTACT heartbeats, TRIGGERED or RELEASED, even with a report pending.
    send(s, pl.ack(ID, rflags=pl.R_QUERY))
    T = s.now() + 1000
    s.edge(T, T + 1200 * MS)
    s.run(T + 1100 * MS)
    assert s.tx(pl.TRIGGERED, since=T) and all(not a.m['has_tail'] for a in s.tx(since=T))
    s.run(T + 2 * S, acker())
    assert all(not a.m['has_tail'] for a in s.tx(pl.RELEASED, since=T))
    first = [a for a in s.tx(pl.HEARTBEAT, since=T + 1200 * MS) if a.win][0]
    assert tail_of(first)  # the pending report goes out at the first window after the release
    # Nor on OTA_REQ / OTA_RESULT.
    s = run_ota(OtaStation(new_image()), until=20 * S)
    assert all(not a.m['has_tail'] for a in s.tx(pl.OTA_REQ, pl.OTA_RESULT))


# ---- Protocol 5: RX quality counts, the report block, the single-bit locator ---------------------
RXQ_K = dict(win=0, ok=1, bad=2, silent=3, losses=4, checkins=5, links=6, rseq=7, snf_cur=8, snf_bad_cur=9,
             snf_last=10, snf_bad_last=11, req=12, out=13, peer=14, gap_run=15, p_rssi_min=16, p_rssi_max=17,
             p_bad_rssi=18, p_rssi_n=19, p_rssi_sum=20, p_gap_us=21, i_rssi_min=22, i_rssi_max=23, i_bad_rssi=24,
             i_rssi_n=25, i_rssi_sum=26, i_gap_us=27, gap_boot_us=28, last_ok_us=29, last_gap_us=30, last_rssi=31)
TAIL_HB_RXQ_AIR, HELLO_RXQ_AIR = (9 + 44) * 160, (9 + 50) * 160  # 8.48 ms, 9.44 ms
FIX_NONE, FIX_OK = -1, -2


def rxq(s, k):
    return s.call('rxq', RXQ_K[k])


def ended_windows(s):
    """Reply windows that ended with a frame or a timeout (not aborted by a contact edge)."""
    return len([a for a in s.acts if a.kind == TX_A and a.win and a.ev in (EV_RX_FRAME, EV_RX_TIMEOUT)])


class RxqStation:
    """Answers reply windows by mode: 'ok' (an ACK with rflags and the RSSI from rssi, cycled), 'bad'
    (no frame, rx_bad 1 with bad_rssi), 'other' (a sync word, nothing decoded), 'wake' (a WAKE),
    'silent' (nothing)."""

    def __init__(self, mode='ok', rssi=(-50,), rflags=None, bad_rssi=-35):
        self.mode, self.rssi, self.rflags, self.bad_rssi, self.n = mode, rssi, rflags, bad_rssi, 0
        self.sent = []  # RSSI of every ACK delivered

    def __call__(self, sim, a):
        self.n += 1
        if self.mode == 'ok':
            self.sent.append(self.rssi[self.n % len(self.rssi)])
            return 600, pl.ack(ID, self.n, -40, a.m['seq'], self.rflags), self.sent[-1]
        if self.mode == 'bad':
            sim.call('rx_diag', 1, 1, self.bad_rssi)
        elif self.mode == 'other':
            sim.call('rx_diag', 0, 1, pl.RSSI_NONE)
        elif self.mode == 'wake':
            return 600, pl.wake(ID), -45
        return None


def check_window_sum(s):
    w, ok, bad, sil = (rxq(s, k) for k in ('win', 'ok', 'bad', 'silent'))
    assert w == ended_windows(s) and ok + bad + sil <= w, (w, ok, bad, sil, ended_windows(s))


def test_rxq_counts():
    s = new_sim()
    s.boot()
    st = RxqStation('silent')
    s.run(1 * S, st)
    n = ended_windows(s)
    assert n >= 9 and rxq(s, 'win') == rxq(s, 'silent') == n and rxq(s, 'ok') == rxq(s, 'bad') == 0
    assert rxq(s, 'gap_run') and rxq(s, 'links') == 0 and rxq(s, 'p_rssi_n') == 0 and rxq(s, 'p_rssi_min') == pl.RSSI_NONE
    # The first reply: the gap from boot, one link.
    st.mode, st.rssi = 'ok', (-40, -60)
    s.run(1200 * MS, st)
    first = [a for a in s.acts if a.ev == EV_RX_FRAME][0]
    assert rxq(s, 'ok') == 1 and rxq(s, 'links') == 1 and rxq(s, 'last_gap_us') == first.te == rxq(s, 'gap_boot_us')
    assert rxq(s, 'last_ok_us') == s.clock(first.te) and rxq(s, 'p_gap_us') == first.te
    # Replies every 500 ms, RSSI -40 / -60: the extremes and the sum of the period and the interval.
    s.run(4 * S, st)
    k = rxq(s, 'ok')
    assert k == len([a for a in s.acts if a.ev == EV_RX_FRAME]) == len(st.sent) >= 6
    assert rxq(s, 'p_rssi_n') == rxq(s, 'i_rssi_n') == k and set(st.sent) == {-40, -60}
    assert (rxq(s, 'p_rssi_min'), rxq(s, 'p_rssi_max'), rxq(s, 'last_rssi')) == (-60, -40, st.sent[-1])
    assert rxq(s, 'p_rssi_sum') == sum(st.sent) == rxq(s, 'i_rssi_sum')
    assert rxq(s, 'p_gap_us') == rxq(s, 'gap_boot_us') == first.te  # the longest so far: from boot
    check_window_sum(s)
    # Rejected entries (bad, the highest RSSI of them), a sync word without a frame (other), a WAKE (other).
    w0, b0, o0 = rxq(s, 'win'), rxq(s, 'bad'), rxq(s, 'ok')
    for mode, bad_rssi in (('bad', -35), ('bad', -70), ('other', 0), ('wake', 0), ('silent', 0)):
        st.mode, st.bad_rssi = mode, bad_rssi
        w = rxq(s, 'win')
        while rxq(s, 'win') == w:
            s.step(st)
    assert (rxq(s, 'win') - w0, rxq(s, 'bad') - b0, rxq(s, 'ok') - o0) == (5, 2, 0)
    assert rxq(s, 'p_bad_rssi') == rxq(s, 'i_bad_rssi') == -35 and rxq(s, 'silent') == n + 1
    check_window_sum(s)
    # The gap the next reply ends: from the last reply over the five windows without one.
    last_ok = [a for a in s.acts if a.ev == EV_RX_FRAME and a.rx_type == pl.ACK][-1].te
    st.mode = 'ok'
    w = rxq(s, 'win')
    while rxq(s, 'win') == w:
        s.step(st)
    now = [a for a in s.acts if a.ev == EV_RX_FRAME][-1].te
    assert rxq(s, 'last_gap_us') == now - last_ok == rxq(s, 'p_gap_us') == rxq(s, 'gap_boot_us') and now - last_ok >= 2900 * MS
    # The interval: its extremes, an ongoing gap included; only i_* restart.
    p = [rxq(s, k) for k in ('p_rssi_min', 'p_rssi_max', 'p_rssi_n', 'p_gap_us', 'p_bad_rssi')]
    assert s.call('rxq_interval', 0) == -60 and [s.call('rxq_interval', i) for i in range(1, 6)][1:] == \
        [-40, -35, now - last_ok, now - last_ok]
    assert (rxq(s, 'i_rssi_n'), rxq(s, 'i_rssi_min'), rxq(s, 'i_bad_rssi'), rxq(s, 'i_gap_us')) == (0, pl.RSSI_NONE, pl.RSSI_NONE, 0)
    assert p == [rxq(s, k) for k in ('p_rssi_min', 'p_rssi_max', 'p_rssi_n', 'p_gap_us', 'p_bad_rssi')]
    st.mode = 'silent'
    s.run(s.now() + 2 * S, st)
    gap = s.now() - now
    assert s.call('rxq_interval', 0) == pl.RSSI_NONE and s.call('rxq_interval', 4) == gap
    assert s.call('rxq_interval', 5) == now - last_ok > gap > 1900 * MS
    # A CONTACT-aborted window is not counted.
    st.mode = 'ok'
    s.run(s.now() + 600 * MS, st)
    while not (s.pending().kind == TX_A and s.pending().win):
        s.step(st)
    hb = s.pending()
    s.edge(hb.t + LEAD_HOT + pl.airtime(hb.tx) + 1000)
    s.run(hb.t + 400 * MS, st)
    assert [a for a in s.acts if a.t == hb.t][0].ev == EV_CONTACT
    check_window_sum(s)
    # Sniff windows are not reply windows; losses count only unanswered check-ins, not SLEEP.
    s = linked_sim()
    send(s, pl.sleep(ID))
    t0 = s.now()
    s.run(t0 + 200 * S)
    assert rxq(s, 'losses') == 0 and rxq(s, 'checkins') == 0 and not rxq(s, 'gap_run') and rxq(s, 'snf_cur') == 3
    check_window_sum(s)
    print('PASS: RX quality counts: reply windows ok / bad / silent / other (a WAKE, a sync word without a frame), '
          'RSSI min/max/sum of the period and of the interval, the highest rejected RSSI, gaps (from boot, between '
          'replies, ongoing; the interval restarts only i_*), CONTACT-aborted and sniff windows not counted, SLEEP '
          'no loss.')


def test_rxq_sniff_and_gaps():
    # Check-in expiry: a loss and a check-in; the gap is frozen in sniff and restarts at the WAKE.
    s = linked_sim()
    last = [a for a in s.acts if a.ev == EV_RX_FRAME][-1].te
    s.run(last + 31 * S)
    assert s.u('mode') == M_SNIFF and (rxq(s, 'losses'), rxq(s, 'checkins'), rxq(s, 'gap_run')) == (1, 1, 0)
    sniff_t = [a for a in s.all() if a.mode == M_SNIFF][0].t
    assert rxq(s, 'gap_boot_us') == sniff_t - last == rxq(s, 'p_gap_us')
    s.run(last + 100 * S)
    s.call('rxq_interval', 0)
    assert s.call('rxq_interval', 4) == sniff_t - last  # frozen: no ongoing gap in sniff
    # Two sniff periods: windows 1-2 empty, 3 with a corrupted WAKE (rx_bad), 4 with the WAKE.
    t_s = sniff_t
    s.run(t_s + 150 * S)  # past the windows at +60 s and +120 s
    assert (rxq(s, 'snf_cur'), rxq(s, 'snf_bad_cur')) == (2, 0)
    s.call('rx_diag', 1, 1, -33)
    s.run(t_s + 200 * S)
    assert (rxq(s, 'snf_cur'), rxq(s, 'snf_bad_cur')) == (3, 1)
    s.cycle(t_s + 239 * S, t_s + 241 * S, 6380, pl.wake(ID))
    s.run(t_s + 241 * S)
    wake_t = [a for a in s.acts if a.kind == RX_A and a.ev == EV_RX_FRAME][-1].te
    assert s.u('mode') == M_ACTIVE and (rxq(s, 'snf_last'), rxq(s, 'snf_bad_last'), rxq(s, 'snf_cur')) == (4, 1, 0)
    assert rxq(s, 'gap_run') and rxq(s, 'last_ok_us') == s.clock(wake_t)
    while rxq(s, 'links') == 1:
        s.step(acker())
    reply_t = [a for a in s.acts if a.kind == TX_A and a.rx_type == pl.ACK and a.t > wake_t][0].te
    assert rxq(s, 'last_gap_us') == reply_t - wake_t > 900 * MS  # from the WAKE to the first reply
    send(s, pl.sleep(ID))
    t1 = s.now()
    s.cycle(t1 + 59 * S, t1 + 61 * S, 6380, pl.wake(ID))
    s.run(t1 + 61 * S)
    assert (rxq(s, 'snf_last'), rxq(s, 'snf_bad_last'), rxq(s, 'losses')) == (1, 0, 1)
    # The running gap saturates at 2000 s: a boot HELLO phase of 2000 s without a station.
    s = new_sim()
    s.cfg(CFG_HELLO, 2000 * S)
    s.boot()
    s.ff(2010 * S)
    assert s.u('mode') == M_SNIFF and rxq(s, 'gap_boot_us') == 2000 * S and rxq(s, 'losses') == 1
    print('PASS: RX quality gaps and sniff: a check-in expiry is one loss (gap frozen in sniff, restarted at the '
          'WAKE), sniff windows per period with the corrupted WAKEs (4/1, then 1/0), the running gap saturates at '
          '2000 s.')


def test_rxq_report():
    s = linked_sim()
    send(s, pl.ack(ID))
    plain = send(s, pl.ack(ID))
    assert not plain.m['has_tail'] and not rxq(s, 'peer')
    # LINK_R_RXQ: the next window's heartbeat carries tail + block (L 44), once per request (a closure that
    # cuts it early costs the station two TRIGGEREDs); a station that did not get it asks again.
    w0 = rxq(s, 'win')
    send(s, pl.ack(ID, rflags=pl.R_RXQ))
    assert rxq(s, 'req') and rxq(s, 'peer')
    b1 = send(s, None)
    assert b1.tx[0] == 44 and pl.airtime(b1.tx) == TAIL_HB_RXQ_AIR and b1.m['has_rxq'] and b1.win == 3000
    assert tail_of(b1)['pflags'] == pl.P_RXQ and not rxq(s, 'req') and rxq(s, 'rseq') == 0  # sent, not delivered
    q1 = b1.m['rxq']
    assert (q1['layout'], q1['rseq'], q1['win'], q1['ok'], q1['links'], q1['snf']) == (1, 0, w0 + 1, rxq(s, 'ok'), 1, 0)
    assert (q1['rssi_min'], q1['rssi_max']) == (-50, -47) and -50 <= q1['rssi_avg'] <= -47 and q1['bad_rssi'] == pl.RSSI_NONE
    b2 = send(s, pl.ack(ID, rflags=pl.R_RXQ))  # not again unasked; the station asks again
    assert not b2.m['has_tail'] and b2.tx[0] == 13 and rxq(s, 'req') and rxq(s, 'rseq') == 0
    b3 = send(s, pl.ack(ID))  # this one is answered
    q3 = b3.m['rxq']
    assert b3.m['has_rxq'] and q3['rseq'] == 0 and q3['win'] == q1['win'] + 2 and q3['silent'] == q1['silent'] + 1
    assert q3['gap'] >= 99 and q3['gap'] > q1['gap'] >= 49  # the period's longest gap (10 ms units): over b1's window
    assert rxq(s, 'rseq') == 1 and not rxq(s, 'req') and rxq(s, 'p_rssi_n') == 1  # the delivering reply opens the period
    b4 = send(s, pl.ack(ID))
    assert not b4.m['has_tail'] and b4.tx[0] == 13
    # Never on TRIGGERED, RELEASED, CONTACT heartbeats, OTA_REQ or OTA_RESULT (lengths too), even requested.
    send(s, pl.ack(ID, rflags=pl.R_RXQ))
    T = s.now() + 1000
    s.edge(T, T + 1200 * MS)
    s.run(T + 2 * S)
    for a in s.tx(since=T):
        if a.type == pl.TRIGGERED or (a.type == pl.HEARTBEAT and a.flags & pl.F_CONTACT):
            assert not a.m['has_tail'] and a.tx[0] == 13, a
        if a.type == pl.RELEASED:
            assert a.tx[0] == 15, a
    first = [a for a in s.tx(pl.HEARTBEAT, since=T + 1200 * MS) if a.win][0]
    assert first.m['has_rxq'] and first.tx[0] == 44  # the request goes out at the first window after the release
    o = send(s, pl.offer(ID, 1, V2, 9000, 0))  # the block went out once (unanswered), not here; OTA mode
    assert s.u('mode') == M_OTA and not rxq(s, 'req') and not o.m['has_rxq']
    send(s, pl.ack(ID, rflags=pl.R_RXQ))  # asked again in an OTA_REQ window (an OTA miss)
    assert rxq(s, 'req')
    t_ota = s.now()
    s.run(t_ota + 3 * S)
    ota = s.tx(pl.OTA_REQ, pl.OTA_RESULT, since=t_ota)
    assert len(ota) >= 20 and all(a.tx[0] in (17, 14) for a in ota) and s.u('mode') == M_ACTIVE, [a.tx[0] for a in ota]
    assert [a for a in s.tx(pl.HEARTBEAT, since=t_ota) if a.win][0].m['has_rxq']
    check_window_sum(s)
    # QUERY + RXQ + SERVICE in one ACK: all three honoured.
    s = linked_sim()
    send(s, pl.ack(ID, rflags=pl.R_QUERY | pl.R_RXQ | pl.R_SERVICE))
    b = send(s, pl.ack(ID, rflags=pl.R_SERVICE))
    assert s.u('service') and b.m['has_rxq'] and tail_of(b) and not send(s, pl.ack(ID)).m['has_tail']
    # After a station asked once: the check-in frame carries the block, and the HELLO after the sniff
    # and the WAKE (the probe's own sniff entry asks again), with the sniff windows that led to it;
    # only that HELLO, not the ones after it.
    last = [a for a in s.acts if a.ev == EV_RX_FRAME][-1].te
    slot = -(-(last + 30 * S) // (100 * MS)) * 100 * MS
    s.run(slot + 1 * S)
    ci = s.tx(since=slot)[0]
    assert ci.m['has_rxq'] and tail_of(ci)['pflags'] == pl.P_CHECKIN | pl.P_RXQ and ci.tx[0] == 44
    assert ci.m['rxq']['checkins'] == 1 and ci.m['rxq']['losses'] == 0 and ci.m['rxq']['gap'] >= 2990
    sniff_t = [a for a in s.all() if a.mode == M_SNIFF][0].t
    s.cycle(sniff_t + 119 * S, sniff_t + 121 * S, 6380, pl.wake(ID))
    s.run(sniff_t + 122 * S)
    hs = s.tx(pl.HELLO, since=sniff_t)
    h = hs[0]
    q = h.m['rxq']
    assert h.tx[0] == 50 and pl.airtime(h.tx) == HELLO_RXQ_AIR and (q['losses'], q['checkins'], q['snf'], q['snf_bad']) == (1, 1, 2, 0)
    assert q['gap'] >= 2990 and q['gap_boot'] >= 2990 and q['links'] == 1  # the period's gap: the one before the sniff
    assert len(hs) >= 9 and all(a.tx[0] == 27 for a in hs[1:]), [a.tx[0] for a in hs]
    wake_t = [a for a in s.acts if a.kind == RX_A and a.ev == EV_RX_FRAME][-1].te
    assert rxq(s, 'gap_run') and rxq(s, 'last_ok_us') == s.clock(wake_t)  # restarted at the WAKE
    # A request and then a lost downlink in an AWAKE: the block goes out once, not in every window until
    # a reply gets through, nor in the HELLO of every slot once the probe counts as unlinked.
    s = linked_sim()
    send(s, dirf(pl.D_AWAKE, bytes([12]), 3))  # 120 s
    send(s, pl.ack(ID, rflags=pl.R_RXQ))
    t0 = s.now()
    s.run(t0 + 60 * S)
    blk = [a for a in s.tx(since=t0) if a.m and a.m['has_rxq']]
    hellos = s.tx(pl.HELLO, since=t0)
    assert len(blk) == 1 and blk[0].tx[0] == 44 and s.u('awake_on') and not s.u('linked'), blk
    assert len(hellos) >= 250 and all(a.tx[0] == 27 for a in hellos), len(hellos)
    # A station that never asks (protocol 4): frames as in version 15 apart from the pflag and the proto.
    s = linked_sim()
    s.run(40 * S, acker())
    assert all(not a.m['has_rxq'] for a in s.tx()) and not rxq(s, 'peer')
    print('PASS: RX quality block: only after an ACK with LINK_R_RXQ, in the next HELLO or ACKWIN heartbeat (L 44, '
          '8.48 ms; HELLO L 50), once per request (a reply after it: rseq +1, period restarted), never on TRIGGERED, '
          'RELEASED, CONTACT, OTA_REQ or OTA_RESULT frames; with QUERY and SERVICE; once asked, every check-in and the '
          'first HELLO after a loss carry it; a lost downlink in an AWAKE: one block, not in the HELLO of every slot; '
          'a station that never asks sees version 15 frames.')


def test_rxq_wire():
    # link_append_rxq / link_decode round trip; layout 0 and a short block are not decoded, a longer
    # block of a future layout is (its first 23 bytes).
    blk = dict(rseq=7, win=300, ok=290, bad=6, silent=3, rssi_min=-71, rssi_avg=-60, rssi_max=-52, bad_rssi=-48,
               gap=123, gap_boot=4567, losses=2, checkins=3, links=4, snf=5, snf_bad=1)
    for mk, L in ((lambda tb: pl.heartbeat(ID, 9, tail_bytes=tb), 44), (lambda tb: pl.hello(ID, 9, tail_bytes=tb), 50)):
        t = pl.tail(pflags=pl.P_RXQ)
        base = mk(t)
        scratch = bytearray(256)
        scratch[:len(base)] = base
        scratch[128:128 + 23] = pl.rxq(layout=9, **blk)  # append writes layout 1 whatever the source
        sim = Sim()
        sim.scratch(scratch)
        assert sim.u('rxq_append') == L + 1
        got = bytes(sim.mem.read(sim.store, sim.u('scratch_ptr'), sim.u('scratch_ptr') + L + 1))
        assert got == mk(t + pl.rxq(**blk)), got.hex()
        m = pl.decode(got)
        assert m['has_rxq'] and m['rxq'] == dict(layout=1, **blk)
        assert sim.call('rxq_decode', L + 1, 0) == 7
        assert [sim.call('rxq_decode', L + 1, k) for k in range(1, 18)] == [1] + [blk[n] for n in pl.RXQ_NAMES[1:]]
        for tb, want in ((t + pl.rxq(layout=0, **blk), 3), (t + pl.rxq(**blk)[:22], 3), (t + pl.rxq(layout=2, **blk) + b'\x01' * 5, 7)):
            f = mk(tb)
            sim.scratch(f)
            assert sim.call('rxq_decode', len(f), 0) == want, (tb.hex(), want)
        assert sim.call('rxq_decode', len(f), 1) == 2 and sim.call('rxq_decode', len(f), 3) == 300
    print('PASS: RX quality block on the wire: link_append_rxq builds what the reference encoder builds (HELLO L 50, '
          'HEARTBEAT L 44), link_decode reads it; layout 0 or a short block is ignored, a longer block of a later '
          'layout is read.')


def test_crc_locator():
    import random
    sim = Sim()
    rng = random.Random(16)

    def fix(buf):
        sim.scratch(buf)
        return sim.call('crc_fix', len(buf))

    def explains(buf, r):
        g = bytearray(buf)
        g[r >> 3] ^= 1 << (r & 7)
        n = g[0]
        return 8 <= n <= 60 and len(g) >= n + 1 and pl.crc16(g[:n - 1]) == (g[n - 1] << 8 | g[n])
    cases = len_cases = false_len = 0
    for L in range(8, 61):
        f = pl.frame(rng.randrange(256), rng.getrandbits(32), rng.randrange(256), bytes(rng.randrange(256) for _ in range(L - 8)))
        assert f[0] == L and fix(f) == FIX_OK
        for i in range(1, L + 1):  # every data and CRC bit: exactly that position
            for b in range(8):
                g = bytearray(f)
                g[i] ^= 1 << b
                assert fix(g) == i << 3 | b, (L, i, b)
                cases += 1
        for b in range(8):  # the length byte: with the whole frame in the buffer, the flip is found
            L2 = L ^ (1 << b)
            g = bytearray(f) + bytes(rng.randrange(256) for _ in range(max(0, L2 - L)))
            g[0] = L2
            r = fix(g)
            if 8 <= L2 <= 60 or L2 + 1 > len(g):
                assert r == FIX_NONE and L2 + 1 > len(g) or r == b or (r >= 0 and explains(g, r)), (L, b, r)
            else:
                assert r == b, (L, b, r)  # an illegal length: only the length hypothesis
            len_cases += 1
            false_len += r != b
    # The CRC field's own bits by syndrome, and an exact match.
    for L in (8, 11, 60):
        assert sim.call('crc_locate', L, 0) == FIX_OK
        for b in range(16):
            assert sim.call('crc_locate', L, 1 << b) == ((L - 1) << 3 | (b - 8) if b >= 8 else L << 3 | b)
    # Two flipped bits never look like one (the polynomial has the factor x + 1, so a single bit plus
    # two is an odd-weight error, which it always detects): none. Three: mostly none; a "fix" is then a
    # false match, but always a valid single-bit explanation, at about (8L + 16) / 65536.
    false = {2: 0, 3: 0}
    for k in (2, 3):
        for _ in range(3000):
            L = rng.randrange(8, 61)
            f = pl.frame(1, rng.getrandbits(32), 0, bytes(rng.randrange(256) for _ in range(L - 8)))
            g = bytearray(f)
            for p in rng.sample(range(8, 8 * (L + 1)), k):
                g[p >> 3] ^= 1 << (p & 7)
            r = fix(g)
            if r != FIX_NONE:
                false[k] += 1
                assert r >= 0 and explains(g, r), (g.hex(), r)
    assert false[2] == 0 and false[3] < 30, false
    # The reference: the brute-force search agrees on a few random single flips.
    for _ in range(50):
        L = rng.randrange(8, 61)
        f = bytearray(pl.frame(2, rng.getrandbits(32), 1, bytes(rng.randrange(256) for _ in range(L - 8))))
        p = rng.randrange(8, 8 * (L + 1))
        f[p >> 3] ^= 1 << (p & 7)
        assert fix(f) == pl.crc_fix_reference(f) == p
    print('PASS: single-bit locator: every bit of frames L 8..60 (%d positions, the CRC field included) found exactly, '
          'the length byte by its hypothesis (%d cases, %d explained otherwise), the CRC field by its syndrome; '
          '2-bit errors always none (3000), 3-bit errors none except %d false matches in 3000 (%.2f %%, each a valid '
          'single-bit explanation).' % (cases, len_cases, false_len, false[3], false[3] / 30.0))


def test_awake():
    s = linked_sim()
    win = send(s, dirf(pl.D_AWAKE, bytes([12]), 3))  # 120 s
    end = win.te + 120 * S
    assert s.u('awake_on') and s.u('awake_end') == s.clock(end) and dir_state(s) == (3, pl.D_AWAKE, pl.DR_APPLIED, 0)
    s.run(win.te + 150 * MS)
    rep = s.tx(pl.HEARTBEAT, since=win.te)[0]
    assert tail_of(rep)['pflags'] == pl.P_AWAKE | pl.P_RXQ
    # The station goes silent: no sniff; LINKED clears at the link deadline and every slot
    # carries a HELLO with a window (no BOOT, AWAKE set), so a restarted station can pair.
    last = rep.te
    s.ff(last + 100 * S)
    assert s.u('mode') == M_ACTIVE and not s.u('linked')
    s.run(end - 1 * S)
    hellos = s.tx(pl.HELLO, since=last + 31 * S)
    assert len(hellos) >= 8 and all(tail_of(a)['pflags'] == pl.P_AWAKE | pl.P_RXQ and a.win == 3000 for a in hellos)
    assert all(b.t - a.t == 100 * MS for a, b in zip(hellos, hellos[1:]))
    s.run(end + 1 * S)
    ci = [a for a in s.tx(pl.HELLO, since=end - 1 * S) if tail_of(a)['pflags'] & pl.P_CHECKIN]
    assert len(ci) == 1 and 0 <= ci[0].t - end <= 100 * MS and s.u('mode') == M_SNIFF and not s.u('awake_on')
    # AWAKE 0 ends it (reported), 181 is out of range, no argument is FORMAT, SLEEP ends it.
    s = linked_sim()
    send(s, dirf(pl.D_AWAKE, bytes([30]), 1))
    send(s, dirf(pl.D_AWAKE, bytes([0]), 2))
    assert not s.u('awake_on') and dir_state(s) == (2, pl.D_AWAKE, pl.DR_APPLIED, 0)
    send(s, dirf(pl.D_AWAKE, bytes([181]), 3))
    assert dir_state(s) == (3, pl.D_AWAKE, pl.DR_RANGE, 0) and not s.u('awake_on')
    send(s, dirf(pl.D_AWAKE, b'', 4))
    assert dir_state(s) == (4, pl.D_AWAKE, pl.DR_FORMAT, 0)
    send(s, dirf(pl.D_AWAKE, bytes([180]), 5))
    w = send(s, dirf(pl.D_AWAKE, bytes([180]), 5))  # re-sent: the end moves to its arrival
    assert s.u('awake_end') == s.clock(w.te + 1800 * S)
    send(s, pl.sleep(ID))
    assert not s.u('awake_on') and s.u('mode') == M_SNIFF
    # The end of an AWAKE is reported, and a reset clears it.
    s = linked_sim(WRAP - 5 * S)
    w = send(s, dirf(pl.D_AWAKE, bytes([1]), 6))
    s.run(w.te + 12 * S, acker())
    assert not s.u('awake_on')
    assert [a for a in s.tx(pl.HEARTBEAT, since=w.te + 10 * S) if tail_of(a)][0].m['tail']['pflags'] == pl.P_RXQ
    s.boot()
    assert not s.u('awake_on')


def test_reset_directive():
    # Contact open: reboot right after the window, exactly once; the re-init HELLO has BOOT, dir 0.
    s = linked_sim()
    w = send(s, dirf(pl.D_RESET, b'', 8))
    assert s.reboot_t == w.te and s.stat(1) == 1
    s.boot(0, reason=6)
    s.run(s.now() + 50 * MS)
    h = s.tx(pl.HELLO)[-1]
    assert tail_of(h)['pflags'] == pl.P_BOOT | pl.P_RXQ and tail_of(h)['dir_id'] == 0 and h.m['reset'] == 6
    # Twice: one reboot (the second never arrives before it). In a CONTACT window: ACCEPTED, the
    # reboot after the release and the 3 RELEASED.
    s = linked_sim()
    contact_window(s, s.now() + 1000)
    w = send(s, dirf(pl.D_RESET, b'', 9))
    assert dir_state(s) == (9, pl.D_RESET, pl.DR_ACCEPTED, 0) and s.reboot_t is None
    send(s, dirf(pl.D_RESET, b'', 9))
    run_to_sleep(s)
    R = s.now() + 1000
    s.edge(R)
    s.run(R + 1 * S, acker())
    rel = s.tx(pl.RELEASED)
    assert len(rel) == 3 and s.reboot_t == rel[2].te and s.stat(1) == 1
    # In OTA: BUSY.
    st = OtaStation(new_image(), after=lambda sim, a, n: dirf(pl.D_RESET, b'', 10) if n == 3 else None)
    s = run_ota(st, until=1 * S)
    assert dir_state(s)[1:3] == (pl.D_RESET, pl.DR_BUSY) and s.reboot_t is None and s.u('mode') == M_OTA


def test_sim_directive():
    s = linked_sim()
    send(s, dirf(pl.D_SIM, b'\x03', 1))
    assert dir_state(s) == (1, pl.D_SIM, pl.DR_UNSUPPORTED, pl.DU_BUILD) and s.u('sim_calls') == 0
    assert not tail_of(s.tx(pl.HELLO)[0])['pflags'] & pl.P_SIM
    for result in (pl.DR_APPLIED, pl.DR_RANGE):
        s = new_sim()
        s.call('sim_mode', 1, result)
        s.boot()
        s.run(2050 * MS, acker())
        for k, arg in enumerate((3, pl.SIM_RESUME, pl.SIM_STOP)):
            send(s, dirf(pl.D_SIM, bytes([arg]), k + 1))
            assert s.u('sim_last') == arg and s.u('sim_calls') == k + 1 and dir_state(s) == (k + 1, pl.D_SIM, result, 0)
        send(s, dirf(pl.D_SIM, b'', 9))
        assert dir_state(s)[2] == pl.DR_FORMAT and s.u('sim_calls') == 3


def test_directive_duplicate():
    s = linked_sim()
    w1 = send(s, dirf(pl.D_CONFIG, BLK, 1))
    w2 = send(s, dirf(pl.D_CONFIG, BLK, 1))  # a retransmission: no second probation
    assert s.u('cfg_id') == pl.cfg_id(BLK) and w2.t > w1.t
    s.run(w1.te + 10 * S + 600 * MS, acker())
    assert s.u('cfg_state') == pl.SRC_CONFIRMED
    wa = send(s, dirf(pl.D_AWAKE, bytes([10]), 2))
    assert s.u('awake_end') == s.clock(wa.te + 100 * S)
    wb = send(s, dirf(pl.D_AWAKE, bytes([10]), 2))  # the same AWAKE again: its end moves to the new arrival
    assert s.u('awake_end') == s.clock(wb.te + 100 * S) and wb.te > wa.te
    w = send(s, dirf(pl.D_RESET, b'', 3))
    assert s.reboot_t == w.te and s.stat(1) == 1  # a RESET twice can only reboot once: the first one does
    s = linked_sim()
    # dir_id 0: ignored, but the frame still counts as a reply (link refresh).
    before = dir_state(s)
    w = send(s, dirf(pl.D_RESET, b'', 0))
    assert dir_state(s) == before and s.reboot_t is None and s.u('linked')


def test_trip_unchanged():
    """The first TRIGGERED of a closure leaves at the same time with the same age_us whatever set
    runs; the burst count changes only the number of frames."""
    def closures(push):
        s = linked_sim()
        if push is not None:
            send(s, dirf(pl.D_CONFIG, push, 1))
        else:
            send(s, pl.ack(ID))
        out = []
        for k in range(12):
            run_to_sleep(s)
            T = s.now() + 1000 + 3777 * k % 50000  # while the probe sleeps between heartbeats
            s.edge(T, T + 30 * MS)
            s.run(T + 400 * MS, acker())
            tr = s.tx(pl.TRIGGERED, since=T)
            out.append((tr[0].t - T, tr[0].ts - T, tr[0].m['age'], tr[0].m['burst'], len(tr)))
            assert all(not a.m['has_tail'] for a in s.tx(since=T) if a.type != pl.HEARTBEAT or a.flags & pl.F_CONTACT)
        return out
    base, burst5, burst2 = closures(None), closures(pl.cfg_block(trigger_burst=5, led_period=300)), closures(
        pl.cfg_block(trigger_burst=2))
    assert [x[:4] for x in base] == [x[:4] for x in burst5] == [x[:4] for x in burst2]
    assert all(x[4] == 5 for x in base + burst5) and all(x[4] == 2 for x in burst2)


def test_config_bounds():
    """Every field at its minimum, its maximum and 0 where allowed: closures, service blink,
    battery reads, sniff and wake, across the clock wrap; nothing overflows."""
    sets = [{c[0]: c[3] for c in pl.CFG}, {c[0]: c[4] for c in pl.CFG},  # every field at its min, at its max
            {c[0]: 0 if c[5] else c[3] for c in pl.CFG}]                # 0 where allowed
    for f in sets:
        s = new_sim(WRAP - 20 * S)
        s.boot()
        s.run(2050 * MS, flagged_acker())
        send(s, pl.ack(ID, rflags=pl.R_SERVICE))
        send(s, dirf(pl.D_CONFIG, pl.cfg_block(**f), 1))
        assert s.u('cfg_id') == pl.cfg_id(pl.cfg_block(**f)), f
        for k in range(4):
            run_to_sleep(s, flagged_acker())
            T = s.now() + 1000
            s.edge(T, T + 20 * MS + k * 400 * MS)
            s.run(T + 1500 * MS, flagged_acker())
            assert len(s.tx(pl.TRIGGERED, since=T)) == f['trigger_burst'] and len(s.tx(pl.RELEASED, since=T)) == f['release_repeats']
        s.ff(s.now() + 40 * S, flagged_acker())
        assert s.u('linked')
        send(s, pl.sleep(ID))
        t0 = s.now()
        s.cycle(t0, t0 + 70 * S, 6380, pl.wake(ID))
        s.run(t0 + 65 * S, flagged_acker())
        assert s.u('linked') and s.u('cfg_id') == 0
        s.check_clock()


def test_reboot_cause():
    """The core tells the platform why it reboots (probe_reboot_cause, recorded in the probe's journal):
    none before, RESET for the station's directive, TRIAL for an expired trial image, TRIAL_END for
    the planned end of a never-confirm trial, TRIAL_CUT when that reset cut a closure, OTA after a
    transfer; a RESET directive while the OTA reboot waits for a closure to end keeps OTA."""
    s = linked_sim()
    assert s.u('reboot_cause') == 0
    w = send(s, dirf(pl.D_RESET, b'', 8))
    assert s.reboot_t == w.te and s.u('reboot_cause') == 2
    s.boot(0, reason=6)
    assert s.u('reboot_cause') == 0  # a new boot starts without one
    s = new_sim(image=trial_image())
    s.boot()
    assert s.run(200 * S) == 2 and s.reboot_t == 120 * S and s.u('reboot_cause') == 3
    s = deferred_sim(never=True)  # the planned end of a never-confirm trial
    assert s.run(700 * S) == 2 and s.reboot_t == TRIAL_E and s.u('reboot_cause') == REBOOT_TRIAL_END
    s = deferred_sim(never=True, expire=30 * S)  # ... with a closure held past trial_hold_us: cut
    s.edge(20 * S)
    assert s.run(200 * S, acker()) == 2 and s.u('reboot_cause') == REBOOT_TRIAL_CUT and s.reboot_t >= 90 * S
    s = ota_sim()
    s.boot(0)
    assert s.run(20 * S, OtaStation(new_image())) == 2 and s.u('reboot_cause') == 1

    class ResetDuringClosure(OtaStation):
        """After the OK results (sent with CONTACT), a CONTACT heartbeat window gets a RESET directive."""
        def __call__(self, sim, a):
            if a.type == pl.HEARTBEAT and a.flags & pl.F_CONTACT and len(sim.tx(pl.OTA_RESULT)) >= 3:
                return 600, dirf(pl.D_RESET, b'', 12), -50
            return super().__call__(sim, a)

    s = ota_sim()
    st = ResetDuringClosure(new_image())
    s.boot(0)
    while s.pending().type != pl.OTA_RESULT:
        s.step(st)
    k = s.pending().t + 1000
    s.edge(k, k + 12 * S)  # closed from the first OK result for 12 s: the reboot waits for the release
    assert s.run(k + 14 * S, st) == 2 and s.reboot_t >= k + 12 * S
    assert dir_state(s)[:3] == (12, pl.D_RESET, pl.DR_ACCEPTED) and s.u('reboot_cause') == 1


def test_trial_directive():
    """A DIRECTIVE is a station reply: it confirms a trial image like an ACK (the station never
    sends one to a TRIAL frame; this is the second line of defence)."""
    s = new_sim(image=trial_image())
    s.boot()
    w = send(s, dirf(pl.D_AWAKE, b'\x00', 3))
    assert not s.u('trial') and w.flags & pl.F_TRIAL and s.stat(2) == 1
    assert dir_state(s) == (3, pl.D_AWAKE, pl.DR_APPLIED, 0)


# ---- Protocol 6: the DCDC directive, the DC/DC block, probe_report() ------------------------------------
BLK6 = pl.dcdc_block(pl.DCS_WAIT, wait=pl.DCW_UPTIME, close=pl.DCO['station'], attempt=17, on_s=1234, left=99)


def dcdc_sim(result=pl.DR_ACCEPTED, det=0, block=BLK6, **kw):
    """A probe whose platform has the remote DC/DC hooks (they answer result / det and fill block); linked."""
    s = new_sim(**kw)
    s.call('dcdc_mode', 1, result, det)
    sc = bytearray(256)
    sc[192:200] = block
    s.scratch(sc)
    s.call('dcdc_block_set')
    s.boot()
    s.run(2050 * MS, acker())
    assert s.u('linked')
    return s


def dcdc_last(s):
    """The last hook call: busy, dir_id, n, the argument bytes (up to 8)."""
    v = [s.u('dcdc_last', k) for k in range(11)]
    return v[0], v[1], v[2], bytes(v[3:3 + min(v[2], 8)])


def test_dcdc_core():
    # No hook (protocol 6, no controller): UNSUPPORTED / BUILD, n = 0 FORMAT; no LINK_P_DCDC, no block; HELLO proto 6.
    s = linked_sim()
    h = s.tx(pl.HELLO)[0]
    assert h.m['proto'] == pl.PROTO == 6 and h.tx[0] == 27 and not h.m['has_dcdc'] and not tail_of(h)['pflags'] & pl.P_DCDC
    w = send(s, dirf(pl.D_DCDC, pl.dcdc_args(1, 600), 4))
    assert dir_state(s) == (4, pl.D_DCDC, pl.DR_UNSUPPORTED, pl.DU_BUILD) and s.u('dcdc_calls') == 0
    send(s, dirf(pl.D_DCDC, b'', 5))
    assert dir_state(s) == (5, pl.D_DCDC, pl.DR_FORMAT, 0)
    rep = send(s, pl.ack(ID))
    assert tail_of(rep) and not rep.m['has_dcdc'] and rep.tx[0] == 21  # a tailed heartbeat, no block
    # With the hooks: LINK_P_DCDC in every tail, the block the last 8 bytes (HELLO L 35, tailed heartbeat L 29).
    s = dcdc_sim()
    h = s.tx(pl.HELLO)[0]
    assert h.tx[0] == 35 and pl.airtime(h.tx) == 7040 and h.m['has_dcdc'] and h.tx[-10:-2] == BLK6, h.tx.hex()
    assert tail_of(h)['pflags'] == pl.P_BOOT | pl.P_RXQ | pl.P_DCDC and h.m['dcdc'] == pl.decode_dcdc(BLK6)
    assert all(a.m['has_dcdc'] == bool(a.m['has_tail']) for a in s.tx(pl.HELLO, pl.HEARTBEAT))
    # op 6, n = 0: FORMAT without calling the hook; with arguments the hook decides (id, all bytes, busy 0).
    send(s, dirf(pl.D_DCDC, b'', 6))
    assert dir_state(s) == (6, pl.D_DCDC, pl.DR_FORMAT, 0) and s.u('dcdc_calls') == 0
    w = send(s, dirf(pl.D_DCDC, pl.dcdc_args(1, 600, 1) + b'\x55\x66', 7))
    assert s.u('dcdc_calls') == 1 and dcdc_last(s) == (0, 7, 6, pl.dcdc_args(1, 600, 1) + b'\x55\x66')
    assert dir_state(s) == (7, pl.D_DCDC, pl.DR_ACCEPTED, 0)
    s.run(w.te + 150 * MS)  # the forced window 100 ms later carries the result and the block
    nxt = s.tx(pl.HEARTBEAT, since=w.te)[0]
    t = tail_of(nxt)
    assert nxt.win == 3000 and nxt.t == w.t + 100 * MS and nxt.tx[0] == 29 and pl.airtime(nxt.tx) == 6080
    assert (t['dir_id'], t['op'], t['res'], t['dir_det']) == (7, pl.D_DCDC, pl.DR_ACCEPTED, 0) and nxt.m['has_dcdc']
    for res, det in ((pl.DR_REFUSED, pl.DCR['open']), (pl.DR_BUSY, pl.DCW_GAP), (pl.DR_RANGE, 1), (pl.DR_APPLIED, 0)):
        s.call('dcdc_mode', 1, res, det)
        send(s, dirf(pl.D_DCDC, pl.dcdc_args(1 if res != pl.DR_APPLIED else 0), 9))
        w = send(s, None)
        assert dir_state(s) == (9, pl.D_DCDC, res, det) and tail_of(w)['dir_res'] == pl.D_DCDC << 4 | res, (res, w)
    # The RX quality block before the DC/DC block: heartbeat L 52 (9.76 ms), HELLO L 58 (10.72 ms, the longest frame).
    send(s, pl.ack(ID, rflags=pl.R_RXQ))
    b = send(s, None)
    assert b.tx[0] == 52 and pl.airtime(b.tx) == 9760 and b.m['has_rxq'] and b.m['has_dcdc'] and b.tx[-10:-2] == BLK6
    assert b.tx[7 + 5 + 8] == pl.RXQ_LAYOUT  # the RX quality block at its fixed offset after the tail
    last = [a for a in s.acts if a.ev == EV_RX_FRAME][-1].te
    slot = -(-(last + 30 * S) // (100 * MS)) * 100 * MS
    s.run(slot + 1 * S)  # the check-in carries tail + RX quality + DC/DC block
    sniff_t = [a for a in s.all() if a.mode == M_SNIFF][0].t
    s.cycle(sniff_t + 59 * S, sniff_t + 61 * S, 6380, pl.wake(ID))
    s.run(sniff_t + 62 * S)
    h = s.tx(pl.HELLO, since=sniff_t)[0]
    assert h.tx[0] == 58 and pl.airtime(h.tx) == 10720 and h.m['has_rxq'] and h.m['has_dcdc'], h.tx[0]
    # Never on TRIGGERED, RELEASED or CONTACT heartbeats; the hook is still asked for off with the contact closed.
    s = dcdc_sim()
    s.call('core_report')
    T = s.now() + 1000
    s.edge(T, T + 1200 * MS)
    s.run(T + 2 * S, acker())
    for a in s.tx(since=T):
        assert not a.m['has_dcdc'] or (a.type == pl.HEARTBEAT and not a.flags & pl.F_CONTACT), a
    assert s.tx(pl.TRIGGERED, since=T) and s.tx(pl.RELEASED, since=T)
    # OTA_REQ / OTA_RESULT: no block.
    s = run_ota(OtaStation(new_image()), setup=lambda q: q.call('dcdc_mode', 1, pl.DR_ACCEPTED, 0), until=20 * S)
    assert s.tx(pl.OTA_REQ) and all(not a.m['has_dcdc'] for a in s.tx(pl.OTA_REQ, pl.OTA_RESULT))
    print('PASS: DCDC directive in the core: no hook = UNSUPPORTED/BUILD (no LINK_P_DCDC, no block), n = 0 FORMAT; with '
          'the hooks LINK_P_DCDC in every tail and the DC/DC block the last 8 bytes (HELLO L 35, tailed heartbeat L 29 '
          '6.08 ms, with the RX quality block L 52 / HELLO L 58 10.72 ms), the hook gets id, every argument byte and '
          'busy 0, its result (ACCEPTED, REFUSED 7, BUSY, RANGE, APPLIED) and det in the tail (op nibble 6) of the '
          'forced window; never on TRIGGERED, RELEASED, CONTACT, OTA frames; HELLO protocol 6.')


def test_dcdc_busy():
    # The core's busy reason for a switch-on: contact closed / release debounce / RELEASED repeats MODE, OTA, a
    # pending reboot, a trial image; the hook is called (off is applied whatever busy says).
    s = dcdc_sim()
    contact_window(s, s.now() + 1000)
    for k, mode in enumerate((1, 0)):
        send(s, dirf(pl.D_DCDC, pl.dcdc_args(mode), 20 + k))
        assert dcdc_last(s)[:2] == (pl.DCW_MODE, 20 + k), dcdc_last(s)
    send(s, dirf(pl.D_RESET, b'', 22))  # with the contact closed: ACCEPTED, the reboot waits: reboot pending
    send(s, dirf(pl.D_DCDC, pl.dcdc_args(1), 23))
    assert dcdc_last(s)[:2] == (pl.DCW_MODE, 23)  # the closure first
    st = OtaStation(new_image(), after=lambda sim, a, n: dirf(pl.D_DCDC, pl.dcdc_args(n % 2), 30 + n) if n in (3, 4) else None)
    s = run_ota(st, setup=lambda q: q.call('dcdc_mode', 1, pl.DR_BUSY, pl.DCW_OTA), until=1 * S)
    assert s.u('dcdc_calls') == 2 and dcdc_last(s)[:2] == (pl.DCW_OTA, 34) and s.u('mode') == M_OTA
    s = new_sim(image=trial_image())  # a deferred trial (T = 300 s): linked, still a trial
    trial_cfg(s)
    s.call('dcdc_mode', 1, pl.DR_BUSY, pl.DCW_TRIAL)
    s.boot()
    s.run(2050 * MS, acker())
    assert s.u('trial')
    send(s, dirf(pl.D_DCDC, pl.dcdc_args(1), 40))
    assert dcdc_last(s)[:2] == (pl.DCW_TRIAL, 40) and dir_state(s) == (40, pl.D_DCDC, pl.DR_BUSY, pl.DCW_TRIAL)
    s = dcdc_sim()
    send(s, dirf(pl.D_DCDC, pl.dcdc_args(1), 41))
    assert dcdc_last(s)[0] == 0
    print('PASS: DCDC busy reasons passed to the hook: contact closed and its debounce (MODE, a RESET accepted meanwhile '
          'too), OTA, a trial image, idle 0; the hook is called for on and off in each.')


def test_dcdc_report():
    # probe_report(): a tailed heartbeat (with the block) at the next window with the contact open; cleared by a
    # reply after it; repeated while unanswered.
    s = dcdc_sim()
    plain = send(s, pl.ack(ID))
    assert not plain.m['has_tail']
    s.call('core_report')
    r1 = send(s, None)  # unanswered: repeated at the next window
    r2 = send(s, pl.ack(ID))
    r3 = send(s, pl.ack(ID))
    assert r1.m['has_dcdc'] and r2.m['has_dcdc'] and not r3.m['has_tail'] and r1.win == r2.win == 3000
    assert r2.t - r1.t == 500 * MS  # the regular cadence (no forced window)
    # With the contact closed: no tail; the first window after the release carries it.
    s.call('core_report')
    T = s.now() + 1000
    s.edge(T, T + 1200 * MS)
    s.run(T + 1100 * MS)
    assert all(not a.m['has_tail'] for a in s.tx(since=T))
    s.run(T + 3 * S, acker())
    first = [a for a in s.tx(pl.HEARTBEAT, since=T + 1200 * MS) if a.win][0]
    assert first.m['has_dcdc'] and first.tx[-10:-2] == BLK6
    print('PASS: probe_report(): the next window\'s heartbeat with the contact open carries tail + DC/DC block, repeated '
          'until a reply follows it, never with the contact closed (the first window after the release).')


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
    for base in (0, WRAP - 310 * S, WRAP - 40 * S):
        test_trial_deferred(base)
        test_trial_never(base)
    test_trial_deferred_expiry()
    test_trial_hold()
    test_trial_cap_rollback()
    print('PASS: deferred trial (T = 300 s): replies before T link but never confirm (no flash write, TRIAL in every '
          'frame, CONFIG and OTA_OFFER BUSY, an AWAKE does not confirm), the first reply from T confirms (300..300.5 s), '
          'no reset later; reset at exactly T + 120 s without one (a reply at 419.9 s confirms, one after the expiry '
          'does not, nor one heard in the step that crosses it), SLEEP before T sniffs unconfirmed (reset at 420 s), '
          'SLEEP from T confirms, 3 write tries from T, a WAKE at 350 s confirms; never-confirm trial (E = 600 s): no flash write, '
          'TRIAL always, reset at exactly 600 s linked or from sniff; the reset waits for a closure at most 60 s (then '
          'trial-cut mid-closure), without limit with 0; the bootloader cap: 3 trial boots of T + 120 s, E or E + 60 s '
          '(stuck contact) each, then slot A NORMAL and B rejected; across the clock wrap.')
    for base in BASES:
        test_boot_hello(base)
    test_boot_hello_link()
    test_boot_hello_contact()
    test_boot_hello_latch()
    test_boot_hello_trial()
    print('PASS: boot HELLO phase (130 s, no station): 30 HELLOs in the first 3 s as before, then one every 0.9..1.1 s '
          '(jitter deterministic per probe id) with its 3 ms window, BOOT, the contact armed and the 1 Hz flash; the slot '
          'at 130 s the one check-in, then sniff (60 s windows); a station from 5 / 64.3 / 129.5 s links at the next HELLO, '
          'the first HEARTBEAT within 100 ms of the reply; never back after a link loss (30 s timeout, check-in) or a WAKE '
          '40 minutes later; SLEEP sniffs; closures trip exactly as while linked (also scheduled), CONTACT heartbeats are '
          'HELLOs on the slow cadence, a closure across the end moves the check-in; up to 3 s and 0 change nothing; '
          'without jitter exact 1 s slots and the end clamped; a trial image still resets at exactly 120 s; clock wrap.')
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
    test_tail_hello()
    test_checkin()
    test_report_delivery()
    print('PASS: protocol 4 status tail (HELLO always, BOOT until the first reply, SIM with the hook; heartbeats only '
          'with a check-in or a pending report, never on CONTACT, trip or OTA frames; the report repeats until a reply '
          'follows a frame that carried it, QUERY asks for it); check-in before every probe-initiated sniff (one '
          'frame and one window; ACK stays, SLEEP sniffs without a second check-in, AWAKE, CONFIG, RESET, OTA_OFFER '
          'obeyed; WAKE, foreign and bad frames sniff; a closure moves it; clock wrap).')
    test_rxq_counts()
    test_rxq_sniff_and_gaps()
    test_rxq_report()
    test_rxq_wire()
    test_crc_locator()
    test_config_apply()
    test_config_refused()
    test_config_busy()
    test_config_same()
    test_config_probation()
    test_config_revert()
    test_config_bounds()
    test_trip_unchanged()
    print('PASS: remote parameters: CONFIG applies all fields from one frame (all-ones = own default), result and ID '
          'in the forced window 100 ms later; refused whole on any bad field (RANGE + field, layout, short block); '
          'BUSY with the contact closed, under chatter, in OTA (a miss), with a reboot pending or on a trial; the '
          'active set again changes nothing; probation 10 s (link timeout capped at 30 s), CONFIRMED at the next '
          'reply; reverted at every sniff (LINK_LOST / LINK_TIMEOUT / SLEEP) and by DEFAULTS; sniff timing never '
          'changes; every field at min, max and 0; first TRIGGERED identical with any set.')
    test_awake()
    test_reset_directive()
    test_sim_directive()
    test_directive_duplicate()
    test_trial_directive()
    test_reboot_cause()
    test_dcdc_core()
    test_dcdc_busy()
    test_dcdc_report()
    print('PASS: directives: AWAKE (no sniff, HELLO every slot while unlinked, check-in at its end, AWAKE 0, range, '
          'format, SLEEP, reset, re-sent), RESET (at once with the contact open, after the release and its repeats, '
          'BUSY in OTA, one reboot), SIM (unsupported without the hook, its result otherwise), duplicates harmless, '
          'dir_id 0 ignored, a DIRECTIVE confirms a trial like an ACK; the reboot cause for the platform (RESET, '
          'trial expiry, trial end, trial cut, OTA, an OTA reboot kept OTA by a later RESET).')


if __name__ == '__main__':
    main()
