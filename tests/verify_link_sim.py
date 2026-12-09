"""End-to-end co-simulation of the CC1310 probe and the station (tests/link_sim_wasm.cpp): the
real probe_core.c and StationLink.h over a simulated half-duplex 433 MHz channel with air
time, radio turnarounds, RX windows, collisions, random loss and drifting 32-bit clocks.

Scenarios: a station waking a sleeping probe, auto-pairing at boot and from sniff, READY
under loss, contact closure and release latency (also in fixed-latency mode), closures aimed
at the station's linked recalibration and swept across its ACK, a contact already closed
when the input is armed, SLEEP, station power loss, probe battery pull, `probe pair` with an
active probe, an OTA under loss ending in a confirmed trial
image with READY low during the update, closures swept across an OTA_DATA reply, a
corrupted image, rollback of images that must never confirm (deaf receiver, dead radio,
dead transmitter), deferred (T = 60 s) and never-confirm (E = 150 s) trial images (READY during the
wait, `probe update off`, the trial cap back to the old image, a stuck contact; these rollbacks and those of
the broken images also with the boot HELLO phase in every trial), the boot HELLO phase
against a station powered up later, the reply window and reply deadline, a foreign probe on the channel, the
station's Wi-Fi service mode end to end (60 s hold, reply flag, probe fast blink, outputs
unchanged, idle timeout, a probe update from the page, a protocol 1 probe) and the probe on
a calibrated RC LF clock (+-500 ppm, +-2000 ppm as a stress case). Protocol 4: remote parameters in
one packet (and back to the defaults in one), one push per wake and its cost, a set that breaks the
link or resets the probe, a battery pull, a station restart, two stations, 10 % / 30 % loss, the
check-in rescue, stay-awake with the station gone, RESET during a closure, closures swept across the
CONFIG and SIM replies, an update with a desired set, protocol 1 / 3 probes and an older station.
Protocol 5: the station polls the probe's RX quality block every 10 s (the default); the link metrics
against the channel's ground truth (a clean channel, the version 14 fault as P_DOWN_BAD, muted replies,
missed probe frames), older images and an older station never polled, the trip path with the poll on,
fixed-latency mode never polled on its own. Scenarios that aim closures at frame boundaries computed
for plain heartbeats, or check exact ACK lengths, run with a protocol 4 station (ST_RXQ_S 0);
test_link_metrics sweeps closures across block-carrying frames with the poll on, and across plain
heartbeats and ACKs in fixed-latency mode with the default poll configuration.
Writes build/tests/link-sim-validation.json."""
from collections import namedtuple
from pathlib import Path
import json
import struct
import sys
import wasmtime

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_testlib as pl  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
ENGINE = wasmtime.Engine()
MODULE = wasmtime.Module.from_file(ENGINE, str(ROOT / 'build/tests/link_sim.wasm'))
S, MS = 1_000_000, 1000
WRAP = 2**32
PID = 0x12345678
V1, V2, V3 = 0x01000001, 0x01000002, 0x01000003

# Indices mirrored in link_sim_wasm.cpp.
P = {n: i for i, n in enumerate(
    'SEED LOSS PROBE_BASE STATION_BASE PROBE_PPB STATION_PPB LEAD_COLD LEAD_HOT RX_LEAD PROBE_TURN IRQ_LAT '
    'PREAMBLE_MIN REOPEN_MIN REOPEN_MAX REOPEN_US ST_FEED ST_REPLY ST_WAKE ST_CAL ST_TURN ST_JITTER ERASE_US '
    'BOOT_US PROBE_ID RSSI_PROBE RSSI_STATION INTF_PERIOD INTF_ID ST_CAL_LINKED ST_CAL_DEFER ST_LOOP '
    'PROBE_PROTO1 PROBE_PROTO3 PROBE_DEAF_WITH_CFG PROBE_RESET_WITH_CFG ST_MUTE_T0 ST_MUTE_T1 ST1_LOSS ST2 ST2_LOSS '
    'ST2_REPLY ST_OLD ST_DEAF_T0 ST_DEAF_T1 DOWN_BAD PROBE_PROTO4 ST_RXQ_S DCDC DCDC_AT_S DCDC_FAULT DCDC_FAULT_MS '
    'ST_DCDC_OFF'.split())}
PSTAT = {n: i for i, n in enumerate(
    'powered alive mode linked trial trig slot fw ota_offset boots reboots nor bad_ops erases programs radio dead '
    'service led proto1_rejects cfg_id cfg_state awake dir reset_reason crashes dropped_dirs '
    'q_win q_ok q_bad q_silent q_losses q_checkins q_links q_rseq q_req q_peer ev_bad ev_sync ev_bad_rssi down_bad'.split())}
SSTAT = dict(framesOk=0, framesBad=1, foreign=2, wakes=3, acks=4, sleeps=5, offers=6, otaData=7, aborts=8,
             closures=9, losses=10, txTimeouts=11, lateTrips=12, updatesOk=13, updatesFailed=14, paired=20,
             pairedId=21, waking=22, otaState=23, otaStatus=24, otaOffset=25, armed=26, versionKnown=27, fw=28,
             trig=29, lastLatency=30, powered=31, calibrations=32, sleepMode=33, nvsPaired=34, nvsId=35,
             lateReplies=36, flushes=37, calScheduled=38, calSkipped=39, ready=40, updating=41, phase=42,
             service=43, serviceHolds=44, idleLeft=45, serviceHeld=46, proto=47, requests=48,
             lateErrors=49, lateError=50, lateTrip=51,
             paramState=52, mark=53, sends=54, setupReason=55, slotReset=56, slotAwake=57, slotSim=58, checkins=59,
             oneWay=60, directives=61, queries=62, desiredId=63, target=64, tailKnown=65, oldKnown=66, configs=67,
             probeCfgId=68, strikes=69, overrides=70, probeSource=71, resetReason=72, muted=73, state=74,
             resetTries=75, awakeTries=76, simTries=77,
             rxqPolls=78, rxqReports=79, seqLost=80, seqJumps=81, relinks=82, windowsHeard=83, replies=84,
             repliesDropped=85, probeWin=86, probeHeard=87, probeSent=88, probeOk=89, probeBad=90, probeSilent=91,
             upLost=92, notSent=93, downLost=94, lossKnown=95, lossCause=96, prxKnown=97, prxSnf=98, prxSnfBad=99,
             prxRseq=100, discarded=101, relinkKnown=102, relinkRestarted=103)
WINK = {n: i for i, n in enumerate(
    '_ frames seqLost bad losses relinks polls reports pWin pHeard pSent pOk pBad pSilent pUpLost pNotSent pDownLost '
    'pGapMax foreign'.split())}
LATE_HOLD = 120 * S  # LINK_STATION_LATE_HOLD_US
CMD = dict(sleep=3, wake=4, hold=5, pair=6, update=7, update_off=8, latency=9, latency_off=10, config_set=15,
           config_default=16, config_retry=17, reset=19, awake=20, sim=21, rxq=22)
R_TX, R_RX, R_OUT, R_MODE, R_BOOT, R_REBOOT, R_EDGE, R_OTA, R_PAIR, R_POWER, R_CUT, R_SVC, R_LED, R_TAIL = range(1, 15)
PROBE, STATION, INTF, STATION2 = 0, 1, 2, 3
M_SNIFF, M_ACTIVE, M_TRIGGERED, M_RELEASING, M_OTA = range(5)
B_NONE, B_NORMAL, B_TRIAL, B_FALLBACK = range(4)
OTA_IDLE, OTA_OFFERED, OTA_TRANSFER, OTA_VERIFY, OTA_DONE, OTA_FAILED = range(6)
ST_OLD_VERSION = 0xFD
FREE, TRIP, OFF = 3, 5, 4  # output bits: READY | loop closed << 1 | trip << 2
HB_AIR, TRIG_AIR, REL_AIR, ACK_AIR, OTA_REQ_AIR, OTA_DATA_AIR = 3520, 3520, 3840, 3040, 4160, 10880  # RELEASED: + age_us
# Co-simulation defaults (link_sim_wasm.cpp reset()).
IRQ_LAT, LEAD_COLD, LEAD_HOT, ST_FEED, ST_REPLY, ST_TURN, ST_CAL, ST_CAL_DEFER = 25, 1000, 200, 150, 400, 50, 800, 10000
# Protocol 4: a probe-initiated sniff follows the check-in (the slot's frame with the status tail and a 3 ms window).
CHECKIN = LEAD_COLD + 4800 + 3000 + 1000

REC = struct.Struct('<QIIII8s')
Rec = namedtuple('Rec', 't kind a b c d')
Tx = namedtuple('Tx', 't end src type L flags id body')
Rx = namedtuple('Rx', 't dst type status id')
report = {}


class Sim:
    def __init__(self, seed=1, loss=0.0, bases=(0, 0), ppm=(0.0, 0.0), **params):
        self.store = wasmtime.Store(ENGINE)
        self.e = wasmtime.Instance(self.store, MODULE, []).exports(self.store)
        self.mem = self.e['memory']
        self.c('__wasm_call_ctors')
        self.c('reset')
        self.set('SEED', seed)
        self.set('LOSS', round(loss * 65536))
        self.set('PROBE_BASE', bases[0]); self.set('STATION_BASE', bases[1])
        self.set('PROBE_PPB', round(ppm[0] * 1000)); self.set('STATION_PPB', round(ppm[1] * 1000))
        for k, v in params.items():
            self.set(k, v)
        self.c('start')
        self.recs = []
        self.cut = set()
        self.pscale = 1.0 / (1.0 + ppm[0] * 1e-6)  # true us per probe us (its sleeps)

    def c(self, name, *args):
        return self.e[name](self.store, *args)

    def u(self, name, *args):
        return self.c(name, *args) & 0xFFFFFFFF

    def set(self, name, v):
        self.c('set_param', P[name], (v & 0xFFFFFFFF) - (WRAP if v & 0x80000000 else 0))

    def ps(self, name):
        return self.u('probe_stat', PSTAT[name])

    def ss(self, name):
        return self.u('station_stat', SSTAT[name])

    def now(self):
        return self.c('now') % 2**64

    def write(self, ptr, data, off=0):
        self.mem.write(self.store, bytes(data), self.u(ptr) + off)

    def flash(self, addr, n):
        p = self.u('flash_ptr') + addr
        return bytes(self.mem.read(self.store, p, p + n))

    def factory(self, version=V1, size=12000):
        """Slot A as the factory HEX leaves it: seq 1, confirmed."""
        self.write('flash_ptr', pl.set_state(pl.make_image(0, version, pl.body(size, 1)), seq=1, confirmed=True),
                   pl.SLOT_BASE[0])

    def bundle(self, data):
        assert len(data) <= self.u('bundle_size')
        self.write('bundle_ptr', data)
        return self.u('set_bundle', len(data))

    def cmd(self, name, arg=0):
        return self.u('station_cmd', CMD[name], arg)

    def power(self, node, on):
        self.c('probe_power' if node == PROBE else 'station_power', int(on))

    def contact(self, *ts):
        for t in ts:
            assert self.c('contact_at', t) == 1, t

    def run(self, until):
        r = self.c('run', until)
        assert r == 0, 'simulation overflow/livelock %d' % r
        n, p = self.u('log_count'), self.u('log_ptr')
        raw = bytes(self.mem.read(self.store, p, p + 32 * n))
        for i in range(n):
            rec = Rec(*REC.unpack_from(raw, 32 * i))
            self.recs.append(rec)
            if rec.kind == R_CUT:
                self.cut.add(rec.a)
        self.c('log_clear')

    def runfor(self, dt):
        self.run(self.now() + dt)

    # ---- Log views ------------------------------------------------------------------------
    def of(self, kind, since=0, until=2**64):
        return [r for r in self.recs if r.kind == kind and since <= r.t < until]

    def tx(self, src=None, types=None, since=0, until=2**64, whole=True):
        out = []
        for r in self.of(R_TX, since, until):
            x = Tx(r.t, r.t + r.c, r.a & 0xFF, r.a >> 8 & 0xFF, r.a >> 16 & 0xFF, r.a >> 24, r.b, r.d)
            if (src is None or x.src == src) and (types is None or x.type in types) and not (whole and x.id in self.cut):
                out.append(x)
        return out

    def rx(self, dst=None, types=None, since=0, until=2**64, good=True):
        out = [Rx(r.t, r.a & 0xFF, r.a >> 8 & 0xFF, r.a >> 16 & 0xFF, r.b) for r in self.of(R_RX, since, until)]
        return [x for x in out if (dst is None or x.dst == dst) and (types is None or x.type in types) and
                (not good or x.status == 0)]

    def outs(self, since=0, until=2**64):
        return [(r.t, r.a) for r in self.of(R_OUT, since, until)]

    def out_at(self, t):
        self.run(self.now())  # fetch records logged by a power change or command
        v = OFF
        for r in self.of(R_OUT):
            if r.t <= t:
                v = r.a
        return v

    def modes(self, since=0, until=2**64):
        return [(r.t, r.a & 0xFF, r.a >> 8 & 1, r.a >> 9 & 1, r.b) for r in self.of(R_MODE, since, until)]

    def leds(self, since=0, until=2**64):
        """Probe LED changes: (t, level)."""
        return [(r.t, r.a) for r in self.of(R_LED, since, until)]

    def svc(self, since=0, until=2**64):
        """Station service-policy changes: (t, phase, flag in the ACKs, serviceHolds)."""
        return [(r.t, r.a & 0xFF, r.a >> 8 & 1, r.b) for r in self.of(R_SVC, since, until)]

    def boots(self, since=0):
        return [(r.t, r.a & 0xFF, r.a >> 8 & 0xFF, r.a >> 16 & 0xFF, r.b) for r in self.of(R_BOOT, since)]

    def ota(self, since=0):
        return [(r.t, r.a & 0xFF, r.a >> 8 & 0xFF) for r in self.of(R_OTA, since)]

    def first_out(self, bits, since, until=2**64):
        for t, b in self.outs(since, until):
            if b == bits:
                return t
        return None

    def run_until_tx(self, src, types, step, limit):
        """Runs in steps until a transmission of src with one of types is logged that has not
        ended yet; returns it (its start may still be ahead)."""
        t_end = self.now() + limit
        while self.now() < t_end:
            i0 = len(self.recs)
            self.runfor(step)
            for r in self.recs[i0:]:
                if r.kind == R_TX and r.a & 0xFF == src and r.a >> 8 & 0xFF in types and r.t + r.c > self.now():
                    return Tx(r.t, r.t + r.c, r.a & 0xFF, r.a >> 8 & 0xFF, r.a >> 16 & 0xFF, r.a >> 24, r.b, r.d)
        raise AssertionError('no transmission of type %s within %d us' % (types, limit))

    def check_flash_rules(self):
        assert self.ps('nor') == 0 and self.ps('bad_ops') == 0, (self.ps('nor'), self.ps('bad_ops'))


def linked_pair(seed=1, loss=0.0, bases=(0, 0), ppm=(0.0, 0.0), **params):
    """Paired station on, probe booted from the factory image and linked."""
    s = Sim(seed, loss, bases, ppm, **params)
    s.factory()
    s.c('station_nvs', 1, PID)
    s.power(STATION, True)
    s.run(200 * MS + seed * 137)
    s.power(PROBE, True)
    s.runfor(1 * S)
    assert s.ps('linked') and s.ps('mode') == M_ACTIVE and s.out_at(s.now()) == FREE, s.modes()
    return s


# Clock pairs: no wrap, and both 32-bit counters wrapping a few seconds into the run, with
# crystals 20 ppm apart.
CLOCKS = (((0, 0), (0.0, 0.0)), ((WRAP - 3 * S, WRAP - 7 * S - 12345), (12.0, -8.0)))


# ---- 1. Waking and pairing ---------------------------------------------------------------
def test_boot_pairing():
    """Unpaired station already running; the probe boots at 26 phases of the WAKE cycle. The
    boot HELLO often collides with a WAKE frame; the repeated HELLO pairs within 3 s."""
    worst = 0
    for k in range(26):
        bases, ppm = CLOCKS[k % 2]
        s = Sim(seed=k + 1, bases=bases, ppm=ppm)
        s.factory()
        s.power(STATION, True)
        t0 = 300 * MS + k * 250
        s.run(t0)
        s.power(PROBE, True)
        s.runfor(4 * S)
        pair = s.of(R_PAIR)
        assert len(pair) == 1 and pair[0].a == 1 and pair[0].b == PID, k
        ready = s.first_out(FREE, t0)
        assert ready is not None and ready - t0 < 1 * S, (k, ready)
        worst = max(worst, ready - t0)
        hello = s.rx(STATION, [pl.HELLO])[0]
        assert pair[0].t >= hello.t  # paired by a HELLO
        assert s.ps('linked') and s.ps('mode') == M_ACTIVE and s.ss('nvsPaired') and s.ss('nvsId') == PID
        assert s.ss('versionKnown') and s.ss('fw') == V1 and not s.ss('waking')
        assert TRIP not in [b for _, b in s.outs()]
    report['boot_pairing_worst_us'] = worst
    print('PASS: auto-pairing at boot: 26 boot phases against the unpaired WAKE cycle, READY within %.0f ms.'
          % (worst / 1000))


def test_wake_from_sniff():
    """The probe went to sniff with no station; a station (paired, then unpaired) comes up at
    various phases of the 60 s sniff period and wakes it within one period."""
    worst = 0
    for k, paired in enumerate([True] * 6 + [False] * 4):
        bases, ppm = CLOCKS[k % 2]
        s = Sim(seed=100 + k, bases=bases, ppm=ppm)
        s.factory()
        if paired:
            s.c('station_nvs', 1, PID)
        s.power(PROBE, True)
        s.run(4 * S)
        sniff = [m for m in s.modes() if m[1] == M_SNIFF]
        boot_t = s.boots()[0][0]
        assert len(sniff) == 1 and 3 * S - 1 * MS <= sniff[0][0] - boot_t <= 3 * S + 100 * MS  # first-link timeout
        t_on = 4 * S + k * 6_100 * MS + 777 * k
        s.run(t_on)
        s.power(STATION, True)
        s.runfor(62 * S)
        ready = s.first_out(FREE, t_on)
        assert ready is not None and ready - t_on <= 60 * S + 3 * S + 50 * MS, (k, ready)
        # The probe heard a WAKE in its sniff window and answered at once with HELLO, inside
        # the station's RX gap.
        hello = s.tx(PROBE, [pl.HELLO], since=t_on)[0]
        wake = [w for w in s.tx(STATION, [pl.WAKE], since=t_on) if w.end <= hello.t][-1]
        assert hello.t - wake.end <= 400 and wake.flags == (0 if paired else 1)
        assert s.rx(STATION, [pl.HELLO], since=t_on)[0].id == hello.id
        assert s.ps('linked') and s.ss('paired') and s.ss('pairedId') == PID
        worst = max(worst, hello.t - t_on)
    report['wake_from_sniff_worst_us'] = worst
    print('PASS: waking a sleeping probe (paired and broadcast WAKE): HELLO right after a WAKE, worst %.1f s '
          'after station power-up.' % (worst / S))


# ---- 2. READY under loss -------------------------------------------------------------------
def test_ready_under_loss():
    for (bases, ppm), loss in zip(CLOCKS, (0.05, 0.10)):
        s = linked_pair(seed=7, loss=loss, bases=bases, ppm=ppm)
        t0 = s.now()
        s.runfor(120 * S)
        # READY drops only after 350 ms without a valid frame (three heartbeats lost in a
        # row: at 10 % loss about once per 100 s) and returns with the next frame.
        outs = s.outs(t0)
        got = [x.t for x in s.rx(STATION, since=t0)]
        drops = [t for t, b in outs if b == OFF]
        assert [b for _, b in outs] == [OFF, FREE] * len(drops), outs
        for t in drops:
            last = max(x for x in got if x < t)
            assert 350 * MS <= t - last <= 350 * MS + 100, t - last
            back = [b for b, v in outs if v == FREE and b > t][0]
            assert 0 < back - min(x for x in got if x > t) <= 200
        # Seeded: matches the loss pattern (with the station's RX quality polls of protocol 5 none at 10 % either).
        assert len(drops) == 0, (loss, len(drops))
        report['ready_loss_%d_drops_per_120s' % round(loss * 100)] = len(drops)
        hb = s.rx(STATION, [pl.HEARTBEAT], since=t0)
        sent = s.tx(PROBE, [pl.HEARTBEAT], since=t0)
        assert len(sent) == 1200 and abs(len(hb) / len(sent) - (1 - loss)) < 0.04, (len(hb), len(sent))
        assert s.ps('linked') and s.ps('mode') == M_ACTIVE and not [m for m in s.modes(t0) if m[1] == M_SNIFF]
        # Every ACKWIN frame the station received was answered.
        asked = [x for x in s.rx(STATION, since=t0) if x.type in (pl.HEARTBEAT,)]
        acks = s.tx(STATION, [pl.ACK], since=t0)
        win = [x for x in sent if x.flags & pl.F_ACKWIN]
        assert len(win) == 240 and len(acks) == len([x for x in asked if any(w.id == x.id for w in win)])
        report['ready_loss_%d_rx_ratio' % round(loss * 100)] = round(len(hb) / len(sent), 3)
    print('PASS: READY under 5 %% / 10 %% random frame loss for 120 s each: drops (%d / %d) only after 350 ms '
          'without a frame, back with the next one; probe stays linked; every received ACKWIN answered.'
          % (report['ready_loss_5_drops_per_120s'], report['ready_loss_10_drops_per_120s']))


# ---- 3. Contact latency --------------------------------------------------------------------
def closure_cycle(s, n, rng, fixed=None, lossy=False):
    """n closures at random phases; returns (latency, release latency, station busy) lists.
    lossy: frames may be lost (collisions), so a few more frames may be needed."""
    lat, rel, busy = [], [], []
    closures0, trig0 = s.ss('closures'), s.ps('trig')
    # Release: an opening edge while a TRIGGERED of the burst is on air waits for that frame
    # (cold start + air time); one just after a CONTACT heartbeat with a reply window was issued
    # that it could not abort (a bounce at the release leaves the closure unsettled, and then
    # edges do not abort heartbeats) waits for that heartbeat and the station's ACK; RELEASED
    # follows with the radio on. Any later edge, or the 2 ms debounce from sleep, gives less.
    lead_cold, lead_hot = s.c('get_param', P['LEAD_COLD']), s.c('get_param', P['LEAD_HOT'])
    wait = max(lead_cold + TRIG_AIR, 2000 + lead_cold, lead_cold + HB_AIR + ST_REPLY + ACK_SVC_AIR)
    rel_max = wait + lead_hot + REL_AIR + ST_FEED + 10
    for i in range(n):
        tc = s.now() + 150 * MS + rng.randrange(400 * MS)
        hold = rng.choice((800, 5 * MS, 40 * MS, 300 * MS, 1500 * MS))
        bounce = i % 3 == 0
        edges = [tc]  # every edge toggles the contact: closed, open, closed, ...
        if bounce:  # chatter right after the closure and at the release
            edges += [tc + 120, tc + 300]
        to = tc + hold + (600 if bounce else 0)
        edges.append(to)
        if bounce:
            edges += [to + 150, to + 400]
        s.contact(*edges)
        s.run(to + 2 * S)
        rel_open = edges[-1]
        t_trip = s.first_out(TRIP, tc)
        assert t_trip is not None and t_trip < rel_open + 50 * MS, (i, s.outs(tc))
        first = s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)[0]
        st_busy = any(x.t < first.t + 320 and x.end > first.t for x in s.tx(STATION, since=tc - 20 * MS, whole=False))
        lat.append(t_trip - tc)
        busy.append(st_busy)
        if lossy:
            assert t_trip - tc <= 15000, (i, t_trip - tc)
        elif fixed is None:
            assert t_trip - tc <= (8000 if st_busy else 5000), (i, t_trip - tc, st_busy)
        t_free = s.first_out(FREE, t_trip)
        assert t_free is not None
        rel.append(t_free - rel_open)
        if fixed is None:
            # lossy: up to two of the three RELEASED repeats lost, each one costs a repeat
            lossy_max = rel_max + 2 * (lead_hot + REL_AIR)
            assert 2000 + REL_AIR <= t_free - rel_open <= (lossy_max if lossy else rel_max), (i, t_free - rel_open)
        else:  # the delayed trip is still shown for minTripUs (2 ms, less the poll jitter)
            assert t_free - t_trip >= 2000 - 100, t_free - t_trip
            assert t_free - rel_open <= max(rel_max, t_trip + 2000 + 200 - rel_open)
        assert [b for _, b in s.outs(tc, t_free + 1)] in ([TRIP, FREE],) or fixed is not None or lossy, s.outs(tc)
    assert s.ss('closures') - closures0 == n and (s.ps('trig') - trig0) % 256 == n % 256
    assert s.ss('trig') == s.ps('trig')
    return lat, rel, busy


def aimed_closures(s):
    """Closures aimed at the preamble of a heartbeat, at a heartbeat after its sync word, and
    at the reply window just before and during the station's ACK. The heartbeat is aborted
    and TRIGGERED goes out at once, but a receiver that has locked onto a sync word (the
    station on the cut heartbeat) or is transmitting (the ACK) misses the first TRIGGERED;
    the back-to-back second one trips. Returns the latencies."""
    out = []
    step = 500 * MS * s.pscale  # 5 heartbeat periods of the probe's clock
    for aim in ('hb_preamble', 'hb_tx', 'before_ack', 'during_ack'):
        s.runfor(1 * S)
        win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
        n = 1
        while win.t + n * step < s.now() + 20 * MS:
            n += 1
        nxt = win.t + round(n * step)
        end = nxt + HB_AIR
        tc = {'hb_preamble': nxt + 600, 'hb_tx': nxt + 1500, 'before_ack': end + 300, 'during_ack': end + 1500}[aim]
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        hb = s.tx(PROBE, [pl.HEARTBEAT], since=nxt - 1000, until=nxt + 1000, whole=False)
        assert len(hb) == 1 and abs(hb[0].t - nxt) < 100, (aim, hb, nxt)
        trip = s.first_out(TRIP, tc) - tc
        first = s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)[0]
        heard = s.rx(STATION, [pl.TRIGGERED], since=tc)[0].id == first.id
        assert first.t - tc <= 25 + 260 + 10  # interrupt latency + TX start-up with the radio on
        if aim.startswith('hb'):
            assert hb[0].id in s.cut
        else:
            assert s.tx(STATION, [pl.ACK], since=end, until=end + 1000)
        if aim == 'hb_preamble':
            assert heard and trip <= 25 + 260 + TRIG_AIR + 150 + 10, (aim, trip)
        else:
            assert not heard and trip <= 25 + 260 + 2 * TRIG_AIR + 260 + 150 + 10, (aim, trip)
        out.append(trip)
    return out


def test_contact_latency():
    import random
    rng = random.Random(1310)
    all_lat, all_rel = [], []
    n_rand = n_aim = n_chat = 0
    for k, (bases, ppm) in enumerate(CLOCKS):
        s = linked_pair(seed=21 + k, bases=bases, ppm=ppm, LEAD_COLD=1300, LEAD_HOT=260)
        lat, rel, busy = closure_cycle(s, 30, rng)
        aimed = aimed_closures(s)
        all_lat += lat + aimed; all_rel += rel
        n_rand += len(lat); n_aim += len(aimed)
        n_chat += len(range(0, len(lat), 3))  # closure_cycle chatters on every third closure
        assert s.ps('linked') and s.ss('lateTrips') == 0
    report['trip_latency_us'] = dict(min=min(all_lat), max=max(all_lat), mean=round(sum(all_lat) / len(all_lat)))
    report['release_latency_us'] = dict(min=min(all_rel), max=max(all_rel))
    print('PASS: %d closures: trip %d..%d us after the edge (%d at random phases, %d of them with chatter, %d aimed at '
          'heartbeats on air and at the station\'s ACK); the %d random ones release %d..%d us after the last opening '
          'edge, one trip each.' % (n_rand + n_aim, min(all_lat), max(all_lat), n_rand, n_chat, n_aim, n_rand,
                                    min(all_rel), max(all_rel)))
    # Fixed-latency mode: the trip appears budget after the edge, whatever the radio did.
    for k, (bases, ppm) in enumerate(CLOCKS):
        s = linked_pair(seed=31 + k, bases=bases, ppm=ppm, LEAD_COLD=1300, LEAD_HOT=260)
        assert s.cmd('latency', 8000) == 0
        lat, _, _ = closure_cycle(s, 20, rng, fixed=8000)
        assert all(0 <= x - 8000 <= 120 for x in lat), lat
        assert s.ss('lateTrips') == 0 and 7990 <= s.ss('lastLatency') <= 8010
    print('PASS: fixed-latency mode: 40 trips 8000..8120 us after the contact edge (learned TX start-up delay).')


def test_recalibration_closure():
    """X1: the station's linked recalibration (RX deaf ST_CAL) is deferred to ST_CAL_DEFER (10 ms)
    after its ACK to a quiet heartbeat and skipped if a sync word arrived since. It is forced due
    on every such ACK here. Closures aimed at the end of an ACKWIN heartbeat and swept across the
    station's ACK make the ACK cost the first TRIGGERED; the back-to-back second one must then
    cancel the calibration with its sync word, so they trip within the radio-on worst case, also
    with a slow hot TX lead (1 ms instead of 0.2 ms; a 5 ms deferral fails there). Closures aimed
    at the deferred calibration itself lose at most their first TRIGGERED, like a random frame
    loss."""
    lat = {'hb_end': [], 'ack': [], 'cal': [], 'ack_slow_lead': []}
    hits = 0
    for lead, aims in ((LEAD_HOT, (('hb_end', range(-40, 101, 5)), ('ack', range(400, 3441, 80)),
                                   ('cal', range(-2600, 1, 100)))),
                       (1000, (('ack', range(400, 3441, 80)),))):
        s = linked_pair(seed=131, ST_CAL_LINKED=1, LEAD_HOT=lead, ST_RXQ_S=0)  # aims at plain heartbeats (see the docstring)
        assert s.c('get_param', P['ST_CAL_DEFER']) == ST_CAL_DEFER  # Cc1101::CAL_DEFER_US
        t0, sched0, cal0 = s.now(), s.ss('calScheduled'), s.ss('calibrations')
        s.runfor(3 * S)
        assert s.ss('calScheduled') - sched0 >= 5 and s.ss('calibrations') - cal0 == s.ss('calScheduled') - sched0
        acks = s.tx(STATION, [pl.ACK], since=t0)
        assert len(acks) >= 5 and s.ss('calSkipped') == 0
        # Radio-on worst case: TRIGGERED #1 lost, the back-to-back #2 heard.
        hot_max = IRQ_LAT + lead + TRIG_AIR + lead + TRIG_AIR + ST_FEED + 10
        # One lost TRIGGERED from a sleeping probe (cold radio start).
        cold_max = IRQ_LAT + LEAD_COLD + TRIG_AIR + lead + TRIG_AIR + ST_FEED + 10
        for aim, offsets in aims:
            for off in offsets:
                s.runfor(1 * S)
                win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
                nxt = win.t + 500 * MS
                while nxt < s.now() + 20 * MS:
                    nxt += 500 * MS
                end = nxt + HB_AIR
                if aim in ('hb_end', 'ack'):
                    tc = end + off  # 'ack': the station's ACK is on air from end + 400 to end + 3440
                else:
                    s.run(end + ST_FEED + 1)  # the ACK is decided; its end fixes the calibration time
                    ack = s.tx(STATION, [pl.ACK], since=end, until=end + 1 * MS)
                    assert len(ack) == 1, ack
                    tc = ack[0].end + ST_CAL_DEFER + off
                cal_before = s.ss('calibrations')
                s.contact(tc, tc + 50 * MS)
                s.run(tc + 1 * S)
                trip = s.first_out(TRIP, tc) - tc
                trigs = [x.id for x in s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)]
                heard = trigs.index(s.rx(STATION, [pl.TRIGGERED], since=tc)[0].id)
                key = aim if lead == LEAD_HOT else aim + '_slow_lead'
                if aim in ('hb_end', 'ack'):
                    assert heard <= 1 and trip <= hot_max, (aim, lead, off, trip, heard)
                else:
                    cal = s.ss('calibrations') > cal_before
                    assert heard <= 1 and trip <= (cold_max if cal and heard else hot_max), (aim, off, trip, cal, heard)
                    hits += int(cal and heard == 1)
                lat[key].append(trip)
    assert hits >= 5, hits  # the aimed closures did hit the calibration
    hot_slow = IRQ_LAT + 1000 + TRIG_AIR + 1000 + TRIG_AIR + ST_FEED + 10
    report['recal_closure_trip_us'] = dict(hb_end_max=max(lat['hb_end']), ack_max=max(lat['ack']),
                                           ack_slow_lead_max=max(lat['ack_slow_lead']), cal_max=max(lat['cal']),
                                           cal_hits=hits)
    print('PASS: linked recalibration (forced due on every quiet ACK, run %d ms after it): %d closures at the end of '
          'the ACKWIN heartbeat and %d across the station\'s ACK lose at most one TRIGGERED, trip within %d us (bound '
          '%d; with a 1 ms hot TX lead %d us, bound %d); %d closures aimed at the deferred calibration lose at most '
          'one TRIGGERED (%d hit it, worst %d us).'
          % (ST_CAL_DEFER // 1000, len(lat['hb_end']), len(lat['ack']), max(lat['hb_end'] + lat['ack']),
             IRQ_LAT + 2 * (LEAD_HOT + TRIG_AIR) + ST_FEED + 10, max(lat['ack_slow_lead']), hot_slow, len(lat['cal']),
             hits, max(lat['cal'])))


def test_late_trip():
    """The late-trip error end to end: a closure whose whole TRIGGERED burst is lost (the channel
    jammed for 30 ms at the touch) reaches the station only with the first CONTACT heartbeat,
    100 ms after the edge. The station then drops READY with the trip (never a trip with READY
    high: the machine sees the measurement fail) and keeps it low until 2 minutes after the
    release; the next closure is timely and normal again."""
    s = linked_pair(seed=191)
    tc = s.now() + 1 * S + 37
    s.run(tc - 1)
    closures = s.ss('closures')
    s.set('LOSS', 65536)  # every frame lost
    s.contact(tc)
    s.run(tc + 30 * MS)
    s.set('LOSS', 0)
    s.run(tc + 1 * S)
    burst = s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)
    assert len(burst) == 5 and burst[-1].end - tc < 20 * MS and not s.rx(STATION, [pl.TRIGGERED], since=tc)
    assert s.ss('closures') == closures + 1 and s.ss('lateError') and s.ss('lateTrip') == 0
    outs = s.outs(tc)
    assert outs and outs[0][1] == OFF, outs
    assert 100 * MS <= outs[0][0] - tc <= 100 * MS + LEAD_COLD + HB_AIR + ST_FEED + 1 * MS, outs[0][0] - tc
    assert TRIP not in [b for _, b in outs] and s.ps('linked')
    t_rel = s.now()
    s.contact(t_rel)
    s.run(t_rel + LATE_HOLD - 1 * S)
    assert s.out_at(s.now()) == OFF and s.ss('lateError')
    s.run(t_rel + LATE_HOLD + 1 * S)
    free = s.first_out(FREE, t_rel)
    assert free and LATE_HOLD <= free - t_rel <= LATE_HOLD + 20 * MS, free and free - t_rel
    tc2 = s.now() + 50 * MS + 37
    s.contact(tc2, tc2 + 300 * MS)
    s.run(tc2 + 1 * S)
    t_trip = s.first_out(TRIP, tc2)
    assert t_trip and t_trip - tc2 <= 8 * MS and not s.ss('lateError') and s.out_at(s.now()) == FREE
    assert s.ss('lateErrors') == 1
    report['late_trip'] = dict(error_at_us=outs[0][0] - tc, ready_back_after_release_us=free - t_rel)
    print('PASS: late trip end to end: a closure whose 5 TRIGGERED are all lost reaches the station with the first '
          'CONTACT heartbeat (%.1f ms after the edge): READY drops with the trip, never a trip with READY high; READY '
          'back %.3f s after the release; the next closure trips in %d us as usual.'
          % ((outs[0][0] - tc) / 1000, (free - t_rel) / S, t_trip - tc2))


def test_closed_at_arming():
    """CORE4: a contact that closed while the input was disarmed (sniff), or is closed at
    reset, counts as an edge when the input is armed: the probe sends TRIGGERED before any
    HELLO, and the station never shows the probe free before the trip. When it closed is
    unknown (age_us 0xFFFF; a reset during a touch must not look like a timely trip), so the
    station latches the late-trip error: READY stays low until 2 minutes after the release."""
    for k, (bases, ppm) in enumerate(CLOCKS):
        # a) Closed during sniff, then woken by the paired station.
        s = Sim(seed=121 + k, bases=bases, ppm=ppm)
        s.factory()
        s.c('station_nvs', 1, PID)
        s.power(PROBE, True)
        s.run(4 * S)
        assert s.ps('mode') == M_SNIFF
        s.contact(5 * S + 777 * k)  # closes while disarmed: not seen
        s.run(6 * S)
        assert s.ps('mode') == M_SNIFF and not s.tx(PROBE, since=4 * S)
        t_on = s.now()
        s.power(STATION, True)
        s.runfor(61 * S)
        wake = s.rx(PROBE, [pl.WAKE], since=t_on)[0]  # in the sniff window: armed right after it
        s.run(wake.t + 10 * S + 500 * MS)
        first = s.tx(PROBE, since=t_on, whole=False)[0]
        assert first.type == pl.TRIGGERED and first.t - wake.t <= LEAD_HOT + 10, (first, wake)
        assert len(s.tx(PROBE, [pl.TRIGGERED], since=t_on, whole=False)) == 5
        hello = s.tx(PROBE, [pl.HELLO], since=t_on, whole=False)
        # The first CONTACT heartbeat slot, 100 ms after the arm time.
        assert hello and 90 * MS <= hello[0].t - wake.t <= 100 * MS + LEAD_COLD + 10 * MS, hello[0].t - wake.t
        # No edge estimate: the late-trip error from the first frame, READY low and the loop open
        # all the time (never free, and no trip shown as if it were timely).
        assert s.ss('lateError') and s.ss('lateErrors') == 1 and s.ss('lateTrip') == 0 and s.ss('lastLatency') == 0
        assert {b for _, b in s.outs(t_on)} <= {OFF}, s.outs(t_on)
        assert s.ss('closures') == 1 and s.ps('linked')
        t_rel = s.now()
        s.contact(t_rel)
        s.run(t_rel + LATE_HOLD - 1 * S)
        assert s.out_at(s.now()) == OFF and s.ss('lateError') and s.ps('linked')
        s.run(t_rel + LATE_HOLD + 1 * S)
        free = s.first_out(FREE, t_rel)
        assert free and LATE_HOLD <= free - t_rel <= LATE_HOLD + 20 * MS, free and free - t_rel  # from the RELEASED
        assert not s.ss('lateError') and s.out_at(s.now()) == FREE
        # b) Closed at reset with the station on: TRIGGERED first, age_us 0xFFFF (no closure time).
        s = Sim(seed=125 + k, bases=bases, ppm=ppm)
        s.factory()
        s.c('station_nvs', 1, PID)
        s.power(STATION, True)
        s.contact(100 * MS)
        s.run(200 * MS)
        s.power(PROBE, True)
        s.runfor(2 * S)
        boot = s.boots()[0][0]
        first = s.tx(PROBE, whole=False)[0]
        assert first.type == pl.TRIGGERED and first.t - boot <= LEAD_COLD + 10, first
        assert s.rx(STATION, [pl.TRIGGERED]) and s.ss('lateError') and s.ss('lateTrip') == 0
        outs = [b for _, b in s.outs()]
        assert FREE not in outs and TRIP not in outs, s.outs()
    print('PASS: contact already closed when the input is armed (closed during sniff and woken by the station, '
          'closed at reset): TRIGGERED goes first with age_us saturated (closure time unknown), HELLO 100 ms later; '
          'the station latches the late-trip error: READY low and the loop open from the first frame, never free, '
          'free again 2 minutes after the release.')


# ---- 4. SLEEP, station power loss, probe battery pull ---------------------------------------
def test_sleep_command():
    for bases, ppm in CLOCKS:
        s = linked_pair(seed=41, bases=bases, ppm=ppm)
        t = s.now() + 123 * MS
        s.run(t)
        assert s.cmd('sleep') == 0
        s.runfor(70 * S)
        slp = s.tx(STATION, [pl.SLEEP], since=t)
        assert len(slp) >= 1 and slp[0].t - t <= 500 * MS + 10 * MS
        got = s.rx(PROBE, [pl.SLEEP], since=t)[0]
        sniff = [m for m in s.modes(t) if m[1] == M_SNIFF]
        assert sniff and sniff[0][0] == got.t  # straight to sniff on the SLEEP frame
        last = s.rx(STATION, since=t)[-1]
        assert last.t < got.t
        # READY drops at the command (the probe is told to disarm its input), not 350 ms
        # after the last frame, and stays low until probe wake.
        assert s.first_out(OFF, t - 1) == t and [b for _, b in s.outs(t)] == [OFF], s.outs(t)
        assert not s.ss('ready')
        assert not s.tx(PROBE, since=got.t + 1) and not s.tx(STATION, [pl.WAKE], since=t)
        assert s.ss('sleepMode') and not s.ss('waking')
        t2 = s.now()
        assert s.cmd('wake') == 0
        s.runfor(62 * S)
        ready = s.first_out(FREE, t2)
        assert ready is not None and ready - t2 <= 60 * S + 50 * MS
        assert s.ps('linked') and not s.ss('sleepMode')
    print('PASS: probe sleep: READY drops at the command, SLEEP in the next reply window, probe in sniff, no '
          'radio traffic; probe wake brings it back within one sniff period.')


def test_station_power_loss():
    for bases, ppm in CLOCKS:
        s = linked_pair(seed=51, bases=bases, ppm=ppm)
        t = s.now() + 456 * MS
        s.run(t)
        s.power(STATION, False)
        assert s.out_at(s.now()) == OFF
        s.runfor(32 * S)
        last = s.rx(PROBE)[-1]
        sniff = [m for m in s.modes(t) if m[1] == M_SNIFF]
        assert len(sniff) == 1 and 30 * S <= sniff[0][0] - last.t <= 30 * S + 100 * MS + CHECKIN, sniff[0][0] - last.t
        assert not s.tx(PROBE, since=sniff[0][0])
        # Power returns: the probe is woken within one sniff period.
        t2 = s.now()
        s.power(STATION, True)
        s.runfor(62 * S)
        ready = s.first_out(FREE, t2)
        assert ready is not None and ready - t2 <= 60 * S + 50 * MS and s.ps('linked')
    print('PASS: station power loss: outputs off at once, probe back in sniff 30 s after the last station frame, '
          'relinked within one sniff period after power returns.')


def test_battery_pull():
    import random
    rng = random.Random(77)
    n_drop = n_keep = 0
    for k, (bases, ppm) in enumerate(CLOCKS * 4):
        s = linked_pair(seed=61 + k, bases=bases, ppm=ppm)
        # A few closures first, so trig_count differs from the 0 a restarted probe sends.
        closure_cycle(s, 3, rng)
        closures, flushes = s.ss('closures'), s.ss('flushes')
        t = s.now() + rng.randrange(100 * MS)
        s.run(t)
        s.power(PROBE, False)
        off = rng.choice((50 * MS, 300 * MS, 2 * S, 5 * S))
        s.runfor(off)
        last = s.rx(STATION, until=t + 1)[-1]
        t2 = s.now()
        s.power(PROBE, True)
        s.runfor(2 * S)
        # Judged after the re-insertion: READY drops only if no frame came within the 350 ms
        # link timeout, i.e. if the gap from the last frame to the first one after the
        # re-insertion (the pull plus the boot and its HELLO) is longer.
        gap = s.rx(STATION, since=t2)[0].t - last.t
        drop = s.first_out(OFF, t)
        if drop is not None:
            assert 350 * MS - 100 <= drop - last.t <= 350 * MS + 100 and gap > 350 * MS - 100, (k, off, drop - last.t)
            assert s.ss('flushes') == flushes + 1  # the RX FIFO is flushed once when the link drops
            ready = s.first_out(FREE, drop)
            assert ready is not None and ready - t2 < 500 * MS, (k, off)
            n_drop += 1
        else:
            assert gap < 350 * MS + 100 and s.ss('flushes') == flushes, (k, off, gap)
            n_keep += 1
        assert drop is not None or off <= 400 * MS, (k, off)  # every pull longer than 400 ms drops READY
        assert TRIP not in [b for _, b in s.outs(t)] and s.ss('closures') == closures  # no false trip
        assert s.ps('linked') and s.ps('trig') == 0 and s.ss('trig') == 0
        report.setdefault('battery_pulls', []).append((off // MS, round(gap / MS, 1), drop is not None))
    print('PASS: probe battery pull, %d pulls of 50 ms to 5 s: the %d with more than 350 ms from the last frame to the '
          'first one after re-insertion (every pull longer than 400 ms among them) drop READY 350 ms after the last '
          'frame (station RX restarted once) and get it back within 500 ms of the re-insertion, the other %d keep it; '
          'no false trip (trig_count resync).' % (n_drop + n_keep, n_drop, n_keep))


def test_pair_command():
    """`probe pair` while the probe is active. The unpaired station pairs only on a HELLO, so it
    stops answering; the probe's link times out 30 s after the last station reply, and its first
    sniff, one sniff period (60 s) later, hears the broadcast WAKE: paired about 90 s after the
    command. Re-inserting the battery pairs at once (a booting probe sends HELLO)."""
    worst = 0
    for k, (bases, ppm) in enumerate(CLOCKS):
        s = linked_pair(seed=71 + k, bases=bases, ppm=ppm)
        t = s.now() + 234 * MS
        s.run(t)
        last_ack = s.tx(STATION, [pl.ACK], until=t)[-1]
        assert s.cmd('pair') == 0 and not s.ss('paired')
        s.runfor(95 * S)
        pairs = s.of(R_PAIR, since=t)
        assert [(r.a, r.b) for r in pairs] == [(0, 0), (1, PID)], pairs
        sniff = [m for m in s.modes(t) if m[1] == M_SNIFF]
        assert sniff and 30 * S <= sniff[0][0] - last_ack.end <= 30 * S + 100 * MS + CHECKIN, sniff
        hello = s.rx(STATION, [pl.HELLO], since=t)[0]
        assert 60 * S - 100 * MS <= hello.t - sniff[0][0] <= 60 * S + 50 * MS, hello.t - sniff[0][0]
        assert pairs[1].t - t <= 30 * S + 60 * S + 500 * MS and s.ps('linked') and s.out_at(s.now()) == FREE
        assert not s.tx(STATION, [pl.ACK], since=t, until=hello.t)  # nothing answered meanwhile
        worst = max(worst, pairs[1].t - t)
        # Battery re-insertion right after the command: paired by the boot HELLO.
        assert s.cmd('pair') == 0
        t2 = s.now() + 50 * MS
        s.run(t2)
        s.power(PROBE, False)
        s.runfor(100 * MS)
        t3 = s.now()
        s.power(PROBE, True)
        s.runfor(2 * S)
        pairs = s.of(R_PAIR, since=t3)
        assert pairs and pairs[-1].a == 1 and pairs[-1].b == PID and pairs[-1].t - t3 < 500 * MS, pairs
    report['pair_command_repair_us'] = worst
    print('PASS: probe pair with the probe active: re-paired %.1f s later (30 s link timeout + one 60 s sniff '
          'period, nothing answered meanwhile); a battery re-insertion pairs within 0.5 s.' % (worst / S))


# ---- 5. OTA ------------------------------------------------------------------------------------
def image_slice(img):
    """Header + body without the state words (programmed on the probe)."""
    return img[:pl.OFF_SEQ] + img[pl.OFF_REJECTED + 4:]


def test_ota_under_loss():
    body_a, body_b = pl.body(24000, 11), pl.body(24100, 12)
    data = pl.make_bundle(V2, body_a, body_b)
    img_b = pl.make_image(1, V2, body_b)
    for k, ((bases, ppm), loss) in enumerate(zip(CLOCKS, (0.05, 0.08))):
        s = linked_pair(seed=71 + k, loss=loss, bases=bases, ppm=ppm)
        assert s.bundle(data) == 1
        t0 = s.now()
        assert s.cmd('update') == 0
        # Close the contact once while the image is being transferred.
        s.runfor(3 * S)
        assert s.ss('otaState') == OTA_TRANSFER and s.ps('mode') == M_OTA
        tc = s.now() + 1234
        s.contact(tc, tc + 30 * MS)
        s.runfor(60 * S)
        # READY is low during the transfer; the closure still aborts it and is reported (READY
        # comes back with the trip), then the update is offered again.
        ota = s.ota(t0)
        t_x = [t for t, st, _ in ota if st == OTA_TRANSFER and t < tc][0]
        assert s.out_at(tc) == OFF and all(b == OFF for _, b in s.outs(t_x, tc)), s.outs(t_x, tc)
        t_trip = s.first_out(TRIP, tc)
        assert t_trip is not None and t_trip < tc + 30 * MS, s.outs(tc, tc + 100 * MS)
        report['ota_loss_%d_trip_us' % round(loss * 100)] = t_trip - tc
        states = [st for _, st, _ in ota]
        assert states[0] == OTA_OFFERED and OTA_TRANSFER in states and states[-2:] == [OTA_VERIFY, OTA_DONE], states
        assert s.ss('updatesOk') == 1 and s.ss('updatesFailed') == 0 and not s.ss('armed')
        assert s.ss('offers') >= 2  # the closure aborted the first transfer; offered again later
        done = ota[-1][0]
        # From the restarted transfer until the verdict (trial boot and confirmation included)
        # READY stays low; it returns with the verdict.
        t_x2 = [t for t, st, _ in ota if st == OTA_TRANSFER and t > tc][0]
        assert s.out_at(t_x2) == OFF and all(b == OFF for _, b in s.outs(t_x2, done)), s.outs(t_x2, done)
        assert s.out_at(done) == FREE
        boots = s.boots()
        assert [(b[1], b[2], b[4]) for b in boots] == [(B_NORMAL, 0, V1), (B_TRIAL, 1, V2)], boots
        assert s.ps('slot') == 1 and s.ps('fw') == V2 and not s.ps('trial') and s.ps('linked')
        hdr = s.flash(pl.SLOT_BASE[1], pl.HEADER_SIZE)
        seq, pending, trial, confirmed, rejected = struct.unpack_from('<5I', hdr, pl.OFF_SEQ)
        assert (seq, pending, trial, confirmed, rejected) == (2, 0, 0xFFFFFFFE, 0, 0xFFFFFFFF)
        assert image_slice(s.flash(pl.SLOT_BASE[1], len(img_b))) == image_slice(img_b)
        s.check_flash_rules()
        # The station stayed linked until the verdict (OTA frames count as link traffic): never
        # 350 ms without a valid frame.
        got = [x.t for x in s.rx(STATION, since=t0, until=done + 1)]
        assert max(b - a for a, b in zip(got, got[1:])) < 350 * MS
        report['ota_loss_%d_seconds' % round(loss * 100)] = round((done - t0) / S, 1)
        # Not offered again after the success.
        offers0, t1 = s.ss('offers'), s.now()
        s.runfor(5 * S)
        assert s.ps('linked') and s.ss('offers') == offers0 and s.ss('otaState') == OTA_DONE
        assert not s.tx(STATION, [pl.OTA_OFFER], since=t1) and s.tx(STATION, [pl.ACK], since=t1)
    print('PASS: OTA of a 24 KiB image at 5 %% and 8 %% loss (%.1f s, %.1f s): READY low from the transfer until '
          'the verdict, a closure mid-transfer still reported (transfer restarted), reboot, trial boot, '
          'confirmation, station reports success and offers no more.'
          % (report['ota_loss_5_seconds'], report['ota_loss_8_seconds']))


# Trip latency for a closure during an OTA_DATA reply, no loss (READY is low then). The
# station is deaf from its decision (OTA_REQ end + ST_FEED) to the reply's end + ST_TURN;
# TRIGGERED frames go out back to back from tc + IRQ_LAT + LEAD_HOT, every TRIG_AIR + LEAD_HOT.
# The first one whose preamble starts at most PREAMBLE_MIN (320 us) before the station
# listens again is heard. With the reply starting at most ST_REPLY after the OTA_REQ end and
# the closure no earlier than that end, the 4th frame is the latest one heard.
OTA_TRIP_MAX = IRQ_LAT + LEAD_HOT + 3 * (TRIG_AIR + LEAD_HOT) + TRIG_AIR + ST_FEED  # 15055 us
# The OTA_OFFER reply (4.8 ms) goes out while READY is still high: a closure in the first
# ~1 ms of the reply window that carries it is heard with the third TRIGGERED.
OFFER_TRIP_MAX = IRQ_LAT + LEAD_HOT + 2 * (TRIG_AIR + LEAD_HOT) + TRIG_AIR + ST_FEED  # 11335 us


def test_ota_closure_phase():
    """STA3 / CORE-M1: closures swept across the station's OTA_DATA reply (10.88 ms deaf) and
    the probe's reply window before it. READY is low at every closure and for the whole
    transfer; each closure is still reported, within the analytic bound."""
    data = pl.make_bundle(V2, pl.body(24000, 41), pl.body(24100, 42))
    s = linked_pair(seed=111)
    assert s.bundle(data) == 1
    assert s.cmd('update') == 0
    phases = list(range(-350, OTA_DATA_AIR + ST_TURN + 400, 350))
    lat = []
    for ph in phases:
        # A request of the running transfer (not the first of a round, so the station is in
        # OTA_TRANSFER already), seen right after it started: aim at its OTA_DATA reply.
        while True:
            req = s.run_until_tx(PROBE, [pl.OTA_REQ], 1 * MS, 3 * S)
            if s.ss('otaState') == OTA_TRANSFER and s.ss('otaOffset') > 0:
                break
        d0 = req.end + ST_REPLY
        tc = d0 + ph
        assert tc > s.now() and s.ss('updating') and not s.ss('ready')
        s.contact(tc, tc + 30 * MS)
        s.run(tc + 100 * MS)
        dat = s.tx(STATION, [pl.OTA_DATA], since=req.end, until=req.end + 1 * MS)
        assert len(dat) == 1 and dat[0].t == d0, (ph, dat)  # the reply the closure fell into
        t_x = [t for t, st, _ in s.ota() if st == OTA_TRANSFER and t < tc][-1]
        assert s.out_at(d0) == OFF and s.out_at(tc) == OFF, ph  # READY low before the deafness
        t_trip = s.first_out(TRIP, tc)
        assert t_trip is not None and all(b == OFF for _, b in s.outs(t_x, t_trip)), (ph, s.outs(t_x, t_trip))
        assert t_trip - tc <= OTA_TRIP_MAX, (ph, t_trip - tc)
        assert s.first_out(FREE, t_trip) is not None  # released, READY high until the next offer
        lat.append(t_trip - tc)
    # The update is offered again after every closure and completes; READY low until the verdict.
    s.runfor(40 * S)
    assert s.ss('otaState') == OTA_DONE and s.ss('updatesOk') == 1 and s.ps('fw') == V2, s.ota()
    assert s.ss('offers') == len(phases) + 1
    ota = s.ota()
    t_x, done = [t for t, st, _ in ota if st == OTA_TRANSFER][-1], ota[-1][0]
    assert all(b == OFF for _, b in s.outs(t_x, done)) and s.out_at(done) == FREE
    # Documented limitation: READY stays high while the station sends OTA_OFFER.
    offer_lat = []
    for e in (0, 500, 980, 1100):
        s = linked_pair(seed=113)
        assert s.bundle(data) == 1
        s.runfor(1 * S)
        win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
        nxt = win.t + 500 * MS
        while nxt < s.now() + 20 * MS:
            nxt += 500 * MS
        s.run(nxt - 10 * MS)
        assert s.cmd('update') == 0
        tc = nxt + HB_AIR + e
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        assert s.tx(STATION, [pl.OTA_OFFER], since=tc - e, until=tc - e + 1 * MS) and s.out_at(tc) == FREE
        offer_lat.append(s.first_out(TRIP, tc) - tc)
        assert offer_lat[-1] <= (OFFER_TRIP_MAX if e < 1000 else IRQ_LAT + 2 * LEAD_HOT + 2 * TRIG_AIR + ST_FEED), (e, offer_lat)
    report['ota_closure_trip_us'] = dict(min=min(lat), max=max(lat), phases=len(phases), offer_max=max(offer_lat))
    print('PASS: %d closures swept across an OTA_DATA reply: READY low at every closure and for the whole '
          'transfer; each closure reported %d..%d us after the edge (bound %d us), the update completes. '
          'Closures at the OTA_OFFER reply (READY still high) trip within %d us (bound %d us).'
          % (len(phases), min(lat), max(lat), OTA_TRIP_MAX, max(offer_lat), OFFER_TRIP_MAX))


def test_ota_closure_at_result():
    """A closure after the last OTA_DATA, before the station has heard an OTA_RESULT (the probe
    is checking and marking the image, or sending the first OK). The closure is reported at
    once, and the probe sends its three results again after the RELEASED repeats (or with
    CONTACT at the first CONTACT heartbeat slot, edge + 100 ms, while the contact is still
    closed), so the station still judges the update: success and
    no more offers with a working image, failure and no more offers with one that rolls back.
    READY returns with the trip and is low again from the first OK until the verdict."""
    lat = []
    for k, (tag, delta, hold) in enumerate(((b'probe-test', 300, 30 * MS), (b'probe-test', 2500, 30 * MS),
                                            (b'probe-test', 1000, 12 * S), (b'deaf-rx', 1000, 30 * MS))):
        s = linked_pair(seed=121 + k)
        assert s.bundle(pl.make_bundle(V2, pl.body(6000, 51), pl.body(6000, 52), build_id=tag)) == 1
        t0 = s.now()
        assert s.cmd('update') == 0
        while True:
            d = s.run_until_tx(STATION, [pl.OTA_DATA], 1 * MS, 60 * S)
            if s.ss('otaOffset') >= pl.HEADER_SIZE + 6000:  # the last chunk of the slot B image
                break
        tc = d.end + delta
        s.contact(tc, tc + hold)
        s.runfor(7 * 60 * S if tag == b'deaf-rx' else hold + 30 * S)
        assert not s.rx(STATION, [pl.OTA_RESULT], since=t0, until=tc), k  # no result heard before
        res, rel = s.rx(STATION, [pl.OTA_RESULT], since=tc), s.rx(STATION, [pl.RELEASED], since=tc)
        assert len(res) == 3 and rel, (k, res, rel)
        assert s.out_at(tc) == OFF  # READY low during the transfer
        t_trip = s.first_out(TRIP, tc)
        assert t_trip is not None and t_trip - tc <= OTA_TRIP_MAX, (k, s.outs(tc, tc + 100 * MS))
        lat.append(t_trip - tc)
        ota = s.ota(t0)
        t_v = [t for t, st, _ in ota if st == OTA_VERIFY][0]
        done = ota[-1][0]
        assert all(b == OFF for _, b in s.outs(t_v, done)) and s.out_at(t_v) == OFF and s.out_at(done) == FREE
        assert s.ss('offers') == 1 and not s.ss('armed'), (k, s.ota(t0))
        if hold < 100 * MS:
            # Released first: RELEASED repeats, then the results; READY was back in between.
            assert rel[-1].t < res[0].t and s.first_out(FREE, t_trip) < t_v, k
        else:
            # Still closed at edge + 100 ms: the results go out with CONTACT at that slot, the
            # reset waits for the release.
            assert tc + 100 * MS <= res[0].t < tc + 300 * MS and res[-1].t < rel[0].t, k
        if tag == b'deaf-rx':
            assert s.ss('otaState') == OTA_FAILED and s.ss('otaStatus') == ST_OLD_VERSION, s.ota(t0)
            assert s.ss('updatesFailed') == 1 and s.ss('updatesOk') == 0 and s.ps('fw') == V1 and s.ps('slot') == 0
        else:
            assert [st for _, st, _ in ota][-2:] == [OTA_VERIFY, OTA_DONE], ota
            assert s.ss('updatesOk') == 1 and s.ss('updatesFailed') == 0
            assert s.ps('fw') == V2 and s.ps('slot') == 1 and not s.ps('trial') and s.ps('linked')
        s.check_flash_rules()
    print('PASS: %d closures after the last OTA_DATA, before any OTA_RESULT was heard: trip %d..%d us after the edge, '
          'the three results follow the RELEASED repeats (with CONTACT 100 ms into a 12 s closure), READY low again from '
          'the first OK until the verdict; success with a working image, failure after the rollback of a deaf one, '
          'no second offer.' % (len(lat), min(lat), max(lat)))


def test_ota_corrupted():
    body_a, body_b = pl.body(8000, 21), pl.body(8000, 22)
    data = pl.make_bundle(V2, body_a, body_b)
    off_b = struct.unpack_from('<I', data, 0x10)[0]
    for where, status in ((off_b + pl.HEADER_SIZE + 5000, pl.OTA_CRC), (off_b + 0x08, pl.OTA_HEADER)):
        s = linked_pair(seed=81)
        assert s.bundle(data) == 1
        bad = bytearray(data); bad[where] ^= 0x40  # flash bit flip after the upload check
        s.write('bundle_ptr', bad)
        t0 = s.now()
        s.cmd('update')
        s.runfor(20 * S)
        results = s.rx(STATION, [pl.OTA_RESULT], since=t0)
        assert results and s.ss('otaState') == OTA_FAILED and s.ss('otaStatus') == status, (s.ota(t0), status)
        assert s.ss('updatesFailed') == 1 and s.ss('updatesOk') == 0 and not s.ss('armed') and s.ss('offers') == 1
        assert len(s.boots()) == 1 and s.ps('slot') == 0 and s.ps('fw') == V1 and s.ps('linked')
        pending = struct.unpack_from('<I', s.flash(pl.SLOT_BASE[1] + pl.OFF_PENDING, 4))[0]
        assert pending == 0xFFFFFFFF  # never marked for a trial
        s.check_flash_rules()
    print('PASS: OTA of an image corrupted after the station validated it: probe rejects it (CRC, header), keeps '
          'running the old image, station reports the failure and does not offer it again.')


def test_rollback(hello=0):
    """An update that must never confirm (receiver, whole radio or transmitter broken in the
    new image): three 120 s trials, then the bootloader rejects it and the old image runs
    again. The station's WAKE frames, sent blind while it hears nothing, land in the reply
    windows of the TX-broken image but do not confirm it (only station replies do). With
    hello (the boot HELLO phase of the default build) every trial spends its 120 s in that
    phase: the station hears the deaf image about every second, its WAKEs meet the TX-broken
    image's windows about once a second, and the outcome is the same."""
    sfx = '_hello' if hello else ''
    for k, (tag, loss) in enumerate(((b'deaf-rx', 0.05), (b'mute', 0.0), (b'txbr', 0.0))):
        bases, ppm = CLOCKS[k % 2]
        s = linked_pair(seed=91 + k, loss=loss, bases=bases, ppm=ppm)
        if hello:
            s.c('probe_hello_default', hello)
        assert s.bundle(pl.make_bundle(V3, pl.body(6000, 31), pl.body(6000, 32), build_id=tag)) == 1
        t0 = s.now()
        s.cmd('update')
        s.runfor(30 * S)
        assert s.ss('otaState') == OTA_VERIFY and s.ps('slot') == 1 and s.ps('trial'), s.ota(t0)
        assert bool(s.u('probe_boot_hello')) == bool(hello), tag  # no station reply reaches the trial image
        programs = s.ps('programs')
        s.runfor(7 * 60 * S)
        boots = s.boots()
        kinds = [(b[1], b[2], b[3]) for b in boots]
        assert kinds == [(B_NORMAL, 0, 255), (B_TRIAL, 1, 255), (B_TRIAL, 1, 255), (B_TRIAL, 1, 255),
                         (B_NORMAL, 0, 1)], kinds
        gaps = [b[0] - a[0] for a, b in zip(boots[1:], boots[2:])]
        assert all(120 * S <= g <= 120 * S + 10 * MS for g in gaps), gaps  # trial timeout in the core
        assert s.ps('reboots') == 4 and s.ps('slot') == 0 and s.ps('fw') == V1 and s.ps('linked')
        assert s.ps('programs') == programs  # the trials wrote nothing (no confirmation)
        assert struct.unpack_from('<I', s.flash(pl.SLOT_BASE[1] + pl.OFF_REJECTED, 4))[0] == 0
        assert s.ss('otaState') == OTA_FAILED and s.ss('otaStatus') == ST_OLD_VERSION, s.ota(t0)
        assert s.ss('updatesOk') == 0 and s.ss('updatesFailed') == 1 and not s.ss('armed')
        if tag == b'deaf-rx':
            heard = s.rx(STATION, [pl.HELLO], since=boots[1][0], until=boots[2][0])  # the trial image was heard
            assert heard and (not hello or len(heard) >= 80), len(heard)  # with the phase about once a second
            report['rollback_deaf-rx_hellos_heard' + sfx] = len(heard)
        else:
            assert not s.rx(STATION, since=boots[1][0], until=boots[4][0])
        if tag == b'txbr':
            # WAKE frames it heard while active (in the reply windows of its HELLOs) were
            # ignored: no link, no confirmation.
            modes = s.modes(boots[1][0], boots[4][0])
            in_win = [w for w in s.rx(PROBE, [pl.WAKE], since=boots[1][0], until=boots[4][0])
                      if [m for m in modes if m[0] < w.t][-1][1] != M_SNIFF]
            assert len(in_win) >= 20, len(in_win)
            report['rollback_txbr_wakes_ignored' + sfx] = len(in_win)
        assert s.out_at(s.now()) == FREE
        s.check_flash_rules()
        report['rollback_%s_seconds%s' % (tag.decode(), sfx)] = round((boots[4][0] - boots[1][0]) / S, 1)
    print('PASS: rollback of an image that must never confirm (deaf receiver at 5 %% loss%s, dead radio, dead '
          'transmitter with %d station WAKEs in its reply windows ignored)%s: 3 trials of 120 s, nothing written, '
          'rejected, old image back after %.0f s, station reports the failure.'
          % (', heard %d times in its first trial' % report['rollback_deaf-rx_hellos_heard' + sfx] if hello else '',
             report['rollback_txbr_wakes_ignored' + sfx],
             ' with the boot HELLO phase (%d s) in every trial' % (hello // S) if hello else '',
             report['rollback_deaf-rx_seconds' + sfx]))


# ---- 5b. Deferred and never-confirm trials (BOARD_TRIAL_CONFIRM_S), the boot HELLO phase -------------
def updated_pair(tag, seed, bases=(0, 0), ppm=(0.0, 0.0), hello=0):
    """Linked pair with an update bundle (build id tag) transferred: returns (sim, time of the trial boot). hello:
    the boot HELLO phase of every image booted from the update on (the default build: 130 s)."""
    s = linked_pair(seed=seed, bases=bases, ppm=ppm)
    if hello:
        s.c('probe_hello_default', hello)
    assert s.bundle(pl.make_bundle(V2, pl.body(6000, seed), pl.body(6000, seed + 1), build_id=tag)) == 1
    assert s.cmd('update') == 0
    while len(s.boots()) < 2:
        s.runfor(1 * S)
    boot_t = s.boots()[1][0]
    assert s.boots()[1][1:3] == (B_TRIAL, 1) and s.ss('otaState') == OTA_VERIFY
    return s, boot_t


def test_deferred_confirm_ota():
    """An update whose image confirms only from T = 60 s ("t060"): the station waits in OTA_VERIFY with READY
    low (the probe flags TRIAL, every reply links but does not confirm) until the confirmation about 60 s after
    the trial boot, then OTA_DONE and READY; with `probe update off` during the wait READY returns at once and
    the image still confirms at 60 s."""
    for k, (bases, ppm) in enumerate(CLOCKS):
        s, boot_t = updated_pair(b't060-test', 131 + k, bases, ppm)
        s.run(boot_t + 70 * S)
        ota = s.ota(boot_t)
        done = [t for t, st, _ in ota if st == OTA_DONE]
        assert done and 60 * S <= done[0] - boot_t <= 60 * S + 600 * MS, (ota, boot_t)
        assert all(b == OFF for _, b in s.outs(boot_t, done[0])) and s.out_at(done[0]) == FREE
        assert s.ps('linked') and not s.ps('trial') and s.ps('fw') == V2 and s.ss('updatesOk') == 1
        assert [st for _, st, _ in ota] == [OTA_DONE] and s.ps('programs') > 0
        assert all(x.flags & pl.F_TRIAL for x in s.tx(PROBE, since=boot_t, until=boot_t + 59 * S))
        report['deferred_confirm_s'] = round((done[0] - boot_t) / S, 2)
        s.check_flash_rules()
    s, boot_t = updated_pair(b't060-test', 141)
    s.run(boot_t + 20 * S)
    assert s.out_at(s.now()) == OFF and s.ps('trial')
    t_off = s.now()
    assert s.cmd('update_off') == 0
    s.runfor(1 * S)
    assert s.first_out(FREE, t_off) is not None and s.first_out(FREE, t_off) - t_off < 600 * MS and s.ps('trial')
    s.run(boot_t + 70 * S)
    assert not s.ps('trial') and s.ps('linked') and s.ss('otaState') == OTA_IDLE and s.out_at(s.now()) == FREE
    hdr = s.flash(pl.SLOT_BASE[1], pl.HEADER_SIZE)
    assert struct.unpack_from('<I', hdr, pl.OFF_CONFIRMED)[0] == 0
    print('PASS: deferred confirmation (T = 60 s) after an update: OTA_VERIFY with READY low until the confirmation '
          '%.1f s after the trial boot, then OTA_DONE and READY; probe update off during the wait restores READY at '
          'once and the image still confirms.' % report['deferred_confirm_s'])


def test_deferred_rollback(hello=0):
    """A deferred image ("t060") whose station disappears 30 s after the trial boot: three trials that each end
    180 s after their boot (the expiry), then the bootloader returns to the old image. A station that was powered
    off (held in reset) restarts without the update state (OTA_IDLE, the bundle kept but not armed) and is READY
    with the old version; one that stayed powered through a radio outage reports the failure (old version). With
    hello the 2nd and 3rd trials run the boot HELLO phase (no station), then the check-in, sniff and the expiry."""
    for outage in (False, True):
        s, boot_t = updated_pair(b't060-test', 151 + outage, hello=hello)
        programs = s.ps('programs')
        s.run(boot_t + 30 * S)
        back = boot_t + 3 * 180 * S + 10 * S
        if outage:  # the station hears nothing and is not heard until back
            for name, v in (('ST_MUTE_T0', s.now()), ('ST_MUTE_T1', back), ('ST_DEAF_T0', s.now()), ('ST_DEAF_T1', back)):
                s.set(name, v)
        else:
            s.power(STATION, False)
        s.run(back)
        boots = s.boots()
        assert [(b[1], b[2], b[3]) for b in boots] == [(B_NORMAL, 0, 255), (B_TRIAL, 1, 255), (B_TRIAL, 1, 255),
                                                       (B_TRIAL, 1, 255), (B_NORMAL, 0, 1)], (outage, boots)
        gaps = [b[0] - a[0] for a, b in zip(boots[1:], boots[2:])]
        assert all(180 * S <= g <= 180 * S + 10 * MS for g in gaps), (outage, gaps)
        assert s.ps('slot') == 0 and s.ps('fw') == V1 and s.ps('reboots') == 4 and s.ps('programs') == programs
        for b in boots[2:4]:  # the trials without a station: 3 s of HELLOs (with the phase: then one a second to 130 s)
            hellos = s.tx(PROBE, [pl.HELLO], since=b[0], until=b[0] + 180 * S)
            n, last = len(hellos), hellos[-1].t - b[0]
            assert (140 <= n <= 175 and 129 * S < last < 131 * S) if hello else (n <= 35 and last < 4 * S), (outage, n, last)
            assert all(x.flags & pl.F_TRIAL for x in hellos)
        t_on = s.now()
        if not outage:
            s.power(STATION, True)
        s.runfor(65 * S)
        assert s.first_out(FREE, t_on) is not None and s.ps('linked') and s.ps('fw') == V1, outage
        assert s.ss('versionKnown') and s.ss('fw') == V1 and not s.ss('armed'), outage
        if outage:
            assert s.ss('otaState') == OTA_FAILED and s.ss('otaStatus') == ST_OLD_VERSION, s.ota()
            assert s.ss('updatesFailed') == 1 and s.ss('offers') == 1
        else:  # restarted: its counters too
            assert s.ss('otaState') == OTA_IDLE and s.ss('updatesFailed') == 0 and s.ss('offers') == 0, s.ota()
        s.check_flash_rules()
    print('PASS: deferred image with the station gone 30 s after the trial boot%s: 3 trials of 180 s (T + 120 s), the old '
          'image back; a station powered off meanwhile restarts without the update (READY with the old version, not '
          'offered again), one that stayed powered through a radio outage reports the failure (old version), READY.'
          % (' (boot HELLO phase of %d s: the trials without a station send a HELLO about every second until then)'
             % (hello // S) if hello else ''))


def test_never_rollback(hello=0):
    """A never-confirm image ("n150") with the station linked the whole time: three planned ends 150 s after each
    trial boot, never confirmed (nothing written), then the old image and the station reports the failure; with
    the contact stuck closed from the first trial boot each trial lasts 210 s (the 60 s closure bound). hello: the
    boot HELLO phase in every image (ended by the first station reply)."""
    for stuck in (False, True):
        s, boot_t = updated_pair(b'n150-test', 161 + stuck, hello=hello)
        programs = s.ps('programs')
        if stuck:
            s.contact(s.now() + 1 * MS)  # within the first second of the trial
        life = 210 * S if stuck else 150 * S
        s.run(boot_t + 3 * life + 5 * S)
        if stuck:
            s.contact(s.now() + 1 * MS)
        s.runfor(5 * S)
        boots = s.boots()
        assert [(b[1], b[2], b[3]) for b in boots] == [(B_NORMAL, 0, 255), (B_TRIAL, 1, 255), (B_TRIAL, 1, 255),
                                                       (B_TRIAL, 1, 255), (B_NORMAL, 0, 1)], (stuck, boots)
        gaps = [b[0] - a[0] for a, b in zip(boots[1:], boots[2:])]
        assert all(life <= g <= life + 200 * MS for g in gaps), (stuck, gaps)
        assert s.ps('programs') == programs and s.ps('slot') == 0 and s.ps('fw') == V1
        assert s.ss('otaState') == OTA_FAILED and s.ss('otaStatus') == ST_OLD_VERSION, (stuck, s.ota(boot_t))
        assert s.ss('updatesFailed') == 1 and s.ss('updatesOk') == 0
        s.check_flash_rules()
    print('PASS: never-confirm image with the station linked%s: 3 planned ends 150 s after each trial boot (210 s with a '
          'contact stuck closed), nothing written, then the old image; the station reports the failure (old version).'
          % (' (boot HELLO phase of %d s in every image)' % (hello // S) if hello else ''))


def test_boot_hello_station_late():
    """The probe boots with no station (the boot HELLO phase, 130 s); a paired station powered up at 30, 60, 100 or
    125 s finds it within 10 s: one blind HELLO about every second, some meeting the station's WAKE cycle, the jitter
    keeps them from meeting it every time. A station powered up after the phase (160 s) wakes it from sniff within
    one sniff period."""
    worst = {}
    for t_on in (30 * S, 60 * S, 100 * S, 125 * S):
        for k in range(6):
            bases, ppm = CLOCKS[k % 2]
            s = Sim(seed=170 + k, bases=bases, ppm=ppm)
            s.factory()
            s.c('station_nvs', 1, PID)
            s.c('probe_hello_default', 130 * S)
            s.power(PROBE, True)
            t = t_on + k * 173 * MS
            s.run(t)
            assert s.u('probe_boot_hello') and not s.ps('linked')
            s.power(STATION, True)
            s.runfor(12 * S)
            ready = s.first_out(FREE, t)
            assert ready is not None and ready - t <= 10 * S, (t_on, k, ready and ready - t)
            worst[t_on] = max(worst.get(t_on, 0), ready - t)
            assert s.ps('linked') and not s.u('probe_boot_hello')
    late = 0
    for k in range(2):
        bases, ppm = CLOCKS[k]
        s = Sim(seed=190 + k, bases=bases, ppm=ppm)
        s.factory()
        s.c('station_nvs', 1, PID)
        s.c('probe_hello_default', 130 * S)
        s.power(PROBE, True)
        s.run(160 * S)
        assert s.ps('mode') == M_SNIFF
        s.power(STATION, True)
        s.runfor(65 * S)
        ready = s.first_out(FREE, 160 * S)
        assert ready is not None and ready - 160 * S <= 61 * S, ready
        late = max(late, ready - 160 * S)
    report['boot_hello_station_late_worst_s'] = {str(t // S): round(w / S, 2) for t, w in worst.items()}
    report['boot_hello_after_phase_s'] = round(late / S, 1)
    print('PASS: boot HELLO phase (130 s) with the station powered up later: READY within %s s after a power-up at '
          '30 / 60 / 100 / 125 s (6 phases each, both clock sets); after the phase (160 s) within %.1f s (sniff).'
          % (' / '.join('%.1f' % (worst[t] / S) for t in sorted(worst)), late / S))


# ---- 6. Reply margin and interference ----------------------------------------------------
def test_reply_margin():
    """The probe's reply window ends 3 ms after its TX end, with its TX->RX turnaround inside
    it, so a reply must start within 3000 - 1280 us (preamble + sync) = 1.72 ms. A station
    whose radio task decides the reply after Action::replyBy (1.52 ms, which leaves 200 us
    to load and start it) drops it. A WAKE caught in a reply window does not link the probe,
    so without replies it falls back to sniff after the 3 s first-link timeout."""
    reply_by = 3000 - 1280 - 200  # StationLink::replyDeadline() after a frame with ACKWIN
    cases = ((900, ST_FEED, True), (1500, ST_FEED, True), (1700, ST_FEED, True), (1800, ST_FEED, False),
             (ST_REPLY, 1500, True), (ST_REPLY, 1600, False))
    for reply, feed, ok in cases:
        s = Sim(seed=5, ST_REPLY=reply, ST_FEED=feed)
        s.factory()
        s.c('station_nvs', 1, PID)
        s.power(STATION, True)
        s.run(200 * MS)
        s.power(PROBE, True)
        s.runfor(5 * S)
        acks = s.rx(PROBE, [pl.ACK])
        assert bool(acks) == ok and bool(s.ps('linked')) == ok and (ok or s.ps('mode') == M_SNIFF), (reply, feed)
        sent = s.tx(STATION, [pl.ACK])
        if feed <= reply_by:
            assert len(sent) >= 8 and s.ss('lateReplies') == 0, (reply, feed)
            ends = {y.end for y in s.tx(PROBE)}
            assert all(x.t - max(reply, feed) in ends for x in sent)  # reply start after the probe frame end
        else:  # decided after replyBy: dropped, txDone() at once (no TX timeout), nothing sent
            assert not sent and s.ss('lateReplies') >= 8 and s.ss('txTimeouts') == 0, (reply, feed)
    print('PASS: reply window: the probe links with replies starting 0.9/1.5/1.7 ms after its frame, not at 1.8 ms '
          '(3 ms window from the TX end incl. the TX->RX turnaround, 1.28 ms preamble + sync); a reply decided '
          '1.6 ms after the frame (past replyBy) is dropped without a TX timeout; WAKEs never link.')


def test_interferer():
    s = linked_pair(seed=101, INTF_PERIOD=37 * MS)
    t0 = s.now()
    s.runfor(60 * S)
    assert OFF not in [b for _, b in s.outs(t0)] and s.ss('foreign') > 1000
    assert s.ss('pairedId') == PID and s.ps('linked')
    bad = s.ss('framesBad')
    import random
    lat, _, _ = closure_cycle(s, 20, random.Random(5), lossy=True)
    assert max(lat) <= 15 * MS and bad > 0
    report['interferer_frames_bad'] = bad
    print('PASS: a foreign probe on the channel every ~40 ms: collisions cost frames (%d corrupted), READY stays '
          'high, foreign frames ignored, closures still trip within %d us.' % (bad, max(lat)))


# ---- 7. Service mode -------------------------------------------------------------------------
PH_BOOT, PH_OFF, PH_SERVICE = 0, 1, 2   # StationService::Phase
ACK_L, ACK_SVC_L = 10, 11               # ACK length byte: 2-byte body, 3-byte body (reply flags)
ACK_SVC_AIR = 3200
HOLD_US = 60 * S                        # StationLink::Config::serviceHoldUs
IDLE_US = 600 * S                       # StationService::IDLE_MS
HOT_MAX = IRQ_LAT + 2 * (260 + TRIG_AIR) + ST_FEED + 10  # first TRIGGERED lost, LEAD_HOT 260


def led_intervals(s, since, until):
    """(level, duration) of every complete LED interval that starts in [since, until)."""
    ch = s.leds(since, until)
    return [(lv, b - a) for (a, lv), (b, _) in zip(ch, ch[1:])]


def check_short_flashes(s, since, until, what, max_on=10 * MS):
    """Normal pattern: one flash of one frame (plus its reply window) per LED period. During an
    update a flash is one OTA_REQ, its 6 ms window and the OTA_DATA reply (max_on 20 ms)."""
    iv = led_intervals(s, since, until)
    on = [d for lv, d in iv if lv]
    off = [d for lv, d in iv if not lv]
    assert on and max(on) < max_on and min(off) > 150 * MS, (what, on[:5], off[:5])
    return max(on)


def check_fast_blink(s, since, until, what):
    """Service pattern: 100 ms on, 100 ms off (the probe's clock), through the sleeps."""
    iv = led_intervals(s, since, until)
    assert len(iv) >= 2 * (until - since) // (250 * MS), (what, len(iv))
    bad = [(lv, d) for lv, d in iv if not 90 * MS * s.pscale <= d <= 110 * MS * s.pscale]
    assert not bad, (what, bad[:5])
    return min(d for _, d in iv), max(d for _, d in iv)


def next_ackwin_end(s):
    """End of the next ACKWIN heartbeat at least 20 ms ahead (the 500 ms grid of the probe)."""
    s.runfor(1 * S)
    win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
    step, n = 500 * MS * s.pscale, 1
    while win.t + n * step < s.now() + 20 * MS:
        n += 1
    return round(win.t + n * step) + HB_AIR


def enter_service(s, extra=500 * MS):
    """Holds the contact closed for HOLD_US + extra and releases it 0.5 s later. Returns
    (time the policy entered SERVICE, time the flag went to the link, release time)."""
    t = s.now() + 100 * MS
    holds0 = s.ss('serviceHolds')
    s.contact(t)
    s.run(t + HOLD_US + extra)
    first = s.rx(STATION, [pl.TRIGGERED], since=t)[0]
    assert s.ss('serviceHolds') == holds0 + 1, s.svc(t)
    on = [x for x in s.svc(t) if x[1] == PH_SERVICE]
    flag = [x for x in s.svc(t) if x[2]]
    assert on and flag and 0 <= flag[0][0] - on[0][0] <= 1 * MS + 10, (on, flag)  # next loop() pass
    # Judged on frame end times: the first frame ≥ 60 s after the first closed one, then loop().
    assert HOLD_US - 1 * MS <= on[0][0] - first.t <= HOLD_US + 100 * MS + ST_FEED + 1 * MS + 10, on[0][0] - first.t
    t_rel = t + HOLD_US + extra + 500 * MS
    s.contact(t_rel)
    s.run(t_rel + 1 * S)
    return on[0][0], flag[0][0], t_rel


def test_service_mode():
    """The station's service gesture end to end: the paired probe's contact held closed for
    60 s switches the station's Wi-Fi service mode on; its ACKs then carry LINK_R_SERVICE (3-byte
    body) and the probe blinks fast (100 ms on / 100 ms off) instead of its short flashes.
    Outputs, READY and trip latency behave as in normal operation (closures swept across the
    longer ACK included). A hold released at 59.9 s does nothing; a second hold and every web
    request restart the 10-minute idle timer; 10 minutes after the last one Wi-Fi goes off, the
    ACKs are 2 bytes again. The fast blink lasts 2 minutes from the flagged ACK; long before
    the idle timeout the probe shows its short flashes again although the flag stays set."""
    import random
    rng = random.Random(4242)
    stats = dict(ack_sweep_max=0, fast=[], flash=0)
    for k, (bases, ppm) in enumerate(CLOCKS):
        s = linked_pair(seed=141 + k, bases=bases, ppm=ppm, LEAD_COLD=1300, LEAD_HOT=260, ST_RXQ_S=0)  # exact ACK lengths
        boot = s.svc()
        assert boot[0][1] == PH_BOOT and boot[-1][1] == PH_OFF and s.ss('phase') == PH_OFF  # boot window
        t0 = s.now()
        s.runfor(5 * S)
        stats['flash'] = max(stats['flash'], check_short_flashes(s, t0, s.now(), 'normal'))
        # 1) Released after 59.9 s: no service mode; the hold counter shows the progress.
        t1 = s.now() + 100 * MS
        s.contact(t1, t1 + HOLD_US - 100 * MS)
        s.run(t1 + 30 * S)
        assert 29 * S <= s.ss('serviceHeld') <= 30 * S, s.ss('serviceHeld')
        s.run(t1 + HOLD_US + 1 * S)
        assert s.ss('serviceHolds') == 0 and s.ss('phase') == PH_OFF and not s.svc(t1), s.svc(t1)
        assert [b for _, b in s.outs(t1)] == [TRIP, FREE] and s.ss('serviceHeld') == 0
        assert all(x.L == ACK_L for x in s.tx(STATION, [pl.ACK]))
        # 2) Held 60.5 s: service mode. The machine saw a normal (long) trip all the time.
        t2 = s.now()
        on_t, flag_t, t_rel = enter_service(s)
        assert [b for _, b in s.outs(t2)] == [TRIP, FREE], s.outs(t2)
        acks = s.tx(STATION, [pl.ACK], since=t2)
        assert all(x.L == ACK_L for x in acks if x.t < flag_t)
        svc_acks = [x for x in acks if x.t >= flag_t]
        assert svc_acks and all(x.L == ACK_SVC_L for x in svc_acks)
        assert svc_acks[0].t - flag_t <= 500 * MS + 10 * MS  # the next reply window (CONTACT heartbeats)
        got = s.rx(PROBE, [pl.ACK], since=flag_t)[0]
        assert s.ps('service') and s.ss('service') and s.ss('phase') == PH_SERVICE
        # Fast blink from the first flagged ACK on, while the contact was still closed and after
        # the release; the radio timing stays the same (heartbeats on the 100 ms grid).
        stats['fast'] += check_fast_blink(s, got.t + 150 * MS, t_rel, 'closed')
        t3 = s.now()
        s.runfor(5 * S)
        stats['fast'] += check_fast_blink(s, t3, s.now(), 'open')
        hb = s.tx(PROBE, [pl.HEARTBEAT], since=t3)
        assert all(abs(b.t - a.t - 100 * MS * s.pscale) <= 2 for a, b in zip(hb, hb[1:]))
        assert all(x.flags & pl.F_RFLAGS for x in s.tx(PROBE, whole=False))
        # 3) Outputs and latency as usual: random closures, and closures swept across the 3-byte ACK.
        closure_cycle(s, 12, rng)
        for off in range(400, 400 + ACK_SVC_AIR + 41, 80):
            end = next_ackwin_end(s)
            tc = end + off
            s.contact(tc, tc + 50 * MS)
            s.run(tc + 1 * S)
            ack = s.tx(STATION, [pl.ACK], since=end, until=end + 1 * MS)
            assert len(ack) == 1 and ack[0].L == ACK_SVC_L and ack[0].t == end + ST_REPLY, (off, ack)
            trip = s.first_out(TRIP, tc) - tc
            assert trip <= HOT_MAX, (off, trip)
            stats['ack_sweep_max'] = max(stats['ack_sweep_max'], trip)
        assert s.ss('losses') == 0 and OFF not in [b for _, b in s.outs(t2)] and s.ss('phase') == PH_SERVICE
        # 4) A second hold restarts the idle timer (no phase change), so does a web request.
        assert s.ss('idleLeft') < IDLE_US // MS - 60 * MS
        t4 = s.now() + 100 * MS
        s.contact(t4, t4 + HOLD_US + 500 * MS)
        s.run(t4 + HOLD_US + 1 * S)
        assert s.ss('serviceHolds') == 2 and not s.svc(flag_t + 1) and s.ss('idleLeft') >= IDLE_US // MS - 1500
        s.runfor(100 * S)
        s.c('station_request')
        t_req = s.now()
        assert s.ss('requests') == 1 and s.ss('idleLeft') == IDLE_US // MS
        drift = IDLE_US * abs(ppm[1]) * 1e-6 + 2 * MS
        s.run(round(t_req + IDLE_US - drift - 1 * S))
        assert s.ss('phase') == PH_SERVICE and s.ps('service') and not s.svc(flag_t + 1)
        # The fast blink lasted 2 minutes from the flagged ACK (probe service_blink_us): long
        # after it, service mode still on, the probe shows its normal flashes again.
        check_short_flashes(s, s.now() - 5 * S, s.now(), 'service mode after the blink time')
        # 5) 10 minutes after the last request: Wi-Fi off, flag cleared, short flashes again.
        s.run(t_req + IDLE_US + 2 * S)
        off_ev = s.svc(t_req)
        assert [x[1:3] for x in off_ev] == [(PH_OFF, 1), (PH_OFF, 0)], off_ev
        assert abs(off_ev[0][0] - t_req - IDLE_US) <= drift, off_ev[0][0] - t_req
        assert 0 <= off_ev[1][0] - off_ev[0][0] <= 1 * MS + 10
        plain = [x for x in s.tx(STATION, [pl.ACK], since=off_ev[1][0])]
        assert plain and all(x.L == ACK_L for x in plain) and plain[0].t - off_ev[1][0] <= 510 * MS
        assert not s.ps('service') and s.ps('linked') and s.ss('losses') == 0
        back = s.rx(PROBE, [pl.ACK], since=off_ev[1][0])[0].t
        check_short_flashes(s, back + 150 * MS, s.now(), 'after service')
        assert s.out_at(s.now()) == FREE and OFF not in [b for _, b in s.outs(t2)]
    report['service_mode'] = dict(ack_sweep_trip_max_us=stats['ack_sweep_max'], hot_bound_us=HOT_MAX,
                                  blink_interval_us=[min(stats['fast']), max(stats['fast'])],
                                  normal_flash_max_us=stats['flash'])
    print('PASS: service mode: a 60 s hold (judged on frame end times; 59.9 s does nothing) switches it on, the '
          'ACKs carry the flag (3-byte body) from the next reply window, the probe blinks %d..%d ms on/off instead '
          'of its %.1f ms flashes; READY, trips and releases as usual, 41 closures swept across the 3-byte ACK '
          'trip within %d us (bound %d); the blink ends after 2 minutes while service mode goes on; a second hold and '
          'a web request restart the 10-minute idle timer, then Wi-Fi goes off.'
          % (min(stats['fast']) // MS, max(stats['fast']) // MS, stats['flash'] / MS, stats['ack_sweep_max'], HOT_MAX))


def test_service_old_probe():
    """A protocol 1 probe image (never sets LINK_F_RFLAGS, decodes the ACK at exactly 2 bytes)
    with the new station in service mode: every ACK keeps the 2-byte body, so the probe stays
    linked (it would reject 3-byte ACKs and fall back to sniff 30 s later), does not blink fast,
    and can still be updated from the page."""
    s = linked_pair(seed=151, PROBE_PROTO1=1)
    assert s.ss('proto') == 1 and not any(x.flags & pl.F_RFLAGS for x in s.tx(PROBE, whole=False))
    t0 = s.now()
    on_t, flag_t, t_rel = enter_service(s)
    assert s.ss('service') and s.ss('phase') == PH_SERVICE
    s.runfor(40 * S)  # longer than the probe's 30 s link timeout
    acks = s.tx(STATION, [pl.ACK], since=t0)
    assert len([x for x in acks if x.t > flag_t]) >= 70 and all(x.L == ACK_L for x in acks), acks[-1]
    assert s.ps('proto1_rejects') == 0 and not s.ps('service') and s.ps('linked') and s.ss('losses') == 0
    assert not [m for m in s.modes(t0) if m[1] == M_SNIFF]
    check_short_flashes(s, t_rel + 1 * S, s.now(), 'old probe')
    # Probe update in service mode (OTA frames are unchanged since protocol 1).
    assert s.bundle(pl.make_bundle(V2, pl.body(6000, 61), pl.body(6000, 62))) == 1
    assert s.cmd('update') == 0
    s.runfor(30 * S)
    assert s.ss('otaState') == OTA_DONE and s.ss('updatesOk') == 1 and s.ps('fw') == V2 and s.ps('linked')
    assert s.ps('proto1_rejects') == 0 and all(x.L == ACK_L for x in s.tx(STATION, [pl.ACK]))
    print('PASS: protocol 1 probe in service mode: no LINK_F_RFLAGS, so every ACK stays 2 bytes (%d after the flag '
          'was set), none rejected, the probe stays linked past its 30 s link timeout, keeps its short flashes, '
          'and is updated from the page.' % len([x for x in acks if x.t > flag_t]))


def test_service_update():
    """Updating the probe from the service page: in service mode the page uploads and arms a
    bundle while it polls the status (each request restarts the idle timer). The offer goes out
    in the next reply window, READY is low until the verdict, the probe shows the 1 Hz update
    flash during the transfer, then the new image confirms itself and blinks fast again."""
    data = pl.make_bundle(V2, pl.body(16000, 51), pl.body(16100, 52))
    s = linked_pair(seed=161, loss=0.03)
    on_t, flag_t, t_rel = enter_service(s)
    assert s.ps('service')
    assert s.bundle(data) == 1
    t_arm = s.now()
    assert s.cmd('update') == 0
    for _ in range(40):  # the page polls the status once per second
        s.runfor(1 * S)
        s.c('station_request')
    ota = s.ota(t_arm)
    states = [st for _, st, _ in ota]
    assert states[0] == OTA_OFFERED and states[-2:] == [OTA_VERIFY, OTA_DONE], states
    offer = s.tx(STATION, [pl.OTA_OFFER], since=t_arm)[0]
    assert offer.t - t_arm <= 500 * MS + 10 * MS
    t_x = [t for t, st, _ in ota if st == OTA_TRANSFER][0]
    done = ota[-1][0]
    assert all(b == OFF for _, b in s.outs(t_x, done)) and s.out_at(done) == FREE
    reboot = s.of(R_REBOOT, t_x)[0].t
    check_short_flashes(s, t_x + 1 * S, reboot - 1 * S, 'update', 20 * MS)  # 1 Hz update flash, no fast blink
    assert s.ss('updatesOk') == 1 and s.ps('fw') == V2 and s.ps('slot') == 1 and not s.ps('trial')
    assert s.ss('phase') == PH_SERVICE and s.ss('requests') == 40 and s.ps('service')
    first = s.rx(PROBE, [pl.ACK], since=reboot)[0].t  # the new image hears the flag at once
    check_fast_blink(s, first + 150 * MS, s.now(), 'new image')
    s.check_flash_rules()
    report['service_update_seconds'] = round((done - t_arm) / S, 1)
    print('PASS: probe update from the page in service mode (3 %% loss): offered in the next reply window, READY '
          'low until the verdict (%.1f s), 1 Hz update flash during the transfer, the new image confirms and '
          'blinks fast again; page requests kept Wi-Fi on.' % report['service_update_seconds'])


# ---- 8. RC LF clock ------------------------------------------------------------------------------
RC_PPM = (500.0, -500.0, 2000.0, -2000.0)


def test_rc_lf_clock():
    """The E70 module has no 32.768 kHz crystal: the probe's RTC (the core's time base and every
    sleep) runs from the calibrated RC oscillator, about +-500 ppm (TI), +-2000 ppm as a stress
    case; TX start-up, air time and RX windows stay on the crystal-timed radio timer. Heartbeat
    grid, READY, every ACKWIN answered, trip and release latency (random and aimed closures,
    fixed-latency mode), sniff, waking and an OTA all work within the same bounds."""
    import random
    rng = random.Random(500)
    worst = dict(trip=0, release=0, fixed=0, aimed=0)
    count = dict(random=0, aimed=0, fixed=0)
    for k, e in enumerate(RC_PPM):
        bases, ppm = CLOCKS[1][0], (e, -8.0)
        s = linked_pair(seed=171 + k, bases=bases, ppm=ppm, LEAD_COLD=1300, LEAD_HOT=260, ST_RXQ_S=0)  # aimed closures
        period = 100 * MS * s.pscale
        t0 = s.now()
        s.runfor(60 * S)
        hb = s.tx(PROBE, [pl.HEARTBEAT], since=t0)
        assert all(abs(b.t - a.t - period) <= 2 for a, b in zip(hb, hb[1:])), e
        assert abs(len(hb) - 60 * S / period) <= 1 and OFF not in [b for _, b in s.outs(t0)]
        win = [x for x in hb if x.flags & pl.F_ACKWIN]
        assert len(s.tx(STATION, [pl.ACK], since=t0)) in (len(win), len(win) - 1) and s.ss('losses') == 0
        lat, rel, _ = closure_cycle(s, 15, rng)
        aimed = aimed_closures(s)
        worst['trip'] = max(worst['trip'], max(lat)); worst['release'] = max(worst['release'], max(rel))
        worst['aimed'] = max(worst['aimed'], max(aimed))
        count['random'] += len(lat); count['aimed'] += len(aimed)
        assert s.cmd('latency', 8000) == 0
        lat, _, _ = closure_cycle(s, 8, rng, fixed=8000)
        assert all(0 <= x - 8000 <= 120 for x in lat), (e, lat)  # age_us error e * age: a few us
        worst['fixed'] = max(worst['fixed'], max(lat) - 8000); count['fixed'] += len(lat)
        assert s.ss('lateTrips') == 0 and s.ps('linked')
        # Sniff: first-link timeout 3 s of the probe's clock, then woken within one sniff period.
        s = Sim(seed=181 + k, bases=bases, ppm=ppm)
        s.factory()
        s.c('station_nvs', 1, PID)
        s.power(PROBE, True)
        s.run(4 * S)
        sniff = [m for m in s.modes() if m[1] == M_SNIFF]
        boot_t = s.boots()[0][0]
        assert len(sniff) == 1 and 3 * S * s.pscale - 1 * MS <= sniff[0][0] - boot_t <= 3 * S * s.pscale + 100 * MS
        t_on = 4 * S + k * 7_300 * MS
        s.run(t_on)
        s.power(STATION, True)
        s.runfor(65 * S)
        ready = s.first_out(FREE, t_on)
        assert ready is not None and ready - t_on <= 60 * S * s.pscale + 3 * S + 50 * MS, (e, ready)
        # OTA under the RC clock.
        assert s.bundle(pl.make_bundle(V2, pl.body(8000, 71 + k), pl.body(8000, 81 + k))) == 1
        assert s.cmd('update') == 0
        s.runfor(30 * S)
        assert s.ss('otaState') == OTA_DONE and s.ps('fw') == V2 and not s.ps('trial') and s.ps('linked'), e
        s.check_flash_rules()
    report['rc_lf_clock'] = dict(ppm=list(RC_PPM), trip_max_us=worst['trip'], aimed_max_us=worst['aimed'],
                                 release_max_us=worst['release'], fixed_latency_excess_max_us=worst['fixed'])
    print('PASS: probe on an RC LF clock (+-500, +-2000 ppm): heartbeats on the scaled 100 ms grid, READY steady, '
          'every ACKWIN answered; %d random closures trip within %d us and release within %d us, %d aimed closures '
          'trip within %d us, %d fixed-latency trips at most %d us late; first-link timeout, waking from sniff and an '
          'OTA work.' % (count['random'], worst['trip'], worst['release'], count['aimed'], worst['aimed'],
                         count['fixed'], worst['fixed']))


# ---- 9. Protocol 4: remote parameters, check-in, directives -----------------------------------------
HELLO4_AIR, HB_TAIL_AIR, CONFIG_AIR, DIR_AIR, DIR_ARG_AIR = 5760, 4800, 6240, 3040, 3200
PS4 = {n: i for i, n in enumerate('disabled unknown old_proto old_layout defaults pending sent probation in_sync '
                                  'failed_no_answer failed_link failed_restart rejected layout conflict unknown_set'.split())}
PM4 = {n: i for i, n in enumerate('none no_answer link restart rejected layout conflict defaults_failed'.split())}
SL4 = {n: i for i, n in enumerate('none pending sent accepted running done ended failed rejected unsupported expired '
                                  'cancelled'.split())}
ST_SETUP = 8
CFG_WORD = {c[0]: (c[7], c[6]) for c in pl.CFG}  # name: (probe_config_t word, scale)
WANT = dict(link_timeout=60, trigger_burst=3, release_debounce=5)


def cfg_set(s, name, v):
    return s.cmd('config_set', pl.CFG_INDEX[name] << 16 | v)


def cfg_default(s, name=None):
    return s.cmd('config_default', 0xFF if name is None else pl.CFG_INDEX[name])


def p4_pair(seed=1, desired=None, loss=0.0, check=True, settle=1 * S, **params):
    """Paired station with an optional desired set (operator commands before the probe starts),
    probe booted from the factory image."""
    s = Sim(seed, loss, **params)
    s.factory()
    s.c('station_nvs', 1, PID)
    s.power(STATION, True)
    s.run(200 * MS + seed * 137)
    for n, v in (desired or {}).items():
        assert cfg_set(s, n, v) == 0, n
    s.t_boot = s.now()
    s.power(PROBE, True)
    s.runfor(settle)
    if check:
        assert s.ps('linked') and s.out_at(s.now()) == FREE, (s.modes(), s.outs())
    return s


def dirs(s, since=0, until=2**64, ops=None):
    """DIRECTIVE frames the station put on the air: (tx, dir_id, op)."""
    return [(x, x.body[0], x.body[1]) for x in s.tx(STATION, [pl.DIRECTIVE], since, until)
            if ops is None or x.body[1] in ops]


def tails(s, since=0, until=2**64):
    """Status tails of the probe's frames: (t, tx id, fields)."""
    out = []
    for r in s.of(R_TAIL, since, until):
        d = r.d
        out.append((r.t, r.a, dict(layout=d[0], cfg_id=d[1] | d[2] << 8, src=d[3] & 3, reason=d[3] >> 2 & 7,
                                   pflags=d[4], dir_id=d[5], op=d[6] >> 4, res=d[6] & 15, det=d[7])))
    return out


def checkins(s, since=0, until=2**64):
    return [t for t in tails(s, since, until) if t[2]['pflags'] & pl.P_CHECKIN]


def sniffs(s, since=0):
    return [m[0] for m in s.modes(since) if m[1] == M_SNIFF]


def probe_charge(s, since, until):
    """Probe radio charge (mA s, estimate): 20 mA for every frame on air, 9 mA for every reply
    window (3 ms, or up to the end of a reply received in it)."""
    rx = sorted(r.t for r in s.rx(PROBE, since=since, until=until + 20 * MS))
    q = 0.0
    for x in s.tx(PROBE, since=since, until=until, whole=False):
        q += 20.0 * (x.end - x.t) / S
        if x.flags & pl.F_ACKWIN:
            got = [t for t in rx if x.end < t <= x.end + 15 * MS]
            q += 9.0 * ((got[0] - x.end) if got else 3000) / S
    return q


def check_cfg_words(s, want):
    for n, (word, scale) in CFG_WORD.items():
        v = want.get(n)
        d = [c for c in pl.CFG if c[0] == n][0][2]
        assert s.u('probe_cfg_word', word) == (d if v is None else v) * scale, (n, s.u('probe_cfg_word', word))


def deadline_of(s, until):
    """The probe's link deadline: 30 s after the last station reply it received before `until`
    (the compiled link timeout, probe clock at 0 ppm)."""
    last = [r for r in s.rx(PROBE, until=until) if r.type != pl.WAKE][-1]
    return last.t + 30 * S


def test_config_one_packet():
    """The operator's desired set reaches the probe in ONE packet: the CONFIG answering its boot
    HELLO; the probe reports the new ID in the forced window 100 ms later, READY rises then; the
    set is confirmed when the station still answers 10 s later. Closures swept across the ACK
    afterwards trip exactly as with the compiled defaults."""
    lat = {}
    for desired in (None, WANT):
        s = p4_pair(seed=201, desired=desired)
        if desired:
            want_id = pl.cfg_id(pl.cfg_block(**WANT))
            assert s.ss('desiredId') == want_id
            hello = s.rx(STATION, [pl.HELLO])[0]
            d = dirs(s)
            assert len(d) == 1 and d[0][2] == pl.D_CONFIG and d[0][0].L == 30 and d[0][0].end - d[0][0].t == CONFIG_AIR
            assert d[0][0].t == hello.t + ST_REPLY, (d, hello)
            ready = s.first_out(FREE, s.t_boot)
            assert ready - hello.t <= 200 * MS, ready - hello.t
            assert s.ps('cfg_id') == want_id and s.ps('cfg_state') & 3 == pl.SRC_PROBATION
            check_cfg_words(s, WANT)
            rep = [t for t in tails(s) if t[2]['cfg_id'] == want_id][0]
            assert rep[2]['op'] == pl.D_CONFIG and rep[2]['res'] == pl.DR_APPLIED and rep[0] - d[0][0].end <= 101 * MS
            s.runfor(11 * S)
            conf = [t for t in tails(s) if t[2]['src'] == pl.SRC_CONFIRMED][0]
            assert 10 * S <= conf[0] - d[0][0].end <= 10 * S + 1100 * MS, conf[0] - d[0][0].end
            assert s.ss('paramState') == PS4['in_sync'] and len(dirs(s)) == 1 and s.ss('configs') == 1
            report['config_one_packet'] = dict(ready_after_hello_us=ready - hello.t,
                                               confirmed_after_us=conf[0] - d[0][0].end)
        else:
            s.runfor(11 * S)
            assert not dirs(s) and s.ss('paramState') == PS4['defaults'] and s.ps('cfg_id') == 0
            check_cfg_words(s, {})
        out = []
        for off in range(0, 4100, 100):
            end = next_ackwin_end(s)
            tc = end + off
            s.contact(tc, tc + 50 * MS)
            s.run(tc + 1 * S)
            out.append(s.first_out(TRIP, tc) - tc)
        assert not dirs(s, since=s.t_boot + 12 * S) and s.ss('lateErrors') == 0
        lat[bool(desired)] = out
    assert lat[True] == lat[False], (lat[True], lat[False])
    print('PASS: remote parameters in one packet: the CONFIG answering the boot HELLO (6.24 ms), the new ID '
          'reported 100 ms later, READY %.0f ms after the HELLO, confirmed %.1f s after the apply; 41 closures '
          'swept across the ACK trip exactly as with the defaults (%d..%d us).'
          % (report['config_one_packet']['ready_after_hello_us'] / MS,
             report['config_one_packet']['confirmed_after_us'] / S, min(lat[True]), max(lat[True])))


def test_config_default_one_packet():
    """probe config default with the probe on the desired set: one 3.04 ms DEFAULTS frame, the
    probe back on its compiled values, READY dips until it reports them."""
    s = p4_pair(seed=211, desired=WANT)
    s.runfor(12 * S)
    assert s.ss('paramState') == PS4['in_sync']
    t = s.now()
    assert cfg_default(s) == 0 and s.ss('desiredId') == 0
    assert s.out_at(t) == OFF  # READY low at the command: the probe does not run the target any more
    s.runfor(3 * S)
    d = dirs(s, since=t)
    assert len(d) == 1 and d[0][2] == pl.D_DEFAULTS and d[0][0].L == 10 and d[0][0].end - d[0][0].t == DIR_AIR
    back = s.first_out(FREE, t)
    assert back - t <= 500 * MS + 100 * MS + LEAD_COLD + HB_TAIL_AIR + ST_FEED + 1 * MS, back - t
    assert s.ps('cfg_id') == 0 and s.ps('cfg_state') == pl.SRC_DEFAULTS | pl.RV_DEFAULTS << 2
    check_cfg_words(s, {})
    assert s.ss('paramState') == PS4['defaults']
    report['config_default_dip_us'] = back - t
    print('PASS: probe config default: one DEFAULTS frame (3.04 ms), the probe on its compiled values (revert '
          'reason DEFAULTS), READY back %.0f ms after the command.' % ((back - t) / MS))


def test_config_each_wake():
    """Sleep and wake three times: every sniff entry reverts the probe to its defaults (here
    reason SLEEP), every wake HELLO reports them, one CONFIG per wake converges again; the extra
    probe charge per wake is small."""
    charge = {}
    for desired in (None, WANT):
        s = p4_pair(seed=221, desired=desired)
        s.runfor(12 * S)
        q = []
        for i in range(3):
            t = s.now()
            assert s.cmd('sleep') == 0
            s.runfor(3 * S)
            assert s.ps('mode') == M_SNIFF and s.ps('cfg_id') == 0
            assert s.cmd('wake') == 0
            s.runfor(75 * S)
            hello = s.tx(PROBE, [pl.HELLO], since=t)[0]
            tl = [x for x in tails(s, since=t) if x[1] == hello.id][0][2]
            assert tl['cfg_id'] == 0 and tl['src'] == pl.SRC_DEFAULTS
            assert tl['reason'] == (pl.RV_SLEEP if desired else pl.RV_NONE), tl
            assert len(dirs(s, since=t)) == (1 if desired else 0)
            assert s.ss('paramState') == (PS4['in_sync'] if desired else PS4['defaults']), s.ss('paramState')
            q.append(probe_charge(s, hello.t, hello.t + 12 * S))
        charge[bool(desired)] = q
    extra = [a - b for a, b in zip(charge[True], charge[False])]
    assert all(0 < x <= 0.2 for x in extra), extra
    report['config_each_wake_extra_mAs'] = [round(x, 3) for x in extra]
    print('PASS: sleep/wake x3 with a desired set: defaults at each HELLO (revert reason SLEEP), one CONFIG per wake, '
          'extra probe charge per wake %.3f..%.3f mA s (bound 0.2).' % (min(extra), max(extra)))


def test_config_breaks_link():
    """A set that breaks the probe's receiver: on probation the link timeout is at most 30 s, so
    the check-in comes 30 s after the apply, the probe sniffs and reverts (LINK_LOST); the
    station that watched the set marks it FAILED and never pushes it again; READY high on the
    defaults."""
    s = p4_pair(seed=231, desired=WANT, PROBE_DEAF_WITH_CFG=1)
    applied = s.rx(PROBE, [pl.DIRECTIVE])[0].t
    s.runfor(40 * S)
    ci = checkins(s)
    sn = sniffs(s)
    assert len(ci) == 1 and ci[0][2]['src'] == pl.SRC_PROBATION and 30 * S <= ci[0][0] - applied <= 30 * S + 101 * MS
    assert sn and 0 < sn[0] - ci[0][0] <= HB_TAIL_AIR + 3 * MS + 1 * MS
    assert s.ss('oneWay') == 1  # the station heard it all along: its replies did not reach the probe
    s.runfor(62 * S)
    assert s.ss('mark') == PM4['link'] and s.ss('paramState') == PS4['failed_link'] and s.out_at(s.now()) == FREE
    hello = [t for t in tails(s, since=sn[0]) if t[2]['reason'] == pl.RV_LINK_LOST]
    assert hello and s.ps('cfg_id') == 0
    n_dirs = len(dirs(s))
    for _ in range(5):
        assert s.cmd('sleep') == 0
        s.runfor(3 * S)
        assert s.cmd('wake') == 0
        s.runfor(62 * S)
        assert s.ps('linked') and s.out_at(s.now()) == FREE
    assert len(dirs(s)) == n_dirs == 1 and s.ss('lateErrors') == 0 and s.ss('mark') == PM4['link']
    print('PASS: a set that breaks the link: check-in 30 s after the apply (probation cap), sniff, revert LINK_LOST, '
          'FAILED(LINK) at the next wake, no push over 5 more wakes, READY high on the defaults.')


def test_config_restarts():
    """A set that makes the probe reset 2 s after taking it (watchdog, reason 1): two restarts
    within 10 minutes give FAILED(RESTART) after exactly two pushes; the probe runs its defaults
    and READY is high."""
    s = p4_pair(seed=241, desired=WANT, PROBE_RESET_WITH_CFG=2000)
    s.runfor(30 * S)
    assert s.ps('crashes') == 2 and s.ss('strikes') == 2 and s.ss('mark') == PM4['restart'], (s.ps('crashes'), s.ss('mark'))
    assert len(dirs(s, ops=[pl.D_CONFIG])) == 2 and s.ps('cfg_id') == 0 and s.out_at(s.now()) == FREE
    assert s.ss('paramState') == PS4['failed_restart'] and s.ss('resetReason') == 1
    print('PASS: a set that resets the probe: 2 pushes, 2 restarts (reason watchdog), FAILED(RESTART), defaults, '
          'READY high.')


def test_config_probe_reset():
    """A battery pull with the desired set in force: the probe comes back on its defaults
    (power-on, no strike), one push converges again."""
    s = p4_pair(seed=251, desired=WANT)
    s.runfor(12 * S)
    t = s.now()
    s.power(PROBE, False)
    s.runfor(1 * S)
    s.power(PROBE, True)
    s.runfor(3 * S)
    assert s.ss('resetReason') == 0 and s.ss('strikes') == 0 and s.ss('mark') == PM4['none']
    assert len(dirs(s, since=t)) == 1 and s.ps('cfg_id') == s.ss('desiredId') and s.out_at(s.now()) == FREE
    print('PASS: battery pull: defaults after the power-on, no restart strike, one push, back in sync.')


def test_config_station_restart():
    """(a) Station power cycle with the probe on the desired set: the station asks with LINK_R_QUERY,
    the tail shows the set, nothing is sent, READY within 1.5 s of the first frame. (b) The desired
    set in NVS changed meanwhile: READY low until the probe reports the new set. (c) The station off
    during the probation: the probe sniffs and reverts (LINK_LOST); the restarted station has no
    watch, so it pushes once more and the probe converges."""
    worst = 0
    for k, (bases, ppm) in enumerate(CLOCKS):
        s = p4_pair(seed=261 + k, desired=WANT, bases=bases, ppm=ppm)
        s.runfor(12 * S)
        n0 = len(dirs(s))
        s.power(STATION, False)
        s.runfor(2 * S)
        t_on = s.now()
        s.power(STATION, True)
        s.runfor(3 * S)
        first = s.rx(STATION, since=t_on)[0]
        ready = s.first_out(FREE, t_on)
        assert ready - first.t <= 1500 * MS and len(dirs(s)) == n0 and s.ss('queries') >= 1, (ready - first.t, s.ss('queries'))
        assert s.ss('paramState') == PS4['in_sync']
        worst = max(worst, ready - first.t)
        # (b)
        s.power(STATION, False)
        s.runfor(1 * S)
        s.c('station_nvs_cfg', pl.CFG_INDEX['trigger_burst'], 4)
        t_on = s.now()
        s.power(STATION, True)
        s.runfor(3 * S)
        want2 = dict(WANT, trigger_burst=4)
        assert s.ss('desiredId') == pl.cfg_id(pl.cfg_block(**want2))
        d = dirs(s, since=t_on)
        assert len(d) == 1 and d[0][2] == pl.D_CONFIG
        rep = [t for t in tails(s, since=t_on) if t[2]['cfg_id'] == s.ss('desiredId')][0][0]
        assert all(b == OFF for _, b in s.outs(t_on, rep)) and s.first_out(FREE, t_on) >= rep
        check_cfg_words(s, want2)
    # (c)
    s = p4_pair(seed=265, desired=WANT)
    applied = s.rx(PROBE, [pl.DIRECTIVE])[0].t
    s.run(applied + 2 * S)
    s.power(STATION, False)
    s.runfor(40 * S)
    assert sniffs(s, applied) and s.ps('cfg_id') == 0 and s.ps('cfg_state') == pl.SRC_DEFAULTS | pl.RV_LINK_LOST << 2
    t_on = s.now()
    s.power(STATION, True)
    s.runfor(85 * S)
    assert s.ss('mark') == PM4['none'] and len(dirs(s, since=t_on)) == 1 and s.ss('paramState') == PS4['in_sync']
    report['config_station_restart_ready_us'] = worst
    print('PASS: station restart: QUERY, the tail, no DIRECTIVE, READY %.0f ms after the first frame; a desired set '
          'changed in NVS holds READY until the probe reports it; a LINK_LOST revert the new station did not watch '
          'is pushed once more and converges.' % (worst / MS))


def test_config_two_stations():
    """Two paired stations, each hearing the probe half of the time (a reply gets through only when
    one station answers alone; the other's reply clears the probe's pending report) and hearing each
    other. A station that hears the other one's replies to the probe, or sees its set replaced, twice
    within 10 minutes stops with CONFLICT and READY low: with different desired sets and with the
    same one (its view of the probe could be stale either way). The pushes stop: bounded traffic,
    no push war."""
    out = []
    for seed, other in ((271, 4), (272, 4), (274, 4), (275, 3)):
        s = p4_pair(seed=seed, check=False, ST2=1, ST2_LOSS=32768, ST1_LOSS=32768, ST2_REPLY=400)
        assert cfg_set(s, 'trigger_burst', 3) == 0
        assert s.u('station2_cmd', CMD['config_set'], pl.CFG_INDEX['trigger_burst'] << 16 | other) == 0
        t0 = s.now()
        s.runfor(600 * S)
        d1 = [x.t for x in s.tx(STATION, [pl.DIRECTIVE])]
        d2 = [x.t for x in s.tx(STATION2, [pl.DIRECTIVE])]
        marks = (s.ss('mark'), s.u('station2_stat', 1))
        assert len(d1) <= 2 * 8 and len(d2) <= 2 * 8, (seed, len(d1), len(d2))
        assert not [t for t in d1 + d2 if t > t0 + 60 * S], seed  # the pushes stopped within a minute
        assert marks == (PM4['conflict'], PM4['conflict']), (seed, marks)
        assert not s.ss('ready') and not s.u('station2_stat', 3) and s.ss('setupReason') == 3, seed
        out.append((len(d1), len(d2), marks))
    report['two_stations'] = out
    print('PASS: two stations on one probe (4 seeds, different and equal desired sets): CONFLICT with READY low on '
          'both, the pushes stop within a minute (%s DIRECTIVEs per station in 10 minutes).'
          % ', '.join('%d+%d' % o[:2] for o in out))

def push_episodes(s):
    """An upper bound of the push episodes the station can have started: a HELLO it heard after more
    than the READY timeout of silence (a wake, the first of a boot), plus one per probe boot (its
    HELLO with BOOT is a reboot even right after other frames)."""
    n, prev = 0, None
    for r in s.rx(STATION):
        if r.type == pl.HELLO and (prev is None or r.t - prev > 350 * MS):
            n += 1
        prev = r.t
    return n + len(s.boots())


def test_config_under_loss():
    """10 % and 30 % frame loss, 3 seeds each: the parameters converge (at 10 % never a failure)
    or end in NO_ANSWER after at most 6 sends per episode; a RESET ends DONE or FAILED after at
    most 6 sends, never two reboots. The budget is per episode, not per HELLO: a boot whose
    replies are all lost (the station hears its HELLOs, repeated every 100 ms for 3 s) gets
    exactly 6 pushes, then NO_ANSWER; the probe's next wake gets one more episode."""
    seed = 280
    t_boot = 200 * MS + seed * 137  # p4_pair()
    s = p4_pair(seed=seed, desired=WANT, check=False, settle=3500 * MS, ST_MUTE_T0=0, ST_MUTE_T1=t_boot + 3500 * MS)
    pushed = s.tx(STATION, [pl.DIRECTIVE], whole=False)
    heard = len(s.rx(STATION, [pl.HELLO]))  # (the first ones may fall into the station's WAKE transmissions)
    assert heard >= 20 and len(pushed) == 6 and all(x.id in s.cut for x in pushed), (heard, len(pushed))
    assert s.ss('mark') == PM4['no_answer'] and s.ps('mode') == M_SNIFF
    s.runfor(65 * S)
    assert len(dirs(s)) == 1 and s.ss('mark') == PM4['none'] and s.ps('cfg_id') == s.ss('desiredId')
    out = []
    for loss in (0.10, 0.30):
        for seed in (1, 2, 3):
            s = p4_pair(seed=280 + seed + int(loss * 100), desired=WANT, loss=loss, check=False, settle=30 * S)
            episodes = push_episodes(s)
            n = len(dirs(s, ops=[pl.D_CONFIG]))
            st, mark = s.ss('paramState'), s.ss('mark')
            assert st in (PS4['in_sync'], PS4['probation']) or mark == PM4['no_answer'], (loss, seed, st, mark)
            assert n <= 6 * episodes, (loss, seed, n, episodes)
            if loss < 0.2:
                assert mark == PM4['none'] and st in (PS4['in_sync'], PS4['probation']), (seed, st, mark)
            reboots = s.ps('reboots')
            assert s.cmd('reset') == 0
            s.runfor(30 * S)
            slot, tries = s.ss('slotReset'), s.ss('resetTries')
            assert slot in (SL4['done'], SL4['failed']) and 1 <= tries <= 6, (loss, seed, slot, tries)
            nrb = s.ps('reboots') - reboots
            assert nrb <= 1 and (slot != SL4['done'] or nrb == 1), (loss, seed, slot, nrb)
            out.append((loss, seed, st, n, slot, tries))
    report['config_under_loss'] = out
    print('PASS: parameters and RESET under 10 %% / 30 %% loss (3 seeds each): converged %d of 6, at most 6 sends per '
          'episode, RESET done or failed after at most 6 sends, never a second reboot.'
          % len([o for o in out if o[2] in (PS4['in_sync'], PS4['probation'])]))


def test_checkin_rescue():
    """The check-in before sniff: (a) the station gone: exactly one check-in frame and window,
    then sniff. (b) The station's replies lost until just before the check-in slot, a
    command given 0.4 s before it: delivered in the check-in window (AWAKE: no sniff; a changed
    desired set: applied, no sniff; probe reset: a reboot instead of the sniff)."""
    s = p4_pair(seed=291)
    t = s.now()
    s.power(STATION, False)
    s.runfor(35 * S)
    ci, sn = checkins(s, t), sniffs(s, t)
    win = [x for x in s.tx(PROBE, since=t) if x.flags & pl.F_ACKWIN and x.t > ci[0][0] - 1]
    # Protocol 5: the station asked for the RX quality block once, so the check-in carries it (L 44).
    assert len(ci) == 1 and len(sn) == 1 and win[0].L == 44 and 0 < sn[0] - win[0].end <= 3 * MS + 200
    assert not s.tx(PROBE, since=sn[0] + 1)
    for what in ('awake', 'config', 'reset'):
        s = p4_pair(seed=292)
        t0 = s.now()
        s.set('ST_MUTE_T0', t0); s.set('ST_MUTE_T1', WRAP - 1)
        s.runfor(20 * MS)  # a reply that started before t0 has arrived
        dl = deadline_of(s, s.now())
        # The check-in is the first slot at or after the deadline (about 93 ms after it here); the replies to
        # the last regular window (about 7 ms before it) are lost as well.
        s.set('ST_MUTE_T1', dl + 50 * MS)
        s.run(dl - 400 * MS)
        if what == 'awake':
            assert s.cmd('awake', 30) == 0
        elif what == 'config':
            assert cfg_set(s, 'trigger_burst', 3) == 0
        else:
            assert s.cmd('reset') == 0
        s.run(dl + 1 * S)
        ci = checkins(s, t0)
        assert len(ci) == 1 and ci[0][0] >= dl, (what, ci)
        got = s.rx(PROBE, [pl.DIRECTIVE], since=ci[0][0])
        assert got and got[0].t - ci[0][0] < 15 * MS + 4960, (what, got)  # the check-in carries the block (+4.96 ms)
        assert s.ss('muted') >= 1
        if what == 'reset':
            rb = s.of(R_REBOOT, ci[0][0])  # (the core reports SNIFF at the reboot step itself)
            assert rb and not [t for t in sniffs(s, t0) if t != rb[0].t], (rb, sniffs(s, t0))
        else:
            s.runfor(300 * S)
            assert not sniffs(s, t0) and s.ps('linked')
            if what == 'awake':
                assert s.ss('slotAwake') in (SL4['running'], SL4['ended'])
            else:
                assert s.ps('cfg_id') == s.ss('desiredId') != 0
    print('PASS: check-in: with the station gone one check-in frame (8.48 ms: tail CHECKIN and RX quality block) and its window, then '
          'sniff; with the station\'s replies lost up to the check-in slot, an AWAKE, a new desired set and '
          'a RESET are each delivered in the check-in window (no sniff; reboot).')


def test_awake_directive():
    """probe awake 300 s, then the station gone: no sniff until the AWAKE ends; unlinked, every
    slot carries a HELLO (AWAKE flag, no BOOT); at the end one check-in, then sniff. probe awake
    off and probe sleep end it early."""
    s = p4_pair(seed=301)
    assert s.cmd('awake', 30) == 0
    s.runfor(2 * S)
    assert s.ps('awake') and s.ss('slotAwake') == SL4['running']
    got = s.rx(PROBE, [pl.DIRECTIVE])[0].t
    end = got + 300 * S
    t_off = s.now()
    s.power(STATION, False)
    s.runfor(310 * S)
    sn = sniffs(s, t_off)
    assert len(sn) == 1 and end <= sn[0] <= end + 101 * MS + HELLO4_AIR + 4 * MS, (sn, end)
    hellos = s.tx(PROBE, [pl.HELLO], since=t_off)
    tl = {x[1]: x[2] for x in tails(s, since=t_off)}
    assert len(hellos) >= 2500 and all(tl[h.id]['pflags'] & pl.P_AWAKE for h in hellos[:-1])
    assert not any(tl[h.id]['pflags'] & pl.P_BOOT for h in hellos)
    assert tl[hellos[-1].id]['pflags'] & pl.P_CHECKIN and not tl[hellos[-1].id]['pflags'] & pl.P_AWAKE
    # probe awake off: the link times out 30 s after the station goes, as without AWAKE.
    for stop in ('awake_off', 'sleep'):
        s = p4_pair(seed=302)
        assert s.cmd('awake', 30) == 0
        s.runfor(2 * S)
        t = s.now()
        if stop == 'awake_off':
            assert s.cmd('awake', 0) == 0
            s.runfor(2 * S)
            assert not s.ps('awake') and s.ss('slotAwake') == SL4['ended']
            s.power(STATION, False)
            s.runfor(40 * S)
            sn = sniffs(s, t)
            assert sn and sn[0] - t <= 35 * S
        else:
            assert s.cmd('sleep') == 0
            s.runfor(2 * S)
            assert s.ps('mode') == M_SNIFF and not s.ps('awake') and s.ss('slotAwake') == SL4['ended']
    print('PASS: probe awake 300 s with the station gone: no sniff until its end (%d HELLOs with the AWAKE flag), '
          'then one check-in and sniff; probe awake off and probe sleep end it.' % len(hellos))


def test_awake_missed_closure():
    """probe awake with the downlink dead (the station hears the probe, the probe not the station):
    past its link deadline the probe sends a HELLO without BOOT in every slot, the station stays
    linked with READY high. A short closure whose TRIGGERED and RELEASED frames all miss the station
    shows up only as a new trig_count in the next HELLO. That probe did not restart, so the station
    trips with the late-trip error (loop open, READY low) instead of resyncing the count."""
    s = p4_pair(seed=306)
    assert s.cmd('awake', 30) == 0
    s.runfor(2 * S)
    assert s.ss('slotAwake') == SL4['running']
    t0 = s.now()
    s.set('ST_MUTE_T0', t0); s.set('ST_MUTE_T1', WRAP - 1)
    s.runfor(33 * S)
    hellos = s.tx(PROBE, [pl.HELLO], since=t0 + 31 * S)
    tl = {x[1]: x[2] for x in tails(s, since=t0)}
    assert len(hellos) >= 15 and not any(tl[h.id]['pflags'] & pl.P_BOOT for h in hellos)
    assert all(tl[h.id]['pflags'] & pl.P_AWAKE for h in hellos) and s.out_at(s.now()) == FREE and s.ss('lateErrors') == 0
    x = s.run_until_tx(PROBE, [pl.HELLO], 1 * MS, 1 * S)
    tc = x.end + 2 * MS
    s.set('ST_DEAF_T0', tc - 1 * MS); s.set('ST_DEAF_T1', tc + 120 * MS)
    s.contact(tc, tc + 40 * MS)
    s.run(tc + 500 * MS)
    assert len(s.tx(PROBE, [pl.TRIGGERED], since=tc)) == 5 and len(s.tx(PROBE, [pl.RELEASED], since=tc)) == 3
    assert not s.rx(STATION, [pl.TRIGGERED, pl.RELEASED], since=tc - 1 * MS)
    nxt = s.rx(STATION, [pl.HELLO], since=tc)[0]
    out = s.first_out(OFF, tc)
    assert nxt.t > tc + 120 * MS and out is not None and 0 <= out - nxt.t <= ST_FEED + 1 * MS, (nxt, out)
    assert s.ss('lateErrors') == 1 and s.ss('lateError') and s.ss('trig') == s.ps('trig')
    print('PASS: probe awake with the downlink dead: HELLOs without BOOT; a closure missed in full trips at the next '
          'HELLO (%.0f ms after the edge) with the late-trip error, no silent resync.' % ((out - tc) / MS))


def test_reset_directive():
    """probe reset during a closure: the trip and the release are reported as usual, the RESET goes
    out in the first window after the release, the probe reboots (reason system reset), READY is
    low from the command until the HELLO with BOOT. Idle: the reboot follows within one window."""
    s = p4_pair(seed=311)
    tc = s.now() + 50 * MS
    s.contact(tc, tc + 2 * S)
    s.run(tc + 500 * MS)
    t = s.now()
    assert s.cmd('reset') == 0 and s.ss('setupReason') == 4
    s.run(tc + 5 * S)
    rel = s.tx(PROBE, [pl.RELEASED], since=tc)
    d = dirs(s, since=t)
    reboot = s.of(R_REBOOT, t)
    assert len(rel) == 3 and len(d) == 1 and d[0][2] == pl.D_RESET and d[0][0].t > rel[-1].end, (rel, d)
    assert len(reboot) == 1 and reboot[0].t > rel[-1].end and reboot[0].t - d[0][0].end < 1 * MS
    assert TRIP in [b for _, b in s.outs(tc, t)]
    hello = s.rx(STATION, [pl.HELLO], since=reboot[0].t)[0]
    assert all(b == OFF for _, b in s.outs(t, hello.t)) and s.first_out(FREE, t) >= hello.t
    assert s.ss('slotReset') == SL4['done'] and s.ps('reset_reason') == 6 and s.ss('resetReason') == 6
    t = s.now()
    assert s.cmd('reset') == 0
    s.runfor(2 * S)
    reboot = s.of(R_REBOOT, t)
    assert len(reboot) == 1 and reboot[0].t - t <= 500 * MS + 10 * MS and s.ss('slotReset') == SL4['done']
    print('PASS: probe reset: during a closure the trip and the 3 RELEASED go first, the RESET follows in the next '
          'window, one reboot (reason system reset), READY low until the HELLO; idle within one window.')


def test_directive_sweep():
    """Closures swept across a CONFIG reply (6.24 ms; sent with READY low) trip within 20 ms (no late
    error); across the 3.20 ms SIM reply within the existing 3-byte ACK bound."""
    s = p4_pair(seed=321, LEAD_COLD=1300, LEAD_HOT=260, ST_RXQ_S=0)  # aims at plain heartbeats
    lat_cfg, lat_sim = [], []
    for k, off in enumerate(range(0, CONFIG_AIR + 800, 250)):
        end = next_ackwin_end(s)
        s.run(end - 30 * MS)
        assert cfg_set(s, 'trigger_burst', 3 if k % 2 == 0 else 4) == 0 and s.out_at(s.now()) == OFF
        tc = end + off
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 2 * S)
        d = dirs(s, since=end, until=end + 1 * MS)
        assert len(d) == 1 and d[0][2] == pl.D_CONFIG and d[0][0].t == end + ST_REPLY, (off, d)
        first = s.rx(STATION, [pl.TRIGGERED], since=tc)[0]
        lat_cfg.append(first.t + ST_FEED - tc)
        assert lat_cfg[-1] < 20 * MS and s.ss('lateErrors') == 0, (off, lat_cfg[-1])
    for off in range(400, 400 + DIR_ARG_AIR + 41, 80):
        end = next_ackwin_end(s)
        s.run(end - 30 * MS)
        assert s.cmd('sim', 3) == 0
        tc = end + off
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        d = dirs(s, since=end, until=end + 1 * MS)
        assert len(d) == 1 and d[0][2] == pl.D_SIM and d[0][0].end - d[0][0].t == DIR_ARG_AIR, (off, d)
        lat_sim.append(s.first_out(TRIP, tc) - tc)
        assert lat_sim[-1] <= HOT_MAX, (off, lat_sim[-1])
    report['directive_sweep_us'] = dict(config_max=max(lat_cfg), sim_max=max(lat_sim), sim_bound=HOT_MAX)
    print('PASS: %d closures swept across a CONFIG reply (READY low) trip within %d us (< 20 ms, no late error); '
          '%d across a SIM reply within %d us (bound %d, the 3-byte ACK).'
          % (len(lat_cfg), max(lat_cfg), len(lat_sim), max(lat_sim), HOT_MAX))


def test_ota_with_desired():
    """An armed update with a desired set in force: no DIRECTIVE from the offer until the verdict,
    the trial image is confirmed by a plain ACK, then exactly one push brings the set back."""
    s = p4_pair(seed=331, desired=WANT)
    s.runfor(12 * S)
    assert s.bundle(pl.make_bundle(V2, pl.body(8000, 91), pl.body(8000, 92))) == 1
    t = s.now()
    assert s.cmd('update') == 0
    s.runfor(40 * S)
    ota = s.ota(t)
    assert ota[0][1] == OTA_OFFERED and ota[-1][1] == OTA_DONE, ota
    t_offer, t_done = ota[0][0], ota[-1][0]
    assert not dirs(s, since=t_offer, until=t_done)
    reboot = s.of(R_REBOOT, t)[0].t
    first = [x for x in s.tx(STATION, since=reboot) if x.type != pl.WAKE][0]
    assert first.type == pl.ACK, first
    after = dirs(s, since=t_done)
    assert len(after) == 1 and after[0][2] == pl.D_CONFIG and s.ss('paramState') in (PS4['probation'], PS4['in_sync'])
    assert s.ss('strikes') == 0 and s.ps('fw') == V2 and not s.ps('trial')
    print('PASS: update with a desired set: no DIRECTIVE from the offer to the verdict, the trial confirmed by an ACK, '
          'one push afterwards, no restart strike for the update\'s reboot.')


def test_service_old_probe_p4():
    """Protocol 1 and 3 probe images with a v4 station and a desired set: never a DIRECTIVE, READY as
    before; after a station restart a protocol 3 probe gets at most 6 QUERY flags, then READY."""
    s = linked_pair(seed=341, PROBE_PROTO1=1)
    assert cfg_set(s, 'trigger_burst', 3) == 0
    s.runfor(5 * S)
    assert not dirs(s) and s.ss('oldKnown') and s.out_at(s.now()) == FREE
    assert all(x.L == ACK_L for x in s.tx(STATION, [pl.ACK]))
    s = p4_pair(seed=342, desired=WANT, PROBE_PROTO3=1)
    s.runfor(5 * S)
    assert not dirs(s) and s.ss('oldKnown') and s.ss('paramState') == PS4['old_proto'] and s.ss('proto') == 3
    s.power(STATION, False)
    s.runfor(1 * S)
    t_on = s.now()
    s.power(STATION, True)
    s.runfor(6 * S)
    q = [x for x in s.tx(STATION, [pl.ACK], since=t_on) if x.L == ACK_SVC_L and x.body[2] & pl.R_QUERY]
    first = s.rx(STATION, since=t_on)[0]
    ready = s.first_out(FREE, t_on)
    assert 1 <= len(q) <= 6 and s.ss('oldKnown') and not dirs(s) and ready - first.t <= 6 * 500 * MS + 600 * MS
    assert s.ps('dropped_dirs') == 0
    print('PASS: protocol 1 / 3 probes with a v4 station and a desired set: no DIRECTIVE, READY as before; after a '
          'station restart %d QUERY flags (at most 6), then READY %.1f s after the first frame.'
          % (len(q), (ready - first.t) / S))


def test_new_probe_old_station():
    """A protocol 4 probe with a station that does not send DIRECTIVE or QUERY (protocol 3 behaviour):
    the probe runs its defaults, its check-in is answered by an ACK (it stays linked), trips as
    usual."""
    import random
    s = p4_pair(seed=351, ST_OLD=1)
    assert s.ss('paramState') == PS4['disabled'] and s.ps('cfg_id') == 0
    t0 = s.now()
    s.set('ST_MUTE_T0', t0); s.set('ST_MUTE_T1', WRAP - 1)
    s.runfor(20 * MS)
    dl = deadline_of(s, s.now())
    s.set('ST_MUTE_T1', dl + 50 * MS)  # up to the check-in slot (see test_checkin_rescue)
    s.run(dl + 2 * S)
    ci = checkins(s, t0)
    assert len(ci) == 1 and not sniffs(s, t0) and s.ps('linked')
    ack = s.rx(PROBE, [pl.ACK], since=ci[0][0])[0]
    assert ack.t - ci[0][0] < 10 * MS
    closure_cycle(s, 5, random.Random(352))
    assert not dirs(s) and s.ss('queries') == 0
    print('PASS: protocol 4 probe with an older station: defaults, the check-in answered by an ACK (stays linked), '
          'normal trips.')


# ---- Protocol 5: the RX quality report and the station's link metrics -------------------------------
LOSS_SILENT, LOSS_CHECKIN, LOSS_SLEEP, LOSS_RESTART = range(4)
BLOCK_HB_L, BLOCK_HELLO_L = 44, 50


def link_air(L):
    return (9 + L) * 160  # preamble, sync word, length byte, L bytes


def test_link_metrics():
    """Protocol 5 end to end, against the channel's ground truth: the station asks for the probe's RX
    quality block every 10 s; on a clean channel every report says windows = heard = sent = ok; the
    bench fault of version 14 (P_DOWN_BAD: the station's frames reach the probe with a bad CRC)
    shows as down_lost with bad = down_lost and no silent window, then as a check-in loss and corrupted
    WAKEs in the sniff windows; muted station transmissions as silent windows; missed probe frames as
    up_lost and sequence losses, exactly those the channel lost. Protocol 1, 3 and 4 probes are never
    asked, a protocol 4 station never asks (no frame longer than the tail). The trip path keeps its
    bounds: TRIGGERED and CONTACT heartbeats never longer, closures across a block-carrying heartbeat
    and its ACK within the radio-on worst case (two TRIGGEREDs lost for an early cut). In fixed-latency
    mode (9 ms) with the default poll the station never asks on its own: no block frame, closures swept
    across an ACKWIN heartbeat and its ACK all trip at the budget; `probe rxq` gets one block."""
    import random
    def W(s, k):
        return s.u('station_window', WINK[k])

    def close(s):
        s.c('station_window', 0)
    hot_max = IRQ_LAT + LEAD_HOT + TRIG_AIR + LEAD_HOT + TRIG_AIR + ST_FEED + 10
    # A closure that cuts a block-carrying heartbeat early leaves the station receiving it for its whole
    # length (the CC1101 reads L bytes after the sync word): up to two TRIGGEREDs are lost, the third trips.
    # A window of about 2 ms of one frame every 10 s (about once in 5000 closures), below the 20 ms late
    # limit; never in fixed-latency mode, where the station does not ask (f).
    hot2_max = hot_max + LEAD_HOT + TRIG_AIR
    # (a) Clean channel.
    s = linked_pair(seed=401)
    s.runfor(1 * S)
    close(s)
    t0 = s.now()
    s.runfor(60 * S)
    close(s)
    assert W(s, 'reports') >= 5 and W(s, 'polls') >= W(s, 'reports'), (W(s, 'reports'), W(s, 'polls'))
    d = [W(s, k) for k in ('pWin', 'pHeard', 'pSent', 'pOk', 'pBad', 'pSilent', 'pUpLost', 'pNotSent', 'pDownLost')]
    assert d[0] == d[1] == d[2] == d[3] >= 100 and d[4:] == [0] * 5, d
    # Since boot: the HELLOs before the first reply (the WAKE cycle) are the only windows without one.
    assert s.ps('q_win') - s.ps('q_ok') <= 3 and s.ps('q_bad') == 0 and s.ps('q_peer'), [s.ps(k) for k in ('q_win', 'q_ok', 'q_silent')]
    blk = [x for x in s.tx(PROBE, since=t0) if x.L > 27]
    assert len(blk) >= 5 and all(x.L == BLOCK_HB_L and x.type == pl.HEARTBEAT and x.flags & pl.F_ACKWIN and
                                 not x.flags & pl.F_CONTACT for x in blk), blk[:3]
    acks = s.tx(STATION, [pl.ACK], since=t0)
    asking = [x for x in acks if x.L == ACK_SVC_L]
    assert all(x.L == ACK_L or (x.L == ACK_SVC_L and x.body[2] == pl.R_RXQ) for x in acks) and len(asking) >= 5
    assert s.ss('lateReplies') == 0 and s.ss('repliesDropped') == 0 and s.ss('seqLost') == 0
    # The trip path with the poll on: random closures within their bounds (closure_cycle), TRIGGERED and
    # CONTACT heartbeats never longer, no block while the contact is closed.
    t1 = s.now()
    rng = random.Random(402)
    for i in range(24):
        tc = s.now() + 150 * MS + rng.randrange(400 * MS)
        s.contact(tc, tc + rng.choice((800, 5 * MS, 40 * MS, 300 * MS)))
        s.run(tc + 2 * S)
        trip = s.first_out(TRIP, tc) - tc
        first = s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)[0]
        # The first TRIGGERED is missed only while the station transmits or has locked onto the probe frame
        # the closure cut (a block-carrying heartbeat is on air 8.48 ms); the second one then trips.
        busy = any(x.t < first.t + 320 and x.end > first.t for x in s.tx(STATION, since=tc - 20 * MS, whole=False))
        cut = [x for x in s.tx(PROBE, since=tc - 20 * MS, until=tc + 1, whole=False) if x.id in s.cut and x.t + 1280 <= tc]
        bound = 5000 if not (busy or cut) else hot_max if not cut or cut[0].L != BLOCK_HB_L else hot2_max
        assert trip <= bound, (i, trip, busy, cut)
        assert [b for _, b in s.outs(tc)][:2] == [TRIP, FREE], s.outs(tc)
    assert s.ss('closures') >= 24 and s.ss('lateErrors') == 0
    assert all(x.L == 13 for x in s.tx(PROBE, [pl.TRIGGERED], since=t1, whole=False))
    assert all(x.L == 13 for x in s.tx(PROBE, [pl.HEARTBEAT], since=t1, whole=False) if x.flags & pl.F_CONTACT)
    # Closures across a block-carrying heartbeat (on air: aborted, the station locked onto it misses the first
    # TRIGGERED) and across the ACK after it.
    aimed = []
    for aim, off in (('hb', 1500), ('hb', 5000), ('hb', 8000), ('ack', 1500), ('ack', 2900)):
        while True:
            s.runfor(200 * MS)
            if [x for x in s.tx(STATION, [pl.ACK], since=s.now() - 200 * MS) if x.L == ACK_SVC_L]:
                break
        win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
        nxt = win.t + round(500 * MS * s.pscale)
        end = nxt + link_air(BLOCK_HB_L)
        tc = nxt + off if aim == 'hb' else end + off
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        hb = s.tx(PROBE, [pl.HEARTBEAT], since=nxt - 1000, until=nxt + 1000, whole=False)
        assert len(hb) == 1 and hb[0].L == BLOCK_HB_L, (aim, off, hb)
        if aim == 'hb':
            assert hb[0].id in s.cut
        else:
            assert s.tx(STATION, [pl.ACK], since=end, until=end + 1000)
        trip = s.first_out(TRIP, tc) - tc
        heard = [x.id for x in s.tx(PROBE, [pl.TRIGGERED], since=tc, whole=False)].index(s.rx(STATION, [pl.TRIGGERED], since=tc)[0].id)
        # Cut while TRIGGERED #2 still meets the station's reception of the long frame: #3 trips.
        two = aim == 'hb' and off + IRQ_LAT + LEAD_HOT + TRIG_AIR + LEAD_HOT + 1280 <= link_air(BLOCK_HB_L)
        assert heard <= (2 if two else 1) and trip <= (hot2_max if two else hot_max), (aim, off, trip, heard)
        assert not two or heard == 2  # the case the bound is for does occur
        aimed.append((two, trip))
    assert s.ss('losses') == 0 and s.ss('lateErrors') == 0
    report['link_metrics_aimed_block_trips_us'] = aimed
    # (b) P_DOWN_BAD 89 %: the station's frames fail the probe's CRC (sync found).
    s = linked_pair(seed=411)
    s.runfor(12 * S)  # a first report: the baseline
    s.set('DOWN_BAD', round(0.89 * 65536))
    s.runfor(1 * S)
    close(s)
    qb0, db0 = s.ps('q_bad'), s.ps('down_bad')
    s.runfor(60 * S)
    close(s)
    sent, ok, bad, sil, down = (W(s, k) for k in ('pSent', 'pOk', 'pBad', 'pSilent', 'pDownLost'))
    assert W(s, 'reports') >= 3 and sent >= 60 and abs(down / sent - 0.89) < 0.06 and abs(bad - down) <= 2 and sil <= 2, \
        (sent, ok, bad, sil, down)
    assert down >= 2 and down * 100 >= 5 * sent  # LinkStatsText: warn=downlink
    assert abs((s.ps('q_bad') - qb0) - (s.ps('down_bad') - db0)) <= 2 and s.ps('ev_bad_rssi') in (0xC2, 0x80)  # -62 dBm or none
    assert s.ss('losses') == 0 and s.ps('linked')  # 11 % of the replies still reach it
    report['link_metrics_down_bad'] = dict(sent=sent, ok=ok, bad=bad, silent=sil, down_lost=down)
    # ... all of them: the check-in is not answered: a loss with cause checkin; corrupted WAKEs in sniff.
    s.set('DOWN_BAD', 65536)
    s.runfor(40 * S)
    assert s.ps('mode') == M_SNIFF and s.ps('q_losses') == 1 and s.ss('losses') == 1
    assert s.ss('lossKnown') and s.ss('lossCause') == LOSS_CHECKIN
    s.runfor(130 * S)  # two sniff windows, their WAKEs corrupted
    s.set('DOWN_BAD', 0)
    s.runfor(65 * S)
    assert s.ps('linked') and s.ss('relinks') == 1 and s.ss('prxKnown'), (s.ps('linked'), s.ss('relinks'))
    snf, snf_bad = s.ss('prxSnf'), s.ss('prxSnfBad')
    assert snf >= 3 and snf_bad == snf - 1, (snf, snf_bad)
    # (c) Muted station transmissions: silent windows, lost down.
    s = linked_pair(seed=421)
    s.runfor(12 * S)
    close(s)
    t = s.now()
    s.set('ST_MUTE_T0', t); s.set('ST_MUTE_T1', t + 3 * S)
    s.runfor(20 * S)
    close(s)
    muted = s.ss('muted')
    assert muted >= 5 and W(s, 'pSilent') == muted == W(s, 'pDownLost') and W(s, 'pBad') == 0, (muted, W(s, 'pSilent'))
    # (d) Missed probe frames (10 %): up_lost and the sequence losses are those the channel lost.
    s = linked_pair(seed=431, ST1_LOSS=round(0.10 * 65536))
    s.runfor(90 * S)
    assert s.ss('relinks') == 0 and s.ss('losses') == 0
    got = {x.id for x in s.rx(STATION)}
    sent_d = [x for x in s.tx(PROBE) if x.t >= s.rx(STATION)[0].t]
    last_rx = max(x.t for x in s.rx(STATION))
    lost = [x for x in sent_d if x.t <= last_rx and x.id not in got]
    assert s.ss('seqLost') == len(lost) and len(lost) >= 50, (s.ss('seqLost'), len(lost))
    reports = [x for x in s.tx(PROBE) if x.L == BLOCK_HB_L and x.id in got]
    up = 0
    for a, b in zip(reports, reports[1:]):
        wins = [x for x in s.tx(PROBE, since=a.t, until=b.t) if x.flags & pl.F_ACKWIN]
        up += len([x for x in wins if x.id not in got])
    assert s.ss('upLost') == up and up >= 5, (s.ss('upLost'), up)
    # (e) Older images are never asked, an older station never asks: no frame longer than the tail.
    for name, kw in (('proto4', dict(PROBE_PROTO4=1)), ('proto3', dict(PROBE_PROTO3=1)), ('proto1', dict(PROBE_PROTO1=1)),
                     ('station4', dict(ST_RXQ_S=0))):
        s = linked_pair(seed=441, **kw)
        s.runfor(30 * S)
        assert s.ss('rxqPolls') == (0 if name != 'proto4' else s.ss('rxqPolls')) and s.ss('rxqReports') == 0, name
        assert all(x.L <= 27 for x in s.tx(PROBE)) and not s.ps('q_peer') and OFF not in [b for _, b in s.outs(s.now() - 29 * S)], name
        if name == 'proto4':
            assert s.ss('rxqPolls') == 0 and s.ss('proto') == 4
        lat, rel, _ = closure_cycle(s, 4, random.Random(442))
    # (f) Fixed-latency mode (9 ms, the bench setting) with the default poll: the station never asks on its
    # own (a cut block heartbeat could cost two TRIGGEREDs, beyond the budget), so no probe frame is longer
    # than the tail; closures swept across an ACKWIN heartbeat and the station's ACK all trip at the budget,
    # none late. `probe rxq` asks once: one block, one report.
    s = linked_pair(seed=451)
    assert s.cmd('latency', 9000) == 0
    s.runfor(1 * S)  # a request already on its way is answered
    t0, polls0, rep0 = s.now(), s.ss('rxqPolls'), s.ss('rxqReports')
    s.runfor(30 * S)
    assert s.ss('rxqPolls') == polls0 and all(x.L <= 27 for x in s.tx(PROBE, since=t0)), s.ss('rxqPolls') - polls0
    fixed = []
    for off in range(0, HB_AIR + ST_REPLY + ACK_SVC_AIR + 600, 250):
        s.runfor(1 * S)
        win = [x for x in s.tx(PROBE, [pl.HEARTBEAT]) if x.flags & pl.F_ACKWIN][-1]
        nxt = win.t + 500 * MS
        while nxt < s.now() + 20 * MS:
            nxt += 500 * MS
        tc = nxt + off
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        hb = s.tx(PROBE, [pl.HEARTBEAT], since=nxt - 1000, until=nxt + 1000, whole=False)
        assert len(hb) == 1 and hb[0].flags & pl.F_ACKWIN and hb[0].L <= 27, (off, hb)
        trip = s.first_out(TRIP, tc) - tc
        assert 0 <= trip - 9000 <= 120, (off, trip)
        fixed.append(trip)
    assert s.ss('lateTrips') == 0 and s.ss('lateErrors') == 0 and s.ss('rxqPolls') == polls0 and len(fixed) >= 28
    assert all(x.L <= 27 for x in s.tx(PROBE, since=t0))
    t1 = s.now()
    assert s.cmd('rxq') == 0
    s.runfor(3 * S)
    blk = [x for x in s.tx(PROBE, since=t1) if x.L > 27]
    assert len(blk) == 1 and blk[0].L == BLOCK_HB_L and s.ss('rxqReports') == rep0 + 1, blk
    s.runfor(30 * S)
    assert s.ss('rxqReports') == rep0 + 1 and all(x.L <= 27 for x in s.tx(PROBE, since=t1 + 3 * S))
    report['link_metrics_fixed_latency_sweep_us'] = [min(fixed), max(fixed)]
    print('PASS: link metrics end to end (protocol 5): clean channel %d windows = heard = sent = ok in a minute (reports '
          'every 10 s); P_DOWN_BAD 89 %%: down_lost %d of %d sent, bad %d, silent %d; then a check-in loss (cause '
          'checkin) and %d of %d sniff windows with a corrupted WAKE in the report after the wake; muted replies '
          'silent and lost down; missed probe frames exactly up_lost %d and seq_lost %d; protocol 1/3/4 probes and a '
          'protocol 4 station: no poll, no longer frame; the trip path: TRIGGERED and CONTACT heartbeats never longer, '
          'closures across a block-carrying heartbeat and its ACK within %d us (bound %d), an early cut of it %d us '
          '(two TRIGGEREDs lost, bound %d, below the 20 ms late limit); fixed-latency mode (9 ms): no poll, no block '
          'frame, %d closures across a heartbeat and its ACK at %d..%d us, none late; probe rxq: one block.'
          % (d[0], down, report['link_metrics_down_bad']['sent'], bad, sil, snf_bad, snf, up,
             len(lost), max(t for two, t in aimed if not two), hot_max, max(t for two, t in aimed if two), hot2_max,
             len(fixed), min(fixed), max(fixed)))


# ---- Protocol 6: station-commanded DC/DC (the probe's remote controller model, the real StationLink) ----------
R_DCDC = 15
CMD.update(dcdc_show=23, dcdc_on=24, dcdc_off=25, dcdc_rearm=26, dcdc_auto=27)
PDC = {n: i for i, n in enumerate('st att close refusal src ons offs refusals crashes dirs jnl_open jnl_rec bflags'.split())}
SDC = {n: i for i, n in enumerate('phase id failed auto outcome rec_id kind slot slot_arg pushed tries known bstate nvs_set '
                                  'nvs_outcome boots s2slot s2failed bclose restart'.split())}
PD_ARMED, PD_REQ, PD_ON, PD_REFUSED = range(4)
DCDC_AT = 20 * S  # the model's earliest switch-on (P_DCDC_AT_S default)


def pdc(s, k):
    return s.u('probe_dcdc', PDC[k])


def sdc(s, k):
    return s.u('station_dcdc', SDC[k])


def ready_drops(s, since=0, until=2**64):
    """READY high -> low transitions of the outputs."""
    out, prev, n = s.outs(since, until), None, 0
    for _, b in out:
        if prev is not None and prev & 1 and not b & 1:
            n += 1
        prev = b
    return n


def dcdc_ons(s, since=0, until=2**64, src_dirs=True):
    """DCDC directives the (first) station put on the air: [(t, mode)]."""
    return [(x.t, x.body[2]) for x, _, op in dirs(s, since, until, ops=[pl.D_DCDC])]


def dc_pair(seed=1, auto=True, **params):
    s = p4_pair(seed, DCDC=1, **params)
    if auto:
        assert s.cmd('dcdc_auto', 1) == 0 and sdc(s, 'auto')
    return s


def test_dcdc_auto():
    """auto on: the probe boots on the LDO, reports READY at its earliest time (20 s here), the station switches it on
    in that session (one DCDC frame, the switch in the directive's step); READY never drops for it."""
    s = dc_pair()
    s.run(s.t_boot + DCDC_AT - 1 * S)
    assert pdc(s, 'st') != PD_ON and not dcdc_ons(s)
    s.run(s.t_boot + DCDC_AT + 2 * S)
    ons = dcdc_ons(s)
    assert pdc(s, 'st') == PD_ON and pdc(s, 'ons') == 1 and len(ons) == 1 and ons[0][1] == 1, (pdc(s, 'st'), ons)
    assert s.t_boot + DCDC_AT <= ons[0][0] <= s.t_boot + DCDC_AT + 1 * S, ons
    assert sdc(s, 'phase') == 2 and sdc(s, 'pushed') and sdc(s, 'outcome') == 1 and sdc(s, 'nvs_set')
    s.runfor(60 * S)
    assert pdc(s, 'st') == PD_ON and len(dcdc_ons(s)) == 1 and ready_drops(s, s.t_boot + 2 * S) == 0
    blk = [pl.decode_dcdc(r.d) for r in s.of(R_DCDC)]
    assert blk[0]['state'] == pl.DCS_WAIT and blk[0]['wait'] == pl.DCW_UPTIME and blk[-1]['state'] == pl.DCS_ON, blk[-1]
    report['dcdc_auto'] = dict(on_at_ms=(ons[0][0] - s.t_boot) // MS)
    print('PASS: D7 co-sim auto: the station switches the probe on once it reports READY (%.3f s after its boot, one DCDC '
          'frame), it stays on with 0 READY drops; the block from WAIT/uptime to ON.' % ((ons[0][0] - s.t_boot) / S))


def test_dcdc_fault_reset():
    """No inductor (P_DCDC_FAULT 1): the probe resets 3 s after the switch (VDDR loss, SRAM kept); the station marks
    FAILED(reboot) and never pushes again (30 minutes, a station restart); the probe's gate refuses too. After rearm and
    a battery pull (cold journal) exactly one more attempt, which fails the same way."""
    s = dc_pair(DCDC_FAULT=1, DCDC_FAULT_MS=3000)
    s.run(s.t_boot + DCDC_AT + 10 * S)
    assert pdc(s, 'crashes') == 1 and sdc(s, 'failed') and sdc(s, 'kind') == 1 and sdc(s, 'outcome') == 5, \
        (pdc(s, 'crashes'), sdc(s, 'failed'), sdc(s, 'kind'))
    assert pdc(s, 'st') == PD_REFUSED and pdc(s, 'refusal') == pl.DCR['src'] and pdc(s, 'src') == 4
    assert pdc(s, 'bflags') == pl.DCB_OPEN_AT_BOOT
    s.runfor(30 * 60 * S)
    s.power(STATION, False); s.runfor(5 * S); s.power(STATION, True); s.runfor(120 * S)
    assert pdc(s, 'ons') == 1 and len([m for _, m in dcdc_ons(s) if m == 1]) == 1 and sdc(s, 'failed') and sdc(s, 'nvs_set')
    assert s.cmd('dcdc_rearm') == 0 and not sdc(s, 'failed')
    s.runfor(60 * S)
    assert pdc(s, 'ons') == 1  # the probe's record refuses until a power-on loses it
    s.power(PROBE, False); s.runfor(1 * S); s.power(PROBE, True)
    s.runfor(DCDC_AT + 10 * S)
    assert pdc(s, 'ons') == 2 and pdc(s, 'crashes') == 2 and sdc(s, 'failed')
    s.runfor(10 * 60 * S)
    assert pdc(s, 'ons') == 2 and len([m for _, m in dcdc_ons(s) if m == 1]) == 2
    print('PASS: D7 co-sim no inductor: one reset 3 s after the switch, FAILED(reboot) at the station and refused by the '
          'probe (src 4, open attempt); no push in 30 minutes nor after a station restart (the mark from NVS); rearm plus '
          'a battery pull: exactly one more attempt, failed again.')


def test_dcdc_station_restart():
    """The station loses power while the probe is on: the probe reverts (link) 5 s later; the restarted station shows
    the attempt INTERRUPTED (benign, the close explained by its outage) and pushes again after the relink."""
    s = dc_pair()
    s.run(s.t_boot + DCDC_AT + 5 * S)
    assert pdc(s, 'st') == PD_ON and sdc(s, 'outcome') == 1
    s.power(STATION, False)
    s.runfor(10 * S)
    assert pdc(s, 'st') == PD_ARMED and pdc(s, 'close') == pl.DCO['link']
    s.power(STATION, True)
    assert sdc(s, 'outcome') == 3 and sdc(s, 'restart') and sdc(s, 'boots') == 2
    s.runfor(90 * S)
    assert not sdc(s, 'failed') and pdc(s, 'ons') == 2 and pdc(s, 'st') == PD_ON and sdc(s, 'phase') == 2, (pdc(s, 'ons'), pdc(s, 'st'))
    print('PASS: D7 co-sim station restart while on: the probe reverts by itself (link, 5 s), the restarted station finds '
          'the attempt INTERRUPTED, judges the close (link: explained by its outage) and pushes once more after the relink.')


def test_dcdc_sleep_wake():
    """probe sleep while on: the probe reverts (sniff, benign after the station's SLEEP); probe wake: the next session
    gets one more push."""
    s = dc_pair()
    s.run(s.t_boot + DCDC_AT + 5 * S)
    assert pdc(s, 'st') == PD_ON
    assert s.cmd('sleep') == 0
    s.runfor(5 * S)
    assert pdc(s, 'close') == pl.DCO['sniff'] and s.ps('mode') == M_SNIFF
    assert s.cmd('wake') == 0
    s.runfor(90 * S)
    assert not sdc(s, 'failed') and pdc(s, 'ons') == 2 and pdc(s, 'st') == PD_ON
    print('PASS: D7 co-sim probe sleep / wake while on: reverted (sniff after the station\'s SLEEP: benign), switched on '
          'again in the next session.')


def test_dcdc_lossy_downlink():
    """The station's frames stop reaching the probe while it is on (P_DOWN_BAD): the probe reverts (link) after 5 s and
    the station, still hearing it, marks the failure (F3 link) and stops pushing."""
    s = dc_pair()
    s.run(s.t_boot + DCDC_AT + 5 * S)
    assert pdc(s, 'st') == PD_ON
    s.set('DOWN_BAD', 65536)
    s.runfor(10 * S)
    assert pdc(s, 'close') == pl.DCO['link'] and sdc(s, 'failed') and sdc(s, 'kind') == 3, (pdc(s, 'close'), sdc(s, 'kind'))
    s.set('DOWN_BAD', 0)
    s.runfor(120 * S)
    assert pdc(s, 'ons') == 1 and sdc(s, 'failed')
    print('PASS: D7 co-sim lossy downlink: the probe reverts after 5 s without a reply, the station marks it FAILED (the '
          'probe closed with link) and pushes no more.')


def test_dcdc_two_stations():
    """A second paired station with auto off: it says "no" to an attempt it did not start; the first station pushes at
    most once per probe session, then CONFLICT stops it: no on/off ping-pong."""
    out = []
    for seed in (271, 272, 274):
        s = dc_pair(seed=seed, check=False, ST2=1, ST2_LOSS=32768, ST1_LOSS=32768, ST2_REPLY=400)
        s.run(s.t_boot + 600 * S)
        on1 = [t for t, m in dcdc_ons(s) if m == 1]
        on2 = [x.t for x, _, op in [(x, x.body[0], x.body[1]) for x in s.tx(STATION2, [pl.DIRECTIVE])] if op == pl.D_DCDC and x.body[2] == 1]
        assert len(on1) <= 6 and not on2 and pdc(s, 'ons') <= 1 and s.ss('mark') == PM4['conflict'], (seed, on1, on2, pdc(s, 'ons'))
        assert not [t for t in on1 if t > s.t_boot + 120 * S], seed  # nothing once CONFLICT
        out.append((len(on1), pdc(s, 'ons')))
    print('PASS: D7 co-sim two stations (auto on and off, 3 seeds): CONFLICT, at most one push episode (%s DCDC on frames, '
          'switch-ons), none after 2 minutes, the other station never pushes: no ping-pong.'
          % ', '.join('%d/%d' % o for o in out))


DCDC_AIR = 3680  # DCDC directive, 4 argument bytes (L 14); sent with READY high


def test_dcdc_sweep():
    """Closures swept across the station's DCDC reply (3.68 ms, 0.48 ms longer than the 3-byte ACK, sent with READY
    high; on and off alternately): the station's TX still ends before the probe's second TRIGGERED starts, so at most
    the first is lost and every closure trips within the 3-byte ACK bound (no late error)."""
    s = dc_pair(seed=331, auto=False, LEAD_COLD=1300, LEAD_HOT=260, ST_RXQ_S=0)  # aims at plain heartbeats
    s.run(s.t_boot + DCDC_AT + 1 * S)
    lat, modes = [], []
    for off in range(400, 400 + DCDC_AIR + 41, 80):
        on = pdc(s, 'st') != PD_ON
        for _ in range(40):  # an on goes out only to a probe that reports READY (10 s after the last switch)
            if not on or sdc(s, 'bstate') == pl.DCS_READY:
                break
            s.runfor(1 * S)
        assert not on or sdc(s, 'bstate') == pl.DCS_READY, (off, sdc(s, 'bstate'))
        end = next_ackwin_end(s)
        s.run(end - 30 * MS)
        assert s.cmd('dcdc_on' if on else 'dcdc_off') == 0 and s.out_at(s.now()) == FREE
        tc = end + off
        s.contact(tc, tc + 50 * MS)
        s.run(tc + 1 * S)
        d = dirs(s, since=end, until=end + 1 * MS, ops=[pl.D_DCDC])
        assert len(d) == 1 and d[0][0].body[2] == int(on) and d[0][0].end - d[0][0].t == DCDC_AIR, (off, d)
        lat.append(s.first_out(TRIP, tc) - tc)
        modes.append(on)
        assert lat[-1] <= HOT_MAX and s.ss('lateErrors') == 0, (off, lat[-1])
        s.runfor(3 * S)  # the aborted directive is sent again after the release
        assert (pdc(s, 'st') == PD_ON) == on, (off, pdc(s, 'st'))
    assert ready_drops(s, s.t_boot + 2 * S) == 0 and not sdc(s, 'failed')
    report['dcdc_sweep_us'] = dict(max=max(lat), bound=HOT_MAX, n=len(lat))
    print('PASS: D7 co-sim %d closures swept across a DCDC reply (3.68 ms, READY high; %d on, %d off) trip within %d us '
          '(bound %d, the 3-byte ACK), no late error; each directive is sent again after the release and takes effect.'
          % (len(lat), sum(modes), len(modes) - sum(modes), max(lat), HOT_MAX))


def test_dcdc_old_peers():
    """A protocol 4 image (no LINK_P_DCDC): auto on never sends a DCDC frame. A protocol 5 station (Config::dcdc
    false) with a version 18 remote image: no DCDC frame, READY and the RX quality reports as before."""
    s = p4_pair(PROBE_PROTO4=1)
    assert s.cmd('dcdc_auto', 1) == 0
    s.runfor(90 * S)
    assert not dcdc_ons(s) and s.ss('proto') == 4 and not sdc(s, 'known') and s.out_at(s.now()) == FREE
    s = p4_pair(DCDC=1, ST_DCDC_OFF=1)
    s.cmd('dcdc_auto', 1)
    s.runfor(90 * S)
    assert not dcdc_ons(s) and pdc(s, 'st') != PD_ON and s.ss('rxqReports') >= 5 and s.out_at(s.now()) == FREE
    assert ready_drops(s, s.t_boot + 2 * S) == 0 and s.ss('proto') == 6
    print('PASS: D7 co-sim older peers: a protocol 4 image is never sent DCDC; a protocol 5 station with a remote image '
          'sends none, READY steady, RX quality reports as before.')


def main():
    test_boot_pairing()
    test_wake_from_sniff()
    test_ready_under_loss()
    test_contact_latency()
    test_recalibration_closure()
    test_closed_at_arming()
    test_late_trip()
    test_sleep_command()
    test_station_power_loss()
    test_battery_pull()
    test_pair_command()
    test_ota_under_loss()
    test_ota_closure_phase()
    test_ota_closure_at_result()
    test_ota_corrupted()
    test_rollback()
    test_rollback(hello=130 * S)  # the default build: the boot HELLO phase in every trial
    test_deferred_confirm_ota()
    test_deferred_rollback()
    test_deferred_rollback(hello=130 * S)
    test_never_rollback()
    test_never_rollback(hello=130 * S)
    test_boot_hello_station_late()
    test_reply_margin()
    test_interferer()
    test_service_mode()
    test_service_old_probe()
    test_service_update()
    test_rc_lf_clock()
    test_config_one_packet()
    test_config_default_one_packet()
    test_config_each_wake()
    test_config_breaks_link()
    test_config_restarts()
    test_config_probe_reset()
    test_config_station_restart()
    test_config_two_stations()
    test_config_under_loss()
    test_checkin_rescue()
    test_awake_directive()
    test_awake_missed_closure()
    test_reset_directive()
    test_directive_sweep()
    test_ota_with_desired()
    test_service_old_probe_p4()
    test_new_probe_old_station()
    test_link_metrics()
    test_dcdc_auto()
    test_dcdc_fault_reset()
    test_dcdc_station_restart()
    test_dcdc_sleep_wake()
    test_dcdc_lossy_downlink()
    test_dcdc_two_stations()
    test_dcdc_sweep()
    test_dcdc_old_peers()
    (ROOT / 'build/tests/link-sim-validation.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
