"""Service Wi-Fi policies.
1. Legacy receiver (firmware/probe_rx/ServicePolicy.h): Wi-Fi latching and update inhibition
   with real probe frames.
2. CC1310 station (firmware/station/ServicePolicy.h with the real StationLink, combined as in
   station.ino): boot window, the 60 s service gesture (release at 59.9 s, link loss, re-hold),
   the 10-minute idle timer (requests, uploads, maintenance), restart, the service flag in the
   ACKs (not to protocol 1 probes), and outputs that do not depend on Wi-Fi."""
from pathlib import Path
import wasmtime
engine=wasmtime.Engine(); store=wasmtime.Store(engine)
p=Path(__file__).resolve().parents[1]/'build/tests/service.wasm'
e=wasmtime.Instance(store,wasmtime.Module.from_file(engine,str(p)),[]).exports(store)
def call(name,*args): return e[name](store,*args)
def frame(start,contact=False):
    for offset in (0,1040,1560,3120 if contact else 3640):
        call('edge',1,(start+offset)%2**32)
        call('edge',0,(start+offset+260)%2**32)
    call('poll',(start+4000)%2**32)  # loop() polls after its FREE slot has closed.
for offset in (0,2**32-20000):
    for contact in (False,True):
        call('reset'); assert call('network')==1; assert call('outputs',offset)==4
        frame(offset+1000,contact); assert call('network')==1
        frame(offset+17250,contact); assert call('network')==0
        assert call('outputs',(offset+21500)%2**32)==(5 if contact else 3)
        assert call('outputs',(offset+120000)%2**32)==4
        assert call('recovery',0,1000000,0)==0
        assert call('network')==0  # Loss of the probe must not restore Wi-Fi.
        assert call('update')==0  # A stale web request cannot start an update.
call('reset'); assert call('network')==1; assert call('update')==1
frame(1000); frame(17250)
assert call('network')==1; assert call('outputs',21500)==4
assert call('update')==1  # Retrying after an upload failure remains in maintenance.
call('reset'); assert call('network')==1; assert call('outputs',0)==4
print('PASS: boot Wi-Fi, validated probe latch, loss, OTA lockout, retry and reboot.')

call('reset')
for start in (0,2**32-10000):
    assert call('recovery',0,(start+14999)%2**32,start)==0
    assert call('recovery',0,(start+15000)%2**32,start)==1
    assert call('recovery',1,(start+15000)%2**32,start)==0
print('PASS: recovery AP timeout, rollover and suppression after probe detection.')


# ---- CC1310 station: StationService::Policy + StationLink (svc* exports) ----------------------
HELLO, HEARTBEAT, TRIGGERED, RELEASED, ACK = 0x01, 0x02, 0x03, 0x04, 0x82
CONTACT, ACKWIN, RFLAGS = 0x01, 0x10, 0x80
BOOT, OFF, SERVICE = 0, 1, 2
EV_BOOT_END, EV_SERVICE_ON, EV_SERVICE_AGAIN, EV_IDLE_OFF = 1, 2, 4, 8
S, MS = 1_000_000, 1000
HOLD_US, IDLE_MS = 60 * S, 600_000
ACK2, ACK3 = ACK | 2 << 8, ACK | 3 << 8 | 1 << 16   # plain ACK, ACK with LINK_R_SERVICE


class Station:
    """Station restart at simulated time 0. Times are microseconds from there; the link sees
    base_us + t, the policy base_ms + t / 1000 (both 32-bit, so a test can put the wraps
    anywhere). The probe runs protocol 2 (RFLAGS in every frame) unless proto1 is given."""
    def __init__(s, base_us=0, base_ms=0, proto1=False):
        s.bu, s.bm = base_us, base_ms
        s.trig = 0
        s.rflags = 0 if proto1 else RFLAGS
        call('svcInit')
    def us(s, t): return (s.bu + t) % 2**32
    def ms(s, t): return (s.bm + t // 1000) % 2**32
    def frame(s, kind, flags, t, trig=None):
        r = call('svcFrame', kind, flags | s.rflags, s.trig if trig is None else trig, s.us(t))
        call('svcPoll', s.us(t))
        return r & 0xFFFFFFFF
    def poll(s, t): call('svcPoll', s.us(t))
    def loop(s, t, busy=False): return call('svcLoop', s.ms(t), int(busy))
    def request(s, t): call('svcRequest', s.ms(t))
    def out(s, t, flash=False): return call('svcOutputs', s.us(t), int(flash))
    def stat(s, k, t=0): return call('svcStat', k, s.ms(t)) & 0xFFFFFFFF
    def wdt(s, online): return call('svcStat', 10, int(online)) & 0xFFFFFFFF  # loopWatchdogWanted
    def phase(s): return s.stat(0)
    def wanted(s): return s.stat(1)
    def flag(s): return s.stat(6)
    def holds(s): return s.stat(5)
    def idle_left(s, t): return s.stat(4, t)

    def link(s, t):
        """The probe answers WAKE: HELLO, answered with an ACK."""
        return s.frame(HELLO, ACKWIN, t, trig=s.trig)

    def run(s, t0, t1, contact, loop=True, busy=False, period=100 * MS, phase=0):
        """Heartbeats every `period` from t0 (inclusive) to t1 (exclusive), ACKWIN on every
        5th, with loop() after each. Returns the replies [(t, code)]."""
        replies = []
        k = phase
        t = t0
        while t < t1:
            k += 1
            r = s.frame(HEARTBEAT, (CONTACT if contact else 0) | (ACKWIN if k % 5 == 0 else 0), t)
            if r: replies.append((t, r))
            if loop: s.loop(t, busy)
            t += period
        return replies

    def press(s, t0, until, loop=True, busy=False):
        """The probe's closure at t0 as it sends it: 5 TRIGGERED back to back (3.8 ms apart),
        then CONTACT heartbeats every 100 ms from t0 + 100 ms (reply window on every 5th) until
        `until` (exclusive). Returns the replies."""
        s.trig = (s.trig + 1) % 256
        for i in range(5):
            t = t0 + i * 3800
            if t >= until: break
            s.frame(TRIGGERED, CONTACT, t)
            if loop: s.loop(t, busy)
        return s.run(t0 + 100 * MS, until, True, loop, busy)

    def release(s, t, loop=True):
        for i in range(3): s.frame(RELEASED, 0, t + i * 3600)
        if loop: s.loop(t + 7200)
        return t + 7200


def boot_window(bu, bm):
    st = Station(bu, bm)
    assert st.phase() == BOOT and st.wanted() and not st.stat(2) and not st.stat(3) and st.stat(9)
    assert st.out(0) == 4 and st.loop(S) == 0 and st.wanted()      # no probe yet: Wi-Fi stays on
    assert st.link(2 * S) == ACK2                                       # boot window: no service flag
    assert st.out(2 * S) == 3                                           # READY with Wi-Fi still on
    assert st.loop(2 * S) == EV_BOOT_END and st.phase() == OFF and not st.wanted() and not st.flag()
    assert st.out(2 * S + 1000) == 3 and st.loop(3 * S) == 0
    # An upload (busy) holds the window open; it closes right after the upload, also without
    # a further frame.
    st = Station(bu, bm)
    st.link(S)
    assert st.loop(S, busy=True) == 0 and st.phase() == BOOT and st.out(S) == 3
    st.frame(HEARTBEAT, 0, S + 100 * MS)
    assert st.loop(S + 100 * MS, busy=True) == 0 and st.phase() == BOOT
    assert st.loop(S + 150 * MS) == EV_BOOT_END and st.phase() == OFF
    # Settings saved over UART (maintenance): the window stays open until the restart, the
    # outputs stay off although the probe is linked.
    st = Station(bu, bm)
    call('svcMaintenance')
    st.link(S)
    assert st.loop(S) == 0 and st.phase() == BOOT and st.wanted() and st.out(S) == 4 and not st.stat(9)
    assert st.loop(900 * S) == 0 and st.phase() == BOOT
    # Station firmware upload or restart request: only while the network runs.
    st = Station(bu, bm)
    assert call('svcBeginUpdate') == 1 and st.stat(3) and st.out(0) == 4
    st = Station(bu, bm); st.link(S); st.loop(S)
    assert st.phase() == OFF and call('svcBeginUpdate') == 0 and not st.stat(3)
    # Restart: a fresh boot window whatever happened before.
    st = Station(bu, bm)
    assert st.phase() == BOOT and st.wanted() and st.holds() == 0
    # Client mode: the recovery access point after 15 s offline, only while Wi-Fi is wanted.
    for start in (0, 2**32 - 10000):
        assert call('svcRecovery', 0, (start + 14999) % 2**32, start) == 0
        assert call('svcRecovery', 0, (start + 15000) % 2**32, start) == 1
        assert call('svcRecovery', 1, (start + 15000) % 2**32, start) == 0
    st.link(S); st.loop(S)
    assert call('svcRecovery', 0, 100000, 0) == 0


def linked_off(bu, bm, proto1=False):
    """A station past its boot window with the probe linked, at t = 1 s."""
    st = Station(bu, bm, proto1)
    assert st.link(500 * MS) == ACK2 and st.loop(500 * MS) == EV_BOOT_END
    st.run(600 * MS, S, False)
    return st


def gesture_timing(bu, bm):
    st = linked_off(bu, bm)
    # Released at 59.9 s: nothing.
    t0 = S
    st.press(t0, t0 + 59_900 * MS + 1)                       # last CONTACT frame at 59.9 s
    assert st.stat(7) == 59_900 * MS                          # hold progress (display, serial)
    end = st.release(t0 + 59_900 * MS + 2000)
    assert st.holds() == 0 and st.phase() == OFF and st.stat(7) == 0
    st.run(end + 100 * MS, end + 2 * S, False)
    assert st.holds() == 0 and st.phase() == OFF and not st.wanted()
    # Held exactly 60 s: the frame 60 s after the first one counts, one before it does not.
    t1 = end + 3 * S
    replies = st.press(t1, t1 + HOLD_US)                      # frames up to 59.9 s
    st.frame(HEARTBEAT, CONTACT, t1 + HOLD_US - 1)
    assert st.holds() == 0 and st.loop(t1 + HOLD_US - 1) == 0 and st.phase() == OFF
    assert all(r == ACK2 for _, r in replies) and st.out(t1 + HOLD_US - 1) == 5
    st.frame(HEARTBEAT, CONTACT, t1 + HOLD_US)
    assert st.holds() == 1 and st.stat(7) == 0
    assert st.loop(t1 + HOLD_US) == EV_SERVICE_ON and st.phase() == SERVICE and st.wanted() and not st.flag()
    assert st.loop(t1 + HOLD_US + MS) == 0 and st.flag()    # the flag follows one pass later (station.ino)
    assert st.idle_left(t1 + HOLD_US) == IDLE_MS
    # From now on every ACK carries the service flag (3-byte body); the probe keeps working:
    # the outputs still follow the contact.
    replies = st.run(t1 + HOLD_US + 100 * MS, t1 + 130 * S, True)
    assert replies and all(r == ACK3 for _, r in replies)
    assert st.holds() == 1 and st.out(t1 + 130 * S - 50 * MS) == 5   # the same hold counts once
    end = st.release(t1 + 130 * S)
    assert st.out(end) == 3
    replies = st.run(end + 100 * MS, end + 3 * S, False)
    assert replies and all(r == ACK3 for _, r in replies) and st.out(end + 3 * S) == 3
    return st, end + 3 * S


def gesture_link_loss(bu, bm):
    for polled in (True, False):
        st = linked_off(bu, bm)
        t0 = S
        st.press(t0, t0 + 30 * S)                             # last frame at 29.9 s
        gap = t0 + 29_900 * MS
        if polled:                                            # the radio task sees the loss
            for k in range(1, 6): st.poll(gap + k * 100 * MS)
            assert st.out(gap + 500 * MS) == 4
        resume = gap + 500 * MS                               # no frame for 500 ms > 350 ms
        st.run(resume, resume + 59_900 * MS + 1, True)
        assert st.holds() == 0 and st.phase() == OFF, polled  # 30 s + 60 s closed, but a loss between
        st.run(resume + HOLD_US, resume + HOLD_US + 1, True, loop=False)
        assert st.holds() == 1 and st.loop(resume + HOLD_US) == EV_SERVICE_ON, polled


def rehold_and_idle(bu, bm):
    st, t = gesture_timing(bu, bm)
    assert 0 < st.idle_left(t) < IDLE_MS
    # 5 minutes later, no web request: a second hold restarts the idle timer.
    t2 = t + 300 * S
    assert st.loop(t2) == 0 and st.phase() == SERVICE and st.idle_left(t2) < IDLE_MS - 300_000
    st.press(t2, t2 + HOLD_US + 1, loop=False)
    assert st.holds() == 2
    assert st.loop(t2 + HOLD_US) == EV_SERVICE_AGAIN
    assert st.phase() == SERVICE and st.idle_left(t2 + HOLD_US) == IDLE_MS
    end = st.release(t2 + HOLD_US + 100 * MS)
    entered = t2 + HOLD_US
    # No request: off exactly 10 minutes after the last gesture.
    assert st.loop(entered + IDLE_MS * 1000 - 1000) == 0 and st.phase() == SERVICE and st.idle_left(entered + IDLE_MS * 1000 - 1000) == 1
    assert st.loop(entered + IDLE_MS * 1000) == EV_IDLE_OFF and st.phase() == OFF and not st.wanted() and st.flag()
    assert st.loop(entered + IDLE_MS * 1000 + MS) == 0 and not st.flag()    # cleared one pass later
    # The next ACK is the plain 2-byte one again.
    t3 = entered + IDLE_MS * 1000 + S
    assert st.frame(HELLO, ACKWIN, t3) == ACK2 and st.out(t3) == 3
    # A further hold from OFF turns it on again.
    st.press(t3 + S, t3 + S + HOLD_US + 1, loop=False)
    assert st.loop(t3 + S + HOLD_US) == EV_SERVICE_ON and st.phase() == SERVICE


def idle_timer(bu, bm):
    st = linked_off(bu, bm)
    st.press(S, S + HOLD_US + 1, loop=False)
    te = S + HOLD_US
    assert st.loop(te) == EV_SERVICE_ON
    st.release(te + 100 * MS)
    # Every web request restarts the timer.
    st.request(te + 300 * S)
    assert st.idle_left(te + 300 * S) == IDLE_MS
    assert st.loop(te + 899_999 * MS) == 0 and st.phase() == SERVICE
    st.request(te + 850 * S)
    assert st.loop(te + 1449 * S) == 0 and st.phase() == SERVICE
    assert st.loop(te + 1450 * S) == EV_IDLE_OFF and st.phase() == OFF
    st.request(te + 1451 * S)                                 # a request cannot turn it on again
    assert st.loop(te + 1452 * S) == 0 and st.phase() == OFF
    # An upload or a restart in progress keeps it on past the timeout; the timer restarts
    # when it ends.
    st.press(te + 1500 * S, te + 1500 * S + HOLD_US + 1, loop=False)
    t = te + 1500 * S + HOLD_US
    assert st.loop(t) == EV_SERVICE_ON
    assert st.loop(t + 500 * S, busy=True) == 0 and st.loop(t + 1000 * S, busy=True) == 0 and st.phase() == SERVICE
    assert st.loop(t + 1000 * S) == 0 and st.idle_left(t + 1000 * S) == IDLE_MS
    assert st.loop(t + 1599 * S) == 0 and st.loop(t + 1600 * S) == EV_IDLE_OFF
    # Maintenance (station firmware upload started, settings saved): on until the restart.
    st.press(t + 1700 * S, t + 1700 * S + HOLD_US + 1, loop=False)
    t = t + 1700 * S + HOLD_US
    assert st.loop(t) == EV_SERVICE_ON and call('svcBeginUpdate') == 1
    assert st.loop(t + 3600 * S) == 0 and st.phase() == SERVICE and st.out(t + 3600 * S) == 4


def outputs_ignore_wifi(bu, bm):
    """The same probe traffic gives the same outputs in the boot window (Wi-Fi on), after it
    (off) and in service mode (on); only maintenance and flash writes hold them off."""
    def script(st, t0):
        trace = []
        def sample(t): trace.append((t - t0, st.out(t)))
        st.run(t0, t0 + S, False, loop=False)
        sample(t0 + S - 50 * MS)
        st.trig = (st.trig + 1) % 256
        st.frame(TRIGGERED, CONTACT, t0 + S); sample(t0 + S)
        st.run(t0 + S + 100 * MS, t0 + 2 * S, True, loop=False); sample(t0 + 2 * S - 50 * MS)
        st.release(t0 + 2 * S, loop=False); sample(t0 + 2 * S + 7200)
        st.run(t0 + 2 * S + 100 * MS, t0 + 3 * S, False, loop=False); sample(t0 + 3 * S - 50 * MS)
        sample(t0 + 3 * S + 300 * MS)                          # 400 ms since the last frame
        for k in range(1, 6): st.poll(t0 + 3 * S + k * 100 * MS)
        sample(t0 + 3 * S + 500 * MS)
        st.run(t0 + 4 * S, t0 + 5 * S, False, loop=False); sample(t0 + 5 * S - 50 * MS)
        return trace
    boot = Station(bu, bm)
    # Its HELLO first, as in the other two phases: a protocol 4 station holds READY while it does
    # not know the parameters of a probe it hears without one (verify_station_link.py, query).
    boot.link(S - 100 * MS)
    tb = script(boot, S)
    assert boot.phase() == BOOT and boot.wanted()             # never looped: still the boot window
    off = linked_off(bu, bm)
    to = script(off, 10 * S)
    assert off.phase() == OFF
    svc = linked_off(bu, bm)
    svc.press(S, S + HOLD_US + 1); svc.loop(S + HOLD_US); svc.release(S + HOLD_US + 100 * MS)
    assert svc.phase() == SERVICE and svc.wanted()
    ts = script(svc, S + HOLD_US + S)
    assert svc.phase() == SERVICE and svc.loop(S + HOLD_US + 7 * S) == 0
    assert tb == to == ts, (tb, to, ts)
    assert [o for _, o in tb] == [3, 5, 5, 3, 3, 4, 4, 3]
    # Flash writes (NVS, probe bundle upload): READY low, loop open, trip; back right after.
    t = S + HOLD_US + 7 * S
    svc.frame(HEARTBEAT, 0, t)
    assert svc.out(t) == 3 and svc.out(t, flash=True) == 4 and svc.out(t + 10) == 3
    assert call('svcBeginUpdate') == 1 and svc.out(t + 20) == 4    # maintenance until restart


def loop_watchdog(bu, bm):
    """The loop-task watchdog (station.ino serviceWatchdog, called at the top of loop() and again
    after the policy update) is armed only while the network is off and stays off: never in the
    pass that starts Wi-Fi after a gesture (startNetwork blocks loop() with the watchdog's 2 s
    panic otherwise), nor while Wi-Fi runs or is being stopped, nor in maintenance."""
    st = Station(bu, bm)
    assert st.phase() == BOOT and st.wdt(True) == 0 and st.wdt(False) == 0  # boot window: Wi-Fi on
    st = linked_off(bu, bm)
    assert st.phase() == OFF and st.wdt(True) == 0 and st.wdt(False) == 1  # stop pass, then armed
    st.press(S, S + HOLD_US + 1, loop=False)
    assert st.wdt(False) == 1 and st.loop(S + HOLD_US) == EV_SERVICE_ON
    assert st.wdt(False) == 0 and st.wdt(True) == 0  # this pass starts the network: disarmed first
    te = S + HOLD_US
    st.release(te + 100 * MS)
    assert st.loop(te + IDLE_MS * 1000) == EV_IDLE_OFF and st.phase() == OFF
    assert st.wdt(True) == 0 and st.wdt(False) == 1  # stopNetwork() runs with online still true
    call('svcMaintenance')
    assert st.wdt(False) == 0


def old_probe(bu, bm):
    """A protocol 1 probe image (no RFLAGS in its frames): the gesture still starts service mode
    and the Wi-Fi, but its ACKs keep the 2-byte body it can decode, so it stays linked."""
    st = linked_off(bu, bm, proto1=True)
    t0 = S
    st.press(t0, t0 + HOLD_US + 100 * MS)
    assert st.holds() == 1 and st.phase() == SERVICE and st.wanted()
    assert st.loop(t0 + HOLD_US + MS) == 0 and st.flag()    # set one pass after the gesture pass
    replies = st.run(t0 + HOLD_US + 100 * MS, t0 + HOLD_US + 3 * S, True)
    assert replies and all(r == ACK2 for _, r in replies) and st.out(t0 + HOLD_US + 3 * S - 50 * MS) == 5


for bu, bm in ((0, 0), (2**32 - 30 * S, 2**32 - 1500 * 1000), (2**32 - 61 * S, 2**32 - 61_000)):
    boot_window(bu, bm)
    old_probe(bu, bm)
    gesture_timing(bu, bm)
    gesture_link_loss(bu, bm)
    rehold_and_idle(bu, bm)
    idle_timer(bu, bm)
    outputs_ignore_wifi(bu, bm)
    loop_watchdog(bu, bm)
print('PASS: station service Wi-Fi: boot window (held by uploads and maintenance), 60 s gesture (release at 59.9 s, '
      'link loss, re-hold), 10-minute idle timer (requests, uploads, maintenance), restart, service flag in the ACKs '
      '(not to protocol 1 probes), '
      'outputs independent of Wi-Fi, loop watchdog never armed while Wi-Fi starts, runs or stops, timer wrap.')
