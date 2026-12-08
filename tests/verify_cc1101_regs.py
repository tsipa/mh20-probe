"""CC1101 packet-mode register table (firmware/station/Cc1101Packet.h) against the spec values
and independently computed RF numbers, the FIFO/strobe helpers against an SPI model, and the
station radio task (Cc1101::StationRadio: packet drain, reply rules, own-TX end, deferred
recalibration, link-loss flush, radio reconfiguration, liveness) on that model with the real
StationLink."""
from pathlib import Path
import json
import wasmtime

ROOT = Path(__file__).resolve().parents[1] / 'build/tests'
engine = wasmtime.Engine(); store = wasmtime.Store(engine)
inst = wasmtime.Instance(store, wasmtime.Module.from_file(engine, str(ROOT / 'cc1101_regs.wasm')), [])
e = inst.exports(store)
mem = e['memory']
def call(name, *args): return e[name](store, *args)
call('__wasm_call_ctors')

XTAL, FREQ, RATE, DEV, BW, IF = 26_000_000, 433_920_000, 50_000, 25_000, 135_000, 152_000
NAMES = ['IOCFG2', 'IOCFG1', 'IOCFG0', 'FIFOTHR', 'SYNC1', 'SYNC0', 'PKTLEN', 'PKTCTRL1', 'PKTCTRL0', 'ADDR', 'CHANNR',
         'FSCTRL1', 'FSCTRL0', 'FREQ2', 'FREQ1', 'FREQ0', 'MDMCFG4', 'MDMCFG3', 'MDMCFG2', 'MDMCFG1', 'MDMCFG0', 'DEVIATN',
         'MCSM2', 'MCSM1', 'MCSM0', 'FOCCFG', 'BSCFG', 'AGCCTRL2', 'AGCCTRL1', 'AGCCTRL0', 'WOREVT1', 'WOREVT0', 'WORCTRL',
         'FREND1', 'FREND0', 'FSCAL3', 'FSCAL2', 'FSCAL1', 'FSCAL0', 'RCCTRL1', 'RCCTRL0', 'FSTEST', 'PTEST', 'AGCTEST',
         'TEST2', 'TEST1', 'TEST0']
A = {n: i for i, n in enumerate(NAMES)}
table = [call('reg', i) for i in range(call('regCount'))]
regs = {v >> 8: v & 0xFF for v in table}
assert len(regs) == len(table) == 39, 'duplicate register in the table'
R = {n: regs[A[n]] for n in NAMES if A[n] in regs}

# ---- Values given in docs/probe-link.md ---------------------------------------------------
assert R['FREQ2'] << 16 | R['FREQ1'] << 8 | R['FREQ0'] == 0x10B071
assert R['MDMCFG4'] == 0xAA and R['MDMCFG3'] == 0xF8 and R['DEVIATN'] == 0x40
assert R['SYNC1'] == 0xD3 and R['SYNC0'] == 0x91
assert R['MDMCFG2'] & 7 == 3, 'SYNC_MODE 3: 30/32 bits, 16-bit word sent twice = D391D391'
assert (R['MDMCFG2'] >> 4) & 7 == 1, 'GFSK'
assert not R['MDMCFG2'] & 0x08, 'no Manchester'
assert (R['MDMCFG1'] >> 4) & 7 == 2 and not R['MDMCFG1'] & 0x80, '4 preamble bytes, no FEC'
assert R['PKTCTRL0'] == 0x01, 'variable length, no CRC, no whitening, FIFO mode'
assert R['PKTCTRL1'] & 3 == 0 and R['PKTCTRL1'] & 0x04, 'no address check, status bytes appended'
assert R['PKTLEN'] == 60
assert R['IOCFG0'] == 0x06, 'GDO0: sync word to end of packet'
assert R['IOCFG2'] == 0x2E and R['IOCFG1'] == 0x2E
assert R['MCSM1'] & 3 == 3 and (R['MCSM1'] >> 2) & 3 == 3, 'TXOFF -> RX and RXOFF -> RX'
assert (R['MCSM1'] >> 4) & 3 == 0, 'CCA mode: always clear, a reply never waits'
assert (R['MCSM0'] >> 4) & 3 == 1, 'FS_AUTOCAL: only IDLE -> RX/TX, so RX <-> TX skips calibration'
assert R['MCSM2'] == 0x07 and R['FREND0'] & 7 == 0
assert R['FIFOTHR'] & 0x40, 'ADC retention'

# ---- Independent RF arithmetic -----------------------------------------------------------
fword = round(FREQ * 2**16 / XTAL)
assert fword == 0x10B071
f_actual = fword * XTAL / 2**16
assert abs(call('freq') - f_actual) <= 1 and abs(f_actual - FREQ) <= XTAL / 2**17  # half a FREQ step (198 Hz)
assert round(f_actual / 100) == 4339198  # 433.9198 MHz as in the spec
dr_e, dr_m = R['MDMCFG4'] & 15, R['MDMCFG3']
rate = (256 + dr_m) * 2**dr_e * XTAL / 2**28
assert abs(rate - RATE) / RATE < 0.001 and int(rate) == call('rate')
bw_e, bw_m = R['MDMCFG4'] >> 6, (R['MDMCFG4'] >> 4) & 3
bw = XTAL / (8 * (4 + bw_m) * 2**bw_e)
assert int(bw) == call('bw') == 135416
dv_e, dv_m = R['DEVIATN'] >> 4, R['DEVIATN'] & 7
dev = XTAL / 2**17 * (8 + dv_m) * 2**dv_e
assert int(dev) == call('dev') and abs(dev - DEV) / DEV < 0.02
# Closest deviation code really is the closest one.
assert min(((e, m) for e in range(8) for m in range(8)), key=lambda c: abs(XTAL / 2**17 * (8 + c[1]) * 2**c[0] - DEV)) == (dv_e, dv_m)
f_if = R['FSCTRL1'] * XTAL / 1024
assert abs(f_if - IF) < 1000
# Carson bandwidth of the signal (2 x deviation + bit rate) fits the RX filter with room
# for crystal offsets: 2 x 20 ppm at 434 MHz.
offset = 2 * 20e-6 * FREQ
assert 2 * dev + rate + 2 * offset < bw * 1.05
# Air time of the link frames.
for L, us in ((13, 3520), (9, 2880), (59, 10880)): assert call('airtime', L) == us

def codes(xtal, rate, dev, bw):
    v = call('codes', xtal, rate, dev, bw)
    return v >> 24, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF
assert codes(XTAL, 50000, 25000, 135000) == (10, 0xF8, 0xA0, 0x40)
# SmartRF Studio reference point: 38.4 kbps, 20 kHz deviation, 101.6 kHz filter.
assert codes(XTAL, 38400, 20000, 100000) == (10, 0x83, 0xC0, 0x35)
for rate_bps in (1200, 4800, 9600, 76800, 100000, 250000, 500000):
    de, dm, _, _ = codes(XTAL, rate_bps, 25000, 135000)
    got = (256 + dm) * 2**de * XTAL / 2**28
    assert abs(got - rate_bps) / rate_bps < 0.002, rate_bps
print('PASS: register table matches the spec (FREQ 0x10B071, MDMCFG4 0xAA, MDMCFG3 0xF8, DEVIATN 0x40, '
      'sync D391 30/32, GFSK, 4 preamble bytes, variable length, no CRC/whitening/address, GDO0 0x06, RX after TX/RX).')
print('     RF: %.1f Hz, %.1f bps, deviation %.1f Hz, filter %.0f Hz, IF %.0f Hz' % (f_actual, rate, dev, bw, f_if))

# ---- RSSI conversion ----------------------------------------------------------------------
for raw, dbm in ((0, -74), (1, -74), (2, -73), (127, -11), (128, -138), (255, -75), (0xD0, -98)):
    assert call('rssi', raw) == dbm, (raw, call('rssi', raw))

# ---- SPI helpers against the model --------------------------------------------------------
def mstat(k): return call('mockStat', k)
MARC, RXN, TXN, CAL, BAD, UNDER, LOGN, PA0 = range(8)
MARC_IDLE, MARC_RX, MARC_TX = 0x01, 0x0D, 0x13
SIDLE, SRX, STX, SFRX, SFTX = 0x36, 0x34, 0x35, 0x3A, 0x3B
def log(): return [call('mockLog', i) for i in range(mstat(LOGN))]
def put(data): mem.write(store, bytes(data), call('buffer'))
def get(n): return bytes(mem.read(store, call('buffer'), call('buffer') + n))
def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8): crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
def frame(t, body, seq=5):
    f = bytes([6 + len(body) + 2, t]) + (0x1A2B3C4D).to_bytes(4, 'little') + bytes([seq]) + body
    return f + crc16(f).to_bytes(2, 'big')
HB = frame(0x02, bytes([0x10, 3, 0x86, 0x0B, 0xC4]))   # HEARTBEAT, L = 13
ACK = frame(0x82, bytes([0xC4, 5]))                    # ACK, L = 10

call('mockReset')
assert call('drvVersion') == 0x14 and log() == [0xF1]   # status register read uses the burst bit
call('mockClearLog')
assert call('drvConfigure') == 1 and mstat(PA0) == 0xC0
for addr, value in regs.items(): assert call('mockReg', addr) == value
writes = [b for b in log() if not b & 0x80]
assert writes[:len(table)] == [v >> 8 for v in table] and 0x3E in writes
call('mockReset'); call('mockStuck', A['MDMCFG3'])
assert call('drvConfigure') == 0, 'readback must catch a register that did not take'
call('mockReset'); call('mockReady', 0)
assert call('drvConfigure') == 0 and call('drvRead', 64) == -1 and call('drvSend', len(ACK), 0) == 0 and mstat(LOGN) == 0

# Receive: one packet plus status bytes; then two packets queued back to back.
call('mockReset'); call('mockState', MARC_RX)
put(HB + bytes([0xD0, 0xAA])); call('mockRx', len(HB) + 2)
call('mockClearLog')
assert call('drvRead', 63) == len(HB) and get(len(HB)) == HB
assert call('lastRssi') == -98 and call('lastLqi') == 0x2A and mstat(RXN) == 0
rx_log = log()
assert rx_log == [0xFB, 0xFB, 0xFF, 0xFF], rx_log      # RXBYTES twice (errata), length, burst
put(HB + bytes([0x10, 0x30]) + ACK + bytes([0x20, 0x31])); call('mockRx', len(HB) + len(ACK) + 4)
assert call('drvRead', 63) == len(HB) and get(len(HB)) == HB and call('lastRssi') == -66
assert call('drvRead', 63) == len(ACK) and get(len(ACK)) == ACK and call('lastRssi') == -58
assert call('drvRead', 63) == 0 and mstat(BAD) == 0 and mstat(UNDER) == 0 and mstat(MARC) == MARC_RX
# Errata: an inconsistent RXBYTES read is repeated until two reads agree.
put(HB + bytes([0, 0])); call('mockRx', len(HB) + 2); call('mockGlitch', 1)
assert call('drvRead', 63) == len(HB) and mstat(RXN) == 0
assert call('drvRead', 62) == -1, 'buffer smaller than LINK_FRAME_MAX + 2 is refused'
def strobes(): return [b for b in log() if 0x30 <= b <= 0x3D]
RX_NONE, RX_ERROR, RX_SKIP = 0, -1, -2
# Overflow. The datasheet shows only SFRX as the exit from RXFIFO_OVERFLOW, so the model
# ignores SIDLE there by default: idle() must strobe SFRX itself. Then flushed through
# IDLE, back in RX, recalibrated.
call('mockClearLog'); put(HB); call('mockRx', len(HB)); call('mockOverflow')
cal = mstat(CAL)
assert call('drvRead', 63) == RX_ERROR and mstat(RXN) == 0 and mstat(MARC) == MARC_RX and mstat(BAD) == 0
assert strobes() == [SIDLE, SFRX, SFRX, SFTX, SRX] and mstat(CAL) == cal + 1, strobes()
# A chip that honours SIDLE there takes the short path.
call('mockSidleExits', 1); call('mockClearLog'); put(HB); call('mockRx', len(HB)); call('mockOverflow')
assert call('drvRead', 63) == RX_ERROR and mstat(MARC) == MARC_RX and strobes() == [SIDLE, SFRX, SFTX, SRX]
call('mockSidleExits', 0)
# TXFIFO_UNDERFLOW is left with SFTX (calibrated send, also restartRx and calibrate).
call('mockUnderflow'); call('mockClearLog'); put(ACK)
assert call('drvSend', len(ACK), 1) == 1 and mstat(MARC) == MARC_TX and mstat(BAD) == 0
assert strobes() == [SIDLE, SFTX, SFTX, STX], strobes()
call('mockUnderflow'); assert call('drvRestart') == 1 and mstat(MARC) == MARC_RX and mstat(BAD) == 0
call('mockUnderflow'); assert call('drvCalibrate') == 1 and mstat(MARC) == MARC_RX
call('mockState', MARC_RX)
# A stray length byte of a packet the radio discarded is skipped without a flush; a packet
# received after it follows directly.
call('mockClearLog'); put([200]); call('mockRx', 1)
assert call('drvRead', 63) == RX_SKIP and mstat(RXN) == 0 and SIDLE not in log()
put([61] + list(HB) + [0x10, 0x30]); call('mockRx', 1 + len(HB) + 2)
assert call('drvRead', 63) == RX_SKIP and call('drvRead', 63) == len(HB) and get(len(HB)) == HB
assert mstat(RXN) == 0 and SIDLE not in log() and call('drvRead', 63) == RX_NONE
# An incomplete packet (callers read only complete ones): flush.
put(HB[:10]); call('mockRx', 10)
assert call('drvRead', 63) == RX_ERROR and mstat(RXN) == 0 and mstat(MARC) == MARC_RX
# A short noise packet is consumed whole, without a flush.
call('mockClearLog'); put([3, 1, 2, 3, 0x80, 0x00]); call('mockRx', 6)
assert call('drvRead', 63) == RX_SKIP and mstat(RXN) == 0 and SIDLE not in log()
assert mstat(BAD) == 0 and mstat(UNDER) == 0

# Transmit: reply path from RX is a TXBYTES check, one burst write and STX, no IDLE.
call('mockReset'); call('mockState', MARC_RX); put(ACK)
cal = mstat(CAL)
assert call('drvSend', len(ACK), 0) == 1
tx_log = log()
assert tx_log == [0xFA, 0xFA, 0x7F, STX], tx_log
assert [call('mockTx', i) for i in range(mstat(TXN))] == list(ACK) and mstat(MARC) == MARC_TX and mstat(CAL) == cal
call('mockTxEnd'); assert mstat(MARC) == MARC_RX
# With calibration (WAKE when a recalibration is due): through IDLE, STX calibrates.
call('mockClearLog'); assert call('drvSend', len(ACK), 1) == 1
assert [b for b in log() if 0x30 <= b <= 0x3D] == [SIDLE, SFTX, STX] and mstat(CAL) == cal + 1 and mstat(BAD) == 0
# Leftover bytes in the TX FIFO are flushed (legal only in IDLE) before loading.
call('mockTxEnd'); call('mockTxFill', 5); call('mockClearLog')
assert call('drvSend', len(ACK), 0) == 1 and mstat(TXN) == len(ACK) and mstat(BAD) == 0
assert [b for b in log() if 0x30 <= b <= 0x3D] == [SIDLE, SFTX, STX]
# Malformed frames are not sent.
call('mockTxEnd'); call('mockClearLog')
put(ACK); assert call('drvSend', len(ACK) - 1, 0) == 0
put(bytes([61]) + bytes(61)); assert call('drvSend', 62, 0) == 0
assert mstat(LOGN) == 0 and mstat(TXN) == 0
# Periodic recalibration: IDLE then SRX (FS_AUTOCAL), ends in RX.
call('mockClearLog'); cal = mstat(CAL)
assert call('drvCalibrate') == 1 and mstat(CAL) == cal + 1 and mstat(MARC) == MARC_RX
assert [b for b in log() if 0x30 <= b <= 0x3D] == [SIDLE, SRX]

# SPI time of the reply path for a HEARTBEAT answered with an ACK at 4 MHz (bytes on the
# bus only; per-transaction overhead and the decision come on top).
rx_bytes = 2 + 2 + 2 + (1 + len(HB) + 1)
tx_bytes = 2 + 2 + (1 + len(ACK)) + 1
spi_us = (rx_bytes + tx_bytes) * 8 / 4.0
assert spi_us < 100
print('PASS: SPI helpers: configure + readback, packet read with status bytes, errata re-read, overflow and '
      'underflow exits without relying on SIDLE, stray/short/incomplete handling, TX from RX without IDLE, '
      'calibrated TX, TX FIFO flush, recalibration.')
print('     Reply path HEARTBEAT->ACK: %d SPI bytes, %.0f us at 4 MHz in 8 transactions.' % (rx_bytes + tx_bytes, spi_us))

# ---- Station radio task --------------------------------------------------------------------
PID = 0x1A2B3C4D
ACKWIN, CONTACT = 0x10, 0x01
SRES = 0x30
STATUS = bytes([0x10, 0x30])                     # RSSI, LQI status bytes appended by the radio
RS = dict(framesOk=0, framesBad=1, acks=2, closures=3, txBusy=4, lastFrame=5, quiet=6, wakes=7, txTimeouts=8,
          lastLatency=9, radioErrors=10, rxErrors=11, overruns=12, reconfigs=13, lateReplies=14, calibrations=15,
          lockErrors=16, drives=17, irq=18, irqOffs=19, irqOns=20, out=21, storm=22)
def rs(name): return call('rStat', RS[name]) & 0xFFFFFFFF
def air(L): return (4 + 4 + 1 + L) * 160
def W(t): return t % 2**32
def hb(flags=0, trig=0, seq=5): return frame(0x02, bytes([flags, trig, 0x86, 0x0B, 0xC4]), seq)
def trig_frame(age, trig=1, burst=0): return frame(0x03, bytes([CONTACT, trig]) + age.to_bytes(2, 'little') + bytes([burst]))
def fifo(data): put(data); call('mockRx', len(data))
def edge(high, t): return call('rEdge', high, W(t))
def packet(f, end, counted=True):
    """A received frame in the FIFO; the interrupt saw its sync word and (counted) its end."""
    fifo(f + STATUS)
    edge(1, end - air(f[0]) + 1280)
    if counted: edge(0, end)
def service(t): call('rTime', W(t)); return call('rService')
def tx_frame(): return bytes(call('mockTx', i) for i in range(mstat(TXN)))
def our_end(start, L):
    """The frame we started at `start` has been sent: TXOFF_MODE back to RX, GDO0 edges."""
    call('mockTxEnd'); edge(1, start + 1280 + 40); edge(0, start + air(L) + 40)
def setup(t, paired=PID, suspended=True):
    call('mockReset'); assert call('drvConfigure') == 1
    call('mockState', MARC_RX); call('mockClearLog')
    call('rInit', paired, W(t)); call('rSuspend', int(suspended))

def radio_task(B):
    say = print if B == 0 else (lambda *a: None)   # the second run crosses the 32-bit wrap
    # Drain: every complete packet per wake-up, each fed with its own end time (X5, STA1).
    T = B + 1000000
    setup(T)
    packet(hb(), T); packet(hb(), T + 3720)
    service(T + 9000)                                   # radio task held off 5 ms
    assert rs('framesOk') == 2 and mstat(RXN) == 0 and rs('lastFrame') == W(T + 3720)
    # Fixed-latency trip: a TRIGGERED queued behind its repeat keeps its own end time, so the
    # output comes exactly budget after the contact edge.
    call('rLatency', 1, 20000)
    E = T + 50000
    end1 = E + 1000 + air(13); end2 = end1 + air(13) + 200
    packet(trig_frame(1000), end1); packet(trig_frame(1000 + air(13) + 200, burst=1), end2)
    service(end2 + 300)
    assert rs('closures') == 1 and not call('rContact', W(E + 19999)) and call('rContact', W(E + 20000))
    assert rs('lastLatency') == 20000
    # A packet that completes while the task drains: its end, recorded after service() copied
    # the record, is fetched before the packet is read, so the timed trip is not early and no
    # orphan end is fed later as a bad frame (TRIGGERED: edge at E, 1 ms cold start).
    setup(T)
    call('rLatency', 1, 20000)
    E = T + 200
    tend = E + 1000 + air(13)
    packet(hb(), T)
    fifo(trig_frame(1000) + STATUS); edge(1, tend - air(13) + 1280)
    call('rEdgeAfterCopy', 0, W(tend))
    service(tend + 80)
    assert rs('lastFrame') == W(tend) and rs('closures') == 1 and rs('lastLatency') == 20000
    assert not call('rContact', W(E + 19999)) and call('rContact', W(E + 20000))
    service(tend + 2000); assert rs('framesBad') == 0
    # Its end not recorded at all yet (the interrupt is still pending): the current time, never
    # the previous packet's stamp, so the trip is late by the task's delay, not early.
    setup(T)
    call('rLatency', 1, 20000)
    packet(hb(), T)
    packet(trig_frame(1000), tend, counted=False)
    service(tend + 10)
    assert rs('lastFrame') == W(tend + 10) and rs('closures') == 1
    assert not call('rContact', W(E + 20009)) and call('rContact', W(E + 20010))
    # Ends the interrupt never saw (held off): both packets are still drained at once, so no
    # packet is left behind to be fed later as a fresh frame. The stamps go to the packets
    # oldest first; the one left without gets the current time.
    setup(T)
    packet(hb(), T, counted=False); packet(hb(), T + 3720)
    service(T + 4000)
    assert rs('framesOk') == 2 and mstat(RXN) == 0 and rs('lastFrame') == W(T + 4000)
    fifo([200]); edge(1, T + 14000); edge(0, T + 14160)  # noise with a length byte above PKTLEN
    service(T + 14300)
    assert rs('framesOk') == 2 and rs('framesBad') == 1 and mstat(RXN) == 0 and rs('lastFrame') == W(T + 4000)
    assert SIDLE not in log()
    # GDO0 high: the next packet is arriving. The complete one is fed, the start of the next
    # stays in the FIFO (no flush) until its end.
    setup(T)
    trig = trig_frame(900)
    packet(hb(), T)
    fifo(trig[:6]); edge(1, T + 1500); call('rGdo', 1)
    service(T + 2500)
    assert rs('framesOk') == 1 and mstat(RXN) == 6 and rs('closures') == 0 and SIDLE not in log()
    fifo(trig[6:] + STATUS); edge(0, T + 1500 - 1280 + air(13)); call('rGdo', 0)
    service(T + 4000)
    assert rs('framesOk') == 2 and rs('closures') == 1 and mstat(RXN) == 0 and rs('rxErrors') == 0
    # A length byte left by a discarded packet, then a packet: skipped, read, no flush.
    setup(T)
    fifo([200]); edge(1, T - 1000); edge(0, T - 840)
    packet(hb(), T + 3000)
    service(T + 3200)
    assert rs('framesOk') == 1 and rs('framesBad') == 1 and rs('lastFrame') == W(T + 3000) and SIDLE not in log()
    assert rs('lockErrors') == 0
    say('PASS: radio task drain: all complete packets per wake-up with their own end times (fixed-latency trip '
          'at edge + budget, also for a packet that ends during the drain), never an earlier stamp, ends the '
          'interrupt missed, partial packet left while GDO0 is high, stray length byte.')

    # Replies: sent while the probe listens; late or superseded ones are dropped.
    setup(T)
    packet(hb(ACKWIN), T)
    service(T + 300)
    ack = tx_frame()
    assert rs('acks') == 1 and rs('txBusy') and mstat(MARC) == MARC_TX and ack[1] == 0x82 and len(ack) == 11
    assert strobes()[-1] == STX
    # A packet that ended just before our STX, counted after it: received, not our end; it
    # stays in the FIFO until our frame is out, then is fed with its own end time.
    packet(hb(), T + 250)
    service(T + 400)
    assert rs('txBusy') and rs('framesOk') == 1 and mstat(RXN) == len(hb()) + 2
    our_end(T + 300, 10)
    service(T + 300 + air(10) + 100)
    assert not rs('txBusy') and rs('framesOk') == 2 and rs('lastFrame') == W(T + 250) and mstat(RXN) == 0
    # Late: the probe's 3 ms window (sync word inside it) is over -> dropped with txDone().
    T2 = T + 100000
    packet(hb(ACKWIN), T2); call('mockClearLog')
    service(T2 + 1521)
    assert rs('acks') == 2 and not rs('txBusy') and rs('lateReplies') == 1 and STX not in strobes()
    T3 = T + 200000
    packet(hb(ACKWIN), T3)
    service(T3 + 1520)
    assert rs('txBusy') and strobes()[-1] == STX
    our_end(T3 + 1520, 10); service(T3 + 1520 + air(10) + 100); assert not rs('txBusy')
    # Two ACKWIN frames drained together: only the second one is answered.
    T4 = T + 300000
    packet(hb(ACKWIN, seq=40), T4); packet(hb(ACKWIN, seq=41), T4 + 3720); call('mockClearLog')
    service(T4 + 3800)
    assert rs('txBusy') and tx_frame()[8] == 41 and rs('lateReplies') == 2 and strobes().count(STX) == 1
    our_end(T4 + 3800, 10); service(T4 + 3800 + air(10) + 100); assert not rs('txBusy')
    # A reply whose frame is followed by another (here the closure's TRIGGERED) is late.
    T5 = T + 400000
    packet(hb(ACKWIN), T5); packet(trig_frame(500, trig=1), T5 + 3720); call('mockClearLog')
    service(T5 + 3800)
    assert not rs('txBusy') and rs('lateReplies') == 3 and rs('closures') == 1 and STX not in strobes()
    assert rs('lockErrors') == 0 and rs('out') == 5    # linked, contact closed: READY, loop open
    say('PASS: radio task replies: only the last reply, only while the probe listens (1520 us sent, 1521 us '
          'dropped), own frame end told apart from a packet counted after the STX.')

    # WAKE: calibrated at most every 30 s while unlinked; TX timeout resets the radio.
    setup(T, suspended=False)
    service(T + 10)
    assert rs('wakes') == 1 and rs('txBusy') and strobes()[-1] == STX and SIDLE not in strobes()
    our_end(T + 10, 9); service(T + 10 + air(9) + 100)
    assert not rs('txBusy')
    call('mockClearLog')
    service(T + 30000100)                               # 30 s later: WAKE through IDLE
    assert rs('wakes') == 2 and strobes() == [SIDLE, SFTX, STX] and rs('calibrations') == 1
    call('mockClearLog')
    service(T + 30000100 + 15000)                      # no end of our frame: timeout
    assert rs('txTimeouts') == 1 and rs('radioErrors') == 1 and strobes()[:4] == [SIDLE, SFRX, SFTX, SRX]
    assert rs('wakes') == 3 and strobes()[-1] == STX

    # Deferred recalibration (X1): due 5 minutes after the last one; DEFER after our ACK, not
    # right after it.
    DEFER = call('rCalDefer')
    def quiet_ack(T1):
        packet(hb(ACKWIN), T1)
        service(T1 + 300)
        assert rs('txBusy') and rs('quiet')
        call('mockClearLog')
        te = T1 + 300 + air(10) + 40
        our_end(T1 + 300, 10)
        return te
    setup(T)
    T1 = T + 301000000
    service(T1 - 1000)                                  # 64-bit clock across the 32-bit wrap
    cal0 = mstat(CAL)
    te = quiet_ack(T1)
    d = service(te + 20)
    assert not rs('txBusy') and mstat(CAL) == cal0 and strobes() == [] and d <= DEFER - 20
    service(te + DEFER - 1); assert mstat(CAL) == cal0
    service(te + DEFER)
    assert mstat(CAL) == cal0 + 1 and strobes() == [SIDLE, SRX] and rs('calibrations') == 1 and mstat(MARC) == MARC_RX
    te2 = quiet_ack(te + 100000)                        # 5 minutes not over: none
    service(te2 + 20); service(te2 + DEFER + 1000); assert mstat(CAL) == cal0 + 1 and strobes() == []
    # A sync word within the deferral cancels it: the second TRIGGERED of a closure whose first
    # one our ACK cost. Its sync word ends up to about 4.5 ms + the probe's hot TX lead after our
    # end; with a 1 ms lead that is 5.5 ms, past a 5 ms deferral.
    setup(T)
    service(T1 - 1000)
    cal0 = mstat(CAL)
    te = quiet_ack(T1)
    d = service(te + 20)
    if d < 5510:
        service(te + 20 + d)                            # the deadline timer comes first
    edge(1, te + 5530); service(te + 5540)              # woken by the sync word
    edge(0, te + 5690); service(te + 5700)              # (discarded here; a frame would also clear quiet)
    service(te + DEFER); service(te + DEFER + 4000)
    assert mstat(CAL) == cal0 and SRX not in strobes() and rs('framesBad') == 1
    # A sync word between our end and the task's turn rules it out at once.
    setup(T)
    service(T1 - 1000)
    te = quiet_ack(T1)
    edge(1, te + 900)
    service(te + 1000); call('rGdo', 0); service(te + DEFER)
    assert mstat(CAL) == cal0 and SRX not in strobes()
    assert rs('lockErrors') == 0
    say('PASS: radio task recalibration: WAKE through IDLE every 30 s unlinked; linked %d ms after a quiet ACK '
          'only if no sync word came (also one 5.5 ms after it), at most every 5 minutes; TX timeout restarts RX.'
          % (DEFER // 1000))

    # Link lost: the RX FIFO is flushed (not while a packet is arriving).
    setup(T)
    packet(hb(), T); service(T + 200)
    call('mockClearLog'); cal0 = mstat(CAL)
    call('rGdo', 1); service(T + 350000)
    assert SIDLE not in strobes() and not call('rReady', W(T + 350000))
    call('rGdo', 0); service(T + 351000)
    assert strobes() == [SIDLE, SFRX, SFTX, SRX] and mstat(CAL) == cal0 + 1 and mstat(MARC) == MARC_RX
    service(T + 360000); assert strobes() == [SIDLE, SFRX, SFTX, SRX]   # once
    setup(T)
    packet(hb(), T); service(T + 200); call('mockClearLog')
    service(T + 350000); assert strobes() == [SIDLE, SFRX, SFTX, SRX]
    say('PASS: radio task: RX FIFO flushed once when the link drops, after any packet in progress.')

    # GDO0 storm (the CC1101 reset itself: GDO0 = 135 kHz clock): interrupt off, SRES,
    # reconfigure with readback, RX, interrupt on.
    setup(T)
    flags = [edge(k & 1, T + 10 * k) for k in range(20)]
    assert flags.index(1) == 16 and rs('storm')
    call('mockLoseConfig'); call('mockClearLog')
    service(T + 300)
    assert rs('reconfigs') == 1 and strobes()[0] == SRES and mstat(8) >= 1 and mstat(MARC) == MARC_RX
    assert all(call('mockReg', a) == v for a, v in regs.items()) and mstat(PA0) == 0xC0
    assert rs('irqOffs') == 1 and rs('irqOns') == 1 and rs('irq') and not rs('storm') and rs('radioErrors') == 0
    assert edge(0, T + 5000) == 0 and rs('framesBad') == 0      # storm edges are not packets
    # Lost registers without a storm: found by the IOCFG0 check about once a second.
    call('mockLoseConfig')
    service(T + 999000); assert rs('reconfigs') == 1
    service(T + 1000400); assert rs('reconfigs') == 2 and call('mockReg', A['IOCFG0']) == 0x06
    # A radio that does not answer: the interrupt stays off, the next check retries.
    call('mockLoseConfig'); call('mockReady', 0)
    service(T + 2000500)
    assert rs('reconfigs') == 3 and rs('radioErrors') == 1 and not rs('irq')
    call('mockReady', 1)
    service(T + 2500000); assert rs('reconfigs') == 3
    service(T + 3000600)
    assert rs('reconfigs') == 4 and rs('irq') and call('mockReg', A['IOCFG0']) == 0x06 and mstat(MARC) == MARC_RX
    assert rs('lockErrors') == 0
    say('PASS: radio task recovery: GDO0 storm and lost registers (IOCFG0 check) reconfigure the CC1101; '
          'a silent radio keeps the interrupt off and is retried every second.')

    # Liveness for the outputs (STA7).
    setup(T); service(T)
    assert call('rAlive', W(T + 99999)) and call('rAlive', W(T - 999)) and not call('rAlive', W(T - 1000))
    assert not call('rAlive', W(T + 100000))
    # Seen stalled: not alive again until the next service pass, also where the 32-bit
    # difference alone looks fresh again (2^32 us after the last pass).
    assert not any(call('rAlive', W(T + d)) for d in (99999, 2**31 + 5, 2**32 - 500, 2**32 + 200, 2**32 + 50000))
    service(T + 2**32 + 60000)
    assert call('rAlive', W(T + 2**32 + 60000 + 99999)) and not call('rAlive', W(T + 2**32 + 60000 + 100000))
    # The pass count never takes the latched value, which it would otherwise reach 2^32
    # passes after the latch: alive() would then see a stall right after a pass.
    latched = call('rLatched') & 0xFFFFFFFF
    t = T + 2**32 + 300000
    call('rSetPasses', W(latched - 1)); service(t)
    assert call('rAlive', W(t + 1)) and call('rAlive', W(t + 99999)) and not call('rAlive', W(t + 100000))
    say('PASS: radio task liveness: outputs need a service pass within 100 ms; a task seen stalled stays not alive '
        'until its next pass, also when the 32-bit clock comes round 2^32 us later; the pass count skips the '
        'latched value when it comes round.')

def rwin():
    """Closes the radio task's window; returns its fields (StationLink::RadioWindow)."""
    syncs = call('rWindow', 0)  # closes it (and returns syncs); the other fields of the copy follow
    keys = ('txFrames', 'pkts', 'skips', 'rxErrors', 'badId', 'freqMin', 'freqMax', 'freqLast', 'freqAny', 'noiseMin',
            'noiseMax', 'noiseSum', 'noiseN')
    return dict(zip(keys, (call('rWindow', k) for k in range(1, len(keys) + 1))), syncs=syncs)
def bad_frames():
    out = []
    while call('rBad', 0):
        n = call('rBad', 1)
        out.append(dict(n=n, rssi=call('rBad', 2), lqi=call('rBad', 3), id=call('rBad', 4), at=call('rBad', 5) & 0xFFFFFFFF,
                        f=bytes(call('rBad', 6 + i) & 0xFF for i in range(n))))
    return out
RSSI_READ = 0x34 | 0xC0                          # RSSI status register read (header with read and burst bits)

def radio_metrics(B):
    say = print if B == 0 else (lambda *a: None)
    T = B + 1000000
    # The window's counts: a packet (its FREQEST and LQI), our ACK (a TX frame), a stray length byte (a skip);
    # sync words counted on GDO0 (ours too).
    setup(T); rwin(); bad_frames()
    call('mockFreqest', 0xFB)                    # -5 steps
    packet(hb(ACKWIN), T)
    call('mockClearLog')
    service(T + 300)
    lg = log()
    assert rs('acks') == 1 and call('rStat', 23) == 0x30 and call('rStat', 24) == 0   # LQI from the status byte, FEED_OK
    # The reply path's SPI accesses are those of version 15: FREQEST, RXBYTES twice, the FIFO (length byte,
    # rest), RXBYTES twice (empty), TXBYTES twice, the FIFO, STX; no RSSI read (the noise floor) before the STX.
    assert lg[0] == 0x32 | 0xC0 and lg.index(STX) > 0 and RSSI_READ not in lg[:lg.index(STX)], lg
    assert lg[:lg.index(STX) + 1] == [0xF2, 0xFB, 0xFB, 0xFF, 0xFF, 0xFB, 0xFB, 0xFA, 0xFA, 0x7F, STX], lg
    our_end(T + 300, 10); service(T + 300 + air(10) + 100)
    fifo([200]); edge(1, T + 14000); edge(0, T + 14160); service(T + 14300)
    w = rwin()
    assert (w['syncs'], w['txFrames'], w['pkts'], w['skips'], w['rxErrors'], w['badId'], w['noiseN']) == (3, 1, 1, 1, 0, 0, 0), w
    assert (w['freqMin'], w['freqMax'], w['freqLast'], w['freqAny']) == (-5, -5, -5, 1) and call('rStat', 27) == 1, w
    assert rwin()['freqAny'] == 0 and rwin()['syncs'] == 0  # the next window starts empty
    # Bad frames: counted when they carry the paired id, three per window kept with their bytes, RSSI and LQI.
    setup(T); rwin(); bad_frames()
    for k in range(5):
        f = bytearray(hb(seq=k)); f[8] ^= 0x01   # a body byte flipped: the CRC fails, the id stays
        if k == 4: f[2] ^= 0xFF                   # ... and here the id as well: not the paired probe
        packet(bytes(f), T + 4000 * (k + 1))
        service(T + 4000 * (k + 1) + 300)
        assert call('rStat', 24) == 2              # FEED_BAD
    got = bad_frames()
    assert len(got) == 3 and all(g['id'] == 1 and g['n'] == 14 and g['lqi'] == 0x30 for g in got), got
    assert got[0]['at'] == W(T + 4000) and got[0]['f'][8] == hb(seq=0)[8] ^ 1 and got[0]['rssi'] == -66, got[0]
    assert rwin()['badId'] == 4 and rs('framesBad') == 5
    f = bytearray(hb(seq=9)); f[8] ^= 0x01
    packet(bytes(f), T + 40000); service(T + 40300)
    assert len(bad_frames()) == 1  # a new window, a new quota
    # Noise floor: an RSSI read at most every 100 ms when nothing is on the air, kept 1.5 ms later.
    setup(T); rwin()
    call('mockRssi', 0x10)                       # 16 / 2 - 74 = -66 dBm
    service(T + 2000)
    assert log().count(RSSI_READ) == 1 and rwin()['noiseN'] == 0  # taken, not confirmed yet
    service(T + 2000 + 1499); service(T + 2000 + 1500)
    w = rwin()
    assert (w['noiseN'], w['noiseMin'], w['noiseMax'], w['noiseSum']) == (1, -66, -66, -66), w
    call('mockClearLog')
    service(T + 50000)                           # within the period: none
    assert log().count(RSSI_READ) == 0
    service(T + 102000); service(T + 104000)     # the next one
    assert log().count(RSSI_READ) == 1 and rwin()['noiseN'] == 1
    # A sync word within 1.5 ms of the sample: it caught a preamble or sync word, dropped.
    service(T + 210000)
    edge(1, T + 210000 + 900); call('rGdo', 1); service(T + 210000 + 950); call('rGdo', 0)
    edge(0, T + 210000 + 3000); service(T + 213500)
    assert rwin()['noiseN'] == 0 and rs('framesBad') == 1   # (the discarded packet end)
    # Never with GDO0 high, while we transmit, or within 1 ms of a packet end.
    call('mockClearLog'); call('rGdo', 1); service(T + 400000); call('rGdo', 0)
    assert log().count(RSSI_READ) == 0
    packet(hb(ACKWIN), T + 500000); call('mockClearLog'); service(T + 500300)
    assert rs('txBusy') and log().count(RSSI_READ) == 0   # the reply first; a TX blocks sampling
    service(T + 500300 + 2000)
    assert log().count(RSSI_READ) == 0
    our_end(T + 500300, 10); service(T + 500300 + air(10) + 100)
    assert log().count(RSSI_READ) == 0                    # 60 us after our end: not quiet yet
    service(T + 500300 + air(10) + 1100)
    assert log().count(RSSI_READ) == 1 and rs('lockErrors') == 0
    say('PASS: radio task metrics: per window sync words (ours included), our frames, packets, skips, the paired id in '
        'bad frames (3 kept per window with bytes, RSSI and LQI), FREQEST min/max/last, the LQI reaches the link; the '
        'noise floor sampled at most every 100 ms when the air is quiet and kept only without a sync word in 1.5 ms; '
        'the reply path\'s SPI accesses unchanged (no RSSI read before the STX).')

for B in (0, 2**32 - 2000000):
    radio_task(B)
    radio_metrics(B)
result = {'passed': True, 'registers': {NAMES[a]: '0x%02X' % v for a, v in sorted(regs.items())},
          'rf': {'frequency_hz': round(f_actual, 1), 'bitrate_bps': round(rate, 1), 'deviation_hz': round(dev, 1),
                 'rx_filter_hz': round(bw), 'if_hz': round(f_if)},
          'reply_path_spi_us_4mhz': spi_us,
          'scope': 'Register arithmetic, SPI sequences and the station radio task against a CC1101 model with a '
                   'simulated clock and GDO0; RF behaviour, ESP32 interrupt and task timing on hardware unverified.'}
(ROOT / 'cc1101-validation.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
