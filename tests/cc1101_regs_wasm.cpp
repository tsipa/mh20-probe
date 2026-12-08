// CC1101 register table, packet helpers and the station radio task
// (firmware/station/Cc1101Packet.h), run against a small model of the CC1101 SPI interface
// with a simulated clock, GDO0 line and the real StationLink; driven by
// tests/verify_cc1101_regs.py.
#include "Cc1101Packet.h"
#include "MachineOutputs.h"

// Exports added after the list in scripts/test.py are named here.
#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif

extern "C" {
void *memset(void *dst, int value, size_t n) {
  auto *p = static_cast<unsigned char *>(dst);
  for (size_t i = 0; i < n; ++i) p[i] = (unsigned char)value;
  return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
  auto *d = static_cast<unsigned char *>(dst);
  auto *s = static_cast<const unsigned char *>(src);
  for (size_t i = 0; i < n; ++i) d[i] = s[i];
  return dst;
}
}

using namespace Cc1101;

// Model: header byte = R/W (bit 7), burst (bit 6), address. Strobes are 0x30-0x3D without
// the burst bit; status registers are 0x30-0x3D read with it. FIFO and PATABLE access as
// in the datasheet. SFRX/SFTX outside IDLE or the matching error state are counted as
// protocol errors, as are FIFO underruns. SFRX / SFTX leave RXFIFO_OVERFLOW /
// TXFIFO_UNDERFLOW to IDLE; whether SIDLE also does is not stated in the datasheet, so it
// is a switch (sidleExits, off by default: the strict reading). SRES resets the radio
// (registers to their reset values, IOCFG0 = 0x3F) but keeps the log and counters.
struct Chip {
  uint8_t regs[0x2F] = {}, pa[8] = {}, rx[128] = {}, tx[64] = {}, log[1024] = {};
  unsigned rxHead = 0, rxCount = 0, txCount = 0, logCount = 0, paIndex = 0;
  unsigned calibrations = 0, badStrobes = 0, underruns = 0, glitches = 0, resets = 0;
  int stuck = -1;  // register that ignores writes
  uint8_t rssiReg = 0, freqest = 0;  // status registers RSSI and FREQEST (mockRssi, mockFreqest)
  bool overflow = false, ready = true, selected = false, sidleExits = false;
  uint8_t marc = MARC_IDLE, header = 0, addr = 0;
  unsigned phase = 0;
  void reset() {  // SRES or power loss of the radio alone
    for (uint8_t &r : regs) r = 0;
    regs[IOCFG0] = 0x3F; regs[IOCFG2] = 0x29; regs[IOCFG1] = 0x2E;  // datasheet reset values
    for (uint8_t &v : pa) v = 0;
    rxHead = rxCount = txCount = 0; overflow = false; marc = MARC_IDLE;
  }
  uint8_t status() const {
    const uint8_t st = marc == MARC_RX ? 1 : marc == MARC_TX ? 2 : 0;
    return uint8_t(st << 4 | (rxCount > 15 ? 15 : rxCount));
  }
  void strobe(uint8_t s) {
    switch (s) {
      case SRES: reset(); ++resets; break;
      case SIDLE:
        if (sidleExits || (marc != MARC_RXFIFO_OVERFLOW && marc != MARC_TXFIFO_UNDERFLOW)) marc = MARC_IDLE;
        break;
      case SRX: if (marc == MARC_IDLE) ++calibrations; marc = MARC_RX; break;  // FS_AUTOCAL = 1
      case STX: if (marc == MARC_IDLE) ++calibrations; marc = MARC_TX; break;
      case SCAL: if (marc == MARC_IDLE) ++calibrations; else ++badStrobes; break;
      case SFRX:
        if (marc != MARC_IDLE && marc != MARC_RXFIFO_OVERFLOW) ++badStrobes;
        else { rxHead = rxCount = 0; overflow = false; marc = MARC_IDLE; }
        break;
      case SFTX:
        if (marc != MARC_IDLE && marc != MARC_TXFIFO_UNDERFLOW) ++badStrobes;
        else { txCount = 0; marc = MARC_IDLE; }
        break;
      default: break;
    }
  }
  uint8_t statusReg(uint8_t a) {
    switch (a) {
      case VERSION: return 0x14;
      case MARCSTATE: return marc;
      case RSSI: return rssiReg;
      case FREQEST: return freqest;
      case TXBYTES: return uint8_t(txCount);
      case RXBYTES:
        if (glitches) { --glitches; return uint8_t(rxCount + 1); }  // errata: inconsistent read
        return uint8_t((overflow ? FIFO_OVERFLOW : 0) | rxCount);
      default: return 0;
    }
  }
  uint8_t xfer(uint8_t b) {
    if (!selected) return 0xFF;
    if (phase++ == 0) {
      header = b; addr = b & 0x3F;
      if (logCount < sizeof(log)) log[logCount++] = b;
      if (addr >= 0x30 && addr <= 0x3D && !(b & BURST)) strobe(addr);
      return status();
    }
    const bool read = header & READ, burst = header & BURST;
    if (addr == FIFO) {
      if (read) {
        if (!rxCount) { ++underruns; return 0; }
        const uint8_t v = rx[rxHead]; rxHead = (rxHead + 1) % sizeof(rx); --rxCount;
        return v;
      }
      if (txCount < sizeof(tx)) tx[txCount++] = b;
      return status();
    }
    if (addr == PATABLE) {
      const unsigned i = paIndex++ & 7;
      if (read) return pa[i];
      pa[i] = b;
      return status();
    }
    if (addr >= 0x30 && burst && read) return statusReg(addr);
    const uint8_t a = addr;
    if (burst) ++addr;
    if (a >= sizeof(regs)) return 0;
    if (read) return regs[a];
    if (int(a) != stuck) regs[a] = b;
    return status();
  }
};

static Chip chip;
struct MockPort {
  bool select() {
    if (!chip.ready) return false;
    chip.selected = true; chip.phase = 0;
    return true;
  }
  void deselect() { chip.selected = false; chip.paIndex = 0; }
  uint8_t xfer(uint8_t b) { return chip.xfer(b); }
  void block(const uint8_t *t, uint8_t *r, size_t n) { for (size_t i = 0; i < n; ++i) r[i] = chip.xfer(t[i]); }
  void waitUs(uint32_t) {}
};
static MockPort port;
static uint8_t buf[256];
static RxStatus lastRx = {0, 0};

extern "C" {
unsigned regCount() { return REG_COUNT; }
unsigned reg(unsigned i) { return i < REG_COUNT ? unsigned(REGS.reg[i].addr) << 8 | REGS.reg[i].value : 0xFFFF; }
unsigned regValue(unsigned addr) { return REGS[uint8_t(addr)]; }
unsigned freq() { return freqHz(freqWord(LINK_PHY), LINK_PHY.xtalHz); }
unsigned rate() { return drateBps(drate(LINK_PHY), LINK_PHY.xtalHz); }
unsigned dev() { return deviationHz(deviation(LINK_PHY), LINK_PHY.xtalHz); }
unsigned bw() { return chanbwHz(chanbw(LINK_PHY), LINK_PHY.xtalHz); }
unsigned xtal() { return LINK_PHY.xtalHz; }
int rssi(unsigned raw) { return rssiDbm(uint8_t(raw)); }
unsigned airtime(unsigned len) { return link_airtime_us(uint8_t(len)); }
// Rate/deviation/bandwidth codes for an arbitrary PHY (exercises the constexpr search).
unsigned codes(unsigned xtalHz, unsigned bitrate, unsigned devHz, unsigned bwHz) {
  const Phy p = {xtalHz, 433920000u, bitrate, devHz, bwHz, 152000u};
  const Exp d = drate(p), b = chanbw(p), v = deviation(p);
  return unsigned(d.e) << 24 | unsigned(d.m) << 16 | unsigned(b.e << 6 | b.m << 4) << 8 | unsigned(v.e << 4 | v.m);
}

unsigned buffer() { return unsigned(reinterpret_cast<uintptr_t>(buf)); }
void mockReset() { chip = Chip(); }
void mockRx(unsigned n) {  // append n bytes from buf to the RX FIFO
  for (unsigned i = 0; i < n; ++i) { chip.rx[(chip.rxHead + chip.rxCount) % sizeof(chip.rx)] = buf[i]; ++chip.rxCount; }
}
void mockState(unsigned marc) { chip.marc = uint8_t(marc); }
void mockOverflow() { chip.overflow = true; chip.marc = MARC_RXFIFO_OVERFLOW; }
EXPORT(mockUnderflow) void mockUnderflow() { chip.marc = MARC_TXFIFO_UNDERFLOW; }
EXPORT(mockSidleExits) void mockSidleExits(unsigned on) { chip.sidleExits = on; }
EXPORT(mockLoseConfig) void mockLoseConfig() { chip.reset(); chip.marc = MARC_IDLE; }
void mockGlitch(unsigned n) { chip.glitches = n; }
void mockReady(unsigned on) { chip.ready = on; }
void mockStuck(int addr) { chip.stuck = addr; }
void mockTxFill(unsigned n) { chip.txCount = n; }
void mockTxEnd() { chip.txCount = 0; chip.marc = MARC_RX; }  // TXOFF_MODE = RX
unsigned mockStat(unsigned k) {
  switch (k) {
    case 0: return chip.marc; case 1: return chip.rxCount; case 2: return chip.txCount; case 3: return chip.calibrations;
    case 4: return chip.badStrobes; case 5: return chip.underruns; case 6: return chip.logCount; case 7: return chip.pa[0];
    case 8: return chip.resets;
    default: return 0xDEAD;
  }
}
unsigned mockReg(unsigned a) { return a < sizeof(chip.regs) ? chip.regs[a] : 0xFFFF; }
unsigned mockLog(unsigned i) { return i < chip.logCount ? chip.log[i] : 0xFFFF; }
unsigned mockTx(unsigned i) { return i < chip.txCount ? chip.tx[i] : 0xFFFF; }
void mockClearLog() { chip.logCount = 0; }

unsigned drvConfigure() { return configure(port, REGS, PA_10DBM); }
int drvRead(unsigned cap) { return readPacket(port, buf, cap, lastRx); }
int lastRssi() { return lastRx.rssi; }
unsigned lastLqi() { return lastRx.lqi; }
unsigned drvSend(unsigned n, unsigned cal) { return sendPacket(port, buf, n, cal); }
unsigned drvCalibrate() { return calibrate(port); }
unsigned drvRestart() { return restartRx(port); }
unsigned drvVersion() { uint8_t v = 0; return read(port, VERSION, v) ? v : 0x100; }

// ---- Station radio task (Cc1101::StationRadio) on the model -------------------------------
// The platform: a settable clock and GDO0 level, the edge record the GDO0 interrupt would
// write (rEdge), the real StationLink, and the outputs as MachineOutputs::levels().
static StationLink::Link slink;
struct SimHal {
  MockPort port;
  uint32_t t = 0;
  bool gdo = false, irq = true;
  GdoEdges rec;
  int locks = 0;
  unsigned lockErrors = 0, drives = 0, irqOffs = 0, irqOns = 0, out = 0;
  // An edge the interrupt records right after the next copy: it happened while the radio
  // task was running (rEdgeAfterCopy).
  bool lateEdge = false, lateHigh = false;
  uint32_t lateAt = 0;
  uint32_t now() { return t; }
  bool gdo0() { return gdo; }
  void edges(GdoEdges &e) {
    e = rec;
    if (lateEdge) { lateEdge = false; rec.record(lateHigh, lateAt); }
  }
  void lock() { if (locks++) ++lockErrors; }
  void unlock() { if (--locks) ++lockErrors; }
  void drive(uint32_t now) {
    if (locks != 1) ++lockErrors;
    const auto o = MachineOutputs::levels(slink.ready(now), slink.contact(now));
    out = o.ready | o.loopClosed << 1 | o.trip << 2;
    ++drives;
  }
  void edgeIrq(bool on) {
    if (on) { rec.rearm(); ++irqOns; } else ++irqOffs;
    irq = on;
  }
};
static SimHal hal;
// The pass counter's 2^32 wrap is out of reach of service() calls: the test sets the count.
struct TestRadio : StationRadio<SimHal> {
  using StationRadio<SimHal>::StationRadio;
  void setPasses(uint32_t p) { passes = p; }
  uint32_t latched() const { return stalledPasses; }
};
static TestRadio radio(hal, slink);

EXPORT(rInit) void rInit(unsigned pid, unsigned t) {
  slink.begin();
  if (pid) slink.setPairing(true, pid);
  hal.t = t; hal.gdo = false; hal.irq = true; hal.rec = GdoEdges(); hal.lateEdge = false;
  hal.locks = 0; hal.lockErrors = hal.drives = hal.irqOffs = hal.irqOns = hal.out = 0;
  radio.begin();
}
EXPORT(rTime) void rTime(unsigned t) { hal.t = t; }
EXPORT(rGdo) void rGdo(unsigned level) { hal.gdo = level; }
EXPORT(rEdge) unsigned rEdge(unsigned high, unsigned t) { return hal.rec.record(high, t); }
EXPORT(rEdgeAfterCopy) void rEdgeAfterCopy(unsigned high, unsigned t) {
  hal.lateEdge = true; hal.lateHigh = high; hal.lateAt = t;
}
EXPORT(rService) unsigned rService() { return radio.service(); }
EXPORT(rAlive) unsigned rAlive(unsigned now) { return radio.alive(now); }
EXPORT(rSetPasses) void rSetPasses(unsigned p) { radio.setPasses(p); }
EXPORT(rLatched) unsigned rLatched() { return radio.latched(); }
EXPORT(rCalDefer) unsigned rCalDefer() { return CAL_DEFER_US; }
EXPORT(rSuspend) void rSuspend(unsigned on) { slink.setSuspended(on); }
EXPORT(rLatency) void rLatency(unsigned on, unsigned budget) { slink.setLatency(on, budget); }
EXPORT(rReady) unsigned rReady(unsigned now) { return slink.ready(now); }
EXPORT(rContact) unsigned rContact(unsigned now) { return slink.contact(now); }
EXPORT(rStat) unsigned rStat(unsigned k) {
  const auto &c = slink.stats;
  switch (k) {
    case 0: return c.framesOk; case 1: return c.framesBad; case 2: return c.acks; case 3: return c.closures;
    case 4: return slink.txBusy(); case 5: return slink.lastFrameUs(); case 6: return slink.lastReplyQuiet;
    case 7: return c.wakes; case 8: return c.txTimeouts; case 9: return slink.lastLatencyUs;
    case 10: return radio.radioErrors; case 11: return radio.rxErrors; case 12: return radio.overruns;
    case 13: return radio.reconfigs; case 14: return radio.lateReplies; case 15: return radio.calibrations;
    case 16: return hal.lockErrors + unsigned(hal.locks != 0); case 17: return hal.drives; case 18: return hal.irq;
    case 19: return hal.irqOffs; case 20: return hal.irqOns; case 21: return hal.out; case 22: return hal.rec.storm;
    case 23: return slink.probe.lqi; case 24: return slink.lastFeed; case 25: return c.repliesDropped; case 26: return c.replies;
    case 27: return radio.freqKnown; case 28: return unsigned(int(radio.freqLast));
    default: return 0xDEADBEEFu;
  }
}
// ---- Link metrics of the radio task ----------------------------------------------------------------
EXPORT(mockRssi) void mockRssi(unsigned raw) { chip.rssiReg = uint8_t(raw); }
EXPORT(mockFreqest) void mockFreqest(unsigned v) { chip.freqest = uint8_t(v); }
// closeWindow() into a copy (k 0 closes it and returns syncs), then its fields: 0 syncs, 1 txFrames,
// 2 pkts, 3 skips, 4 rxErrors, 5 badId, 6 freqMin, 7 freqMax, 8 freqLast, 9 freqAny, 10 noiseMin,
// 11 noiseMax, 12 noiseSum, 13 noiseN (signed values as int).
static StationLink::RadioWindow rwin;
EXPORT(rWindow) int rWindow(unsigned k) {
  if (k == 0) { hal.lock(); radio.closeWindow(rwin); hal.unlock(); }
  const int v[] = {int(rwin.syncs), int(rwin.txFrames), int(rwin.pkts), int(rwin.skips), int(rwin.rxErrors), int(rwin.badId),
                   rwin.freqMin, rwin.freqMax, rwin.freqLast, rwin.freqAny, rwin.noiseMin, rwin.noiseMax, int(rwin.noiseSum),
                   int(rwin.noiseN)};
  return k < sizeof v / sizeof v[0] ? v[k] : int(0xDEADBEEF);
}
// takeBad(): k 0 takes the next one (1 = got one), then its fields: 1 n, 2 rssi, 3 lqi, 4 idMatch, 5 atUs,
// 6 + i byte i; 200 the sequence counter.
static StationLink::BadFrame bfr;
static uint32_t badSeq;
EXPORT(rBad) int rBad(unsigned k) {
  if (k == 0) { hal.lock(); const bool got = radio.takeBad(badSeq, bfr); hal.unlock(); return got; }
  if (k == 200) return int(badSeq);
  if (k >= 6) return k - 6 < LINK_FRAME_MAX ? bfr.f[k - 6] : -1;
  const int v[] = {0, bfr.n, bfr.rssi, bfr.lqi, bfr.idMatch, int(bfr.atUs)};
  return k < sizeof v / sizeof v[0] ? v[k] : int(0xDEADBEEF);
}
EXPORT(rBadReset) void rBadReset() { badSeq = 0; }
}

