// CC1101 packet-mode driver for the CC1310 probe link (docs/probe-link.md, LinkProtocol.h).
// The register table is computed at compile time from the link PHY constants and the
// 26 MHz crystal; tests/cc1101_regs_wasm.cpp checks it and the derived RF numbers. The
// SPI helpers are templates over a small Port so the host test can run them against a
// register model:
//   bool select();      CS low, wait until SO goes low (chip ready); false = timeout
//   void deselect();    CS high
//   uint8_t xfer(uint8_t);                               one byte
//   void block(const uint8_t *tx, uint8_t *rx, size_t n); n bytes, both buffers valid
//   void waitUs(uint32_t);
//
// Radio state policy. RXOFF_MODE and TXOFF_MODE are both RX, so in normal operation the
// radio never passes through IDLE: it listens between frames, and RX->TX and TX->RX
// switch without a synthesizer calibration (FS_AUTOCAL = 1 calibrates only on IDLE->RX/TX).
// Calibration therefore happens only where the firmware goes through IDLE on purpose:
// start-up, error recovery, and the station's periodic recalibration in quiet slots.
//
// Reply timing (probe frame end -> first preamble bit of the station reply). The probe
// listens 3 ms after a frame with ACKWIN (6 ms after OTA_REQ) and needs our sync word,
// which follows 1.28 ms of preamble and sync, inside that window; the target is to start
// within 1 ms. Path, with SPI at 4 MHz (estimates; verify with a logic analyser):
//   1. GDO0 (IOCFG0 = 0x06) falls at the end of the packet.             ~0
//   2. GPIO ISR stamps micros() and notifies the radio task, which has    5-25 us
//      the highest priority on its core (ISR entry + context switch).
//   3. readPacket(): RXBYTES twice (errata), length byte, burst of L + 2   40-140 us
//      bytes (HEARTBEAT 15 bytes, longest frame 62).
//   4. StationLink::feed(): CRC, decision, reply build (an OTA chunk is    < 50 us
//      48 bytes from memory-mapped flash).
//   5. sendPacket(): TXBYTES check, burst write (ACK 13 bytes, OTA_DATA     30-140 us
//      up to 61), STX.
//   6. RX->TX switch without calibration (datasheet state transition      ~30-40 us
//      table; verify).
// Total about 0.15-0.4 ms, so the probe sees our sync about 1.5-1.7 ms after its frame
// ended. Anything that goes through IDLE adds a ~0.8 ms calibration and is kept out of
// the reply path.
//
// The end of the file holds the station's radio task (StationRadio), which station.ino
// runs and tests/cc1101_regs_wasm.cpp drives against the register model.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "LinkProtocol.h"
#include "StationLink.h"

namespace Cc1101 {

// ---- Registers, strobes, status ------------------------------------------------------
enum : uint8_t {
  IOCFG2 = 0x00, IOCFG1, IOCFG0, FIFOTHR, SYNC1, SYNC0, PKTLEN, PKTCTRL1, PKTCTRL0, ADDR, CHANNR,
  FSCTRL1, FSCTRL0, FREQ2, FREQ1, FREQ0, MDMCFG4, MDMCFG3, MDMCFG2, MDMCFG1, MDMCFG0, DEVIATN,
  MCSM2, MCSM1, MCSM0, FOCCFG, BSCFG, AGCCTRL2, AGCCTRL1, AGCCTRL0, WOREVT1, WOREVT0, WORCTRL,
  FREND1, FREND0, FSCAL3, FSCAL2, FSCAL1, FSCAL0, RCCTRL1, RCCTRL0, FSTEST, PTEST, AGCTEST,
  TEST2, TEST1, TEST0
};
enum : uint8_t { SRES = 0x30, SFSTXON, SXOFF, SCAL, SRX, STX, SIDLE, SWOR = 0x38, SPWD, SFRX, SFTX, SWORRST, SNOP };
// Status registers share addresses with the strobes and are read with the burst bit.
enum : uint8_t {
  PARTNUM = 0x30, VERSION, FREQEST, LQI, RSSI, MARCSTATE, WORTIME1, WORTIME0, PKTSTATUS, VCO_VC_DAC,
  TXBYTES, RXBYTES
};
constexpr uint8_t PATABLE = 0x3E, FIFO = 0x3F, READ = 0x80, BURST = 0x40;
enum : uint8_t { MARC_IDLE = 0x01, MARC_RX = 0x0D, MARC_RXFIFO_OVERFLOW = 0x11, MARC_TX = 0x13, MARC_TXFIFO_UNDERFLOW = 0x16 };
constexpr uint8_t FIFO_OVERFLOW = 0x80;  // RXBYTES / TXBYTES bit 7
constexpr int RSSI_OFFSET_DB = 74;       // datasheet, 433 MHz
constexpr uint8_t PA_10DBM = 0xC0;       // 433 MHz PATABLE value for about +10 dBm

// ---- PHY -> register values -------------------------------------------------------------
struct Phy { uint32_t xtalHz, freqHz, bitrateBps, deviationHz, bandwidthHz, ifHz; };
constexpr Phy LINK_PHY = {26000000u, LINK_FREQ_HZ, LINK_BITRATE_BPS, LINK_DEVIATION_HZ, 135000u, 152000u};

struct Exp { uint8_t e, m; };  // exponent / mantissa pair

// FREQ = f * 2^16 / f_xosc, rounded.
constexpr uint32_t freqWord(const Phy &p) { return uint32_t((uint64_t(p.freqHz) * 65536u + p.xtalHz / 2u) / p.xtalHz); }
// Data rate (256 + M) * 2^E * f_xosc / 2^28: E so that the mantissa fits, M rounded.
constexpr Exp drate(const Phy &p) {
  const uint64_t target = uint64_t(p.bitrateBps) << 28;
  uint8_t e = 0;
  while (e < 15 && target >= (uint64_t(512) * p.xtalHz << e)) ++e;
  uint64_t m = (target + ((uint64_t(p.xtalHz) << e) >> 1)) / (uint64_t(p.xtalHz) << e);
  if (m >= 512) { ++e; m = (target + ((uint64_t(p.xtalHz) << e) >> 1)) / (uint64_t(p.xtalHz) << e); }
  return {e, uint8_t(m - 256)};
}
// RX filter bandwidth f_xosc / (8 * (4 + M) * 2^E), closest to the request.
constexpr Exp chanbw(const Phy &p) {
  Exp best = {0, 0};
  uint32_t bestErr = 0xFFFFFFFFu;
  for (uint8_t e = 0; e < 4; ++e)
    for (uint8_t m = 0; m < 4; ++m) {
      const uint32_t bw = p.xtalHz / ((8u * (4u + m)) << e);
      const uint32_t err = bw > p.bandwidthHz ? bw - p.bandwidthHz : p.bandwidthHz - bw;
      if (err < bestErr) { bestErr = err; best = {e, m}; }
    }
  return best;
}
// Deviation f_xosc / 2^17 * (8 + M) * 2^E, closest to the request.
constexpr Exp deviation(const Phy &p) {
  Exp best = {0, 0};
  uint64_t bestErr = ~uint64_t(0);
  for (uint8_t e = 0; e < 8; ++e)
    for (uint8_t m = 0; m < 8; ++m) {
      const uint64_t dev = (uint64_t(p.xtalHz) * (8u + m) << e) >> 17;
      const uint64_t err = dev > p.deviationHz ? dev - p.deviationHz : p.deviationHz - dev;
      if (err < bestErr) { bestErr = err; best = {e, m}; }
    }
  return best;
}
// Bench test option: the preamble the station sends, in bytes (rounded up to a CC1101 step,
// 2..24). Default: the link's LINK_PREAMBLE_BYTES. A longer one gives the synthesizer more
// time after the RX->TX switch (no calibration) before the payload starts; replyDeadline()
// still assumes LINK_PREAMBLE_BYTES, so a reply started late in its slot may miss the window.
#ifndef STATION_PREAMBLE_BYTES
#define STATION_PREAMBLE_BYTES LINK_PREAMBLE_BYTES
#endif
// FSCTRL0: a signed synthesizer offset in steps of F_XOSC / 2^14 (1.59 kHz at 26 MHz), for TX
// and RX alike. Default +7 (+11.1 kHz): the middle of the window in which the probe receives
// the station. Measured on the bench with probe version 15 (119 kHz filter), station offset
// -> share of the station's replies the probe decoded: -9.5 kHz 20 % (and the link was lost),
// -4.8 kHz 98 %, 0 / +9.5 / +14.3 / +19 / +28.6 kHz 100 %. The probe heard by the station
// stays at 0..-2 kHz (FREQEST, absolute), so the station's receiver compensates -11 kHz of
// its +-34 kHz; together that leaves about +-17 kHz on both sides for the crystals of the
// two units (+-10 ppm each is +-8.7 kHz at 434 MHz). With probe version 14 (98 kHz filter)
// and no offset, nine in ten replies failed the CRC.
#ifndef STATION_FREQOFF
#define STATION_FREQOFF 7
#endif
// MDMCFG1 NUM_PREAMBLE code for a preamble length in bytes (0 = 2 bytes ... 7 = 24).
constexpr uint8_t preambleCode(uint32_t bytes) {
  constexpr uint8_t n[8] = {2, 3, 4, 6, 8, 12, 16, 24};
  for (uint8_t i = 0; i < 8; ++i) if (n[i] >= bytes) return i;
  return 7;
}

// Derived numbers (Hz / bps), for the tests and the status output.
constexpr uint32_t freqHz(uint32_t word, uint32_t xtal) { return uint32_t((uint64_t(word) * xtal + 32768u) >> 16); }
constexpr uint32_t drateBps(Exp d, uint32_t xtal) { return uint32_t((uint64_t(256u + d.m) * xtal << d.e) >> 28); }
constexpr uint32_t chanbwHz(Exp b, uint32_t xtal) { return xtal / ((8u * (4u + b.m)) << b.e); }
constexpr uint32_t deviationHz(Exp d, uint32_t xtal) { return uint32_t((uint64_t(xtal) * (8u + d.m) << d.e) >> 17); }

struct Reg { uint8_t addr, value; };
constexpr size_t REG_COUNT = 39;
struct Table {
  Reg reg[REG_COUNT];
  constexpr uint8_t operator[](uint8_t a) const {
    for (size_t i = 0; i < REG_COUNT; ++i) if (reg[i].addr == a) return reg[i].value;
    return 0;
  }
};

constexpr Table makeTable(const Phy &p) {
  const uint32_t f = freqWord(p);
  const Exp dr = drate(p), bw = chanbw(p), dev = deviation(p);
  return Table{{
    {IOCFG2, 0x2E},              // GDO2 high impedance (not connected)
    {IOCFG1, 0x2E},              // GDO1 (= SO) high impedance while CS is high
    {IOCFG0, 0x06},              // GDO0: high from sync word to end of packet, RX and TX
    {FIFOTHR, 0x47},             // ADC retention, FIFO threshold default (unused)
    {SYNC1, uint8_t(LINK_SYNC_WORD >> 24)}, {SYNC0, uint8_t(LINK_SYNC_WORD >> 16)},
    {PKTLEN, LINK_MAX_LEN},      // longer length bytes are discarded by the radio
    {PKTCTRL1, 0x04},            // PQT 0, append RSSI + LQI status bytes, no address check
    {PKTCTRL0, 0x01},            // no whitening, FIFO mode, no hardware CRC, variable length
    {ADDR, 0x00}, {CHANNR, 0x00},
    {FSCTRL1, uint8_t((uint64_t(p.ifHz) * 1024u + p.xtalHz / 2u) / p.xtalHz)},  // IF
    {FSCTRL0, uint8_t(int8_t(STATION_FREQOFF))},  // +11.1 kHz: the probe's receive window, see above
    {FREQ2, uint8_t(f >> 16)}, {FREQ1, uint8_t(f >> 8)}, {FREQ0, uint8_t(f)},
    {MDMCFG4, uint8_t(bw.e << 6 | bw.m << 4 | dr.e)},
    {MDMCFG3, dr.m},
    {MDMCFG2, 0x13},             // DC filter on, GFSK, no Manchester, 30/32 sync bits (sync sent twice)
    {MDMCFG1, uint8_t(preambleCode(STATION_PREAMBLE_BYTES) << 4 | 0x02)},  // no FEC; CHANSPC_E default
    {MDMCFG0, 0xF8},             // channel spacing (unused, CHANNR = 0)
    {DEVIATN, uint8_t(dev.e << 4 | dev.m)},
    {MCSM2, 0x07},               // no RX timeout
    {MCSM1, 0x0F},               // CCA always clear (replies never wait), RXOFF -> RX, TXOFF -> RX
    {MCSM0, 0x18},               // FS_AUTOCAL on IDLE -> RX/TX only, PO_TIMEOUT 149 us
    {FOCCFG, 0x16},              // frequency offset compensation +-BW/4 (crystal tolerances)
    {BSCFG, 0x6C},
    {AGCCTRL2, 0x43}, {AGCCTRL1, 0x40}, {AGCCTRL0, 0x91},  // SmartRF values for <= 100 kbps
    {FREND1, 0x56}, {FREND0, 0x10},  // PATABLE[0] for GFSK
    {FSCAL3, 0xE9}, {FSCAL2, 0x2A}, {FSCAL1, 0x00}, {FSCAL0, 0x1F},
    {TEST2, 0x81}, {TEST1, 0x35}, {TEST0, 0x09},
  }};
}
constexpr Table REGS = makeTable(LINK_PHY);

#if LINK_FREQ_HZ == 433920000u
// Values given in docs/probe-link.md for the 26 MHz crystal.
static_assert(REGS[FREQ2] == 0x10 && REGS[FREQ1] == 0xB0 && REGS[FREQ0] == 0x71, "FREQ");
static_assert(REGS[MDMCFG4] == 0xAA && REGS[MDMCFG3] == 0xF8 && REGS[DEVIATN] == 0x40, "modem");
static_assert(REGS[SYNC1] == 0xD3 && REGS[SYNC0] == 0x91 && (REGS[MDMCFG2] & 7) == 3, "sync");
static_assert(STATION_PREAMBLE_BYTES != LINK_PREAMBLE_BYTES || (REGS[MDMCFG1] >> 4 & 7) == 2, "4 preamble bytes");
#endif

// RSSI status byte -> dBm (two's complement, half-dB steps, floor).
constexpr int rssiDbm(uint8_t raw) {
  const int v = (raw >= 128 ? int(raw) - 256 : int(raw)) - 2 * RSSI_OFFSET_DB;
  return v >= 0 ? v / 2 : -((1 - v) / 2);
}

// ---- SPI access -------------------------------------------------------------------------
template <class P> uint8_t strobe(P &p, uint8_t cmd) {  // returns the chip status byte
  if (!p.select()) return 0xFF;
  const uint8_t s = p.xfer(cmd);
  p.deselect();
  return s;
}
template <class P> bool write(P &p, uint8_t addr, uint8_t v) {
  if (!p.select()) return false;
  p.xfer(addr); p.xfer(v);
  p.deselect();
  return true;
}
// Configuration registers, or status registers 0x30-0x3D (read with the burst bit).
template <class P> bool read(P &p, uint8_t addr, uint8_t &v) {
  if (!p.select()) return false;
  p.xfer(uint8_t(addr | READ | (addr >= PARTNUM && addr <= RXBYTES ? BURST : 0)));
  v = p.xfer(0);
  p.deselect();
  return true;
}
template <class P> bool readBurst(P &p, uint8_t addr, uint8_t *d, size_t n) {
  static const uint8_t zeros[64] = {};
  if (n > sizeof(zeros) || !p.select()) return false;
  p.xfer(uint8_t(addr | READ | BURST));
  p.block(zeros, d, n);
  p.deselect();
  return true;
}
template <class P> bool writeBurst(P &p, uint8_t addr, const uint8_t *d, size_t n) {
  uint8_t sink[64];
  if (n > sizeof(sink) || !p.select()) return false;
  p.xfer(uint8_t(addr | BURST));
  p.block(d, sink, n);
  p.deselect();
  return true;
}
template <class P> bool marcState(P &p, uint8_t &s) {
  if (!read(p, MARCSTATE, s)) return false;
  s &= 0x1F;
  return true;
}
// Errata (SPI read synchronisation): a byte-count register read while the radio updates
// it can be wrong, so read until two consecutive values agree.
template <class P> bool fifoBytes(P &p, uint8_t reg, uint8_t &v) {
  uint8_t a, b;
  if (!read(p, reg, a)) return false;
  for (int i = 0; i < 4; ++i) {
    if (!read(p, reg, b)) return false;
    if (a == b) { v = a; return true; }
    a = b;
  }
  return false;
}
// Bounded wait for a MARCSTATE value (step 10 us).
template <class P> bool waitState(P &p, uint8_t want, uint32_t maxUs) {
  for (uint32_t t = 0;; t += 10) {
    uint8_t s;
    if (marcState(p, s) && s == want) return true;
    if (t >= maxUs) return false;
    p.waitUs(10);
  }
}
// Into IDLE within about 1 ms. SIDLE ends RX, TX and calibration. The two FIFO error
// states are left with the matching flush strobe: the datasheet shows only SFRX / SFTX as
// their exits (and allows those strobes only there or in IDLE), so SIDLE alone may leave
// the radio stuck in them.
template <class P> bool idle(P &p) {
  if (strobe(p, SIDLE) == 0xFF) return false;
  for (uint32_t t = 0;; t += 10) {
    uint8_t s;
    if (!marcState(p, s)) return false;
    if (s == MARC_IDLE) return true;
    if (t >= 1000) return false;
    if (s == MARC_RXFIFO_OVERFLOW || s == MARC_TXFIFO_UNDERFLOW) {
      if (strobe(p, s == MARC_RXFIFO_OVERFLOW ? SFRX : SFTX) == 0xFF) return false;
    } else {
      p.waitUs(10);
    }
  }
}
// Through IDLE back to RX with both FIFOs empty; SRX from IDLE recalibrates (~0.8 ms).
template <class P> bool restartRx(P &p) {
  return idle(p) && strobe(p, SFRX) != 0xFF && strobe(p, SFTX) != 0xFF && strobe(p, SRX) != 0xFF &&
         waitState(p, MARC_RX, 2000);
}
// Periodic synthesizer recalibration: RX is blind for about 0.8 ms.
template <class P> bool calibrate(P &p) { return idle(p) && strobe(p, SRX) != 0xFF && waitState(p, MARC_RX, 2000); }

// Writes the table and the PA level, then reads every register back.
template <class P> bool configure(P &p, const Table &t, uint8_t pa) {
  for (const Reg &r : t.reg) if (!write(p, r.addr, r.value)) return false;
  if (!write(p, PATABLE, pa)) return false;
  for (const Reg &r : t.reg) {
    uint8_t v;
    if (!read(p, r.addr, v) || v != r.value) return false;
  }
  uint8_t v;
  return read(p, PATABLE, v) && v == pa;
}

// ---- Packets ----------------------------------------------------------------------------
enum : int { RX_NONE = 0, RX_ERROR = -1, RX_SKIP = -2 };
struct RxStatus { int8_t rssi; uint8_t lqi; };

// Reads the oldest packet from the RX FIFO. Call it only for complete packets: while GDO0
// is low, or for a packet whose end (GDO0 falling) has been seen. f receives the frame
// (f[0] = length byte), cap >= LINK_FRAME_MAX + 2 (the two status bytes are read into f,
// then removed). Returns the frame size (f[0] + 1); RX_NONE when the FIFO is empty;
// RX_SKIP when an unusable entry was consumed without a flush (the length byte left by a
// packet the radio discarded, or a short noise packet): read on; RX_ERROR after an
// overflow or an inconsistent FIFO, which costs a flush and recalibration (~1 ms).
// Bytes of following packets stay in the FIFO for the next call.
template <class P> int readPacket(P &p, uint8_t *f, size_t cap, RxStatus &st) {
  uint8_t n, len;
  if (cap < LINK_FRAME_MAX + 2u || !fifoBytes(p, RXBYTES, n)) return RX_ERROR;
  if (n & FIFO_OVERFLOW) { restartRx(p); return RX_ERROR; }
  if (!n) return RX_NONE;
  if (!readBurst(p, FIFO, &len, 1)) return RX_ERROR;
  // Length byte above PKTLEN: the radio discarded that packet and restarted RX, so only
  // this byte is left of it; a packet received after it follows directly.
  if (len > LINK_MAX_LEN) return RX_SKIP;
  if (n < len + 3u) { restartRx(p); return RX_ERROR; }
  if (!readBurst(p, FIFO, f + 1, len + 2u)) return RX_ERROR;
  f[0] = len;
  const int dbm = rssiDbm(f[len + 1]);
  st.rssi = int8_t(dbm < -128 ? -128 : dbm > 127 ? 127 : dbm);
  st.lqi = f[len + 2] & 0x7F;  // bit 7 is the (disabled) hardware CRC flag
  f[len + 1] = f[len + 2] = 0;
  if (len < LINK_HEADER_LEN + LINK_CRC_LEN) return RX_SKIP;
  return int(len) + 1;
}

// Loads a frame (f[0] = length byte, n = f[0] + 1) and starts TX. In the reply path the
// radio is in RX and the TX FIFO is empty, so this is a burst write plus STX from RX
// (no calibration). calibrate = true goes through IDLE first: STX then recalibrates
// (~0.8 ms), used for WAKE frames when a recalibration is due. GDO0 rises with the sync
// word and falls when the frame has been sent; TXOFF_MODE then returns to RX.
template <class P> bool sendPacket(P &p, const uint8_t *f, size_t n, bool calibrate) {
  if (n < 2 || n > LINK_FRAME_MAX || size_t(f[0]) + 1u != n) return false;
  if (calibrate) {
    if (!idle(p) || strobe(p, SFTX) == 0xFF) return false;
  } else {
    uint8_t tx;
    if (!fifoBytes(p, TXBYTES, tx)) return false;
    if (tx && (!idle(p) || strobe(p, SFTX) == 0xFF)) return false;  // leftover: flush (slow path)
  }
  return writeBurst(p, FIFO, f, n) && strobe(p, STX) != 0xFF;
}

// ---- Station radio task -------------------------------------------------------------------
// GDO0 edge record (IOCFG0 = 0x06: rises at a sync word, falls at the end of the packet, in
// RX and TX). Written by the GDO0 interrupt and copied by the radio task, both under the
// platform's ISR lock. Every end keeps its own time stamp, so packets that queue up while
// the radio task is held off are still fed with their own end times.
struct GdoEdges {
  static constexpr uint32_t RING = 8;  // power of two
  // Real traffic gives at most a few edges per millisecond (a packet needs about 1.4 ms of
  // preamble, sync word and length byte). Far more means GDO0 lost its configuration and
  // outputs the reset default, CLK_XOSC/192 = 135 kHz.
  static constexpr uint32_t BURST_US = 1000, BURST_EDGES = 16;
  uint32_t syncs = 0, ends = 0, syncAt = 0;
  uint32_t endAt[RING] = {};
  uint32_t burstAt = 0, burstEdges = 0;
  bool storm = false;
  // Interrupt side, one edge at time t. Returns true during a storm: the interrupt must then
  // disable itself; the radio task reconfigures the radio, rearm()s and enables it again.
  __attribute__((always_inline)) bool record(bool high, uint32_t t) {
    if (high) { syncAt = t; ++syncs; }
    else { endAt[ends & (RING - 1)] = t; ++ends; }
    if (t - burstAt >= BURST_US) { burstAt = t; burstEdges = 0; }
    if (++burstEdges > BURST_EDGES) storm = true;
    return storm;
  }
  void rearm() { storm = false; burstEdges = 0; }
};

// The station's radio task as a template over its platform, so the host test can run it
// against the register model with a simulated clock. H provides:
//   P port;                       SPI port (see the top of this file)
//   uint32_t now();               free-running microsecond counter
//   bool gdo0();                  GDO0 level
//   void edges(GdoEdges &e);      copy of the interrupt's record, under the ISR lock
//   void lock(); void unlock();   the link lock around every Link access and output write
//   void drive(uint32_t now);     caller holds the lock: evaluate and write both outputs
//   void edgeIrq(bool on);        GDO0 interrupt off, or rearm() the record and on again
//
// service() is one pass after any wake-up (GDO0 edge, deadline timer, idle timer):
//  1. GDO0 storm: the radio lost its registers; reset and reconfigure it.
//  2. Pending ends. Our own frame's end is the first end counted after its STX that comes
//     at least its air time after the STX (a packet that ended just before the STX may be
//     counted after it). Every other end is a received packet, stamped by the interrupt.
//  3. Drain, while our frame is not on air: read every complete packet in the RX FIFO,
//     oldest first, and feed it with its own end time; the outputs follow each frame. Before
//     a packet beyond the counted ends is read, the interrupt's record is copied again (the
//     packet may have ended during the drain); a packet still without an end gets the
//     current time, never an earlier packet's stamp. While GDO0 is high a packet is
//     arriving, so nothing beyond the counted ends is read before its end.
//     Only the last reply is sent, and only while the probe still listens
//     (Action::replyBy); a later probe frame means its time is over anyway. A late reply
//     is dropped with txDone().
//  4. Link: poll() (WAKE, TX timeout), a flush of the RX FIFO when the link drops, the
//     deferred recalibration, and a check of IOCFG0 about once a second (a CC1101 that
//     lost its registers is reconfigured).
// It returns the microseconds until the next deadline, for the platform's timer.
//
// Recalibration (RX blind about 0.8 ms; FS_AUTOCAL only on IDLE -> RX/TX): while unlinked
// before a WAKE at most every 30 s; while linked at most every 5 minutes, CAL_DEFER_US after
// our ACK to a contact-open HEARTBEAT, and only if no sync word arrived since, the radio is
// idle and no frame came in (Link::lastReplyQuiet). The probe sends nothing for about 100 ms
// after that ACK unless its contact closes, so the delay costs nothing. A closure near that
// heartbeat may lose its first TRIGGERED to our ACK; the second one follows back to back,
// and its sync word ends at most about 4.5 ms + the probe's hot TX lead (radio on, request
// to first preamble bit) after the ACK's end. It cancels the calibration as long as that
// lead stays below CAL_DEFER_US - 4.5 ms, about 5.5 ms (the co-simulation assumes 0.2 ms;
// the CC1310 value is not measured). So at most one TRIGGERED of a closure falls into deaf
// time, as with a random frame loss. tests/link_sim_wasm.cpp uses these constants.
constexpr uint32_t CAL_DEFER_US = 10000;
constexpr uint64_t CAL_UNLINKED_US = 30000000ull, CAL_LINKED_US = 300000000ull;
// Noise floor (RadioWindow noise*): one RSSI read at most every NOISE_PERIOD_US at the end of a
// service() pass, only while nothing is on the air (no TX, GDO0 low, NOISE_QUIET_US since the last
// packet end and our last TX end, no calibration pending), never in the reply path (drain() sends
// its reply first, and a TX blocks sampling). A sample is kept only if no sync word followed it
// within NOISE_CONFIRM_US (it caught a preamble or sync word otherwise) and no TX started meanwhile.
constexpr uint32_t NOISE_PERIOD_US = 100000, NOISE_QUIET_US = 1000, NOISE_CONFIRM_US = 1500;
// Bad frames (StationLink::FEED_BAD) copied for the log per window (StationRadio::takeBad()).
constexpr uint32_t BAD_DUMPS = 3;

template <class H> class StationRadio {
 public:
  static constexpr uint32_t CHECK_US = 1000000, ALIVE_US = 100000;
  static constexpr uint32_t TX_END_SLACK_US = 100;  // ISR stamps come after the edge anyway
  // Bench test option STATION_PA: another PATABLE value (433 MHz: 0x60 about 0 dBm, 0x34 about
  // -10 dBm), to move the level at the probe's receiver.
#ifndef STATION_PA
#define STATION_PA ::Cc1101::PA_10DBM
#endif
  uint8_t pa = STATION_PA;
  // Diagnostics for the status output.
  uint32_t radioErrors = 0, rxErrors = 0, overruns = 0, reconfigs = 0, lateReplies = 0, calibrations = 0;
  // Frequency offset of received frames (FREQEST, 2's complement, F_XTAL / 2^14 = 1.59 kHz per
  // step at 26 MHz), read at the end of the first frame of a drain (drain()). The RX path
  // compensates up to about +-34 kHz (FOCCFG), the probe's receive filter far less, so a growing
  // offset shows a link that is about to work one way only. The last value (freqKnown: any yet);
  // min/max per window in the RadioWindow. Under hal.lock().
  int8_t freqLast = 0;
  bool freqKnown = false;
  uint32_t freqFrames = 0;
  // Link metrics of the radio task for the running window (StationLink::RadioWindow), written under
  // hal.lock(). closeWindow() hands it over and starts the next one (call under the link lock).
  void closeWindow(StationLink::RadioWindow &out) {
    out = rw;
    rw = StationLink::RadioWindow();
    badLeft = BAD_DUMPS;
  }
  // The bad frames captured since seq (BAD_DUMPS per window, the newest BAD_DUMPS kept): copies the
  // next one into out and advances seq; false when there is none. Call under the link lock.
  bool takeBad(uint32_t &seq, StationLink::BadFrame &out) const {
    if (seq == badSeq) return false;
    if (badSeq - seq > BAD_DUMPS) seq = badSeq - BAD_DUMPS;
    out = bad[seq % BAD_DUMPS];
    ++seq;
    return true;
  }
  // Seconds since the last synthesizer calibration (any path: periodic, WAKE, restart).
  uint32_t secondsSinceCal() const { return uint32_t((clock - lastCal) / 1000000u); }

  StationRadio(H &h, StationLink::Link &l) : hal(h), link(l) {}

  // The radio is configured and in RX (SRX from IDLE has just calibrated).
  void begin() {
    GdoEdges e;
    hal.edges(e);
    seenEnds = e.ends;
    last32 = hal.now();
    aliveAt = last32;
    nextPass();  // ends a stall alive() has seen
    clock = lastCal = 0;
    checkAt = last32 + CHECK_US;
    txActive = txReply = calDue = flushDue = wasLinked = false;
    stamps = 0;
    irqOn = true;
    radioErrors = rxErrors = overruns = reconfigs = lateReplies = calibrations = 0;
    seenSyncs = e.syncs; syncsPending = 0;
    noisePending = noiseTx = false;
    noiseNextAt = lastPktEndUs = lastTxEndUs = last32;
    badLeft = BAD_DUMPS;
  }

  // service() ran within ALIVE_US. Link state and output timers advance only in this task,
  // so the outputs must not stay active on a stalled task. A stall, once seen (the loop task
  // evaluates this on every pass), sticks until the next service() pass: the 32-bit
  // differences here and in Link::linked() come round again 2^32 us (about 72 minutes)
  // after the last pass and would make the stale state look fresh.
  bool alive(uint32_t now) {
    const uint32_t p = passes;  // read before aliveAt: service() stores aliveAt first
    if (p == stalledPasses) return false;
    const int32_t d = int32_t(now - aliveAt);
    if (d >= int32_t(ALIVE_US)) stalledPasses = p;
    return d > -1000 && d < int32_t(ALIVE_US);
  }

  uint32_t service() {
    const uint32_t now = hal.now();
    clock += uint32_t(now - last32);  // 64-bit time for the calibration intervals
    last32 = now;
    aliveAt = now;
    nextPass();  // after aliveAt, see alive()
    GdoEdges e;
    hal.edges(e);
    if (e.storm && irqOn) {  // after a failed attempt the IOCFG0 check retries once a second
      reconfigure();
      return 1000;
    }
    takeEnds(e);
    syncsPending += e.syncs - seenSyncs;  // into the window under the lock (serviceLink())
    seenSyncs = e.syncs;
    if (!txActive) drain();
    const uint32_t next = serviceLink();
    noise();
    return next;
  }

 protected:  // the host test sets the pass counter (its wrap is out of reach of service())
  volatile uint32_t passes = 0, stalledPasses = 0xFFFFFFFFu;  // service() passes; alive()'s latch

 private:
  H &hal;
  StationLink::Link &link;
  volatile uint32_t aliveAt = 0;  // read by the loop task for the outputs
  // Counts a pass, skipping the value alive() latched: the free-running count would reach it
  // again 2^32 passes later and alive() would then report a stall right after a pass.
  void nextPass() {
    uint32_t n = passes + 1;
    if (n == stalledPasses) ++n;
    passes = n;
  }
  uint64_t clock = 0, lastCal = 0;
  uint32_t last32 = 0, seenEnds = 0, checkAt = 0;
  bool txActive = false, txReply = false;
  uint32_t txStartEnds = 0, txMinEnd = 0;
  uint32_t stamp[GdoEdges::RING] = {}, stamps = 0;  // ends of received packets, oldest first
  bool calDue = false, flushDue = false, wasLinked = false, irqOn = false;
  uint32_t calAt = 0, calSyncs = 0;
  // Link metrics: the running window, the sync words not yet in it, the bad frames kept for the
  // log, the noise floor sample waiting for its confirmation.
  StationLink::RadioWindow rw;
  uint32_t seenSyncs = 0, syncsPending = 0;
  StationLink::BadFrame bad[BAD_DUMPS];
  uint32_t badSeq = 0, badLeft = BAD_DUMPS;
  bool noisePending = false, noiseTx = false;  // noiseTx: a TX started since the sample
  int8_t noiseDbm = 0;
  uint32_t noiseAtUs = 0, noiseSyncs = 0, noiseNextAt = 0, lastPktEndUs = 0, lastTxEndUs = 0;

  static uint32_t until(uint32_t t, uint32_t now) {
    const int32_t d = StationLink::since(t, now);
    return d > 0 ? uint32_t(d) : 0u;
  }

  void takeEnds(const GdoEdges &e) {
    if (e.ends - seenEnds > GdoEdges::RING) {  // stamps overwritten: keep the newest
      ++overruns;
      seenEnds = e.ends - GdoEdges::RING;
    }
    for (; seenEnds != e.ends; ++seenEnds) {
      const uint32_t at = e.endAt[seenEnds & (GdoEdges::RING - 1)];
      if (txActive && int32_t(seenEnds - txStartEnds) >= 0 && StationLink::since(at, txMinEnd) >= 0) {
        txEnded(at, e);
        continue;
      }
      if (stamps == GdoEdges::RING) {  // cannot happen while the FIFO holds at most 64 bytes
        ++overruns;
        for (uint32_t i = 1; i < stamps; ++i) stamp[i - 1] = stamp[i];
        --stamps;
      }
      stamp[stamps++] = at;
      lastPktEndUs = at;
    }
  }

  void txEnded(uint32_t at, const GdoEdges &e) {
    txActive = false;  // TXOFF_MODE has already switched back to RX
    lastTxEndUs = at;
    hal.lock();
    link.txDone(at);
    ++rw.txFrames;
    const bool quiet = txReply && link.lastReplyQuiet;
    hal.unlock();
    // A sync word after our end (a frame already arriving) rules it out at once.
    if (quiet && clock - lastCal >= CAL_LINKED_US && StationLink::since(e.syncAt, at) <= 0) {
      calDue = true;
      calAt = at + CAL_DEFER_US;
      calSyncs = e.syncs;
    }
  }

  void drain() {
    uint8_t f[LINK_FRAME_MAX + 2], reply[LINK_FRAME_MAX];
    uint8_t replyLen = 0;
    uint32_t replyBy = 0, used = 0;
    bool gotFrame = false;
    for (;;) {
      if (used >= stamps) {
        // GDO0 high: a packet is arriving; only packets whose ends were counted are complete.
        if (hal.gdo0()) break;
        // Beyond the counted ends: a packet that completed after service() copied the record
        // has its end recorded by now, so it gets its own stamp.
        GdoEdges e;
        hal.edges(e);
        takeEnds(e);
      }
      RxStatus st = {int8_t(LINK_RSSI_NONE), 0};
      // FREQEST first: FOC is not gated by carrier sense (FOCCFG), so once the frame has ended
      // the estimate drifts on noise; read right after the end it is the frame's. One SPI read
      // (about 20 us) before the FIFO; the reply deadline leaves more than 1 ms.
      uint8_t fe = 0;
      const bool feOk = !gotFrame && used < stamps && read(hal.port, FREQEST, fe);
      const int n = readPacket(hal.port, f, sizeof(f), st);
      if (feOk && n > 0) feFrame = int8_t(fe), feValid = true;
      if (n == RX_NONE) break;
      // Still no stamp (the interrupt has not run yet): the current time, never earlier than
      // the real end. An earlier packet's stamp would make a timed trip early.
      const uint32_t at = used < stamps ? stamp[used] : hal.now();
      ++used;
      if (n > 0) gotFrame = true;
      if (n == RX_ERROR) ++rxErrors;
      hal.lock();
      if (n > 0) ++rw.pkts;
      else if (n == RX_SKIP) ++rw.skips;
      else ++rw.rxErrors;
      const StationLink::Action &a = link.feed(n > 0 ? f : nullptr, n > 0 ? size_t(n) : 0, at, st.rssi,
                                               n > 0 ? st.lqi : StationLink::LQI_NONE);
      if (link.lastFeed == StationLink::FEED_BAD) captureBad(f, uint8_t(n), at, st);  // at most 61 bytes
      if (a.kind == StationLink::TRANSMIT) {  // replaces an earlier one (still txPending)
        if (replyLen) { ++lateReplies; link.replyDropped(); }
        for (uint8_t i = 0; i < a.len; ++i) reply[i] = a.frame[i];
        replyLen = a.len;
        replyBy = a.replyBy;
      }
      hal.drive(hal.now());  // a trip reaches the outputs before any reply is loaded
      hal.unlock();
      if (n == RX_ERROR) {  // flushed, with whatever the remaining ends belonged to
        used = stamps;
        break;
      }
    }
    // Ends without a packet (the radio discarded it): bad frames, which also end a sync hold.
    hal.lock();
    for (; used < stamps; ++used) link.feed(nullptr, 0, stamp[used], int8_t(LINK_RSSI_NONE));
    hal.unlock();
    stamps = 0;
    if (replyLen) {
      if (StationLink::since(hal.now(), replyBy) <= 0) {
        transmit(reply, replyLen, false, true);
      } else {
        ++lateReplies;
        hal.lock();
        link.txDone(hal.now());
        link.replyDropped();
        hal.unlock();
      }
    }
    if (feValid) {
      feValid = false;
      hal.lock();
      freqLast = feFrame;
      freqKnown = true;
      if (!rw.freqAny || freqLast < rw.freqMin) rw.freqMin = freqLast;
      if (!rw.freqAny || freqLast > rw.freqMax) rw.freqMax = freqLast;
      rw.freqLast = freqLast;
      rw.freqAny = true;
      ++freqFrames;
      hal.unlock();
    }
  }
  int8_t feFrame = 0;     // FREQEST read at the end of the first frame of this drain
  bool feValid = false;

  // A frame link.feed() found bad (caller holds the lock): counted when it carries the paired id,
  // copied while the window's quota lasts (at most 61 bytes; a bad frame gets no reply).
  void captureBad(const uint8_t *f, uint8_t n, uint32_t at, const RxStatus &st) {
    const bool idMatch = link.paired && n >= 6 && link_get32(f + 2) == link.pairedId;
    if (idMatch) ++rw.badId;
    if (!badLeft) return;
    --badLeft;
    StationLink::BadFrame &b = bad[badSeq % BAD_DUMPS];
    b.atUs = at; b.rssi = st.rssi; b.lqi = st.lqi; b.idMatch = idMatch;
    b.n = n <= LINK_FRAME_MAX ? n : uint8_t(LINK_FRAME_MAX);
    for (uint8_t i = 0; i < b.n; ++i) b.f[i] = f[i];
    ++badSeq;
  }

  // Noise floor (NOISE_PERIOD_US): at the end of a service() pass, after the reply and the WAKE are
  // on their way (see the constants). A pending sample is decided first: kept, or dropped if a sync
  // word followed within NOISE_CONFIRM_US or a TX started.
  void noise() {
    const uint32_t now = hal.now();
    GdoEdges e;
    hal.edges(e);
    if (noisePending) {
      bool decided = false, keep = false;
      if (noiseTx) decided = true;
      else if (e.syncs != noiseSyncs) { decided = true; keep = StationLink::since(e.syncAt, noiseAtUs) > int32_t(NOISE_CONFIRM_US); }
      else if (StationLink::since(now, noiseAtUs) >= int32_t(NOISE_CONFIRM_US)) decided = keep = true;
      if (!decided) return;
      noisePending = false;
      if (keep) {
        hal.lock();
        if (!rw.noiseN || noiseDbm < rw.noiseMin) rw.noiseMin = noiseDbm;
        if (!rw.noiseN || noiseDbm > rw.noiseMax) rw.noiseMax = noiseDbm;
        rw.noiseSum += noiseDbm; ++rw.noiseN;
        hal.unlock();
      }
      return;
    }
    if (StationLink::since(noiseNextAt, now) > int32_t(NOISE_PERIOD_US)) noiseNextAt = now;  // out of reach
    if (txActive || !irqOn || calDue || hal.gdo0() || !StationLink::reached(now, noiseNextAt) ||
        uint32_t(now - lastPktEndUs) < NOISE_QUIET_US || uint32_t(now - lastTxEndUs) < NOISE_QUIET_US)
      return;
    uint8_t raw = 0;
    if (!read(hal.port, RSSI, raw)) return;
    const int d = rssiDbm(raw);
    noiseDbm = int8_t(d < -128 ? -128 : d > 127 ? 127 : d);
    noiseAtUs = hal.now();
    noiseSyncs = e.syncs;
    noisePending = true;
    noiseTx = false;
    noiseNextAt = now + NOISE_PERIOD_US;
  }

  uint32_t serviceLink() {
    // A packet in progress (GDO0 high outside our own TX) holds off the next WAKE.
    const bool rxBusy = !txActive && hal.gdo0();
    uint8_t frame[LINK_FRAME_MAX];
    uint8_t len = 0;
    hal.lock();
    const uint32_t now = hal.now();
    rw.syncs += syncsPending;
    syncsPending = 0;
    if (rxBusy) link.sync(now);
    const uint32_t timeouts = link.stats.txTimeouts;
    const StationLink::Action &a = link.poll(now);
    if (a.kind == StationLink::TRANSMIT) {
      for (uint8_t i = 0; i < a.len; ++i) frame[i] = a.frame[i];
      len = a.len;
    }
    const bool timedOut = link.stats.txTimeouts != timeouts;
    const bool linked = link.linked(now);
    const bool quiet = link.lastReplyQuiet;
    uint32_t next = link.nextDeadline(now);
    hal.drive(now);
    hal.unlock();
    if (timedOut) {  // GDO0 never fell after STX: reset the radio state machine
      txActive = false;
      ++radioErrors;
      restart();
    }
    // Whatever a lost link left in the RX FIFO is dropped, so it can never be fed later
    // as a fresh frame.
    if (wasLinked && !linked) flushDue = true;
    wasLinked = linked;
    if (flushDue && !txActive && !rxBusy && !len) {
      flushDue = false;
      restart();
    }
    if (calDue && StationLink::reached(now, calAt)) {
      calDue = false;
      GdoEdges e;
      hal.edges(e);
      if (e.syncs == calSyncs && quiet && !txActive && !rxBusy && !len) {
        if (calibrate(hal.port)) {
          lastCal = clock;
          ++calibrations;
        } else {
          ++radioErrors;
          restart();
        }
      }
    }
    if (StationLink::reached(now, checkAt)) {
      checkAt = now + CHECK_US;
      uint8_t v = 0;
      if (!irqOn || !read(hal.port, IOCFG0, v) || v != REGS[IOCFG0]) reconfigure();
    }
    if (len) transmit(frame, len, !linked && clock - lastCal >= CAL_UNLINKED_US, false);
    if (calDue && until(calAt, now) < next) next = until(calAt, now);
    if (until(checkAt, now) < next) next = until(checkAt, now);
    return next;
  }

  void transmit(const uint8_t *f, uint8_t len, bool cal, bool reply) {
    const uint32_t start = hal.now();
    if (sendPacket(hal.port, f, len, cal)) {
      GdoEdges e;
      hal.edges(e);
      txActive = true;
      txReply = reply;
      noiseTx = true;
      txStartEnds = e.ends;
      txMinEnd = start + link_airtime_us(f[0]) - TX_END_SLACK_US;
      if (cal) {
        lastCal = clock;
        ++calibrations;
      }
      return;
    }
    ++radioErrors;
    restart();
    hal.lock();
    link.txDone(hal.now());
    if (reply) link.replyDropped();
    hal.unlock();
  }

  // Through IDLE back to RX with both FIFOs empty (recalibrates).
  void restart() {
    if (!restartRx(hal.port)) ++radioErrors;
    lastCal = clock;
    stamps = 0;
  }

  // The CC1101 lost its registers (a reset of the radio alone: ESD, supply dip) or does not
  // answer: GDO0 interrupt off, SRES, full configuration with readback, RX. On failure the
  // interrupt stays off and the next IOCFG0 check retries; the link times out meanwhile, so
  // the outputs go inactive.
  void reconfigure() {
    ++reconfigs;
    hal.edgeIrq(false);
    irqOn = false;
    strobe(hal.port, SRES);
    const bool ok = configure(hal.port, REGS, pa) && restartRx(hal.port);
    if (txActive) {
      txActive = false;
      hal.lock();
      link.txDone(hal.now());
      hal.unlock();
    }
    calDue = false;
    stamps = 0;
    if (!ok) {
      ++radioErrors;
      return;
    }
    lastCal = clock;
    GdoEdges e;
    hal.edges(e);
    seenEnds = e.ends;
    seenSyncs = e.syncs;  // the storm's edges are no sync words
    syncsPending = 0;
    noisePending = false;
    hal.edgeIrq(true);
    irqOn = true;
  }
};

}  // namespace Cc1101
