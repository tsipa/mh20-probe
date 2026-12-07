// Station side of the CC1310 probe link (docs/probe-link.md): pairing, WAKE cycle, READY
// and contact state, reply-window answers, OTA server and operator commands. Portable
// C++17 without Arduino, allocation or a C library; host-tested by
// tests/station_link_wasm.cpp.
//
// Event interface. The platform executes the returned action at once:
//   feed(frame, n, endUs, rssi)  a packet ended at endUs (n = 0: discarded or unreadable).
//                                Returns the reply to transmit at once (it must start by
//                                Action::replyBy, else drop it and call txDone()), or RECEIVE.
//   sync(now)                    a sync word arrived: a packet is being received.
//   txDone(now)                  the transmission started by the last TRANSMIT ended.
//   poll(now)                    timers. Returns a WAKE to transmit now, or RECEIVE.
// Outputs: ready(now) and contact(now), mapped by MachineOutputs::levels(link, contact).
// Service gesture: Stats::serviceHolds counts holds of the paired probe's contact (closed
// for Config::serviceHoldUs, see serviceHold()); the sketch then raises its Wi-Fi service
// mode and reports it back to the probe with setService() (LINK_R_SERVICE in every ACK to a
// frame that carries LINK_F_RFLAGS, which probes of protocol 2 and later set in every frame).
// READY is high only while the paired probe is linked and actually monitoring for the
// machine: it is low under `probe hold`, from the moment `probe sleep` is entered, while an
// update runs (station serving OTA_DATA or probe frames with LINK_F_OTA) until its verdict
// after the probe's reset is known, and while a late-trip error is latched (closeContact():
// a trip reported too late, or with no known contact edge, until lateHoldUs after a release). The station is deaf for up to 10.9 ms per
// OTA_DATA reply, so trip latency during an update would exceed the documented budget.
//
// Time is the free-running 32-bit microsecond counter. All comparisons use signed
// differences, and every flag that refers to an old timestamp is cleared by poll() when
// it expires, so the counter may wrap freely as long as poll() runs more often than
// every 2^31 us (35 minutes; the station polls every few milliseconds).
//
// Not thread-safe: the station sketch serializes every call with one spinlock.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "LinkProtocol.h"
#include "ProbeImageFormat.h"

namespace StationLink {

inline int32_t since(uint32_t now, uint32_t t) { return int32_t(now - t); }
inline bool reached(uint32_t now, uint32_t t) { return since(now, t) >= 0; }

struct Config {
  uint32_t wakeGapUs = LINK_STATION_WAKE_GAP_US;           // RX between WAKE frames
  uint32_t readyTimeoutUs = LINK_STATION_READY_TIMEOUT_US; // READY drops after this silence
  uint32_t rewakeUs = LINK_STATION_REWAKE_US;              // WAKE resumes after this silence
  // A sync word holds off the next WAKE until the longest frame (length byte + 60 bytes,
  // 9.76 ms after the sync) has arrived; feed() ends the hold earlier.
  uint32_t syncHoldUs = (1u + LINK_MAX_LEN) * LINK_US_PER_BYTE + 500u;
  // Fallback when txDone() never comes: longest station frame (OTA_DATA, 10.88 ms) plus
  // a synthesizer calibration (0.8 ms) plus margin.
  uint32_t txTimeoutUs = 15000;
  // Fixed-latency trip mode, off by default. The contact output of a timed closure (a
  // TRIGGERED, or the RELEASED of a missed closure from a protocol 3 probe, with a valid
  // age_us) is asserted at edge + latencyBudgetUs, with edge = frame end - air time - age_us,
  // so the machine sees a constant delay. Such a frame that arrives after edge + budget (e.g.
  // the first one was lost) trips at once and is counted in Stats::lateTrips; a closure
  // without an edge estimate (saturated age_us, or seen only in a HELLO, HEARTBEAT, OTA frame
  // or the 5-byte RELEASED of an older probe) trips at once and is not counted.
  bool fixedLatency = false;
  uint32_t latencyBudgetUs = 8000;
  // Fixed-latency mode only: a release that arrives before the delayed trip still yields
  // a trip pulse of at least this length, so no closure is ever swallowed.
  uint32_t minTripUs = 2000;
  // Service gesture: the paired probe's contact seen closed this long without a release or
  // a link loss in between.
  uint32_t serviceHoldUs = 60000000u;
  // Late-trip error (see Link::lateError): a new trip shown to the machine more than lateUs
  // after its contact edge (in fixed-latency mode more than the budget, if that is longer),
  // or with no edge estimate, holds READY low until the contact has been seen open for
  // lateHoldUs (less than 2^31 us, like every timer here). lateUs = 0 turns the error off (the
  // host tests of the other contact rules use that).
  uint32_t lateUs = LINK_STATION_LATE_US;
  uint32_t lateHoldUs = LINK_STATION_LATE_HOLD_US;
};

constexpr uint32_t LATENCY_MIN_US = 1000, LATENCY_MAX_US = 60000;

enum : uint8_t { RECEIVE = 0, TRANSMIT = 1 };
struct Action {
  uint8_t kind = RECEIVE;
  uint8_t len = 0;                    // bytes in frame[] (frame[0] + 1)
  uint8_t frame[LINK_FRAME_MAX] = {};
  // Replies from feed() only: the latest time to start transmitting. A later start misses
  // the probe's receive window, so the platform drops the reply and calls txDone().
  uint32_t replyBy = 0;
};

// The probe listens LINK_ACK_WINDOW_US (LINK_OTA_WINDOW_US after OTA_REQ) from the end of
// its frame and needs our sync word inside that window (preamble + sync 1.28 ms); 200 us
// cover loading the TX FIFO, STX and the RX->TX switch.
constexpr uint32_t REPLY_SETUP_US = 200;
inline uint32_t replyDeadline(uint32_t endUs, uint8_t probeType) {
  return endUs + (probeType == LINK_T_OTA_REQ ? LINK_OTA_WINDOW_US : LINK_ACK_WINDOW_US) -
         (LINK_PREAMBLE_BYTES + LINK_SYNC_BYTES) * LINK_US_PER_BYTE - REPLY_SETUP_US;
}

// Link part of the display/serial state code (DisplayPanel.h); the sketch adds its
// platform faults (radio missing, service mode, output guard).
enum State : uint8_t { ST_NO_LINK = 0, ST_READY = 1, ST_TOUCH = 2, ST_HOLD = 3, ST_SLEEP = 4, ST_PAUSED = 5, ST_UPDATE = 6,
                      ST_LATE = 7 };

enum OtaState : uint8_t { OTA_IDLE, OTA_OFFERED, OTA_TRANSFER, OTA_VERIFY, OTA_DONE, OTA_FAILED };
// otaStatus holds the last OTA_RESULT status (LINK_OTA_*) or one of these station verdicts.
enum : uint8_t { OTA_ST_NONE = 0xFF, OTA_ST_RESTARTED = 0xFE, OTA_ST_OLD_VERSION = 0xFD };

struct Stats {
  uint32_t framesOk = 0;     // valid frames from the paired probe
  uint32_t framesBad = 0;    // CRC, length or format errors, discarded packets
  uint32_t foreign = 0;      // valid frames from other probes or stations
  uint32_t wakes = 0, acks = 0, sleeps = 0, offers = 0, otaData = 0, aborts = 0;
  uint32_t closures = 0;     // contact open -> closed transitions
  uint32_t losses = 0;       // READY (link) high -> low transitions
  uint32_t txTimeouts = 0, lateTrips = 0, updatesOk = 0, updatesFailed = 0;
  uint32_t serviceHolds = 0; // completed service gestures (one per hold)
  uint32_t lateErrors = 0;   // late-trip errors latched (Link::lateError)
  // Closures tripped by a later frame of the TRIGGERED burst (burst index > 0): the first one
  // was lost (e.g. sent while the station transmitted), which adds at least one frame time.
  uint32_t firstLost = 0;
};

// How long the contact stayed closed (closed_ms of the RELEASED frames: from the closing
// edge to the release that stayed open), to spot electrical noise on the machine: noise shows
// up as many closures under a few milliseconds. Fixed size, no log or history; the sketch
// keeps one copy in NVS (one blob, rewritten in place). Each closure counts once, by its first
// RELEASED heard (the repeats carry the same trig_count); a closure whose RELEASED frames
// were all lost is not in it (Stats::closures counts every closure).
struct TouchStats {
  static constexpr uint32_t MAGIC = 0x31484354u;  // "TCH1": layout version of the NVS blob
  static constexpr unsigned BINS = 5;
  uint32_t magic = MAGIC;
  uint32_t bins[BINS] = {};      // < 1 ms, 1-4 ms, 5-19 ms, 20-99 ms, 100 ms and more
  uint16_t shortestMs = 0xFFFF;  // shortest closure seen (meaningless while total() is 0)
  uint16_t reserved = 0;

  static unsigned bin(uint16_t ms) { return ms < 1 ? 0 : ms < 5 ? 1 : ms < 20 ? 2 : ms < 100 ? 3 : 4; }
  void add(uint16_t ms) {
    uint32_t &b = bins[bin(ms)];
    if (b != 0xFFFFFFFFu) ++b;
    if (ms < shortestMs) shortestMs = ms;
  }
  uint32_t total() const {  // saturating, like the bins
    uint32_t n = 0;
    for (unsigned i = 0; i < BINS; ++i) n = bins[i] > 0xFFFFFFFFu - n ? 0xFFFFFFFFu : n + bins[i];
    return n;
  }
  bool valid() const { return magic == MAGIC && reserved == 0; }
};
static_assert(sizeof(TouchStats) == 28, "TouchStats is stored as an NVS blob: change MAGIC with the layout");

// What the station knows about the paired probe.
struct ProbeInfo {
  bool versionKnown = false;  // fw_version comes only with HELLO (or OTA_RESULT SAME)
  bool trigKnown = false;
  uint32_t fwVersion = 0;
  uint8_t flags = 0, trigCount = 0, resetReason = 0, lastType = 0;
  uint8_t proto = 0;          // protocol from the last HELLO (0: no HELLO since start)
  uint16_t batteryMv = 0;
  int8_t rssi = LINK_RSSI_NONE;       // last probe frame, measured by the station
  int8_t probeRssi = LINK_RSSI_NONE;  // last station frame, as reported by the probe
};

enum Command : uint8_t {
  CMD_NONE,  // not a probe command
  CMD_HELP, CMD_STATUS, CMD_SLEEP, CMD_WAKE, CMD_HOLD, CMD_PAIR, CMD_UPDATE, CMD_UPDATE_OFF,
  CMD_LATENCY, CMD_LATENCY_OFF, CMD_INVALID,
  CMD_STATS_SAVE,   // the sketch writes the touch statistics to NVS now
  CMD_STATS_RESET   // clears the touch statistics (the sketch writes them at once)
};
enum Result : uint8_t { RES_OK, RES_INFO, RES_NO_BUNDLE, RES_INVALID };

inline bool sameText(const char *a, const char *b) {
  while (*a && *a == *b) { ++a; ++b; }
  return *a == *b;
}
// UART command line ("probe ..."). arg receives the latency budget for CMD_LATENCY.
inline Command parseCommand(const char *line, uint32_t &arg) {
  arg = 0;
  for (const char *p = "probe"; *p; ++p, ++line) if (*line != *p) return CMD_NONE;
  if (!*line) return CMD_HELP;
  if (*line++ != ' ') return CMD_NONE;
  if (sameText(line, "help")) return CMD_HELP;
  if (sameText(line, "status")) return CMD_STATUS;
  if (sameText(line, "sleep")) return CMD_SLEEP;
  if (sameText(line, "wake")) return CMD_WAKE;
  if (sameText(line, "hold")) return CMD_HOLD;
  if (sameText(line, "pair")) return CMD_PAIR;
  if (sameText(line, "update")) return CMD_UPDATE;
  if (sameText(line, "update off")) return CMD_UPDATE_OFF;
  if (sameText(line, "latency off")) return CMD_LATENCY_OFF;
  if (sameText(line, "stats save")) return CMD_STATS_SAVE;
  if (sameText(line, "stats reset")) return CMD_STATS_RESET;
  const char *p = "latency ";
  while (*p && *line == *p) { ++p; ++line; }
  if (*p || !*line) return CMD_INVALID;
  uint32_t v = 0;
  for (int digits = 0; *line; ++line, ++digits) {
    if (*line < '0' || *line > '9' || digits >= 6) return CMD_INVALID;
    v = v * 10u + uint32_t(*line - '0');
  }
  if (v < LATENCY_MIN_US || v > LATENCY_MAX_US) return CMD_INVALID;
  arg = v;
  return CMD_LATENCY;
}

// Stores a pairing change as two separate NVS writes, save(key, value, isBool) -> ok, for the
// keys "id" (u32) and "paired" (bool). They are ordered so that an interruption between them
// never leaves a pairing nobody asked for: pairing writes the id first, unpairing clears the
// flag first. The stored pair is thus always the old pairing, the new one or unpaired, never
// paired with id 0 (which Link::setPairing() also rejects).
template <class Save> bool savePairing(Save &&save, bool isPaired, uint32_t id) {
  return isPaired ? save("id", id, false) && save("paired", 1u, true)
                  : save("paired", 0u, true) && save("id", 0u, false);
}

// Full bundle check (header, both image headers, image and body CRCs). n = bytes
// available at b. Takes tens of milliseconds for a full bundle on the ESP32: call it
// outside the link lock, then hand the result to Link::setBundle().
inline bool validateBundle(const uint8_t *b, size_t n, pbundle_info_t &info) {
  return b && pbundle_parse(b, n, &info) && pbundle_images_ok(b, &info);
}

class Link {
 public:
  // Read-only outside the class (the sketch copies the whole object for its status).
  Config cfg;
  Stats stats;
  TouchStats touches;
  uint32_t touchGeneration = 0;  // increments on every change of touches (sketch saves to NVS)
  ProbeInfo probe;
  bool paired = false;
  uint32_t pairedId = 0;
  uint32_t pairGeneration = 0;  // increments on every pairing change (sketch saves to NVS)
  bool sleepMode = false;       // `probe sleep`: answer SLEEP, stop waking
  bool hold = false;            // `probe hold`: keep the probe linked, outputs inactive
  bool suspended = false;       // station maintenance: no WAKE
  bool service = false;         // Wi-Fi service mode on: LINK_R_SERVICE in every ACK to a LINK_F_RFLAGS frame
  bool armed = false;           // update armed
  uint8_t otaState = OTA_IDLE, otaSlot = 0, otaStatus = OTA_ST_NONE;
  uint32_t otaOffset = 0, otaSize = 0;  // progress: end of the last chunk sent, image size
  uint32_t lastLatencyUs = 0;   // last timed closure: estimated contact edge -> output
  uint8_t lastTripBurst = 0;    // burst index of the TRIGGERED that tripped the last closure seen in one
  // Late-trip error, latched by closeContact(): READY stays low until the contact has been seen
  // open for cfg.lateHoldUs (each new closure restarts that wait from its release). Only begin()
  // (a station restart) clears it otherwise; unpairing or commands do not.
  bool lateError = false;
  uint32_t lateTripUs = 0;      // edge -> output of the closure that latched it (0: edge unknown)
  // The last reply was an ACK to a contact-open HEARTBEAT: the probe sends nothing for
  // about 100 ms unless the contact closes, so the sketch may recalibrate the radio.
  bool lastReplyQuiet = false;

  void begin(const Config &c = Config()) {
    *this = Link();
    cfg = c;
  }
  // Pairing restored from NVS at boot (does not change pairGeneration). Id 0 is never a
  // pairing (the probe avoids it, and an interrupted NVS update could leave it behind).
  void setPairing(bool isPaired, uint32_t id) {
    paired = isPaired && validId(id);
    pairedId = paired ? id : 0;
  }
  static bool validId(uint32_t id) { return id != LINK_BROADCAST_ID && id != 0; }
  // Touch statistics restored from NVS at boot (does not change touchGeneration). A blob of
  // another layout or size (checked by the caller) is dropped: counting starts from zero.
  void setTouchStats(const TouchStats &t) { touches = t.valid() ? t : TouchStats(); }
  void setSuspended(bool s) { suspended = s; }
  void setService(bool on) { service = on; }
  void setLatency(bool on, uint32_t budgetUs) {
    cfg.fixedLatency = on;
    if (budgetUs >= LATENCY_MIN_US && budgetUs <= LATENCY_MAX_US) cfg.latencyBudgetUs = budgetUs;
    tripPending = holding = tripRecent = false;  // a pending delayed trip shows at once
  }

  // The bundle must stay readable at b until clearBundle() (memory-mapped flash on the
  // ESP32). info must come from validateBundle().
  void setBundle(const uint8_t *b, const pbundle_info_t &i) { bundle = b; info = i; }
  void clearBundle() {
    bundle = nullptr;
    armed = false;
    if (otaState == OTA_OFFERED || otaState == OTA_TRANSFER) otaState = OTA_IDLE;
  }
  bool hasBundle() const { return bundle != nullptr; }
  uint32_t bundleVersion() const { return bundle ? info.fw_version : 0; }

  bool waking() const { return wakingNow; }
  bool txBusy() const { return txPending; }
  bool linked(uint32_t now) const {
    // A frame stamped slightly after `now` (sampled before the radio task ran) counts too.
    // A frame "ahead" by more than the timeout is a wrapped counter (poll() not called for
    // 2^31 us): not linked.
    const int32_t age = since(now, lastRxUs);
    return hasRx && age < int32_t(cfg.readyTimeoutUs) && age > -int32_t(cfg.readyTimeoutUs);
  }
  // An update is being transferred, or its verdict after the probe's reset is pending.
  bool updating() const {
    return otaState == OTA_TRANSFER || otaState == OTA_VERIFY || (probe.flags & LINK_F_OTA);
  }
  bool ready(uint32_t now) const { return linked(now) && !hold && !sleepMode && !updating() && !lateError; }
  State state(uint32_t now) const {
    const bool isLinked = linked(now);
    if (hold && isLinked) return ST_HOLD;
    if (ready(now)) return contact(now) ? ST_TOUCH : ST_READY;
    if (sleepMode) return ST_SLEEP;
    if (isLinked && lateError) return ST_LATE;
    if (isLinked && updating()) return ST_UPDATE;
    if (suspended) return ST_PAUSED;
    return ST_NO_LINK;
  }
  bool contact(uint32_t now) const {
    if (tripPending && !reached(now, tripAt)) return false;
    return contactState || (holding && !reached(now, holdUntil));
  }
  uint32_t lastFrameUs() const { return lastRxUs; }
  // How long the current service hold has lasted at the last frame (0: no hold running, or
  // it has already counted). For the display and the serial status.
  uint32_t serviceHeldUs() const {
    return holdRun && !holdDone ? holdLastUs - holdSinceUs : 0;
  }
  // The late-trip limit in force: lateUs, or the fixed-latency budget if that is longer.
  uint32_t lateLimitUs() const {
    return cfg.fixedLatency && cfg.latencyBudgetUs > cfg.lateUs ? cfg.latencyBudgetUs : cfg.lateUs;
  }
  // Time until a latched late-trip error clears; 0 while the contact has not been seen open
  // since the closure (the wait has not started) or once it is due (poll() clears it).
  uint32_t lateLeftUs(uint32_t now) const {
    if (!lateError || !lateTimer) return 0;
    const int32_t d = since(lateClearAt, now);
    return d > 0 ? uint32_t(d) : 0u;
  }

  // ---- Radio events -------------------------------------------------------------------
  const Action &feed(const uint8_t *f, size_t n, uint32_t endUs, int8_t rssi) {
    act.kind = RECEIVE; act.len = 0;
    rxHold = false;
    link_msg_t m;
    if (!f || !n || !link_decode(f, n, &m)) { ++stats.framesBad; return act; }
    if (!link_from_probe(m.type) || !accept(m)) { ++stats.foreign; return act; }
    ++stats.framesOk;
    // After READY dropped (no frame for readyTimeoutUs) trig_count is not compared with
    // the old value: the probe may have restarted from 0 with its HELLO lost in a WAKE
    // collision, and a closure missed while unlinked is stale anyway (READY was low).
    const bool fresh = !linked(endUs);
    hasRx = wasLinked = true;
    lastRxUs = endUs;
    wakingNow = false;  // any valid frame from the paired probe stops the WAKE cycle
    lastReplyQuiet = false;
    const uint8_t flags = f[1 + LINK_HEADER_LEN];  // every probe body starts with flags
    probe.flags = flags; probe.rssi = rssi; probe.lastType = m.type;
    switch (m.type) {
      case LINK_T_HELLO: {
        const auto &h = m.u.hello;
        probe.versionKnown = true; probe.fwVersion = h.fw_version; probe.batteryMv = h.battery_mv;
        probe.probeRssi = h.rssi; probe.proto = h.proto; probe.resetReason = h.reset_reason;
        if (otaState == OTA_VERIFY && h.fw_version != info.fw_version) fail(OTA_ST_OLD_VERSION);
        // Back with the bundle version: the transfer completed and all three OTA_RESULT OK
        // were lost. Judge it as after OK (otaSlot is the slot of the last request).
        else if (otaState == OTA_TRANSFER && h.fw_version == info.fw_version) { otaState = OTA_VERIFY; otaStatus = LINK_OTA_OK; verifyRestarted = true; }
        else if (otaState == OTA_TRANSFER) fail(OTA_ST_RESTARTED);
        else if (otaState == OTA_OFFERED) otaState = OTA_IDLE;
        verify(flags, true);
        statusContact(endUs, flags, h.trig_count, true);  // the probe (re)started: resync
        touchKnown = false;  // a restarted probe counts from 0 again: its next RELEASED is new
        break;
      }
      case LINK_T_HEARTBEAT:
        probe.batteryMv = m.u.heartbeat.battery_mv; probe.probeRssi = m.u.heartbeat.rssi;
        verify(flags, fresh);
        statusContact(endUs, flags, m.u.heartbeat.trig_count, fresh);
        break;
      case LINK_T_TRIGGERED: {
        const auto &t = m.u.triggered;
        probe.trigCount = t.trig_count; probe.trigKnown = true;
        verify(flags, fresh);
        if (!contactState) { lastTripBurst = t.burst; if (t.burst) ++stats.firstLost; }
        closeContact(endUs, t.age_us != 0xFFFFu, endUs - link_airtime_us(f[0]) - t.age_us);
        break;
      }
      case LINK_T_RELEASED: {
        // A RELEASED with a new trig_count (while linked) means the whole closure was
        // missed: report it as a trip; the next RELEASED repeat (same count) opens again.
        const auto &r = m.u.released;
        // Protocol 3 probes say how old the closure is (age_us), so its trip is timed as well.
        const bool missed = probe.trigKnown && !fresh && r.trig_count != probe.trigCount;
        lateUnseen(r.trig_count);
        probe.trigCount = r.trig_count; probe.trigKnown = true;
        verify(flags, fresh);
        if (missed) closeContact(endUs, r.age_us != 0xFFFFu, endUs - link_airtime_us(f[0]) - r.age_us);
        else openContact(endUs);
        if (!touchKnown || r.trig_count != touchTrig) {  // first RELEASED of this closure
          touches.add(r.closed_ms); ++touchGeneration;
          touchKnown = true; touchTrig = r.trig_count;
        }
        break;
      }
      case LINK_T_OTA_REQ:
        // OTA frames carry no trig_count; the probe only runs OTA with the contact open.
        if (flags & LINK_F_CONTACT) closeContact(endUs, false, 0);
        serviceHold(endUs, fresh);
        lateRelease(endUs);
        otaRequest(m, endUs);
        return act;  // answered whether or not ACKWIN is set
      case LINK_T_OTA_RESULT:
        if (flags & LINK_F_CONTACT) closeContact(endUs, false, 0);
        otaResult(m);
        break;
      default: break;
    }
    serviceHold(endUs, fresh);
    lateRelease(endUs);
    // The probe left OTA mode without a result we heard (timeout, contact closure).
    if (otaState == OTA_TRANSFER && m.type != LINK_T_OTA_RESULT && !(flags & LINK_F_OTA)) otaState = OTA_IDLE;
    if (flags & LINK_F_ACKWIN) reply(m.type, m.seq, rssi, endUs);
    return act;
  }

  void sync(uint32_t now) {
    if (txPending) return;  // GDO0 also marks our own sync word in TX
    rxHold = true;
    rxHoldUntil = now + cfg.syncHoldUs;
  }

  void txDone(uint32_t now) {
    if (!txPending) return;
    txPending = false;
    if (txWake) nextWakeAt = now + cfg.wakeGapUs;  // RX gap starts at the end of the WAKE
    txWake = false;
  }

  const Action &poll(uint32_t now) {
    act.kind = RECEIVE; act.len = 0;
    // Expire timestamp-based state first, so nothing compares against a stale time.
    if (tripPending && reached(now, tripAt)) tripPending = false;
    if (holding && reached(now, holdUntil)) holding = false;
    if (tripRecent && reached(now, lastTripAt + cfg.minTripUs)) tripRecent = false;
    if (lateTimer && reached(now, lateClearAt)) lateError = lateTimer = false;
    if (rxHold && reached(now, rxHoldUntil)) rxHold = false;
    const bool isLinked = linked(now);
    if (wasLinked && !isLinked) { ++stats.losses; holdRun = false; }
    wasLinked = isLinked;
    if (hasRx && reached(now, lastRxUs + cfg.rewakeUs)) hasRx = false;
    if (txPending) {
      if (!reached(now, txStartUs + cfg.txTimeoutUs)) return act;
      txPending = txWake = false;
      ++stats.txTimeouts;
      nextWakeAt = now;
    }
    if (hasRx || suspended || sleepMode) { wakingNow = false; return act; }
    if (!wakingNow) { wakingNow = true; nextWakeAt = now; }
    if (rxHold || !reached(now, nextWakeAt)) return act;
    act.len = uint8_t(link_encode_wake(act.frame, paired ? pairedId : LINK_BROADCAST_ID, seq++));
    ++stats.wakes;
    transmit(now, true);
    return act;
  }

  // Microseconds until poll() may change something (0 = now), capped at 1 s.
  uint32_t nextDeadline(uint32_t now) const {
    uint32_t best = 1000000u;
    auto at = [&](uint32_t t) {
      const int32_t d = since(t, now);
      const uint32_t u = d > 0 ? uint32_t(d) : 0u;
      if (u < best) best = u;
    };
    if (txPending) at(txStartUs + cfg.txTimeoutUs);
    else if (wakingNow) at(rxHold ? rxHoldUntil : nextWakeAt);
    if (tripPending) at(tripAt);
    if (holding) at(holdUntil);
    if (lateTimer) at(lateClearAt);
    if (hasRx) at(lastRxUs + (linked(now) ? cfg.readyTimeoutUs : cfg.rewakeUs));
    return best;
  }

  // ---- Operator commands ----------------------------------------------------------------
  Result apply(Command c, uint32_t arg) {
    switch (c) {
      case CMD_SLEEP: sleepMode = true; hold = false; return RES_OK;
      case CMD_WAKE: sleepMode = false; hold = false; return RES_OK;
      case CMD_HOLD: hold = true; sleepMode = false; return RES_OK;
      case CMD_PAIR: unpair(); return RES_OK;
      case CMD_UPDATE: return arm();
      case CMD_UPDATE_OFF: disarm(); return RES_OK;
      case CMD_LATENCY: setLatency(true, arg); return RES_OK;
      case CMD_LATENCY_OFF: setLatency(false, 0); return RES_OK;
      case CMD_STATS_SAVE: return RES_OK;  // the sketch's NVS write
      case CMD_STATS_RESET: touches = TouchStats(); ++touchGeneration; return RES_OK;
      case CMD_HELP: case CMD_STATUS: return RES_INFO;
      default: return RES_INVALID;
    }
  }
  // Arming also forgets a failed update of the same bundle.
  Result arm() {
    if (!bundle) return RES_NO_BUNDLE;
    armed = true; otaState = OTA_IDLE; otaStatus = OTA_ST_NONE; otaOffset = 0;
    return RES_OK;
  }
  // Also stops waiting for the verdict of an update (OTA_VERIFY), which holds READY low.
  void disarm() {
    armed = false;
    if (otaState == OTA_OFFERED || otaState == OTA_TRANSFER || otaState == OTA_VERIFY) otaState = OTA_IDLE;
  }
  void unpair() {
    paired = false; pairedId = 0; ++pairGeneration;
    forget();
  }

 private:
  Action act;
  const uint8_t *bundle = nullptr;
  pbundle_info_t info = {};
  uint8_t seq = 0;
  bool hasRx = false, wasLinked = false, wakingNow = false;
  bool txPending = false, txWake = false, rxHold = false;
  uint32_t lastRxUs = 0, nextWakeAt = 0, txStartUs = 0, rxHoldUntil = 0;
  bool contactState = false, tripPending = false, holding = false, tripRecent = false;
  uint32_t tripAt = 0, holdUntil = 0, lastTripAt = 0;
  bool verifyRestarted = false;  // OTA_VERIFY: the probe has restarted since OTA_RESULT OK
  bool holdRun = false, holdDone = false;  // service hold running / already counted
  uint32_t holdSinceUs = 0, holdLastUs = 0;
  bool lateTimer = false;                  // lateError: the contact has been seen open, it clears at lateClearAt
  uint32_t lateClearAt = 0;
  bool touchKnown = false;                 // touchTrig: trig_count of the last closure in touches
  uint8_t touchTrig = 0;

  void forget() {
    probe = ProbeInfo();
    hasRx = false;
    touchKnown = false;
    contactState = tripPending = holding = tripRecent = holdRun = false;
    lateTimer = false;  // a late-trip error stays; its wait restarts at the next frame showing the contact open
    if (otaState != OTA_DONE && otaState != OTA_FAILED) otaState = OTA_IDLE;
  }

  // Paired probe only; unpaired, the first HELLO of a supported protocol pairs (also a newer
  // one, see Compatibility in LinkProtocol.h).
  bool accept(const link_msg_t &m) {
    if (paired) return m.id == pairedId;
    if (m.type != LINK_T_HELLO || m.u.hello.proto < LINK_PROTO_MIN_VERSION || !validId(m.id)) return false;
    paired = true; pairedId = m.id; ++pairGeneration;
    forget();
    return true;
  }

  // Replies: now = end of the probe frame being answered (probeType).
  void transmit(uint32_t now, bool wake, uint8_t probeType = 0) {
    act.kind = TRANSMIT;
    txPending = true; txWake = wake; txStartUs = now;
    act.replyBy = wake ? now : replyDeadline(now, probeType);
  }

  // ---- Contact --------------------------------------------------------------------------
  // HELLO and HEARTBEAT: closed with CONTACT or a new trig_count, open otherwise. HELLO
  // and the first frame after READY dropped resync the count instead of comparing it.
  void statusContact(uint32_t now, uint8_t flags, uint8_t trigCount, bool resync) {
    const bool counted = probe.trigKnown && !resync && trigCount != probe.trigCount;
    lateUnseen(trigCount);
    probe.trigCount = trigCount; probe.trigKnown = true;
    if ((flags & LINK_F_CONTACT) || counted) closeContact(now, false, 0);
    else openContact(now);
  }
  // timed: edgeUs is a valid estimate of the contact edge (TRIGGERED, or the RELEASED of a missed closure from a protocol 3 probe, with an unsaturated age).
  void closeContact(uint32_t now, bool timed, uint32_t edgeUs) {
    if (contactState) return;
    // Still shown from a held trip pulse, or a delayed trip of an earlier closure (released
    // again, a bounce) is still pending: no new delay. That trip keeps its time, so the
    // first touch is reported at its own edge + budget.
    const bool delayed = tripPending && !reached(now, tripAt);
    const bool shown = contact(now) || delayed;
    contactState = true;
    ++stats.closures;
    lateTimer = false;  // a late-trip error clears only lateHoldUs after the next release
    uint32_t outAt = delayed ? tripAt : now;
    if (timed) {
      const uint32_t due = edgeUs + cfg.latencyBudgetUs;
      if (cfg.fixedLatency && !shown) {
        if (since(due, now) > 0) { tripPending = true; tripAt = due; outAt = due; }
        else ++stats.lateTrips;
      }
      lastLatencyUs = outAt - edgeUs;
    }
    if (cfg.fixedLatency && !shown) { lastTripAt = outAt; tripRecent = true; }
    // Late-trip error: the machine sees this trip (a new edge on its input) later than the
    // limit (lateLimitUs()) after the contact closed, or nobody knows when that was (HELLO,
    // HEARTBEAT, OTA frames, an older probe's 5-byte RELEASED, or age_us saturated: 65.5 ms or
    // more, or a contact the probe found already closed). The position it latched may be
    // wrong: READY drops and stays low (lateRelease()). edgeUs is at most 65.5 ms + air time
    // before now, so the signed difference cannot overflow. A trip still shown from the
    // previous closure (held pulse, pending delayed trip) is no new edge for the machine.
    if (!shown && cfg.lateUs) {
      if (!timed || since(outAt, edgeUs) > int32_t(lateLimitUs())) {
        lateError = true; lateTripUs = timed ? outAt - edgeUs : 0u;
        ++stats.lateErrors;
      }
    }
  }
  // A latched late-trip error waits for a release of its own. A trig_count that changed without
  // a closure seen here (the first frame after the link lapsed, a HELLO: resynced, not counted)
  // means the probe closed and released while we could not hear it: that release time is
  // unknown, so the wait restarts from this frame (lateRelease() re-arms it at its end).
  void lateUnseen(uint8_t trigCount) {
    if (lateError && probe.trigKnown && trigCount != probe.trigCount) lateTimer = false;
  }
  // After every valid frame of the paired probe (now = its end): a latched late-trip error
  // starts its wait at the first frame that shows the contact open (and again after each
  // further closure); poll() clears it lateHoldUs later.
  void lateRelease(uint32_t now) {
    if (lateError && !contactState && !lateTimer) { lateTimer = true; lateClearAt = now + cfg.lateHoldUs; }
  }
  void openContact(uint32_t now) {
    if (!contactState) return;
    contactState = false;
    const uint32_t minEnd = lastTripAt + cfg.minTripUs;
    if (tripRecent && since(minEnd, now) > 0) { holding = true; holdUntil = minEnd; }
  }
  // Service gesture, after every valid frame of the paired probe (now = its end, fresh = the
  // link had lapsed before it). The hold starts at the first frame that leaves the contact
  // closed (TRIGGERED, CONTACT flag, a new trig_count) and ends at any frame that opens it
  // (RELEASED, a status frame without CONTACT), at a link loss (no frame for
  // readyTimeoutUs, also seen by poll()) and when the probe is unpaired. It counts once,
  // judged on frame end times: a frame must show the contact still closed serviceHoldUs
  // after the first one. The raw contact state is used, also in fixed-latency mode.
  void serviceHold(uint32_t now, bool fresh) {
    if (!contactState || fresh) holdRun = false;
    if (!contactState) return;
    holdLastUs = now;
    if (!holdRun) { holdRun = true; holdDone = false; holdSinceUs = now; }
    if (!holdDone && since(now, holdSinceUs) >= int32_t(cfg.serviceHoldUs)) { holdDone = true; ++stats.serviceHolds; }
  }

  // ---- Replies and OTA ------------------------------------------------------------------
  void reply(uint8_t type, uint8_t ackSeq, int8_t rssi, uint32_t now) {
    if (sleepMode) {
      act.len = uint8_t(link_encode_sleep(act.frame, pairedId, seq++, LINK_SLEEP_COMMAND));
      ++stats.sleeps;
    } else if (offerWanted()) {
      offer();
    } else {
      // Reply flags only to a frame whose probe accepts the 3-byte body (LINK_F_RFLAGS;
      // protocol 1 probes never set it). probe.flags are those of the frame answered.
      const uint8_t rflags = service && (probe.flags & LINK_F_RFLAGS) ? uint8_t(LINK_R_SERVICE) : uint8_t(0);
      act.len = uint8_t(link_encode_ack_flags(act.frame, pairedId, seq++, rssi, ackSeq, rflags));
      ++stats.acks;
      lastReplyQuiet = type == LINK_T_HEARTBEAT && !contactState && !(probe.flags & LINK_F_OTA);
    }
    transmit(now, false, type);
  }

  // Offer when armed and the probe runs another version. An unknown version (no HELLO
  // since the station started) is offered too: the probe itself refuses the same version
  // with OTA_RESULT SAME, which then tells us its version.
  bool offerWanted() const {
    return armed && bundle && !contactState && !(probe.flags & (LINK_F_CONTACT | LINK_F_OTA)) &&
           otaState != OTA_VERIFY && (!probe.versionKnown || probe.fwVersion != info.fw_version);
  }
  static uint8_t inactiveSlot(uint8_t flags) { return (flags & LINK_F_SLOT_B) ? PIMG_SLOT_A : PIMG_SLOT_B; }
  // image_size covers header + body as written to the slot; offsets are from the slot base.
  void offer() {
    otaSlot = inactiveSlot(probe.flags);
    otaSize = info.size[otaSlot];
    otaOffset = 0;
    const uint32_t bodyCrc = pimg_rd32(bundle + info.offset[otaSlot] + PIMG_OFF_BODY_CRC);
    act.len = uint8_t(link_encode_ota_offer(act.frame, pairedId, seq++, otaSlot, info.fw_version, otaSize, bodyCrc));
    otaState = OTA_OFFERED;
    ++stats.offers;
  }
  // Requests are served statelessly from the bundle, so a transfer survives a station
  // restart as long as the bundle is armed again.
  void otaRequest(const link_msg_t &m, uint32_t now) {
    const auto &r = m.u.ota_req;
    if (!bundle) sendAbort(LINK_ABORT_NO_IMAGE);
    else if (!armed) sendAbort(LINK_ABORT_CANCELLED);
    else if (r.slot != inactiveSlot(r.flags) || r.fw_version != info.fw_version || r.offset >= info.size[r.slot])
      sendAbort(LINK_ABORT_BAD_REQUEST);
    else {
      const uint32_t left = info.size[r.slot] - r.offset;
      const uint8_t n = uint8_t(left < LINK_OTA_CHUNK ? left : LINK_OTA_CHUNK);
      act.len = uint8_t(link_encode_ota_data(act.frame, pairedId, seq++, r.offset,
                                             bundle + info.offset[r.slot] + r.offset, n));
      otaState = OTA_TRANSFER; otaSlot = r.slot; otaSize = info.size[r.slot]; otaOffset = r.offset + n;
      ++stats.otaData;
    }
    transmit(now, false, LINK_T_OTA_REQ);
  }
  void sendAbort(uint8_t reason) {
    act.len = uint8_t(link_encode_ota_abort(act.frame, pairedId, seq++, reason));
    ++stats.aborts;
  }
  void otaResult(const link_msg_t &m) {
    const auto &r = m.u.ota_result;
    if (r.status == LINK_OTA_OK) {
      // Repeated 3 times; then the probe resets and must come back with the new version.
      // The new image went into the slot the probe was not running (from this frame's
      // SLOT_B, so this also holds after a station restart during the transfer).
      if (bundle && otaState != OTA_VERIFY) {
        otaState = OTA_VERIFY; otaStatus = r.status; otaSlot = inactiveSlot(r.flags); verifyRestarted = false;
      }
    } else if (r.status == LINK_OTA_SAME) {
      probe.versionKnown = true; probe.fwVersion = r.fw_version;
      otaState = OTA_DONE; otaStatus = r.status; armed = false;
    } else if (r.status == LINK_OTA_BUSY) {
      otaStatus = r.status;  // contact closed or busy: offer again at a later window
      if (otaState == OTA_OFFERED || otaState == OTA_TRANSFER) otaState = OTA_IDLE;
    } else if (otaState != OTA_FAILED && otaState != OTA_VERIFY) {
      fail(r.status);
    }
  }
  // OTA_VERIFY. After OTA_RESULT OK the probe resets into the new image (slot otaSlot) as
  // a trial and confirms it on our first reply; a trial image that never hears us is rolled
  // back by the bootloader after three trials, and the old image (the other slot) runs
  // again. Every status frame carries SLOT_B and TRIAL:
  //   new slot, TRIAL     the new image runs, not confirmed yet: wait;
  //   new slot, no TRIAL  the new image runs confirmed: success;
  //   old slot            the old image still runs (its reset waits while the contact is
  //                       closed) or runs again after a rollback. Only the second is a
  //                       failure, so it counts once the probe is known to have restarted:
  //                       a HELLO, or the first frame after READY dropped (a trial lasts up
  //                       to 120 s, a rollback through three of them about 6 minutes).
  // The slot decides, not the version, which only HELLO carries: the first frame heard from
  // a restarted probe may be a TRIGGERED or RELEASED instead of its HELLO.
  void verify(uint8_t flags, bool restarted) {
    if (otaState != OTA_VERIFY) return;
    verifyRestarted = verifyRestarted || restarted;
    if (((flags & LINK_F_SLOT_B) != 0) == (otaSlot == PIMG_SLOT_B)) {
      if (flags & LINK_F_TRIAL) return;
      otaState = OTA_DONE; armed = false; ++stats.updatesOk;
      probe.versionKnown = true; probe.fwVersion = info.fw_version;
    } else if (verifyRestarted) {
      fail(OTA_ST_OLD_VERSION);
    }
  }
  void fail(uint8_t status) {
    otaState = OTA_FAILED; otaStatus = status; armed = false;  // remembered until re-armed
    ++stats.updatesFailed;
  }
};

}  // namespace StationLink
