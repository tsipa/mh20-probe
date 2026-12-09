// Station side of the CC1310 probe link (docs/probe-link.md): pairing, WAKE cycle, READY
// and contact state, reply-window answers, OTA server and operator commands. Portable
// C++17 without Arduino, allocation or a C library; host-tested by
// tests/station_link_wasm.cpp.
//
// Event interface. The platform executes the returned action at once:
//   feed(frame, n, endUs, rssi[, lqi])  a packet ended at endUs (n = 0: discarded or unreadable).
//                                Returns the reply to transmit at once (it must start by
//                                Action::replyBy, else drop it, call txDone() and
//                                replyDropped()), or RECEIVE. lastFeed tells OK / foreign / bad /
//                                discarded (the radio task keeps a few bad frames for the log).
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
// Protocol 4 (remote parameters and directives, docs/probe-link.md): READY is also low while
// the probe does not run the station's parameter target (its compiled defaults, or the
// operator's desired set), while that is unknown after a station restart, during a CONFLICT
// with another station and while a `probe reset` is pending (setupHold()).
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
  uint32_t latencyBudgetUs = 9000;  // the bench choice: covers a first TRIGGERED lost to our ACK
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
  // Protocol 4 features: DIRECTIVE, LINK_R_QUERY and the parameter hold of READY. false =
  // behave like a protocol 3 station (the tests model an older station with it).
  bool directives = true;
  // Protocol 5: how often the station asks a probe that advertises LINK_P_RXQ for its RX quality
  // block (LINK_R_RXQ in an ACK, repeated until a block arrives; at once after a relink); never
  // on its own in fixed-latency mode (see Link::rxqWanted). 0 = never: behave like a protocol 4
  // station.
  uint32_t rxqPeriodUs = 10000000u;
  // Protocol 6: the probe's DC/DC block, the DCDC directive and the DC/DC memory (DcdcSync, DcdcRecord;
  // needs directives). false = behave like a protocol 5 station (the tests model an older station with it).
  bool dcdc = true;
};

constexpr uint32_t LATENCY_MIN_US = 1000, LATENCY_MAX_US = 60000;

// Remote parameters and directives. Every timer is below 2^31 us; poll() clears the flags
// that refer to them when they expire.
constexpr uint8_t SENDS_MAX = 6;                  // transmissions per directive / push episode (30 % loss with margin)
constexpr uint32_t EXPIRE_US = 120000000u;        // a one-shot not delivered by then is dropped, never run hours late
constexpr uint8_t QUERY_MAX = 6;                  // ACKs with LINK_R_QUERY before a silent probe counts as protocol 3
constexpr uint32_t RESTART_WINDOW_US = 600000000u;  // restarts this soon after taking the desired set are strikes
constexpr uint8_t RESTART_STRIKES = 2;
constexpr uint32_t OVERRIDE_WINDOW_US = 600000000u; // set changes by someone else this close together
constexpr uint8_t OVERRIDE_STRIKES = 2;             // ... give CONFLICT (two stations paired to one probe)
// DC/DC on the probe (protocol 6, docs/probe-link.md "Station-commanded DC/DC").
constexpr uint32_t DCDC_PENDING_MAX_US = 600000000u;  // a DCDC slot waits this long for the probe's READY (a manual on)
constexpr uint32_t DCDC_ON_WAIT_US = 5000000u;        // an accepted on must show ON in the block within this
constexpr uint32_t DCDC_LEASE_GRACE_US = 10000000u;   // still ON this long after its lease: the station sends off
constexpr uint32_t DCDC_RETRY_US = 30000000u;         // auto: after a lapse, BUSY or no answer, the next try this later
constexpr uint8_t DCDC_AUTO_TRIES = 3;                // auto: tries per probe session
constexpr uint32_t DCDC_SEQ_LOST_MAX = 30;            // uplink frames lost in a station minute while on: a failure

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
                      ST_LATE = 7, ST_SETUP = 8 };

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
  uint32_t directives = 0;   // DIRECTIVE frames sent
  uint32_t configs = 0;      // ... of them CONFIG or DEFAULTS
  uint32_t checkins = 0;     // status tails with LINK_P_CHECKIN (the probe asked before sniff)
  uint32_t oneWay = 0;       // ... while we were hearing it: our replies had not reached it for a link timeout
  uint32_t queries = 0;      // ACKs with LINK_R_QUERY
  // Link metrics (totals since start; per-minute values in Link::cur / Link::last).
  uint32_t discarded = 0;    // packet ends without a readable packet (part of framesBad)
  uint32_t seqLost = 0;      // frames of the paired probe missing from its sequence numbers (gaps <= SEQ_GAP_MAX)
  uint32_t seqJumps = 0;     // ... larger jumps (not counted as lost)
  uint32_t relinks = 0;      // links after a loss (the first link since start is none)
  uint32_t windowsHeard = 0; // accepted frames with a reply window (ACKWIN) or OTA_REQ
  uint32_t replies = 0;      // replies built
  uint32_t repliesDropped = 0;  // ... not sent: decided too late, replaced in the same drain, or a failed TX
  uint32_t rxqPolls = 0;     // ACKs with LINK_R_RXQ
  uint32_t rxqReports = 0;   // RX quality blocks received
  uint32_t gapMaxUs = 0;     // longest gap between two frames of the paired probe while linked
  // The probe's reports decomposed (sums of the differences between reports, see Link::report()):
  // its reply windows, the windows we heard and answered, its valid replies and the rest.
  uint32_t probeWin = 0, probeHeard = 0, probeSent = 0, probeOk = 0, probeBad = 0, probeSilent = 0;
  uint32_t upLost = 0, notSent = 0, downLost = 0;
};

// ---- Link metrics -----------------------------------------------------------------------------
constexpr uint8_t LQI_NONE = 0xFF;           // CC1101 LQI is 7 bits, lower is better
enum FeedResult : uint8_t { FEED_OK = 0, FEED_FOREIGN = 1, FEED_BAD = 2, FEED_DISCARDED = 3 };
constexpr uint8_t SEQ_GAP_MAX = 64;          // a larger sequence gap is a jump, not a loss
enum LossCause : uint8_t { LOSS_SILENT = 0, LOSS_CHECKIN = 1, LOSS_SLEEP = 2, LOSS_RESTART = 3 };
// Ages of the last report, loss and relink saturate here: poll() keeps their times within the
// 2^31 us reach of a difference.
constexpr uint32_t AGE_MAX_US = 1800000000u;

// One station window (the sketch closes one a minute, Link::closeWindow()): what the station
// heard of the paired probe, and the probe's RX quality reports that arrived in it.
struct LinkWindow {
  uint32_t startUs = 0, durUs = 0;
  uint32_t frames = 0;       // accepted frames of the paired probe
  uint32_t foreign = 0, bad = 0, discarded = 0;
  uint32_t seqLost = 0;      // frames missing from the paired probe's sequence
  int8_t rssiMin = LINK_RSSI_NONE, rssiMax = LINK_RSSI_NONE;
  int32_t rssiSum = 0;
  uint32_t rssiN = 0;
  uint8_t lqiBest = LQI_NONE, lqiWorst = LQI_NONE;  // CC1101 LQI: lower is better
  uint32_t lqiSum = 0, lqiN = 0;
  int8_t badRssiMax = LINK_RSSI_NONE;  // highest RSSI of the bad frames
  uint32_t gapMaxUs = 0;     // longest gap between frames of the paired probe while linked
  uint32_t losses = 0, relinks = 0, polls = 0, reports = 0;
  // The probe's reports (sums of the differences between consecutive reports, see Link::report()).
  uint32_t pWin = 0, pHeard = 0, pSent = 0, pOk = 0, pBad = 0, pSilent = 0, pUpLost = 0, pNotSent = 0, pDownLost = 0;
  int8_t pRssiMin = LINK_RSSI_NONE, pRssiMax = LINK_RSSI_NONE;
  int32_t pRssiSumW = 0;     // average RSSI of the probe's valid replies, weighted by their count
  uint32_t pRssiW = 0;
  int8_t pBadRssi = LINK_RSSI_NONE;
  uint16_t pGapMax = 0;      // LINK_RXQ_GAP_UNIT_US units
  uint32_t pLosses = 0, pCheckins = 0, pLinks = 0;
};
// The radio task's window (Cc1101::StationRadio::closeWindow()), plain so the text code needs no
// template.
struct RadioWindow {
  uint32_t syncs = 0;        // GDO0 rising edges (our own frames included)
  uint32_t txFrames = 0;     // our frames that went out (received syncs = syncs - txFrames)
  uint32_t pkts = 0, skips = 0, rxErrors = 0;  // readPacket(): packets, RX_SKIP, RX_ERROR
  uint32_t badId = 0;        // bad frames whose bytes 2..5 are the paired id: corrupted probe frames
  int8_t freqMin = 127, freqMax = -128, freqLast = 0;  // FREQEST of the first frame of each drain
  bool freqAny = false;
  int8_t noiseMin = 127, noiseMax = -128;  // noise floor samples (dBm)
  int32_t noiseSum = 0;
  uint32_t noiseN = 0;
};
// A bad frame as received (Cc1101::StationRadio keeps a few per window for the log).
struct BadFrame {
  uint32_t atUs = 0;
  int8_t rssi = LINK_RSSI_NONE;
  uint8_t lqi = LQI_NONE;
  uint8_t n = 0;             // bytes in f (f[0] = length byte)
  bool idMatch = false;      // bytes 2..5 are the paired id
  uint8_t f[LINK_FRAME_MAX] = {};
};
// The probe's last RX quality block and our own counts when it arrived.
struct ProbeRx {
  bool known = false;        // a block arrived since the probe last restarted (or since start)
  bool baseline = false;     // the next block can be compared with this one
  link_rxq_t last = {};
  uint32_t atUs = 0;         // end of the frame that carried it
  uint32_t heard = 0, sent = 0;  // Stats::windowsHeard and replies sent, before that frame
};
// The last READY loss (poll()) and the last relink (feed()).
struct LossRecord {
  bool known = false;
  uint32_t atUs = 0, lastRxUs = 0;
  int8_t rssi = LINK_RSSI_NONE;
  uint8_t lqi = LQI_NONE, lastType = 0, flags = 0, seq = 0, cause = LOSS_SILENT;
  uint32_t frames = 0, seqLost = 0, bad = 0;   // the station window up to the loss
  uint32_t pOk = 0, pWin = 0, pBad = 0, pSilent = 0;  // the probe's reports in that window
  uint32_t wakes = 0;        // Stats::wakes at the loss
};
struct RelinkRecord {
  bool known = false;
  uint32_t atUs = 0;
  uint8_t type = 0;          // the first frame after the loss
  bool restarted = false;    // a HELLO without a tail or with LINK_P_BOOT
  uint8_t resetReason = 0;
  int8_t rssi = LINK_RSSI_NONE;
  uint8_t lqi = LQI_NONE;
  uint32_t wakes = 0;        // WAKE frames sent since the loss
};

// The operator's desired parameter set, one fixed-size versioned NVS blob (namespace
// "probe-cfg", key "desired"), written only on operator commands. block is the CONFIG
// argument as sent: layout, gen, LINK_CFG_N u16 LE values, LINK_CFG_DEFAULT = the probe's own
// default. gen only perturbs the ID (link_cfg_id()) so that a multi-field CRC clash with the
// previous desired set or the probe's set cannot fake convergence.
struct DesiredConfig {
  static constexpr uint32_t MAGIC = 0x31474643u;  // "CFG1": layout of this NVS blob
  uint32_t magic = MAGIC;
  // Layout 1, gen 0, every value the probe's default. Spelled out (no constructor), so a Link is
  // constant-initialized: a global one needs no run-time constructor.
  uint8_t block[LINK_CFG_BLOCK_LEN] = {uint8_t(LINK_CFG_LAYOUT), 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                       0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  uint8_t reserved[4] = {};
  uint16_t value(unsigned i) const { return link_get16(block + 2 + 2 * i); }
  void set(unsigned i, uint16_t v) { link_put16(block + 2 + 2 * i, v); }
  bool isDefault() const {
    for (unsigned i = 0; i < LINK_CFG_N; ++i) if (value(i) != LINK_CFG_DEFAULT) return false;
    return true;
  }
  // Magic, layout, reserved bytes and every value in range: anything else (another version,
  // an interrupted write) gives the probe's defaults.
  bool valid() const {
    if (magic != MAGIC || block[0] != LINK_CFG_LAYOUT) return false;
    for (unsigned i = 0; i < sizeof reserved; ++i) if (reserved[i]) return false;
    for (unsigned i = 0; i < LINK_CFG_N; ++i) if (!link_cfg_value_ok(i, value(i))) return false;
    return true;
  }
};
static_assert(sizeof(DesiredConfig) == 28, "stored as an NVS blob: change MAGIC with the layout");
static_assert(LINK_CFG_BLOCK_LEN == 20, "DesiredConfig::block initializer: one 0xFF pair per field");

// Parameter sync (docs/probe-link.md, "Station"). The target is what the probe must run: the
// desired set, or its compiled defaults (nothing set, or after a failure mark), or nothing
// to enforce (unknown, older probe, other layout on its defaults, conflict).
enum ParamTarget : uint8_t { PT_NONE, PT_DESIRED, PT_DEFAULTS };
// Failure marks; all but NO_ANSWER and DEFAULTS_FAILED (retried at the probe's next HELLO)
// stay until the operator changes a value or gives `probe config retry`. RAM only: a station
// restart allows at most one more attempt.
enum ParamMark : uint8_t { PM_NONE, PM_NO_ANSWER, PM_LINK, PM_RESTART, PM_REJECTED, PM_LAYOUT, PM_CONFLICT, PM_DEFAULTS_FAILED };
// What the operator sees (paramState()).
enum ParamState : uint8_t {
  PS_DISABLED, PS_UNKNOWN, PS_OLD_PROTO, PS_OLD_LAYOUT, PS_DEFAULTS, PS_PENDING, PS_SENT, PS_PROBATION, PS_IN_SYNC,
  PS_FAILED_NO_ANSWER, PS_FAILED_LINK, PS_FAILED_RESTART, PS_REJECTED, PS_LAYOUT, PS_CONFLICT, PS_UNKNOWN_SET
};
// One-shot directive slots (RESET, AWAKE, SIM, DCDC), one each; a new command replaces the old one. The
// slot index is the op's offset from LINK_D_RESET (DCDC: op 6).
enum SlotIndex : uint8_t { SLOT_RESET = 0, SLOT_AWAKE = 1, SLOT_SIM = 2, SLOT_DCDC = 3, SLOTS = 4 };
enum SlotState : uint8_t {
  SL_NONE, SL_PENDING, SL_SENT, SL_ACCEPTED, SL_RUNNING,                       // not final
  SL_DONE, SL_ENDED, SL_FAILED, SL_REJECTED, SL_UNSUPPORTED, SL_EXPIRED, SL_CANCELLED  // final
};
enum SetupReason : uint8_t { SU_NONE, SU_READING, SU_SENDING, SU_CONFLICT, SU_RESET, SU_UNKNOWN_SET };
enum EventKind : uint8_t { EV_NONE, EV_PARAM, EV_SLOT, EV_DCDC };
// EV_DCDC events (LastEvent::state).
enum DcdcEvent : uint8_t { DE_NONE, DE_FAILED, DE_BENIGN, DE_AUTO, DE_ADOPTED, DE_RECONCILE_OFF, DE_ENDED, DE_REARM };

struct Slot {
  uint8_t state = SL_NONE, id = 0, tries = 0, result = 0, det = 0;
  uint8_t arg = 0;               // AWAKE: units of LINK_AWAKE_UNIT_S; SIM: scenario / LINK_SIM_*; DCDC: the mode
  uint8_t args[4] = {};          // the DIRECTIVE's argument bytes (RESET none, AWAKE / SIM arg, DCDC mode, lease LE, flags)
  uint8_t nargs = 0;
  bool stamped = false;          // issuedUs set by the next feed() / poll() (apply() has no clock); DCDC: again at
                                 // the first send (its PENDING waits up to DCDC_PENDING_MAX_US for the probe)
  uint32_t issuedUs = 0, untilUs = 0;  // untilUs: the estimated end of a RUNNING AWAKE
};
struct ParamSync {
  uint8_t mark = PM_NONE, markField = 0;
  uint8_t sends = 0;             // pushes towards the current target in this episode
  uint8_t target = PT_NONE;      // the target the episode belongs to (a change starts a new one)
  uint16_t lastSentId = 0;       // ID of the last CONFIG sent since this station started
  uint16_t watchId = 0;          // a set of ours seen on probation: its LINK_LOST revert is a failure
  bool matched = false;          // the probe was seen running the target
  bool suspect = false; uint32_t suspectUntil = 0; uint8_t restartStrikes = 0;
  bool overrideTimer = false; uint32_t overrideUntil = 0; uint8_t overrideStrikes = 0;
  uint8_t shown = 0xFF;          // paramState() at the last event check
};
struct Inflight {  // at most one directive on the air
  bool on = false;
  uint8_t id = 0, op = 0;
  uint16_t cfgId = 0;   // CONFIG: the ID the probe must report
};
struct LastEvent { uint8_t kind = EV_NONE, op = 0, id = 0, state = 0, result = 0, det = 0; uint16_t value = 0; };

// ---- DC/DC on the probe (protocol 6) ------------------------------------------------------------
// The station's memory of the paired probe's DC/DC, one fixed-size versioned NVS blob (namespace
// "probe-dcdc", key "last"): the last attempt, its outcome, the sticky failure mark and the operator's
// auto flag. A failure mark stops every push until `probe dcdc rearm`.
enum DcdcOutcome : uint8_t { DO_NONE, DO_OPEN, DO_OK, DO_INTERRUPTED, DO_NOT_RUN, DO_FAILED, DO_COUNT };
// Failure kinds (DcdcRecord::reason >> 4 while the mark is set): F1 the probe restarted during an attempt,
// F2 the link was lost, F3 the probe closed it with a failure reason, F4 the probe reports DC/DC failure
// evidence, F5 too many uplink losses while on.
enum DcdcFail : uint8_t { DF_NONE, DF_REBOOT, DF_LINK, DF_REVERT, DF_PROBE, DF_QUALITY };
constexpr uint8_t DRF_FAILED = 1, DRF_AUTO = 2, DRF_KEEP = 4;
struct DcdcRecord {
  static constexpr uint32_t MAGIC = 0x31444344u;  // "DCD1": layout of this NVS blob
  uint32_t magic = MAGIC;
  uint32_t probeId = 0;         // the paired probe this record belongs to
  uint8_t id = 0;               // dir_id of the last attempt (0 = none)
  uint8_t mode = 0;             // 1 = on
  uint16_t lease = 0;           // s, 0 = until a revert
  uint8_t outcome = DO_NONE;    // DcdcOutcome
  uint8_t reason = 0;           // DO_OK: the close reason; the mark set: kind (DF_*) << 4 | the probe's reason
  uint8_t flags = 0;            // DRF_FAILED, DRF_AUTO, DRF_KEEP (the last attempt's keep_in_sniff)
  uint8_t reserved = 0;
  uint16_t startBoot = 0;       // station boot number at the start
  uint16_t onS = 0;             // seconds on, as last reported (saturating)
  uint32_t startS = 0;          // station uptime s at the start
  bool valid() const {
    return magic == MAGIC && reserved == 0 && outcome < DO_COUNT && mode <= 1 && lease <= LINK_DCDC_LEASE_MAX_S && flags <= 7;
  }
};
static_assert(sizeof(DcdcRecord) == 24, "DcdcRecord is stored as an NVS blob: change MAGIC with the layout");
enum DcdcPhase : uint8_t { DP_NONE, DP_STARTING, DP_ON };
// The station's view of the probe's DC/DC (RAM; rec is the NVS part).
struct DcdcSync {
  uint8_t phase = DP_NONE;       // our attempt: accepted (STARTING, until the block shows ON) or on
  uint8_t id = 0;                // its dir_id
  uint16_t lease = 0;            // s, 0 = none
  bool keep = false;
  bool slept = false;            // a SLEEP of ours went out during the attempt (its SNIFF close is benign)
  bool offWanted = false;        // "no" was said (the operator's off, F5, the lease watchdog, reconcile): an off goes
                                 // out again until a block shows the probe off (dcdcInsist())
  bool leaseOff = false;         // the lease watchdog has sent its off
  bool wasOnInWindow = false;    // phase was ON at some point in the running station window (F5)
  uint32_t onSinceUs = 0;        // the attempt's switch-on, from the block's on_s
  uint32_t acceptedUs = 0;       // ACCEPTED: it must show ON within DCDC_ON_WAIT_US
  uint16_t onS = 0;              // on_s of our attempt, as last reported
  bool autoSlot = false;         // the DCDC slot was created by auto
  bool sessionPushed = false;    // auto: an attempt of this probe session reached ON
  uint8_t autoTries = 0;         // auto: slots of this session that ended without ON
  bool retryTimer = false;       // auto: no new try before retryAtUs
  uint32_t retryAtUs = 0;
  bool restartCheck = false;     // the station restarted with an attempt open: judged at the first block
  bool recInvalid = false;       // setDcdcRecord() got an invalid blob (the sketch prints its message)
  uint16_t evidenceKey = 0;      // the refusal already judged in this probe boot (F4, dcdcEvidence(); 0 = none)
  uint8_t failKind = DF_NONE, failReason = 0, failSrc = 0, failId = 0;  // the mark, for the texts
  uint16_t failOnS = 0;
  uint16_t boot = 0;             // station boot number (setDcdcBoot)
  DcdcRecord rec;
  uint32_t recGeneration = 0;    // changes of rec (the sketch writes it to NVS)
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
  uint8_t lqi = LQI_NONE;             // ... its CC1101 LQI (7 bits, lower is better)
  int8_t probeRssi = LINK_RSSI_NONE;  // last station frame, as reported by the probe
  // Protocol 4: the last status tail (tailKnown), or the probe is known to have none
  // (oldKnown: a HELLO without it, a frame without RFLAGS, or QUERY_MAX unanswered queries).
  bool tailKnown = false, oldKnown = false;
  link_tail_t tail = {};
  uint8_t queries = 0;                // ACKs with LINK_R_QUERY since the last HELLO
  // Protocol 6: the last DC/DC block (a probe whose tail carries LINK_P_DCDC), and when it came.
  bool dcdcKnown = false;
  link_dcdc_t dcdc = {};
  uint32_t dcdcAtUs = 0;
};

enum Command : uint8_t {
  CMD_NONE,  // not a probe command
  CMD_HELP, CMD_STATUS, CMD_SLEEP, CMD_WAKE, CMD_HOLD, CMD_PAIR, CMD_UPDATE, CMD_UPDATE_OFF,
  CMD_LATENCY, CMD_LATENCY_OFF, CMD_INVALID,
  CMD_STATS_SAVE,   // the sketch writes the touch statistics to NVS now
  CMD_STATS_RESET,  // clears the touch statistics (the sketch writes them at once)
  CMD_CONFIG_SHOW,     // `probe config`: the parameter table
  CMD_CONFIG_SET,      // arg = field << 16 | value (validated by parse())
  CMD_CONFIG_DEFAULT,  // arg = field, 0xFF = all
  CMD_CONFIG_RETRY,    // clears the failure marks: push again
  CMD_CONFIG_ERROR,    // a `probe config` line with an error (ParsedCommand::error)
  CMD_RESET,           // RESET directive
  CMD_AWAKE,           // arg = units of LINK_AWAKE_UNIT_S (0 = end now)
  CMD_SIM,             // arg = scenario 0..253, LINK_SIM_RESUME or LINK_SIM_STOP
  CMD_RXQ,             // `probe rxq`: ask for the probe's RX quality block once (also in fixed-latency mode)
  CMD_DCDC_SHOW,       // `probe dcdc`
  CMD_DCDC_ON,         // arg = lease s (0 = until a revert, at most LINK_DCDC_LEASE_MAX_S)
  CMD_DCDC_OFF,        // also sets auto off
  CMD_DCDC_REARM,      // clears the failure mark
  CMD_DCDC_AUTO        // arg = 1 on, 0 off
};
enum Result : uint8_t { RES_OK, RES_INFO, RES_NO_BUNDLE, RES_INVALID, RES_UNCHANGED, RES_BLOCKED };
// Errors of `probe config set|default` (ParsedCommand::error).
enum ConfigError : uint8_t { CE_NONE, CE_UNKNOWN_NAME, CE_NOT_A_NUMBER, CE_OUT_OF_RANGE, CE_MISSING_VALUE };

inline bool sameText(const char *a, const char *b) {
  while (*a && *a == *b) { ++a; ++b; }
  return *a == *b;
}
// s starts with word w: the rest of s, else nullptr.
inline const char *afterWord(const char *s, const char *w) {
  while (*w && *s == *w) { ++s; ++w; }
  return *w ? nullptr : s;
}
inline unsigned textLen(const char *s) {
  unsigned n = 0;
  while (s[n]) ++n;
  return n;
}
// Field index of the parameter named by the word at s (up to a space or the end), or 0xFF.
inline uint8_t fieldByName(const char *s) {
  for (unsigned i = 0; i < LINK_CFG_N; ++i) {
    const char *r = afterWord(s, link_cfg_name(i));
    if (r && (*r == ' ' || !*r)) return uint8_t(i);
  }
  return 0xFF;
}
// Decimal number of at most maxDigits digits filling the rest of s: 0 ok, 1 not a number,
// 2 too many digits.
inline int parseDecimal(const char *s, unsigned maxDigits, uint32_t &v) {
  v = 0;
  unsigned n = 0;
  for (; *s; ++s, ++n) {
    if (*s < '0' || *s > '9') return 1;
    if (n < maxDigits) v = v * 10u + uint32_t(*s - '0');
  }
  return !n ? 1 : n > maxDigits ? 2 : 0;
}

struct ParsedCommand {
  Command cmd = CMD_NONE;
  uint32_t arg = 0;
  uint8_t field = 0xFF;          // CMD_CONFIG_*: the parameter (0xFF: none / all)
  uint8_t error = CE_NONE;       // CMD_CONFIG_ERROR
  uint32_t value = 0;            // the value given (CE_OUT_OF_RANGE; 0xFFFFFFFF: more than 7 digits)
  const char *token = nullptr;   // the name or value text the error is about (points into the line)
};

// The rest of a `probe config set ` line: name and value, validated against the table.
inline void parseConfigSet(ParsedCommand &r, const char *s) {
  r.cmd = CMD_CONFIG_ERROR;
  r.token = s;
  r.field = fieldByName(s);
  if (r.field == 0xFF) { r.error = CE_UNKNOWN_NAME; return; }
  s += textLen(link_cfg_name(r.field));
  if (!*s || !s[1]) { r.error = CE_MISSING_VALUE; return; }
  r.token = ++s;  // after the space fieldByName() found
  uint32_t v = 0;
  const int bad = parseDecimal(s, 7, v);
  r.value = bad == 2 ? 0xFFFFFFFFu : v;
  if (bad == 1) r.error = CE_NOT_A_NUMBER;
  else if (bad == 2 || v >= LINK_CFG_DEFAULT || !link_cfg_value_ok(r.field, uint16_t(v))) r.error = CE_OUT_OF_RANGE;
  else { r.cmd = CMD_CONFIG_SET; r.arg = uint32_t(r.field) << 16 | v; }
}

// UART command line ("probe ..."): the command and its argument (CMD_LATENCY: the budget).
inline ParsedCommand parse(const char *line) {
  ParsedCommand r;
  for (const char *p = "probe"; *p; ++p, ++line) if (*line != *p) return r;
  if (!*line) { r.cmd = CMD_HELP; return r; }
  if (*line++ != ' ') return r;
  static const struct { const char *text; Command cmd; } words[] = {
    {"help", CMD_HELP}, {"status", CMD_STATUS}, {"sleep", CMD_SLEEP}, {"wake", CMD_WAKE}, {"hold", CMD_HOLD},
    {"pair", CMD_PAIR}, {"update", CMD_UPDATE}, {"update off", CMD_UPDATE_OFF}, {"latency off", CMD_LATENCY_OFF},
    {"stats save", CMD_STATS_SAVE}, {"stats reset", CMD_STATS_RESET}, {"reset", CMD_RESET},
    {"config", CMD_CONFIG_SHOW}, {"config retry", CMD_CONFIG_RETRY}, {"rxq", CMD_RXQ}, {"dcdc", CMD_DCDC_SHOW},
    {"dcdc on", CMD_DCDC_ON}, {"dcdc off", CMD_DCDC_OFF}, {"dcdc rearm", CMD_DCDC_REARM}};
  for (const auto &w : words) if (sameText(line, w.text)) { r.cmd = w.cmd; return r; }
  r.cmd = CMD_INVALID;
  const char *a;
  if (sameText(line, "config default")) { r.cmd = CMD_CONFIG_DEFAULT; r.arg = 0xFF; return r; }
  if ((a = afterWord(line, "config default ")) != nullptr) {
    r.token = a;
    const uint8_t f = fieldByName(a);
    if (f == 0xFF || a[textLen(link_cfg_name(f))]) { r.cmd = CMD_CONFIG_ERROR; r.error = CE_UNKNOWN_NAME; }
    else { r.cmd = CMD_CONFIG_DEFAULT; r.arg = f; r.field = f; }
    return r;
  }
  if (sameText(line, "config set")) { r.cmd = CMD_CONFIG_ERROR; r.error = CE_MISSING_VALUE; return r; }
  if ((a = afterWord(line, "config set ")) != nullptr) { parseConfigSet(r, a); return r; }
  uint32_t v = 0;
  if ((a = afterWord(line, "awake ")) != nullptr) {
    if (sameText(a, "off")) { r.cmd = CMD_AWAKE; r.arg = 0; }
    else if (!parseDecimal(a, 4, v) && v >= 1 && v <= LINK_AWAKE_UNIT_S * LINK_AWAKE_MAX_UNITS) {
      r.cmd = CMD_AWAKE; r.arg = (v + LINK_AWAKE_UNIT_S - 1) / LINK_AWAKE_UNIT_S;  // rounded up
    }
  } else if ((a = afterWord(line, "sim ")) != nullptr) {
    if (sameText(a, "on")) { r.cmd = CMD_SIM; r.arg = LINK_SIM_RESUME; }
    else if (sameText(a, "off")) { r.cmd = CMD_SIM; r.arg = LINK_SIM_STOP; }
    else if (!parseDecimal(a, 3, v) && v < LINK_SIM_RESUME) { r.cmd = CMD_SIM; r.arg = v; }
  } else if ((a = afterWord(line, "latency ")) != nullptr) {
    if (!parseDecimal(a, 6, v) && v >= LATENCY_MIN_US && v <= LATENCY_MAX_US) { r.cmd = CMD_LATENCY; r.arg = v; }
  } else if ((a = afterWord(line, "dcdc on ")) != nullptr) {
    if (!parseDecimal(a, 4, v) && v <= LINK_DCDC_LEASE_MAX_S) { r.cmd = CMD_DCDC_ON; r.arg = v; }
  } else if (sameText(line, "dcdc auto on")) {
    r.cmd = CMD_DCDC_AUTO; r.arg = 1;
  } else if (sameText(line, "dcdc auto off")) {
    r.cmd = CMD_DCDC_AUTO; r.arg = 0;
  }
  return r;
}
inline Command parseCommand(const char *line, uint32_t &arg) {
  const ParsedCommand p = parse(line);
  arg = p.arg;
  return p.cmd;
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
  bool sleepMode = false;       // `probe sleep`: answer SLEEP, stop waking (both paused by awakeOverride())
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
  // Remote parameters and directives (protocol 4). The desired set belongs to the station (one
  // station = one machine = one probe): unpairing keeps it, begin() clears it and the sketch
  // restores it from NVS (setDesired()).
  DesiredConfig desired;
  uint16_t desiredId = 0;        // link_cfg_id(desired.block); 0 while every value is the default
  uint32_t cfgGeneration = 0;    // operator changes of desired (the sketch saves them to NVS)
  uint32_t eventGeneration = 0;  // directive or parameter state changes (the sketch prints lastEvent)
  LastEvent lastEvent;
  ParamSync ps;
  Slot slot[SLOTS];
  Inflight inflight;
  uint8_t nextId = 1;            // next dir_id; seeded from the probe's report, never 0 or its last id
  bool idSeeded = false;
  // Link metrics (docs/probe-link.md, "Link metrics"): per-frame counts in feed() (O(1), no I/O),
  // the probe's RX quality reports (protocol 5), the last loss and relink. The sketch closes a
  // window a minute (closeWindow()) and prints the text of LinkStatsText.h.
  LinkWindow cur, last;          // the window running / the last one closed
  uint32_t windowStartUs = 0;
  uint8_t lastFeed = FEED_OK;    // verdict of the last feed() (FeedResult)
  ProbeRx prx;
  LossRecord lastLoss;
  RelinkRecord lastRelink;
  bool rxqWant = false;          // ask in every ACK until a block arrives (set at a relink)
  bool rxqAsk = false;           // ... asked for by the operator (`probe rxq`), also in fixed-latency mode
  // DC/DC on the probe (protocol 6): our attempts, the failure rules, auto, the NVS record. The record belongs
  // to the paired probe (rec.probeId): unpairing keeps it, another probe's first frame starts a fresh one.
  DcdcSync dcdc;
  uint64_t upUs = 0;             // station uptime (the clock of feed() / poll(), forward only)

  void begin(const Config &c = Config()) {
    *this = Link();
    cfg = c;
  }
  // Boot counter of the station (NVS "probe-dcdc"/"boots", incremented once per boot by the sketch).
  void setDcdcBoot(uint32_t n) { dcdc.boot = uint16_t(n); }
  // The DC/DC record restored from NVS at boot (does not change recGeneration). Invalid data (another blob
  // version, an interrupted write, a value out of range) gives a fresh record: auto off, no failure mark
  // (returns false, dcdc.recInvalid). An attempt the record shows open was cut by the station's restart
  // (normally a machine power-off): INTERRUPTED, then judged by the probe's block at the relink.
  bool setDcdcRecord(const DcdcRecord &r) {
    const bool ok = r.valid();
    dcdc.rec = ok ? r : DcdcRecord();
    dcdc.recInvalid = !ok;
    dcdc.restartCheck = ok && r.outcome == DO_OPEN;
    if (dcdc.restartCheck) dcdc.rec.outcome = DO_INTERRUPTED;
    return ok;
  }
  bool dcdcFailed() const { return (dcdc.rec.flags & DRF_FAILED) != 0; }
  bool dcdcAuto() const { return (dcdc.rec.flags & DRF_AUTO) != 0; }
  // The probe has the remote controller (its tail carries LINK_P_DCDC); known to lack it.
  bool dcdcSupported() const { return probe.tailKnown && (probe.tail.pflags & LINK_P_DCDC); }
  bool dcdcLacking() const { return probe.oldKnown || (probe.tailKnown && !(probe.tail.pflags & LINK_P_DCDC)); }
  // The DCDC slot holds an on (else an off, or nothing).
  bool dcdcSlotOn() const { const Slot &s = slot[SLOT_DCDC]; return s.nargs && s.args[0] == LINK_DCDC_MODE_ACTIVE; }
  // A pending DCDC on goes out only to a probe whose block says READY (else the window serves the rest).
  bool dcdcSendable() const {
    return probe.dcdcKnown && probe.dcdc.state == LINK_DCS_READY && dcdcSupported() && ps.mark != PM_CONFLICT && !sleepMode &&
           !dcdcFailed();
  }
  // Desired set restored from NVS at boot (does not change cfgGeneration): invalid data (another
  // blob version, an interrupted write, a value out of range) gives the probe's defaults.
  void setDesired(const DesiredConfig &d) {
    desired = d.valid() ? d : DesiredConfig();
    desiredId = desired.isDefault() ? 0 : link_cfg_id(desired.block);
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
  bool ready(uint32_t now) const {
    return linked(now) && !hold && !sleepMode && !updating() && !lateError && !setupHold();
  }
  State state(uint32_t now) const {
    const bool isLinked = linked(now);
    if (hold && isLinked) return ST_HOLD;
    if (ready(now)) return contact(now) ? ST_TOUCH : ST_READY;
    if (sleepMode) return ST_SLEEP;
    if (isLinked && lateError) return ST_LATE;
    if (isLinked && updating()) return ST_UPDATE;
    if (isLinked && setupHold()) return ST_SETUP;
    if (suspended) return ST_PAUSED;
    return ST_NO_LINK;
  }

  // ---- Remote parameters (docs/probe-link.md, "Station") ------------------------------------
  uint8_t probeSource() const { return probe.tail.cfg_state & 3u; }
  uint8_t probeRevert() const { return (probe.tail.cfg_state >> 2) & 7u; }
  bool failMark() const {
    return ps.mark == PM_NO_ANSWER || ps.mark == PM_LINK || ps.mark == PM_RESTART || ps.mark == PM_REJECTED ||
           ps.mark == PM_LAYOUT;
  }
  // What the probe must run. A set the station cannot read (another layout) is replaced by the
  // layout-independent DEFAULTS; a failure mark falls back to the defaults as well.
  uint8_t target() const {
    if (!cfg.directives || probe.oldKnown || !probe.tailKnown) return PT_NONE;
    if (probe.tail.layout != LINK_CFG_LAYOUT) return probeSource() == LINK_SRC_DEFAULTS ? PT_NONE : PT_DEFAULTS;
    if (ps.mark == PM_CONFLICT) return PT_NONE;
    if (desiredId && !failMark()) return PT_DESIRED;
    return PT_DEFAULTS;
  }
  bool paramMatch() const {
    switch (target()) {
      case PT_DESIRED: return probeSource() != LINK_SRC_DEFAULTS && probe.tail.cfg_id == desiredId;
      case PT_DEFAULTS: return probeSource() == LINK_SRC_DEFAULTS;
      default: return true;
    }
  }
  // A protocol 4 probe whose parameters we do not know yet (a station restart without its
  // HELLO): asked with LINK_R_QUERY.
  bool paramsUnknown() const {
    return cfg.directives && !probe.tailKnown && !probe.oldKnown && (probe.flags & LINK_F_RFLAGS);
  }
  bool resetPending() const {
    const uint8_t s = slot[SLOT_RESET].state;
    return s == SL_PENDING || s == SL_SENT || s == SL_ACCEPTED;
  }
  // `probe awake <s>` given under `probe sleep`: the station wakes the probe and answers ACK
  // instead of SLEEP while that AWAKE is on its way or runs; once it is over (or cancelled,
  // expired, refused) the operator's sleep mode applies again and SLEEP goes out in the next
  // window. `probe awake off` never wakes a sleeping probe.
  bool awakeOverride() const {
    const Slot &s = slot[SLOT_AWAKE];
    return s.arg && (s.state == SL_PENDING || s.state == SL_SENT || s.state == SL_RUNNING);
  }
  // READY is held while the probe does not run the target (also while it is unknown and while
  // a push is on its way: the 6.24 ms CONFIG reply is a latency hazard), in CONFLICT, and while a
  // RESET is pending (the reboot drops the link and re-arms the input). Compiled defaults are
  // the known-good state every reset and sniff returns to: READY stays high on them, also
  // after a failure mark.
  bool setupHold() const {
    return paramsUnknown() || (target() != PT_NONE && !paramMatch()) || ps.mark == PM_CONFLICT || resetPending();
  }
  uint8_t setupReason() const {
    if (!setupHold()) return SU_NONE;
    if (resetPending()) return SU_RESET;
    if (ps.mark == PM_CONFLICT) return SU_CONFLICT;
    if (paramsUnknown()) return SU_READING;
    if (ps.sends >= SENDS_MAX || ps.mark == PM_DEFAULTS_FAILED) return SU_UNKNOWN_SET;
    return SU_SENDING;
  }
  uint8_t paramState() const {
    if (!cfg.directives) return PS_DISABLED;
    if (probe.oldKnown) return PS_OLD_PROTO;
    if (!probe.tailKnown) return PS_UNKNOWN;
    const uint8_t t = target();
    if (t == PT_NONE) return ps.mark == PM_CONFLICT ? PS_CONFLICT : PS_OLD_LAYOUT;
    const bool m = paramMatch();
    if (!m && (ps.sends >= SENDS_MAX || ps.mark == PM_DEFAULTS_FAILED)) return PS_UNKNOWN_SET;
    switch (ps.mark) {
      case PM_NO_ANSWER: return PS_FAILED_NO_ANSWER;
      case PM_LINK: return PS_FAILED_LINK;
      case PM_RESTART: return PS_FAILED_RESTART;
      case PM_REJECTED: return PS_REJECTED;
      case PM_LAYOUT: return PS_LAYOUT;
      default: break;
    }
    if (!m) return ps.sends ? PS_SENT : PS_PENDING;
    if (t == PT_DEFAULTS) return PS_DEFAULTS;
    return probeSource() == LINK_SRC_PROBATION ? PS_PROBATION : PS_IN_SYNC;
  }
  // Seconds left of a RUNNING AWAKE (an estimate: the probe's clock decides).
  uint32_t awakeLeftUs(uint32_t now) const {
    const Slot &s = slot[SLOT_AWAKE];
    if (s.state != SL_RUNNING) return 0;
    const int32_t d = since(s.untilUs, now);
    return d > 0 ? uint32_t(d) : 0u;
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
  // lqi: the CC1101 LQI of the packet (LQI_NONE where unknown). Sets lastFeed.
  const Action &feed(const uint8_t *f, size_t n, uint32_t endUs, int8_t rssi, uint8_t lqi = LQI_NONE) {
    act.kind = RECEIVE; act.len = 0;
    rxHold = false;
    tick(endUs);
    link_msg_t m;
    if (!f || !n) { ++stats.framesBad; ++stats.discarded; ++cur.discarded; lastFeed = FEED_DISCARDED; return act; }
    if (!link_decode(f, n, &m)) {
      ++stats.framesBad; ++cur.bad; lastFeed = FEED_BAD;
      if (rssi > cur.badRssiMax) cur.badRssiMax = rssi;
      return act;
    }
    lastFeed = FEED_FOREIGN;
    if (!link_from_probe(m.type)) { otherStation(m, endUs); ++stats.foreign; ++cur.foreign; return act; }
    if (!accept(m)) { ++stats.foreign; ++cur.foreign; return act; }
    lastFeed = FEED_OK;
    ++stats.framesOk;
    if (cfg.dcdc && dcdc.rec.probeId != pairedId) {  // another probe: its own record (auto off, no mark)
      dcdc.rec = DcdcRecord();
      dcdc.rec.probeId = pairedId;
      dcdc.restartCheck = false;
      ++dcdc.recGeneration;
    }
    // After READY dropped (no frame for readyTimeoutUs) trig_count is not compared with
    // the old value: the probe may have restarted from 0 with its HELLO lost in a WAKE
    // collision, and a closure missed while unlinked is stale anyway (READY was low).
    const bool fresh = !linked(endUs);
    // A HELLO without the status tail (protocol 1-3) or with BOOT: the probe restarted.
    const bool rebooted = m.type == LINK_T_HELLO && (!m.has_tail || (m.tail.pflags & LINK_P_BOOT));
    frameMetrics(m, fresh, rebooted, endUs, rssi, lqi);
    otaAtFrame = otaState;  // before this frame's OTA bookkeeping (restart strikes ignore the update's reboot)
    hasRx = wasLinked = true;
    lastRxUs = endUs;
    wakingNow = false;  // any valid frame from the paired probe stops the WAKE cycle
    lastReplyQuiet = false;
    const uint8_t flags = f[1 + LINK_HEADER_LEN];  // every probe body starts with flags
    probe.flags = flags; probe.rssi = rssi; probe.lqi = lqi; probe.lastType = m.type;
    switch (m.type) {
      case LINK_T_HELLO: {
        const auto &h = m.u.hello;
        probe.versionKnown = true; probe.fwVersion = h.fw_version; probe.batteryMv = h.battery_mv;
        probe.probeRssi = h.rssi; probe.proto = h.proto; probe.resetReason = h.reset_reason;
        // A HELLO means "restarted" (resync the count, the OTA verdict, the touch counting) only
        // without a status tail (protocol 1-3 send it at boot and wake only), with BOOT, or after
        // the link lapsed (a wake). A protocol 4 probe also sends one in every slot while it is
        // unlinked under a stay-awake (our replies stopped reaching it): that probe did not
        // restart, so its trig_count is compared like a HEARTBEAT's and a closure missed in full
        // still trips (with the late-trip error).
        const bool restarted = fresh || !m.has_tail || (m.tail.pflags & LINK_P_BOOT);
        if (otaState == OTA_VERIFY && restarted && h.fw_version != info.fw_version) fail(OTA_ST_OLD_VERSION);
        // Back with the bundle version: the transfer completed and all three OTA_RESULT OK
        // were lost. Judge it as after OK (otaSlot is the slot of the last request).
        else if (otaState == OTA_TRANSFER && h.fw_version == info.fw_version) { otaState = OTA_VERIFY; otaStatus = LINK_OTA_OK; verifyRestarted = true; }
        else if (otaState == OTA_TRANSFER) fail(OTA_ST_RESTARTED);
        else if (otaState == OTA_OFFERED) otaState = OTA_IDLE;
        verify(flags, restarted);
        statusContact(endUs, flags, h.trig_count, restarted);
        if (restarted) touchKnown = false;  // a restarted probe counts from 0 again: its next RELEASED is new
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
        ++stats.windowsHeard;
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
    const bool boot = params(m, flags, endUs, fresh);
    if (rebooted) prx = ProbeRx();  // its counters start again: the next block is a new baseline
    if (m.has_rxq && (flags & LINK_F_RFLAGS)) report(m.rxq, endUs);
    if (flags & LINK_F_ACKWIN) {
      ++stats.windowsHeard;  // after the report (the probe counts only windows that ended before this frame)
      dcdcBeforeReply(endUs);
      reply(m.type, m.seq, rssi, endUs, boot);
    }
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
    tick(now);
    // Expire timestamp-based state first, so nothing compares against a stale time.
    if (tripPending && reached(now, tripAt)) tripPending = false;
    if (holding && reached(now, holdUntil)) holding = false;
    if (tripRecent && reached(now, lastTripAt + cfg.minTripUs)) tripRecent = false;
    if (lateTimer && reached(now, lateClearAt)) lateError = lateTimer = false;
    if (rxHold && reached(now, rxHoldUntil)) rxHold = false;
    directiveTimers(now);
    metricTimers(now);
    const bool isLinked = linked(now);
    if (wasLinked && !isLinked) { ++stats.losses; holdRun = false; noteLoss(now); dcdcLoss(); }
    wasLinked = isLinked;
    if (hasRx && reached(now, lastRxUs + cfg.rewakeUs)) hasRx = false;
    if (txPending) {
      if (!reached(now, txStartUs + cfg.txTimeoutUs)) return act;
      txPending = txWake = false;
      ++stats.txTimeouts;
      nextWakeAt = now;
    }
    if (hasRx || suspended || (sleepMode && !awakeOverride())) { wakingNow = false; return act; }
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
    for (uint8_t i = 0; i < SLOTS; ++i) {
      const Slot &s = slot[i];
      if (!s.stamped) continue;
      if (expires(i)) at(s.issuedUs + expiryUs(i));
      else if (s.state == SL_RUNNING && i == SLOT_AWAKE) at(s.untilUs);
    }
    if (dcdc.phase == DP_STARTING) at(dcdc.acceptedUs + DCDC_ON_WAIT_US);
    if (dcdc.phase == DP_ON && dcdc.lease && !dcdc.leaseOff) at(dcdcLeaseEnd());
    if (dcdc.retryTimer) at(dcdc.retryAtUs);
    return best;
  }

  // ---- Operator commands ----------------------------------------------------------------
  Result apply(Command c, uint32_t arg) {
    switch (c) {
      case CMD_SLEEP: {  // the later command wins over a stay-awake: SLEEP goes out in the next window
        sleepMode = true; hold = false;
        const uint8_t a = slot[SLOT_AWAKE].state;
        if (a == SL_PENDING || a == SL_SENT) setSlot(SLOT_AWAKE, SL_CANCELLED);
        else if (a == SL_RUNNING) setSlot(SLOT_AWAKE, SL_ENDED);  // the SLEEP ends it on the probe
        return RES_OK;
      }
      case CMD_WAKE: sleepMode = false; hold = false; return RES_OK;
      case CMD_HOLD: hold = true; sleepMode = false; return RES_OK;
      case CMD_PAIR: unpair(); return RES_OK;
      case CMD_UPDATE: return arm();
      case CMD_UPDATE_OFF: disarm(); return RES_OK;
      case CMD_LATENCY: setLatency(true, arg); return RES_OK;
      case CMD_LATENCY_OFF: setLatency(false, 0); return RES_OK;
      case CMD_STATS_SAVE: return RES_OK;  // the sketch's NVS write
      case CMD_STATS_RESET: touches = TouchStats(); ++touchGeneration; return RES_OK;
      case CMD_HELP: case CMD_STATUS: case CMD_CONFIG_SHOW: return RES_INFO;
      case CMD_CONFIG_SET: return setValue(arg >> 16, uint16_t(arg));
      case CMD_CONFIG_DEFAULT: {
        if (arg != 0xFF) return setValue(arg, uint16_t(LINK_CFG_DEFAULT));
        if (desired.isDefault()) return RES_UNCHANGED;
        DesiredConfig d;
        commitDesired(d);
        return RES_OK;
      }
      case CMD_CONFIG_RETRY:
        if (ps.mark == PM_NONE && ps.sends < SENDS_MAX) return RES_INFO;  // nothing to retry
        clearMarks();
        return RES_OK;
      case CMD_RESET: return command(SLOT_RESET, 0);
      case CMD_AWAKE: return command(SLOT_AWAKE, arg);  // sleep mode stays: see awakeOverride()
      case CMD_SIM: return command(SLOT_SIM, arg);
      case CMD_RXQ:  // RES_INFO: the probe has not shown LINK_P_RXQ (yet); asked once it does
        rxqAsk = true;
        return probe.tailKnown && (probe.tail.pflags & LINK_P_RXQ) ? RES_OK : RES_INFO;
      case CMD_DCDC_SHOW: return RES_INFO;
      case CMD_DCDC_ON:  // one attempt, sent once the probe reports READY; auto unchanged
        dcdcBind();
        if (!cfg.directives || !cfg.dcdc || dcdcLacking()) return RES_INVALID;
        if (dcdcFailed()) return RES_BLOCKED;
        dcdc.offWanted = false;  // the operator's later command wins over an earlier "no"
        dcdcCommand(LINK_DCDC_MODE_ACTIVE, uint16_t(arg > LINK_DCDC_LEASE_MAX_S ? LINK_DCDC_LEASE_MAX_S : arg), false, false);
        return RES_OK;
      case CMD_DCDC_OFF: {  // "no": auto off, and an off to the probe if it may be on (again until it shows off)
        dcdcBind();
        if (dcdcAuto()) { dcdc.rec.flags = uint8_t(dcdc.rec.flags & ~DRF_AUTO); ++dcdc.recGeneration; }
        const bool mayBeOn = !probe.dcdcKnown || probe.dcdc.state == LINK_DCS_ON || probe.dcdc.state == LINK_DCS_PENDING ||
                             dcdc.phase != DP_NONE;
        if (mayBeOn) { dcdc.offWanted = true; dcdcOff(); }
        else if (dcdcSlotOn() && slotOpen(SLOT_DCDC)) setSlot(SLOT_DCDC, SL_CANCELLED);
        return RES_OK;
      }
      case CMD_DCDC_REARM:
        dcdcBind();
        if (!dcdcFailed()) return RES_UNCHANGED;
        dcdc.rec.flags = uint8_t(dcdc.rec.flags & ~DRF_FAILED);
        dcdc.failKind = DF_NONE;
        dcdcSessionReset();
        ++dcdc.recGeneration;
        dcdcEvent(DE_REARM);
        return RES_OK;
      case CMD_DCDC_AUTO:
        dcdcBind();
        if (bool(arg) == dcdcAuto()) return RES_UNCHANGED;
        dcdc.rec.flags = uint8_t(arg ? dcdc.rec.flags | DRF_AUTO : dcdc.rec.flags & ~DRF_AUTO);
        if (arg) dcdcSessionReset();
        ++dcdc.recGeneration;
        return RES_OK;
      default: return RES_INVALID;
    }
  }
  // One parameter of the desired set (LINK_CFG_DEFAULT = the probe's default). The same value
  // again changes nothing (no gen, no NVS write).
  Result setValue(uint32_t field, uint16_t v) {
    if (field >= LINK_CFG_N || !link_cfg_value_ok(field, v)) return RES_INVALID;
    if (desired.value(field) == v) return RES_UNCHANGED;
    DesiredConfig d = desired;
    d.set(field, v);
    commitDesired(d);
    return RES_OK;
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

  // ---- Link metrics ---------------------------------------------------------------------------
  // Ends the running window at now: last = cur (with its start and length), cur starts again.
  void closeWindow(uint32_t now) {
    dcdcQuality();
    last = cur;
    last.startUs = windowStartUs;
    last.durUs = now - windowStartUs;
    cur = LinkWindow();
    windowStartUs = now;
  }
  // A reply feed() returned was not sent (decided too late, replaced in the same drain, or its
  // transmission failed): the radio task tells, so the decomposition of the probe's reports
  // (sent = replies - repliesDropped) stays right.
  void replyDropped() { ++stats.repliesDropped; }
  // The next ACK to the paired probe asks for its RX quality block: a protocol 5 probe (its tail
  // carries LINK_P_RXQ), and no block yet, one asked for after a relink, or the last one at least
  // rxqPeriodUs old. Repeated in every ACK until a block arrives: a lossy downlink is exactly when
  // the report matters (the probe sends one block per request it receives). Never on our own in
  // fixed-latency mode: a closure that cuts the 8.48 ms block heartbeat early can cost two
  // TRIGGEREDs and trip after about 11-12 ms, beyond the budget (docs/probe-link.md, "Link
  // metrics"); the operator's `probe rxq` (rxqAsk) asks once anyway.
  bool rxqWanted(uint32_t now) const {
    return cfg.rxqPeriodUs && probe.tailKnown && (probe.tail.pflags & LINK_P_RXQ) &&
           (rxqAsk || (!cfg.fixedLatency && (rxqWant || !prx.known || since(now, prx.atUs) >= int32_t(cfg.rxqPeriodUs))));
  }
  // Microseconds since the last RX quality block (saturating at AGE_MAX_US; 0 if none).
  uint32_t reportAgeUs(uint32_t now) const { return prx.known ? ageOf(now, prx.atUs) : 0u; }
  static uint32_t ageOf(uint32_t now, uint32_t t) {
    const int32_t d = since(now, t);
    return d <= 0 ? 0u : uint32_t(d) > AGE_MAX_US ? AGE_MAX_US : uint32_t(d);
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
  uint8_t otaAtFrame = OTA_IDLE;           // otaState when the frame being fed arrived
  bool bootRun = false;                    // HELLOs with BOOT since the probe last showed it heard us
  uint8_t bootSeq = 0;                     // ... seq of the last one
  bool seqKnown = false;                   // seqLast: sequence number of the last frame of the paired probe
  uint8_t seqLast = 0;
  bool everLinked = false;                 // a frame of the paired probe since start (or pairing)
  bool lastCheckin = false;                // the last frame carried a tail with LINK_P_CHECKIN
  bool lastReplySleep = false;             // the last reply built was SLEEP
  bool upSet = false;                      // upUs: upLastUs holds the last clock reading
  uint32_t upLastUs = 0;
  uint32_t nowUs = 0;                      // the time of the feed() / poll() being handled

  // The clock of every feed() and poll(): the uptime moves forward only (a frame stamped slightly before the
  // last poll changes nothing).
  void tick(uint32_t now) {
    nowUs = now;
    if (!upSet) { upSet = true; upLastUs = now; return; }
    const int32_t d = since(now, upLastUs);
    if (d > 0) { upUs += uint32_t(d); upLastUs = now; }
  }

  // ---- Link metrics -------------------------------------------------------------------------
  // Every accepted frame of the paired probe, before lastRxUs moves: the window's frame, RSSI
  // and LQI, the gap since the previous frame while linked, the sequence (a frame after a loss or
  // a restart's HELLO starts it again), and a relink after a loss.
  void frameMetrics(const link_msg_t &m, bool fresh, bool rebooted, uint32_t endUs, int8_t rssi, uint8_t lqi) {
    ++cur.frames;
    if (rssi != LINK_RSSI_NONE) {
      if (!cur.rssiN || rssi < cur.rssiMin) cur.rssiMin = rssi;
      if (!cur.rssiN || rssi > cur.rssiMax) cur.rssiMax = rssi;
      cur.rssiSum += rssi; ++cur.rssiN;
    }
    if (lqi != LQI_NONE) {
      if (!cur.lqiN || lqi < cur.lqiBest) cur.lqiBest = lqi;
      if (!cur.lqiN || lqi > cur.lqiWorst) cur.lqiWorst = lqi;
      cur.lqiSum += lqi; ++cur.lqiN;
    }
    if (!fresh) {
      const uint32_t gap = endUs - lastRxUs;
      if (gap > cur.gapMaxUs) cur.gapMaxUs = gap;
      if (gap > stats.gapMaxUs) stats.gapMaxUs = gap;
      if (seqKnown && !rebooted) {
        const uint8_t d = uint8_t(m.seq - seqLast - 1u);
        if (d <= SEQ_GAP_MAX) { stats.seqLost += d; cur.seqLost += d; }
        else ++stats.seqJumps;
      }
    }
    seqLast = m.seq; seqKnown = true;
    lastCheckin = m.has_tail && (m.tail.pflags & LINK_P_CHECKIN);
    if (fresh && everLinked) {  // the first link since start (or pairing) is not a relink
      ++stats.relinks; ++cur.relinks;
      lastRelink = RelinkRecord();
      lastRelink.known = true; lastRelink.atUs = endUs; lastRelink.type = m.type; lastRelink.restarted = rebooted;
      lastRelink.resetReason = m.type == LINK_T_HELLO ? m.u.hello.reset_reason : probe.resetReason;
      lastRelink.rssi = rssi; lastRelink.lqi = lqi;
      lastRelink.wakes = lastLoss.known ? stats.wakes - lastLoss.wakes : 0u;
      rxqWant = true;  // what the probe saw of our replies before the loss
    }
    everLinked = true;
  }
  // poll() saw READY (the link) drop.
  void noteLoss(uint32_t now) {
    LossRecord &l = lastLoss;
    l = LossRecord();
    l.known = true; l.atUs = now; l.lastRxUs = lastRxUs;
    l.rssi = probe.rssi; l.lqi = probe.lqi; l.lastType = probe.lastType; l.flags = probe.flags; l.seq = seqLast;
    if (lastReplySleep || sleepMode) l.cause = LOSS_SLEEP;
    else if (updating() || resetPending()) l.cause = LOSS_RESTART;
    else if (lastCheckin) l.cause = LOSS_CHECKIN;  // the probe asked before sniffing: our answer did not reach it
    else l.cause = LOSS_SILENT;
    l.frames = cur.frames; l.seqLost = cur.seqLost; l.bad = cur.bad;
    l.pOk = cur.pOk; l.pWin = cur.pWin; l.pBad = cur.pBad; l.pSilent = cur.pSilent;
    l.wakes = stats.wakes;
    ++cur.losses;
  }
  // Old times stay within reach of a difference (see the file comment).
  void metricTimers(uint32_t now) {
    if (prx.known && since(now, prx.atUs) > int32_t(AGE_MAX_US)) prx.atUs = now - AGE_MAX_US;
    if (lastLoss.known && since(now, lastLoss.atUs) > int32_t(AGE_MAX_US)) lastLoss.atUs = now - AGE_MAX_US;
    if (lastRelink.known && since(now, lastRelink.atUs) > int32_t(AGE_MAX_US)) lastRelink.atUs = now - AGE_MAX_US;
  }
  // An RX quality block of the paired probe (protocol 5), after params(). Its totals are compared
  // with the previous block's, and with what we counted meanwhile: windows we heard (heard), replies
  // that went out (sent). The probe counts only windows that ended before the frame that carries
  // the block, and so do heardNow / sentNow here (this frame's window and reply come later). Per
  // report: upLost = its windows we did not hear, notSent = heard but not answered in time,
  // downLost = answered but not received as valid (bad + silent + other on its side). A block after
  // a restart, with a counter that went back, or inconsistent, only sets the baseline.
  void report(const link_rxq_t &q, uint32_t endUs) {
    const uint32_t heardNow = stats.windowsHeard, sentNow = stats.replies - stats.repliesDropped;
    const uint16_t dw = uint16_t(q.win - prx.last.win), dok = uint16_t(q.ok - prx.last.ok);
    const uint16_t dbad = uint16_t(q.bad - prx.last.bad), dsil = uint16_t(q.silent - prx.last.silent);
    const bool deltas = prx.baseline && dw <= 0x7FFFu && dok <= 0x7FFFu && dbad <= 0x7FFFu && dsil <= 0x7FFFu &&
                        uint32_t(dok) + dbad + dsil <= dw;
    if (deltas) {
      const uint32_t dh = heardNow - prx.heard, ds = sentNow - prx.sent;
      const uint32_t up = dw > dh ? dw - dh : 0u, ns = dh > ds ? dh - ds : 0u, down = ds > dok ? ds - dok : 0u;
      cur.pWin += dw; cur.pHeard += dh; cur.pSent += ds; cur.pOk += dok; cur.pBad += dbad; cur.pSilent += dsil;
      cur.pUpLost += up; cur.pNotSent += ns; cur.pDownLost += down;
      stats.probeWin += dw; stats.probeHeard += dh; stats.probeSent += ds; stats.probeOk += dok;
      stats.probeBad += dbad; stats.probeSilent += dsil; stats.upLost += up; stats.notSent += ns; stats.downLost += down;
      cur.pLosses += uint8_t(q.losses - prx.last.losses);
      cur.pCheckins += uint8_t(q.checkins - prx.last.checkins);
      cur.pLinks += uint8_t(q.links - prx.last.links);
      if (dok && q.rssi_avg != LINK_RSSI_NONE) { cur.pRssiSumW += int32_t(q.rssi_avg) * dok; cur.pRssiW += dok; }
    }
    // Extremes of the window over its blocks (a repeated block changes nothing).
    if (q.rssi_min != LINK_RSSI_NONE) {
      if (cur.pRssiMin == LINK_RSSI_NONE || q.rssi_min < cur.pRssiMin) cur.pRssiMin = q.rssi_min;
      if (cur.pRssiMax == LINK_RSSI_NONE || q.rssi_max > cur.pRssiMax) cur.pRssiMax = q.rssi_max;
    }
    if (q.bad_rssi > cur.pBadRssi) cur.pBadRssi = q.bad_rssi;
    if (q.gap > cur.pGapMax) cur.pGapMax = q.gap;
    prx.known = prx.baseline = true;
    prx.last = q; prx.atUs = endUs; prx.heard = heardNow; prx.sent = sentNow;
    rxqWant = rxqAsk = false;
    ++stats.rxqReports; ++cur.reports;
  }

  void forget() {
    probe = ProbeInfo();
    hasRx = false;
    touchKnown = false;
    prx = ProbeRx();
    seqKnown = everLinked = rxqWant = rxqAsk = lastCheckin = lastReplySleep = false;
    contactState = tripPending = holding = tripRecent = holdRun = false;
    lateTimer = false;  // a late-trip error stays; its wait restarts at the next frame showing the contact open
    if (otaState != OTA_DONE && otaState != OTA_FAILED) otaState = OTA_IDLE;
    // Directives and parameter sync belong to the probe; the desired set stays (the station's).
    for (Slot &s : slot) s = Slot();
    inflight = Inflight();
    ps = ParamSync();
    idSeeded = false; nextId = 1;
    bootRun = false;
    // DC/DC: the session state goes; the record (bound to a probe id) stays.
    DcdcSync d;
    d.rec = dcdc.rec; d.recGeneration = dcdc.recGeneration; d.boot = dcdc.boot; d.recInvalid = dcdc.recInvalid;
    d.restartCheck = dcdc.restartCheck;
    d.failKind = dcdc.failKind; d.failReason = dcdc.failReason; d.failSrc = dcdc.failSrc; d.failId = dcdc.failId;
    d.failOnS = dcdc.failOnS;
    dcdc = d;
  }

  // ---- Remote parameters and directives (protocol 4) ------------------------------------------
  // The desired set changed by the operator: a new gen if needed, new ID, failure marks gone.
  void commitDesired(DesiredConfig d) {
    if (d.isDefault()) {
      d.block[1] = 0;
    } else {
      // gen: the smallest value whose ID differs from the previous desired ID and from the
      // set the probe runs, so a multi-field CRC clash cannot fake convergence. A single field
      // change never needs it (CRC-16 detects every burst of 16 bits or less).
      const uint16_t probeSet = probe.tailKnown && probeSource() != LINK_SRC_DEFAULTS ? probe.tail.cfg_id : 0;
      for (unsigned g = 0; g < 256; ++g) {
        d.block[1] = uint8_t(g);
        const uint16_t id = link_cfg_id(d.block);
        if (id != desiredId && id != probeSet) break;
      }
    }
    desired = d;
    desiredId = d.isDefault() ? 0 : link_cfg_id(d.block);
    ++cfgGeneration;
    clearMarks();
  }
  void clearMarks() {
    const uint8_t t = ps.target, shown = ps.shown;
    const uint16_t lastSent = ps.lastSentId;
    ps = ParamSync();
    ps.target = t; ps.shown = shown; ps.lastSentId = lastSent;
    retarget();
  }
  void setMark(uint8_t mark, uint8_t field) {
    ps.mark = mark; ps.markField = field;
    ps.matched = false;
  }
  // A new target starts a new push episode with its own budget.
  void retarget() {
    const uint8_t t = target();
    if (t != ps.target) { ps.target = t; ps.sends = 0; ps.matched = false; }
  }
  // Every status frame of the paired probe (after the contact and OTA bookkeeping, before the
  // reply): status tail, parameter bookkeeping, judging of the directive in flight. Returns
  // whether the frame is a HELLO with BOOT (reply() sends no RESET to it).
  bool params(const link_msg_t &m, uint8_t flags, uint32_t now, bool fresh) {
    stamp(now);
    const bool hello = m.type == LINK_T_HELLO, status = hello || m.type == LINK_T_HEARTBEAT;
    const bool tail = m.has_tail && (flags & LINK_F_RFLAGS);
    // BOOT = no station reply since reset. The probe repeats its HELLO until a reply reaches it,
    // so a HELLO with BOOT and a later seq than the last one is the same boot (our reply was
    // lost). A new reset: a seq that did not move on (a reset starts again at 0), or BOOT after
    // the probe had shown that it heard us (a HEARTBEAT, a tail without BOOT). The seq is
    // compared as a signed 8-bit difference, so a one-way run of repeated HELLOs longer than 255
    // frames (about 8 wakes) does not look like a reset when the seq wraps. A RESET is never
    // sent during such a run (reply()), so its reboot always comes after a frame without BOOT.
    const bool boot = hello && tail && (m.tail.pflags & LINK_P_BOOT);
    const bool reboot = boot && (!bootRun || int8_t(uint8_t(m.seq - bootSeq)) <= 0);
    if (boot) { bootRun = true; bootSeq = m.seq; }
    else if (m.type == LINK_T_HEARTBEAT || (hello && tail)) bootRun = false;
    if (!(flags & LINK_F_RFLAGS) || (hello && !m.has_tail)) {
      setOld();
    } else if (tail) {
      probe.tailKnown = true; probe.oldKnown = false; probe.tail = m.tail;
      if (!idSeeded) { nextId = uint8_t(m.tail.dir_id + 1u); idSeeded = true; }
      if (m.tail.pflags & LINK_P_CHECKIN) { ++stats.checkins; if (!fresh) ++stats.oneWay; }
    } else if (status && (flags & LINK_F_ACKWIN) && !(flags & LINK_F_CONTACT) && !probe.tailKnown &&
               probe.queries >= QUERY_MAX) {
      setOld();  // a protocol 4 probe would have answered the queries in this window
    }
    if (hello) probe.queries = 0;
    retarget();
    if (tail) bookkeeping(m, now, fresh, reboot);
    if (dcdcActive()) {  // before judge(): whether this station planned a reboot (its RESET in flight)
      if (reboot) dcdcReboot(m);
      if (hello && (fresh || reboot)) dcdcSessionReset();  // a new probe session: auto may push once more
    }
    judge(m, flags, now, boot, reboot);
    if (dcdcActive() && tail) dcdcFrame(m, now);
    retarget();
    noteParamState();
    return boot;
  }
  void setOld() {
    if (!probe.oldKnown) {
      probe.tail = link_tail_t();
      // A one-shot the operator gave before the probe turned out to be protocol 1-3 can never
      // be sent or judged: unsupported at once, so a pending RESET does not hold READY low
      // until its expiry while nothing will happen.
      for (uint8_t i = 0; i < SLOTS; ++i) {
        Slot &s = slot[i];
        if (s.state == SL_PENDING || s.state == SL_SENT || s.state == SL_ACCEPTED) {
          s.result = LINK_DR_UNSUPPORTED; s.det = LINK_DU_OP;
          setSlot(i, SL_UNSUPPORTED);
        } else if (s.state == SL_RUNNING) {
          setSlot(i, SL_ENDED);
        }
      }
      inflight.on = false;
    }
    probe.oldKnown = true; probe.tailKnown = false;
  }
  // Set changes by someone else (bookkeeping()) and frames of another station (otherStation()):
  // OVERRIDE_STRIKES of them within OVERRIDE_WINDOW_US give CONFLICT.
  void overrideStrike(uint32_t now) {
    if (!ps.overrideTimer) { ps.overrideTimer = true; ps.overrideUntil = now + OVERRIDE_WINDOW_US; ps.overrideStrikes = 0; }
    if (++ps.overrideStrikes >= OVERRIDE_STRIKES) setMark(PM_CONFLICT, 0);
  }
  // A valid station frame for our probe: we never hear our own transmissions, so another station
  // is paired to it. Its replies prove to the probe that its pending report was delivered, so a
  // tail we missed may never be repeated and our view of the probe's parameters (and READY) may
  // be stale: counted as a set change by someone else. A station that missed the probe's frame
  // did not transmit in that window, so it hears the other station's reply. WAKE is sent blind
  // (a paired station out of the probe's range repeats it): no evidence of replies.
  void otherStation(const link_msg_t &m, uint32_t now) {
    if (!paired || m.id != pairedId || m.type == LINK_T_WAKE || !cfg.directives || !probe.tailKnown ||
        ps.mark == PM_CONFLICT)
      return;
    stamp(now);
    overrideStrike(now);
    retarget();
    noteParamState();
  }
  void bookkeeping(const link_msg_t &m, uint32_t now, bool fresh, bool reboot) {
    const link_tail_t &t = m.tail;
    const uint8_t src = t.cfg_state & 3u, reason = (t.cfg_state >> 2) & 7u;
    if (reboot) {
      // Restart strike: a reset that is not a power-on (a battery change), not our RESET and
      // not an update's reboot, soon after the probe took our desired set (or while that set
      // was on its way: a crash while applying it). Evaluated before the RESET slot reacts.
      const uint8_t rs = slot[SLOT_RESET].state;
      const bool ours = rs == SL_SENT || rs == SL_ACCEPTED;
      const bool ota = otaAtFrame == OTA_OFFERED || otaAtFrame == OTA_TRANSFER || otaAtFrame == OTA_VERIFY;
      const bool taking = inflight.on && inflight.op == LINK_D_CONFIG;
      if ((ps.suspect || taking) && m.u.hello.reset_reason != 0 && !ours && !ota && ps.mark != PM_RESTART) {
        if (!ps.suspect) { ps.suspect = true; ps.suspectUntil = now + RESTART_WINDOW_US; }
        if (++ps.restartStrikes >= RESTART_STRIKES) setMark(PM_RESTART, 0);
      }
      ps.watchId = 0;
    }
    // A set of ours on probation is watched: reverted by a link loss before it was proven, it
    // broke the link. Only the station that saw it on probation in this boot judges (after a
    // machine power cycle the LINK_LOST is ignored and the set pushed once more).
    if (src == LINK_SRC_PROBATION && ps.lastSentId && t.cfg_id == ps.lastSentId) ps.watchId = t.cfg_id;
    else if (src == LINK_SRC_CONFIRMED && t.cfg_id == ps.watchId) ps.watchId = 0;
    else if (src == LINK_SRC_DEFAULTS && ps.watchId) {
      if (reason == LINK_RV_LINK_LOST && ps.watchId == desiredId) setMark(PM_LINK, 0);
      ps.watchId = 0;
    }
    retarget();
    const bool match = paramMatch();
    if (!match) {
      // The probe left the target without a sniff revert or a reboot: we push only towards the
      // target, so another station changed it.
      if (ps.matched && !(t.pflags & LINK_P_BOOT) && (src != LINK_SRC_DEFAULTS || reason == LINK_RV_DEFAULTS))
        overrideStrike(now);
      ps.matched = false;
    } else {
      ps.sends = 0;
      if (!ps.matched && target() == PT_DESIRED && ps.lastSentId == desiredId) {
        ps.suspect = true; ps.suspectUntil = now + RESTART_WINDOW_US;
      }
      ps.matched = true;
    }
    // A new probe session (after a wake or a restart) gets one more episode.
    if (m.type == LINK_T_HELLO && (fresh || reboot)) {
      if (ps.mark == PM_NO_ANSWER || ps.mark == PM_DEFAULTS_FAILED) ps.mark = PM_NONE;
      ps.sends = 0;
    }
    Slot &a = slot[SLOT_AWAKE];
    if (a.state == SL_RUNNING && !(t.pflags & LINK_P_AWAKE)) setSlot(SLOT_AWAKE, SL_ENDED);
  }
  // The directive in flight is judged at the next eligible frame: a HELLO or HEARTBEAT with a
  // reply window and the contact open (the probe puts a pending report in every such frame),
  // or a HELLO with BOOT (reboot evidence). Without its result there, it was lost. A frame we
  // did not hear judges nothing, so a lost result never causes a resend.
  void judge(const link_msg_t &m, uint8_t flags, uint32_t now, bool boot, bool reboot) {
    const bool status = m.type == LINK_T_HELLO || m.type == LINK_T_HEARTBEAT;
    if (reboot) {
      // A RESET sent at least once (always to a frame without BOOT) is done by any later reboot,
      // also one after a send judged lost (PENDING again): the probe restarted after the command.
      // Never sent: the boot may be older than the command (BOOT lasts until a station reply).
      const Slot &r = slot[SLOT_RESET];
      if ((r.state == SL_PENDING || r.state == SL_SENT || r.state == SL_ACCEPTED) && r.tries) {
        setSlot(SLOT_RESET, SL_DONE);
        if (inflight.on && inflight.op == LINK_D_RESET) inflight.on = false;
      }
      if (slot[SLOT_AWAKE].state == SL_RUNNING) setSlot(SLOT_AWAKE, SL_ENDED);
    }
    if (!inflight.on || !status || !(reboot || ((flags & LINK_F_ACKWIN) && !(flags & LINK_F_CONTACT)))) return;
    inflight.on = false;
    const uint8_t op = inflight.op;
    const uint8_t res = m.tail.dir_res & 0x0Fu, det = m.tail.dir_det;
    const bool mine = !boot && m.has_tail && m.tail.dir_id == inflight.id && (m.tail.dir_res >> 4) == op &&
                      !(op == LINK_D_CONFIG && res == LINK_DR_APPLIED && m.tail.cfg_id != inflight.cfgId);
    if (op == LINK_D_CONFIG || op == LINK_D_DEFAULTS) {
      if (mine && (res == LINK_DR_RANGE || res == LINK_DR_FORMAT)) setMark(PM_REJECTED, det);
      else if (mine && res == LINK_DR_UNSUPPORTED) setMark(PM_LAYOUT, det);
      // APPLIED: the tail showed the new state; BUSY and lost: pushed again, counted in sends.
      if (ps.sends >= SENDS_MAX && ps.mark == PM_NONE && !paramMatch())
        setMark(target() == PT_DESIRED ? PM_NO_ANSWER : PM_DEFAULTS_FAILED, 0);
      return;
    }
    const uint8_t i = uint8_t(op - LINK_D_RESET);
    if (i >= SLOTS) return;
    Slot &s = slot[i];
    if (!mine) { retry(i, LINK_DR_NONE, now); return; }  // lost (also an AWAKE / SIM a reboot discarded)
    s.result = res; s.det = det;
    switch (res) {
      case LINK_DR_APPLIED:
        if (i == SLOT_AWAKE && s.arg) { s.untilUs = now + uint32_t(s.arg) * LINK_AWAKE_UNIT_S * 1000000u; setSlot(i, SL_RUNNING); }
        else setSlot(i, i == SLOT_AWAKE ? SL_ENDED : SL_DONE);
        break;
      case LINK_DR_ACCEPTED:
        setSlot(i, SL_ACCEPTED);
        if (i == SLOT_DCDC) dcdcAccepted(now);  // the block of this frame (dcdcFrame()) may already show it on
        break;
      case LINK_DR_BUSY: retry(i, LINK_DR_BUSY, now); break;
      case LINK_DR_RANGE: case LINK_DR_FORMAT: case LINK_DR_REFUSED: setSlot(i, SL_REJECTED); break;
      case LINK_DR_UNSUPPORTED: setSlot(i, SL_UNSUPPORTED); break;
      default: retry(i, LINK_DR_NONE, now); break;
    }
  }
  // Send again (same id) while the budget and the time last, else FAILED (result: BUSY or no
  // answer) or EXPIRED. A RESET judged lost late (after a long closure) is not sent again then.
  void retry(uint8_t i, uint8_t why, uint32_t now) {
    Slot &s = slot[i];
    if (s.stamped && reached(now, s.issuedUs + EXPIRE_US)) { setSlot(i, SL_EXPIRED); return; }
    if (s.tries < SENDS_MAX) { s.state = SL_PENDING; return; }
    s.result = why;
    setSlot(i, SL_FAILED);
  }
  void setSlot(uint8_t i, uint8_t state) {
    Slot &s = slot[i];
    if (s.state == state) return;
    s.state = state;
    if (inflight.on && inflight.op == LINK_D_RESET + i && state >= SL_DONE) inflight.on = false;
    // Auto: a slot of its own that ended without the probe switching on counts as a try (30 s to the next).
    if (i == SLOT_DCDC && dcdc.autoSlot && state >= SL_DONE && state != SL_ENDED) {
      dcdc.autoSlot = false;
      if (dcdc.autoTries < 0xFF) ++dcdc.autoTries;
      dcdc.retryTimer = true; dcdc.retryAtUs = nowUs + DCDC_RETRY_US;
    }
    if (state < SL_ACCEPTED) return;  // sending is no news
    lastEvent = LastEvent();
    lastEvent.kind = EV_SLOT; lastEvent.op = uint8_t(LINK_D_RESET + i); lastEvent.id = s.id; lastEvent.state = state;
    lastEvent.result = s.result; lastEvent.det = s.det;
    ++eventGeneration;
  }
  // Operator command for a one-shot slot: replaces any older state of the slot (an older one in
  // flight is no longer judged, its result could not be told from the new one's).
  Result command(uint8_t i, uint32_t arg) {
    if (!cfg.directives || probe.oldKnown) return RES_INVALID;  // the probe could not take it
    if (inflight.on && inflight.op == LINK_D_RESET + i) inflight.on = false;
    slot[i] = Slot();
    slot[i].state = SL_PENDING; slot[i].arg = uint8_t(arg);
    slot[i].args[0] = uint8_t(arg); slot[i].nargs = i == SLOT_RESET ? 0 : 1;  // RESET: none; AWAKE, SIM: arg
    return RES_OK;
  }
  // Time stamps for commands given since the last feed() / poll(), then expiry: nothing runs
  // EXPIRE_US after the command, a RUNNING AWAKE ends at its estimate.
  void stamp(uint32_t now) {
    for (Slot &s : slot) if (!s.stamped && s.state != SL_NONE) { s.stamped = true; s.issuedUs = now; }
  }
  // Which slot states the expiry ends. A RESET that may be armed on the probe (sent and not
  // judged lost, or accepted while the contact is closed) never expires: the probe would still
  // reboot after its release, with READY high again and the contact input not watched during
  // the boot. It ends at the reboot (DONE), or when an eligible frame shows it lost (retry():
  // EXPIRED then if it is too late). Only CONTACT frames or no frames at all keep it waiting.
  bool expires(uint8_t i) const {
    const uint8_t s = slot[i].state;
    return s == SL_PENDING || (i != SLOT_RESET && (s == SL_SENT || s == SL_ACCEPTED));
  }
  void directiveTimers(uint32_t now) {
    stamp(now);
    for (uint8_t i = 0; i < SLOTS; ++i) {
      const Slot &s = slot[i];
      if (expires(i) && reached(now, s.issuedUs + expiryUs(i))) setSlot(i, SL_EXPIRED);
      else if (i == SLOT_AWAKE && s.state == SL_RUNNING && reached(now, s.untilUs)) setSlot(i, SL_ENDED);
    }
    if (ps.suspect && reached(now, ps.suspectUntil)) { ps.suspect = false; ps.restartStrikes = 0; }
    if (ps.overrideTimer && reached(now, ps.overrideUntil)) { ps.overrideTimer = false; ps.overrideStrikes = 0; }
    // DC/DC: an accepted on that never shows ON lapses; the lease watchdog; the auto backoff.
    if (dcdc.phase == DP_STARTING && reached(now, dcdc.acceptedUs + DCDC_ON_WAIT_US)) dcdcLapse(now, false);
    if (dcdc.phase == DP_ON && dcdc.lease && !dcdc.leaseOff && reached(now, dcdcLeaseEnd())) {
      dcdc.leaseOff = dcdc.offWanted = true;
      dcdcOff();
    }
    if (dcdc.retryTimer && reached(now, dcdc.retryAtUs)) dcdc.retryTimer = false;
  }
  // An event line for the operator when the parameter state settles or fails.
  void noteParamState() {
    const uint8_t s = paramState();
    if (s == ps.shown) return;
    const uint8_t was = ps.shown;
    ps.shown = s;
    const bool settled = (s == PS_IN_SYNC || s == PS_DEFAULTS) && (was == PS_PENDING || was == PS_SENT || was == PS_PROBATION);
    if (!settled && s < PS_FAILED_NO_ANSWER) return;
    lastEvent = LastEvent();
    lastEvent.kind = EV_PARAM; lastEvent.state = s; lastEvent.det = ps.markField;
    ++eventGeneration;
  }
  // Ids: one per command for all its resends, never 0 and never the probe's last reported one,
  // so a stale result after a station restart cannot be taken for a new directive.
  uint8_t takeId() {
    uint8_t id = nextId;
    while (!id || (probe.tailKnown && id == probe.tail.dir_id)) ++id;
    nextId = uint8_t(id + 1u);
    return id;
  }
  bool directiveEligible(uint8_t type) const {
    return cfg.directives && probe.tailKnown && !probe.oldKnown && (type == LINK_T_HELLO || type == LINK_T_HEARTBEAT) &&
           !(probe.flags & (LINK_F_CONTACT | LINK_F_OTA | LINK_F_TRIAL)) && !contactState &&
           otaState != OTA_TRANSFER && otaState != OTA_VERIFY && !inflight.on;
  }
  bool pushWanted() const { return target() != PT_NONE && !paramMatch() && ps.sends < SENDS_MAX; }
  void sendSlot(uint8_t i, uint32_t now) {
    Slot &s = slot[i];
    if (!s.id) s.id = takeId();
    if (i == SLOT_DCDC && !s.tries) { s.issuedUs = now; s.stamped = true; }  // its SENT / ACCEPTED expiry from here
    ++s.tries;
    const uint8_t op = uint8_t(LINK_D_RESET + i);
    act.len = uint8_t(link_encode_directive(act.frame, pairedId, seq++, s.id, op, s.args, s.nargs));
    inflight.on = true; inflight.id = s.id; inflight.op = op; inflight.cfgId = 0;
    setSlot(i, SL_SENT);
    ++stats.directives;
  }
  void push() {
    const uint8_t id = takeId();
    if (target() == PT_DESIRED) {
      act.len = uint8_t(link_encode_directive(act.frame, pairedId, seq++, id, LINK_D_CONFIG, desired.block,
                                              uint8_t(LINK_CFG_BLOCK_LEN)));
      ps.lastSentId = desiredId;
      inflight.op = LINK_D_CONFIG; inflight.cfgId = desiredId;
    } else {
      act.len = uint8_t(link_encode_directive(act.frame, pairedId, seq++, id, LINK_D_DEFAULTS, nullptr, 0));
      inflight.op = LINK_D_DEFAULTS; inflight.cfgId = 0;
    }
    inflight.on = true; inflight.id = id;
    ++ps.sends; ++stats.directives; ++stats.configs;
  }

  // ---- DC/DC on the probe (protocol 6, docs/probe-link.md "Station-commanded DC/DC") ------------------------
  // The probe decides nothing on its own: the station sends every on (an operator's `probe dcdc on`, or auto
  // once per probe session when the probe's block says READY) and says "no" (off) whenever something looks
  // wrong, again until the probe shows it off (dcdcInsist()). Our attempt is tracked through the probe's DC/DC
  // block (phase); failures set a sticky mark (F1-F5) that stops every push until `probe dcdc rearm`. Every
  // timer is below 2^31 us.
  bool dcdcActive() const { return cfg.directives && cfg.dcdc; }
  bool slotOpen(uint8_t i) const {
    const uint8_t s = slot[i].state;
    return s == SL_PENDING || s == SL_SENT || s == SL_ACCEPTED || s == SL_RUNNING;
  }
  uint32_t expiryUs(uint8_t i) const { return i == SLOT_DCDC && slot[i].state == SL_PENDING ? DCDC_PENDING_MAX_US : EXPIRE_US; }
  uint32_t dcdcLeaseEnd() const { return dcdc.onSinceUs + uint32_t(dcdc.lease) * 1000000u + DCDC_LEASE_GRACE_US; }
  // The record belongs to the paired probe: another probe's starts fresh (auto off, no mark).
  void dcdcBind() {
    if (!paired || dcdc.rec.probeId == pairedId) return;
    dcdc.rec = DcdcRecord();
    dcdc.rec.probeId = pairedId;
    dcdc.restartCheck = false;
    ++dcdc.recGeneration;
  }
  void dcdcEvent(uint8_t e, uint8_t id = 0, uint8_t result = 0, uint8_t det = 0, uint16_t value = 0) {
    lastEvent = LastEvent();
    lastEvent.kind = EV_DCDC; lastEvent.op = LINK_D_DCDC; lastEvent.state = e; lastEvent.id = id;
    lastEvent.result = result; lastEvent.det = det; lastEvent.value = value;
    ++eventGeneration;
  }
  void dcdcSessionReset() { dcdc.sessionPushed = false; dcdc.autoTries = 0; dcdc.retryTimer = false; }
  // The DCDC slot gets a new directive (replaces any older one, like command()).
  void dcdcCommand(uint8_t mode, uint16_t lease, bool keep, bool automatic) {
    if (inflight.on && inflight.op == LINK_D_DCDC) inflight.on = false;
    Slot &s = slot[SLOT_DCDC];
    s = Slot();
    s.state = SL_PENDING; s.arg = mode;
    s.args[0] = mode; s.args[1] = uint8_t(lease); s.args[2] = uint8_t(lease >> 8); s.args[3] = keep ? uint8_t(LINK_DCDC_F_KEEP) : 0u;
    s.nargs = uint8_t(LINK_DCDC_ARGS);
    dcdc.autoSlot = automatic;
  }
  // "No": an off for the probe (always applied there), unless one is already on its way.
  void dcdcOff() {
    if (!dcdcActive() || dcdcLacking()) return;
    const Slot &s = slot[SLOT_DCDC];
    if (s.nargs && !dcdcSlotOn() && (s.state == SL_PENDING || s.state == SL_SENT)) return;
    dcdcCommand(LINK_DCDC_MODE_LDO, 0, false, false);
  }
  // "No" holds until the probe shows it (F35): while the last block shows ON or PENDING and the station does not
  // want it on (the mark, or "no" said: offWanted), an off goes out again whenever none is on its way, also after
  // the last one failed (6 sends) or expired. Judged on the last known block, before every reply: a probe that
  // stays on reports nothing new (in fixed-latency mode its heartbeats carry no tail), and its off is the reply.
  void dcdcInsist() {
    if (!probe.dcdcKnown || (probe.dcdc.state != LINK_DCS_ON && probe.dcdc.state != LINK_DCS_PENDING)) return;
    if (dcdcFailed() || dcdc.offWanted) dcdcOff();
  }
  // feed(), before every reply: "no" again where needed, then auto (both on the last known block).
  void dcdcBeforeReply(uint32_t now) {
    if (!dcdcActive()) return;
    dcdcInsist();
    dcdcAutoPush(now);
  }
  // A failure mark (sticky): no further push, an on not yet running is cancelled. attempt: it concerns an
  // attempt of ours (its outcome becomes FAILED).
  void dcdcMark(uint8_t kind, uint8_t reason, uint8_t src, uint8_t id, uint16_t onS, bool attempt = true) {
    if (dcdcFailed()) return;
    DcdcRecord &r = dcdc.rec;
    r.flags = uint8_t(r.flags | DRF_FAILED);
    r.reason = uint8_t(kind << 4 | (reason > 15 ? 15 : reason));
    if (attempt) { r.outcome = DO_FAILED; r.onS = onS; }
    dcdc.failKind = kind; dcdc.failReason = reason; dcdc.failSrc = src; dcdc.failId = id; dcdc.failOnS = onS;
    ++dcdc.recGeneration;
    const uint8_t st = slot[SLOT_DCDC].state;
    if (dcdcSlotOn() && (st == SL_PENDING || st == SL_SENT || st == SL_ACCEPTED)) setSlot(SLOT_DCDC, SL_CANCELLED);
    dcdcEvent(DE_FAILED, id, kind, reason, onS);
  }
  // judge(): our on was ACCEPTED: the attempt starts (the record shows it open).
  void dcdcAccepted(uint32_t now) {
    if (!dcdcSlotOn()) return;
    const Slot &s = slot[SLOT_DCDC];
    dcdc.phase = DP_STARTING; dcdc.id = s.id; dcdc.lease = link_get16(s.args + 1);
    dcdc.keep = (s.args[3] & LINK_DCDC_F_KEEP) != 0;
    dcdc.acceptedUs = now; dcdc.onS = 0;
    dcdc.slept = dcdc.offWanted = dcdc.leaseOff = false;
    DcdcRecord &r = dcdc.rec;
    r.probeId = pairedId; r.id = s.id; r.mode = 1; r.lease = dcdc.lease; r.outcome = DO_OPEN;
    if (!dcdcFailed()) r.reason = 0;
    r.flags = uint8_t((r.flags & ~DRF_KEEP) | (dcdc.keep ? DRF_KEEP : 0));
    r.startBoot = dcdc.boot; r.startS = uint32_t(upUs / 1000000u); r.onS = 0;
    ++dcdc.recGeneration;
  }
  // The block shows our attempt on.
  void dcdcRunning(const link_dcdc_t &b, uint32_t now) {
    dcdc.phase = DP_ON;
    dcdc.onSinceUs = now - uint32_t(b.on_s) * 1000000u;
    dcdc.onS = b.on_s;
    dcdc.wasOnInWindow = true;
    if (dcdc.autoSlot) dcdc.sessionPushed = true;
    Slot &s = slot[SLOT_DCDC];
    if (dcdcSlotOn() && s.id == dcdc.id && (s.state == SL_SENT || s.state == SL_ACCEPTED)) setSlot(SLOT_DCDC, SL_RUNNING);
  }
  // An accepted on that did not switch (the block says READY / WAIT, or nothing within DCDC_ON_WAIT_US): sent
  // again within the slot's budget; refused for the probe's boot: rejected.
  void dcdcLapse(uint32_t now, bool refused) {
    dcdc.phase = DP_NONE;
    if (!dcdcFailed() && dcdc.rec.outcome == DO_OPEN) { dcdc.rec.outcome = DO_NOT_RUN; ++dcdc.recGeneration; }
    Slot &s = slot[SLOT_DCDC];
    if (!(dcdcSlotOn() && s.id == dcdc.id && s.state == SL_ACCEPTED)) return;
    if (refused) { s.result = LINK_DR_REFUSED; s.det = probe.dcdc.refusal; setSlot(SLOT_DCDC, SL_REJECTED); }
    else retry(SLOT_DCDC, LINK_DR_NONE, now);
  }
  // F3: our attempt ended at the probe with this close reason. Benign: lease, station, sniff after our SLEEP,
  // OTA, flash, a planned reboot, trial; a failure otherwise (link, vdds, rf, readback, unexpected, lost, stuck,
  // sniff without our SLEEP).
  void dcdcClosed(uint8_t close, uint16_t onS) {
    const uint8_t id = dcdc.id;
    dcdc.phase = DP_NONE;
    Slot &s = slot[SLOT_DCDC];
    if (dcdcSlotOn() && s.id == id && s.state == SL_RUNNING) { s.result = close; setSlot(SLOT_DCDC, SL_ENDED); }
    const bool fail = close == LINK_DCO_LINK || close == LINK_DCO_VDDS || close == LINK_DCO_RF || close == LINK_DCO_READBACK ||
                      close == LINK_DCO_UNEXPECTED || close == LINK_DCO_LOST || close == LINK_DCO_STUCK ||
                      (close == LINK_DCO_SNIFF && !dcdc.slept);
    dcdc.rec.onS = onS;
    if (!dcdcFailed()) { dcdc.rec.outcome = DO_OK; dcdc.rec.reason = close; }
    ++dcdc.recGeneration;
    dcdcEvent(DE_ENDED, id, close, 0, onS);
    if (fail) dcdcMark(DF_REVERT, close, 0, id, onS);
  }
  // F1: the probe restarted (a HELLO with BOOT and a new reset) while our on was sent, accepted or running,
  // and this station did not plan it (its RESET in flight, or an update): a failure, reason the reset source.
  void dcdcReboot(const link_msg_t &m) {
    const Slot &d = slot[SLOT_DCDC];
    const bool trying = dcdc.phase != DP_NONE || (dcdcSlotOn() && d.state == SL_SENT);
    dcdc.offWanted = false;  // the restart came back on the LDO
    dcdc.evidenceKey = 0;
    if (!trying) return;
    const uint8_t rs = slot[SLOT_RESET].state;
    const bool ota = otaAtFrame == OTA_OFFERED || otaAtFrame == OTA_TRANSFER || otaAtFrame == OTA_VERIFY;
    const uint8_t id = dcdc.phase != DP_NONE ? dcdc.id : d.id;
    const bool attempt = dcdc.phase != DP_NONE;
    dcdc.phase = DP_NONE;
    if (dcdcSlotOn() && (d.state == SL_RUNNING || d.state == SL_ACCEPTED)) setSlot(SLOT_DCDC, SL_ENDED);
    if (rs == SL_SENT || rs == SL_ACCEPTED || ota) {
      if (attempt && !dcdcFailed()) {
        dcdc.rec.outcome = DO_OK; dcdc.rec.reason = ota ? LINK_DCO_OTA : LINK_DCO_REBOOT; dcdc.rec.onS = dcdc.onS;
        ++dcdc.recGeneration;
      }
    } else {
      dcdcMark(DF_REBOOT, m.u.hello.reset_reason, 0, id, dcdc.onS);
    }
  }
  // F2 (poll()): READY dropped during our attempt, not caused by this station (its SLEEP, an update, its RESET):
  // a failure. While the last block still shows ON (the probe that stayed on reports nothing new), the mark makes
  // the first reply after the relink an off (dcdcInsist()); a probe that went off meanwhile reports it first.
  void dcdcLoss() {
    if (!dcdcActive() || dcdc.phase == DP_NONE || sleepMode || lastReplySleep || updating() || resetPending()) return;
    dcdcMark(DF_LINK, 0, 0, dcdc.id, dcdc.onS);
  }
  // F5 (closeWindow()): too many uplink losses in a station minute during which our attempt was on.
  void dcdcQuality() {
    if (dcdcActive() && dcdc.wasOnInWindow && cur.seqLost >= DCDC_SEQ_LOST_MAX && !dcdcFailed()) {
      dcdcMark(DF_QUALITY, uint8_t(cur.seqLost > 255u ? 255u : cur.seqLost), 0, dcdc.id, dcdc.onS);
      dcdcOff();
    }
    dcdc.wasOnInWindow = dcdc.phase == DP_ON;
  }
  // Every frame with the status tail (after judge()): the block, our attempt, the probe's evidence, an attempt
  // nobody here started. "No" again and auto follow before the reply (dcdcBeforeReply()).
  void dcdcFrame(const link_msg_t &m, uint32_t now) {
    if (!(m.tail.pflags & LINK_P_DCDC)) {  // no controller in this image: a DCDC slot can never go out
      probe.dcdcKnown = false;
      const uint8_t st = slot[SLOT_DCDC].state;
      if (st == SL_PENDING || st == SL_SENT || st == SL_ACCEPTED) {
        slot[SLOT_DCDC].result = LINK_DR_UNSUPPORTED;
        slot[SLOT_DCDC].det = probe.proto >= 6 ? LINK_DU_BUILD : LINK_DU_OP;
        setSlot(SLOT_DCDC, SL_UNSUPPORTED);
      }
      dcdc.phase = DP_NONE;
      return;
    }
    if (!m.has_dcdc) return;
    const link_dcdc_t &b = m.dcdc;
    probe.dcdcKnown = true; probe.dcdc = b; probe.dcdcAtUs = now;
    if (dcdc.restartCheck) dcdcRestartCheck(b);
    dcdcTrack(b, now);
    dcdcEvidence(b);
    dcdcReconcile(b, now);
    if (b.state != LINK_DCS_ON && b.state != LINK_DCS_PENDING) dcdc.offWanted = false;  // the probe shows it off
  }
  void dcdcTrack(const link_dcdc_t &b, uint32_t now) {
    if (dcdc.phase == DP_STARTING) {
      if (b.state == LINK_DCS_ON && b.attempt == dcdc.id) dcdcRunning(b, now);
      else if (b.state == LINK_DCS_REFUSED) dcdcLapse(now, true);
      else if (b.state == LINK_DCS_WAIT || b.state == LINK_DCS_READY) dcdcLapse(now, false);
    } else if (dcdc.phase == DP_ON) {
      if (b.state == LINK_DCS_ON) {
        dcdc.id = b.attempt;  // another on (ours or another station's) moved the attempt: still the same switch-on
        dcdc.onS = b.on_s;
        dcdc.wasOnInWindow = true;
      } else if (b.state != LINK_DCS_PENDING) {
        dcdcClosed(b.close, b.on_s);
      }
    }
  }
  // F4: the probe reports DC/DC failure evidence, also without an attempt of ours (another station, one before
  // a station restart): refused for an open attempt at boot, DC/DC bits found set, a failure record of a DC/DC
  // reason, or a reset source that a converter fault gives (VDD or VDDR loss). Refused for another reason (a
  // VDDS loss, a clock loss, a lost journal without an open attempt): reported once, not counted.
  // Each refusal is judged once per probe boot (evidenceKey, cleared by its reboot), so a rearm is not undone by
  // evidence the station has already counted; a later boot that still refuses (its failure record) counts again.
  void dcdcEvidence(const link_dcdc_t &b) {
    if (b.state != LINK_DCS_REFUSED) return;
    const uint8_t r = b.refusal;
    const uint16_t key = uint16_t(0x100u | r | b.src << 4 | (b.flags & (LINK_DCB_OPEN_AT_BOOT | LINK_DCB_REC)) << 9);
    if (key == dcdc.evidenceKey) return;
    dcdc.evidenceKey = key;
    const bool failure = r == LINK_DCR_OPEN || r == LINK_DCR_PWRCTL || r == LINK_DCR_VDDS || r == LINK_DCR_RF ||
                         r == LINK_DCR_READBACK || r == LINK_DCR_UNEXPECTED || r == LINK_DCR_STUCK ||
                         (b.flags & LINK_DCB_OPEN_AT_BOOT) || (r == LINK_DCR_SRC && (b.src == 3 || b.src == 4));
    if (failure) dcdcMark(DF_PROBE, r ? r : uint8_t(LINK_DCR_OPEN), b.src, b.attempt, b.on_s, false);
    else if (!dcdcFailed()) dcdcEvent(DE_BENIGN, b.attempt, r, b.src);
  }
  // The station restarted with an attempt open (INTERRUPTED): the probe's block decides at the relink. A close
  // explained by the outage (link, sniff) or benign stays interrupted; any other failure close is F3.
  void dcdcRestartCheck(const link_dcdc_t &b) {
    dcdc.restartCheck = false;
    if (b.attempt != dcdc.rec.id || b.state == LINK_DCS_ON || b.state == LINK_DCS_PENDING) return;
    const uint8_t c = b.close;
    if (c == LINK_DCO_VDDS || c == LINK_DCO_RF || c == LINK_DCO_READBACK || c == LINK_DCO_UNEXPECTED || c == LINK_DCO_LOST ||
        c == LINK_DCO_STUCK)
      dcdcMark(DF_REVERT, c, 0, b.attempt, b.on_s);
  }
  // An attempt ON or PENDING that this station session did not start: adopted if the station would start one
  // now (auto on, no mark, no CONFLICT), else "no" (off). A manual one cut by a station restart thus ends.
  void dcdcReconcile(const link_dcdc_t &b, uint32_t now) {
    if (dcdc.phase != DP_NONE || (b.state != LINK_DCS_ON && b.state != LINK_DCS_PENDING)) return;
    const Slot &s = slot[SLOT_DCDC];
    if (s.nargs && (s.state == SL_PENDING || s.state == SL_SENT) && (!dcdcSlotOn() || s.state == SL_SENT)) return;  // ours on its way
    if (dcdcAuto() && !dcdcFailed() && ps.mark != PM_CONFLICT && dcdc.rec.probeId == pairedId) {
      dcdc.phase = b.state == LINK_DCS_ON ? DP_ON : DP_STARTING;
      dcdc.id = b.attempt; dcdc.lease = 0; dcdc.keep = (b.flags & LINK_DCB_KEEP) != 0;
      dcdc.acceptedUs = now; dcdc.onS = b.on_s; dcdc.onSinceUs = now - uint32_t(b.on_s) * 1000000u;
      dcdc.slept = dcdc.offWanted = dcdc.leaseOff = false;
      dcdc.sessionPushed = true;
      if (dcdc.phase == DP_ON) dcdc.wasOnInWindow = true;
      DcdcRecord &r = dcdc.rec;
      r.id = b.attempt; r.mode = 1; r.lease = 0; r.outcome = DO_OPEN; r.reason = 0;
      r.startBoot = dcdc.boot; r.startS = uint32_t(upUs / 1000000u); r.onS = b.on_s;
      ++dcdc.recGeneration;
      dcdcEvent(DE_ADOPTED, b.attempt, b.state, 0, b.on_s);
    } else {
      dcdc.offWanted = true;
      dcdcOff();
      dcdcEvent(DE_RECONCILE_OFF, b.attempt, b.state, 0, b.on_s);
    }
  }
  // Auto ("desired DC/DC on"): one on per probe session (a boot or a wake: a HELLO) when the last block says
  // READY, at most DCDC_AUTO_TRIES slots, DCDC_RETRY_US apart; never with the mark, for another probe, in sleep,
  // during an update, a RESET, a CONFLICT or a closure. Before every reply (also after `probe dcdc auto on`, a
  // rearm or the end of the backoff with an unchanged block, which the probe does not report again).
  void dcdcAutoPush(uint32_t now) {
    (void)now;
    if (!dcdcAuto() || dcdcFailed() || dcdc.rec.probeId != pairedId || !dcdcSupported() || !probe.dcdcKnown ||
        probe.dcdc.state != LINK_DCS_READY || dcdc.phase != DP_NONE || slotOpen(SLOT_DCDC))
      return;
    if (sleepMode || updating() || resetPending() || ps.mark == PM_CONFLICT || contactState || (probe.flags & LINK_F_CONTACT))
      return;
    if (dcdc.sessionPushed || dcdc.autoTries >= DCDC_AUTO_TRIES || dcdc.retryTimer) return;
    dcdcCommand(LINK_DCDC_MODE_ACTIVE, 0, false, true);
    dcdcEvent(DE_AUTO);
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
    if (!wake) ++stats.replies;
  }

  // ---- Contact --------------------------------------------------------------------------
  // HELLO and HEARTBEAT: closed with CONTACT or a new trig_count, open otherwise. The HELLO of
  // a restarted probe and the first frame after READY dropped resync the count instead of
  // comparing it.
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
  // a closure seen here (the first frame after the link lapsed, a restart's HELLO: resynced, not counted)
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
  // Priority: an operator's one-shot (RESET > DCDC off > AWAKE > SIM > DCDC on: an AWAKE or SIM sent before a
  // RESET would be lost by it, "no" to the DC/DC goes first), SLEEP (not while awakeOverride()), OTA_OFFER, the parameter push
  // (pointless before sniff or an update's reboot, which both restore the defaults), ACK. One
  // DIRECTIVE per window and one in flight; never to a closure, OTA or trial frame (a new image
  // is confirmed by a plain ACK, not by a directive that exercises new code in the same step).
  // A pending RESET answers no HELLO with BOOT (boot): the probe has not heard us since its last
  // reset, and if it rebooted at once and its next HELLO were lost, a later HELLO of the new boot
  // could not be told from a repeat of the old one, so judge() would count the RESET lost and
  // send it again (a second reboot). That window gets a plain ACK, which ends BOOT on the probe;
  // the RESET goes out in its next window. Nothing else goes first: an AWAKE, SIM or push would
  // be undone by the reset, and SLEEP would swallow it.
  void reply(uint8_t type, uint8_t ackSeq, int8_t rssi, uint32_t now, bool boot) {
    const bool eligible = directiveEligible(type);
    const bool resetWaits = eligible && boot && slot[SLOT_RESET].state == SL_PENDING;
    // One-shots: RESET, DCDC off, AWAKE, SIM, DCDC on (only while the probe's block says READY; else skipped,
    // so the rest of this window's priorities still run).
    static const uint8_t order[] = {SLOT_RESET, SLOT_DCDC, SLOT_AWAKE, SLOT_SIM, SLOT_DCDC};
    int pending = -1;
    for (uint8_t k = 0; eligible && !resetWaits && pending < 0 && k < sizeof order; ++k) {
      const uint8_t i = order[k];
      if (slot[i].state != SL_PENDING) continue;
      if (i == SLOT_DCDC && (dcdcSlotOn() ? k == 1 || !dcdcSendable() : k != 1)) continue;
      pending = i;
    }
    lastReplySleep = false;
    if (pending >= 0) {
      sendSlot(uint8_t(pending), now);
    } else if (sleepMode && !resetWaits && !awakeOverride()) {
      act.len = uint8_t(link_encode_sleep(act.frame, pairedId, seq++, LINK_SLEEP_COMMAND));
      ++stats.sleeps;
      lastReplySleep = true;
      if (dcdc.phase != DP_NONE) dcdc.slept = true;  // its SNIFF close is ours, not a failure
    } else if (!resetWaits && offerWanted()) {
      offer();
    } else if (eligible && !resetWaits && pushWanted()) {
      push();
    } else {
      // Reply flags only to a frame whose probe accepts the 3-byte body (LINK_F_RFLAGS;
      // protocol 1 probes never set it). probe.flags are those of the frame answered.
      uint8_t rflags = 0;
      if (probe.flags & LINK_F_RFLAGS) {
        if (service) rflags |= LINK_R_SERVICE;
        if (cfg.directives && !probe.tailKnown && !probe.oldKnown && probe.queries < QUERY_MAX) {
          rflags |= LINK_R_QUERY;
          ++probe.queries; ++stats.queries;
        }
        if (rxqWanted(now)) { rflags |= LINK_R_RXQ; ++stats.rxqPolls; ++cur.polls; }  // protocol 5
      }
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
    lastReplySleep = false;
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
  //                       a HELLO of a restarted probe (see feed()), or the first frame after
  //                       READY dropped (a trial lasts up to 120 s, a rollback through three
  //                       of them about 6 minutes).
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
