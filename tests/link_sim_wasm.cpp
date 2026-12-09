// Co-simulation of the real probe core (firmware/probe_cc1310/common/probe_core.c, linked as
// C99) and the real station logic (firmware/station/StationLink.h) over a simulated
// half-duplex 433 MHz channel. Driven by tests/verify_link_sim.py.
//
// Model. All times are true simulated microseconds (64 bit); each side only sees its own
// 32-bit microsecond counter, base + t * (1 + drift), so the wrap and crystal drift are
// exercised.
//  - Channel: a frame occupies the air from its first preamble bit for link_airtime_us(L).
//    A receiver gets it only if it was listening from at most P_PREAMBLE_MIN after the
//    frame started until its sync word ended, was not already receiving another frame and
//    was not transmitting. Another transmission overlapping the frame (a collision), a
//    sender that stopped mid-frame, or a random loss (P_LOSS) corrupts it. A random loss
//    is either a missed sync word or a frame with a bad CRC.
//  - Probe platform, as app/main.c: TX start-up delay from sleep / with the radio on, TX->RX
//    turnaround, RX windows with the "sync word before the window ends" rule (a reply window
//    is measured from the TX end, so the turnaround is spent inside it), bad or foreign
//    frames dropped by the platform with the window re-opened (>= 400 us left, at most 4
//    times), contact edges with interrupt latency (seen only while the action arms the
//    input; probe_event_t carries the first and the last edge since the previous event),
//    arming the input (BOOT, contact_irq false -> true) with the contact already closed
//    reported as an edge at the arm time, which ends an abortable action before it starts
//    (contact_arm() in main.c), flash with NOR rules, erase/program time and the address
//    guards of main.c, and the bootloader (pimg_select_boot, rejected / trial bits) on
//    every reset. An image whose build id starts with "deaf" (receiver broken), "mute"
//    (radio broken) or "txbr" (transmitter broken, receiver working) models a bad update
//    that must never confirm. Build options of an image by its build id as well: "t060" a
//    deferred trial confirmation (T = 60 s), "n150" a never-confirm trial (E = 150 s);
//    probe_hello_default() sets the boot HELLO phase for every image.
//  - Station platform, as station.ino and StationRadio (Cc1101Packet.h): sync() on a sync
//    word, every packet fed with its own end time a processing delay after its end, a reply
//    dropped (txDone()) if the radio task decides it after Action::replyBy and otherwise
//    started a fixed turnaround after the probe frame end, txDone() at the end of our own
//    frame, poll() at nextDeadline() (>= 20 us, at least every 10 ms) with jitter, WAKE
//    start-up delay plus a synthesizer calibration before a WAKE every 30 s while unlinked,
//    the linked recalibration deferred to Cc1101::CAL_DEFER_US (10 ms) after an ACK to a
//    quiet heartbeat (at most every Cc1101::CAL_LINKED_US, skipped if a sync word arrived
//    since, a packet is arriving, we transmit or a WAKE is due; both are the defaults of
//    parameters), a deaf RX restart (FIFO flush) when the link drops, NVS for pairing and
//    latency, bundle kept across power loss (the update must be re-armed).
//  - Station loop() (station.ino) every P_ST_LOOP: the service flag of the previous pass goes
//    to the link (setService), then StationService::Policy (ServicePolicy.h) sees the link
//    counters: boot window, service gesture (Stats::serviceHolds), 10-minute idle timer reset
//    by web requests (station_request()). Phase and flag are logged on every change.
//  - Outputs: MachineOutputs::levels(enable, contact) with enable = Policy::outputsEnabled(
//    READY, radio alive, guard running, no flash write), logged on every change.
//  - Probe LED: the led_on level of every action (it holds through the action, sleeps too),
//    logged on every change; off while the probe is not running an image.
//  - Optional protocol 1 probe (P_PROBE_PROTO1): the platform clears LINK_F_RFLAGS and reports
//    protocol 1 in HELLO in every frame it sends, and an ACK whose body is not exactly 2 bytes
//    is rejected as protocol 1 decoding did (the core sees no reply), so an older probe image
//    can be run against the new station.
//  - The probe's 32-bit clock is the core's time base (RTC, LF clock): its P_PROBE_PPB scales
//    every sleep. TX start-up, air time and RX windows are true time (the radio timer runs
//    from the 24 MHz crystal), so a calibrated RC LF clock (+-500 ppm) is modelled by
//    P_PROBE_PPB alone.
//  - Optional interferer: a foreign probe sending heartbeats (collisions, foreign frames).
//  - Protocol 4 (remote parameters and directives): the station's desired set lives in a
//    modelled NVS blob (written on every operator change, restored at power-up). Optional
//    faults: a protocol 3 probe image (P_PROBE_PROTO3: no status tail, protocol 3 in HELLO,
//    DIRECTIVE dropped, LINK_R_QUERY ignored), a probe that cannot receive while a station
//    set is in force (P_PROBE_DEAF_WITH_CFG), one that resets (watchdog, reason 1) a while
//    after a station set took effect (P_PROBE_RESET_WITH_CFG), station transmissions lost in
//    an interval (P_ST_MUTE_T0..T1), station receptions lost in an interval (P_ST_DEAF_T0..T1),
//    extra loss of the probe's frames at the station (P_ST1_LOSS) and a second paired station
//    (P_ST2: its own Link, NVS-less, hears the probe and the first station with P_ST2_LOSS and
//    replies P_ST2_REPLY after the probe frame; its WAKEs are dropped; the first station hears
//    its frames too).
//    Reset reasons as SysCtrlResetSourceGet(): power-on 0, watchdog 1, system reset 6.
//  - Protocol 5 (link metrics): the probe platform reports per RX action the sync words found, the
//    entries rejected for their CRC and their RSSI (probe_event_t rx_sync, rx_bad, rx_bad_rssi); the
//    station polls the RX quality block every P_ST_RXQ_S seconds (0: a protocol 4 station; never with
//    P_ST_OLD); a late reply is reported with replyDropped(). Faults: P_DOWN_BAD (a station frame
//    reaching the probe has its sync word found and a bad CRC: the version 14 bench fault) and
//    P_PROBE_PROTO4 (a protocol 4 image: no LINK_P_RXQ, no block, LINK_R_RXQ ignored).
#include "probe_core.h"
#include "StationLink.h"
#include "Cc1101Packet.h"  // the station's recalibration policy constants
#include "MachineOutputs.h"
#include "ServicePolicy.h"

extern "C" {
void *memset(void *d, int v, size_t n) { unsigned char *p = (unsigned char *)d; while (n--) *p++ = (unsigned char)v; return d; }
void *memcpy(void *d, const void *s, size_t n) {
  unsigned char *p = (unsigned char *)d; const unsigned char *q = (const unsigned char *)s;
  while (n--) *p++ = *q++;
  return d;
}
void *memmove(void *d, const void *s, size_t n) {
  unsigned char *p = (unsigned char *)d; const unsigned char *q = (const unsigned char *)s;
  if (p < q) while (n--) *p++ = *q++; else { p += n; q += n; while (n--) *--p = *--q; }
  return d;
}
}

namespace {
typedef uint64_t T;
constexpr T NEVER = ~0ull;
constexpr uint32_t SYNC_US = (LINK_PREAMBLE_BYTES + LINK_SYNC_BYTES) * LINK_US_PER_BYTE;  // 1280 us

// Parameter indices are mirrored in verify_link_sim.py (P).
enum Param {
  P_SEED, P_LOSS, P_PROBE_BASE, P_STATION_BASE, P_PROBE_PPB, P_STATION_PPB,
  P_LEAD_COLD, P_LEAD_HOT, P_RX_LEAD, P_PROBE_TURN, P_IRQ_LAT, P_PREAMBLE_MIN,
  P_REOPEN_MIN, P_REOPEN_MAX, P_REOPEN_US,
  P_ST_FEED, P_ST_REPLY, P_ST_WAKE, P_ST_CAL, P_ST_TURN, P_ST_JITTER,
  P_ERASE_US, P_BOOT_US, P_PROBE_ID, P_RSSI_PROBE, P_RSSI_STATION, P_INTF_PERIOD, P_INTF_ID,
  P_ST_CAL_LINKED, P_ST_CAL_DEFER,  // linked recalibration: minimum interval, delay after the ACK
  P_ST_LOOP,                        // station loop() period (us, station clock)
  P_PROBE_PROTO1,                   // 1: the probe behaves like a protocol 1 image (see the header)
  P_PROBE_PROTO3,                   // 1: the probe behaves like a protocol 3 image (see the header)
  P_PROBE_DEAF_WITH_CFG,            // 1: the probe receives nothing while a station set is in force
  P_PROBE_RESET_WITH_CFG,           // ms after a station set took effect: watchdog reset (0 = off)
  P_ST_MUTE_T0, P_ST_MUTE_T1,       // station transmissions starting in [T0, T1) (true us) are lost
  P_ST1_LOSS,                       // the station misses a probe frame (x / 65536)
  P_ST2, P_ST2_LOSS, P_ST2_REPLY,   // second paired station: on, its misses (x / 65536), reply delay (us)
  P_ST_OLD,                         // 1: the station behaves like protocol 3 (Config::directives false)
  P_ST_DEAF_T0, P_ST_DEAF_T1,       // frames starting in [T0, T1) (true us) are lost at the station
  // Protocol 5 (link metrics):
  P_DOWN_BAD,                       // a station frame reaching the probe: sync found, CRC bad (x / 65536)
  P_PROBE_PROTO4,                   // 1: the probe behaves like a protocol 4 image (no RX quality block)
  P_ST_RXQ_S,                       // the station's RX quality poll period in s (0: a protocol 4 station)
  // Protocol 6 (station-commanded DC/DC):
  P_DCDC,                           // 1: the probe image has the remote DC/DC controller (the model below)
  P_DCDC_AT_S,                      // its earliest switch-on, s of uptime
  P_DCDC_FAULT,                     // 1: reset (VDDR loss, SRAM kept) P_DCDC_FAULT_MS after on; 2: vdds revert; 3: rf revert
  P_DCDC_FAULT_MS,
  P_ST_DCDC_OFF,                    // 1: the station behaves like protocol 5 (Config::dcdc false)
  P_COUNT
};
uint32_t param[P_COUNT];

enum Node : uint8_t { PROBE = 0, STATION = 1, INTF = 2, STATION2 = 3 };
enum EvType : uint8_t { E_PROBE, E_PROBE_CONTACT, E_PROBE_BOOT, E_EDGE, E_SYNC, E_FRAME_END, E_TX_END, E_ST_FEED,
                        E_ST_POLL, E_INTF, E_ST_LOOP, E_PROBE_CRASH, E_ST2_FEED, E_ST2_TX_END, E_DCDC_FAULT };
enum ProbeEnd : uint32_t { PK_WAKE, PK_TX_END, PK_WIN_END };
// Log records, layout mirrored in verify_link_sim.py (REC).
enum RecKind : uint32_t { R_TX = 1, R_RX, R_OUT, R_MODE, R_BOOT, R_REBOOT, R_EDGE, R_OTA, R_PAIR, R_POWER, R_CUT,
                         R_SVC, R_LED, R_TAIL, R_DCDC };
struct Rec { uint64_t t; uint32_t kind, a, b, c; uint8_t d[8]; };
static_assert(sizeof(Rec) == 32, "Rec layout is mirrored in verify_link_sim.py");

struct Tx {             // one transmission on the channel
  T start, sync, end, cut;  // cut: sender stopped (power loss, contact abort) at this time
  uint8_t from, len;        // len = f[0] + 1
  uint8_t f[LINK_FRAME_MAX];
};
struct Event { T t; uint32_t order; uint8_t type; uint32_t a, b; };

constexpr int NTX = 128, NEV = 1024, LOG_MAX = 200000;
Tx txs[NTX];
uint32_t ntx;
Event evq[NEV];
int nev;
uint32_t ev_order;
Rec logbuf[LOG_MAX];
int nlog;
bool log_full;
T now_t;
uint64_t rng_state;
bool contact_level;

struct Clock { uint32_t base; int32_t ppb; };
Clock pclk, sclk;

uint32_t local(const Clock &c, T t) { return c.base + (uint32_t)(t + (uint64_t)((int64_t)t * c.ppb / 1000000000)); }
// Smallest true time >= t whose local time is at least d us after local(t).
T after_local(const Clock &c, T t, uint32_t d) {
  T dt = (T)((int64_t)d * 1000000000 / (1000000000 + (int64_t)c.ppb));
  while ((int32_t)(local(c, t + dt) - local(c, t)) < (int32_t)d) ++dt;
  return t + dt;
}
uint32_t plocal(T t) { return local(pclk, t); }
uint32_t slocal(T t) { return local(sclk, t); }
// millis() of the station: the same (64-bit) microsecond count / 1000, wrapping at 2^32 ms.
uint32_t smillis(T t) {
  return (uint32_t)(((uint64_t)sclk.base + t + (uint64_t)((int64_t)t * sclk.ppb / 1000000000)) / 1000u);
}

uint32_t rnd() {
  rng_state ^= rng_state >> 12; rng_state ^= rng_state << 25; rng_state ^= rng_state >> 27;
  return (uint32_t)((rng_state * 2685821657736338717ull) >> 32);
}
T later(T a, T b) { return a > b ? a : b; }

void rec(T t, uint32_t kind, uint32_t a, uint32_t b = 0, uint32_t c = 0, const uint8_t *d = nullptr) {
  if (nlog >= LOG_MAX) { log_full = true; return; }
  Rec &r = logbuf[nlog++];
  r.t = t; r.kind = kind; r.a = a; r.b = b; r.c = c;
  for (int i = 0; i < 8; ++i) r.d[i] = d ? d[i] : 0;
}

void push(T t, uint8_t type, uint32_t a = 0, uint32_t b = 0) {
  if (nev >= NEV) { log_full = true; return; }
  evq[nev++] = {t, ev_order++, type, a, b};
}
bool pop(T until, Event &e) {
  int best = -1;
  for (int i = 0; i < nev; ++i)
    if (evq[i].t <= until && (best < 0 || evq[i].t < evq[best].t || (evq[i].t == evq[best].t && evq[i].order < evq[best].order)))
      best = i;
  if (best < 0) return false;
  e = evq[best];
  evq[best] = evq[--nev];
  return true;
}

Tx &tx_of(uint32_t id) { return txs[id % NTX]; }
T tx_stop(const Tx &x) { return x.cut < x.end ? x.cut : x.end; }

// Another transmission (not from the receiver) overlapping frame id: a collision.
bool collided(uint32_t id, uint8_t receiver) {
  const Tx &x = tx_of(id);
  const uint32_t first = ntx > NTX ? ntx - NTX : 0;
  for (uint32_t j = first; j < ntx; ++j) {
    if (j == id) continue;
    const Tx &y = tx_of(j);
    if (y.from == receiver || y.from == x.from) continue;
    if (y.start < x.end && tx_stop(y) > x.start && y.cut > y.start) return true;
  }
  return false;
}

uint32_t transmit(uint8_t from, T start, const uint8_t *f, uint32_t n);

// ---- Probe -------------------------------------------------------------------------------
enum RadioMode : uint8_t { RADIO_OK = 0, RADIO_DEAF = 1, RADIO_MUTE = 2, RADIO_TXBR = 3 };
bool radio_rx_ok(uint8_t m) { return m == RADIO_OK || m == RADIO_TXBR; }
bool radio_tx_ok(uint8_t m) { return m == RADIO_OK || m == RADIO_DEAF; }
struct ProbeSim {
  bool powered, alive;      // alive: an application image runs (not booting, not dead)
  uint8_t radio;            // RadioMode of the running image
  probe_core_t core;
  probe_config_t cfg;
  probe_platform_t plat;
  probe_identity_t ident;
  uint32_t gen, boot_gen;   // stale-event filters: current action, current boot
  T issue;                  // start of the current action (after flash busy time)
  bool contact_pending;     // a contact abort is scheduled for the current action
  int64_t tx;               // transmission of the current action, -1 none
  T listen_from, listen_until, win_end;
  int64_t rx_lock; bool rx_bad;
  uint32_t reopen;
  bool radio_off;           // radio powered down by the last action (cold TX start)
  T last_tx_start;
  bool armed;               // contact input armed (pull-up + edge interrupt)
  bool edge_seen; T edge_first_t, edge_t;  // edges since the last event: first and last
  bool edge_at_arm;         // ... and the first one is the arm edge (main.c edge_at_arm)
  T busy; bool reboot_req;
  uint8_t last_mode, last_flags;
  bool led;                 // LED level (action led_on)
  uint8_t rxbuf[LINK_FRAME_MAX]; uint8_t rxlen;
  uint32_t boots, core_reboots, nor_violations, bad_ops, erases, programs, dead;
  uint32_t proto1_rejects;  // P_PROBE_PROTO1: ACKs with reply flags the old decoder rejected
  uint8_t next_reason;      // reset reason of the next boot (power-on 0, watchdog 1, system reset 6)
  uint16_t cfg_seen;        // P_PROBE_RESET_WITH_CFG: the station set whose reset is scheduled
  uint32_t crashes;         // P_PROBE_RESET_WITH_CFG resets
  uint32_t dropped_dirs;    // P_PROBE_PROTO1/3: DIRECTIVE frames the old image dropped
  // Receiver counts of the current RX action (main.c do_radio(): sync words found, entries rejected
  // for their CRC), for the core's RX events; and those of the last RX event, for the test.
  uint32_t win_sync, win_bad;
  uint8_t ev_bad, ev_sync; int8_t ev_bad_rssi;
  uint32_t down_bad;        // P_DOWN_BAD: station frames corrupted at the probe
} P;
uint8_t flash[PIMG_FLASH_SIZE];
uint32_t hello_default_us;  // probe_config_t.boot_hello_us of every image (probe_hello_default)

int f_erase(void *, uint32_t addr) {
  ++P.erases;
  P.busy += param[P_ERASE_US];
  const uint32_t other = pimg_slot_base(pimg_other_slot(P.ident.running_slot));
  if ((addr & (PIMG_SECTOR_SIZE - 1)) || addr < other || addr >= other + PIMG_SLOT_SIZE) { ++P.bad_ops; return -1; }
  memset(flash + addr, 0xFF, PIMG_SECTOR_SIZE);
  return 0;
}
int f_program(void *, uint32_t addr, const uint8_t *d, uint32_t n) {
  ++P.programs;
  const uint32_t own = pimg_slot_base(P.ident.running_slot), other = pimg_slot_base(pimg_other_slot(P.ident.running_slot));
  const bool in_other = addr >= other && n <= PIMG_SLOT_SIZE && addr - other <= PIMG_SLOT_SIZE - n;
  const bool in_state = addr >= own + PIMG_OFF_SEQ && addr + n <= own + PIMG_OFF_REJECTED + 4u;
  if (!in_other && !in_state) { ++P.bad_ops; return -1; }
  P.busy += 10 + n / 4 * 9;  // CC13x0: roughly 9 us per 32-bit word
  for (uint32_t i = 0; i < n; ++i) {
    if (d[i] & ~flash[addr + i]) ++P.nor_violations;
    flash[addr + i] &= d[i];
  }
  return 0;
}
uint16_t f_battery(void *) { return 3000; }
void f_reboot(void *) { P.reboot_req = true; }

// ---- Probe: the remote DC/DC controller (P_DCDC), the hook contract of app/main.c ---------------------------
// The gate at every boot (default deny: an attempt left open, a reset source other than power-on, pin/watchdog
// or system reset, a failure record), RAM journal words that survive resets but not a power-on, the DCDC
// directive (off applied in every state; on taken only armed, from P_DCDC_AT_S, 10 s after a switch, not a trial,
// with the core idle), the switch at the next quiet reply step (a SLEEP action), the reverts (lease, 5 s without
// a reply, sniff unless keep) and the faults (P_DCDC_FAULT), the DC/DC block and its reports.
enum PdState : uint8_t { PD_ARMED, PD_REQ, PD_ON, PD_REFUSED };
struct ProbeDcdc {
  uint8_t st, att, req_id, req_keep, close, refusal, src, bflags;  // bflags: OPEN_AT_BOOT | REC of this boot
  uint16_t lease, req_lease, last_on_s;
  bool keep, switched;
  T step_t, boot_t, on_t, lease_t, req_t, switch_t, reply_t, rep_t;
  uint16_t replies;
  bool jnl_open, jnl_rec;   // the journal words: an attempt open, a failure record (kept across resets)
  uint8_t jnl_rec_ref;
  uint32_t major, minor, gen;
  uint32_t ons, offs, refusals, crashes, dirs;
} PD;
uint64_t pd_at_us() { return (uint64_t)param[P_DCDC_AT_S] * 1000000u; }
uint8_t pd_wait(T t) {
  if (t - PD.boot_t < pd_at_us()) return LINK_DCW_UPTIME;
  if (probe_trial(&P.core)) return LINK_DCW_TRIAL;
  const probe_mode_t m = probe_mode(&P.core);
  if (m != PROBE_MODE_ACTIVE && m != PROBE_MODE_OTA) return LINK_DCW_MODE;
  if (m == PROBE_MODE_OTA) return LINK_DCW_OTA;
  if (PD.switched && t - PD.switch_t < 10000000u) return LINK_DCW_GAP;
  return 0u;
}
void pd_close(T t, uint8_t why) {
  const bool fail = why == LINK_DCO_VDDS || why == LINK_DCO_RF;
  PD.close = why; PD.last_on_s = (uint16_t)((t - PD.on_t) / 1000000u); PD.jnl_open = false;
  PD.switch_t = t; PD.switched = true; ++PD.offs;
  if (fail) { PD.st = PD_REFUSED; PD.refusal = why == LINK_DCO_VDDS ? LINK_DCR_VDDS : LINK_DCR_RF; PD.jnl_rec = true; PD.jnl_rec_ref = PD.refusal; }
  else PD.st = PD_ARMED;
}
void pd_on(T t) {
  PD.st = PD_ON; PD.att = PD.req_id; PD.lease = PD.req_lease; PD.keep = PD.req_keep != 0;
  PD.on_t = PD.lease_t = PD.switch_t = t; PD.switched = true; PD.jnl_open = true; ++PD.ons;
  if (param[P_DCDC_FAULT]) push(t + (T)param[P_DCDC_FAULT_MS] * 1000u, E_DCDC_FAULT, ++PD.gen, P.boot_gen);
}
uint8_t pd_dcdc(void *, uint8_t id, const uint8_t *a, uint8_t n, uint8_t busy, uint8_t *det) {
  const T t = PD.step_t;
  const uint8_t mode = a[0];
  const uint16_t lease = n >= 3u ? link_get16(a + 1) : 0u;
  const uint8_t flags = n >= 4u ? a[3] : 0u;
  ++PD.dirs;
  *det = 0;
  if (mode > 1u) return LINK_DR_RANGE;
  if (mode == 0u) {
    if (PD.st == PD_ON) pd_close(t, LINK_DCO_STATION);
    else if (PD.st == PD_REQ) PD.st = PD_ARMED;
    return LINK_DR_APPLIED;
  }
  if (n < LINK_DCDC_ARGS) return LINK_DR_FORMAT;
  if (lease > LINK_DCDC_LEASE_MAX_S) { *det = 1; return LINK_DR_RANGE; }
  if (flags & ~LINK_DCDC_F_KEEP) { *det = 3; return LINK_DR_RANGE; }
  if (PD.st == PD_REFUSED) { *det = PD.refusal; ++PD.refusals; return LINK_DR_REFUSED; }
  if (busy) { *det = busy; return LINK_DR_BUSY; }
  if (PD.st == PD_ON) { PD.att = id; PD.lease = lease; PD.keep = flags & 1u; PD.lease_t = t; return LINK_DR_ACCEPTED; }
  if (PD.st != PD_REQ && (*det = pd_wait(t)) != 0u) return LINK_DR_BUSY;
  PD.st = PD_REQ; PD.req_id = id; PD.req_lease = lease; PD.req_keep = flags & 1u; PD.req_t = t;
  return LINK_DR_ACCEPTED;
}
void pd_block(void *, link_dcdc_t *d) {
  const T t = PD.step_t;
  memset(d, 0, sizeof *d);
  d->close = PD.close; d->attempt = PD.att; d->flags = PD.bflags; d->on_s = PD.last_on_s;
  const T at = PD.boot_t + pd_at_us();
  if (t < at) { const T l = (at - t + 999999u) / 1000000u; d->left = l > 255u ? 255u : (uint8_t)l; }
  switch (PD.st) {
    case PD_REFUSED: d->state = LINK_DCS_REFUSED; d->refusal = PD.refusal; d->src = PD.src; break;
    case PD_ON:
      d->state = LINK_DCS_ON; d->flags |= (PD.keep ? LINK_DCB_KEEP : 0u) | (PD.lease ? LINK_DCB_LEASE : 0u);
      d->on_s = (uint16_t)((t - PD.on_t) / 1000000u);
      break;
    case PD_REQ: d->state = LINK_DCS_PENDING; d->attempt = PD.req_id; break;
    default: d->wait = pd_wait(t); d->state = d->wait ? LINK_DCS_WAIT : LINK_DCS_READY; break;
  }
}
// After every core step (main.c dcdc_poll()): replies, the reverts while on, the switch of an accepted on at a
// quiet reply step (or its lapse after 2 s), the block report (at once for the state class, the close, the
// refusal and the attempt; at most every 10 s for a WAIT/READY flip).
void pd_poll(T t, const probe_action_t *a) {
  if (!param[P_DCDC] || !P.alive) return;
  const uint16_t ok = probe_rxq(&P.core)->ok;
  const bool reply = ok != PD.replies;
  PD.replies = ok;
  if (reply) PD.reply_t = t;
  const probe_mode_t m = probe_mode(&P.core);
  if (PD.st == PD_ON) {
    T from = PD.reply_t > PD.on_t ? PD.reply_t : PD.on_t;
    if (m == PROBE_MODE_SNIFF && !PD.keep) pd_close(t, LINK_DCO_SNIFF);
    else if (m != PROBE_MODE_SNIFF && t - from >= 5000000u) pd_close(t, LINK_DCO_LINK);
    else if (PD.lease && t - PD.lease_t >= (T)PD.lease * 1000000u) pd_close(t, LINK_DCO_LEASE);
  } else if (PD.st == PD_REQ) {
    if (t - PD.req_t >= 2000000u) PD.st = PD_ARMED;
    else if (reply && a->kind == PROBE_ACT_SLEEP && !pd_wait(t)) pd_on(t);
  }
  link_dcdc_t d;
  PD.step_t = t;
  pd_block(nullptr, &d);
  const uint32_t major = (d.state == LINK_DCS_READY ? LINK_DCS_WAIT : d.state) | (uint32_t)d.close << 4 | (uint32_t)d.refusal << 8 |
                         (uint32_t)d.attempt << 12;
  // WAIT/mode (a closure, its release, sniff) is transient: no report of its own.
  const uint32_t minor = d.state == LINK_DCS_WAIT && d.wait == LINK_DCW_MODE ? PD.minor : d.state | (uint32_t)d.wait << 4;
  if (major == PD.major && (minor == PD.minor || (PD.rep_t && t - PD.rep_t < 10000000u))) return;
  PD.major = major; PD.minor = minor; PD.rep_t = t;
  probe_report(&P.core);
}
// The boot gate (main.c dcdc_boot()): power-on 0, pin/watchdog 1 and system reset 6 pass unless an attempt was
// left open or a failure record is there; anything else refuses (and writes the record).
void pd_boot(T t, uint8_t reason) {
  PD.st = PD_ARMED; PD.att = PD.close = PD.refusal = PD.src = PD.bflags = 0; PD.last_on_s = 0; PD.switched = false;
  PD.boot_t = PD.reply_t = t; PD.replies = 0; PD.major = PD.minor = 0xFFFFFFFFu; PD.rep_t = 0;
  const bool src_ok = reason == 0u || reason == 1u || reason == 6u;
  if (!src_ok || PD.jnl_open) {
    PD.st = PD_REFUSED; PD.refusal = !src_ok ? LINK_DCR_SRC : LINK_DCR_OPEN; PD.src = reason;
    if (PD.jnl_open) PD.bflags |= LINK_DCB_OPEN_AT_BOOT;
    PD.jnl_open = false; PD.jnl_rec = true; PD.jnl_rec_ref = PD.refusal;
  } else if (PD.jnl_rec) {
    PD.st = PD_REFUSED; PD.refusal = PD.jnl_rec_ref; PD.bflags |= LINK_DCB_REC;
  }
}

void probe_log_mode(T t) {
  const uint8_t mode = (uint8_t)probe_mode(&P.core);
  const uint8_t fl = (uint8_t)(probe_linked(&P.core) | probe_trial(&P.core) << 1);
  if (mode == P.last_mode && fl == P.last_flags) return;
  P.last_mode = mode; P.last_flags = fl;
  rec(t, R_MODE, mode | (uint32_t)fl << 8, probe_trig_count(&P.core));
}

void probe_radio_idle() { P.listen_from = P.listen_until = 0; P.rx_lock = -1; }

void probe_led(T t, bool on) {
  if (on == P.led) return;
  P.led = on;
  rec(t, R_LED, on);
}

void probe_start(T t0, const probe_action_t *a);

void probe_event(T t, probe_ev_kind_t kind, bool frame) {
  probe_event_t ev;
  memset(&ev, 0, sizeof ev);
  const bool armed = kind == PROBE_EV_BOOT || P.core.act.contact_irq;
  ev.kind = kind; ev.now_us = plocal(t);
  ev.contact_closed = armed && contact_level;
  ev.edge_seen = P.edge_seen; ev.edge_us = plocal(P.edge_t); ev.edge_first_us = plocal(P.edge_first_t);
  ev.edge_at_arm = P.edge_seen && P.edge_at_arm;
  P.edge_seen = P.edge_at_arm = false;
  ev.tx_start_us = plocal(P.last_tx_start);
  ev.rssi = (int8_t)LINK_RSSI_NONE;
  if (frame) { ev.rx = P.rxbuf; ev.rx_len = P.rxlen; ev.rssi = (int8_t)param[P_RSSI_PROBE]; }
  ev.rx_bad_rssi = (int8_t)LINK_RSSI_NONE;
  if (kind == PROBE_EV_RX_FRAME || kind == PROBE_EV_RX_TIMEOUT) {  // make_event(): the RX action's counts
    ev.rx_bad = (uint8_t)(P.win_bad > 0xFFu ? 0xFFu : P.win_bad);
    ev.rx_sync = (uint8_t)(P.win_sync > 0xFFu ? 0xFFu : P.win_sync);
    if (P.win_bad) ev.rx_bad_rssi = (int8_t)param[P_RSSI_PROBE];
    P.ev_bad = ev.rx_bad; P.ev_sync = ev.rx_sync; P.ev_bad_rssi = ev.rx_bad_rssi;
  }
  probe_radio_idle();
  P.busy = 0;
  PD.step_t = t;  // the DC/DC hooks inside the step
  const probe_action_t *a = probe_step(&P.core, &ev);
  probe_log_mode(t);
  pd_poll(t, a);
  // P_PROBE_RESET_WITH_CFG: a station set that makes the probe reset a while after it took effect.
  const uint16_t id = probe_cfg_id(&P.core);
  if (param[P_PROBE_RESET_WITH_CFG] && id && id != P.cfg_seen)
    push(t + (T)param[P_PROBE_RESET_WITH_CFG] * 1000u, E_PROBE_CRASH, P.boot_gen);
  P.cfg_seen = id;
  if (P.reboot_req) {  // SysCtrlSystemReset(): through the bootloader again
    P.reboot_req = false; P.alive = false; ++P.gen; ++P.core_reboots;
    P.next_reason = 6;  // RSTSRC_SYSRESET
    rec(t, R_REBOOT, 0);
    probe_led(t, false);
    push(t + P.busy + param[P_BOOT_US], E_PROBE_BOOT, ++P.boot_gen);
    return;
  }
  probe_start(t + P.busy, a);
}

// main.c contact_arm(true): a contact that already reads closed once the pull-up has
// settled counts as an edge at the arm time (probe_core.h, edge_seen, edge_at_arm).
void probe_arm_edge(T t) {
  P.edge_seen = P.edge_at_arm = true; P.edge_first_t = P.edge_t = t;
  rec(t, R_EDGE, 2u | (uint32_t)contact_level);  // b1: synthetic edge on arming
}

void probe_start(T t0, const probe_action_t *a) {
  ++P.gen;
  probe_led(t0, a->led_on);  // execute(): the LED is set first and holds through the action
  P.issue = t0; P.contact_pending = false; P.tx = -1; P.reopen = 0;
  const bool arming = a->contact_irq && !P.armed;
  P.armed = a->contact_irq;
  if (arming && contact_level) {
    probe_arm_edge(t0);
    if (a->kind == PROBE_ACT_SLEEP || a->abort_on_contact) {
      // do_radio() / do_sleep() see the pending edge before the radio starts: CONTACT at once.
      P.contact_pending = true;
      push(t0, E_PROBE_CONTACT, P.gen);
      return;
    }
  }
  const bool cold = P.radio_off;
  P.win_sync = P.win_bad = 0;  // do_radio(): the counts of this action
  if (a->kind == PROBE_ACT_SLEEP) {
    P.radio_off = true;
    const int32_t d = (int32_t)(a->wake_at_us - plocal(t0));
    push(d > 0 ? after_local(pclk, t0, (uint32_t)d) : t0, E_PROBE, P.gen, PK_WAKE);
  } else if (a->kind == PROBE_ACT_TX) {
    P.radio_off = false;
    const T ts = t0 + param[cold ? P_LEAD_COLD : P_LEAD_HOT];
    uint8_t f[LINK_FRAME_MAX];
    memcpy(f, a->tx, a->tx_len);
    uint32_t n = a->tx_len;
    const bool old = param[P_PROBE_PROTO1] || param[P_PROBE_PROTO3];
    if (old && n > 7u) {  // what a protocol 1 / 3 image sends: no status tail (nor block), its protocol in HELLO
      const uint32_t min_body = f[1] == LINK_T_HELLO ? LINK_BODY_HELLO : f[1] == LINK_T_HEARTBEAT ? LINK_BODY_HEARTBEAT : 0u;
      if (min_body && f[0] >= LINK_HEADER_LEN + min_body + LINK_TAIL_LEN + LINK_CRC_LEN) {
        f[0] = (uint8_t)(LINK_HEADER_LEN + min_body + LINK_CRC_LEN);
        n = f[0] + 1u;
      }
      if (param[P_PROBE_PROTO1]) f[7] &= (uint8_t)~LINK_F_RFLAGS;
      if (f[1] == LINK_T_HELLO && n > 17u) f[17] = param[P_PROBE_PROTO1] ? 1u : 3u;
      const uint16_t crc = link_crc16(f, f[0] - 1u);
      f[f[0] - 1u] = (uint8_t)(crc >> 8); f[f[0]] = (uint8_t)crc;
    } else if (param[P_PROBE_PROTO4] && n > 7u) {  // a protocol 4 image: the tail without LINK_P_RXQ, no block
      const uint32_t min_body = f[1] == LINK_T_HELLO ? LINK_BODY_HELLO : f[1] == LINK_T_HEARTBEAT ? LINK_BODY_HEARTBEAT : 0u;
      const uint32_t tailed = LINK_HEADER_LEN + min_body + LINK_TAIL_LEN + LINK_CRC_LEN;
      if (min_body && f[0] >= tailed) {
        f[0] = (uint8_t)tailed;
        n = f[0] + 1u;
        f[1 + LINK_HEADER_LEN + min_body + 4] &= (uint8_t)~(LINK_P_RXQ | LINK_P_DCDC);
      }
      if (f[1] == LINK_T_HELLO && n > 17u) f[17] = 4u;
      const uint16_t crc = link_crc16(f, f[0] - 1u);
      f[f[0] - 1u] = (uint8_t)(crc >> 8); f[f[0]] = (uint8_t)crc;
    }
    if (radio_tx_ok(P.radio)) P.tx = transmit(PROBE, ts, f, n);
    P.last_tx_start = ts;  // the core reads it only from TX_DONE / RX_* events
    push(ts + link_airtime_us(f[0]), E_PROBE, P.gen, PK_TX_END);
  } else {
    P.radio_off = false;
    P.listen_from = t0 + param[P_RX_LEAD];
    P.listen_until = P.win_end = P.listen_from + a->rx_window_us;
    push(P.listen_until, E_PROBE, P.gen, PK_WIN_END);
  }
}

void probe_boot(T t) {
  // Bootloader (bootloader/boot.c): validate, select, mark rejected, count the trial.
  bool valid[2]; pimg_header_t h[2];
  for (uint8_t s = 0; s < 2; ++s) {
    valid[s] = pimg_image_ok(flash + pimg_slot_base(s), s);
    pimg_parse(flash + pimg_slot_base(s), &h[s]);
  }
  const pimg_boot_t r = pimg_select_boot(valid, h);
  if (r.reject_slot < 2 && h[r.reject_slot].rejected == PIMG_ERASED)
    memset(flash + pimg_slot_base(r.reject_slot) + PIMG_OFF_REJECTED, 0, 4);
  uint32_t fw = 0;
  if (r.kind != PIMG_BOOT_NONE) fw = h[r.slot].fw_version;
  rec(t, R_BOOT, (uint32_t)r.kind | (uint32_t)r.slot << 8 | (uint32_t)r.reject_slot << 16, fw);
  ++P.boots;
  if (r.kind == PIMG_BOOT_NONE) { P.alive = false; ++P.dead; return; }  // SOS, then shutdown
  if (r.kind == PIMG_BOOT_TRIAL) {
    const uint32_t tr = h[r.slot].trial;
    uint32_t bit = 1u;
    while (bit < (1u << PIMG_MAX_TRIALS) && !(tr & bit)) bit <<= 1;
    uint8_t w[4]; link_put32(w, tr & ~bit);
    memcpy(flash + pimg_slot_base(r.slot) + PIMG_OFF_TRIAL, w, 4);
  }
  const uint8_t *id = flash + pimg_slot_base(r.slot) + PIMG_OFF_BUILD_ID;
  P.radio = (id[0] == 'd' && id[1] == 'e' && id[2] == 'a' && id[3] == 'f') ? RADIO_DEAF
          : (id[0] == 'm' && id[1] == 'u' && id[2] == 't' && id[3] == 'e') ? RADIO_MUTE
          : (id[0] == 't' && id[1] == 'x' && id[2] == 'b' && id[3] == 'r') ? RADIO_TXBR : RADIO_OK;
  P.ident.probe_id = param[P_PROBE_ID]; P.ident.running_slot = r.slot; P.ident.reset_reason = P.next_reason;
  P.cfg_seen = 0;
  probe_default_config(&P.cfg);
  // Build options of the image (app/main.c app_init() mapping), chosen by its build id: "t060" a
  // deferred trial (T = 60 s, expiry 180 s), "n150" a never-confirm trial (E = 150 s), both with the
  // 60 s closure bound; the boot HELLO phase of every image from probe_hello_default().
  P.cfg.boot_hello_us = hello_default_us;
  if (id[0] == 't' && id[1] == '0' && id[2] == '6' && id[3] == '0') {
    P.cfg.trial_defer_us = 60000000u; P.cfg.trial_confirm_us = 180000000u; P.cfg.trial_hold_us = 60000000u;
  } else if (id[0] == 'n' && id[1] == '1' && id[2] == '5' && id[3] == '0') {
    P.cfg.trial_defer_us = PROBE_TRIAL_NEVER; P.cfg.trial_confirm_us = 150000000u; P.cfg.trial_hold_us = 60000000u;
  }
  P.plat.ctx = nullptr; P.plat.flash = flash; P.plat.flash_erase = f_erase; P.plat.flash_program = f_program;
  P.plat.battery_mv = f_battery; P.plat.reboot = f_reboot;
  P.plat.dcdc = param[P_DCDC] ? pd_dcdc : nullptr;
  P.plat.dcdc_block = param[P_DCDC] ? pd_block : nullptr;
  if (param[P_DCDC]) pd_boot(t, P.next_reason);
  probe_init(&P.core, &P.cfg, &P.plat, &P.ident);
  P.alive = true; P.radio_off = true; P.edge_seen = P.edge_at_arm = false; P.last_mode = 0xFF;
  probe_radio_idle();
  P.armed = true;  // app_init() arms the input before the BOOT event
  if (contact_level) probe_arm_edge(t);
  probe_event(t, PROBE_EV_BOOT, false);
}

void probe_power(T t, bool on) {
  rec(t, R_POWER, PROBE | (uint32_t)on << 8);
  if (!on) {
    if (P.tx >= 0) { Tx &x = tx_of((uint32_t)P.tx); if (x.cut > t) { x.cut = t; rec(t, R_CUT, (uint32_t)P.tx); } }
    P.powered = P.alive = false; P.tx = -1; ++P.gen; ++P.boot_gen;
    probe_radio_idle();
    probe_led(t, false);
    return;
  }
  if (P.powered) return;
  P.powered = true;
  P.next_reason = 0;  // RSTSRC_PWR_ON
  PD.jnl_open = PD.jnl_rec = false;  // a battery pull loses SRAM: a cold journal
  push(t + param[P_BOOT_US], E_PROBE_BOOT, ++P.boot_gen);
}

// P_PROBE_RESET_WITH_CFG: the watchdog resets the probe (reason 1) while a station set is in force.
void probe_crash(T t) {
  if (!P.alive || !probe_cfg_id(&P.core)) return;
  if (P.tx >= 0) { Tx &x = tx_of((uint32_t)P.tx); if (x.cut > t) { x.cut = t; rec(t, R_CUT, (uint32_t)P.tx); } }
  P.alive = false; P.tx = -1; ++P.gen; ++P.crashes;
  P.next_reason = 1;  // RSTSRC_PIN_RESET: what a watchdog reset reports (main.c reset_name())
  probe_radio_idle();
  rec(t, R_REBOOT, 1);
  probe_led(t, false);
  push(t + param[P_BOOT_US], E_PROBE_BOOT, ++P.boot_gen);
}

bool probe_listening(const Tx &x) {
  return P.powered && P.alive && radio_rx_ok(P.radio) && P.rx_lock < 0 && P.listen_from < P.listen_until &&
         P.listen_from <= x.start + param[P_PREAMBLE_MIN] && x.sync <= P.listen_until &&
         !(param[P_PROBE_DEAF_WITH_CFG] && probe_cfg_id(&P.core));
}

// app/main.c rx_entry_take(): software CRC, station frame, our id or broadcast.
bool probe_accepts(const Tx &x) {
  const uint8_t *d = x.f;
  const uint8_t len = d[0];
  if (len < LINK_HEADER_LEN + LINK_CRC_LEN || len > LINK_MAX_LEN) return false;
  if (link_crc16(d, len - 1u) != (uint16_t)((d[len - 1u] << 8) | d[len])) return false;
  const uint32_t id = link_get32(d + 2);
  return !link_from_probe(d[1]) && (id == param[P_PROBE_ID] || id == LINK_BROADCAST_ID);
}

// ---- Station -------------------------------------------------------------------------------
struct StationSim {
  bool powered;
  StationLink::Link link;
  uint32_t gen, poll_gen;
  bool transmitting, tx_reply;
  int64_t tx;
  T rx_since, last_cal;
  int64_t rx_lock; bool rx_bad;
  bool nvs_paired; uint32_t nvs_id, nvs_latency, saved_gen;
  uint32_t out_bits;
  uint8_t ota_state, ota_status;
  uint32_t calibrations;
  uint32_t syncs;           // sync words detected (GDO0 rising edges in RX)
  bool cal_due; T cal_at; uint32_t cal_syncs;  // deferred linked recalibration
  uint32_t cal_scheduled, cal_skipped;
  bool was_linked, flush_due;
  uint32_t flushes, late_replies;
  StationService::Policy svc;  // loop(): Wi-Fi service policy
  uint32_t svc_log, requests;
  StationLink::DesiredConfig nvs_cfg;  // NVS "probe-cfg"/"desired", written on operator changes
  uint32_t saved_cfg;                  // link.cfgGeneration already written
  uint32_t muted;                      // P_ST_MUTE: transmissions lost
  StationLink::DcdcRecord nvs_dcdc;    // NVS "probe-dcdc"/"last" (written at every change here) and "boots"
  bool nvs_dcdc_set;
  uint32_t saved_dcdc, boots;
} S;
// Second paired station (P_ST2): only the link logic and a radio that hears the probe.
struct Station2Sim {
  StationLink::Link link;
  int64_t tx, rx_lock;
  bool transmitting, rx_bad;
} S2;
uint8_t bundle_mem[PBUNDLE_MAX_SIZE + 4096];
bool bundle_ok;
pbundle_info_t binfo;
uint8_t scratch[256];

uint32_t out_bits_now(T t) {
  if (!S.powered) return 4;  // PhotoMOS off: READY low, loop open
  const uint32_t now = slocal(t);
  // driveLocked(): radio task alive and output guard running are not modelled (true), and no
  // NVS write or bundle upload stalls the radio task here (flashBusy false).
  const bool enable = S.svc.outputsEnabled(S.link.ready(now), true, true, false);
  const auto o = MachineOutputs::levels(enable, S.link.contact(now));
  return (uint32_t)o.ready | (uint32_t)o.loopClosed << 1 | (uint32_t)o.trip << 2;
}

// After every station event: outputs, OTA state and NVS (pairing) bookkeeping.
void station_after(T t) {
  const uint32_t bits = out_bits_now(t);
  if (bits != S.out_bits) { S.out_bits = bits; rec(t, R_OUT, bits); }
  if (!S.powered) return;
  const uint32_t sv = S.svc.phase | (uint32_t)S.link.service << 8 | (uint32_t)S.svc.maintenance << 16;
  if (sv != S.svc_log) { S.svc_log = sv; rec(t, R_SVC, sv, S.link.stats.serviceHolds); }
  if (S.link.otaState != S.ota_state || S.link.otaStatus != S.ota_status) {
    S.ota_state = S.link.otaState; S.ota_status = S.link.otaStatus;
    rec(t, R_OTA, S.ota_state | (uint32_t)S.ota_status << 8, S.link.otaOffset);
  }
  if (S.link.pairGeneration != S.saved_gen) {
    S.saved_gen = S.link.pairGeneration; S.nvs_paired = S.link.paired; S.nvs_id = S.link.pairedId;
    rec(t, R_PAIR, S.nvs_paired, S.nvs_id);
  }
  // The DC/DC record: station.ino writes it while READY is low (or at once for a command); here at every change.
  if (S.link.dcdc.recGeneration != S.saved_dcdc) {
    S.saved_dcdc = S.link.dcdc.recGeneration; S.nvs_dcdc = S.link.dcdc.rec; S.nvs_dcdc_set = true;
  }
}

void station_tx(T ts, const uint8_t *f, uint32_t n, bool reply) {
  S.transmitting = true; S.tx_reply = reply;
  if (S.rx_lock >= 0) S.rx_bad = true;  // half duplex: a frame being received is lost
  S.tx = transmit(STATION, ts, f, n);
  if (param[P_ST_MUTE_T1] > param[P_ST_MUTE_T0] && ts >= param[P_ST_MUTE_T0] && ts < param[P_ST_MUTE_T1]) {
    tx_of((uint32_t)S.tx).cut = ts;  // lost on the air: nobody receives it, no collision either
    rec(ts, R_CUT, (uint32_t)S.tx);
    ++S.muted;
  }
}

// Second station: answers what it hears, polls with the first one's service loop, never wakes.
void station2_poll(T t) {
  if (!param[P_ST2]) return;
  const StationLink::Action &a = S2.link.poll(slocal(t));
  if (a.kind == StationLink::TRANSMIT) S2.link.txDone(slocal(t));  // its WAKE cycle is not modelled
}
void station2_feed(uint32_t id, bool bad, T t) {
  const Tx &x = tx_of(id);
  uint8_t f[LINK_FRAME_MAX];
  memcpy(f, x.f, x.len);
  if (bad) f[x.len / 2] ^= 0x24;
  const T end = tx_stop(x);
  const StationLink::Action &a = S2.link.feed(f, x.len, slocal(end), (int8_t)param[P_RSSI_STATION]);
  if (a.kind != StationLink::TRANSMIT) return;
  if (StationLink::since(slocal(t), a.replyBy) > 0) { S2.link.txDone(slocal(t)); return; }
  S2.transmitting = true;
  S2.tx = transmit(STATION2, later(t, end + param[P_ST2_REPLY]), a.frame, a.len);
}

// StationRadio::serviceLink(): poll, WAKE, RX restart on link loss, deferred recalibration,
// next radio-task wake-up.
void station_service(T t) {
  if (!S.powered) return;
  station2_poll(t);
  const uint32_t now = slocal(t);
  const bool rx_busy = S.rx_lock >= 0;  // GDO0 high: a packet is arriving
  if (rx_busy) S.link.sync(now);
  const StationLink::Action &a = S.link.poll(now);
  uint8_t f[LINK_FRAME_MAX]; uint32_t n = 0;
  if (a.kind == StationLink::TRANSMIT) { n = a.len; memcpy(f, a.frame, n); }
  const bool linked = S.link.linked(now);
  const bool quiet = S.link.lastReplyQuiet;
  uint32_t next = S.link.nextDeadline(now);
  station_after(t);
  // Whatever a lost link left in the RX FIFO is flushed: through IDLE back to RX, which also
  // recalibrates. Deaf meanwhile.
  if (S.was_linked && !linked) S.flush_due = true;
  S.was_linked = linked;
  if (S.flush_due && !S.transmitting && !rx_busy && !n) {
    S.flush_due = false; ++S.flushes;
    S.last_cal = t; S.rx_since = later(S.rx_since, t + param[P_ST_CAL]);
  }
  if (S.cal_due && t >= S.cal_at) {
    S.cal_due = false;
    if (S.syncs == S.cal_syncs && quiet && !S.transmitting && !rx_busy && !n) {
      S.last_cal = t; ++S.calibrations;
      S.rx_since = later(S.rx_since, t + param[P_ST_CAL]);
    } else {
      ++S.cal_skipped;
    }
  }
  if (n) {
    const bool cal = !linked && t - S.last_cal >= Cc1101::CAL_UNLINKED_US;
    if (cal) { S.last_cal = t; ++S.calibrations; }
    station_tx(t + param[P_ST_WAKE] + (cal ? param[P_ST_CAL] : 0u), f, n, false);
  }
  if (S.cal_due) { const T dc = S.cal_at > t ? S.cal_at - t : 0; if (dc < next) next = (uint32_t)dc; }
  uint32_t d = next < 10000u ? (next < 20u ? 20u : next) : 10000u;
  if (param[P_ST_JITTER]) d += rnd() % (param[P_ST_JITTER] + 1u);
  push(after_local(sclk, t, d), E_ST_POLL, ++S.poll_gen, S.gen);
}

// loop() in station.ino: the link gets the flags decided in the previous pass (waking paused
// only in maintenance; the service flag for the ACKs), then the policy sees the link counters
// (ServiceWeb::update). No upload or restart runs here (busy false).
void station_loop(T t) {
  if (!S.powered) return;
  S.link.setSuspended(S.svc.maintenance);
  S.link.setService(S.svc.serviceMode());
  S.svc.update(S.link.stats.framesOk, S.link.stats.serviceHolds, smillis(t), false);
  station_after(t);
  if (param[P_ST_LOOP]) push(after_local(sclk, t, param[P_ST_LOOP]), E_ST_LOOP, S.gen);
}

void station_power(T t, bool on) {
  rec(t, R_POWER, STATION | (uint32_t)on << 8);
  if (!on) {
    if (S.tx >= 0) { Tx &x = tx_of((uint32_t)S.tx); if (x.cut > t) { x.cut = t; rec(t, R_CUT, (uint32_t)S.tx); } }
    S.powered = false; ++S.gen; S.tx = -1; S.transmitting = false; S.rx_lock = -1;
    station_after(t);
    return;
  }
  if (S.powered) return;
  S.powered = true; ++S.gen;
  StationLink::Config lc;
  lc.directives = !param[P_ST_OLD];
  lc.rxqPeriodUs = param[P_ST_OLD] ? 0u : param[P_ST_RXQ_S] * 1000000u;  // a protocol 3 station never asks
  lc.dcdc = !param[P_ST_DCDC_OFF];  // a protocol 5 station: no DC/DC
  S.link.begin(lc);
  S.link.setPairing(S.nvs_paired, S.nvs_id);
  S.link.setDesired(S.nvs_cfg);  // loadLinkSettings(): the desired set from NVS
  S.saved_cfg = S.link.cfgGeneration;
  S.link.setDcdcBoot(++S.boots);  // ... the boot counter and the DC/DC record
  if (S.nvs_dcdc_set) S.link.setDcdcRecord(S.nvs_dcdc);
  S.saved_dcdc = S.link.dcdc.recGeneration;
  if (S.nvs_latency) S.link.setLatency(true, S.nvs_latency);
  if (bundle_ok) S.link.setBundle(bundle_mem, binfo);
  S.saved_gen = S.link.pairGeneration;
  S.transmitting = false; S.tx = -1; S.rx_lock = -1;
  S.rx_since = t; S.last_cal = t;  // setup(): SRX from IDLE has just calibrated
  S.cal_due = S.was_linked = S.flush_due = false;
  S.ota_state = S.link.otaState; S.ota_status = S.link.otaStatus;
  S.svc = StationService::Policy(); S.svc_log = ~0u;  // a restart: boot window, Wi-Fi on
  station_service(t);
  station_loop(t);
}

bool station_listening(const Tx &x) {
  return S.powered && !S.transmitting && S.rx_lock < 0 && S.rx_since <= x.start + param[P_PREAMBLE_MIN];
}

// ---- Channel ---------------------------------------------------------------------------------
uint32_t transmit(uint8_t from, T start, const uint8_t *f, uint32_t n) {
  const uint32_t id = ntx++;
  Tx &x = tx_of(id);
  x.start = start; x.sync = start + SYNC_US; x.end = start + link_airtime_us(f[0]); x.cut = NEVER;
  x.from = from; x.len = (uint8_t)(n > LINK_FRAME_MAX ? LINK_FRAME_MAX : n);
  memcpy(x.f, f, x.len);
  if (from != PROBE) push(x.sync, E_SYNC, id, PROBE);
  if (from != STATION) push(x.sync, E_SYNC, id, STATION);  // the second station's frames as well
  if (from != STATION2 && param[P_ST2]) push(x.sync, E_SYNC, id, STATION2);
  if (from == STATION) push(x.end, E_TX_END, id, S.gen);
  if (from == STATION2) push(x.end, E_ST2_TX_END, id);
  const uint8_t flags = x.len > 7 ? x.f[7] : 0;
  uint8_t body[8] = {0};  // the first body bytes (a DIRECTIVE: dir_id, op, args)
  for (uint32_t i = 0; i < 8u && 7u + i < x.len; ++i) body[i] = x.f[7 + i];
  rec(start, R_TX, from | (uint32_t)f[1] << 8 | (uint32_t)f[0] << 16 | (uint32_t)flags << 24, id, x.end - x.start, body);
  // A probe frame with the status tail: its 8 bytes in a record of their own.
  const uint32_t min_body = f[1] == LINK_T_HELLO ? LINK_BODY_HELLO : f[1] == LINK_T_HEARTBEAT ? LINK_BODY_HEARTBEAT : 0u;
  if (from == PROBE && min_body && x.len >= 1u + LINK_HEADER_LEN + min_body + LINK_TAIL_LEN + LINK_CRC_LEN)
    rec(start, R_TAIL, id, 0, 0, x.f + 1 + LINK_HEADER_LEN + min_body);
  // ... and its DC/DC block (protocol 6, the last 8 body bytes of a frame whose tail carries LINK_P_DCDC).
  if (from == PROBE && min_body && x.len >= 1u + LINK_HEADER_LEN + min_body + LINK_TAIL_LEN + LINK_DCDC_BLOCK_LEN + LINK_CRC_LEN &&
      (x.f[1 + LINK_HEADER_LEN + min_body + 4] & LINK_P_DCDC))
    rec(start, R_DCDC, id, 0, 0, x.f + x.len - LINK_CRC_LEN - LINK_DCDC_BLOCK_LEN);
  return id;
}

void on_sync(uint32_t id, uint8_t r, T t) {
  const Tx &x = tx_of(id);
  if (x.cut <= x.sync) return;  // the sender stopped before its sync word
  if (r == STATION2) {  // the second station: half duplex, its own misses (P_ST2_LOSS), no P_LOSS
    if (S2.transmitting || S2.rx_lock >= 0) return;
    if (param[P_ST2_LOSS] && (rnd() & 0xFFFF) < param[P_ST2_LOSS]) return;
    S2.rx_lock = id; S2.rx_bad = false;
    push(x.end, E_FRAME_END, id, r);
    return;
  }
  if (r == PROBE ? !probe_listening(x) : !station_listening(x)) return;
  if (r == STATION && param[P_ST1_LOSS] && (rnd() & 0xFFFF) < param[P_ST1_LOSS]) return;
  if (r == STATION && param[P_ST_DEAF_T1] > param[P_ST_DEAF_T0] && x.start >= param[P_ST_DEAF_T0] &&
      x.start < param[P_ST_DEAF_T1])
    return;
  bool bad = false;
  if (param[P_LOSS] && (rnd() & 0xFFFF) < param[P_LOSS]) {
    if (rnd() & 1) return;  // sync word missed
    bad = true;             // sync found, data corrupted
  }
  // P_DOWN_BAD: the bench fault of version 14 (a carrier offset against a narrow filter): the probe finds
  // the station's sync word but the CRC fails.
  if (r == PROBE && x.from == STATION && param[P_DOWN_BAD] && (rnd() & 0xFFFF) < param[P_DOWN_BAD]) { bad = true; ++P.down_bad; }
  if (r == PROBE) { P.rx_lock = id; P.rx_bad = bad; }
  else {
    S.rx_lock = id; S.rx_bad = bad; ++S.syncs;
    S.link.sync(slocal(t));
  }
  push(x.end, E_FRAME_END, id, r);
  if (r == STATION) { station_service(t); }
}

void probe_frame_end(uint32_t id, T t, bool bad) {
  const Tx &x = tx_of(id);
  P.rx_lock = -1;
  const bool good = !bad && probe_accepts(x);
  ++P.win_sync;            // the radio core found its sync word
  if (bad) ++P.win_bad;    // rx_entry_take(): the software CRC fails (frames on the channel have legal lengths)
  // A protocol 1 core decoded every body at its exact length: an ACK with reply flags fails
  // link_decode() and is ignored (the platform already ended the RX command with it).
  const bool old_reject = good && param[P_PROBE_PROTO1] && x.f[1] == LINK_T_ACK &&
                          x.f[0] != LINK_HEADER_LEN + LINK_BODY_ACK + LINK_CRC_LEN;
  rec(t, R_RX, PROBE | (uint32_t)x.f[1] << 8 | (uint32_t)(bad ? 1 : old_reject ? 3 : good ? 0 : 2) << 16, id);
  if (old_reject) { ++P.proto1_rejects; probe_event(t, PROBE_EV_RX_TIMEOUT, false); return; }
  const bool old = param[P_PROBE_PROTO1] || param[P_PROBE_PROTO3];
  // An older core does not know DIRECTIVE (link_decode() fails: no reply for it) and ignores
  // unknown reply flags (LINK_R_QUERY).
  if (good && old && x.f[1] == LINK_T_DIRECTIVE) { ++P.dropped_dirs; probe_event(t, PROBE_EV_RX_TIMEOUT, false); return; }
  if (good) {
    memcpy(P.rxbuf, x.f, x.len); P.rxlen = x.len;
    // An older core ignores the reply flags it does not know (protocol 1-3: QUERY and RXQ; 4: RXQ).
    if ((old || param[P_PROBE_PROTO4]) && x.f[1] == LINK_T_ACK && x.f[0] > LINK_HEADER_LEN + LINK_BODY_ACK + LINK_CRC_LEN) {
      P.rxbuf[1 + LINK_HEADER_LEN + LINK_BODY_ACK] &= (uint8_t)~(LINK_R_RXQ | (old ? LINK_R_QUERY : 0u));
      const uint16_t crc = link_crc16(P.rxbuf, P.rxbuf[0] - 1u);
      P.rxbuf[P.rxbuf[0] - 1u] = (uint8_t)(crc >> 8); P.rxbuf[P.rxbuf[0]] = (uint8_t)crc;
    }
    probe_event(t, PROBE_EV_RX_FRAME, true);
    return;
  }
  // The RX command ended with a frame the platform drops: re-open for the rest of the window.
  const int32_t left = (int32_t)(P.win_end - t);
  if (left >= (int32_t)param[P_REOPEN_MIN] && P.reopen < param[P_REOPEN_MAX]) {
    ++P.reopen;
    P.listen_from = t + param[P_REOPEN_US];
    P.listen_until = P.listen_from + (uint32_t)left;
    push(P.listen_until, E_PROBE, P.gen, PK_WIN_END);
  } else {
    probe_event(t, PROBE_EV_RX_TIMEOUT, false);
  }
}

void on_frame_end(uint32_t id, uint8_t r, T t) {
  const Tx &x = tx_of(id);
  if (r == PROBE) {
    if (P.rx_lock != (int64_t)id) return;
    probe_frame_end(id, t, P.rx_bad || x.cut < x.end || collided(id, PROBE));
  } else if (r == STATION2) {
    if (S2.rx_lock != (int64_t)id) return;
    S2.rx_lock = -1;
    push(t + param[P_ST_FEED], E_ST2_FEED, id, (uint32_t)(x.cut < x.end || collided(id, STATION2)));
  } else {
    if (S.rx_lock != (int64_t)id) return;
    const bool bad = S.rx_bad || x.cut < x.end || collided(id, STATION);
    S.rx_lock = -1;
    rec(t, R_RX, STATION | (uint32_t)x.f[1] << 8 | (uint32_t)(bad ? 1 : 0) << 16, id);
    push(t + param[P_ST_FEED], E_ST_FEED, id, (uint32_t)bad | S.gen << 1);
  }
}

void on_station_feed(uint32_t id, bool bad, T t) {
  const Tx &x = tx_of(id);
  uint8_t f[LINK_FRAME_MAX];
  memcpy(f, x.f, x.len);
  if (bad) f[x.len / 2] ^= 0x24;  // what readPacket() returns for a corrupted packet
  const T end = tx_stop(x);
  const StationLink::Action &a = S.link.feed(f, x.len, slocal(end), (int8_t)param[P_RSSI_STATION]);
  uint8_t reply[LINK_FRAME_MAX]; uint32_t n = 0;
  if (a.kind == StationLink::TRANSMIT) {
    if (StationLink::since(slocal(t), a.replyBy) <= 0) { n = a.len; memcpy(reply, a.frame, n); }
    else { ++S.late_replies; S.link.txDone(slocal(t)); S.link.replyDropped(); }  // decided too late: dropped
  }
  station_after(t);
  // P_ST_REPLY: probe frame end -> first preamble bit of the reply (SPI, STX, RX->TX).
  if (n) station_tx(later(t, end + param[P_ST_REPLY]), reply, n, true);
  station_service(t);
}

void on_station_tx_end(uint32_t id, T t) {
  if (S.tx != (int64_t)id) return;
  S.tx = -1; S.transmitting = false;
  S.link.txDone(slocal(t));
  S.rx_since = t + param[P_ST_TURN];
  // StationRadio::txEnded(): after our ACK to a quiet heartbeat, at most every
  // P_ST_CAL_LINKED, a recalibration is scheduled P_ST_CAL_DEFER later (station_service() runs it). Here the
  // TX end is handled at its exact time, so no sync word can have come after it yet.
  if (S.tx_reply && S.link.lastReplyQuiet && t - S.last_cal >= param[P_ST_CAL_LINKED]) {
    S.cal_due = true; S.cal_at = t + param[P_ST_CAL_DEFER]; S.cal_syncs = S.syncs; ++S.cal_scheduled;
  }
  station_after(t);
  station_service(t);
}

void handle(const Event &e) {
  const T t = e.t;
  switch (e.type) {
    case E_PROBE: {
      if (e.a != P.gen || !P.alive) return;
      if (e.b == PK_WAKE) { probe_event(t, PROBE_EV_WAKE, false); return; }
      if (e.b == PK_TX_END) {
        P.tx = -1;
        if (!P.core.act.rx_window_us) { probe_event(t, PROBE_EV_TX_DONE, false); return; }
        // main.c: CMD_PROP_RX chained to the TX ends rx_window_us after the TX end
        // (TRIG_REL_START), so the TX->RX turnaround is spent inside the window.
        P.listen_from = t + param[P_PROBE_TURN];
        P.listen_until = P.win_end = t + P.core.act.rx_window_us;
        push(P.listen_until, E_PROBE, P.gen, PK_WIN_END);
        return;
      }
      if (t != P.listen_until || P.rx_lock >= 0) return;  // re-opened, or a frame is arriving
      probe_event(t, PROBE_EV_RX_TIMEOUT, false);
      return;
    }
    case E_PROBE_CONTACT: {
      if (e.a != P.gen || !P.alive || !P.contact_pending) return;
      if (P.tx >= 0) { Tx &x = tx_of((uint32_t)P.tx); if (x.cut > t && x.end > t) { x.cut = t; rec(t, R_CUT, (uint32_t)P.tx); } }
      P.tx = -1;
      probe_event(t, PROBE_EV_CONTACT, false);
      return;
    }
    case E_PROBE_BOOT:
      if (e.a == P.boot_gen && P.powered) probe_boot(t);
      return;
    case E_EDGE: {
      contact_level = !contact_level;
      rec(t, R_EDGE, contact_level);
      if (!P.alive || !P.armed) return;  // disarmed: the edge is not seen
      if (!P.edge_seen) { P.edge_first_t = t; P.edge_at_arm = false; }
      P.edge_seen = true; P.edge_t = t;
      const probe_action_t &a = P.core.act;
      if ((a.kind == PROBE_ACT_SLEEP || a.abort_on_contact) && !P.contact_pending) {
        P.contact_pending = true;
        push(later(t + param[P_IRQ_LAT], P.issue), E_PROBE_CONTACT, P.gen);
      }
      return;
    }
    case E_SYNC: on_sync(e.a, (uint8_t)e.b, t); return;
    case E_FRAME_END: on_frame_end(e.a, (uint8_t)e.b, t); return;
    case E_TX_END: if (S.powered && e.b == S.gen) on_station_tx_end(e.a, t); return;
    case E_ST_FEED: if (S.powered && (e.b >> 1) == S.gen) on_station_feed(e.a, e.b & 1, t); return;
    case E_ST_POLL: if (S.powered && e.b == S.gen && e.a == S.poll_gen) station_service(t); return;
    case E_ST_LOOP: if (S.powered && e.a == S.gen) station_loop(t); return;
    case E_PROBE_CRASH: if (e.a == P.boot_gen && P.powered) probe_crash(t); return;
    case E_ST2_FEED: if (param[P_ST2]) station2_feed(e.a, e.b & 1, t); return;
    case E_ST2_TX_END:
      if (S2.tx == (int64_t)e.a) { S2.tx = -1; S2.transmitting = false; S2.link.txDone(slocal(t)); }
      return;
    case E_DCDC_FAULT:  // P_DCDC_FAULT while on: 1 the converter collapses VDDR (a reset, reason 4, SRAM kept)
      if (e.a != PD.gen || e.b != P.boot_gen || !P.alive || PD.st != PD_ON) return;
      if (param[P_DCDC_FAULT] == 1u) {
        if (P.tx >= 0) { Tx &x = tx_of((uint32_t)P.tx); if (x.cut > t) { x.cut = t; rec(t, R_CUT, (uint32_t)P.tx); } }
        P.alive = false; P.tx = -1; ++P.gen; ++PD.crashes;
        P.next_reason = 4;  // RSTSRC_VDDR_LOSS
        probe_radio_idle();
        rec(t, R_REBOOT, 4);
        probe_led(t, false);
        push(t + param[P_BOOT_US], E_PROBE_BOOT, ++P.boot_gen);
      } else {
        pd_close(t, param[P_DCDC_FAULT] == 2u ? LINK_DCO_VDDS : LINK_DCO_RF);
      }
      return;
    case E_INTF: {
      if (!param[P_INTF_PERIOD]) return;
      uint8_t f[LINK_FRAME_MAX];
      const size_t n = link_encode_heartbeat(f, param[P_INTF_ID], (uint8_t)rnd(), LINK_F_ACKWIN, 0, 3000, -70);
      transmit(INTF, t, f, (uint32_t)n);
      push(t + param[P_INTF_PERIOD] + rnd() % (param[P_INTF_PERIOD] / 4u + 1u), E_INTF);
      return;
    }
    default: return;
  }
}
}  // namespace

extern "C" {
void reset() {
  memset(param, 0, sizeof param);
  param[P_SEED] = 1;
  param[P_LEAD_COLD] = 1000; param[P_LEAD_HOT] = 200; param[P_RX_LEAD] = 1000; param[P_PROBE_TURN] = 150;
  param[P_IRQ_LAT] = 25; param[P_PREAMBLE_MIN] = 320;
  param[P_REOPEN_MIN] = 400; param[P_REOPEN_MAX] = 4; param[P_REOPEN_US] = 100;
  param[P_ST_FEED] = 150; param[P_ST_REPLY] = 400; param[P_ST_WAKE] = 100; param[P_ST_CAL] = 800;
  param[P_ST_TURN] = 50; param[P_ST_JITTER] = 50;
  param[P_ERASE_US] = 8000; param[P_BOOT_US] = 3000; param[P_PROBE_ID] = 0x12345678u;
  param[P_RSSI_PROBE] = (uint32_t)-62; param[P_RSSI_STATION] = (uint32_t)-58; param[P_INTF_ID] = 0x0BADF00Du;
  param[P_ST_CAL_LINKED] = (uint32_t)Cc1101::CAL_LINKED_US; param[P_ST_CAL_DEFER] = Cc1101::CAL_DEFER_US;
  param[P_ST_LOOP] = 1000;  // loop(): a pass plus delay(1)
  param[P_ST_RXQ_S] = 10;   // Config::rxqPeriodUs: the station asks a protocol 5 probe every 10 s
  param[P_DCDC_AT_S] = 20;  // the remote DC/DC model's earliest switch-on (shortened from 180 s)
  memset(&P, 0, sizeof P);
  P.tx = P.rx_lock = -1;
  hello_default_us = 0;
  S.powered = false; S.gen = S.poll_gen = 0; S.tx = S.rx_lock = -1; S.transmitting = false;
  S.nvs_paired = false; S.nvs_id = S.nvs_latency = 0; S.out_bits = 4; S.calibrations = 0;
  S.syncs = S.cal_scheduled = S.cal_skipped = S.flushes = S.late_replies = 0;
  S.cal_due = S.was_linked = S.flush_due = false;
  S.svc = StationService::Policy(); S.svc_log = ~0u; S.requests = 0;
  S.link.begin();
  S.nvs_cfg = StationLink::DesiredConfig(); S.saved_cfg = 0; S.muted = 0;
  S.nvs_dcdc = StationLink::DcdcRecord(); S.nvs_dcdc_set = false; S.saved_dcdc = S.boots = 0;
  memset(&PD, 0, sizeof PD);
  S2.link.begin(); S2.tx = S2.rx_lock = -1; S2.transmitting = S2.rx_bad = false;
  memset(flash, 0xFF, sizeof flash);
  bundle_ok = false;
  ntx = 0; nev = 0; ev_order = 0; nlog = 0; log_full = false; now_t = 0; contact_level = false;
}
void set_param(unsigned id, unsigned v) { if (id < P_COUNT) param[id] = v; }
unsigned get_param(unsigned id) { return id < P_COUNT ? param[id] : 0; }
// Call after the parameters are set and before the first power-up.
void start() {
  rng_state = 0x9E3779B97F4A7C15ull ^ ((uint64_t)param[P_SEED] << 17 | param[P_SEED]);
  pclk = {param[P_PROBE_BASE], (int32_t)param[P_PROBE_PPB]};
  sclk = {param[P_STATION_BASE], (int32_t)param[P_STATION_PPB]};
  if (param[P_INTF_PERIOD]) push(now_t + rnd() % param[P_INTF_PERIOD], E_INTF);
  if (param[P_ST2]) S2.link.setPairing(true, param[P_PROBE_ID]);
}
unsigned scratch_ptr() { return (unsigned)(uintptr_t)scratch; }
unsigned flash_ptr() { return (unsigned)(uintptr_t)flash; }
unsigned bundle_ptr() { return (unsigned)(uintptr_t)bundle_mem; }
unsigned bundle_size() { return sizeof bundle_mem; }
// The bundle in bundle_mem is validated like the station does after an upload or at boot.
unsigned set_bundle(unsigned n) {
  bundle_ok = StationLink::validateBundle(bundle_mem, n, binfo);
  if (S.powered) { if (bundle_ok) S.link.setBundle(bundle_mem, binfo); else S.link.clearBundle(); }
  return bundle_ok;
}
unsigned station_cmd(unsigned code, unsigned arg) {
  if (!S.powered) return 0xFF;
  const unsigned r = S.link.apply((StationLink::Command)code, arg);
  if (code == StationLink::CMD_LATENCY) S.nvs_latency = arg;
  if (code == StationLink::CMD_LATENCY_OFF) S.nvs_latency = 0;
  // storeDesired() after an operator change of the desired set (station.ino).
  if (S.link.cfgGeneration != S.saved_cfg) { S.nvs_cfg = S.link.desired; S.saved_cfg = S.link.cfgGeneration; }
  station_service(now_t);
  return r;
}
void probe_power(unsigned on) { probe_power(now_t, on != 0); }
// An authenticated request to the station's web page (ServiceWeb): restarts the idle timer.
void station_request() {
  if (!S.powered) return;
  ++S.requests;
  S.svc.request(smillis(now_t));
}
void station_power(unsigned on) { station_power(now_t, on != 0); }
// Pairing stored in the station's NVS (used at the next station power-up).
void station_nvs(unsigned paired, unsigned id) { S.nvs_paired = paired != 0; S.nvs_id = id; }
// Toggles the contact level at true time t (>= now).
unsigned contact_at(unsigned long long t) {
  if (t < now_t) return 0;
  push(t, E_EDGE);
  return 1;
}
// Processes every event up to true time `until`. Returns 1 if a log or the event queue
// overflowed, 2 if the simulation stopped advancing (a livelock at one instant).
unsigned run(unsigned long long until) {
  Event e;
  uint32_t same = 0;
  while (pop(until, e)) {
    same = e.t == now_t ? same + 1 : 0;
    if (same > 100000) return 2;
    now_t = e.t;
    handle(e);
  }
  if (until > now_t) now_t = until;
  return log_full;
}
unsigned long long now() { return now_t; }
unsigned outputs() { return out_bits_now(now_t); }
unsigned log_ptr() { return (unsigned)(uintptr_t)logbuf; }
unsigned log_count() { return (unsigned)nlog; }
void log_clear() { nlog = 0; }
unsigned local_probe(unsigned long long t) { return plocal(t); }
unsigned local_station(unsigned long long t) { return slocal(t); }

// Indices mirrored in verify_link_sim.py (PSTAT).
unsigned probe_stat(unsigned k) {
  const bool run = P.powered && P.alive;
  switch (k) {
    case 0: return P.powered;
    case 1: return run;
    case 2: return run ? (unsigned)probe_mode(&P.core) : 0xFF;
    case 3: return run && probe_linked(&P.core);
    case 4: return run && probe_trial(&P.core);
    case 5: return run ? probe_trig_count(&P.core) : 0;
    case 6: return P.ident.running_slot;
    case 7: return pimg_rd32(flash + pimg_slot_base(P.ident.running_slot) + PIMG_OFF_FW_VERSION);
    case 8: return run ? probe_ota_offset(&P.core) : 0;
    case 9: return P.boots;
    case 10: return P.core_reboots;
    case 11: return P.nor_violations;
    case 12: return P.bad_ops;
    case 13: return P.erases;
    case 14: return P.programs;
    case 15: return P.radio;
    case 16: return P.dead;
    case 17: return run && probe_service(&P.core);
    case 18: return P.led;
    case 19: return P.proto1_rejects;
    case 20: return run ? probe_cfg_id(&P.core) : 0;
    case 21: return run ? probe_cfg_state(&P.core) : 0;
    case 22: return run && probe_awake(&P.core, nullptr);
    case 23: return run ? P.core.dir_id | (unsigned)P.core.dir_res << 8 | (unsigned)P.core.dir_det << 16 : 0;
    case 24: return P.ident.reset_reason;
    case 25: return P.crashes;
    case 26: return P.dropped_dirs;
    // Protocol 5: the core's RX quality counts, the last RX event's receiver counts, P_DOWN_BAD hits.
    case 27: return probe_rxq(&P.core)->win;
    case 28: return probe_rxq(&P.core)->ok;
    case 29: return probe_rxq(&P.core)->bad;
    case 30: return probe_rxq(&P.core)->silent;
    case 31: return probe_rxq(&P.core)->losses;
    case 32: return probe_rxq(&P.core)->checkins;
    case 33: return probe_rxq(&P.core)->links;
    case 34: return probe_rxq(&P.core)->rseq;
    case 35: return probe_rxq(&P.core)->req;
    case 36: return probe_rxq(&P.core)->peer;
    case 37: return P.ev_bad;
    case 38: return P.ev_sync;
    case 39: return (uint8_t)P.ev_bad_rssi;
    case 40: return P.down_bad;
    default: return 0xDEADBEEFu;
  }
}
}  // extern "C"

// Exports added after the list in scripts/test.py.
#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif
extern "C" {
// The probe's parameter set in force (probe_config_t as uint32 words).
EXPORT(probe_cfg_word) unsigned probe_cfg_word(unsigned i) {
  return i < sizeof P.core.cfg / sizeof(uint32_t) ? reinterpret_cast<const uint32_t *>(&P.core.cfg)[i] : 0xDEADBEEFu;
}
// The desired set in the station's NVS (used at its next power-up), as if written by an older boot.
EXPORT(station_nvs_cfg) void station_nvs_cfg(unsigned field, unsigned value) {
  if (field < LINK_CFG_N) S.nvs_cfg.set(field, (uint16_t)value);
}
// The boot HELLO phase (probe_config_t.boot_hello_us) of every image booted from now on (0 = off,
// the default; see probe_boot()).
EXPORT(probe_hello_default) void probe_hello_default(unsigned us) { hello_default_us = us; }
// The boot HELLO phase runs.
EXPORT(probe_boot_hello) unsigned probe_boot_hello_now() { return P.powered && P.alive && probe_boot_hello(&P.core); }
// Commands to the second station (P_ST2).
EXPORT(station2_cmd) unsigned station2_cmd(unsigned code, unsigned arg) {
  return param[P_ST2] ? S2.link.apply((StationLink::Command)code, arg) : 0xFFu;
}
// The station's link window (station.ino loop(): a minute): k 0 closes it at the current time, then its
// fields: 1 frames, 2 seqLost, 3 bad, 4 losses, 5 relinks, 6 polls, 7 reports, 8 pWin, 9 pHeard, 10 pSent,
// 11 pOk, 12 pBad, 13 pSilent, 14 pUpLost, 15 pNotSent, 16 pDownLost, 17 pGapMax, 18 foreign.
EXPORT(station_window) unsigned station_window(unsigned k) {
  if (k == 0) { S.link.closeWindow(slocal(now_t)); return 0; }
  const auto &w = S.link.last;
  const unsigned v[] = {0, w.frames, w.seqLost, w.bad, w.losses, w.relinks, w.polls, w.reports, w.pWin, w.pHeard, w.pSent,
                        w.pOk, w.pBad, w.pSilent, w.pUpLost, w.pNotSent, w.pDownLost, w.pGapMax, w.foreign};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
EXPORT(station2_stat) unsigned station2_stat(unsigned k) {
  const auto &l = S2.link;
  switch (k) {
    case 0: return l.paramState(); case 1: return l.ps.mark; case 2: return l.stats.directives;
    case 3: return l.ready(slocal(now_t)); case 4: return l.setupReason(); case 5: return l.ps.overrideStrikes;
    case 6: return l.stats.framesOk;
    default: return 0xDEADBEEFu;
  }
}
}  // extern "C"
extern "C" {
// Indices mirrored in verify_link_sim.py (SSTAT).
unsigned station_stat(unsigned k) {
  const auto &s = S.link.stats;
  const auto &p = S.link.probe;
  switch (k) {
    case 0: return s.framesOk; case 1: return s.framesBad; case 2: return s.foreign; case 3: return s.wakes;
    case 4: return s.acks; case 5: return s.sleeps; case 6: return s.offers; case 7: return s.otaData;
    case 8: return s.aborts; case 9: return s.closures; case 10: return s.losses; case 11: return s.txTimeouts;
    case 12: return s.lateTrips; case 13: return s.updatesOk; case 14: return s.updatesFailed;
    case 20: return S.link.paired; case 21: return S.link.pairedId; case 22: return S.link.waking();
    case 23: return S.link.otaState; case 24: return S.link.otaStatus; case 25: return S.link.otaOffset;
    case 26: return S.link.armed; case 27: return p.versionKnown; case 28: return p.fwVersion;
    case 29: return p.trigCount; case 30: return S.link.lastLatencyUs; case 31: return S.powered;
    case 32: return S.calibrations; case 33: return S.link.sleepMode; case 34: return S.nvs_paired;
    case 35: return S.nvs_id; case 36: return S.late_replies; case 37: return S.flushes;
    case 38: return S.cal_scheduled; case 39: return S.cal_skipped; case 40: return S.link.ready(slocal(now_t));
    case 41: return S.link.updating();
    case 42: return S.svc.phase; case 43: return S.link.service; case 44: return s.serviceHolds;
    case 45: return S.svc.idleLeftMs(smillis(now_t)); case 46: return S.link.serviceHeldUs();
    case 47: return p.proto; case 48: return S.requests;
    case 49: return s.lateErrors; case 50: return S.link.lateError; case 51: return S.link.lateTripUs;
    // Protocol 4.
    case 52: return S.link.paramState(); case 53: return S.link.ps.mark; case 54: return S.link.ps.sends;
    case 55: return S.link.setupReason(); case 56: return S.link.slot[StationLink::SLOT_RESET].state;
    case 57: return S.link.slot[StationLink::SLOT_AWAKE].state; case 58: return S.link.slot[StationLink::SLOT_SIM].state;
    case 59: return s.checkins; case 60: return s.oneWay; case 61: return s.directives; case 62: return s.queries;
    case 63: return S.link.desiredId; case 64: return S.link.target(); case 65: return p.tailKnown;
    case 66: return p.oldKnown; case 67: return s.configs; case 68: return p.tail.cfg_id;
    case 69: return S.link.ps.restartStrikes; case 70: return S.link.ps.overrideStrikes; case 71: return S.link.probeSource();
    case 72: return p.resetReason; case 73: return S.muted; case 74: return S.link.state(slocal(now_t));
    case 75: return S.link.slot[StationLink::SLOT_RESET].tries; case 76: return S.link.slot[StationLink::SLOT_AWAKE].tries;
    case 77: return S.link.slot[StationLink::SLOT_SIM].tries;
    // Protocol 5 / link metrics (totals; the window's in station_window()).
    case 78: return s.rxqPolls; case 79: return s.rxqReports; case 80: return s.seqLost; case 81: return s.seqJumps;
    case 82: return s.relinks; case 83: return s.windowsHeard; case 84: return s.replies; case 85: return s.repliesDropped;
    case 86: return s.probeWin; case 87: return s.probeHeard; case 88: return s.probeSent; case 89: return s.probeOk;
    case 90: return s.probeBad; case 91: return s.probeSilent; case 92: return s.upLost; case 93: return s.notSent;
    case 94: return s.downLost; case 95: return S.link.lastLoss.known; case 96: return S.link.lastLoss.cause;
    case 97: return S.link.prx.known; case 98: return S.link.prx.last.snf; case 99: return S.link.prx.last.snf_bad;
    case 100: return S.link.prx.last.rseq; case 101: return s.discarded; case 102: return S.link.lastRelink.known;
    case 103: return S.link.lastRelink.restarted;
    default: return 0xDEADBEEFu;
  }
}
// Protocol 6. The probe's DC/DC model (indices mirrored in verify_link_sim.py PDC): 0 state (PD_*), 1 attempt, 2 close,
// 3 refusal, 4 src, 5 switch-ons (all boots), 6 closes, 7 refusals answered, 8 fault resets, 9 DCDC directives
// taken, 10 journal open, 11 failure record, 12 block flags of the boot.
EXPORT(probe_dcdc) unsigned probe_dcdc(unsigned k) {
  const unsigned v[] = {PD.st, PD.att, PD.close, PD.refusal, PD.src, PD.ons, PD.offs, PD.refusals, PD.crashes, PD.dirs,
                        PD.jnl_open, PD.jnl_rec, PD.bflags};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
// The station's DC/DC (SDC): 0 phase, 1 id, 2 failed, 3 auto, 4 the record's outcome, 5 its id, 6 the mark's kind,
// 7 the DCDC slot's state, 8 its arg (mode), 9 sessionPushed, 10 autoTries, 11 the block known, 12 its state,
// 13 the record in NVS: valid (set), 14 its outcome, 15 the boots counted, 16 second station: DCDC slot state,
// 17 second station: failed, 18 the probe's block close as the station saw it, 19 restartCheck.
EXPORT(station_dcdc) unsigned station_dcdc(unsigned k) {
  const auto &d = S.link.dcdc;
  const unsigned v[] = {d.phase, d.id, S.link.dcdcFailed(), S.link.dcdcAuto(), d.rec.outcome, d.rec.id, (unsigned)(d.rec.reason >> 4),
                        S.link.slot[StationLink::SLOT_DCDC].state, S.link.slot[StationLink::SLOT_DCDC].arg, d.sessionPushed,
                        d.autoTries, S.link.probe.dcdcKnown, S.link.probe.dcdc.state, S.nvs_dcdc_set, S.nvs_dcdc.outcome, S.boots,
                        S2.link.slot[StationLink::SLOT_DCDC].state, S2.link.dcdcFailed(), S.link.probe.dcdc.close, d.restartCheck};
  return k < sizeof v / sizeof v[0] ? v[k] : 0xDEADBEEFu;
}
}
