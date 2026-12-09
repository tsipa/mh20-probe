// Host harness for firmware/probe_cc1310/common/probe_core.c (compiled as C99 and linked
// in): a simulated CC1310 platform stepped from tests/verify_probe_core.py.
//   - virtual clock: 64-bit simulated microseconds; the core sees base + time (32 bits),
//     so a test can put the wrap anywhere;
//   - 128 KiB NOR flash: erase sets a 4 KiB sector to 0xFF, programming only clears bits;
//     fault injection for erase/program failures and a stuck bit;
//   - contact: a list of edge times (toggles) plus an optional generator of periodic pulses
//     (chatter: P_CHATTER_*, fed into the list as time advances), interrupt latency,
//     pull-down in sniff. An event reports the first and the last edge since the previous
//     one; arming the input (boot, sniff -> active) reports a contact that already reads
//     closed as an edge at the arm time, which aborts an abortable action at once (as
//     app/main.c does);
//   - radio: TX start-up delay (from sleep / radio on), air time from the length byte,
//     RX windows in which a frame is received if its sync word ends inside the window;
//   - station: Python answers each reply window (run() returns 1, then reply()), and a
//     repeating frame (e.g. the WAKE cycle) can be scheduled for sniff RX windows;
//   - log: one record per action, read as raw memory by the Python side.
#include "probe_core.h"

// Exports added after the list in scripts/test.py are named here.
#ifdef __wasm__
#define EXPORT(name) __attribute__((export_name(#name)))
#else
#define EXPORT(name)
#endif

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
constexpr uint64_t NEVER = ~0ull;
constexpr uint32_t SYNC_US = (LINK_PREAMBLE_BYTES + LINK_SYNC_BYTES) * LINK_US_PER_BYTE;  // 1280 us

enum Param { P_LEAD_COLD, P_LEAD_HOT, P_RX_LEAD, P_IRQ_LAT, P_BATTERY, P_ERASE_US, P_ERASE_FAIL_AT,
             P_PROG_FAIL_ADDR, P_STUCK_ADDR, P_PROBE_ID, P_PROG_FAIL_SKIP, P_FIRST_SKEW,
             // Chatter: pulses of P_CHATTER_WIDTH us every P_CHATTER_PERIOD us (each a level
             // toggle and back) from P_CHATTER_T0 until P_CHATTER_T1 (simulated time).
             P_CHATTER_T0, P_CHATTER_T1, P_CHATTER_PERIOD, P_CHATTER_WIDTH,
             // probe_platform_t.tx_sched_us (0 = no scheduling); take effect at the next init().
             P_SCHED_HOT, P_SCHED_COLD, P_COUNT };
enum Bits { B_LED = 1, B_IRQ = 2, B_ABORT = 4, B_LONG = 8, B_ABORTED = 16, B_GOT = 32, B_SCHED = 64 };

struct Entry {        // one action returned by probe_step; layout mirrored in Python
  uint64_t t_issue;   // simulated time the action was returned
  uint64_t t_start;   // TX: first preamble bit; RX: receiver on; SLEEP: = t_issue
  uint64_t t_end;     // time of the event that ended the action
  uint32_t now32;     // core clock at t_issue
  uint32_t wake_at, rx_window;
  uint8_t kind, ev_kind, tx_len, bits, mode, trig, rx_type, pad;
  uint8_t tx[64];
};
static_assert(sizeof(Entry) == 112, "Entry layout is mirrored in verify_probe_core.py");
struct Erase { uint64_t t; uint32_t addr, pad; };

constexpr int LOG_MAX = 40000, EDGE_MAX = 8192, ERASE_MAX = 256;
Entry logbuf[LOG_MAX];
int nlog;
Erase erases[ERASE_MAX];
int nerase;

probe_core_t core;
probe_config_t cfg;
probe_platform_t plat;
probe_identity_t ident;
uint8_t flash[PIMG_FLASH_SIZE];
uint8_t scratch[256];
uint32_t param[P_COUNT];

uint64_t now_t;       // time of the last event
uint64_t issue_t;     // time the pending action was issued (now_t + flash busy time)
uint64_t busy;        // flash time consumed inside the current probe_step
uint32_t base;
uint64_t edges[EDGE_MAX];
int nedges, edge_cur; // edges[edge_cur..] are after now_t
uint64_t arm_t;       // the pending action armed the input with the contact closed (else NEVER)
uint64_t gen_t;       // next pulse start of the chatter generator
bool gen_back;        // the next generated edge is the end of the pulse at gen_t
bool closed0;         // contact level before edges[0]
bool prev_sleep, rebooted, awaiting;
uint64_t win0, win1, last_tx_start;
uint32_t battery_reads, reboots, nprogram, nor_violations, bad_ops;

uint8_t reply_buf[64]; uint32_t reply_len, reply_delay; int8_t reply_rssi;
uint8_t cyc_buf[64]; uint32_t cyc_len, cyc_period; uint64_t cyc_t0, cyc_t1; int8_t cyc_rssi;
uint8_t rx_buf[64];
// Receiver counts of the next RX event (rx_diag(): one shot, set from a station callback or before
// a sniff window); without them a received frame reports one sync word, a timeout none.
bool diag_set; uint8_t diag_bad, diag_sync; int8_t diag_bad_rssi;

uint32_t clock32(uint64_t t) { return base + (uint32_t)t; }
uint64_t later(uint64_t a, uint64_t b) { return a > b ? a : b; }
uint64_t first_edge() { return arm_t != NEVER ? arm_t : edge_cur < nedges ? edges[edge_cur] : NEVER; }
bool level_at(uint64_t t) {
  int n = edge_cur;
  while (n < nedges && edges[n] <= t) ++n;
  return closed0 ^ (n & 1);
}
uint32_t air_us(uint32_t bytes_after_sync) { return SYNC_US + bytes_after_sync * LINK_US_PER_BYTE; }

// Drops the consumed edges from the list (level_at counts list positions, so an odd number
// dropped flips closed0).
void compact() {
  if (!edge_cur) return;
  closed0 ^= (edge_cur & 1) != 0;
  for (int i = edge_cur; i < nedges; ++i) edges[i - edge_cur] = edges[i];
  nedges -= edge_cur; edge_cur = 0;
}
// Moves the chatter generator's edges up to `upto` into the list. Edges that are already in
// the past (the input was disarmed meanwhile) are only counted for the level.
void feed(uint64_t upto) {
  const uint64_t period = param[P_CHATTER_PERIOD], t1 = param[P_CHATTER_T1];
  if (!period) return;
  while (gen_t < t1) {
    const uint64_t t = gen_t + (gen_back ? param[P_CHATTER_WIDTH] : 0u);
    if (t > upto) return;
    if (t <= now_t) {
      closed0 = !closed0;
    } else {
      if (nedges >= EDGE_MAX) compact();
      if (nedges >= EDGE_MAX || (nedges && t <= edges[nedges - 1])) return;
      edges[nedges++] = t;
    }
    if (gen_back) gen_t += period;
    gen_back = !gen_back;
  }
}

int f_erase(void *, uint32_t addr) {
  if (nerase < ERASE_MAX) erases[nerase] = {now_t + busy, addr, 0};
  ++nerase;
  busy += param[P_ERASE_US];
  if (param[P_ERASE_FAIL_AT] && (uint32_t)nerase == param[P_ERASE_FAIL_AT]) return -1;
  if ((addr & (PIMG_SECTOR_SIZE - 1)) || addr >= PIMG_FLASH_SIZE) { ++bad_ops; return -1; }
  memset(flash + addr, 0xFF, PIMG_SECTOR_SIZE);
  return 0;
}
int f_program(void *, uint32_t addr, const uint8_t *d, uint32_t n) {
  ++nprogram;
  if (addr >= PIMG_FLASH_SIZE || n > PIMG_FLASH_SIZE - addr) { ++bad_ops; return -1; }
  // Fails programs covering P_PROG_FAIL_ADDR after letting P_PROG_FAIL_SKIP of them pass.
  if (param[P_PROG_FAIL_ADDR] - addr < n && !(param[P_PROG_FAIL_SKIP] && param[P_PROG_FAIL_SKIP]--)) return -1;
  busy += 10 + n / 4 * 9;  // CC13x0: roughly 9 us per 32-bit word
  for (uint32_t i = 0; i < n; ++i) {
    if (d[i] & ~flash[addr + i]) ++nor_violations;  // would need a 0 -> 1 transition
    flash[addr + i] &= d[i];
    if (addr + i == param[P_STUCK_ADDR]) flash[addr + i] |= 1u;  // bit 0 stuck at 1
  }
  return 0;
}
uint16_t f_battery(void *) { ++battery_reads; return (uint16_t)param[P_BATTERY]; }
void f_reboot(void *) { rebooted = true; ++reboots; }
// Contact simulator hook (probe_platform_t.sim): records the calls, answers sim_result.
uint32_t sim_count, sim_arg_last, sim_result;
uint8_t f_sim(void *, uint8_t arg) { ++sim_count; sim_arg_last = arg; return (uint8_t)sim_result; }
// Remote DC/DC hooks (probe_platform_t.dcdc, .dcdc_block): record the calls, answer dcdc_res / dcdc_det, and
// fill the block with dcdc_blk.
uint32_t dcdc_count, dcdc_res, dcdc_det, dcdc_busy_last, dcdc_id_last, dcdc_n_last, dcdc_blocks;
uint8_t dcdc_args_last[8];
link_dcdc_t dcdc_blk;
uint8_t f_dcdc(void *, uint8_t id, const uint8_t *a, uint8_t n, uint8_t busy, uint8_t *det) {
  ++dcdc_count; dcdc_id_last = id; dcdc_n_last = n; dcdc_busy_last = busy;
  for (unsigned i = 0; i < 8u; ++i) dcdc_args_last[i] = i < n ? a[i] : 0u;
  *det = (uint8_t)dcdc_det;
  return (uint8_t)dcdc_res;
}
void f_dcdc_block(void *, link_dcdc_t *out) { ++dcdc_blocks; *out = dcdc_blk; }

void log_action(const probe_action_t *a) {
  if (nlog >= LOG_MAX) return;
  Entry &e = logbuf[nlog++];
  memset(&e, 0, sizeof e);
  e.t_issue = e.t_start = issue_t; e.now32 = clock32(issue_t);
  e.wake_at = a->wake_at_us; e.rx_window = a->rx_window_us;
  e.kind = (uint8_t)a->kind; e.tx_len = a->tx_len;
  e.bits = (uint8_t)((a->led_on ? B_LED : 0) | (a->contact_irq ? B_IRQ : 0) | (a->abort_on_contact ? B_ABORT : 0) |
                     (a->long_sleep ? B_LONG : 0) | (a->tx_at_valid ? B_SCHED : 0));
  e.mode = (uint8_t)probe_mode(&core); e.trig = probe_trig_count(&core);
  if (a->kind == PROBE_ACT_TX) memcpy(e.tx, a->tx, a->tx_len);
}

void step(probe_event_t *ev) {
  prev_sleep = core.act.kind == PROBE_ACT_SLEEP || ev->kind == PROBE_EV_BOOT;
  const bool was_armed = core.act.contact_irq || ev->kind == PROBE_EV_BOOT;  // the platform arms before BOOT
  busy = 0;
  const probe_action_t *a = probe_step(&core, ev);
  issue_t = now_t + busy;
  feed(issue_t + 1000000u);
  arm_t = NEVER;
  if (a->contact_irq && !was_armed) {
    // Armed when the action starts: edges until then happened with the input disarmed, and a
    // contact that already reads closed counts as an edge now.
    while (edge_cur < nedges && edges[edge_cur] <= issue_t) ++edge_cur;
    if (level_at(issue_t)) arm_t = issue_t;
  }
  log_action(a);
}

// Executes the pending action up to its ending event and steps the core.
// Returns 0 if that event would come after `until` (nothing is committed, so the test can
// still add edges or frames before it), 1 if a TX finished and its reply window needs a
// station decision (reply()), 2 after a step. Once a reply was given the window always
// completes, even past `until`.
int advance(uint64_t until) {
  feed(later(now_t, issue_t) + 1000000u);  // a horizon longer than any armed action
  const probe_action_t &a = core.act;
  Entry &L = logbuf[nlog - 1];
  const bool armed = a.contact_irq;
  const uint64_t e = first_edge();
  // If e ends this action: the arm edge at once (no interrupt), a real edge after the latency.
  const uint64_t abort_t = arm_t != NEVER ? arm_t : later(e + param[P_IRQ_LAT], issue_t);
  probe_ev_kind_t kind = PROBE_EV_RX_TIMEOUT;
  uint64_t te = 0, ts = issue_t, fs = NEVER;
  bool got = false, aborted = false;
  const uint8_t *frame = nullptr; uint32_t flen = 0; int8_t rssi = 0;
  if (a.kind == PROBE_ACT_SLEEP) {
    const int32_t d = (int32_t)(a.wake_at_us - clock32(issue_t));
    const uint64_t tw = d > 0 ? issue_t + (uint64_t)d : issue_t;
    if (armed && e <= tw) { kind = PROBE_EV_CONTACT; te = abort_t; }
    else { kind = PROBE_EV_WAKE; te = tw; }
    if (te > until) return 0;
  } else if (a.kind == PROBE_ACT_TX && !awaiting) {
    ts = issue_t + param[prev_sleep ? P_LEAD_COLD : P_LEAD_HOT];
    if (a.tx_at_valid) {  // scheduled start: not before tx_at_us (a time already passed: at once)
      const int32_t d = (int32_t)(a.tx_at_us - clock32(issue_t));
      if (d > 0) ts = later(ts, issue_t + (uint64_t)d);
    }
    const uint64_t tend = ts + air_us(a.tx[0] + 1u);
    if (armed && a.abort_on_contact && e <= tend) { kind = PROBE_EV_CONTACT; te = abort_t; aborted = true; }
    else if (!a.rx_window_us) { kind = PROBE_EV_TX_DONE; te = tend; }
    else {
      if (tend > until) return 0;
      L.t_start = last_tx_start = ts;
      awaiting = true; win0 = tend; win1 = tend + a.rx_window_us; reply_len = 0;
      return 1;
    }
    if (te > until) return 0;
    if (!aborted) last_tx_start = ts;
  } else {
    if (a.kind == PROBE_ACT_TX) {  // reply window after a TX: the station's answer
      ts = L.t_start;
      if (reply_len) { fs = win0 + reply_delay; frame = reply_buf; flen = reply_len; rssi = reply_rssi; }
    } else {                       // plain RX (sniff): the repeating frame, if any
      win0 = ts = issue_t + param[P_RX_LEAD]; win1 = win0 + a.rx_window_us;
      if (cyc_len && cyc_t1 >= win0) {
        fs = cyc_t0;
        if (win0 > cyc_t0) fs = cyc_t0 + (win0 - cyc_t0 + cyc_period - 1) / cyc_period * cyc_period;
        if (fs > cyc_t1) fs = NEVER;
        frame = cyc_buf; flen = cyc_len; rssi = cyc_rssi;
      }
    }
    got = fs != NEVER && fs >= win0 && fs + SYNC_US <= win1;
    te = got ? fs + air_us(flen) : win1;
    kind = got ? PROBE_EV_RX_FRAME : PROBE_EV_RX_TIMEOUT;
    if (armed && a.abort_on_contact && e <= te) { kind = PROBE_EV_CONTACT; te = abort_t; got = false; aborted = true; }
    if (a.kind == PROBE_ACT_RX && te > until) return 0;
    awaiting = false;
  }
  // Commit.
  L.t_start = ts; L.t_end = te; L.ev_kind = (uint8_t)kind;
  if (aborted) L.bits |= B_ABORTED;
  if (got) { memcpy(rx_buf, frame, flen); L.bits |= B_GOT; L.rx_type = flen > 1 ? frame[1] : 0; }
  probe_event_t ev;
  memset(&ev, 0, sizeof ev);
  ev.kind = kind; ev.now_us = clock32(te); ev.tx_start_us = clock32(last_tx_start);
  if (armed) {
    ev.contact_closed = level_at(te);
    if (arm_t != NEVER) { ev.edge_seen = ev.edge_at_arm = true; ev.edge_first_us = ev.edge_us = clock32(arm_t); }
    for (int i = edge_cur; i < nedges && edges[i] <= te; ++i) {
      if (!ev.edge_seen) ev.edge_first_us = clock32(edges[i]);
      ev.edge_seen = true; ev.edge_us = clock32(edges[i]);
    }
    ev.edge_first_us += param[P_FIRST_SKEW];  // fault injection: an inconsistent first edge
  } else {
    ev.contact_closed = true;  // input disarmed: pulled down, reads like a closed contact
  }
  while (edge_cur < nedges && edges[edge_cur] <= te) ++edge_cur;  // consumed (or lost while disarmed)
  arm_t = NEVER;
  if (got) { ev.rx = rx_buf; ev.rx_len = (uint8_t)flen; ev.rssi = rssi; }
  const bool diag = diag_set;
  if (a.kind != PROBE_ACT_SLEEP) diag_set = false;  // used by this radio action (or lost with its abort)
  if (kind == PROBE_EV_RX_FRAME || kind == PROBE_EV_RX_TIMEOUT) {
    if (diag) { ev.rx_bad = diag_bad; ev.rx_sync = diag_sync; ev.rx_bad_rssi = diag_bad_rssi; }
    else ev.rx_sync = got ? 1u : 0u;
  }
  now_t = te;
  step(&ev);
  return 2;
}
}  // namespace

extern "C" {
void reset(unsigned start, unsigned closed) {
  memset(&core, 0, sizeof core);
  probe_default_config(&cfg);
  memset(flash, 0xFF, sizeof flash);
  memset(param, 0, sizeof param);
  param[P_LEAD_COLD] = 900; param[P_LEAD_HOT] = 150; param[P_RX_LEAD] = 300; param[P_IRQ_LAT] = 25;
  param[P_BATTERY] = 3000; param[P_ERASE_US] = 8000;
  param[P_PROG_FAIL_ADDR] = param[P_STUCK_ADDR] = 0xFFFFFFFFu; param[P_PROBE_ID] = 0x12345678u;
  base = start; closed0 = closed != 0;
  now_t = issue_t = busy = 0; nedges = edge_cur = 0; nlog = nerase = 0; arm_t = NEVER; gen_t = 0; gen_back = false;
  rebooted = awaiting = false; prev_sleep = true;
  battery_reads = reboots = nprogram = nor_violations = bad_ops = 0;
  reply_len = cyc_len = 0;
  plat.ctx = nullptr; plat.flash = flash; plat.flash_erase = f_erase; plat.flash_program = f_program;
  plat.battery_mv = f_battery; plat.reboot = f_reboot;
  plat.tx_sched_us[0] = plat.tx_sched_us[1] = 0;
  plat.sim = nullptr;  // no contact simulator unless sim_mode() turns it on
  sim_count = sim_arg_last = 0; sim_result = LINK_DR_APPLIED;
  plat.dcdc = nullptr; plat.dcdc_block = nullptr;  // no remote DC/DC controller unless dcdc_mode() turns it on
  dcdc_count = dcdc_busy_last = dcdc_id_last = dcdc_n_last = dcdc_blocks = 0; dcdc_res = LINK_DR_ACCEPTED; dcdc_det = 0;
  memset(&dcdc_blk, 0, sizeof dcdc_blk);
  diag_set = false;
}
void set_param(unsigned id, unsigned value) {
  if (id >= P_COUNT) return;
  param[id] = value;
  if (id == P_SCHED_HOT || id == P_SCHED_COLD) plat.tx_sched_us[id == P_SCHED_COLD] = (uint16_t)value;
  if (id >= P_CHATTER_T0 && id <= P_CHATTER_WIDTH) { gen_t = param[P_CHATTER_T0]; gen_back = false; }  // (re)starts the generator
}
void set_cfg(unsigned index, unsigned value) {
  if (index < sizeof cfg / sizeof(uint32_t)) reinterpret_cast<uint32_t *>(&cfg)[index] = value;
}
unsigned get_cfg(unsigned index) { return reinterpret_cast<uint32_t *>(&cfg)[index]; }
unsigned flash_ptr() { return (unsigned)(uintptr_t)flash; }
unsigned scratch_ptr() { return (unsigned)(uintptr_t)scratch; }
unsigned log_ptr() { return (unsigned)(uintptr_t)logbuf; }
unsigned log_count() { return (unsigned)nlog; }
// Drops all finished records; the pending action stays as record 0.
void log_clear() { if (nlog) { logbuf[0] = logbuf[nlog - 1]; nlog = 1; } }
unsigned erase_ptr() { return (unsigned)(uintptr_t)erases; }
unsigned erase_count() { return (unsigned)nerase; }
unsigned long long now() { return now_t; }
// Adds a contact edge (level toggle) at simulated time t; edges must be in order and not
// in the past.
unsigned edge(unsigned long long t) {
  if (nedges >= EDGE_MAX) compact();
  if (nedges >= EDGE_MAX || t <= now_t || (nedges && t <= edges[nedges - 1])) return 0;
  edges[nedges++] = t;
  return 1;
}
// Repeats the frame in scratch[0..len) every period us from t0 to t1 (for plain RX).
void cycle(unsigned long long t0, unsigned long long t1, unsigned period, unsigned len, int rssi) {
  memcpy(cyc_buf, scratch, len > 64 ? 64 : len);
  cyc_t0 = t0; cyc_t1 = t1; cyc_period = period ? period : 1; cyc_len = len > 64 ? 64 : len; cyc_rssi = (int8_t)rssi;
}
// Station answer for the pending reply window: scratch[0..len) starting delay us after
// the probe frame ends. len = 0: no answer.
void reply(unsigned delay, unsigned len, int rssi) {
  memcpy(reply_buf, scratch, len > 64 ? 64 : len);
  reply_delay = delay; reply_len = len > 64 ? 64 : len; reply_rssi = (int8_t)rssi;
}
// Boots the core from `slot` (reset after power-up, OTA or trial timeout).
void init(unsigned slot, unsigned reset_reason) {
  ident.probe_id = param[P_PROBE_ID]; ident.running_slot = (uint8_t)slot; ident.reset_reason = (uint8_t)reset_reason;
  probe_init(&core, &cfg, &plat, &ident);
  rebooted = awaiting = false;
  nlog = 0;  // the caller has read the log; the action pending at the reboot never ends
  probe_event_t ev;
  memset(&ev, 0, sizeof ev);
  ev.kind = PROBE_EV_BOOT; ev.now_us = clock32(now_t); ev.contact_closed = level_at(now_t);
  // Armed before the first sample: a closed contact is an edge at the arm time.
  ev.edge_seen = ev.edge_at_arm = ev.contact_closed; ev.edge_first_us = ev.edge_us = ev.now_us;
  arm_t = NEVER;
  step(&ev);
}
// Runs events up to simulated time `until`. 0 = the next event is later, 1 = reply window
// pending, 2 = rebooted, 3 = log full.
unsigned run(unsigned long long until) {
  while (!rebooted) {
    if (nlog >= LOG_MAX) return 3;
    const int r = advance(until);
    if (r < 2) return (unsigned)r;
  }
  return 2;
}
// Executes exactly one action whatever its end time (1 = reply window pending: answer
// with reply() and call again; 2 = rebooted).
unsigned step1() {
  if (rebooted) return 2;
  const int r = advance(NEVER);
  return r == 1 ? 1u : rebooted ? 2u : 0u;
}
// The bootloader's decision on the current flash (pimg_select_boot), applied with NOR
// semantics: marks reject_slot rejected and clears one trial bit for a trial boot.
// Returns kind | slot << 8 | reject_slot << 16.
unsigned boot() {
  bool valid[2]; pimg_header_t h[2];
  for (uint8_t s = 0; s < 2; ++s) {
    valid[s] = pimg_image_ok(flash + pimg_slot_base(s), s);
    pimg_parse(flash + pimg_slot_base(s), &h[s]);
  }
  const pimg_boot_t r = pimg_select_boot(valid, h);
  if (r.reject_slot < 2) for (int i = 0; i < 4; ++i) flash[pimg_slot_base(r.reject_slot) + PIMG_OFF_REJECTED + i] = 0;
  if (r.kind == PIMG_BOOT_TRIAL) {
    uint8_t *w = flash + pimg_slot_base(r.slot) + PIMG_OFF_TRIAL;
    for (int i = 0; i < 8; ++i) if (*w & (1u << i)) { *w &= (uint8_t)~(1u << i); break; }
  }
  return (unsigned)r.kind | (unsigned)r.slot << 8 | (unsigned)r.reject_slot << 16;
}
unsigned mode() { return probe_mode(&core); }
unsigned linked() { return probe_linked(&core); }
unsigned trial() { return probe_trial(&core); }
unsigned trig() { return probe_trig_count(&core); }
unsigned ota_offset() { return probe_ota_offset(&core); }
EXPORT(service) unsigned service() { return probe_service(&core); }
// Remote parameters and directives (protocol 4). cfg_word: the config in force (get_cfg is the
// config given to the next init()).
EXPORT(cfg_word) unsigned cfg_word(unsigned index) {
  return index < sizeof core.cfg / sizeof(uint32_t) ? reinterpret_cast<const uint32_t *>(&core.cfg)[index] : 0xDEADBEEFu;
}
EXPORT(cfg_id) unsigned cfg_id() { return probe_cfg_id(&core); }
EXPORT(cfg_state) unsigned cfg_state() { return probe_cfg_state(&core); }
// Bit 31: an AWAKE runs; the end in the core's clock otherwise in awake_end().
EXPORT(awake_on) unsigned awake_on() { return probe_awake(&core, nullptr); }
EXPORT(awake_end) unsigned awake_end() { uint32_t e = 0; probe_awake(&core, &e); return e; }
// Last directive handled: dir_id | result << 8 | det << 16 (result = the dir_res byte).
EXPORT(dir_state) unsigned dir_state() { return core.dir_id | (unsigned)core.dir_res << 8 | (unsigned)core.dir_det << 16; }
// Contact simulator hook for the next init(): enabled = plat.sim set, result = what it answers.
EXPORT(sim_mode) void sim_mode(unsigned enabled, unsigned result) { plat.sim = enabled ? f_sim : nullptr; sim_result = result; }
// The shared parameter table (LinkProtocol.h link_cfg_field): k 0 def, 1 min, 2 max, 3 zero_ok,
// 4 scale; 0xDEADBEEF past the table.
EXPORT(cfg_field) unsigned cfg_field(unsigned i, unsigned k) {
  link_cfg_range_t r;
  if (!link_cfg_field(i, &r)) return 0xDEADBEEFu;
  const unsigned v[] = {r.def, r.min, r.max, r.zero_ok, r.scale};
  return k < 5 ? v[k] : 0xDEADBEEFu;
}
EXPORT(sim_calls) unsigned sim_calls() { return sim_count; }
EXPORT(sim_last) unsigned sim_last() { return sim_arg_last; }
// Remote DC/DC hooks for the next init(): enabled = plat.dcdc and plat.dcdc_block set; result and det: what the
// hook answers (changeable at any time).
EXPORT(dcdc_mode) void dcdc_mode(unsigned enabled, unsigned result, unsigned det) {
  plat.dcdc = enabled ? f_dcdc : nullptr; plat.dcdc_block = enabled ? f_dcdc_block : nullptr;
  dcdc_res = result; dcdc_det = det;
}
EXPORT(dcdc_calls) unsigned dcdc_calls() { return dcdc_count; }
// The last hook call: k 0 busy, 1 dir_id, 2 n, 3.. the argument bytes; 99 the block hook's calls.
EXPORT(dcdc_last) unsigned dcdc_last(unsigned k) {
  if (k == 99) return dcdc_blocks;
  const unsigned v[] = {dcdc_busy_last, dcdc_id_last, dcdc_n_last};
  return k < 3 ? v[k] : k < 11 ? dcdc_args_last[k - 3] : 0xDEADBEEFu;
}
// The block the hook fills from now on: its 8 wire bytes at scratch + 192 (read with link_get_dcdc).
EXPORT(dcdc_block_set) void dcdc_block_set() { link_get_dcdc(scratch + 192, &dcdc_blk); }
// probe_report(): the platform's status in the tail changed.
EXPORT(core_report) void core_report() { probe_report(&core); }
// Why the core asked for the reboot (probe_reboot_cause: 0 none, 1 OTA, 2 RESET, 3 trial expiry, 4 end of a
// never-confirm trial, 5 a closure cut by the trial reset).
EXPORT(reboot_cause) unsigned reboot_cause() { return probe_reboot_cause(&core); }
// The boot HELLO phase runs (probe_boot_hello).
EXPORT(boot_hello) unsigned boot_hello() { return probe_boot_hello(&core); }
unsigned stat(unsigned id) {
  const unsigned v[] = {battery_reads, reboots, nprogram, nor_violations, bad_ops, (unsigned)nerase};
  return id < sizeof v / sizeof v[0] ? v[id] : 0;
}
// ---- RX quality (protocol 5) ---------------------------------------------------------------------
// The receiver counts of the next RX event (rx_bad, rx_sync, rx_bad_rssi), one shot.
EXPORT(rx_diag) void rx_diag(unsigned bad, unsigned sync, int bad_rssi) {
  diag_set = true; diag_bad = (uint8_t)bad; diag_sync = (uint8_t)sync; diag_bad_rssi = (int8_t)bad_rssi;
}
// probe_rxq(): 0 win, 1 ok, 2 bad, 3 silent, 4 losses, 5 checkins, 6 links, 7 rseq, 8 snf_cur,
// 9 snf_bad_cur, 10 snf_last, 11 snf_bad_last, 12 req, 13 out, 14 peer, 15 gap_run, 16 p_rssi_min,
// 17 p_rssi_max, 18 p_bad_rssi, 19 p_rssi_n, 20 p_rssi_sum, 21 p_gap_us, 22 i_rssi_min, 23 i_rssi_max,
// 24 i_bad_rssi, 25 i_rssi_n, 26 i_rssi_sum, 27 i_gap_us, 28 gap_boot_us, 29 last_ok_us,
// 30 last_gap_us, 31 probe_last_rssi (signed values as int).
EXPORT(rxq) int rxq(unsigned k) {
  const probe_rxq_t *q = probe_rxq(&core);
  const int v[] = {q->win, q->ok, q->bad, q->silent, q->losses, q->checkins, q->links, q->rseq, q->snf_cur, q->snf_bad_cur,
                   q->snf_last, q->snf_bad_last, q->req, q->out, q->peer, q->gap_run, q->p_rssi_min, q->p_rssi_max,
                   q->p_bad_rssi, q->p_rssi_n, (int)q->p_rssi_sum, (int)q->p_gap_us, q->i_rssi_min, q->i_rssi_max,
                   q->i_bad_rssi, q->i_rssi_n, (int)q->i_rssi_sum, (int)q->i_gap_us, (int)q->gap_boot_us,
                   (int)q->last_ok_us, (int)q->last_gap_us, probe_last_rssi(&core)};
  return k < sizeof v / sizeof v[0] ? v[k] : (int)0xDEADBEEF;
}
// probe_rxq_interval() at the core time of the last event (k 0 calls it and returns rssi_min), then
// k 1 rssi_avg, 2 rssi_max, 3 bad_rssi, 4 gap_us, 5 gap_boot_us of that call.
static probe_rxq_ivl_t ivl;
EXPORT(rxq_interval) int rxq_interval(unsigned k) {
  if (k == 0) probe_rxq_interval(&core, clock32(now_t), &ivl);
  const int v[] = {ivl.rssi_min, ivl.rssi_avg, ivl.rssi_max, ivl.bad_rssi, (int)ivl.gap_us, (int)ivl.gap_boot_us};
  return k < sizeof v / sizeof v[0] ? v[k] : (int)0xDEADBEEF;
}
// LinkProtocol.h locator: link_crc_locate(len, syn), and link_crc_fix() on scratch[0..n).
EXPORT(crc_locate) int crc_locate(unsigned len, unsigned syn) { return link_crc_locate((uint8_t)len, (uint16_t)syn); }
EXPORT(crc_fix) int crc_fix(unsigned n) { return link_crc_fix(scratch, n > sizeof scratch ? sizeof scratch : n); }
// link_append_rxq(): the frame in scratch[0..), the block given as its 23 wire bytes at scratch + 128
// (read with link_get_rxq); returns the new size.
EXPORT(rxq_append) unsigned rxq_append() {
  link_rxq_t q;
  link_get_rxq(scratch + 128, &q);
  return (unsigned)link_append_rxq(scratch, &q);
}
// link_decode() of scratch[0..n): k 0 decodes and returns ok | has_tail << 1 | has_rxq << 2; k 1..17
// the decoded block's fields in wire order (layout, rseq, win, ok, bad, silent, rssi_min, rssi_avg,
// rssi_max, bad_rssi, gap, gap_boot, losses, checkins, links, snf, snf_bad).
static link_msg_t dec;
static bool dec_ok;
EXPORT(rxq_decode) int rxq_decode(unsigned n, unsigned k) {
  if (k == 0) {
    dec_ok = link_decode(scratch, n, &dec);
    return (dec_ok ? 1 : 0) | (dec_ok && dec.has_tail ? 2 : 0) | (dec_ok && dec.has_rxq ? 4 : 0);
  }
  const link_rxq_t &q = dec.rxq;
  const int v[] = {q.layout, q.rseq, q.win, q.ok, q.bad, q.silent, q.rssi_min, q.rssi_avg, q.rssi_max, q.bad_rssi, q.gap,
                   q.gap_boot, q.losses, q.checkins, q.links, q.snf, q.snf_bad};
  return k - 1 < sizeof v / sizeof v[0] ? v[k - 1] : (int)0xDEADBEEF;
}
}
