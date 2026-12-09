// Portable probe logic for the CC1310 probe board. See probe_core.h and docs/probe-link.md.
//
// probe_step() maps (state, event) to the next action. It never waits; the only slow calls
// are flash erase/program through the platform (OTA and trial confirmation). Every time
// comparison is a signed 32-bit difference, so the microsecond clock may wrap anywhere.
#include "probe_core.h"

/* Probe-local default that LinkProtocol.h does not define (OTA safety: never remote). */
#define PROBE_OTA_RETRY_LIMIT            20u
/* Boot HELLO phase (probe_config_t.boot_hello_us): a HELLO every second +- 100 ms. The jitter
   keeps a probe whose HELLOs keep meeting a station's WAKE frames (or another probe's HELLOs)
   from meeting them every time. */
#define PROBE_BOOT_HELLO_PERIOD_US  1000000u
#define PROBE_BOOT_HELLO_JITTER_US   100000u
typedef char probe_boot_hello_jitter_check[PROBE_BOOT_HELLO_JITTER_US < PROBE_BOOT_HELLO_PERIOD_US / 2u ? 1 : -1];

/* Initial guesses for the delay from returning a TX action to the first preamble bit.
   From sleep the platform must start the 24 MHz crystal and the RF core first. They are
   replaced by measurements (event tx_start_us) after the first TX of each kind, so
   TRIGGERED.age_us tracks the real platform. */
#define TX_LEAD_HOT_US      200u
#define TX_LEAD_COLD_US    1000u
#define TX_LEAD_MAX_US    20000u  /* larger measurements are treated as platform glitches */
#define RESULT_REPEATS        3u  /* every OTA_RESULT is sent this many times back to back (again after a closure) */
/* CC13x0 flash rows tolerate only a limited number of program operations between erases;
   a failing confirm write is not retried forever on the same header row. */
#define CONFIRM_TRIES         3u
/* Long closures: the edge is kept at most trigger_slow_us + this old (more than the
   65.535 s closed_ms saturation). */
#define EDGE_HOLD_US  100000000u
/* Chatter: after a closure the contact keeps toggling (noise on the input). From the first
   opening edge until the contact has read closed with no edge for this long, the contact is
   "unsettled"; a release still not debounced this long after that first opening edge does
   not hold up the closed-contact schedule any more. */
#define RELEASE_CHATTER_US 20000u
/* RX quality: a running gap is kept at most this old (like EDGE_HOLD_US), so since() stays valid
   and gaps saturate at 2000 s (an unlinked AWAKE lasts at most 1800 s). */
#define RXQ_GAP_HOLD_US 2000000000u

static int32_t since(uint32_t now, uint32_t t) { return (int32_t)(now - t); }
static bool reached(uint32_t now, uint32_t t) { return since(now, t) >= 0; }
static uint16_t sat16(int32_t v) { return v <= 0 ? 0u : v >= 0xFFFF ? 0xFFFFu : (uint16_t)v; }
static const uint8_t k_zero[4] = {0, 0, 0, 0};
/* probe_config_t member of each remote parameter, in the wire order of link_cfg_field(). */
static const uint8_t k_cfg_off[LINK_CFG_N] = {
  offsetof(probe_config_t, link_timeout_us), offsetof(probe_config_t, trigger_burst_frames),
  offsetof(probe_config_t, release_debounce_us), offsetof(probe_config_t, released_repeats),
  offsetof(probe_config_t, led_period_us), offsetof(probe_config_t, led_period_closed_us),
  offsetof(probe_config_t, battery_period_us), offsetof(probe_config_t, led_period_service_us),
  offsetof(probe_config_t, service_blink_us)};

void probe_default_config(probe_config_t *k) {
  k->heartbeat_period_us = LINK_HEARTBEAT_PERIOD_US;
  k->ack_every_n = LINK_ACK_EVERY_N;
  k->ack_window_us = LINK_ACK_WINDOW_US;
  k->ota_window_us = LINK_OTA_WINDOW_US;
  k->sniff_period_us = LINK_SNIFF_PERIOD_US;
  k->sniff_window_us = LINK_SNIFF_WINDOW_US;
  k->first_link_timeout_us = LINK_PROBE_FIRST_LINK_US;
  k->link_timeout_us = LINK_PROBE_LINK_TIMEOUT_US;
  k->trigger_burst_frames = LINK_TRIGGER_BURST_FRAMES;
  k->trigger_slow_period_us = LINK_TRIGGER_SLOW_PERIOD_US;
  k->trigger_slow_us = LINK_TRIGGER_SLOW_US;
  k->release_debounce_us = LINK_RELEASE_DEBOUNCE_US;
  k->released_repeats = LINK_RELEASED_REPEATS;
  k->trial_confirm_us = LINK_TRIAL_CONFIRM_US;
  k->led_period_us = LINK_PROBE_LED_PERIOD_US;
  k->led_period_closed_us = LINK_PROBE_LED_PERIOD_CLOSED_US;
  k->battery_period_us = LINK_PROBE_BATTERY_PERIOD_US;
  k->ota_retry_limit = PROBE_OTA_RETRY_LIMIT;
  k->led_period_service_us = LINK_PROBE_LED_PERIOD_SERVICE_US;
  k->service_blink_us = LINK_PROBE_SERVICE_BLINK_US;
  k->boot_hello_us = 0;  /* off unless the platform sets it */
  k->boot_hello_period_us = PROBE_BOOT_HELLO_PERIOD_US;
  k->boot_hello_jitter_us = PROBE_BOOT_HELLO_JITTER_US;
  k->trial_defer_us = 0;
  k->trial_hold_us = 0;
}

void probe_init(probe_core_t *c, const probe_config_t *cfg, const probe_platform_t *plat,
                const probe_identity_t *id) {
  __builtin_memset(c, 0, sizeof *c);
  c->cfg = c->def = *cfg; c->plat = *plat; c->id = *id;
  c->booted = true;
  c->hello_on = cfg->boot_hello_us != 0;
  c->rng = id->probe_id ^ 0x9E3779B9u;  /* jitter differs between probes, repeats for one */
  if (!c->rng) c->rng = 1u;
  const uint8_t *h = plat->flash + pimg_slot_base(id->running_slot);
  c->fw_version = pimg_rd32(h + PIMG_OFF_FW_VERSION);
  c->running_seq = pimg_rd32(h + PIMG_OFF_SEQ);
  c->trial = pimg_is_set(pimg_rd32(h + PIMG_OFF_PENDING)) && !pimg_is_set(pimg_rd32(h + PIMG_OFF_CONFIRMED));
  c->last_rssi = LINK_RSSI_NONE;
  c->tx_lead_us[0] = TX_LEAD_HOT_US; c->tx_lead_us[1] = TX_LEAD_COLD_US;
  c->act.kind = PROBE_ACT_SLEEP;
  c->rxq.p_rssi_min = c->rxq.p_rssi_max = c->rxq.p_bad_rssi = LINK_RSSI_NONE;
  c->rxq.i_rssi_min = c->rxq.i_rssi_max = c->rxq.i_bad_rssi = LINK_RSSI_NONE;
}

probe_mode_t probe_mode(const probe_core_t *c) {
  if (c->sniff) return PROBE_MODE_SNIFF;
  if (c->ota_active) return PROBE_MODE_OTA;
  if (c->contact) return c->releasing ? PROBE_MODE_RELEASING : PROBE_MODE_TRIGGERED;
  return c->released_left ? PROBE_MODE_RELEASING : PROBE_MODE_ACTIVE;
}
bool probe_linked(const probe_core_t *c) { return c->linked; }
bool probe_trial(const probe_core_t *c) { return c->trial; }
uint8_t probe_trig_count(const probe_core_t *c) { return c->trig_count; }
uint32_t probe_ota_offset(const probe_core_t *c) { return c->ota_offset; }
bool probe_service(const probe_core_t *c) { return c->service; }
uint16_t probe_cfg_id(const probe_core_t *c) { return c->cfg_id; }
uint8_t probe_cfg_state(const probe_core_t *c) { return (uint8_t)(c->cfg_src | c->cfg_reason << 2); }
bool probe_awake(const probe_core_t *c, uint32_t *end_us) {
  if (end_us) *end_us = c->awake_end_us;
  return c->awake && !c->sniff;
}
uint8_t probe_reboot_cause(const probe_core_t *c) { return c->reboot_cause; }
bool probe_boot_hello(const probe_core_t *c) { return c->hello_slow; }
const probe_rxq_t *probe_rxq(const probe_core_t *c) { return &c->rxq; }
int8_t probe_last_rssi(const probe_core_t *c) { return c->last_rssi; }
void probe_report(probe_core_t *c) { c->report = true; }

/* ---- RX quality (protocol 5) --------------------------------------------------------------
   Every reply window that ends (HELLO, heartbeat with ACKWIN, OTA_REQ; not one a contact edge
   aborted) is classified: ok (a valid station reply), else bad (rejected entries, rx_bad), else
   silent (no sync word), else "other" (not stored: win - ok - bad - silent). The time without a
   valid reply runs from each reply (and from boot / WAKE) while active. Only counters: no clock
   read, no wait, no change of any frame until a protocol 5 station asks (LINK_R_RXQ). */
static void rxq_rssi(int8_t *mn, int8_t *mx, int32_t *sum, uint16_t *n, int8_t r) {
  if (!*n || r < *mn) *mn = r;
  if (!*n || r > *mx) *mx = r;
  if (*n != 0xFFFFu) { *sum += r; ++*n; }  /* saturates: the average of the first 65535 */
}
static uint32_t rxq_gap_now(const probe_core_t *c, uint32_t now) {
  if (!c->rxq.gap_run) return 0u;
  const int32_t g = since(now, c->rxq.last_ok_us);
  return g > 0 ? (uint32_t)g : 0u;
}
static void rxq_gap(probe_rxq_t *q, uint32_t g) {
  if (g > q->p_gap_us) q->p_gap_us = g;
  if (g > q->i_gap_us) q->i_gap_us = g;
  if (g > q->gap_boot_us) q->gap_boot_us = g;
}
static void rxq_period_reset(probe_rxq_t *q) {
  q->p_rssi_min = q->p_rssi_max = q->p_bad_rssi = LINK_RSSI_NONE;
  q->p_rssi_sum = 0; q->p_rssi_n = 0; q->p_gap_us = 0;
}
static void rxq_window(probe_core_t *c, const probe_event_t *ev, uint32_t now, bool reply) {
  probe_rxq_t *q = &c->rxq;
  q->win++;
  if (reply) {
    q->ok++;
    if (ev->rssi != LINK_RSSI_NONE) {
      rxq_rssi(&q->p_rssi_min, &q->p_rssi_max, &q->p_rssi_sum, &q->p_rssi_n, ev->rssi);
      rxq_rssi(&q->i_rssi_min, &q->i_rssi_max, &q->i_rssi_sum, &q->i_rssi_n, ev->rssi);
    }
    const int32_t g = since(now, q->last_ok_us);
    const uint32_t gap = g > 0 ? (uint32_t)g : 0u;
    rxq_gap(q, gap);
    q->last_gap_us = gap; q->last_ok_us = now;
  } else if (ev->rx_bad) {
    q->bad++;
    if (ev->rx_bad_rssi > q->p_bad_rssi) q->p_bad_rssi = ev->rx_bad_rssi;
    if (ev->rx_bad_rssi > q->i_bad_rssi) q->i_bad_rssi = ev->rx_bad_rssi;
  } else if (!ev->rx_sync) {
    q->silent++;
  }
}
static void rxq_sniff(probe_rxq_t *q, const probe_event_t *ev) {
  if (q->snf_cur != 0xFFu) q->snf_cur++;
  if (ev->rx_bad && q->snf_bad_cur != 0xFFu) q->snf_bad_cur++;
}
static uint16_t rxq_gap16(uint32_t us) {
  const uint32_t v = us / LINK_RXQ_GAP_UNIT_US;
  return v > 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)v;
}
/* The block as of now (built at TX time). */
static void rxq_block(const probe_core_t *c, uint32_t now, link_rxq_t *b) {
  const probe_rxq_t *q = &c->rxq;
  const uint32_t g = rxq_gap_now(c, now);
  b->layout = (uint8_t)LINK_RXQ_LAYOUT; b->rseq = q->rseq;
  b->win = q->win; b->ok = q->ok; b->bad = q->bad; b->silent = q->silent;
  if (q->p_rssi_n) {
    b->rssi_min = q->p_rssi_min; b->rssi_max = q->p_rssi_max;
    b->rssi_avg = (int8_t)(q->p_rssi_sum / (int32_t)q->p_rssi_n);
  } else {
    b->rssi_min = b->rssi_avg = b->rssi_max = LINK_RSSI_NONE;
  }
  b->bad_rssi = q->p_bad_rssi;
  b->gap = rxq_gap16(q->p_gap_us > g ? q->p_gap_us : g);
  b->gap_boot = rxq_gap16(q->gap_boot_us > g ? q->gap_boot_us : g);
  b->losses = q->losses; b->checkins = q->checkins; b->links = q->links;
  b->snf = q->snf_last; b->snf_bad = q->snf_bad_last;
}
void probe_rxq_interval(probe_core_t *c, uint32_t now, probe_rxq_ivl_t *out) {
  probe_rxq_t *q = &c->rxq;
  const uint32_t g = rxq_gap_now(c, now);
  if (q->i_rssi_n) {
    out->rssi_min = q->i_rssi_min; out->rssi_max = q->i_rssi_max;
    out->rssi_avg = (int8_t)(q->i_rssi_sum / (int32_t)q->i_rssi_n);
  } else {
    out->rssi_min = out->rssi_avg = out->rssi_max = LINK_RSSI_NONE;
  }
  out->bad_rssi = q->i_bad_rssi;
  out->gap_us = q->i_gap_us > g ? q->i_gap_us : g;
  out->gap_boot_us = q->gap_boot_us > g ? q->gap_boot_us : g;
  q->i_rssi_min = q->i_rssi_max = q->i_bad_rssi = LINK_RSSI_NONE;
  q->i_rssi_sum = 0; q->i_rssi_n = 0; q->i_gap_us = 0;
}

/* ---- Helpers ----------------------------------------------------------------------- */
static uint8_t flags(const probe_core_t *c) {
  uint8_t f = LINK_F_RFLAGS;  /* this image decodes ACK reply flags (protocol 2) */
  if (c->contact) f |= LINK_F_CONTACT;
  if (c->trial) f |= LINK_F_TRIAL;
  if (c->id.running_slot == PIMG_SLOT_B) f |= LINK_F_SLOT_B;
  if (c->battery_mv < LINK_LOWBAT_MV) f |= LINK_F_LOWBAT;
  if (c->linked) f |= LINK_F_LINKED;
  if (c->ota_active) f |= LINK_F_OTA;
  return f;
}

static void read_battery(probe_core_t *c, uint32_t now) {
  c->battery_mv = c->plat.battery_mv(c->plat.ctx);
  c->battery_at_us = now;
}

/* Program and read back through the memory-mapped view (catches stuck bits). */
static bool program_ok(probe_core_t *c, uint32_t addr, const uint8_t *d, uint32_t n) {
  c->slow_step = true;
  if (c->plat.flash_program(c->plat.ctx, addr, d, n)) return false;
  for (uint32_t i = 0; i < n; ++i) if (c->plat.flash[addr + i] != d[i]) return false;
  return true;
}

/* The LED is lit only during heartbeat / TRIGGERED / OTA_REQ transmissions, so a flash
   costs no wake-up. A frame within half a heartbeat period of the LED grid point takes the
   flash; this keeps exactly every Nth heartbeat even if the platform wakes a little early. */
static bool led_due(probe_core_t *c, uint32_t now, uint32_t period) {
  if (since(now, c->led_next_us) < -(int32_t)(c->cfg.heartbeat_period_us / 2u)) return false;
  c->led_next_us += period;
  if (reached(now, c->led_next_us)) c->led_next_us = now + period;
  return true;
}

/* Heartbeats (re)start at `at`, counting towards the next reply window from zero. */
static void restart_heartbeats(probe_core_t *c, uint32_t at) {
  c->next_hb_us = at; c->hb_count = 0; c->led_next_us = at;
}

/* ---- Remote parameters -------------------------------------------------------------------- */
/* Back to the compiled set (RAM only: nothing was ever written to flash). */
static void revert(probe_core_t *c, uint8_t reason) {
  c->cfg = c->def; c->cfg_id = 0; c->cfg_src = LINK_SRC_DEFAULTS; c->cfg_reason = reason;
  c->cfg_ripe = false; c->report = true;
}

/* On probation the link timeout is at most the compiled one: a set that breaks the link
   is dropped (check-in, sniff, revert) within that time. */
static uint32_t link_timeout(const probe_core_t *c) {
  return c->cfg_src == LINK_SRC_PROBATION && c->cfg.link_timeout_us > c->def.link_timeout_us ?
         c->def.link_timeout_us : c->cfg.link_timeout_us;
}

/* A block that passed link_cfg_check(). Built in a copy and taken in one assignment, so a
   half-applied set cannot exist. The active set again changes nothing (no new probation):
   retransmissions and a re-push after a station restart are harmless. */
static void apply_config(probe_core_t *c, const uint8_t *a, uint32_t now) {
  const uint16_t id = link_cfg_id(a);
  if (c->cfg_src != LINK_SRC_DEFAULTS && id == c->cfg_id) return;
  probe_config_t k = c->def;
  for (unsigned i = 0; i < LINK_CFG_N; ++i) {
    const uint16_t v = link_get16(a + 2u + 2u * i);
    link_cfg_range_t r;
    if (v != LINK_CFG_DEFAULT && link_cfg_field(i, &r))
      *(uint32_t *)(void *)((uint8_t *)&k + k_cfg_off[i]) = (uint32_t)v * r.scale;
  }
  c->cfg = k; c->cfg_id = id; c->cfg_src = LINK_SRC_PROBATION; c->cfg_reason = LINK_RV_NONE;
  c->cfg_ripe = false; c->cfg_at_us = now;
  c->link_deadline_us = now + link_timeout(c);
}

/* Every sniff entry restores the compiled set, so a sleeping probe always runs the compiled
   sniff timing and wakes with defaults. sleep_cmd: the station sent SLEEP (no failure). */
static void enter_sniff(probe_core_t *c, uint32_t now, bool sleep_cmd) {
  /* RX quality: the running gap ends here (frozen in sniff); a sniff the probe starts itself is
     an unanswered check-in (both callers with sleep_cmd false are check-in expiries). After one,
     the HELLO after the next WAKE carries the block once a protocol 5 station has asked since
     boot, so the station learns what happened before the loss. */
  if (c->rxq.gap_run) { rxq_gap(&c->rxq, rxq_gap_now(c, now)); c->rxq.gap_run = false; }
  if (!sleep_cmd) { c->rxq.losses++; if (c->rxq.peer) c->rxq.req = true; }
  if (c->cfg_src != LINK_SRC_DEFAULTS)
    revert(c, sleep_cmd ? LINK_RV_SLEEP : c->cfg_src == LINK_SRC_PROBATION ? LINK_RV_LINK_LOST : LINK_RV_LINK_TIMEOUT);
  c->awake = c->checkin = c->force_win = false;
  c->hello_on = c->hello_slow = false;  /* the boot HELLO phase never comes back */
  c->sniff = true;
  c->linked = c->contact = c->releasing = c->ota_active = c->hello_pending = c->service = false;
  c->released_left = c->result_left = 0;
  c->next_sniff_us = now + c->cfg.sniff_period_us;
}

/* Boot or WAKE: HELLO at once, then heartbeats; first-link timeout until a station reply. */
static void activate(probe_core_t *c, uint32_t now) {
  c->sniff = false; c->hello_pending = true;
  c->link_deadline_us = now + c->cfg.first_link_timeout_us;
  restart_heartbeats(c, now);
  c->led_next_us = now + c->cfg.heartbeat_period_us;  /* first heartbeat after HELLO flashes */
  read_battery(c, now);
  /* RX quality: a gap runs from here until the first reply; the sniff windows that led here. */
  c->rxq.last_ok_us = now; c->rxq.gap_run = true;
  c->rxq.snf_last = c->rxq.snf_cur; c->rxq.snf_bad_last = c->rxq.snf_bad_cur;
  c->rxq.snf_cur = c->rxq.snf_bad_cur = 0;
}

static void result(probe_core_t *c, uint8_t st) { c->result_status = st; c->result_left = RESULT_REPEATS; }
static void ota_end(probe_core_t *c, uint8_t st) { c->ota_active = false; result(c, st); }
static void ota_miss(probe_core_t *c) {
  if (++c->ota_retries >= c->cfg.ota_retry_limit) ota_end(c, LINK_OTA_TIMEOUT);
}

/* ---- Contact ------------------------------------------------------------------------ */
/* Called only when the event's contact fields are meaningful (input armed). */
static void contact_update(probe_core_t *c, const probe_event_t *ev, uint32_t now) {
  const probe_config_t *k = &c->cfg;
  const bool closed = ev->contact_closed;
  /* First and last edge since the previous event. A time after `now`, or a first edge
     after the last, cannot be right: the later valid time is used instead. */
  const uint32_t last = ev->edge_seen && since(now, ev->edge_us) >= 0 ? ev->edge_us : now;
  const uint32_t first = ev->edge_seen && since(last, ev->edge_first_us) >= 0 ? ev->edge_first_us : last;
  if (!c->contact) {
    if (!closed && !ev->edge_seen) return;
    /* New closure, without debounce, timed from its first edge (bounces may follow). An
       edge with the level already open again is a closure shorter than the interrupt
       latency: still one TRIGGERED, then the release from the last edge. */
    c->contact = true; c->releasing = c->unsettled = !closed;
    c->edge_us = first; c->open_since_us = c->unsettled_us = c->edge_last_us = last;
    /* A contact found closed when the input was armed has no real closure time: its TRIGGERED
       and RELEASED frames say so (age_us 0xFFFF). Only the platform's flag decides: a closed
       level without an edge in this event is a real edge whose interrupt came just after the
       event was taken (it arrives with the next one), so it is timed from now, a few us late. */
    c->edge_unknown = ev->edge_seen && ev->edge_at_arm;
    c->trig_count++; c->burst = 0;
    c->released_left = 0;
    c->checkin = false;  /* the closure moves the link deadline below: a later one asks again */
    /* Pending OTA_RESULT repeats start again and follow the RELEASED ones (active_next): the
       station still hears the result, and the reset after OK still waits for them. */
    if (c->result_left) c->result_left = RESULT_REPEATS;
    c->ota_active = false;  /* a closure aborts OTA at once; the slot stays unbootable */
    /* Heartbeats with CONTACT follow the burst one heartbeat period after the edge (after
       the slow repeats, if configured), counting towards the next reply window from zero. */
    c->next_hb_us = first + (k->trigger_slow_us ? k->trigger_slow_us : k->heartbeat_period_us);
    c->hb_count = 0; c->led_next_us = now;
    /* No reply windows until then: after that the station gets at least
       first_link_timeout_us before the link times out. */
    const uint32_t min_deadline = c->next_hb_us + k->first_link_timeout_us;
    if (since(c->link_deadline_us, min_deadline) < 0) c->link_deadline_us = min_deadline;
  } else {
    if (ev->edge_seen) c->edge_last_us = last;
    if (closed) {
      c->releasing = false;                         /* bounce: still the same closure */
      if (since(now, c->edge_last_us) >= (int32_t)RELEASE_CHATTER_US) c->unsettled = false;
    } else if (!c->releasing || ev->edge_seen) {
      if (!c->unsettled) { c->unsettled = true; c->unsettled_us = first; }
      c->releasing = true; c->open_since_us = last; /* (re)start the release debounce */
    }
    /* Chatter may outlast the 2^31 us reach of since(): keep its start just old enough. */
    if (c->unsettled && since(now, c->unsettled_us) > (int32_t)RELEASE_CHATTER_US)
      c->unsettled_us = now - RELEASE_CHATTER_US;
  }
}

/* ---- OTA client ---------------------------------------------------------------------- */
static void ota_offer(probe_core_t *c, const link_msg_t *m) {
  const uint8_t slot = m->u.ota_offer.slot;
  const uint32_t size = m->u.ota_offer.image_size;  /* header + body, as transferred */
  c->ota_version = m->u.ota_offer.fw_version;
  if (c->contact || c->trial) result(c, LINK_OTA_BUSY);
  else if (slot != pimg_other_slot(c->id.running_slot) || size < PIMG_HEADER_SIZE + 8u || size > PIMG_SLOT_SIZE)
    result(c, LINK_OTA_SLOT);
  else if (c->ota_version == c->fw_version) result(c, LINK_OTA_SAME);
  else {
    c->ota_active = true; c->ota_slot = slot; c->ota_size = size; c->ota_crc = m->u.ota_offer.body_crc32;
    c->ota_offset = 0; c->ota_retries = 0; c->ota_erased_to = pimg_slot_base(slot);
  }
}

static void ota_finish(probe_core_t *c) {
  const uint32_t base = pimg_slot_base(c->ota_slot);
  const uint8_t *h = c->plat.flash + base;
  uint8_t st = LINK_OTA_OK;
  bool fresh = true;  /* state words must still be erased: they are programmed below */
  for (uint32_t i = PIMG_OFF_SEQ; i < PIMG_OFF_REJECTED + 4u; ++i) fresh = fresh && h[i] == 0xFFu;
  if (!fresh || !pimg_header_ok(h, c->ota_slot) || pimg_rd32(h + PIMG_OFF_FW_VERSION) != c->ota_version ||
      pimg_rd32(h + PIMG_OFF_BODY_SIZE) + PIMG_HEADER_SIZE != c->ota_size)
    st = LINK_OTA_HEADER;
  else if (pimg_rd32(h + PIMG_OFF_BODY_CRC) != c->ota_crc || !pimg_image_ok(h, c->ota_slot))
    st = LINK_OTA_CRC;
  else {
    /* seq first, then pending: a power loss in between leaves a valid image that is not
       pending, which the bootloader only boots when nothing confirmed is left. */
    uint8_t w[4];
    link_put32(w, pimg_seq_valid(c->running_seq) ? c->running_seq + 1u : 1u);
    if (!program_ok(c, base + PIMG_OFF_SEQ, w, 4) || !program_ok(c, base + PIMG_OFF_PENDING, k_zero, 4))
      st = LINK_OTA_FLASH;
  }
  ota_end(c, st);
  if (st == LINK_OTA_OK && !c->reboot_pending) c->reboot_cause = PROBE_REBOOT_OTA;
  c->reboot_pending = st == LINK_OTA_OK;
}

static void ota_data(probe_core_t *c, const link_msg_t *m) {
  const uint32_t off = m->u.ota_data.offset;
  uint32_t n = m->u.ota_data.len;
  if (off != c->ota_offset) { ota_miss(c); return; }
  if (n > c->ota_size - off) n = c->ota_size - off;
  const uint32_t addr = pimg_slot_base(c->ota_slot) + off;
  /* Lazy erase: each sector is erased when its first byte arrives. Writes are sequential
     and end inside the inactive slot (offer size <= PIMG_SLOT_SIZE), so neither the
     running image nor the bootloader / CCFG sectors are ever touched. */
  while (addr + n > c->ota_erased_to) {
    c->slow_step = true;
    if (c->plat.flash_erase(c->plat.ctx, c->ota_erased_to)) { ota_end(c, LINK_OTA_FLASH); return; }
    c->ota_erased_to += PIMG_SECTOR_SIZE;
  }
  if (!program_ok(c, addr, m->u.ota_data.data, n)) { ota_end(c, LINK_OTA_FLASH); return; }
  c->ota_offset = off + n; c->ota_retries = 0;
  if (c->ota_offset == c->ota_size) ota_finish(c);
}

/* ---- Directives (protocol 4) ------------------------------------------------------------- */
/* Why a DC/DC switch-on cannot be taken now (the platform's hook, DCDC directive): a closure, its
   release debounce or repeats, OTA_RESULT repeats, OTA, a trial image; 0 = idle. A pending reboot is
   never seen here: active_next() runs it in the step that set it when the contact is open and no repeat
   is due, else in the step after the last RELEASED or OTA_RESULT repeat (they open no reply window), so
   every directive before it finds the closure or the repeats (MODE). The platform's own conditions name
   it anyway (probe_reboot_cause()). */
static uint8_t dcdc_busy(const probe_core_t *c) {
  if (c->contact || c->released_left || c->result_left) return LINK_DCW_MODE;
  if (c->ota_active) return LINK_DCW_OTA;
  if (c->trial) return LINK_DCW_TRIAL;
  return 0u;
}

/* Every op is idempotent or harmless when repeated (the active set again changes nothing,
   DEFAULTS on defaults neither, RESET sets a flag, AWAKE moves its end by at most a retry
   delay, SIM restarts a scenario, DCDC on restarts its lease from now and DCDC off is applied in
   every state), so there is no duplicate filter. The result goes into the status tail of the
   next frames; force_win opens a reply window at the next heartbeat for it. The trip path is
   untouched: contact_update() ran before this in the same step, and a closure makes everything
   but RESET, AWAKE and DCDC off BUSY. */
static void directive(probe_core_t *c, const link_msg_t *m, uint32_t now) {
  const uint8_t id = m->u.directive.dir_id, op = m->u.directive.op, n = m->u.directive.len;
  const uint8_t *a = m->u.directive.data;
  if (!id) return;
  /* c->contact also covers the release debounce; trial is checked after the confirm attempt. */
  const bool idle = !c->contact && !c->released_left && !c->result_left && !c->ota_active && !c->reboot_pending &&
                    !c->trial;
  uint8_t res = LINK_DR_APPLIED, det = 0;
  switch (op) {
    case LINK_D_CONFIG:
      if (!idle) res = LINK_DR_BUSY;
      else if ((res = link_cfg_check(a, n, &det)) == LINK_DR_APPLIED) apply_config(c, a, now);
      break;
    case LINK_D_DEFAULTS:
      if (!idle) res = LINK_DR_BUSY;
      else if (c->cfg_src != LINK_SRC_DEFAULTS) { revert(c, LINK_RV_DEFAULTS); c->link_deadline_us = now + c->cfg.link_timeout_us; }
      break;
    case LINK_D_RESET:  /* the reboot waits for the contact to open and the repeats (active_next) */
      if (c->ota_active) res = LINK_DR_BUSY;
      else {
        if (!c->reboot_pending) c->reboot_cause = PROBE_REBOOT_RESET;
        c->reboot_pending = true; res = LINK_DR_ACCEPTED;
      }
      break;
    case LINK_D_AWAKE:
      if (c->ota_active || c->reboot_pending) res = LINK_DR_BUSY;
      else if (n < 1u) res = LINK_DR_FORMAT;
      else if (a[0] > LINK_AWAKE_MAX_UNITS) res = LINK_DR_RANGE;
      else if (!a[0]) c->awake = false;
      else { c->awake = true; c->awake_end_us = now + (uint32_t)a[0] * LINK_AWAKE_UNIT_S * 1000000u; }
      break;
    case LINK_D_SIM:
      if (!idle) res = LINK_DR_BUSY;
      else if (n < 1u) res = LINK_DR_FORMAT;
      else if (!c->plat.sim) { res = LINK_DR_UNSUPPORTED; det = LINK_DU_BUILD; }
      else res = c->plat.sim(c->plat.ctx, a[0]);
      break;
    case LINK_D_DCDC:  /* the platform decides (gate, run-time conditions); off is always applied */
      if (n < 1u) res = LINK_DR_FORMAT;
      else if (!c->plat.dcdc) { res = LINK_DR_UNSUPPORTED; det = LINK_DU_BUILD; }
      else res = c->plat.dcdc(c->plat.ctx, id, a, n, dcdc_busy(c), &det);
      break;
    default: res = LINK_DR_UNSUPPORTED; det = LINK_DU_OP; break;
  }
  c->dir_id = id; c->dir_res = (uint8_t)((op & 0x0Fu) << 4 | res); c->dir_det = det;
  c->report = c->force_win = true;
}

/* ---- Received frames ------------------------------------------------------------------ */
/* A station reply may confirm a trial image now: always with trial_defer_us 0 (also during the
   wait after the expiry); never for a never-confirm trial; otherwise only from trial_defer_us
   until trial_confirm_us after boot (a reply in that span is 0 s old, so the "reply within the
   last 10 s" of the deferred confirmation holds by construction). */
static bool trial_may_confirm(const probe_core_t *c, uint32_t now) {
  const uint32_t d = c->cfg.trial_defer_us;
  if (!d) return true;
  if (d == PROBE_TRIAL_NEVER) return false;
  const int32_t up = since(now, c->boot_us);
  return !c->trial_expired && up >= (int32_t)d && up < (int32_t)c->cfg.trial_confirm_us;
}

/* Returns true for a station reply (see probe_config_t): the RX quality count's "ok". */
static bool on_frame(probe_core_t *c, const probe_event_t *ev, uint32_t now) {
  link_msg_t m = {0};  /* zeroed only to silence a false -Wmaybe-uninitialized */
  const bool ok = ev->rx && link_decode(ev->rx, ev->rx_len, &m) && !link_from_probe(m.type);
  if (c->sniff) {  /* only a WAKE for us (or broadcast) wakes the probe */
    if (ok && m.type == LINK_T_WAKE && (m.id == c->id.probe_id || m.id == LINK_BROADCAST_ID)) {
      c->last_rssi = ev->rssi;
      activate(c, now);
    }
    return false;
  }
  /* While active only replies count: every other station frame (ACK, SLEEP, OTA_*) is sent
     in a reply window after a probe frame, so it proves that the station hears us. WAKE is
     sent blind (the station repeats it while it hears nothing) and may land in a reply
     window: it must neither keep a one-way link alive nor confirm a trial image whose
     transmitter does not work. */
  if (!ok || m.id != c->id.probe_id || m.type == LINK_T_WAKE) { if (c->ota_active) ota_miss(c); return false; }
  /* The station replies only to frames it decoded: a reply after a frame that carried the
     status tail delivers the pending report. Any reply also answers a check-in. The same holds
     for the RX quality block: delivered, it closes the report period. */
  if (c->tail_out) c->report = false;
  if (c->rxq.out) { c->rxq.rseq++; rxq_period_reset(&c->rxq); }
  c->tail_out = c->checkin = c->booted = c->rxq.out = false;
  /* A station set is proven when the station still answers once the probation time is up. */
  if (c->cfg_src == LINK_SRC_PROBATION && c->cfg_ripe) { c->cfg_src = LINK_SRC_CONFIRMED; c->report = true; }
  /* Any other valid station frame addressed to us refreshes the link. */
  if (!c->linked) c->rxq.links++;
  c->linked = true; c->last_rssi = ev->rssi;
  c->link_deadline_us = now + link_timeout(c);
  if (c->trial && c->confirm_tries < CONFIRM_TRIES && trial_may_confirm(c, now)) {
    c->confirm_tries++;
    if (program_ok(c, pimg_slot_base(c->id.running_slot) + PIMG_OFF_CONFIRMED, k_zero, 4)) c->trial = false;
  }
  if (m.type == LINK_T_ACK) {  /* only ACK carries reply flags; other replies keep them */
    const bool service = (m.u.ack.rflags & LINK_R_SERVICE) != 0u;
    if (service && !c->service) {  /* the next action starts the first "on" half */
      c->svc_on = false; c->svc_flip_us = now - c->cfg.led_period_service_us;
      c->svc_since_us = now; c->svc_done = false;  /* a new blink time starts */
    }
    c->service = service;
    if (m.u.ack.rflags & LINK_R_QUERY) c->report = true;  /* a station that restarted asks for the tail */
    /* A protocol 5 station asks for the RX quality block: it rides once with the tail of the next
       HELLO or tailed heartbeat (and of every check-in from now on); the station asks again in its
       next ACK if it did not get it. */
    if (m.u.ack.rflags & LINK_R_RXQ) c->rxq.req = c->rxq.peer = true;
  }
  switch (m.type) {
    case LINK_T_SLEEP: enter_sniff(c, now, true); break;
    case LINK_T_DIRECTIVE: {  /* BUSY in OTA mode, and a miss for the transfer like any non-OTA frame */
      const bool ota = c->ota_active;
      directive(c, &m, now);
      if (ota) ota_miss(c);
      break;
    }
    case LINK_T_OTA_OFFER: if (c->ota_active) ota_miss(c); else ota_offer(c, &m); break;
    case LINK_T_OTA_DATA: if (c->ota_active) ota_data(c, &m); break;
    case LINK_T_OTA_ABORT:
      if (c->ota_active) { c->ota_active = false; restart_heartbeats(c, now + c->cfg.heartbeat_period_us); }
      break;
    default: if (c->ota_active) ota_miss(c); break;  /* ACK: link refresh only */
  }
  return true;
}

/* ---- Actions ------------------------------------------------------------------------ */
static probe_action_t *act(probe_core_t *c, probe_act_kind_t kind) {
  probe_action_t *a = &c->act;
  a->kind = kind; a->tx_len = 0; a->rx_window_us = 0; a->abort_on_contact = false;
  a->wake_at_us = 0; a->contact_irq = !c->sniff; a->led_on = false; a->long_sleep = false;
  a->tx_at_valid = false; a->tx_at_us = 0;
  return a;
}

static const probe_action_t *act_sleep(probe_core_t *c, uint32_t wake_at) {
  probe_action_t *a = act(c, PROBE_ACT_SLEEP);
  a->wake_at_us = wake_at; a->long_sleep = c->sniff;
  return a;
}

/* The caller has encoded n bytes into c->act.tx with sequence number c->seq. */
static const probe_action_t *act_tx(probe_core_t *c, uint32_t now, bool cold, size_t n, uint32_t window,
                                    bool abort, bool led) {
  probe_action_t *a = act(c, PROBE_ACT_TX);
  a->tx_len = (uint8_t)n; a->rx_window_us = window; a->abort_on_contact = abort; a->led_on = led;
  c->seq++; c->issue_us = now; c->tx_cold = cold; c->tx_slow = c->slow_step; c->tx_sched = false;
  c->tail_out = c->rxq.out = false;  /* tx_heartbeat() sets them for a frame with the tail / the block */
  return a;
}

static const probe_action_t *do_reboot(probe_core_t *c) {
  c->rebooted = true; c->sniff = true;
  c->plat.reboot(c->plat.ctx);  /* does not return on the target */
  return act_sleep(c, c->boot_us);
}

static const probe_action_t *sniff_sleep(probe_core_t *c) {
  uint32_t wake = c->next_sniff_us;
  const uint32_t trial_end = c->boot_us + c->cfg.trial_confirm_us;
  if (c->trial && since(trial_end, wake) < 0) wake = trial_end;  /* reboot on time even in sniff */
  return act_sleep(c, wake);
}

static const probe_action_t *tx_triggered(probe_core_t *c, uint32_t now, bool cold) {
  /* age_us: edge -> start of this frame; saturated at 0xFFFF (65.535 ms or more, or no real
     edge time), never wrapped. The first frame of a closure is scheduled when the platform
     can (tx_sched_us): it starts exactly at now + that lead, so its age_us is exact and the
     station's fixed-latency trip does not jitter with the radio start-up. The other frames
     (and platforms without scheduling) start as soon as possible and use the learned TX
     start-up delay. The edge is at most trigger_slow_us + EDGE_HOLD_US old (active_next), so
     since() cannot overflow here. */
  const uint16_t sched = c->burst || c->edge_unknown ? 0u : c->plat.tx_sched_us[cold];
  const uint32_t start = now + (sched ? sched : c->tx_lead_us[cold]);
  const uint16_t age = c->edge_unknown ? 0xFFFFu : sat16(since(start, c->edge_us));
  const bool led = led_due(c, now, c->cfg.led_period_closed_us);
  const size_t n = link_encode_triggered(c->act.tx, c->id.probe_id, c->seq, flags(c), c->trig_count, age, c->burst);
  if (c->burst != 0xFFu) c->burst++;
  c->trig_tx_us = now;
  const probe_action_t *a = act_tx(c, now, cold, n, 0, false, led);  /* never aborted: latency comes first */
  if (sched) { c->act.tx_at_valid = true; c->act.tx_at_us = start; c->tx_sched = true; }
  return a;
}

static const probe_action_t *tx_released(probe_core_t *c, uint32_t now, bool cold) {
  const probe_config_t *k = &c->cfg;
  const uint16_t closed_ms = sat16(since(c->open_since_us, c->edge_us) / 1000);
  /* age_us as in TRIGGERED: a station that lost the whole burst (a closure shorter than one
     frame sends only one TRIGGERED) times the closure by it. */
  const uint16_t age = c->edge_unknown ? 0xFFFFu : sat16(since(now, c->edge_us) + (int32_t)c->tx_lead_us[cold]);
  const size_t n = link_encode_released(c->act.tx, c->id.probe_id, c->seq, flags(c), c->trig_count, closed_ms,
                                        (uint8_t)(k->released_repeats - c->released_left), age);
  if (--c->released_left == 0) restart_heartbeats(c, now + k->heartbeat_period_us);
  return act_tx(c, now, cold, n, 0, true, false);
}

static const probe_action_t *tx_result(probe_core_t *c, uint32_t now, bool cold) {
  const size_t n = link_encode_ota_result(c->act.tx, c->id.probe_id, c->seq, flags(c), c->result_status, c->ota_version);
  if (--c->result_left == 0) restart_heartbeats(c, now + c->cfg.heartbeat_period_us);
  return act_tx(c, now, cold, n, 0, true, false);
}

/* Boot HELLO phase: the jitter of the next slot, uniform in +-min(boot_hello_jitter_us, period / 2)
   (xorshift32 seeded with the probe id: deterministic for one probe, different between probes). */
static int32_t hello_jitter(probe_core_t *c, uint32_t period) {
  uint32_t j = c->cfg.boot_hello_jitter_us;
  if (j > period / 2u) j = period / 2u;
  uint32_t r = c->rng;
  r ^= r << 13; r ^= r >> 17; r ^= r << 5;
  c->rng = r;
  return j ? (int32_t)(r % (2u * j + 1u)) - (int32_t)j : 0;
}

static const probe_action_t *tx_heartbeat(probe_core_t *c, uint32_t now, bool cold) {
  const probe_config_t *k = &c->cfg;
  const bool hello = c->hello_pending || !c->linked;
  bool ackwin = true, led = false;
  size_t n;
  c->next_hb_us += k->heartbeat_period_us;
  if (reached(now, c->next_hb_us)) c->next_hb_us = now + k->heartbeat_period_us;  /* fell behind */
  if (c->hello_slow) {
    /* Boot HELLO phase: the next slot about a period later, never after the phase end, whose
       slot is then the check-in (active_next), nor after the expiry of a trial image (it resets
       on time, as from sniff). Both lie ahead: the phase and an unexpired trial end later than
       now, or probe_step would have latched them. */
    const uint32_t period = k->boot_hello_period_us > k->heartbeat_period_us ? k->boot_hello_period_us
                                                                               : k->heartbeat_period_us;
    uint32_t nx = now + period + (uint32_t)hello_jitter(c, period);
    const uint32_t end = c->boot_us + k->boot_hello_us, trial_end = c->boot_us + k->trial_confirm_us;
    if (since(end, nx) < 0) nx = end;
    if (c->trial && !c->trial_expired && since(trial_end, nx) < 0) nx = trial_end;
    c->next_hb_us = nx;
  }
  if (!c->hello_pending) {  /* the HELLO right after boot / WAKE does not flash */
    if (since(now, c->battery_at_us) >= (int32_t)k->battery_period_us) read_battery(c, now);
    led = led_due(c, now, c->contact ? k->led_period_closed_us : k->led_period_us);
  }
  if (hello) {
    /* Until the first station reply after boot / WAKE every heartbeat slot carries a HELLO
       with a reply window. A HELLO that collided with the station's WAKE cycle is thus
       repeated 100 ms later, so an unpaired station pairs (and a paired one learns the
       version and reset reason) within the first-link timeout instead of a sniff later. */
    c->hello_pending = false; c->hb_count = 0;
    n = link_encode_hello(c->act.tx, c->id.probe_id, c->seq, flags(c) | LINK_F_ACKWIN, c->trig_count,
                          c->battery_mv, c->fw_version, c->id.reset_reason, c->last_rssi);
  } else {
    /* A check-in and the heartbeat after a directive open a window out of turn; the regular
       cadence restarts from there. */
    if (c->checkin || c->force_win) c->hb_count = 0;
    else if (++c->hb_count >= k->ack_every_n) c->hb_count = 0; else ackwin = false;
    n = link_encode_heartbeat(c->act.tx, c->id.probe_id, c->seq, flags(c) | (ackwin ? LINK_F_ACKWIN : 0u),
                              c->trig_count, c->battery_mv, c->last_rssi);
  }
  c->force_win = false;
  /* Status tail: always in HELLO; in a heartbeat only with a reply window, the contact open and
     a check-in, a pending report or a requested RX quality block, so the steady state and the
     trip path cost nothing. The block (protocol 5) rides only with the tail and never with the
     contact closed: it is never on TRIGGERED, RELEASED, OTA or CONTACT frames. It goes out once
     per request: a closure that cuts a frame this long early costs the station up to two
     TRIGGEREDs (docs/probe-link.md, "Link metrics"), so a lossy downlink must not put it on every
     window, nor an unlinked AWAKE on every HELLO. */
  const bool tail = hello || (ackwin && !c->contact && (c->checkin || c->report || c->rxq.req));
  const bool block = tail && c->rxq.req && !c->contact;
  if (tail) {
    const link_tail_t t = {
      (uint8_t)LINK_CFG_LAYOUT, c->cfg_id, probe_cfg_state(c),
      (uint8_t)((c->checkin ? LINK_P_CHECKIN : 0u) | (c->booted ? LINK_P_BOOT : 0u) | (c->awake ? LINK_P_AWAKE : 0u) |
                (c->plat.sim ? LINK_P_SIM : 0u) | LINK_P_RXQ | (c->plat.dcdc ? LINK_P_DCDC : 0u)),
      c->dir_id, c->dir_res, c->dir_det};
    n = link_append_tail(c->act.tx, &t);
  }
  if (block) {
    link_rxq_t q;
    rxq_block(c, now, &q);
    n = link_append_rxq(c->act.tx, &q);
  }
  /* Protocol 6: the DC/DC block ends every frame with the tail of an image with the remote controller
     (never a TRIGGERED, RELEASED, OTA or CONTACT heartbeat: they carry no tail). */
  if (tail && c->plat.dcdc_block) {
    link_dcdc_t d;
    c->plat.dcdc_block(c->plat.ctx, &d);
    n = link_append_dcdc(c->act.tx, &d);
  }
  /* A contact edge aborts a heartbeat so that a new closure is reported at once. While a
     closure is unsettled (it has opened since without 20 ms of quiet: bounce, chatter) an
     edge cannot start a new closure, and aborting would only let noise silence the probe
     and its reply windows. */
  const probe_action_t *a = act_tx(c, now, cold, n, ackwin ? k->ack_window_us : 0u, !(c->contact && c->unsettled), led);
  c->tail_out = tail;
  c->rxq.out = block;
  if (block) c->rxq.req = false;
  return a;
}

/* Sleep until `wake`. While a release is being debounced (here only under chatter) the
   sleep also ends at the debounce deadline, and on any edge as usual. */
static const probe_action_t *sleep_to(probe_core_t *c, uint32_t wake) {
  if (c->contact && c->releasing) {
    const uint32_t until = c->open_since_us + c->cfg.release_debounce_us;
    if (since(until, wake) < 0) wake = until;
  }
  return act_sleep(c, wake);
}

static const probe_action_t *active_next(probe_core_t *c, uint32_t now, bool cold) {
  const probe_config_t *k = &c->cfg;
  if (c->contact) {
    if (!c->burst) return tx_triggered(c, now, cold);  /* the first TRIGGERED always goes out */
    if (c->releasing) {
      const uint32_t until = c->open_since_us + k->release_debounce_us;
      if (reached(now, until)) {
        c->contact = c->releasing = c->unsettled = false;      /* release confirmed */
        c->released_left = (uint8_t)k->released_repeats;
        restart_heartbeats(c, now + k->heartbeat_period_us);
      } else if (since(now, c->unsettled_us) < (int32_t)RELEASE_CHATTER_US) {
        return act_sleep(c, until);  /* wakes early on a new edge */
      }
      /* Otherwise the input has kept toggling since it first opened RELEASE_CHATTER_US
         ago: the closed-contact schedule below goes on (TRIGGERED burst, CONTACT
         heartbeats, link timeout), so noise cannot silence the probe; its sleeps end at
         the debounce deadline as well (sleep_to). */
    }
    if (c->contact) {
      /* A closure may outlast the 2^31 us reach of since(): keep the edge recent enough
         that the phase stays "late" and closed_ms stays saturated. */
      const uint32_t hold = k->trigger_slow_us + EDGE_HOLD_US;
      if (since(now, c->edge_us) > (int32_t)hold) c->edge_us = now - hold;
      const int32_t age = since(now, c->edge_us);
      /* Back to back: a coin cell cannot carry more, the bulk capacitor carries these. */
      if (c->burst < k->trigger_burst_frames && c->burst != 0xFFu) return tx_triggered(c, now, cold);
      if (age < (int32_t)k->trigger_slow_us) {
        const uint32_t due = c->trig_tx_us + k->trigger_slow_period_us;
        if (reached(now, due)) return tx_triggered(c, now, cold);
        /* Wake for the first CONTACT heartbeat (edge + trigger_slow_us) if that comes first. */
        return sleep_to(c, since(due, c->next_hb_us) < 0 ? due : c->next_hb_us);
      }
      /* Then heartbeats with CONTACT and reply windows (next_hb_us set at the edge). The
         closure owns the air until its first CONTACT heartbeat slot: OTA_RESULT repeats kept
         across it wait for that slot, then go out (with CONTACT) before the heartbeat. A
         CONTACT heartbeat that was an unanswered check-in sniffs at once (see below). */
      if (!reached(now, c->next_hb_us)) {
        if (c->checkin && reached(now, c->link_deadline_us)) { enter_sniff(c, now, false); return sniff_sleep(c); }
        return sleep_to(c, c->next_hb_us);
      }
    }
  }
  /* RELEASED before OTA_RESULT: results kept across a closure never delay the release. */
  if (c->released_left) return tx_released(c, now, cold);
  if (c->result_left) return tx_result(c, now, cold);
  if (c->reboot_pending && !c->contact) return do_reboot(c);
  if (c->ota_active) {
    const size_t n = link_encode_ota_req(c->act.tx, c->id.probe_id, c->seq, flags(c), c->ota_slot, c->ota_offset,
                                         c->ota_version);
    /* The 1 Hz flash goes on during a transfer (one request about every 16 ms). */
    return act_tx(c, now, cold, n, k->ota_window_us, true, led_due(c, now, k->led_period_us));
  }
  /* Check-in ("anything for me?"): the slot at the link deadline sends its normal frame with a
     reply window and the status tail (CHECKIN), and the probe obeys the answer (on_frame: ACK
     stays, SLEEP sniffs, DIRECTIVE, OTA_OFFER). Unanswered, it sniffs here as it always did. */
  if (c->checkin && reached(now, c->link_deadline_us)) { enter_sniff(c, now, false); return sniff_sleep(c); }
  if (!reached(now, c->next_hb_us)) return sleep_to(c, c->next_hb_us);
  if (reached(now, c->link_deadline_us)) {
    /* AWAKE: no sniff until its end. Unlinked, every slot carries a HELLO, so a restarted or
       re-paired station still pairs; the deadline at the end makes that slot the check-in.
       Boot HELLO phase (no station reply since boot, before boot_hello_us): this slot's HELLO
       starts it, one about every boot_hello_period_us follows (tx_heartbeat), and the slot at
       its end is the check-in. */
    if (c->awake) { c->linked = false; c->link_deadline_us = c->awake_end_us; }
    else if (c->hello_on) { c->hello_slow = true; c->link_deadline_us = c->boot_us + c->cfg.boot_hello_us; }
    else {
      /* The check-in frame carries the probe's view of the replies once a protocol 5 station
         has asked since boot: an unanswered one is exactly what the station must learn about. */
      c->checkin = true;
      c->rxq.checkins++;
      if (c->rxq.peer) c->rxq.req = true;
    }
  }
  return tx_heartbeat(c, now, cold);
}

/* Service blink (the station's Wi-Fi service mode, LINK_R_SERVICE): instead of the short
   flashes during transmissions, the LED is on for half of led_period_service_us and off for
   the other half, through the sleeps as well (action led_on), so it is clearly different
   from every other pattern (1 Hz and ~5 Hz flashes of one frame, the bootloader's SOS). It
   only sets led_on of the actions the core issues anyway: no extra wake-up, the radio
   timing and the contact handling stay the same. The level flips at the first action at
   least half a period after the last flip; a heartbeat (or HELLO) flips it already after a
   quarter period, so in the 10 Hz heartbeat rhythm every heartbeat flips it and the level
   holds through the sleep that follows. During OTA the 1 Hz update flash stays.
   The blink confirms the service gesture: it lasts service_blink_us from the rise of the flag
   (each rise, also after sniff or a reboot, starts a new blink time), then the normal flashes
   return while the flag stays set. Service mode itself can last as long as a service page
   stays open, and the 50 % LED duty would otherwise multiply the active current. Latched,
   because the flag may stay set longer than the 2^31 us reach of since(). */
static const probe_action_t *service_led(probe_core_t *c, const probe_action_t *a, uint32_t now) {
  const uint32_t half = c->cfg.led_period_service_us / 2u;
  if (!c->service || c->sniff) return a;
  if (c->cfg.service_blink_us && since(now, c->svc_since_us) >= (int32_t)c->cfg.service_blink_us) c->svc_done = true;
  if (c->svc_done || c->ota_active || !half) return a;
  const bool hb = a->kind == PROBE_ACT_TX && (a->tx[1] == LINK_T_HEARTBEAT || a->tx[1] == LINK_T_HELLO);
  if (since(now, c->svc_flip_us) >= (int32_t)(hb ? half / 2u : half)) { c->svc_on = !c->svc_on; c->svc_flip_us = now; }
  c->act.led_on = c->svc_on;
  return a;
}

const probe_action_t *probe_step(probe_core_t *c, const probe_event_t *ev) {
  const uint32_t now = ev->now_us;
  const bool boot = ev->kind == PROBE_EV_BOOT;
  const bool cold = boot || c->act.kind == PROBE_ACT_SLEEP;  /* radio was off */
  /* The contact fields mean something only if the previous action armed the input (or at
     boot, where the platform arms it first). In sniff the pin is pulled down. */
  const bool armed = boot || c->act.contact_irq;
  if (c->rebooted) return &c->act;
  /* RX quality: a reply window or a sniff RX that ended (decided before the action changes). */
  const bool rx_end = ev->kind == PROBE_EV_RX_FRAME || ev->kind == PROBE_EV_RX_TIMEOUT;
  const bool win = rx_end && c->act.kind == PROBE_ACT_TX && c->act.rx_window_us;
  if (rx_end && c->act.kind == PROBE_ACT_RX) rxq_sniff(&c->rxq, ev);
  c->slow_step = false;
  if (boot) {
    c->boot_us = now;
    activate(c, now);
  } else if (c->act.kind == PROBE_ACT_TX && ev->kind >= PROBE_EV_TX_DONE) {
    /* Not learned from a TX issued by a step that erased or programmed flash: that busy
       time is not part of the radio start-up and would make the next age_us too high. Nor
       from a scheduled TX: it waited for its start time on purpose. */
    const uint32_t lead = ev->tx_start_us - c->issue_us;  /* unsigned: negative -> huge */
    if (!c->tx_slow && !c->tx_sched && lead <= TX_LEAD_MAX_US) c->tx_lead_us[c->tx_cold] = (uint16_t)lead;
  }
  if (armed && !c->sniff) contact_update(c, ev, now);
  if (!c->sniff) {
    /* Probation (latched: its proof waits for the next station reply) and AWAKE end at the
       first step after their time; an active probe steps at least every heartbeat period. */
    if (c->cfg_src == LINK_SRC_PROBATION && !c->cfg_ripe && since(now, c->cfg_at_us) >= (int32_t)LINK_CFG_PROBATION_US)
      c->cfg_ripe = true;
    if (c->awake && reached(now, c->awake_end_us)) { c->awake = false; c->report = true; }
  }
  /* A running gap may outlast the 2^31 us reach of since(): keep its start just old enough. */
  if (c->rxq.gap_run && since(now, c->rxq.last_ok_us) > (int32_t)RXQ_GAP_HOLD_US) c->rxq.last_ok_us = now - RXQ_GAP_HOLD_US;
  bool reply = false;
  if (ev->kind == PROBE_EV_RX_FRAME) reply = on_frame(c, ev, now);
  else if (ev->kind == PROBE_EV_RX_TIMEOUT && c->ota_active) ota_miss(c);
  if (win) rxq_window(c, ev, now, reply);
  /* The boot HELLO phase ends for good at the first station reply (the next heartbeat then
     follows within one heartbeat period, so the station sees the link at once) or at its end
     (latched before the 2^31 us reach of since(): a WAKE much later never starts it again). */
  if (c->hello_on && (!c->booted || since(now, c->boot_us) >= (int32_t)c->cfg.boot_hello_us)) {
    c->hello_on = false;
    if (c->hello_slow) {
      c->hello_slow = false;
      const uint32_t hb = c->cfg.heartbeat_period_us;
      if (!c->booted && !c->sniff && since(c->next_hb_us, now + hb) > 0) { c->next_hb_us = now + hb; c->hb_count = 0; }
    }
  }
  if (c->trial) {
    if (!c->trial_expired && since(now, c->boot_us) >= (int32_t)c->cfg.trial_confirm_us) {
      c->trial_expired = true;
      c->trial_exp_us = now;
    }
    /* Like reboot_pending, the trial reset waits for the end of a closure and its RELEASED
       (or OTA_RESULT) repeats: the reset never hides a closure or its release from the
       station. Latched, so a closure longer than the reach of since() cannot lose it. With
       trial_hold_us the wait for a closure is bounded (a contact stuck closed must not keep
       an unconfirmed image running): the reset then cuts it. */
    if (c->trial_expired) {
      const bool busy = c->contact || c->released_left || c->result_left;
      const bool cut = busy && c->cfg.trial_hold_us && since(now, c->trial_exp_us) >= (int32_t)c->cfg.trial_hold_us;
      if (!busy || cut) {
        c->reboot_cause = cut ? PROBE_REBOOT_TRIAL_CUT
                        : c->cfg.trial_defer_us == PROBE_TRIAL_NEVER ? PROBE_REBOOT_TRIAL_END : PROBE_REBOOT_TRIAL;
        return do_reboot(c);
      }
    }
  }
  if (c->sniff) {
    if (ev->kind == PROBE_EV_WAKE && reached(now, c->next_sniff_us)) {
      c->next_sniff_us += c->cfg.sniff_period_us;
      if (reached(now, c->next_sniff_us)) c->next_sniff_us = now + c->cfg.sniff_period_us;
      probe_action_t *a = act(c, PROBE_ACT_RX);
      a->rx_window_us = c->cfg.sniff_window_us;
      return a;
    }
    return sniff_sleep(c);
  }
  return service_led(c, active_next(c, now, cold), now);
}
