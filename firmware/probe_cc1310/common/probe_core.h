// Portable probe logic: link state machine, contact handling, LED pattern and OTA client.
// No hardware access: the platform (app/main.c on the CC1310, tests/probe_*_wasm.cpp on
// the host) feeds events and executes the returned action. See docs/probe-link.md.
//
// Loop on the target:
//   probe_event_t ev = {PROBE_EV_BOOT, now, contact, ...};
//   for (;;) { const probe_action_t *a = probe_step(&core, &ev); ev = platform_execute(a); }
//
// Time is a free-running 32-bit microsecond counter that wraps; all comparisons use
// signed differences, so intervals must stay below 2^31 us (35 minutes). The times measured
// from the boot (trial_confirm_us, boot_hello_us) are latched before that reach: the
// platform keeps them within 2140 s.
#ifndef PROBE_CORE_H
#define PROBE_CORE_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "LinkProtocol.h"
#include "ProbeImageFormat.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Platform services, called synchronously from probe_step ---------------------- */
typedef struct {
  void *ctx;
  /* Memory-mapped view of the whole 128 KiB flash (address 0 on the target, a buffer in
     tests). The core reads image headers and verifies the received image through it. */
  const uint8_t *flash;
  /* Erase one 4 KiB sector at a flash address. Returns 0 on success. */
  int (*flash_erase)(void *ctx, uint32_t addr);
  /* Program len bytes at a flash address (bits can only be cleared). 0 on success. */
  int (*flash_program)(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len);
  /* Battery (VDDS) voltage in millivolts. */
  uint16_t (*battery_mv)(void *ctx);
  /* System reset. Does not return on the target; tests record it and stop stepping. */
  void (*reboot)(void *ctx);
  /* TX start scheduling, [radio on, from sleep]; 0 = not supported. A platform that can start
     a TX at an absolute time (probe_action_t.tx_at_us) sets the lead it needs after
     probe_step returns, covering its slowest radio start. The core then schedules the first
     TRIGGERED of every closure at now + lead and sends the exact edge -> TX start time as its
     age_us, instead of an estimate from the learned lead (tx_lead_us), which misses by the
     start-up jitter of the radio (measured on a CC1310: 60 us typical, up to about 0.5 ms). */
  uint16_t tx_sched_us[2];
  /* Contact simulator control (SIM directive): arg 0..253 selects a scenario, LINK_SIM_RESUME
     resumes the cycle, LINK_SIM_STOP stops it with the contact released. Returns
     LINK_DR_APPLIED, LINK_DR_RANGE (no such scenario) or LINK_DR_UNSUPPORTED. NULL: no
     simulator in this image (the probe answers UNSUPPORTED). */
  uint8_t (*sim)(void *ctx, uint8_t arg);
  /* Remote DC/DC control (protocol 6, DCDC directive; app/main.c "DC/DC on the fly", BOARD_DCDC_REMOTE):
     called in the DIRECTIVE's step with its id, the argument bytes (n >= 1, longer accepted) and the
     core's busy reason for a switch-on (0 = idle, else LINK_DCW_MODE / _OTA / _REBOOT / _TRIAL; off is
     applied whatever it says). Returns LINK_DR_* and sets *det. NULL: no remote controller (the probe
     answers UNSUPPORTED, LINK_DU_BUILD; no LINK_P_DCDC, no DC/DC block). */
  uint8_t (*dcdc)(void *ctx, uint8_t dir_id, const uint8_t *args, uint8_t n, uint8_t busy, uint8_t *det);
  /* Fills the DC/DC block of a frame with the status tail (built at TX time); set together with dcdc. */
  void (*dcdc_block)(void *ctx, link_dcdc_t *out);
} probe_platform_t;

/* ---- Identity of the running image, filled by the platform at boot ----------------- */
typedef struct {
  uint32_t probe_id;      /* unique id, from the factory MAC address in FCFG1 */
  uint8_t running_slot;   /* PIMG_SLOT_A / PIMG_SLOT_B: slot of the running image */
  uint8_t reset_reason;   /* platform reset source code, reported in HELLO */
} probe_identity_t;

/* ---- Tunables (defaults from LinkProtocol.h via probe_default_config) -------------- */
/* A "station reply" is a valid ACK, SLEEP, OTA_OFFER, OTA_DATA, OTA_ABORT or DIRECTIVE for our
   id in a reply window: only these link the probe, refresh the link and confirm a trial
   image. A WAKE is sent blind, so while active it is ignored even inside a reply window.
   The station may replace some fields remotely (DIRECTIVE CONFIG, LINK_CFG_N fields of
   link_cfg_field() in LinkProtocol.h); the config given to probe_init() stays the set every
   revert, sniff entry and reset returns to. */
typedef struct {
  uint32_t heartbeat_period_us;
  uint32_t ack_every_n;
  uint32_t ack_window_us;
  uint32_t ota_window_us;
  uint32_t sniff_period_us;
  uint32_t sniff_window_us;
  uint32_t first_link_timeout_us;  /* after boot / WAKE: no station reply -> sniff */
  uint32_t link_timeout_us;        /* once linked: no station reply -> sniff */
  uint32_t trigger_burst_frames;   /* TRIGGERED back to back after a closure (at least 1) */
  uint32_t trigger_slow_period_us; /* then one TRIGGERED per period until trigger_slow_us after */
  uint32_t trigger_slow_us;        /* the edge (0: none), then heartbeats with CONTACT */
  uint32_t release_debounce_us;
  uint32_t released_repeats;
  uint32_t trial_confirm_us;       /* trial still unconfirmed this long after boot -> reset (the
                                      end of a never-confirm trial); waits while the contact is
                                      closed or RELEASED / OTA_RESULT repeats are pending, at
                                      most trial_hold_us for a closure (0 = no limit) */
  uint32_t led_period_us;          /* blink period while active and the contact is open */
  uint32_t led_period_closed_us;   /* blink period while the contact is closed */
  uint32_t battery_period_us;      /* how often to re-read the battery */
  uint32_t ota_retry_limit;        /* consecutive unanswered OTA_REQ before giving up */
  uint32_t led_period_service_us;  /* fast blink while the station reports service mode
                                      (LINK_R_SERVICE): LED on for one half of the period,
                                      off for the other; 0 = no service blink */
  uint32_t service_blink_us;       /* the fast blink lasts this long after the flag rises,
                                      then the normal flashes return while it stays set (a
                                      forgotten service page keeps the station in service
                                      mode); 0 = as long as the flag is set */
  /* Platform settings, never remote (not in the station's parameter table). */
  uint32_t boot_hello_us;          /* boot HELLO phase: from the first-link timeout until this
                                      long after boot, while no station has replied, a HELLO
                                      about every boot_hello_period_us (+- boot_hello_jitter_us)
                                      instead of the check-in and sniff; 0 = off */
  uint32_t boot_hello_period_us;
  uint32_t boot_hello_jitter_us;   /* at most half the period */
  uint32_t trial_defer_us;         /* 0 = a trial is confirmed by the first station reply; else
                                      only by one from this long after boot until
                                      trial_confirm_us; PROBE_TRIAL_NEVER = never */
  uint32_t trial_hold_us;          /* see trial_confirm_us; 0 = the reset waits without limit */
} probe_config_t;

/* trial_defer_us: never confirm this trial image (the bootloader's trial cap rolls it back). */
#define PROBE_TRIAL_NEVER 0xFFFFFFFFu

void probe_default_config(probe_config_t *cfg);

/* ---- Events (platform -> core) ------------------------------------------------------ */
typedef enum {
  PROBE_EV_BOOT = 0,     /* first step after reset */
  PROBE_EV_WAKE,         /* a SLEEP action reached wake_at_us */
  PROBE_EV_CONTACT,      /* contact edge interrupt ended a SLEEP or aborted a TX/RX that
                            allowed it (abort_on_contact) */
  PROBE_EV_TX_DONE,      /* TX finished and no RX window was requested */
  PROBE_EV_RX_FRAME,     /* a frame arrived in the RX window (raw bytes, f[0] = length) */
  PROBE_EV_RX_TIMEOUT    /* RX window ended without a frame (CRC is checked by the core) */
} probe_ev_kind_t;

typedef struct {
  probe_ev_kind_t kind;
  uint32_t now_us;        /* time the event was produced */
  bool contact_closed;    /* contact level sampled when the event was produced */
  /* At least one contact edge since the previous event. Arming the input (BOOT, and every
     action whose contact_irq is true after one whose contact_irq was false) counts as an
     edge if the contact already reads closed once the pull-up has settled: the platform
     then reports edge_seen with edge_first_us = edge_us = the arm time. A contact that
     closed while the input was disarmed (sniff) is thus a new closure on the first armed
     action, which aborts it if abort_on_contact. The core times a new closure (age_us, the
     optional slow repeats and the first CONTACT heartbeat slot; the burst is counted in
     frames) from edge_first_us and restarts the release debounce at edge_us, so bounces
     within one event neither shorten age_us nor end the debounce. */
  bool edge_seen;
  uint32_t edge_us;       /* time of the most recent contact edge (valid if edge_seen) */
  uint32_t edge_first_us; /* time of the FIRST contact edge since the previous event (valid if edge_seen) */
  /* edge_first_us is the arm time of a contact that already read closed when the input was
     armed, not a real edge: when the contact closed is unknown, so a closure that starts with
     it sends TRIGGERED with age_us saturated (0xFFFF) and the station cannot take it for a
     timely trip (a reset during a touch, a contact closed while asleep). */
  bool edge_at_arm;
  uint32_t tx_start_us;   /* start of the last transmission (TX_DONE / RX_* after a TX) */
  const uint8_t *rx;      /* PROBE_EV_RX_FRAME: frame bytes, rx[0] = length byte */
  uint8_t rx_len;         /* bytes in rx (rx[0] + 1 when complete) */
  int8_t rssi;            /* PROBE_EV_RX_FRAME: RSSI in dBm */
  /* Receiver counts of the RX action this event ends (RX_FRAME / RX_TIMEOUT; 0 otherwise),
     including its re-opened windows. A zeroed event means "nothing rejected, no sync word".
     rx_bad: entries the platform rejected (illegal length, software CRC) plus packets the radio
     core counted as not OK, saturating at 255; rx_sync: packets the radio core found (sync
     words), saturating; rx_bad_rssi: the highest appended RSSI of the rejected entries with a
     legal length (valid only if rx_bad > 0). They feed the RX quality counts (probe_rxq_t). */
  uint8_t rx_bad, rx_sync;
  int8_t rx_bad_rssi;
} probe_event_t;

/* ---- Actions (core -> platform) ----------------------------------------------------- */
typedef enum {
  PROBE_ACT_SLEEP = 0,   /* radio off; wake at wake_at_us, or on a contact edge if
                            contact_irq; answers PROBE_EV_WAKE / PROBE_EV_CONTACT */
  PROBE_ACT_TX,          /* send tx[]; then, if rx_window_us > 0, listen that long from
                            the end of the TX; answers TX_DONE / RX_FRAME / RX_TIMEOUT /
                            CONTACT (only when abort_on_contact) */
  PROBE_ACT_RX           /* listen rx_window_us from now; answers RX_FRAME / RX_TIMEOUT /
                            CONTACT (only when abort_on_contact) */
} probe_act_kind_t;

typedef struct {
  probe_act_kind_t kind;
  uint8_t tx[LINK_FRAME_MAX];
  uint8_t tx_len;
  uint32_t rx_window_us;  /* a frame whose sync word arrives before the window ends is
                             received completely */
  bool abort_on_contact;  /* a contact edge may cancel this TX/RX */
  uint32_t wake_at_us;    /* SLEEP: absolute wake time */
  bool contact_irq;       /* contact input armed: pull-up + edge interrupt (active modes).
                             false = sniff mode: pull-down, no interrupt, input ignored.
                             false -> true: report a contact that already reads closed as
                             an edge at the arm time (see probe_event_t.edge_seen) */
  bool led_on;            /* LED level while this action runs (also through a SLEEP) */
  bool long_sleep;        /* SLEEP hint: sniff mode, the platform may power down fully */
  bool tx_at_valid;       /* TX: start the first preamble bit at tx_at_us (at once if that */
  uint32_t tx_at_us;      /* has already passed); only with probe_platform_t.tx_sched_us */
} probe_action_t;

/* ---- RX quality (protocol 5) -----------------------------------------------------------
   What the probe sees of the station's replies, counted in every build from the events the
   platform delivers anyway (no clock read, no output). The totals go into the RX quality block
   (link_rxq_t) when a station asks for it (LINK_R_RXQ); the report period extremes (p_*) restart
   when a block is delivered; the platform interval extremes (i_*) restart at each
   probe_rxq_interval() (the bring-up log's stats minute). Read only through probe_rxq(). */
typedef struct {
  uint16_t win, ok, bad, silent;            /* reply windows: ended / valid reply / rejected entries / no sync (wrap) */
  uint8_t losses, checkins, links, rseq;    /* unanswered check-ins, check-ins, links (wrap); report period number */
  uint8_t snf_cur, snf_bad_cur, snf_last, snf_bad_last;  /* sniff windows of this / the last sniff period (saturating) */
  bool req;                                 /* the block is requested: the next frame with the tail carries it once */
  bool out;                                 /* the last transmission carried the block */
  bool peer;                                /* a protocol 5 station has asked since boot */
  bool gap_run;                             /* active: a gap from last_ok_us is running */
  int8_t p_rssi_min, p_rssi_max, p_bad_rssi; int32_t p_rssi_sum; uint16_t p_rssi_n; uint32_t p_gap_us;  /* report period */
  int8_t i_rssi_min, i_rssi_max, i_bad_rssi; int32_t i_rssi_sum; uint16_t i_rssi_n; uint32_t i_gap_us;  /* platform interval */
  uint32_t gap_boot_us, last_ok_us;
  uint32_t last_gap_us;                     /* the gap the most recent reply ended (first reply: from boot / WAKE) */
} probe_rxq_t;

/* probe_rxq_interval(): the interval's RSSI of valid replies (LINK_RSSI_NONE if none), the highest
   RSSI of rejected entries, the longest gap (an ongoing one included) and the longest since boot. */
typedef struct {
  int8_t rssi_min, rssi_avg, rssi_max, bad_rssi;
  uint32_t gap_us, gap_boot_us;
} probe_rxq_ivl_t;

/* ---- Observable state (tests, debug UART) ------------------------------------------- */
typedef enum {
  PROBE_MODE_SNIFF = 0,  /* asleep; short RX every sniff_period_us */
  PROBE_MODE_ACTIVE,     /* linked or linking; heartbeats */
  PROBE_MODE_TRIGGERED,  /* contact closed: TRIGGERED burst, then heartbeats with CONTACT */
  PROBE_MODE_RELEASING,  /* contact open, debouncing or repeating RELEASED */
  PROBE_MODE_OTA         /* receiving an image */
} probe_mode_t;

typedef struct {
  probe_config_t cfg;
  probe_platform_t plat;
  probe_identity_t id;
  probe_action_t act;     /* the action returned by the last probe_step */
  /* Everything below is private to probe_core.c; tests read it only through the
     accessors that follow. */
  uint8_t seq, trig_count;
  uint8_t burst;           /* TRIGGERED frames sent for the current closure (saturating) */
  uint8_t released_left;   /* RELEASED frames still to send */
  uint8_t result_left, result_status; /* OTA_RESULT frames still to send, and their status */
  uint8_t ota_slot, confirm_tries;
  int8_t last_rssi;        /* RSSI of the last station frame addressed to us */
  bool sniff, linked, trial, contact, releasing, hello_pending, ota_active;
  bool reboot_pending, rebooted, tx_cold;
  bool tx_sched;           /* the last TX was scheduled (tx_at_us): its start teaches no lead */
  bool trial_expired;      /* trial time is up; the reset waits for the end of a closure */
  bool unsettled;          /* contact opened and has not been quiet and closed since */
  bool edge_unknown;       /* the current closure has no real edge time (edge_at_arm): age_us = 0xFFFF */
  bool slow_step, tx_slow; /* this step / the step that issued the TX used the flash */
  bool service;            /* LINK_R_SERVICE from the last ACK; cleared in sniff */
  bool svc_on;             /* service blink: current LED level */
  bool svc_done;           /* service blink time used up for this rise of the flag (latched) */
  uint16_t battery_mv;
  uint16_t tx_lead_us[2];  /* learned delay from probe_step to TX start: [radio on, from sleep] */
  uint32_t fw_version, running_seq;
  uint32_t boot_us, link_deadline_us, issue_us;
  uint32_t next_hb_us, hb_count, next_sniff_us, battery_at_us, led_next_us;
  uint32_t edge_us, open_since_us, unsettled_us, edge_last_us, trig_tx_us, svc_flip_us, svc_since_us;
  uint32_t ota_size, ota_crc, ota_version, ota_offset, ota_erased_to, ota_retries;
  /* Remote parameters and directives (protocol 4). cfg above is the set in force. */
  probe_config_t def;      /* the config given to probe_init: every revert restores it */
  uint32_t cfg_at_us;      /* the station set took effect (probation start) */
  uint32_t awake_end_us;
  uint16_t cfg_id;         /* ID of the station set in force, 0 = def */
  uint8_t cfg_src, cfg_reason;          /* LINK_SRC_*, LINK_RV_* (status tail byte t3) */
  uint8_t dir_id, dir_res, dir_det;     /* last directive handled (tail t5..t7) */
  bool cfg_ripe;           /* probation time is up (latched, like trial_expired) */
  bool report;             /* a status tail is pending until a reply follows a frame that carried it */
  bool tail_out;           /* the last transmission carried the tail */
  bool force_win;          /* the next heartbeat opens a reply window (after a directive) */
  bool checkin;            /* this slot asks before sniff: the next unanswered window sniffs */
  bool booted;             /* no station reply since reset */
  bool awake;              /* an AWAKE directive runs until awake_end_us */
  uint8_t reboot_cause;    /* PROBE_REBOOT_*: why reboot_pending / the trial expiry asked for the reset */
  bool hello_on;           /* the boot HELLO phase may still start or run (latched off) */
  bool hello_slow;         /* it runs: a HELLO about every boot_hello_period_us */
  uint32_t rng;            /* xorshift32 state of the boot HELLO jitter */
  uint32_t trial_exp_us;   /* when trial_expired latched (the closure wait starts) */
  probe_rxq_t rxq;         /* RX quality (protocol 5) */
} probe_core_t;

/* Why the core calls probe_platform_t.reboot (probe_reboot_cause): the platform records it
   before the reset (journal). The first reason that set reboot_pending stays. TRIAL: a trial
   still unconfirmed at trial_confirm_us; TRIAL_END: the planned end of a never-confirm trial;
   TRIAL_CUT: either, after waiting trial_hold_us for a closure to end. */
enum { PROBE_REBOOT_NONE = 0, PROBE_REBOOT_OTA, PROBE_REBOOT_RESET, PROBE_REBOOT_TRIAL, PROBE_REBOOT_TRIAL_END = 4,
       PROBE_REBOOT_TRIAL_CUT = 5 };

/* Initialises the core. Reads the running image header (through plat->flash and
   id->running_slot) for fw_version, seq and the trial state (pending && !confirmed). */
void probe_init(probe_core_t *c, const probe_config_t *cfg, const probe_platform_t *plat,
                const probe_identity_t *id);

/* Handles one event and returns the next action (points into c). */
const probe_action_t *probe_step(probe_core_t *c, const probe_event_t *ev);

probe_mode_t probe_mode(const probe_core_t *c);
bool probe_linked(const probe_core_t *c);
bool probe_trial(const probe_core_t *c);
uint8_t probe_trig_count(const probe_core_t *c);
uint32_t probe_ota_offset(const probe_core_t *c);
/* The station reports its Wi-Fi service mode (LINK_R_SERVICE in the last ACK): fast blink for
   the first service_blink_us after the flag rose. */
bool probe_service(const probe_core_t *c);
/* Remote parameters: ID of the station set in force (0 = the compiled defaults) and the
   status tail's cfg_state byte (source | revert reason << 2). */
uint16_t probe_cfg_id(const probe_core_t *c);
uint8_t probe_cfg_state(const probe_core_t *c);
/* An AWAKE directive runs (the platform keeps standby off, so a debugger can connect);
   *end_us = its end. */
bool probe_awake(const probe_core_t *c, uint32_t *end_us);
/* The reason of the reboot the core asks for (PROBE_REBOOT_*; NONE before any): an OTA that
   finished, the station's RESET directive or the expiry of a trial image. Read by the platform
   inside reboot(). */
uint8_t probe_reboot_cause(const probe_core_t *c);
/* The boot HELLO phase runs (probe_config_t.boot_hello_us): no station reply yet, a HELLO about
   every second. */
bool probe_boot_hello(const probe_core_t *c);
/* RX quality (protocol 5): the counts and extremes (read only). */
const probe_rxq_t *probe_rxq(const probe_core_t *c);
/* The platform interval's extremes up to now (an ongoing gap included); restarts them. Only the
   platform's stats snapshot calls it: the core never reads them. */
void probe_rxq_interval(probe_core_t *c, uint32_t now, probe_rxq_ivl_t *out);
/* RSSI of the last station frame addressed to us (LINK_RSSI_NONE before any). */
int8_t probe_last_rssi(const probe_core_t *c);
/* The platform's own status in the tail changed (the DC/DC block, protocol 6): a status tail is due,
   repeated in every heartbeat with a reply window and the contact open until a station reply follows
   a frame that carried it. */
void probe_report(probe_core_t *c);

#ifdef __cplusplus
}
#endif
#endif /* PROBE_CORE_H */
