/* HOST TEST ONLY. app/main.c compiled for the host model (host_model.c), with exports that
   drive it from tests/verify_mkimage.py: whole loop steps (app_init, app_step) and single
   platform functions. Built several times by the test: with the bring-up options and the boot
   HELLO phase off (BOARD_BOOT_HELLO_S=0: the version 11 behaviour, golden digests), with the
   real default options (boot HELLO phase 130 s), with BOARD_DEBUG_UART=1
   BOARD_EDGE_RTC_CAPTURE=0 (and more), with BOARD_BRINGUP=0 (the field configuration), with
   BOARD_BRINGUP=0 BOARD_BOOT_AWAKE_MS=0 (no debug window: only the AWAKE directive holds the
   power constraints), with BOARD_CONTACT_SIM=1 (the contact simulator and its SIM directive),
   with the bench test variants (BOARD_TEST_RESETS, BOARD_TEST_CLOCKP_DROP), with power modes 0
   and 1 (also without a window), an uncapped window, deferred / never-confirm trials
   (BOARD_TRIAL_CONFIRM_S, BOARD_TRIAL_EXPIRE_S), and the DC/DC controller (BOARD_DCDC_RUNTIME 1
   and 2 with the plan's bench option sets, BOARD_TEST_RESET_REASON).
   The journal (.noinit on the target) is an ordinary variable here; its address and size are
   exported, so the test models SRAM kept across a reset by writing the previous instance's
   bytes into the next one before app_init. The stack window the firmware paints is an array. */
#include "host_model.h"

#define APP_NOINIT
#include <stdint.h>
uint32_t __stack_limit__[0x800 / 4];

#define main probe_app_main
#include "../../app/main.c"
#undef main

static probe_event_t h_ev;

HOST_EXPORT(app_init) void h_app_init(void) { app_init(&h_ev); }
HOST_EXPORT(app_step) void h_app_step(void) { app_step(&h_ev); }
/* Steps until the model time reaches t_ms (or n steps); returns the number of steps. */
HOST_EXPORT(app_run) uint32_t h_app_run(uint32_t t_ms, uint32_t n) {
  uint32_t i = 0;
  while (i < n && h_time_us() < (uint64_t)t_ms * 1000u) { app_step(&h_ev); ++i; }
  return i;
}
/* The current event: 0 kind, 1 edge_seen, 2 edge_first_us, 3 edge_us, 4 contact_closed,
   5 now_us, 6 edge_at_arm, 7 rx_bad, 8 rx_sync, 9 rx_bad_rssi (as uint8). */
HOST_EXPORT(ev) uint32_t h_ev_get(uint32_t i) {
  switch (i) {
    case 0: return (uint32_t)h_ev.kind;
    case 1: return h_ev.edge_seen;
    case 2: return h_ev.edge_first_us;
    case 3: return h_ev.edge_us;
    case 4: return h_ev.contact_closed;
    case 6: return h_ev.edge_at_arm;
    case 7: return h_ev.rx_bad;
    case 8: return h_ev.rx_sync;
    case 9: return (uint8_t)h_ev.rx_bad_rssi;
    default: return h_ev.now_us;
  }
}
/* The core's RX quality counts (probe_rxq): 0 win, 1 ok, 2 bad, 3 silent, 4 losses, 5 checkins,
   6 links, 7 rseq, 8 req, 9 peer, 10 gap_run, 11 snf_last, 12 snf_bad_last, 13 last_gap_us,
   14 gap_boot_us. */
HOST_EXPORT(rxq) uint32_t h_rxq(uint32_t i) {
  const probe_rxq_t *q = probe_rxq(&core);
  const uint32_t v[] = {q->win, q->ok, q->bad, q->silent, q->losses, q->checkins, q->links, q->rseq, q->req, q->peer,
                        q->gap_run, q->snf_last, q->snf_bad_last, q->last_gap_us, q->gap_boot_us};
  return i < sizeof v / sizeof v[0] ? v[i] : 0xFFFFFFFFu;
}
HOST_EXPORT(mode) uint32_t h_mode(void) { return (uint32_t)probe_mode(&core); }
/* Stay-awake state: 0 an AWAKE runs (probe_awake), 1 the window or an AWAKE holds the constraints
   (boot_awake), 2 the debug window after start is open, 3 the core's AWAKE end (us), 4 the last
   directive (dir_id | dir_res << 8 | dir_det << 16), 5 linked, 6 DISALLOW_STANDBY held by the
   window, an AWAKE or the power mode (stby_held), 7 the same for DISALLOW_IDLE (idle_held), 8 the
   boot HELLO phase runs (probe_boot_hello), 9 a trial image (probe_trial). */
HOST_EXPORT(awake_state) uint32_t h_awake_state(uint32_t i) {
  uint32_t end = 0;
  const bool on = probe_awake(&core, &end);
  switch (i) {
    case 0: return on;
    case 1: return boot_awake;
    case 2: return boot_window;
    case 3: return end;
    case 4: return core.dir_id | (uint32_t)core.dir_res << 8 | (uint32_t)core.dir_det << 16;
    case 6: return stby_held;
    case 7: return idle_held;
    case 8: return probe_boot_hello(&core);
    case 9: return probe_trial(&core);
    default: return probe_linked(&core);
  }
}
HOST_EXPORT(contact_arm) void h_contact_arm(uint32_t on) { contact_arm(on != 0); }
HOST_EXPORT(make_event) void h_make_event(uint32_t kind) { make_event(&h_ev, (probe_ev_kind_t)kind, false); }
HOST_EXPORT(battery_mv) uint32_t h_battery_mv(void) { return plat_battery_mv(NULL); }
HOST_EXPORT(flash_erase) int32_t h_flash_erase(uint32_t addr) { return plat_flash_erase(NULL, addr); }
/* Runs one action through execute(): kind 0 SLEEP (until wake_at_us), 1 TX of a HEARTBEAT,
   2 RX; the event lands in ev(). */
HOST_EXPORT(execute) void h_execute(uint32_t kind, uint32_t contact_irq, uint32_t abort_on_contact,
                                    uint32_t rx_window_us, uint32_t wake_at_us) {
  static probe_action_t a;
  a.kind = (probe_act_kind_t)kind;
  a.tx_len = (uint8_t)link_encode_heartbeat(a.tx, probe_id, 1, 0, 0, 3000, LINK_RSSI_NONE);
  a.rx_window_us = rx_window_us;
  a.abort_on_contact = abort_on_contact != 0;
  a.wake_at_us = wake_at_us;
  a.contact_irq = contact_irq != 0;
  a.led_on = false;
  a.long_sleep = false;
  execute(&a, &h_ev);
}
#if BOARD_UART_LOG
HOST_EXPORT(log_msg) void h_log_msg(uint32_t v) { LOG_MSG("test", v); }
/* Records n events in the event ring (printed by later sleeps, like any radio error line). */
HOST_EXPORT(log_events) void h_log_events(uint32_t n) {
  for (uint32_t i = 0; i < n; ++i) LOG_RF("test event, a recorded line of about sixty characters", i);
}
/* A probe that has run for a long time: n added to every total the stats lines print per
   interval and to its copy at the last snapshot (the printed values stay the same), the
   standby time past the 32-bit wrap of its milliseconds, rescue and skip set to r. */
HOST_EXPORT(stats_preload) void h_stats_preload(uint32_t n, uint32_t r) {
#define ST_ADD(f) st.f += n; st_last.f += n;
  ST_COUNTS(ST_ADD)
#undef ST_ADD
  const uint64_t units = (uint64_t)n << 16;  /* n seconds of standby */
  st.stby_units += units;
  st_last.stby_units += units;
  clockp_due += n; due_last += n;
  guard_calls += n; guard_last += n;
  clockp_rescues = r;
  stats_skip = r;
}
#endif
#if BOARD_RX_DIAG
/* The widest RX quality lines: the next stats snapshot counts n more of every reply-window count
   (the base of its differences moved back), the interval's RSSI extremes and the highest rejected
   RSSI are dbm, and the longest gaps (interval and since boot) gap_us. */
HOST_EXPORT(rxq_preload) void h_rxq_preload(uint32_t n, int32_t dbm, uint32_t gap_us) {
  rq_last.win = (uint16_t)(rq_last.win - n); rq_last.ok = (uint16_t)(rq_last.ok - n);
  rq_last.bad = (uint16_t)(rq_last.bad - n); rq_last.silent = (uint16_t)(rq_last.silent - n);
  probe_rxq_t *q = &core.rxq;
  q->i_rssi_min = q->i_rssi_max = q->i_bad_rssi = (int8_t)dbm;
  q->i_rssi_sum = dbm; q->i_rssi_n = 1;
  q->i_gap_us = q->gap_boot_us = gap_us;
}
#endif
/* DC/DC controller (BOARD_DCDC_RUNTIME): 0 state (DCDC_ST_*), 1 the boot's refusal (DCDC_REF_*; 0x10 | the
   record's reason when refused by the failure record), 2 the close reason in dcdc[0], 3 time on in this boot (ms,
   the running attempt included), 4 the journal's dcdc[0], 5 dcdc[1], 6 dcdc_fp(), 7 the reset source the gate
   used, 8 station replies (the core's count); station-commanded (BOARD_DCDC_REMOTE, else 0xFFFFFFFF): 9 the
   attempt's id, 10 the effective lease (s), 11 keep, 12 attempts in this boot, 13 the last close reason, 14 the
   block's wait reason now, 15 an accepted on pending (REQ), 16 a failure in this boot. 0xFFFFFFFF without the
   controller. */
HOST_EXPORT(dcdc_state) uint32_t h_dcdc_state(uint32_t i) {
#if BOARD_DCDC_RUNTIME
  switch (i) {
    case 0: return dcdc_st;
    case 1: return dcdc_by_rec ? 0x10u | (dcdc_rec0 & 0xFu) : dcdc_ref;
    case 2: return (jnl.h.dcdc[0] >> 4) & 0xFu;
    case 3: return (uint32_t)((dcdc_on_total_us + (dcdc_st == DCDC_ST_ON ? dcdc_t64 - dcdc_on64 : 0u)) / 1000u);
    case 4: return jnl.h.dcdc[0];
    case 5: return jnl.h.dcdc[1];
    case 6: return dcdc_fp();
    case 7: return dcdc_src;
    case 8: return probe_rxq(&core)->ok;
#if BOARD_DCDC_REMOTE
    case 9: return dcdc_att_id;
    case 10: return (uint32_t)(dcdc_lease_us() / 1000000u);
    case 11: return dcdc_keep_now();
    case 12: return dcdc_attempts;
    case 13: return dcdc_close_last;
    case 14: { uint32_t c; return dcdc_st == DCDC_ST_ARMED ? dcdc_remote_wait(dcdc_mv_last, &c) : 0u; }
    case 15: return dcdc_st == DCDC_ST_REQ;
    case 16: return dcdc_failed;
#endif
    default: break;
  }
#else
  (void)i;
#endif
  return 0xFFFFFFFFu;
}
#if BOARD_DCDC_RUNTIME && BOARD_UART_LOG
/* The widest DC/DC stats line: on_s seconds more time on in this boot (the interval's on_ms stays). */
HOST_EXPORT(dcdc_preload) void h_dcdc_preload(uint32_t on_s) {
  dcdc_on_total_us += (uint64_t)on_s * 1000000u;
  dcdc_on_snap_us += (uint64_t)on_s * 1000000u;
}
#endif
/* plat_reboot() as the core calls it, with this reason (PROBE_REBOOT_*). */
HOST_EXPORT(reboot_with) void h_reboot_with(uint32_t why) {
  core.reboot_cause = (uint8_t)why;
  plat_reboot(NULL);
}
/* The journal (jnl_t, .noinit on the target): address and size in the wasm memory. */
HOST_EXPORT(noinit_addr) uint32_t h_noinit_addr(void) { return (uint32_t)(uintptr_t)&jnl; }
HOST_EXPORT(noinit_size) uint32_t h_noinit_size(void) { return (uint32_t)sizeof jnl; }
/* Firmware statistics: 0 standbys, 1 TI idle calls, 2 WFI calls, 3 sleeps ended by the timer,
   4 by a contact, 5 standby wake-ups by RTC channel 0, 6 by channel 2, 7 by channel 1, 8 by
   none, 9 guard rescues, 10 guard "due", 11 guard calls, 12 stack used (bytes), 13 journal
   state (JNL_*), 14 skipped stats minutes, 15 record number of the next post-mortem record,
   16 last record before this boot, 17 rf errors (post + fs + guard + retry), 18 tx late. */
HOST_EXPORT(app_stat) uint32_t h_app_stat(uint32_t i) {
  switch (i) {
    case 0: return st.stby_n;
    case 1: return st.idle_n;
    case 2: return st.wfi_n;
    case 3: return st.wake_t;
    case 4: return st.wake_c;
    case 5: return st.sw_rtc;
    case 6: return st.sw_guard;
    case 7: return st.sw_edge;
    case 8: return st.sw_other;
    case 9: return clockp_rescues;
    case 10: return clockp_due;
    case 11: return guard_calls;
    case 12: return stack_used();
    case 13: return jnl_state;
#if BOARD_UART_LOG
    case 14: return stats_skip;
#endif
    case 15: return pm_seq;
    case 16: return pm_last_prev;
    case 17: return st.rf_post + st.rf_fs + st.rf_guard + st.rf_retry;
    case 18: return st.tx_late;
    default: return 0xFFFFFFFFu;
  }
}
