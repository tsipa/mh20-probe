/* HOST TEST ONLY. app/main.c compiled for the host model (host_model.c), with exports that
   drive it from tests/verify_mkimage.py: whole loop steps (app_init, app_step) and single
   platform functions. Built five times by the test: with the default options (bring-up
   mode), with BOARD_DEBUG_UART=1 BOARD_EDGE_RTC_CAPTURE=0 (and more), with BOARD_BRINGUP=0
   (the field configuration), with BOARD_BRINGUP=0 BOARD_BOOT_AWAKE_MS=0 (no debug window:
   only the AWAKE directive holds the power constraints) and with BOARD_CONTACT_SIM=1 (the
   contact simulator and its SIM directive). */
#include "host_model.h"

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
   5 now_us, 6 edge_at_arm. */
HOST_EXPORT(ev) uint32_t h_ev_get(uint32_t i) {
  switch (i) {
    case 0: return (uint32_t)h_ev.kind;
    case 1: return h_ev.edge_seen;
    case 2: return h_ev.edge_first_us;
    case 3: return h_ev.edge_us;
    case 4: return h_ev.contact_closed;
    case 6: return h_ev.edge_at_arm;
    default: return h_ev.now_us;
  }
}
HOST_EXPORT(mode) uint32_t h_mode(void) { return (uint32_t)probe_mode(&core); }
/* Stay-awake state: 0 an AWAKE runs (probe_awake), 1 the constraints are held (boot_awake),
   2 the debug window after start is open, 3 the core's AWAKE end (us), 4 the last directive
   (dir_id | dir_res << 8 | dir_det << 16), 5 linked. */
HOST_EXPORT(awake_state) uint32_t h_awake_state(uint32_t i) {
  uint32_t end = 0;
  const bool on = probe_awake(&core, &end);
  switch (i) {
    case 0: return on;
    case 1: return boot_awake;
    case 2: return boot_window;
    case 3: return end;
    case 4: return core.dir_id | (uint32_t)core.dir_res << 8 | (uint32_t)core.dir_det << 16;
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
#endif
