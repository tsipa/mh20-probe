// CC1310 probe application: the platform layer that runs the portable probe logic
// (common/probe_core.h) on the hardware. TI CC13x0 SDK, NoRTOS, GCC.
//
// Loop: probe_step() returns an action (SLEEP, TX, RX); execute() runs it to completion and
// produces the next event. Everything runs in main(); interrupt callbacks only set flags and
// timestamps:
//   - contact edge (PIN driver callback): edge_pending, edge_first_us, edge_last_us (and
//     edge_at_arm cleared when it starts a new batch);
//   - radio (RF driver callback): rf_done, rf_tx_done, rf_tx_end_us, tx_vdds_min;
//   - timer (ClockP callback): clk_fired.
// The watchdog (board/wdt_ops.h) is fed once per loop step and around flash erases, so a
// hang anywhere in a step (a driver spinning, a wait that never ends) resets the chip; an
// unconfirmed image then uses up one bootloader trial.
// The wait loops check their flags with interrupts masked and call the power policy, which
// executes WFI (or enters standby) with the mask still set, so a flag set just before the
// sleep cannot be missed: the pending interrupt ends the WFI immediately.
//
// Time is a free-running 32-bit microsecond count derived from the AON RTC (resolution
// 30.5 us), wrapping every 71.6 minutes; all comparisons use signed differences. The RTC runs
// from SCLK_LF: on the E70 board the RC oscillator RCOSC_LF, whose rate the power driver
// corrects at every radio start-up (board.c). Radio windows and air times are timed by the
// radio timer (24 MHz crystal), not by the RTC. Error budget: README.md, "LF clock".
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <NoRTOS.h>
#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(inc/hw_aon_rtc.h)
#include DeviceFamily_constructPath(inc/hw_fcfg1.h)
#include DeviceFamily_constructPath(driverlib/aon_batmon.h)
#include DeviceFamily_constructPath(driverlib/aon_event.h)
#include DeviceFamily_constructPath(driverlib/aon_rtc.h)
#include DeviceFamily_constructPath(driverlib/aon_wuc.h)
#include DeviceFamily_constructPath(driverlib/cpu.h)
#include DeviceFamily_constructPath(driverlib/rf_data_entry.h)
#include DeviceFamily_constructPath(driverlib/rf_mailbox.h)
#include DeviceFamily_constructPath(driverlib/sys_ctrl.h)
#include <ti/drivers/dpl/ClockP.h>
#include <ti/drivers/dpl/HwiP.h>
#include <ti/drivers/PIN.h>
#include <ti/drivers/pin/PINCC26XX.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/power/PowerCC26XX.h>
#include <ti/drivers/rf/RF.h>

#include "board.h"
#if BOARD_UART_LOG
#include DeviceFamily_constructPath(driverlib/ioc.h)
#include DeviceFamily_constructPath(driverlib/uart.h)
#endif
#include "flash_ops.h"
#include "probe_core.h"
#include "smartrf_settings.h"
#include "wdt_ops.h"

/* PIN_init table: every DIO of the package, unused ones parked (board/board.c). */
extern const PIN_Config *board_pin_init_table(void);
/* Slot base of this link (linker/app_slot_a.ld or app_slot_b.ld). */
extern const uint8_t __slot_base[];

/* Radio guard: an RF operation that has not finished this long after its expected end is
   flushed (driver or radio fault), so the loop can never hang in a wait. */
#define RF_GUARD_US        20000u
/* Worst-case radio power-up + XOSC_HF start + CMD_FS before a command starts. */
#define RF_STARTUP_US      2000u
/* An invalid frame (bad CRC, not for us) ends the radio's RX command early. The window is
   re-opened for the rest of its time if at least this much is left. */
#define RX_REOPEN_MIN_US   400u
#define RX_REOPEN_MAX      4u
/* RAT ticks per microsecond (radio timer runs at 4 MHz). */
#define RAT_PER_US         4u
/* Scheduled TX start (probe_platform_t.tx_sched_us): the first TRIGGERED of a closure starts
   exactly this long after the core step, so its age_us is exact. Measured on the bench:
   step -> TX start with the radio off (power-up, setup, CMD_FS) at most 1.95 ms after WFI and
   about 2.37 ms after standby (XOSC_HF starts from cold); with the radio on, after aborting a
   heartbeat or reply window, up to 0.65 ms. The leads cover that with margin; a start that is
   late anyway goes out at once and is logged ("tx late"). The cost is a constant delay of
   about 1 ms over the average radio start (irrelevant behind a fixed-latency budget). */
#ifndef TX_SCHED_HOT_US
#define TX_SCHED_HOT_US    800u
#endif
#ifndef TX_SCHED_COLD_US
#define TX_SCHED_COLD_US   2600u
#endif
/* Start trigger -> TX start as this platform measures it (TX end in the radio callback minus
   the air time): 0.318 ms on the bench, the same from sleep and with the radio on, within one
   RTC tick. It holds the radio's TX start-up after the trigger and the callback delay. The
   trigger is set this much before tx_at_us, so a scheduled frame starts at tx_at_us on the
   same time reference as the learned lead of the other frames: a trip by the second frame of
   the burst (the first lost) then places the edge exactly like one by the first. */
#ifndef TX_START_LAG_US
#define TX_START_LAG_US    320u
#endif
/* A scheduled TX that started this much after its time is logged (one RTC tick of jitter
   in the measurement is normal). */
#define TX_LATE_LOG_US     40u

/* Command status codes (rf_mailbox.h / rf_prop_mailbox.h): 0x08xx and 0x38xx are errors. */
static inline bool rf_status_error(uint16_t st) {
  return (st & 0xFF00u) == 0x0800u || (st & 0xFF00u) == 0x3800u;
}

/* ---- Time ---------------------------------------------------------------------------------- */

/* AON RTC: SEC in the upper 32 bits, SUBSEC (binary fraction) in the lower 32 bits. The
   result is floor(t * 1e6) mod 2^32: SEC * 1e6 wraps modulo 2^32 consistently. */
static inline uint32_t rtc_to_us(uint64_t v) {
  return (uint32_t)(v >> 32) * 1000000u + (uint32_t)(((uint64_t)(uint32_t)v * 1000000u) >> 32);
}
static uint32_t now_us(void) { return rtc_to_us(AONRTCCurrent64BitValueGet()); }

/* ---- Contact input ----------------------------------------------------------------------- */
static PIN_State pin_state;
static PIN_Handle pins;
static bool contact_armed;
/* Edges since the last event (make_event): the first edge time is kept for the closure time
   of a new closure (probe_event_t.edge_first_us), the latest for the release debounce
   (edge_us). A bouncing closure thus keeps the time of its first edge. edge_at_arm: the first
   edge is the arm time of a contact that already read closed (probe_event_t.edge_at_arm). */
static volatile bool edge_pending, edge_at_arm;
static volatile uint32_t edge_first_us, edge_last_us;

static const PIN_Config pin_list[] = {
  PIN_ID(BOARD_LED_DIO) | PIN_GPIO_OUTPUT_EN | PIN_GPIO_LOW | PIN_PUSHPULL | PIN_DRVSTR_MIN,
  PIN_ID(BOARD_CONTACT_DIO) | PIN_INPUT_EN | PIN_PULLDOWN | PIN_HYSTERESIS | PIN_IRQ_DIS,
#if BOARD_UART_LOG
  /* Debug TX idles as a GPIO driven high; muxed to UART0 only while a line is sent. */
  PIN_ID(BOARD_UART_TX_DIO) | PIN_GPIO_OUTPUT_EN | PIN_GPIO_HIGH | PIN_PUSHPULL,
#endif
  PIN_TERMINATE
};

/* Edge time. With BOARD_EDGE_RTC_CAPTURE, AON RTC channel 1 (capture mode) latched the RTC
   in its CH1CAPT register (SEC[15:0].SUBSEC[31:16], 16.16 seconds) on the IO edge event, in
   hardware, also while the MCU was in standby, and set its event flag. The capture is used
   only if the flag is set (it belongs to an edge since the last clear) and it is less than
   1 s old; otherwise the callback time is used. The capture fires on the rising edge of
   AON_EVENT_IO, which stays high until the PIN driver clears the edge flag, so bounces
   within one interrupt keep the time of the first edge. The capture register is read
   before the RTC, so a capture of a newer edge in between cannot give a negative age.
   (The compare register CH1CMP, which AONRTCCompareValueGet() reads, is not written by a
   capture.) VERIFY (CC13x0 SDK): AON_RTC_O_CH1CAPT and AONRTCEventGet() as in the CC13x2
   driverlib; the CC13x0 TRM documents the same CH1CAPT register. */
static uint32_t edge_timestamp(void) {
#if BOARD_EDGE_RTC_CAPTURE
  const bool captured = AONRTCEventGet(AON_RTC_CH1);
  const uint32_t capt = HWREG(AON_RTC_BASE + AON_RTC_O_CH1CAPT);
  if (captured) AONRTCEventClear(AON_RTC_CH1);
  const uint64_t v = AONRTCCurrent64BitValueGet();
  const uint32_t now = rtc_to_us(v);
  const uint32_t age = (uint32_t)(v >> 16) - capt;  /* 1/65536 s, modulo 2^32 */
  if (captured && age < 0x10000u) return now - (uint32_t)(((uint64_t)age * 1000000u) >> 16);
  return now;
#else
  return now_us();
#endif
}

static void contact_cb(PIN_Handle h, PIN_Id id) {
  (void)h; (void)id;
  const uint32_t t = edge_timestamp();
  if (!edge_pending) { edge_first_us = t; edge_at_arm = false; }
  edge_last_us = t;
  edge_pending = true;
}

/* Arms (pull-up + both-edge interrupt) or disarms (pull-down, no interrupt) the input. When
   arming, the pull-up first charges the filter capacitor; the edge this causes (and its RTC
   capture) is cleared before the interrupt is enabled. A contact that already reads closed
   then counts as an edge at the arm time (probe_core.h, edge_seen): it may have closed while
   the input was disarmed (sniff), and a closed contact gives no edge once armed. The level
   is sampled after the interrupt is enabled, so an edge in between is never lost. */
static void contact_arm(bool on) {
  if (on == contact_armed) return;
  const PIN_Id id = PIN_ID(BOARD_CONTACT_DIO);
  if (on) {
    PIN_setConfig(pins, PIN_BM_PULLING | PIN_BM_IRQ, id | PIN_PULLUP | PIN_IRQ_DIS);
    CPUdelay(BOARD_DELAY_US(BOARD_CONTACT_SETTLE_US));
    PIN_clrPendInterrupt(pins, id);
#if BOARD_EDGE_RTC_CAPTURE
    AONRTCEventClear(AON_RTC_CH1);
#endif
  } else {
    PIN_setInterrupt(pins, id | PIN_IRQ_DIS);
    PIN_setConfig(pins, PIN_BM_PULLING, id | PIN_PULLDOWN);
  }
  uintptr_t key = HwiP_disable();
  edge_pending = edge_at_arm = false;
  HwiP_restore(key);
  contact_armed = on;
  if (!on) return;
  PIN_setInterrupt(pins, id | PIN_IRQ_BOTHEDGES);
  key = HwiP_disable();
  if (!edge_pending && PIN_getInputValue(id) == BOARD_CONTACT_TOUCH_LEVEL) {
    edge_first_us = edge_last_us = now_us();
    edge_pending = edge_at_arm = true;
  }
  HwiP_restore(key);
}

/* Disarmed, the input is not sampled (it reads low through the pull-down). "Closed" means a
   touch, whatever the switch type (BOARD_CONTACT_NC). */
static bool contact_closed(void) {
  return contact_armed && PIN_getInputValue(PIN_ID(BOARD_CONTACT_DIO)) == BOARD_CONTACT_TOUCH_LEVEL;
}

static bool contact_abort_pending(bool abortable) { return abortable && edge_pending; }

/* ---- Timer ------------------------------------------------------------------------------- */
static ClockP_Struct clk_struct;
static ClockP_Handle clk;
static volatile bool clk_fired;

static void clk_fxn(uintptr_t arg) { (void)arg; clk_fired = true; }

static void timer_start(uint32_t us) {
  uint32_t ticks = us / ClockP_getSystemTickPeriod();
  if (ticks == 0) ticks = 1;
  ClockP_stop(clk);
  clk_fired = false;
  ClockP_setTimeout(clk, ticks);
  ClockP_start(clk);
}

/* Waits with the power policy (WFI or standby) while cond is true. See the file comment. */
#define IDLE_WHILE(cond)                                                             \
  for (;;) {                                                                         \
    const uintptr_t key_ = HwiP_disable();                                           \
    if (!(cond)) { HwiP_restore(key_); break; }                                      \
    Power_idleFunc();                                                                \
    HwiP_restore(key_);                                                              \
  }

/* ---- Debug UART ---------------------------------------------------------------------------- */
#if BOARD_UART_LOG
/* Polled TX with driverlib. The UART is powered (SERIAL domain + clock through the power
   driver) only while a line is sent, and the line is drained before returning, so standby
   never cuts a transmission. Between lines the TX pin is a GPIO driven high (the UART idle
   level): left muxed to the powered-down UART, it would fall low and the receiver would see
   a break (TI's UARTCC26XX driver parks TX as a high GPIO for the same reason). It is muxed
   to the UART only after the UART is enabled and back to the GPIO before the UART is
   disabled. VERIFY (CC13x0 SDK): PINCC26XX_setMux() and PINCC26XX_MUX_GPIO in
   ti/drivers/pin/PINCC26XX.h. */
static void log_begin(void) {
  Power_setDependency(PowerCC26XX_PERIPH_UART0);
  UARTConfigSetExpClk(UART0_BASE, BOARD_CPU_HZ, BOARD_DEBUG_UART_BAUD,
                      UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
  UARTEnable(UART0_BASE);
  PINCC26XX_setMux(pins, PIN_ID(BOARD_UART_TX_DIO), IOC_PORT_MCU_UART0_TX);
}
static void log_end(void) {
  while (UARTBusy(UART0_BASE)) {}
  PINCC26XX_setMux(pins, PIN_ID(BOARD_UART_TX_DIO), PINCC26XX_MUX_GPIO);
  UARTDisable(UART0_BASE);
  Power_releaseDependency(PowerCC26XX_PERIPH_UART0);
}
static void log_str(const char *s) { while (*s) UARTCharPut(UART0_BASE, (uint8_t)*s++); }
static void log_hex(uint32_t v, unsigned digits) {
  while (digits--) UARTCharPut(UART0_BASE, (uint8_t)"0123456789abcdef"[(v >> (4u * digits)) & 15u]);
}
static void log_kv(const char *k, uint32_t v, unsigned digits) { log_str(k); log_hex(v, digits); }
static void log_dec(uint32_t v) {
  char d[10];
  unsigned n = 0;
  do { d[n++] = (char)('0' + v % 10u); v /= 10u; } while (v && n < sizeof d);
  while (n) UARTCharPut(UART0_BASE, (uint8_t)d[--n]);
}
/* "[seconds.milliseconds] " of an AON RTC value (uptime since the RTC was enabled). */
static void log_ts_at(uint64_t v) {
  const uint32_t ms = (uint32_t)(((uint64_t)(uint32_t)v * 1000u) >> 32);
  log_str("[");
  log_dec((uint32_t)(v >> 32));
  UARTCharPut(UART0_BASE, (uint8_t)'.');
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms / 100u));
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms / 10u % 10u));
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms % 10u));
  log_str("] ");
}
/* One timestamped event line ("dmesg"): EVLOG(log_str("..."); log_dec(x); ...) stamps it
   now, EVLOG_AT(rtc, ...) with the RTC value of the event. A line costs about 4 ms of UART
   time with the CPU awake. Printed at once only where no timing depends on it (start-up,
   a sniff sleep, a reboot); everything else goes through the event ring below. */
#define EVLOG_AT(rtc, ...) do { log_begin(); log_ts_at(rtc); __VA_ARGS__; log_str("\r\n"); log_end(); } while (0)
#define EVLOG(...) EVLOG_AT(AONRTCCurrent64BitValueGet(), __VA_ARGS__)
static void log_msg(const char *s, uint32_t v) { EVLOG(log_str(s); log_kv(" ", v, 8)); }
#define LOG_MSG(s, v) log_msg(s, v)

static const char *mode_name(probe_mode_t m) {
  switch (m) {
    case PROBE_MODE_SNIFF: return "SNIFF";
    case PROBE_MODE_ACTIVE: return "ACTIVE";
    case PROBE_MODE_TRIGGERED: return "TRIGGERED";
    case PROBE_MODE_RELEASING: return "RELEASING";
    case PROBE_MODE_OTA: return "OTA";
  }
  return "?";
}

/* Event ring: events are recorded with their RTC time where they happen (mode and link
   changes after every core step, sleep wake-ups, the end of the debug window, radio errors)
   and printed later by log_flush(), at the start of a sleep the core has scheduled with
   room to spare (app_step) and before a reboot. Recording costs no UART time, so no line
   ever sits inside a radio action, between a wake-up and its TX or RX, or between an event
   and the core step that takes its time as "now". When full, the oldest event is dropped
   and counted. */
enum { LOG_K_MODE, LOG_K_WAKE, LOG_K_SLEEP, LOG_K_WINDOW, LOG_K_RF, LOG_K_SIM, LOG_K_SIM_DONE, LOG_K_TRIG };
typedef struct {
  uint64_t rtc;
  const char *text;
  uint32_t value, value2;
  uint8_t kind, aux;
} log_rec_t;
#define LOG_RING 32u
static log_rec_t log_ring[LOG_RING];
static volatile uint8_t log_head, log_count;
static volatile uint16_t log_dropped;

/* May be called from a ClockP callback (the contact simulator) as well as the main loop:
   the ring indices change with interrupts masked. */
static void log_push2(uint8_t kind, const char *text, uint32_t value, uint32_t value2, uint8_t aux) {
  const uint64_t rtc = AONRTCCurrent64BitValueGet();
  const uintptr_t key = HwiP_disable();
  if (log_count == LOG_RING) {
    log_head = (uint8_t)((log_head + 1u) % LOG_RING);
    log_count--;
    if (log_dropped < 0xFFFFu) log_dropped++;
  }
  log_rec_t *r = &log_ring[(log_head + log_count) % LOG_RING];
  r->rtc = rtc;
  r->text = text;
  r->value = value;
  r->value2 = value2;
  r->kind = kind;
  r->aux = aux;
  log_count++;
  HwiP_restore(key);
}
static void log_push(uint8_t kind, const char *text, uint32_t value, uint8_t aux) {
  log_push2(kind, text, value, 0u, aux);
}

static void log_rec(const log_rec_t *r) {
  switch (r->kind) {
    case LOG_K_MODE:
      log_str("mode "); log_str(mode_name((probe_mode_t)r->value)); log_str(r->aux ? ", linked" : ", not linked");
      break;
    case LOG_K_WAKE: log_str("wake: "); log_str(r->text); break;
    case LOG_K_SLEEP: log_str("sleep "); log_dec(r->value); log_str(" ms"); break;
    case LOG_K_WINDOW:
      log_str("debug window closed: standby allowed");
      log_str(!r->value ? ", JTAG power domain off"
              : BOARD_JTAG_PD_OFF ? ", JTAG power domain was on (debugger session since power-on): off"
                                  : ", JTAG power domain on (left on: BOARD_JTAG_PD_OFF=0)");
      break;
    case LOG_K_SIM: log_str("sim touch #"); log_dec(r->value); log_str(" "); log_str(r->text); break;
    case LOG_K_SIM_DONE: log_str("sim "); log_str(r->text); log_str(" done: "); log_dec(r->value); log_str(" touches"); break;
    case LOG_K_TRIG:  /* see log_trig() */
      log_str("trig edge>step "); log_dec(r->value >> 16); log_str(" step>tx "); log_dec(r->value & 0xFFFFu);
      log_str(r->aux & 1u ? " cold" : " hot"); log_str(" age sent "); log_dec(r->value2 >> 16);
      log_str(" true "); log_dec(r->value2 & 0xFFFFu); log_str(" us");
      break;
    default: log_str(r->text); log_kv(" ", r->value, 8); break;
  }
}

/* Prints the recorded events in order. With stop_on_edge it stops before the next line as
   soon as a contact edge is pending (the rest stays recorded), so a touch waits for at most
   the line being printed (about 4 ms) before its TRIGGERED burst. */
static void log_flush(bool stop_on_edge) {
  for (;;) {
    if (stop_on_edge && contact_armed && edge_pending) return;
    uintptr_t key = HwiP_disable();
    const uint16_t dropped = log_dropped;
    log_dropped = 0;
    log_rec_t r = {0u, NULL, 0u, 0u, 0u, 0u};
    const bool have = log_count != 0;
    if (have && !dropped) {          /* take the oldest record off the ring */
      r = log_ring[log_head];
      log_head = (uint8_t)((log_head + 1u) % LOG_RING);
      log_count--;
    }
    HwiP_restore(key);
    if (dropped) EVLOG(log_str("("); log_dec(dropped); log_str(" older events dropped)"));
    else if (have) EVLOG_AT(r.rtc, log_rec(&r));
    else return;
  }
}
#define LOG_EVENT(kind, text, value, aux) log_push((kind), (text), (value), (aux))
#define LOG_RF(text, value) log_push(LOG_K_RF, (text), (value), 0)
#else
#define EVLOG(...) ((void)0)
#define LOG_MSG(s, v) ((void)0)
#define LOG_EVENT(kind, text, value, aux) ((void)0)
#define LOG_RF(text, value) ((void)0)
#endif

#if BOARD_DEBUG_UART
/* One line per step: time, event (kind, contact, edge, rx length), action (kind, length,
   window or wake time, flags), core mode. */
static void log_step(const probe_event_t *ev, const probe_action_t *a, const probe_core_t *c) {
  log_begin();
  log_kv("t", ev->now_us, 8); log_kv(" e", (uint32_t)ev->kind, 1);
  log_kv(" c", ev->contact_closed, 1); log_kv(" g", ev->edge_seen, 1);
  if (ev->kind == PROBE_EV_RX_FRAME) { log_kv(" r", ev->rx_len, 2); log_kv(" s", (uint8_t)ev->rssi, 2); }
  log_kv(" | a", (uint32_t)a->kind, 1);
  if (a->kind == PROBE_ACT_SLEEP) log_kv(" w", a->wake_at_us, 8);
  else { log_kv(" l", a->tx_len, 2); log_kv(" x", a->rx_window_us, 5); }
  log_kv(" f", (uint32_t)a->contact_irq | (uint32_t)a->abort_on_contact << 1 | (uint32_t)a->led_on << 2, 1);
  log_kv(" m", (uint32_t)probe_mode(c), 1);
  log_str("\r\n");
  log_end();
}
#define LOG_STEP(ev, a, c) log_step(ev, a, c)
#else
#define LOG_STEP(ev, a, c) ((void)0)
#endif

/* ---- Radio ------------------------------------------------------------------------------- */
static RF_Object rf_obj;
static RF_Handle rf;
static bool rf_need_fs = true;   /* radio powered down (or failed) since the last CMD_FS */
static bool rf_last_cold;        /* the last do_radio() had to start the radio (bring-up log) */
static volatile bool rf_done, rf_tx_done;
#define RF_STATUS_PROP_DONE_OK 0x3400u  /* rf_prop_mailbox.h PROP_DONE_OK */
static volatile bool rf_tx_busy;  /* a CMD_PROP_TX is posted and its end has not been seen */
static volatile uint32_t rf_tx_end_us;
/* Lowest BATMON reading (raw, 3.8 V fixed point) taken at the end of a TX since the last
   plat_battery_mv() call; VDDS_NONE = no TX since then. */
#define VDDS_NONE 0xFFFFu
static volatile uint16_t tx_vdds_min = VDDS_NONE;
static uint32_t last_tx_start_us;
static uint32_t probe_id;

static uint8_t tx_buf[LINK_FRAME_MAX] __attribute__((aligned(4)));
/* One general data entry: length byte + up to LINK_MAX_LEN bytes + appended RSSI byte. */
#define RX_ENTRY_DATA (1u + LINK_MAX_LEN + 1u)
static uint8_t rx_entry[sizeof(rfc_dataEntryGeneral_t) + RX_ENTRY_DATA] __attribute__((aligned(4)));
static dataQueue_t rx_queue;
static uint8_t rx_frame[LINK_FRAME_MAX];
static int8_t rx_rssi;

static void rf_cb(RF_Handle h, RF_CmdHandle ch, RF_EventMask e) {
  (void)h; (void)ch;
  /* CMD_PROP_TX raises no TX_DONE interrupt (seen on a CC1310): its end is a command-done
     event with its own status set. The CMD_FS in front of it also raises command-done. */
  if (rf_tx_busy && (e & (RF_EventCmdDone | RF_EventLastCmdDone)) &&
      *(volatile uint16_t *)&RF_cmdPropTx.status == RF_STATUS_PROP_DONE_OK) {
    rf_tx_busy = false;
    rf_tx_end_us = now_us();
    rf_tx_done = true;
    /* VDDS under load: BATMON measures continuously, so the value read right at the end of
       the TX comes from a measurement taken while the PA drew its current (an estimated
       20 mA at 10 dBm with the global LDO, see README.md "Power"), when a cold or worn cell
       sags most. VERIFY on hardware that the BATMON update interval is shorter than a frame
       (3.5 ms or more) and the reading shows the sag. */
    const uint32_t v = AONBatMonBatteryVoltageGet();
    if (v < tx_vdds_min) tx_vdds_min = (uint16_t)v;
  }
  if (e & (RF_EventLastCmdDone | RF_EventCmdAborted | RF_EventCmdStopped | RF_EventCmdCancelled)) rf_done = true;
}

static void rx_entry_reset(void) {
  rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)rx_entry;
  e->pNextEntry = rx_entry;           /* circular single entry */
  e->status = DATA_ENTRY_PENDING;
  e->config.type = DATA_ENTRY_TYPE_GEN;
  e->config.lenSz = 0;                /* no length prefix: the frame's own length byte is kept */
  e->config.irqIntv = 0;
  e->length = RX_ENTRY_DATA;
  rx_queue.pCurrEntry = rx_entry;
  rx_queue.pLastEntry = NULL;
}

/* Checks the received entry. A frame is delivered to the core only if its software CRC is
   valid and it is a station frame for this probe (or broadcast); anything else (noise that
   matched the sync word, another probe's frame) lets the window continue. */
static bool rx_entry_take(void) {
  const rfc_dataEntryGeneral_t *e = (const rfc_dataEntryGeneral_t *)rx_entry;
  if (e->status != DATA_ENTRY_FINISHED) return false;
  const uint8_t *d = &e->data;
  const uint8_t len = d[0];
  if (len < LINK_HEADER_LEN + LINK_CRC_LEN || len > LINK_MAX_LEN) return false;
  if (link_crc16(d, len - 1u) != (uint16_t)((d[len - 1u] << 8) | d[len])) return false;
  const uint32_t id = link_get32(d + 2);
  if (link_from_probe(d[1]) || (id != probe_id && id != LINK_BROADCAST_ID)) return false;
  for (unsigned i = 0; i <= len; ++i) rx_frame[i] = d[i];
  rx_rssi = (int8_t)d[len + 1u];
  return true;
}

/* Posts op and waits for its end, a contact edge (if abortable) or the guard time. On the
   edge or the guard everything queued is aborted hard (the callback reports it). Returns 0
   when the command ended, 1 on a contact edge, 2 on the guard time or a post error.
   The wait holds DISALLOW_IDLE: TI's idle mode powers the CPU domain down, and waking it
   for the radio interrupt took about 60 us on the bench. That delayed the TX-end timestamp
   (which times the TX start for age_us and the learned lead) and the next frame of a
   TRIGGERED burst. WFI costs nothing next to the radio's own current. */
static int rf_exec(RF_Op *op, uint32_t guard_us, bool abortable) {
  rf_done = false;
  const RF_CmdHandle ch = RF_postCmd(rf, op, RF_PriorityNormal, rf_cb,
                                     RF_EventLastCmdDone | RF_EventCmdDone | RF_EventRxEntryDone |
                                     RF_EventCmdAborted | RF_EventCmdStopped | RF_EventCmdCancelled);
  if (ch < 0) { LOG_RF("rf post", (uint32_t)ch); return 2; }
  Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
  timer_start(guard_us);
  IDLE_WHILE(!rf_done && !contact_abort_pending(abortable) && !clk_fired);
  ClockP_stop(clk);
  Power_releaseConstraint(PowerCC26XX_DISALLOW_IDLE);
  if (rf_done) return 0;
  const int why = contact_abort_pending(abortable) ? 1 : 2;
  RF_flushCmd(rf, RF_CMDHANDLE_FLUSH_ALL, 0);
  const uint32_t t0 = now_us();
  while (!rf_done && now_us() - t0 < 3000u) {}
  return why;
}

/* Runs op, after the radio start (power-up, setup and CMD_FS) when the synthesizer must be
   programmed, and waits for its end, a contact edge (if abortable) or the guard time.
   Returns true if the operation ran to its end; on false the radio queue was flushed.
   *aborted = stopped by a contact edge.
   The radio start is a command of its own that a contact edge does not stop: a touch during
   it waits for its end (at most about 2 ms) and then skips the operation, so the TRIGGERED
   that follows goes out hot and the touch costs no more than the radio start every TRIGGERED
   from a powered-down radio needs anyway; chained in front of the operation and aborted with
   it, the start would be lost and had to be repeated. A hard abort of the operation itself
   (TX or RX) leaves the synthesizer programmed. (The 8 ms trips of about 0.7 % of touches
   seen on the bench have another cause: a TRIGGERED sent while the station transmits its ACK
   is lost, and the trip comes with the second frame of the burst; docs/probe-link.md.) */
static bool rf_run(RF_Op *op, uint32_t expected_us, bool abortable, bool *aborted, const uint32_t *start_at) {
  *aborted = false;
  rf_tx_busy = false;
  rf_tx_done = false;
  if (rf_need_fs) {
    RF_cmdFs.status = IDLE;
    RF_cmdFs.pNextOp = NULL;
    RF_cmdFs.condition.rule = COND_NEVER;
    if (rf_exec((RF_Op *)&RF_cmdFs, RF_STARTUP_US + RF_GUARD_US, false) != 0 || RF_cmdFs.status != DONE_OK) {
      LOG_RF("rf fs", RF_cmdFs.status);  /* rf_need_fs stays set: the next command starts again */
      return false;
    }
    rf_need_fs = false;
  }
  if (contact_abort_pending(abortable)) { *aborted = true; return false; }  /* touched during the start */
  rf_tx_busy = op == (RF_Op *)&RF_cmdPropTx;
  if (start_at) {
    /* Absolute start on the radio timer, set after the radio start so the RAT is running
       (the driver posts a command due this soon at once; the radio core waits for the
       time). pastTrig: a time already passed starts at once instead of failing. */
    const uintptr_t key = HwiP_disable();
    const uint32_t rat = RF_getCurrentTime(), t = now_us();
    HwiP_restore(key);
    const int32_t ahead = (int32_t)(*start_at - t) - (int32_t)TX_START_LAG_US;
    op->startTrigger.triggerType = TRIG_ABSTIME;
    op->startTrigger.pastTrig = 1;
    op->startTime = rat + (ahead > 0 ? (uint32_t)ahead * RAT_PER_US : 0u);
  }
  switch (rf_exec(op, expected_us + RF_STARTUP_US + RF_GUARD_US, abortable)) {
    case 0: return true;
    case 1: *aborted = true; return false;
    default:  /* guard time-out or post error: a fault, start the radio again next time */
      rf_need_fs = true;
      LOG_RF("rf guard", expected_us);
      return false;
  }
}

/* Executes a TX (with optional reply window) or an RX action. */
static probe_ev_kind_t do_radio(const probe_action_t *a, bool *got_frame) {
  const bool tx = a->kind == PROBE_ACT_TX;
  const bool rx = !tx || a->rx_window_us > 0;
  const bool abortable = a->abort_on_contact && contact_armed;
  const bool cold = rf_need_fs;
  bool aborted = false;
  *got_frame = false;
  rf_last_cold = cold;
  if (contact_abort_pending(abortable)) return PROBE_EV_CONTACT;

  uint8_t len = 0;
  uint32_t expected = 0;
  if (tx) {
    len = a->tx[0];
    if (len > LINK_MAX_LEN || (uint32_t)len + 1u > a->tx_len) len = 0;  /* malformed: send nothing useful */
    for (unsigned i = 0; i < len; ++i) tx_buf[i] = a->tx[1 + i];
    RF_cmdPropTx.status = IDLE;
    RF_cmdPropTx.pktLen = len;
    RF_cmdPropTx.pPkt = tx_buf;
    RF_cmdPropTx.pNextOp = rx ? (rfc_radioOp_t *)&RF_cmdPropRx : NULL;
    RF_cmdPropTx.condition.rule = rx ? COND_ALWAYS : COND_NEVER;
    RF_cmdPropTx.startTrigger.triggerType = TRIG_NOW;  /* rf_run() sets a scheduled start */
    RF_cmdPropTx.startTrigger.pastTrig = 0;
    RF_cmdPropTx.startTime = 0;
    expected += link_airtime_us(len);
    if (a->tx_at_valid) {  /* the wait for the start time, bounded by the core's lead */
      const int32_t ahead = (int32_t)(a->tx_at_us - now_us());
      if (ahead > 0) expected += (uint32_t)ahead;
    }
  }
  if (rx) {
    rx_entry_reset();
    RF_cmdPropRx.status = IDLE;
    RF_cmdPropRx.pQueue = &rx_queue;
    RF_cmdPropRx.pNextOp = NULL;
    RF_cmdPropRx.condition.rule = COND_NEVER;
    RF_cmdPropRx.endTrigger.triggerType = TRIG_REL_START;
    RF_cmdPropRx.endTime = a->rx_window_us * RAT_PER_US;
    /* + the longest frame whose sync word arrives at the very end of the window */
    expected += a->rx_window_us + link_airtime_us(LINK_MAX_LEN);
  }
  RF_Op *op = tx ? (RF_Op *)&RF_cmdPropTx : (RF_Op *)&RF_cmdPropRx;
  const uint32_t *start_at = tx && a->tx_at_valid ? &a->tx_at_us : NULL;
  const uint32_t t_post = now_us();
  bool ok = rf_run(op, expected, abortable, &aborted, start_at);
  if (ok && !rf_need_fs && rf_status_error(tx ? RF_cmdPropTx.status : RF_cmdPropRx.status)) {
    /* The command failed although the synthesizer was assumed programmed: retry once with
       CMD_FS in front. */
    LOG_RF("rf retry", tx ? RF_cmdPropTx.status : RF_cmdPropRx.status);
    rf_need_fs = true;
    if (rx) rx_entry_reset();
    RF_cmdPropTx.status = RF_cmdPropRx.status = IDLE;
    ok = rf_run(op, expected, abortable, &aborted, start_at);
  }
  if (rf_tx_done) {
    last_tx_start_us = rf_tx_end_us - link_airtime_us(len);
    /* A scheduled start that came late: the frame's age_us is short by that much. */
    if (start_at && (int32_t)(last_tx_start_us - *start_at) > (int32_t)TX_LATE_LOG_US)
      LOG_RF("tx late", last_tx_start_us - *start_at);
  }
  if (aborted) return PROBE_EV_CONTACT;
  if (!rx) return PROBE_EV_TX_DONE;
  if (!ok) return PROBE_EV_RX_TIMEOUT;

  /* Window end in local time: from the end of the TX, or from the post time plus the radio
     start-up when the radio was off (a re-opened window may then run slightly long). */
  const uint32_t win_end = (tx && rf_tx_done ? rf_tx_end_us : t_post + (cold ? RF_STARTUP_US : 0u)) + a->rx_window_us;
  for (unsigned n = 0;; ++n) {
    if (rx_entry_take()) { *got_frame = true; return PROBE_EV_RX_FRAME; }
    const int32_t left = (int32_t)(win_end - now_us());
    if (((rfc_dataEntryGeneral_t *)rx_entry)->status != DATA_ENTRY_FINISHED ||
        left < (int32_t)RX_REOPEN_MIN_US || n >= RX_REOPEN_MAX) return PROBE_EV_RX_TIMEOUT;
    rx_entry_reset();
    RF_cmdPropRx.status = IDLE;
    RF_cmdPropRx.endTime = (uint32_t)left * RAT_PER_US;
    if (!rf_run((RF_Op *)&RF_cmdPropRx, (uint32_t)left + link_airtime_us(LINK_MAX_LEN), abortable, &aborted, NULL))
      return aborted ? PROBE_EV_CONTACT : PROBE_EV_RX_TIMEOUT;
  }
}

/* Lets the RF driver power the radio down (and release XOSC_HF) before sleeping. */
static void rf_sleep(void) {
  RF_yield(rf);
  rf_need_fs = true;
}

/* ---- Debug window after start ---------------------------------------------------------------
   For BOARD_BOOT_AWAKE_MS after app_init() the chip neither enters standby nor TI's idle mode:
   both power down the CPU domain (the NoRTOS policy's idle path calls
   PRCMPowerDomainOff(PRCM_DOMAIN_CPU) before PRCMDeepSleep()), and with it the debug access
   port, so a cJTAG connect fails (board.h). With DISALLOW_STANDBY and DISALLOW_IDLE held the
   policy only executes WFI (PRCMSleep()) with the CPU domain on, and a debugger can always
   connect without the RST line. The first loop step or sleep chunk after the window releases
   both constraints. The station's AWAKE directive (`probe awake <s>`, probe_awake()) holds
   them the same way while it runs, so a debugger can be attached to an assembled probe
   without the RST line; the sleeps stay chunked with a feed (do_sleep), so the watchdog
   keeps counting, and the AWAKE ends on its own (at most 1800 s).
   When the hold ends (window or AWAKE) the JTAG power domain is also switched off: a
   debugger session (flashing, a memory read) leaves it on, a pin reset does not clear it
   (only a power-on reset does), and while it is on standby is not the real one.
   AONWUCJtagPowerOff() only takes effect with no debugger attached; one that connects later
   powers the domain up again by itself, so debug access is not affected. The log line says
   whether it was on. */
static bool jtag_pd_on(void) { return (AONWUCPowerStatusGet() & AONWUC_JTAG_POWER_ON) != 0; }
static bool boot_awake;            /* the two constraints are held */
static uint32_t boot_awake_end_us;
static bool boot_window;           /* the debug window after start is open */
static uint32_t boot_window_end_us;
static probe_core_t core;          /* the main loop's core (defined again with it below) */

static void boot_awake_start(void) {
#if BOARD_BOOT_AWAKE_MS
  Power_setConstraint(PowerCC26XX_DISALLOW_STANDBY);
  Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
  boot_awake = boot_window = true;
  boot_awake_end_us = boot_window_end_us = now_us() + (uint32_t)BOARD_BOOT_AWAKE_MS * 1000u;
  EVLOG(log_str("debug window: no standby for "); log_dec((uint32_t)BOARD_BOOT_AWAKE_MS / 1000u);
        log_str(" s, a debugger can connect without RST"));
#endif
}

/* Holds the constraints while the debug window is open or an AWAKE runs; boot_awake_end_us
   is the later of the two ends (do_sleep() ends its chunks there). An AWAKE whose end has
   passed counts as over before the core's next step notices it. */
static void boot_awake_poll(void) {
  const uint32_t now = now_us();
  if (boot_window && (int32_t)(now - boot_window_end_us) >= 0) boot_window = false;
  uint32_t e = 0;
  const bool ca = probe_awake(&core, &e) && (int32_t)(e - now) > 0;
  const bool want = boot_window || ca;
  if (want && !boot_awake) {
    Power_setConstraint(PowerCC26XX_DISALLOW_STANDBY);
    Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
    boot_awake = true;
    LOG_EVENT(LOG_K_RF, "stay-awake: no standby, a debugger can connect; ms left", (e - now) / 1000u, 0);
  }
  if (!want && boot_awake) {
    const bool jtag_was_on = jtag_pd_on();
#if BOARD_JTAG_PD_OFF
    AONWUCJtagPowerOff();
#endif
    Power_releaseConstraint(PowerCC26XX_DISALLOW_IDLE);
    Power_releaseConstraint(PowerCC26XX_DISALLOW_STANDBY);
    boot_awake = false;
    LOG_EVENT(LOG_K_WINDOW, NULL, jtag_was_on ? 1u : 0u, 0);
    (void)jtag_was_on;  /* builds without the log */
  }
  if (want) boot_awake_end_us = boot_window && (!ca || (int32_t)(boot_window_end_us - e) > 0) ? boot_window_end_us : e;
}

/* ---- Contact simulator (BOARD_CONTACT_SIM, bench only) --------------------------------------
   The probe touches its own contact: DIO0 driven high as an output (maximum drive strength)
   overrides the closed NC switch through R1 (1 kohm, about 3.3 mA), exactly as if the switch
   opened; output off lets the switch pull the input low again. The edges take the real path:
   pad, PIN interrupt, RTC capture, core, radio, station. A ClockP-timed player runs the
   scenario table in a loop, logging every touch and the end of every scenario, so the
   station's counters (closures, late trips) can be checked against the log. Bounce pulses
   are busy-waited in the ClockP callback (a few ms at most). The input must stay armed (the
   probe linked and awake): touches while it sleeps are not seen, by design. */
#if BOARD_CONTACT_SIM
typedef struct {
  const char *name;
  uint16_t hold_ms;     /* 0: no hold, the bounce burst alone (a glitch) */
  uint16_t hold_rnd_ms; /* hold + random(0..rnd) */
  uint16_t pulse_us;    /* bounce pulse width (+-50 %, random) */
  uint16_t gap_ms, gap_rnd_ms;  /* pause before the next touch: gap + random(0..rnd) */
  uint8_t make_n, break_n;      /* bounce pulses; with rnd_bounce random 0..n each */
  uint8_t rnd_bounce, count;
} sim_scn_t;
static const sim_scn_t sim_table[] = {
  /* name              hold  rnd pulse  gap   rnd make brk rndb  n */
  {"fixed-50ms-1s",      50,   0,    0, 950,    0,  0,  0,  0, 30},
  {"clean-5ms",           5,   0,    0, 800,  700,  0,  0,  0,  6},
  {"clean-20ms",         20,   0,    0, 800,  700,  0,  0,  0,  6},
  {"clean-100ms",       100,   0,    0, 800,  700,  0,  0,  0,  6},
  {"clean-1s",         1000,   0,    0, 800,  700,  0,  0,  0,  3},
  {"make-bounce",       100,   0,   80, 800,  700,  5,  0,  0, 10},
  {"make-bounce-slow",  100,   0,  400, 800,  700,  4,  0,  0, 10},
  {"break-bounce",      100,   0,   80, 800,  700,  0,  5,  0, 10},
  {"break-bounce-slow", 100,   0,  400, 800,  700,  0,  4,  0, 10},
  {"both-bounce",        50,   0,  150, 800,  700,  3,  3,  0, 10},
  {"glitch-20us",         0,   0,   20, 800,  700,  1,  0,  0, 10},
  {"glitch-200us",        0,   0,  200, 800,  700,  1,  0,  0, 10},
  {"glitch-1ms",          1,   0,    0, 800,  700,  0,  0,  0, 10},
  {"rapid-100ms",        30,   0,    0,  70,    0,  0,  0,  0, 20},
  {"rapid-250ms",        50,   0,    0, 200,    0,  0,  0,  0, 20},
  {"random",              5, 495,  150, 200, 1500,  3,  3,  1, 60},
};
#define SIM_N        (sizeof sim_table / sizeof sim_table[0])
#define SIM_START_MS 15000u  /* after start: time to link */
#define SIM_PAUSE_MS 3000u   /* between scenarios: the station's counters settle */
static ClockP_Struct sim_clk_struct;
static ClockP_Handle sim_clk;
static uint8_t sim_scn, sim_left;
static uint16_t sim_rng = 0xACE1u;
static uint32_t sim_seq;

static uint16_t sim_rand(void) {  /* 16-bit Galois LFSR */
  const uint16_t lsb = (uint16_t)(sim_rng & 1u);
  sim_rng = (uint16_t)(sim_rng >> 1);
  if (lsb) sim_rng ^= 0xB400u;
  return sim_rng;
}
static void sim_level(bool touch) { PIN_setOutputEnable(pins, PIN_ID(BOARD_CONTACT_DIO), touch); }

/* A touch is planned as a list of steps (level, then wait) and played without blocking: each
   wait of SIM_BUSY_US or more is a ClockP timeout, so the main loop runs between the
   transitions exactly as with a real bouncing switch (busy-waiting a whole burst would hold
   up the TRIGGERED TX and skew the latency). Only shorter waits (glitches, the fastest
   bounce) are busy-waited. ClockP timing is about +-30 us (RTC ticks), fine for bounce. */
#define SIM_MAX_STEPS 24u
#define SIM_BUSY_US   60u
static uint32_t sim_wait_us[SIM_MAX_STEPS];
static bool sim_level_at[SIM_MAX_STEPS];
static uint8_t sim_nsteps, sim_step;

static void sim_add(bool level, uint32_t wait_us) {
  if (sim_nsteps == SIM_MAX_STEPS) return;
  sim_level_at[sim_nsteps] = level;
  sim_wait_us[sim_nsteps++] = wait_us;
}
/* n bounce pulses of about width_us (+-50 %). On make: touch pulses separated by releases of
   half that; on break (after the release): short re-closures separated by full releases. */
static void sim_add_burst(uint8_t n, uint16_t width_us, bool make) {
  for (uint8_t i = 0; i < n; ++i) {
    const uint32_t w = width_us / 2u + sim_rand() % (width_us + 1u);
    sim_add(true, make ? w : w / 2u + 1u);
    sim_add(false, make ? w / 2u + 1u : w);
  }
}
static void sim_plan_touch(const sim_scn_t *s) {
  sim_nsteps = sim_step = 0;
  const uint8_t mk = s->rnd_bounce ? (uint8_t)(sim_rand() % (s->make_n + 1u)) : s->make_n;
  const uint8_t bk = s->rnd_bounce ? (uint8_t)(sim_rand() % (s->break_n + 1u)) : s->break_n;
  sim_add_burst(mk, s->pulse_us, true);  /* bounce on make, or the glitch itself */
  if (s->hold_ms) {
    sim_add(true, 1000u * (s->hold_ms + (s->hold_rnd_ms ? sim_rand() % (s->hold_rnd_ms + 1u) : 0u)));
    sim_add(false, 0u);
    sim_add_burst(bk, s->pulse_us, false);
  }
}
static void sim_after_us(uint32_t us) {
  uint32_t ticks = us / ClockP_getSystemTickPeriod();
  if (ticks == 0) ticks = 1;
  ClockP_stop(sim_clk);
  ClockP_setTimeout(sim_clk, ticks);
  ClockP_start(sim_clk);
}
static void sim_after(uint32_t ms) { sim_after_us(ms * 1000u); }
static void sim_touch_done(void) {
  const sim_scn_t *s = &sim_table[sim_scn];
  if (--sim_left) {
    sim_after(s->gap_ms + (s->gap_rnd_ms ? sim_rand() % s->gap_rnd_ms : 0u));
    return;
  }
  log_push(LOG_K_SIM_DONE, s->name, s->count, 0);
  sim_scn = (uint8_t)((sim_scn + 1u) % SIM_N);
  sim_left = sim_table[sim_scn].count;
  sim_after(SIM_PAUSE_MS);
}
/* Plays steps until a wait needs a timeout; at the end of the list the touch is done (every
   plan ends released). */
static void sim_run(void) {
  while (sim_step < sim_nsteps) {
    sim_level(sim_level_at[sim_step]);
    const uint32_t w = sim_wait_us[sim_step++];
    if (sim_step == sim_nsteps) break;
    if (w < SIM_BUSY_US) {
      if (w) CPUdelay(BOARD_DELAY_US(w));  /* CPUdelay(0) would count down from 2^32 (minutes) */
      continue;
    }
    sim_after_us(w);
    return;
  }
  sim_nsteps = sim_step = 0;
  sim_touch_done();
}
static void sim_fxn(uintptr_t arg) {
  (void)arg;
  if (sim_step < sim_nsteps) {  /* the current touch goes on */
    sim_run();
    return;
  }
  const sim_scn_t *s = &sim_table[sim_scn];
  log_push(LOG_K_SIM, s->name, ++sim_seq, 0);
  sim_plan_touch(s);
  sim_run();
}
static void sim_start(void) {
  const PIN_Id id = PIN_ID(BOARD_CONTACT_DIO);
  PIN_setOutputEnable(pins, id, false);
  PIN_setConfig(pins, PIN_BM_GPIO_OUTPUT_VAL | PIN_BM_OUTPUT_BUF | PIN_BM_DRVSTR,
                id | PIN_GPIO_HIGH | PIN_PUSHPULL | PIN_DRVSTR_MAX);
  ClockP_Params p;
  ClockP_Params_init(&p);
  p.startFlag = false;
  p.period = 0;
  sim_clk = ClockP_construct(&sim_clk_struct, sim_fxn, 1, &p);
  sim_rng ^= (uint16_t)(probe_id | 1u);
  sim_left = sim_table[0].count;
  EVLOG(log_str("contact simulator: "); log_dec((uint32_t)SIM_N);
        log_str(" scenarios in a loop, first touch in 15 s"));
  sim_after(SIM_START_MS);
}
/* SIM directive (probe_platform_t.sim): stop (contact released) until resume, select or a
   reset; select n plays scenario n next, resume goes on with the current one, both after the
   usual pause. The player runs from the ClockP callback, so it is stopped and replanned with
   interrupts masked. VERIFY on the rig: ClockP_stop/start with interrupts masked. */
static uint8_t plat_sim(void *ctx, uint8_t arg) {
  (void)ctx;
  if ((unsigned)arg < LINK_SIM_RESUME && (unsigned)arg >= SIM_N) return LINK_DR_RANGE;
  const uintptr_t key = HwiP_disable();
  ClockP_stop(sim_clk);
  sim_level(false);
  sim_nsteps = sim_step = 0;
  if (arg != LINK_SIM_STOP) {
    if ((unsigned)arg < SIM_N) { sim_scn = arg; sim_left = sim_table[arg].count; }
    sim_after(SIM_PAUSE_MS);
  }
  HwiP_restore(key);
  LOG_EVENT(LOG_K_RF, arg == LINK_SIM_STOP ? "sim stop" : arg == LINK_SIM_RESUME ? "sim resume, scenario" : "sim select, scenario",
            sim_scn, 0);
  return LINK_DR_APPLIED;
}
#endif

/* ---- Sleep ------------------------------------------------------------------------------- */
/* With the radio powered down the power policy enters standby, where the watchdog does not
   count, so sleeps of any length (60 s in sniff) need no feed. During the debug window after
   start the sleep is spent in WFI, where the watchdog counts: it is split into chunks of at
   most BOARD_BOOT_AWAKE_CHUNK_US that end at the window's end, with a feed before each. A
   sleep that stays in idle because a driver keeps a standby constraint is counted: if it
   lasts longer than the watchdog time-out, the watchdog resets the chip, which also ends the
   idle current drain. */
/* Bring-up log: sleeps longer than this are logged with their wake-up reason. With the
   contact input disarmed (sniff) the "sleep" line is printed at once (the wake time is
   absolute, so the line delays nothing); otherwise it is recorded like the wake-up, which
   is always recorded (event ring), so no line sits between a wake-up and its TX or RX. The
   10 Hz heartbeat sleeps get no line. */
#define LOG_SLEEP_MIN_US 2000000
/* A sleep must have this much time left for the recorded event lines to be printed. */
#define LOG_ROOM_US      30000
static probe_ev_kind_t do_sleep(const probe_action_t *a) {
  rf_sleep();
#if BOARD_UART_LOG
  const int32_t planned = (int32_t)(a->wake_at_us - now_us());
  const bool logged = planned > LOG_SLEEP_MIN_US;
  if (logged) {
    if (contact_armed) LOG_EVENT(LOG_K_SLEEP, NULL, (uint32_t)planned / 1000u, 0);
    else EVLOG(log_str("sleep "); log_dec((uint32_t)planned / 1000u); log_str(" ms"));
  }
#define SLEEP_RETURN(ev, why) do { if (logged) LOG_EVENT(LOG_K_WAKE, (why), 0, 0); return (ev); } while (0)
#else
#define SLEEP_RETURN(ev, why) return (ev)
#endif
  for (;;) {
    if (contact_armed && edge_pending) SLEEP_RETURN(PROBE_EV_CONTACT, "contact");
    boot_awake_poll();
    int32_t left = (int32_t)(a->wake_at_us - now_us());
    if (left <= 0) SLEEP_RETURN(PROBE_EV_WAKE, "timer");
    if (boot_awake) {
      wdt_kick();
      const int32_t to_end = (int32_t)(boot_awake_end_us - now_us());
      if (left > to_end) left = to_end > 0 ? to_end : 1;
      if (left > (int32_t)BOARD_BOOT_AWAKE_CHUNK_US) left = (int32_t)BOARD_BOOT_AWAKE_CHUNK_US;
    }
    timer_start((uint32_t)left);
    IDLE_WHILE(!clk_fired && !(contact_armed && edge_pending));
    ClockP_stop(clk);
  }
#undef SLEEP_RETURN
}

/* ---- Platform services for the core ------------------------------------------------------ */
static uint8_t running_slot;

static bool in_range(uint32_t addr, uint32_t len, uint32_t base, uint32_t size) {
  return addr >= base && len <= size && addr - base <= size - len;
}

/* Only the inactive slot may be erased. An erase (about 10 ms with interrupts masked) is the
   longest single operation in a step, and an OTA_DATA step may erase a sector and program:
   the watchdog is fed around it. */
static int plat_flash_erase(void *ctx, uint32_t addr) {
  (void)ctx;
  const uint32_t other = pimg_slot_base(pimg_other_slot(running_slot));
  if ((addr & (PIMG_SECTOR_SIZE - 1u)) || !in_range(addr, PIMG_SECTOR_SIZE, other, PIMG_SLOT_SIZE)) return -1;
  wdt_kick();
  const uint32_t st = flash_ops_erase(addr);
  wdt_kick();
  return st == FAPI_STATUS_SUCCESS ? 0 : -2;
}

/* The inactive slot, and the state words of the running image's own header (confirmed). */
static int plat_flash_program(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len) {
  (void)ctx;
  if (len == 0) return 0;
  const uint32_t own = pimg_slot_base(running_slot);
  const uint32_t other = pimg_slot_base(pimg_other_slot(running_slot));
  if (!in_range(addr, len, other, PIMG_SLOT_SIZE) &&
      !in_range(addr, len, own + PIMG_OFF_SEQ, PIMG_OFF_REJECTED + 4u - PIMG_OFF_SEQ)) return -1;
  return flash_ops_program(addr, data, len) == 0 ? 0 : -2;
}

/* Battery voltage for the core (HELLO / HEARTBEAT battery_mv, LINK_F_LOWBAT): the lowest
   VDDS under TX load since the previous call (tx_vdds_min, see rf_cb), or the idle BATMON
   reading if there was no TX since then. A CR2477 that is cold or nearly empty can read
   well above LINK_LOWBAT_MV at idle while it sags below it during every transmission. The
   core calls this at boot / WAKE (before the first TX) and then once a minute. BATMON
   reports VDDS in volts, 3.8 fixed point. */
static uint16_t plat_battery_mv(void *ctx) {
  (void)ctx;
  const uintptr_t key = HwiP_disable();
  uint32_t v = tx_vdds_min;
  tx_vdds_min = VDDS_NONE;
  HwiP_restore(key);
  if (v == VDDS_NONE) v = AONBatMonBatteryVoltageGet();
  return (uint16_t)((v * 1000u) >> 8);
}

/* Software reset (OTA, trial timeout, the station's RESET). Bench finding (2026-12-07): after
   a debugger session (a DSLite connect resets the chip and leaves the JTAG power domain on,
   which AONWUCJtagPowerOff() cannot clear) a system reset stops in the boot ROM, waiting for
   the debugger, until a pin reset or a power cycle; without a session it reboots at once.
   In the field there is no debugger. On the bench every DSLite session must end with a pin
   reset; the log line below says when the domain is on so a missing banner is explained. */
static void plat_reboot(void *ctx) {
  (void)ctx;
#if BOARD_UART_LOG
  log_flush(false);  /* the reset follows: nothing recorded may be lost, no timing is left to keep */
#endif
  LOG_MSG(jtag_pd_on() ? "reboot with the JTAG power domain on (debugger session since the last pin reset: "
                         "the ROM may wait for the debugger; pin reset to recover)" : "reboot", 0);
  SysCtrlSystemReset();
  for (;;) {}
}

/* 32 low bits of the factory IEEE 802.15.4 MAC address (FCFG1), BLE address as a fallback
   for an unprogrammed field. */
static uint32_t read_probe_id(void) {
  uint32_t id = HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_0);
  if (id == 0xFFFFFFFFu || id == 0u) id = HWREG(FCFG1_BASE + FCFG1_O_MAC_BLE_0);
  return id;
}

/* ---- Main loop ---------------------------------------------------------------------------- */
static probe_core_t core;
static probe_config_t core_cfg;

static void make_event(probe_event_t *ev, probe_ev_kind_t kind, bool frame) {
  ev->kind = kind;
  const uintptr_t key = HwiP_disable();
  ev->edge_seen = edge_pending;
  ev->edge_first_us = edge_first_us;
  ev->edge_us = edge_last_us;
  ev->edge_at_arm = edge_pending && edge_at_arm;
  edge_pending = edge_at_arm = false;
  HwiP_restore(key);
  ev->now_us = now_us();
  ev->contact_closed = contact_closed();
  ev->tx_start_us = last_tx_start_us;
  ev->rx = frame ? rx_frame : NULL;
  ev->rx_len = frame ? (uint8_t)(rx_frame[0] + 1u) : 0u;
  ev->rssi = frame ? rx_rssi : (int8_t)LINK_RSSI_NONE;
}

static void execute(const probe_action_t *a, probe_event_t *ev) {
  contact_arm(a->contact_irq);
  PIN_setOutputValue(pins, PIN_ID(BOARD_LED_DIO), a->led_on ? 1u : 0u);
  bool frame = false;
  probe_ev_kind_t kind;
  switch (a->kind) {
    case PROBE_ACT_TX:
    case PROBE_ACT_RX: kind = do_radio(a, &frame); break;
    case PROBE_ACT_SLEEP:
    default: kind = do_sleep(a); break;
  }
  make_event(ev, kind, frame);
}

/* ---- ClockP guard ---------------------------------------------------------------------------
   On the probe the ClockP timer (RTC channel 0) has stopped waking the chip: a RAM dump of a
   hung probe showed the main loop sleeping on a ClockP timeout, the RTC compare programmed for
   the next ClockP tick, and that tick never serviced, with the chip in standby (no watchdog)
   until a reset. The cause is not known. RTC channel 2 runs independently in continuous mode
   (the hardware adds the increment after each match, so it never needs re-arming) and wakes
   the MCU every CLOCKP_GUARD_PERIOD through MCU wake-up WU2 and the AON_PROG0 interrupt. If
   ClockP's scheduled tick is overdue then (ClockP_getTicksUntilInterrupt() == 0), the guard
   posts the RTC interrupt: ClockP services the overdue timeouts and programs a new compare.
   A late tick costs at most one guard period. A tick that is merely due at that moment is
   serviced once; ClockP ignores the second interrupt as spurious. */
#define CLOCKP_GUARD_PERIOD 0x8000u  /* RTC compare units (1/65536 s): 0.5 s */
static HwiP_Struct guard_hwi;
static volatile uint32_t clockp_rescues;  /* overdue ticks the guard has kicked (debugger) */

static void clockp_guard_isr(uintptr_t arg) {
  (void)arg;
  AONRTCEventClear(AON_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);  /* the clear reaches AON before returning */
  if (ClockP_getTicksUntilInterrupt() == 0u) {
    clockp_rescues++;
    HwiP_post(INT_AON_RTC_COMB);
  }
}

static void clockp_guard_start(void) {
  HwiP_Params hp;
  HwiP_Params_init(&hp);
  hp.priority = (uint32_t)~0;  /* lowest, like the ClockP RTC interrupt */
  HwiP_construct(&guard_hwi, INT_AON_PROG0, clockp_guard_isr, &hp);
  AONRTCChannelDisable(AON_RTC_CH2);
  AONRTCEventClear(AON_RTC_CH2);
  AONRTCModeCh2Set(AON_RTC_MODE_CH2_CONTINUOUS);
  AONRTCIncValueCh2Set(CLOCKP_GUARD_PERIOD);
  AONRTCCompareValueSet(AON_RTC_CH2, AONRTCCurrentCompareValueGet() + CLOCKP_GUARD_PERIOD);
  AONEventMcuSet(AON_EVENT_MCU_EVENT0, AON_EVENT_RTC_CH2);
  AONEventMcuWakeUpSet(AON_EVENT_MCU_WU2, AON_EVENT_RTC_CH2);
  AONRTCChannelEnable(AON_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
}

static void platform_init(void) {
  pins = PIN_open(&pin_state, pin_list);
  if (!pins) SysCtrlSystemReset();
  PIN_registerIntCb(pins, contact_cb);

  if (!AONRTCActive()) AONRTCEnable();
#if BOARD_EDGE_RTC_CAPTURE
  /* RTC channel 1 captures the RTC on any IO edge event. Keep channel 1 out of the RTC
     combined event used by ClockP, so captures never raise the RTC interrupt. */
  HWREG(AON_RTC_BASE + AON_RTC_O_CTL) &= ~AON_RTC_CTL_COMB_EV_MASK_CH1;
  AONEventRtcSet(AON_EVENT_IO);
  AONRTCModeCh1Set(AON_RTC_MODE_CH1_CAPTURE);
  AONRTCChannelEnable(AON_RTC_CH1);
#endif
  AONBatMonEnable();

  ClockP_Params cp;
  ClockP_Params_init(&cp);
  cp.startFlag = false;
  cp.period = 0;
  clk = ClockP_construct(&clk_struct, clk_fxn, 1, &cp);
  clockp_guard_start();

  RF_Params rp;
  RF_Params_init(&rp);
  rp.nInactivityTimeout = 0xFFFFFFFFu;  /* power down only on RF_yield() */
  rf = RF_open(&rf_obj, &RF_prop, (RF_RadioSetup *)&RF_cmdPropRadioDivSetup, &rp);
  if (!rf) SysCtrlSystemReset();
}

/* ---- Bring-up event log ---------------------------------------------------------------------
   Boot banner and one line per change of the core's mode or link state (board.h,
   BOARD_BRINGUP). Read only through the core's accessors, the image header and the
   platform: the core's struct fields are private to probe_core.c. */
#if BOARD_UART_LOG
static const char *reset_name(uint32_t r) {
  /* SysCtrlResetSourceGet() (RSTSRC_*). A watchdog reset is a warm reset that
     SetupTrimDevice turns into a pin reset (board/wdt_ops.h), so it reports 1. */
  static const char *const names[] = {"power-on", "pin or watchdog", "VDDS loss", "VDD loss", "VDDR loss",
                                      "clock loss", "system reset", "warm reset", "wake-up from shutdown"};
  return r < sizeof names / sizeof names[0] ? names[r] : "?";
}
static void log_boot(uint32_t reset_reason) {
  const uint8_t *hdr = (const uint8_t *)(uintptr_t)pimg_slot_base(running_slot);
  EVLOG(log_str("mh20 probe boot: fw "); log_hex(pimg_rd32(hdr + PIMG_OFF_FW_VERSION), 8);
        log_str(running_slot == PIMG_SLOT_B ? ", slot B" : ", slot A");
        log_str(probe_trial(&core) ? " (trial)" : "");
        log_str(", reset: "); log_str(reset_name(reset_reason));
        log_str(", id "); log_hex(probe_id, 8));
  EVLOG(log_str("vdds "); log_dec(plat_battery_mv(NULL)); log_str(" mV, chip id ");
        log_hex(HWREG(FCFG1_BASE + FCFG1_O_ICEPICK_DEVICE_ID), 8);
        log_str(", radio open, contact "); log_str(BOARD_CONTACT_NC ? "NC" : "NO");
        log_str(jtag_pd_on() ? ", JTAG power domain on" : ", JTAG power domain off"));
}
/* Records a change of the core's mode or link state; called after every core step, so a
   mode that lasts only a few steps (RELEASING, OTA, a short touch) is still logged. */
static uint8_t noted_mode = 0xFFu;
static bool noted_linked;
static void log_note_mode(void) {
  const probe_mode_t m = probe_mode(&core);
  const bool linked = probe_linked(&core);
  if ((uint8_t)m == noted_mode && linked == noted_linked) return;
  noted_mode = (uint8_t)m;
  noted_linked = linked;
  log_push(LOG_K_MODE, NULL, (uint32_t)m, linked);
}
/* Timing of the first TRIGGERED of a closure: contact edge -> core step, step -> TX start,
   whether the radio had to start (cold), the age_us sent and the true edge -> TX start time.
   The station places the edge by the age sent, so "sent - true" is its error and "true" plus
   the air time is the real latency. The TX start comes from the TX end (callback) minus the
   air time. Frame bytes: [1] type, [9..10] age_us, [11] burst index. */
#define LOG_C16(x) ((x) > 0xFFFFu ? 0xFFFFu : (x))
static void log_trig(const probe_action_t *a, bool edge, uint32_t edge_us, uint32_t step_us) {
  if (a->kind != PROBE_ACT_TX || !edge || a->tx_len < 12u || a->tx[1] != LINK_T_TRIGGERED || a->tx[11] != 0u ||
      !rf_tx_done) return;
  const uint32_t e2s = step_us - edge_us, s2t = last_tx_start_us - step_us, truth = last_tx_start_us - edge_us;
  const uint32_t sent = (uint32_t)a->tx[9] | (uint32_t)a->tx[10] << 8;
  log_push2(LOG_K_TRIG, NULL, LOG_C16(e2s) << 16 | LOG_C16(s2t), sent << 16 | LOG_C16(truth), rf_last_cold ? 1u : 0u);
}
#define LOG_BOOT(r) log_boot(r)
#define LOG_NOTE_MODE() log_note_mode()
#else
#define LOG_BOOT(r) ((void)0)
#define LOG_NOTE_MODE() ((void)0)
#endif

/* Everything up to the BOOT event. */
static void app_init(probe_event_t *ev) {
  /* The watchdog first, so a hang in the driver initialisation below resets the chip too
     (the bootloader may already have started it for a trial boot; this reloads it). */
  wdt_start();
  /* SetupTrimDevice() already ran in the bootloader (see bootloader/boot.c): every reset
     goes through ROM -> bootloader -> application, so it is not repeated here. */
  Power_init();
  if (PIN_init(board_pin_init_table()) != PIN_SUCCESS) SysCtrlSystemReset();
  NoRTOS_start();
  platform_init();

  running_slot = (uint32_t)(uintptr_t)__slot_base == PIMG_SLOT_B_BASE ? PIMG_SLOT_B : PIMG_SLOT_A;
  probe_id = read_probe_id();
  const probe_platform_t plat = {
    .ctx = NULL,
    /* Flash is mapped at address 0: the core indexes this pointer with flash addresses.
       The build uses -fno-delete-null-pointer-checks for this reason. */
    .flash = (const uint8_t *)(uintptr_t)0u,
    .flash_erase = plat_flash_erase,
    .flash_program = plat_flash_program,
    .battery_mv = plat_battery_mv,
    .reboot = plat_reboot,
    .tx_sched_us = {TX_SCHED_HOT_US, TX_SCHED_COLD_US},  /* rf_run(): absolute TX start */
#if BOARD_CONTACT_SIM
    .sim = plat_sim,
#endif
  };
  const probe_identity_t id = {
    .probe_id = probe_id,
    .running_slot = running_slot,
    .reset_reason = (uint8_t)SysCtrlResetSourceGet(),
  };
  probe_default_config(&core_cfg);
  probe_init(&core, &core_cfg, &plat, &id);
  LOG_BOOT(id.reset_reason);
  boot_awake_start();
#if BOARD_CONTACT_SIM
  sim_start();
#endif

  /* The core treats the BOOT event's contact level as valid (it starts ACTIVE), so the
     input is armed before the first sample; a contact that is already closed is reported
     as an edge at the arm time (contact_arm). */
  contact_arm(true);
  make_event(ev, PROBE_EV_BOOT, false);
}

/* One loop step: the watchdog is fed, the core maps the event to an action, the action runs
   and produces the next event. */
static void app_step(probe_event_t *ev) {
  wdt_kick();
  boot_awake_poll();
  const probe_action_t *a = probe_step(&core, ev);
  LOG_STEP(ev, a, &core);
  LOG_NOTE_MODE();
#if BOARD_UART_LOG
  /* Recorded event lines are printed only at the start of a sleep the core has already
     scheduled, with room to spare: the wake time is absolute, so the sleep absorbs them.
     Anywhere else a line would delay a TX, a reply window or a sniff RX, or age the event
     the core takes as "now" (TRIGGERED age, TX lead estimate). A contact edge stops the
     printing (log_flush), so a touch is not held up by more than one line. */
  if (a->kind == PROBE_ACT_SLEEP && (int32_t)(a->wake_at_us - now_us()) > LOG_ROOM_US) log_flush(true);
  const uint32_t step_us = ev->now_us, edge_us = ev->edge_first_us;
  const bool edge = ev->edge_seen;
#endif
  execute(a, ev);
#if BOARD_UART_LOG
  log_trig(a, edge, edge_us, step_us);
#endif
}

int main(void) {
  probe_event_t ev;
  app_init(&ev);
  for (;;) app_step(&ev);
}
