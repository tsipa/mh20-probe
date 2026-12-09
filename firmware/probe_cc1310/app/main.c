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
// unconfirmed image then uses up one bootloader trial. Whenever standby is not allowed (the
// debug window, an AWAKE, power modes 0 and 1) the sleeps are chunked to at most 1 s and fed
// as well, since WFI and TI's idle mode count for the watchdog (see "Sleep" below).
// Diagnostics that cost no timing: a journal in SRAM that survives resets (boot count, raw
// reset registers, the cause of a planned reset) with a post-mortem ring of the last sleeps,
// standbys and guard events, printed at the next boot; statistics printed every 60 s inside a
// sleep (the bring-up log); a guard on RTC channel 2 that rescues a ClockP tick that never
// came. See "Journal and post-mortem ring" and "ClockP guard" below.
// Optionally (BOARD_DCDC_RUNTIME, default off) the DC/DC converter is switched on at run time
// behind a default-deny boot gate and switched back at the first trigger: "DC/DC on the fly"; with
// BOARD_DCDC_REMOTE only when the station asks (protocol 6 DCDC directive), and off when it says so.
// The wait loops check their flags with interrupts masked and call the power policy, which
// executes WFI (or enters standby) with the mask still set, so a flag set just before the
// sleep cannot be missed: the pending interrupt ends the WFI immediately.
//
// Time is a free-running 32-bit microsecond count derived from the AON RTC (resolution
// 30.5 us), wrapping every 71.6 minutes; all comparisons use signed differences (the end of
// the debug window, which may lie further ahead, is a 64-bit uptime: now_us64()). The RTC runs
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
#include DeviceFamily_constructPath(inc/hw_aon_event.h)
#include DeviceFamily_constructPath(inc/hw_aon_rtc.h)
#include DeviceFamily_constructPath(inc/hw_aon_sysctl.h)
#include DeviceFamily_constructPath(inc/hw_aon_wuc.h)
#include DeviceFamily_constructPath(inc/hw_fcfg1.h)
#include DeviceFamily_constructPath(inc/hw_nvic.h)
#include DeviceFamily_constructPath(inc/hw_prcm.h)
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

/* Trial confirmation (board.h, BOARD_TRIAL_CONFIRM_S): the expiry in s after boot (120 s, T + 120 s,
   or E for a never-confirm trial) and the core settings (app_init()). Every time the core measures
   from the boot stays within the 2^31 us reach of a clock difference (2140 s with margin). */
#define APP_TRIAL_EXPIRE_S (BOARD_TRIAL_NEVER ? (uint32_t)BOARD_TRIAL_NEVER_S \
                                              : (uint32_t)BOARD_TRIAL_DEFER_S + LINK_TRIAL_CONFIRM_US / 1000000u)
typedef char trial_defer_check[BOARD_TRIAL_DEFER_S <= 2020 ? 1 : -1];  /* also: a misspelt NEVER does not compile */
typedef char trial_reach_check[(BOARD_TRIAL_NEVER ? (uint64_t)BOARD_TRIAL_NEVER_S * 1000000u
                                                  : (uint64_t)BOARD_TRIAL_DEFER_S * 1000000u + LINK_TRIAL_CONFIRM_US)
                               <= 2140000000u ? 1 : -1];
/* The boot HELLO phase and the sniff sleep that follows it stay within that reach as well. */
typedef char boot_hello_reach_check[(uint64_t)BOARD_BOOT_HELLO_S * 1000000u + LINK_SNIFF_PERIOD_US < 0x80000000u ? 1 : -1];
/* A sleep chunk while standby is not allowed is at most half the watchdog reset time (4 s). */
typedef char chunk_check[(uint64_t)BOARD_BOOT_AWAKE_CHUNK_US * 2u <=
                         (uint64_t)2u * BOARD_WDT_RELOAD / BOARD_WDT_HZ * 1000000u ? 1 : -1];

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
/* The same instant as a 64-bit microsecond uptime (the seconds counter SEC does not wrap for
   136 years): its low 32 bits are now_us(). For deadlines beyond the 2^31 us reach of a signed
   32-bit difference (the debug window). */
static uint64_t now_us64(void) {
  const uint64_t v = AONRTCCurrent64BitValueGet();
  return (uint64_t)(uint32_t)(v >> 32) * 1000000u + (((uint64_t)(uint32_t)v * 1000000u) >> 32);
}
/* Seconds since the start (the power driver restarts the RTC at every boot; no wrap). */
static uint32_t uptime_s(void) { return (uint32_t)(AONRTCCurrent64BitValueGet() >> 32); }

/* ---- Statistics ------------------------------------------------------------------------------
   Counters for the stats lines of the bring-up log (every 60 s, see minute_poll()). The counts
   here are totals since the start (a RAM read-out finds them); the stats lines print what they
   grew by since the previous lines (ST_COUNTS, stats_snapshot()). stby_max and fs_max_us are
   per interval (cleared at each snapshot). Each counter has one writer context, named below;
   the snapshot copies them with interrupts masked. The guard interrupt's counters are with the
   guard (clockp_*). */
typedef struct {
  uint32_t stby_n;          /* standbys (power notify: main context, interrupts masked) */
  uint32_t stby_max;        /* longest standby this minute, RTC units (1/65536 s) */
  uint64_t stby_units;      /* time in standby, RTC units */
  uint32_t idle_n, wfi_n;   /* power policy calls that ended in TI's idle mode / in WFI (pw_end) */
  uint32_t wake_t, wake_c;  /* sleeps ended by their timer / by a contact edge (do_sleep) */
  uint32_t sw_rtc, sw_guard, sw_edge, sw_other;  /* standby wake-ups: RTC channel 0 (ClockP), 2 (guard),
                                                    1 (contact edge capture), none of them */
  uint32_t rf_post, rf_fs, rf_guard, rf_retry, tx_late;  /* the radio error lines of the event log */
  uint32_t fs_max_us;       /* longest radio start (power-up, setup, CMD_FS) this minute */
  /* Receiver (do_radio, main context): RX windows (reply windows and RX-only windows), frames
     delivered to the core, entries rejected for their length or software CRC, valid frames not
     for this probe (another probe's, a station's for another id); the radio core's own packet
     counts (rfc_propRxOutput_t): every packet whose sync word it found, and those it dropped for
     their length or a full buffer; the RX-only windows (sniff) and the frames they delivered. */
  uint32_t rx_win, rx_frm, rx_bad, rx_fgn, rx_sync, rx_stop, snf_win, snf_frm;
  /* Appended (never in ST_COUNTS: no stats line changes): packets the radio core counted as not
     OK (nRxNok), part of the core's rejected-entry count (probe_event_t.rx_bad). */
  uint32_t rx_nok;
} stats_t;
static stats_t st;
/* The counts of stats_t the stats lines print per interval (X-macro: one X(field) each). */
#define ST_COUNTS(X) X(stby_n) X(idle_n) X(wfi_n) X(wake_t) X(wake_c) X(sw_rtc) X(sw_guard) X(sw_edge) \
                     X(sw_other) X(rf_post) X(rf_fs) X(rf_guard) X(rf_retry) X(tx_late)               \
                     X(rx_win) X(rx_frm) X(rx_bad) X(rx_fgn) X(rx_sync) X(rx_stop) X(snf_win) X(snf_frm)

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

/* Idle bookkeeping for the stats: a power policy call during which the standby notify ran was
   a standby; otherwise the NoRTOS policy executed WFI if DISALLOW_IDLE was held, else TI's
   idle mode (it has no other path). pw_begin() is taken before the call, pw_end() after the
   interrupts it woke for have run. */
#define PW_IDLE_HELD 0x80000000u
static uint32_t pw_begin(void) {
  return (st.stby_n & ~PW_IDLE_HELD) |
         ((Power_getConstraintMask() & (1u << PowerCC26XX_DISALLOW_IDLE)) ? PW_IDLE_HELD : 0u);
}
static void pw_end(uint32_t pw) {
  if ((pw & ~PW_IDLE_HELD) != (st.stby_n & ~PW_IDLE_HELD)) return;  /* standby */
  if (pw & PW_IDLE_HELD) st.wfi_n++;
  else st.idle_n++;
}

/* Waits with the power policy (WFI or standby) while cond is true. See the file comment. */
#define IDLE_WHILE(cond)                                                             \
  for (;;) {                                                                         \
    const uintptr_t key_ = HwiP_disable();                                           \
    if (!(cond)) { HwiP_restore(key_); break; }                                      \
    const uint32_t pw_ = pw_begin();                                                 \
    Power_idleFunc();                                                                \
    HwiP_restore(key_);                                                              \
    pw_end(pw_);                                                                     \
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
static void log_kd(const char *k, uint32_t v) { log_str(k); log_dec(v); }
#if BOARD_RX_DIAG
static void log_sd(int32_t v) {
  if (v < 0) log_str("-");
  log_dec(v < 0 ? 0u - (uint32_t)v : (uint32_t)v);
}
#endif
/* "seconds.milliseconds" */
static void log_sms(uint32_t s, uint32_t ms) {
  log_dec(s);
  UARTCharPut(UART0_BASE, (uint8_t)'.');
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms / 100u));
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms / 10u % 10u));
  UARTCharPut(UART0_BASE, (uint8_t)('0' + ms % 10u));
}
/* An RTC compare value (16.16 seconds, AONRTCCurrentCompareValueGet()) as seconds.milliseconds. */
static void log_t16(uint32_t v) { log_sms(v >> 16, ((v & 0xFFFFu) * 1000u) >> 16); }
/* "[seconds.milliseconds] " of an AON RTC value (uptime since the RTC was enabled). */
static void log_ts_at(uint64_t v) {
  log_str("[");
  log_sms((uint32_t)(v >> 32), (uint32_t)(((uint64_t)(uint32_t)v * 1000u) >> 32));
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
   and counted. The stats lines (LOG_K_STATS, aux = line) print a snapshot taken at the
   minute (log_stats_line()). */
enum { LOG_K_MODE, LOG_K_WAKE, LOG_K_SLEEP, LOG_K_WINDOW, LOG_K_RF, LOG_K_SIM, LOG_K_SIM_DONE, LOG_K_TRIG,
       LOG_K_STATS, LOG_K_DROP, LOG_K_RESCUE, LOG_K_TEXT, LOG_K_TRIAL, LOG_K_HELLO, LOG_K_SNIFF, LOG_K_RXDUMP,
       LOG_K_LINK, LOG_K_DCDC };
/* LOG_K_HELLO values: the boot HELLO phase started, or how it ended. */
enum { HELLO_LOG_START, HELLO_LOG_LINKED, HELLO_LOG_SLEEP, HELLO_LOG_OVER };
typedef struct {
  uint64_t rtc;
  const char *text;
  uint32_t value, value2;
  uint8_t kind, aux;
} log_rec_t;
#define LOG_RING 48u
static log_rec_t log_ring[LOG_RING];
#if BOARD_RX_DIAG
static void log_rx_dump(const log_rec_t *r);  /* LOG_K_RXDUMP, with the radio code */
static void log_link(const log_rec_t *r);     /* LOG_K_LINK, with the bring-up event log */
#endif
#if BOARD_DCDC_RUNTIME
static void log_dcdc_rec(const log_rec_t *r); /* LOG_K_DCDC, with the bring-up event log */
#endif
static volatile uint8_t log_head, log_count;
static volatile uint16_t log_dropped;
static volatile uint8_t stats_pending;  /* stats lines of the last snapshot still in the ring */
static void log_stats_line(uint8_t line);

/* May be called from interrupt context (the contact simulator's ClockP callback, the ClockP
   guard) as well as the main loop: the ring indices change with interrupts masked. */
static void log_push_at(uint64_t rtc, uint8_t kind, const char *text, uint32_t value, uint32_t value2, uint8_t aux) {
  const uintptr_t key = HwiP_disable();
  if (log_count == LOG_RING) {
    if (log_ring[log_head].kind == LOG_K_STATS && stats_pending) stats_pending--;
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
static void log_push2(uint8_t kind, const char *text, uint32_t value, uint32_t value2, uint8_t aux) {
  log_push_at(AONRTCCurrent64BitValueGet(), kind, text, value, value2, aux);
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
    case LOG_K_WINDOW:  /* power mode 2 (standby allowed) or 1 (idle allowed); never in mode 0 */
#if BOARD_POWER_MODE == 1
      log_str("debug window closed: idle allowed, standby stays off (mode 1)");
      log_str(r->value ? ", JTAG power domain on" : ", JTAG power domain off");  /* reported, not changed */
#else
      log_str("debug window closed: standby allowed");
      log_str(!r->value ? ", JTAG power domain off"
              : BOARD_JTAG_PD_OFF ? ", JTAG power domain was on (debugger session since power-on): off"
                                  : ", JTAG power domain on (left on: BOARD_JTAG_PD_OFF=0)");
#endif
      break;
    case LOG_K_TRIAL: log_kd("trial: confirmed at ", (uint32_t)(r->rtc >> 32)); log_str(" s"); break;
    case LOG_K_HELLO:
      switch (r->value) {
        case HELLO_LOG_START:
          log_kd("boot hello: no station reply yet, a HELLO about every 1 s until ", (uint32_t)BOARD_BOOT_HELLO_S);
          log_str(" s");
          break;
        case HELLO_LOG_LINKED: log_str("boot hello: linked"); break;
        case HELLO_LOG_SLEEP: log_str("boot hello: ended by the station's SLEEP"); break;
        default: log_kd("boot hello: over at ", (uint32_t)(r->rtc >> 32)); log_str(" s, check-in"); break;
      }
      break;
    case LOG_K_SIM: log_str("sim touch #"); log_dec(r->value); log_str(" "); log_str(r->text); break;
    case LOG_K_SIM_DONE: log_str("sim "); log_str(r->text); log_str(" done: "); log_dec(r->value); log_str(" touches"); break;
    case LOG_K_TRIG:  /* see log_trig() */
      log_str("trig edge>step "); log_dec(r->value >> 16); log_str(" step>tx "); log_dec(r->value & 0xFFFFu);
      log_str(r->aux & 1u ? " cold" : " hot"); log_str(" age sent "); log_dec(r->value2 >> 16);
      log_str(" true "); log_dec(r->value2 & 0xFFFFu); log_str(" us");
      break;
    case LOG_K_STATS: log_stats_line(r->aux); break;
#if BOARD_RX_DIAG
    case LOG_K_SNIFF:  /* see do_radio(): value = frame | bad << 8 | sync << 16, value2 = rssi min | max << 8 | n << 16,
                          aux = readings dropped (0 dBm or more) */
      log_str(r->value & 1u ? "sniff: frame" : "sniff: nothing");
      log_kd(", sync ", r->value >> 16); log_kd(" bad ", (r->value >> 8) & 0xFFu);
      if (r->value2 >> 16) {
        log_str(", rssi "); log_sd((int8_t)(uint8_t)r->value2); log_str(".."); log_sd((int8_t)(uint8_t)(r->value2 >> 8));
        log_kd(" dBm (", r->value2 >> 16);
        if (r->aux) { log_kd(", ", r->aux); log_str(" dropped"); }
        log_str(")");
      } else {
        log_str(", rssi none");
        if (r->aux) { log_kd(" (", r->aux); log_str(" dropped)"); }
      }
      break;
    case LOG_K_LINK: log_link(r); break;
    case LOG_K_RXDUMP: log_rx_dump(r); break;
#endif
#if BOARD_DCDC_RUNTIME
    case LOG_K_DCDC: log_dcdc_rec(r); break;
#endif
    case LOG_K_DROP:
      log_kd("clockp drop (test): CH0 event of this sleep dropped, tick in ", r->value); log_str(" ms");
      break;
    case LOG_K_RESCUE: log_kd("clockp rescue: overdue ", r->value); log_str(" ms"); break;
    case LOG_K_TEXT: log_str(r->text); break;
    default: log_str(r->text); log_kv(" ", r->value, 8); break;
  }
}

/* Prints the recorded events in order. With stop_on_edge it stops before the next line as
   soon as a contact edge is pending (the rest stays recorded), so a touch waits for at most
   the line being printed (at most about 5.6 ms) before its TRIGGERED burst. With until (the
   end of the sleep) it stops when less than LOG_LINE_US is left, so a line never makes the
   wake-up late. */
#define LOG_LINE_US 12000
static void log_flush(bool stop_on_edge, const uint32_t *until) {
  for (;;) {
    if (stop_on_edge && contact_armed && edge_pending) return;
    if (until && (int32_t)(*until - now_us()) < (int32_t)LOG_LINE_US) return;
    uintptr_t key = HwiP_disable();
    const uint16_t dropped = log_dropped;
    log_dropped = 0;
    log_rec_t r = {0u, NULL, 0u, 0u, 0u, 0u};
    const bool have = log_count != 0;
    if (have && !dropped) {          /* take the oldest record off the ring */
      r = log_ring[log_head];
      log_head = (uint8_t)((log_head + 1u) % LOG_RING);
      log_count--;
      if (r.kind == LOG_K_STATS && stats_pending) stats_pending--;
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
static volatile uint16_t st_vdds_min = VDDS_NONE;  /* the same since the last stats snapshot */
#if BOARD_DCDC_RUNTIME
static volatile uint16_t dcdc_vdds_min = VDDS_NONE;  /* the same since the last DC/DC poll (dcdc_vdds_take()) */
#endif
static uint32_t last_tx_start_us;
static uint32_t probe_id;

static uint8_t tx_buf[LINK_FRAME_MAX] __attribute__((aligned(4)));
/* One general data entry: length byte + up to LINK_MAX_LEN bytes + appended RSSI byte. */
#define RX_ENTRY_DATA (1u + LINK_MAX_LEN + 1u)
static uint8_t rx_entry[sizeof(rfc_dataEntryGeneral_t) + RX_ENTRY_DATA] __attribute__((aligned(4)));
static dataQueue_t rx_queue;
static uint8_t rx_frame[LINK_FRAME_MAX];
static int8_t rx_rssi;
/* Packet counts of the radio core for the current RX command (CMD_PROP_RX pOutput): cleared
   before each RX command, added to the stats after it (rx_out_take()), so it does not matter
   whether the radio core starts them from zero or adds to them. */
static rfc_propRxOutput_t rx_out __attribute__((aligned(4)));
static void rx_out_take(void) {
  st.rx_sync += (uint32_t)rx_out.nRxOk + rx_out.nRxNok + rx_out.nRxIgnored + rx_out.nRxStopped + rx_out.nRxBufFull;
  st.rx_stop += (uint32_t)rx_out.nRxStopped + rx_out.nRxBufFull;
  st.rx_nok += rx_out.nRxNok;
  __builtin_memset(&rx_out, 0, sizeof rx_out);
}
/* Receiver counts of the last RX action for the core's event (probe_event_t rx_bad, rx_sync,
   rx_bad_rssi; make_event()): every build, plain arithmetic on counts the radio code keeps
   anyway, no clock read. rx_bad_rssi_max: the highest appended RSSI of the entries rejected for
   their software CRC (legal length) in the current action (do_radio() resets it). */
static int8_t rx_bad_rssi_max = (int8_t)LINK_RSSI_NONE;
static uint8_t ev_rx_bad, ev_rx_sync;
static int8_t ev_rx_bad_rssi = (int8_t)LINK_RSSI_NONE;
static uint8_t sat8(uint32_t v) { return v > 0xFFu ? (uint8_t)0xFFu : (uint8_t)v; }
#if BOARD_RX_DIAG
/* RSSI sampled while an RX-only window (sniff) runs (rssi_poll()): the station repeats its WAKE
   with short gaps, so a window with high readings but no frame means a signal that arrives and
   is not decoded, low readings throughout mean nothing arrives, and a high minimum means a busy
   channel. Per window (logged with its outcome) and per stats interval. RSSI_NONE: no sample. */
#define RSSI_NONE INT8_MIN
/* The first readings of each RX command come while the receiver starts and the AGC settles
   (version 13-15 logged a bogus 0 dBm maximum there): RSSI_SETTLE_POLLS valid readings (500 us) are
   skipped, and a reading of 0 dBm or more (impossible for a real signal here) is dropped and
   counted (win_rssi_drop, shown in the "sniff:" line). */
#define RSSI_SETTLE_POLLS 2u
static bool rssi_sampling;
static int8_t win_rssi_min, win_rssi_max;
static uint16_t win_rssi_n;
static uint8_t win_rssi_drop;
static int8_t st_rssi_min = RSSI_NONE, st_rssi_max = RSSI_NONE;
/* Raw copies of a few received entries per stats interval for the log (LOG_K_RXDUMP): the bytes
   of rejected ones, set against the frame the station sent, show where the errors are (scattered
   bits, the end of the frame, a pattern). RX_DUMP_BAD rejected and RX_DUMP_OK valid entries per
   interval; a slot is printed within a sleep of its capture, long before it is used again. */
#define RX_DUMP_BYTES 16u   /* the length byte and the next 14 bytes, then the RSSI byte */
#define RX_DUMP_SLOTS 4u
#define RX_DUMP_BAD   3u
#define RX_DUMP_OK    1u
static uint8_t rx_dump_buf[RX_DUMP_SLOTS][RX_DUMP_BYTES];
static uint8_t rx_dump_next, rx_dump_bad_left = RX_DUMP_BAD, rx_dump_ok_left = RX_DUMP_OK;
static void rx_dump(const uint8_t *d, bool ok, bool crc_known, uint16_t crc_calc) {
  uint8_t *left = ok ? &rx_dump_ok_left : &rx_dump_bad_left;
  if (!*left) return;
  (*left)--;
  const uint8_t len = d[0];
  uint8_t *b = rx_dump_buf[rx_dump_next];
  const unsigned n = len + 1u < RX_DUMP_BYTES - 1u ? len + 1u : RX_DUMP_BYTES - 1u;
  for (unsigned i = 0; i < n; ++i) b[i] = d[i];
  b[RX_DUMP_BYTES - 1u] = len <= LINK_MAX_LEN ? d[len + 1u] : 0u;  /* the appended RSSI, inside the entry */
  const uint16_t crc_rx = crc_known ? (uint16_t)((d[len - 1u] << 8) | d[len]) : 0u;
  log_push2(LOG_K_RXDUMP, NULL, rx_dump_next | (ok ? 0x80u : 0u) | (uint32_t)n << 8 | (crc_known ? 1u << 16 : 0u),
            (uint32_t)crc_calc << 16 | crc_rx, 0u);
  rx_dump_next = (uint8_t)((rx_dump_next + 1u) % RX_DUMP_SLOTS);
}
/* "rx bad: crc <computed>/<received> rssi <dBm>: <bytes from the length byte on> fix=<byte>.<bit>"
   ("rx ok:" for a valid frame, without fix; no crc for an entry with an illegal length). fix: the
   single flipped bit the CRC syndrome names (LinkProtocol.h, link_crc_fix: a hint, not proof),
   "none" or "ok"; found at print time, from the dump when the whole frame is in it, else from the
   syndrome kept at capture; for an illegal length only the flipped length byte is tried. */
static void log_rx_dump(const log_rec_t *r) {
  const uint8_t *b = rx_dump_buf[(r->value & 0x7Fu) % RX_DUMP_SLOTS];
  const bool crc_known = ((r->value >> 16) & 1u) != 0;
  log_str(r->value & 0x80u ? "rx ok:" : "rx bad:");
  if (crc_known) { log_kv(" crc ", r->value2 >> 16, 4); log_kv("/", r->value2 & 0xFFFFu, 4); }
  log_str(" rssi "); log_sd((int8_t)b[RX_DUMP_BYTES - 1u]); log_str(":");
  const unsigned n = (r->value >> 8) & 0xFFu;
  for (unsigned i = 0; i < n && i < RX_DUMP_BYTES - 1u; ++i) log_kv(" ", b[i], 2);
  if (r->value & 0x80u) return;
  const int fx = crc_known && b[0] + 1u > n ? link_crc_locate(b[0], (uint16_t)((r->value2 >> 16) ^ (r->value2 & 0xFFFFu)))
                                             : link_crc_fix(b, n < RX_DUMP_BYTES - 1u ? n : RX_DUMP_BYTES - 1u);
  if (fx == LINK_FIX_OK) log_str(" fix=ok");
  else if (fx == LINK_FIX_NONE) log_str(" fix=none");
  else { log_kd(" fix=", (uint32_t)fx >> 3); log_kd(".", (uint32_t)fx & 7u); }
}
#endif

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
    if (v < st_vdds_min) st_vdds_min = (uint16_t)v;
#if BOARD_DCDC_RUNTIME
    if (v < dcdc_vdds_min) dcdc_vdds_min = (uint16_t)v;
#endif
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
  const bool len_ok = len >= LINK_HEADER_LEN + LINK_CRC_LEN && len <= LINK_MAX_LEN;
  const uint16_t crc = len_ok ? link_crc16(d, len - 1u) : 0u;
  if (!len_ok || crc != (uint16_t)((d[len - 1u] << 8) | d[len])) {
    st.rx_bad++;
    if (len_ok && (int8_t)d[len + 1u] > rx_bad_rssi_max) rx_bad_rssi_max = (int8_t)d[len + 1u];
#if BOARD_RX_DIAG
    rx_dump(d, false, len_ok, crc);
#endif
    return false;
  }
  const uint32_t id = link_get32(d + 2);
  if (link_from_probe(d[1]) || (id != probe_id && id != LINK_BROADCAST_ID)) { st.rx_fgn++; return false; }
#if BOARD_RX_DIAG
  rx_dump(d, true, true, crc);
#endif
  for (unsigned i = 0; i <= len; ++i) rx_frame[i] = d[i];
  rx_rssi = (int8_t)d[len + 1u];
  return true;
}

#if BOARD_RX_DIAG
/* The wait of an RX-only window with RSSI sampling: instead of sleeping in WFI it reads the
   RSSI about every 250 us (CMD_GET_RSSI, an immediate command the driver refuses while the
   radio is not receiving: those readings are skipped) until the command ends, the guard time
   runs out or (if abortable) a contact edge comes. Only for the sniff RX (not abortable, about
   once a minute, 12 ms): the CPU stays awake for the window instead of sleeping in WFI. */
static void rssi_poll(bool abortable) {
  unsigned settle = RSSI_SETTLE_POLLS;  /* per RX command: a re-opened window restarts the receiver */
  while (!rf_done && !contact_abort_pending(abortable) && !clk_fired) {
    const int8_t r = RF_getRssi(rf);
    if (r != (int8_t)RF_GET_RSSI_ERROR_VAL) {
      if (settle) {
        settle--;
      } else if (r >= 0) {
        if (win_rssi_drop != 0xFFu) win_rssi_drop++;
      } else {
        if (!win_rssi_n || r < win_rssi_min) win_rssi_min = r;
        if (!win_rssi_n || r > win_rssi_max) win_rssi_max = r;
        win_rssi_n++;
      }
    }
    CPUdelay(BOARD_DELAY_US(250u));
  }
}
#endif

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
  if (ch < 0) { st.rf_post++; LOG_RF("rf post", (uint32_t)ch); return 2; }
  Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
  timer_start(guard_us);
#if BOARD_RX_DIAG
  if (rssi_sampling && op == (RF_Op *)&RF_cmdPropRx) rssi_poll(abortable);
  else
#endif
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
    const uint32_t t_fs = now_us();
    const int fs = rf_exec((RF_Op *)&RF_cmdFs, RF_STARTUP_US + RF_GUARD_US, false);
    const uint32_t d_fs = now_us() - t_fs;  /* radio start: after standby XOSC_HF starts from cold */
    if (d_fs > st.fs_max_us) st.fs_max_us = d_fs;
    if (fs != 0 || RF_cmdFs.status != DONE_OK) {
      st.rf_fs++;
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
  const int ran = rf_exec(op, expected_us + RF_STARTUP_US + RF_GUARD_US, abortable);
  rx_out_take();  /* the radio core's packet counts of an RX in op (zeros without one) */
  switch (ran) {
    case 0: return true;
    case 1: *aborted = true; return false;
    default:  /* guard time-out or post error: a fault, start the radio again next time */
      rf_need_fs = true;
      st.rf_guard++;
      LOG_RF("rf guard", expected_us);
      return false;
  }
}

/* Executes a TX (with optional reply window) or an RX action. */
static probe_ev_kind_t radio_action(const probe_action_t *a, bool *got_frame) {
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
    RF_cmdPropRx.pOutput = (uint8_t *)&rx_out;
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
    st.rf_retry++;
    LOG_RF("rf retry", tx ? RF_cmdPropTx.status : RF_cmdPropRx.status);
    rf_need_fs = true;
    if (rx) rx_entry_reset();
    RF_cmdPropTx.status = RF_cmdPropRx.status = IDLE;
    ok = rf_run(op, expected, abortable, &aborted, start_at);
  }
  if (rf_tx_done) {
    last_tx_start_us = rf_tx_end_us - link_airtime_us(len);
    /* A scheduled start that came late: the frame's age_us is short by that much. */
    if (start_at && (int32_t)(last_tx_start_us - *start_at) > (int32_t)TX_LATE_LOG_US) {
      st.tx_late++;
      LOG_RF("tx late", last_tx_start_us - *start_at);
    }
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

/* radio_action() with the receiver statistics: the windows and their frames (reply windows and
   RX-only windows, the latter = sniff), and in the bring-up log the RSSI of each RX-only window
   and one line per such window with its outcome (LOG_K_SNIFF: about one a minute in sniff). */
static probe_ev_kind_t do_radio(const probe_action_t *a, bool *got_frame) {
  const bool rx_only = a->kind != PROBE_ACT_TX;
  const bool rx = rx_only || a->rx_window_us > 0;
  const uint32_t sync0 = st.rx_sync, bad0 = st.rx_bad, nok0 = st.rx_nok;
  __builtin_memset(&rx_out, 0, sizeof rx_out);
  rx_bad_rssi_max = (int8_t)LINK_RSSI_NONE;
#if BOARD_RX_DIAG
  rssi_sampling = rx_only;
  win_rssi_n = 0;
  win_rssi_drop = 0;
#endif
  const probe_ev_kind_t k = radio_action(a, got_frame);
#if BOARD_RX_DIAG
  rssi_sampling = false;
#endif
  /* For the core's RX quality counts (make_event() copies them into RX_FRAME / RX_TIMEOUT). */
  ev_rx_bad = sat8((st.rx_bad - bad0) + (st.rx_nok - nok0));
  ev_rx_sync = sat8(st.rx_sync - sync0);
  ev_rx_bad_rssi = rx_bad_rssi_max;
  if (!rx || k == PROBE_EV_CONTACT) return k;
  const bool frm = k == PROBE_EV_RX_FRAME;
  st.rx_win++;
  if (frm) st.rx_frm++;
  if (rx_only) {
    st.snf_win++;
    if (frm) st.snf_frm++;
#if BOARD_RX_DIAG
    if (win_rssi_n) {
      if (st_rssi_min == RSSI_NONE || win_rssi_min < st_rssi_min) st_rssi_min = win_rssi_min;
      if (st_rssi_max == RSSI_NONE || win_rssi_max > st_rssi_max) st_rssi_max = win_rssi_max;
    }
    const uint32_t ds = st.rx_sync - sync0, db = st.rx_bad - bad0;
    log_push2(LOG_K_SNIFF, NULL, (frm ? 1u : 0u) | (db > 0xFFu ? 0xFFu : db) << 8 | (ds > 0xFFFFu ? 0xFFFFu : ds) << 16,
              (uint32_t)(uint8_t)win_rssi_min | (uint32_t)(uint8_t)win_rssi_max << 8 | (uint32_t)win_rssi_n << 16,
              win_rssi_drop);
#endif
  }
  return k;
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
   whether it was on.
   Power mode (BOARD_POWER_MODE) after the hold: 2 releases both constraints and switches the
   JTAG domain off as above; 1 releases only DISALLOW_IDLE (TI's idle mode, never standby) and
   leaves the JTAG domain as it is (standby never comes); 0 releases nothing, so the window
   never closes. With window 0, modes 0 and 1 take their constraints at the start. The window
   end is a 64-bit uptime (now_us64()), so a window of any length up to BOARD_BOOT_AWAKE_MS's
   49.7 days works. In mode 2 the decisions and RTC reads are those of version 11. */
static bool jtag_pd_on(void) { return (AONWUCPowerStatusGet() & AONWUC_JTAG_POWER_ON) != 0; }
static bool boot_awake;            /* the window or an AWAKE holds both constraints */
static bool stby_held, idle_held;  /* DISALLOW_STANDBY / DISALLOW_IDLE held by this code (window, AWAKE, mode) */
static bool boot_window;           /* the debug window after start is open */
static uint64_t boot_window_end_us;  /* 64-bit uptime (now_us64()) */
static uint64_t hold_end_us;       /* the later end of the window and an AWAKE */
#if BOARD_DCDC_REMOTE && BOARD_POWER_MODE >= 1
static uint64_t hold_off_us;       /* when the hold last ended (a power transition; 0 = not yet), 64-bit uptime */
#endif
static probe_core_t core;          /* the main loop's core (defined again with it below) */

static void boot_awake_start(void) {
#if BOARD_BOOT_AWAKE_MS
  Power_setConstraint(PowerCC26XX_DISALLOW_STANDBY);
  Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
  stby_held = idle_held = boot_awake = boot_window = true;
  boot_window_end_us = hold_end_us = now_us64() + (uint64_t)BOARD_BOOT_AWAKE_MS * 1000u;
#if BOARD_POWER_MODE == 0
  EVLOG(log_str("debug window: no standby, window held (mode 0), a debugger can connect without RST"));
#else
  EVLOG(log_str("debug window: no standby for "); log_dec((uint32_t)BOARD_BOOT_AWAKE_MS / 1000u);
        log_str(" s, a debugger can connect without RST");
        log_str(BOARD_POWER_MODE == 1 ? "; then idle only, never standby (mode 1)" : ""));
#endif
#elif BOARD_POWER_MODE <= 1
  Power_setConstraint(PowerCC26XX_DISALLOW_STANDBY);
  stby_held = true;
#if BOARD_POWER_MODE == 0
  Power_setConstraint(PowerCC26XX_DISALLOW_IDLE);
  idle_held = true;
  EVLOG(log_str("debug window: no standby, window held (mode 0), a debugger can connect without RST"));
#else
  EVLOG(log_str("debug window: none; idle only, never standby (mode 1)"));
#endif
#endif
}

/* Holds the constraints while the debug window is open or an AWAKE runs; hold_end_us is the
   later of the two ends (do_sleep() ends its chunks there). An AWAKE whose end has passed
   counts as over before the core's next step notices it. A constraint the power mode already
   holds is not taken twice; in mode 2 stby_held, idle_held and boot_awake are always equal. */
static void boot_awake_poll(void) {
  const uint64_t now64 = now_us64();
  const uint32_t now = (uint32_t)now64;
  if (boot_window && now64 >= boot_window_end_us) boot_window = false;
  uint32_t e = 0;
  const bool ca = probe_awake(&core, &e) && (int32_t)(e - now) > 0;
  const bool want = boot_window || ca;
  if (want && !boot_awake) {
    if (!stby_held) { Power_setConstraint(PowerCC26XX_DISALLOW_STANDBY); stby_held = true; }
    if (!idle_held) { Power_setConstraint(PowerCC26XX_DISALLOW_IDLE); idle_held = true; }
    boot_awake = true;
    LOG_EVENT(LOG_K_RF, "stay-awake: no standby, a debugger can connect; ms left", (e - now) / 1000u, 0);
  }
  if (!want && boot_awake) {
#if BOARD_POWER_MODE == 2
    const bool jtag_was_on = jtag_pd_on();
#if BOARD_JTAG_PD_OFF
    AONWUCJtagPowerOff();  /* only where standby becomes allowed */
#endif
    Power_releaseConstraint(PowerCC26XX_DISALLOW_IDLE);
    Power_releaseConstraint(PowerCC26XX_DISALLOW_STANDBY);
    stby_held = idle_held = false;
#elif BOARD_POWER_MODE == 1
    const bool jtag_was_on = jtag_pd_on();
    Power_releaseConstraint(PowerCC26XX_DISALLOW_IDLE);
    idle_held = false;
#endif
    boot_awake = false;
#if BOARD_POWER_MODE >= 1
#if BOARD_DCDC_REMOTE
    hold_off_us = now64;  /* no DC/DC switch-on within DCDC_SWITCH_GAP_US of it (dcdc_remote_wait()) */
#endif
    LOG_EVENT(LOG_K_WINDOW, NULL, jtag_was_on ? 1u : 0u, 0);
    (void)jtag_was_on;  /* builds without the log */
#endif
  }
  if (want) {
    const uint64_t awake64 = now64 + (uint32_t)(e - now);
    hold_end_us = boot_window && (!ca || boot_window_end_us > awake64) ? boot_window_end_us : awake64;
  }
}

/* ---- Journal and post-mortem ring ------------------------------------------------------------
   A record in SRAM that every reset keeps unless SRAM itself is lost (power-on, brown-out). The
   linker places it in .noinit at 0x20003000 (linker/app_common.ld), outside .data and .bss, so
   the startup code neither copies nor zeroes it; the bootloader (no static RAM, its stack at
   the top of SRAM) never touches it (check/size_report.py checks both ELF files). A header
   (magic, its complement, layout, size, CRC-32) tells whether it survived: at the start it is
   valid, or invalid after a power-on (cold) or after any other reset (lost: SRAM not kept). It
   counts the boots, keeps this boot's raw reset registers, and the cause of a planned reset
   written just before the reset (an OTA, the station's RESET, a trial expiry, an init failure,
   the bench tests), so the next boot tells a planned reset from a watchdog, a fault or a
   debugger.
   The post-mortem ring holds the last PM_RING records: sleeps, standbys (one record from entry
   to exit, so a hang in standby leaves it open), guard events and planned resets, each with the
   RTC, the ClockP compare (RTC channel 0) and the RTC event flags. Each record has its own check
   word (a CRC over the ring at every standby would cost about 1.5 ms), so a record cut by a
   reset is skipped, not misread. The bring-up log prints the ring at the next boot; without
   the log, a RAM dump of 0x20003000-0x200037FF reads it. The main loop, the power notify and
   the guard interrupt write records, each with interrupts masked (about 30 cycles). */
#ifndef APP_NOINIT
#define APP_NOINIT __attribute__((section(".noinit"), aligned(4)))
#endif
#define JNL_MAGIC  0x4C4E524Au  /* "JRNL" */
#define JNL_LAYOUT 1u
#define PM_RING    32u
/* Planned reset causes (jnl_hdr_t.cause). The reset source each produces: SRC_PIN for the
   watchdog test (a watchdog reset reads as a pin reset), SRC_SYSRESET for the others. TRIAL: a
   trial image still unconfirmed at its expiry (120 s, or T + 120 s); TRIAL_END: the planned end
   of a never-confirm trial; TRIAL_CUT: either, a closure cut after BOARD_TRIAL_HOLD_S; DCDC_STUCK:
   the DC/DC controller could not switch the converter off (detail: the PWRCTL readback). New causes
   are appended (the bench tools decode the numbers); the struct, and so JNL_LAYOUT, is unchanged. */
enum { JNL_CAUSE_NONE, JNL_CAUSE_OTA, JNL_CAUSE_STATION_RESET, JNL_CAUSE_TRIAL, JNL_CAUSE_INIT_FAIL,
       JNL_CAUSE_WDT_TEST, JNL_CAUSE_TEST, JNL_CAUSE_REBOOT, JNL_CAUSE_TRIAL_END, JNL_CAUSE_TRIAL_CUT,
       JNL_CAUSE_DCDC_STUCK, JNL_CAUSE_COUNT };
#define SRC_POWER_ON 0u  /* SysCtrlResetSourceGet() values used here */
#define SRC_PIN      1u
#define SRC_SYSRESET 6u
enum { JNL_COLD, JNL_LOST, JNL_VALID, JNL_VALID_POR };  /* journal state found at the start */
enum { PM_K_BOOT = 1, PM_K_SLEEP, PM_K_STBY, PM_K_RESCUE, PM_K_DUE, PM_K_RESET, PM_K_DROP, PM_K_DCDC };
#define PM_EVF_CLOSED 0x80u
#define PM_ABORTED    0xFFFFFFFFu  /* STBY out: the next standby entry found the record still open */

typedef struct {
  uint32_t seq;      /* 1, 2, ... since the journal was made; 0 = empty; slot = seq % PM_RING */
  uint32_t rtc;      /* AONRTCCurrentCompareValueGet() at the open (16.16 s) */
  uint32_t ch0cmp;   /* AON_RTC CH0CMP (the ClockP compare) at the open */
  uint32_t a, b, c;  /* by kind, see log_pm() */
  uint8_t kind;      /* PM_K_* */
  uint8_t evf;       /* RTC event flags CH0/CH1/CH2 at the open (bits 0-2), at the close (4-6), closed (7) */
  uint8_t pwr;       /* PWRCTL[2:0] (bits 0-2), JTAG_PD_ON (3), boot_awake (4), contact_armed (5), the power
                        mode holds DISALLOW_STANDBY (6) / DISALLOW_IDLE (7) outside the window and AWAKE */
  uint8_t vdds;      /* BATMON VDDS >> 2 (1/64 V) at the open */
  uint32_t chk;      /* pm_chk() */
} pm_rec_t;
typedef struct {
  uint32_t magic, magic_inv;   /* JNL_MAGIC, ~JNL_MAGIC */
  uint16_t layout, size;       /* JNL_LAYOUT, sizeof(jnl_t) */
  uint32_t boot;               /* boots counted by this journal; 1 = the boot that made it */
  uint32_t fw_version;         /* image that wrote it last */
  uint32_t up_s;               /* uptime (s) at the last write: each stats minute, a planned reset */
  uint8_t cause;               /* JNL_CAUSE_* of the planned reset that ends this boot; NONE while running */
  uint8_t prev_cause;          /* cause found at the start of this boot */
  uint8_t test_state;          /* bench test (BOARD_TEST_RESETS, BOARD_TEST_CLOCKP_DROP): 0 off, 1 armed
                                  (next test 1), 2 next test 2 (test resets), 3 done */
  uint8_t test_count;          /* BOARD_TEST_RESETS: test resets since the arming power-on (at most 2) */
  uint32_t detail;             /* cause detail: probe_reboot_cause(), init failure number, test number */
  uint32_t prev_up_s;          /* up_s of the previous boot */
  uint32_t resetctl, ctl1, warmreset, pwrctl_boot;  /* AON_SYSCTL RESETCTL, AON_WUC CTL1, PRCM WARMRESET and
                                                       AON_SYSCTL PWRCTL, raw, read at the start */
  uint32_t rtc_boot;           /* AON RTC (16.16 s) before the power driver restarts it: the previous
                                  boot's uptime if the RTC kept running */
  uint32_t evflags_boot;       /* AON RTC event flags at the start */
  uint32_t dcdc[2];            /* DC/DC attempt record and failure record (see "DC/DC on the fly"), 0 = none */
  uint32_t crc;                /* pimg_crc32(0, header bytes before crc), the same as zlib.crc32 */
} jnl_hdr_t;
/* The DC/DC words of layout 1 (reserved and 0 in the images before version 17, so every older journal
   reads "no attempt, no failure record"; giving meaning to reserved zeros needs no new layout, a field
   that moves or a non-zero value that changes meaning does). jnl_boot() keeps them across every boot
   with a valid journal, and images without the controller pass them on untouched.
   dcdc[0], the attempt: bits 0-1 state (DCDC_ATT_*), 2 a dry run, 3 station-commanded (BOARD_DCDC_REMOTE,
   version 18; a reserved zero before), 4-7 the close reason (DCDC_OFF_*, 0 while open), 8-15 boot & 0xFF
   at the open, 16-31 uptime s at the open (saturating).
   dcdc[1], the failure record: bits 0-3 reason (DCDC_REF_*), 4-7 the reset source of a refusal (0 for
   a failure while on), 8-15 boot & 0xFF when written, 16-31 the image fingerprint (dcdc_fp()) then. */
#define DCDC_ATT_M      3u
#define DCDC_ATT_DRY    4u
#define DCDC_ATT_REMOTE 8u
enum { DCDC_ATT_NONE, DCDC_ATT_OPEN, DCDC_ATT_CLOSED, DCDC_ATT_BROKEN };
enum { DCDC_OFF_LEASE = 1, DCDC_OFF_LINK, DCDC_OFF_SNIFF, DCDC_OFF_VDDS, DCDC_OFF_RF, DCDC_OFF_OTA, DCDC_OFF_FLASH,
       DCDC_OFF_REBOOT, DCDC_OFF_TRIAL, DCDC_OFF_READBACK, DCDC_OFF_UNEXPECTED, DCDC_OFF_LOST, DCDC_OFF_STUCK,
       DCDC_OFF_STATION };
enum { DCDC_REF_SRC = 1, DCDC_REF_LOST, DCDC_REF_OPEN, DCDC_REF_PWRCTL, DCDC_REF_VDDS, DCDC_REF_RF, DCDC_REF_READBACK,
       DCDC_REF_UNEXPECTED, DCDC_REF_STUCK };
/* One numbering: the station reads these numbers in the DC/DC block (LinkProtocol.h LINK_DCO_*, LINK_DCR_*). */
#define DCDC_SAME(a, b) ((int)(a) == (int)(b))
typedef char dcdc_off_numbers_check[DCDC_SAME(DCDC_OFF_LEASE, LINK_DCO_LEASE) && DCDC_SAME(DCDC_OFF_LINK, LINK_DCO_LINK) &&
                                    DCDC_SAME(DCDC_OFF_SNIFF, LINK_DCO_SNIFF) && DCDC_SAME(DCDC_OFF_VDDS, LINK_DCO_VDDS) &&
                                    DCDC_SAME(DCDC_OFF_RF, LINK_DCO_RF) && DCDC_SAME(DCDC_OFF_OTA, LINK_DCO_OTA) &&
                                    DCDC_SAME(DCDC_OFF_FLASH, LINK_DCO_FLASH) && DCDC_SAME(DCDC_OFF_REBOOT, LINK_DCO_REBOOT) &&
                                    DCDC_SAME(DCDC_OFF_TRIAL, LINK_DCO_TRIAL) &&
                                    DCDC_SAME(DCDC_OFF_READBACK, LINK_DCO_READBACK) &&
                                    DCDC_SAME(DCDC_OFF_UNEXPECTED, LINK_DCO_UNEXPECTED) &&
                                    DCDC_SAME(DCDC_OFF_LOST, LINK_DCO_LOST) && DCDC_SAME(DCDC_OFF_STUCK, LINK_DCO_STUCK) &&
                                    DCDC_SAME(DCDC_OFF_STATION, LINK_DCO_STATION) ? 1 : -1];
typedef char dcdc_ref_numbers_check[DCDC_SAME(DCDC_REF_SRC, LINK_DCR_SRC) && DCDC_SAME(DCDC_REF_LOST, LINK_DCR_LOST) &&
                                    DCDC_SAME(DCDC_REF_OPEN, LINK_DCR_OPEN) && DCDC_SAME(DCDC_REF_PWRCTL, LINK_DCR_PWRCTL) &&
                                    DCDC_SAME(DCDC_REF_VDDS, LINK_DCR_VDDS) && DCDC_SAME(DCDC_REF_RF, LINK_DCR_RF) &&
                                    DCDC_SAME(DCDC_REF_READBACK, LINK_DCR_READBACK) &&
                                    DCDC_SAME(DCDC_REF_UNEXPECTED, LINK_DCR_UNEXPECTED) &&
                                    DCDC_SAME(DCDC_REF_STUCK, LINK_DCR_STUCK) ? 1 : -1];
/* PM_K_DCDC ring records: a = event | reason << 8 | reset source << 16, b = PWRCTL (after the switch;
   the value found for DCE_UNEXPECTED), c = uptime s | DCE_DRY. REFUSED_REC: refused by the failure
   record (reason: the record's). */
enum { DCE_ON = 1, DCE_OFF, DCE_REFUSED, DCE_REFUSED_REC, DCE_UNEXPECTED };
#define DCE_DRY 0x80000000u
typedef struct {
  jnl_hdr_t h;
  pm_rec_t ring[PM_RING];
} jnl_t;
/* The layout is shared with the bench tools (tests/verify_mkimage.py, RAM dumps): a change
   needs a new JNL_LAYOUT. */
typedef char jnl_layout_check[sizeof(pm_rec_t) == 32u && sizeof(jnl_hdr_t) == 72u && sizeof(jnl_t) == 1096u ? 1 : -1];

static jnl_t jnl APP_NOINIT;      /* no initializer: kept across every reset that keeps SRAM */
static uint8_t jnl_state;         /* JNL_*, found at the start */
static bool jnl_other;            /* invalid with the magic intact, but another layout or size */
static uint16_t jnl_other_layout; /* the layout found then */
static uint32_t pm_seq;           /* number of the next record */
static uint32_t pm_last_prev;     /* last record written before this boot (the post-mortem) */
static uint32_t pwrctl_at_start;  /* PWRCTL as the boot found it (dcdc_off_at_start()) */
static uint8_t running_slot;      /* PIMG_SLOT_A / PIMG_SLOT_B: the running image's slot (app_init()) */

static uint32_t jnl_crc(void) { return pimg_crc32(0, (const uint8_t *)&jnl.h, offsetof(jnl_hdr_t, crc)); }
static void jnl_seal(void) { jnl.h.crc = jnl_crc(); }
static bool jnl_valid(void) {
  return jnl.h.magic == JNL_MAGIC && jnl.h.magic_inv == ~JNL_MAGIC && jnl.h.layout == JNL_LAYOUT &&
         jnl.h.size == (uint16_t)sizeof jnl && jnl.h.crc == jnl_crc();
}

/* EVFLAGS CH0 (bit 0), CH1 (bit 8) and CH2 (bit 16) as bits 0-2. */
static uint8_t evf3(uint32_t f) {
  return (uint8_t)((f & AON_RTC_EVFLAGS_CH0 ? 1u : 0u) | (f & AON_RTC_EVFLAGS_CH1 ? 2u : 0u) |
                   (f & AON_RTC_EVFLAGS_CH2 ? 4u : 0u));
}
/* 0x40 / 0x80: the power mode (0, 1) holds DISALLOW_STANDBY / DISALLOW_IDLE while neither the
   window nor an AWAKE does (never in mode 2). */
static uint8_t pm_pwr(void) {
  return (uint8_t)((HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL) & 7u) | (jtag_pd_on() ? 8u : 0u) |
                   (boot_awake ? 0x10u : 0u) | (contact_armed ? 0x20u : 0u) |
                   (!boot_awake && stby_held ? 0x40u : 0u) | (!boot_awake && idle_held ? 0x80u : 0u));
}
static uint32_t pm_chk(const pm_rec_t *r) {
  return ~(r->seq ^ r->rtc ^ r->ch0cmp ^ r->a ^ r->b ^ r->c ^
           ((uint32_t)r->kind | (uint32_t)r->evf << 8 | (uint32_t)r->pwr << 16 | (uint32_t)r->vdds << 24) ^
           0x504D5231u);
}
/* The record seq is in the ring and intact. */
static bool pm_ok(uint32_t seq) {
  const pm_rec_t *r = &jnl.ring[seq % PM_RING];
  return seq && r->seq == seq && r->chk == pm_chk(r);
}
/* Writes a record, closed (an event) or open (pm_close() completes it); returns its number. */
static uint32_t pm_put(uint8_t kind, uint32_t a, uint32_t b, uint32_t c, uint32_t rtc, uint32_t cmp, uint32_t evf,
                       bool closed) {
  const uint8_t e = evf3(evf), pwr = pm_pwr(), vdds = (uint8_t)(AONBatMonBatteryVoltageGet() >> 2);
  const uintptr_t key = HwiP_disable();
  const uint32_t seq = pm_seq;
  pm_seq = seq + 1u ? seq + 1u : 1u;
  pm_rec_t *r = &jnl.ring[seq % PM_RING];
  r->seq = seq; r->rtc = rtc; r->ch0cmp = cmp; r->a = a; r->b = b; r->c = c;
  r->kind = kind; r->evf = closed ? (uint8_t)(e | e << 4 | PM_EVF_CLOSED) : e; r->pwr = pwr; r->vdds = vdds;
  r->chk = pm_chk(r);
  HwiP_restore(key);
  return seq;
}
static uint32_t pm_open(uint8_t kind, uint32_t a) {
  return pm_put(kind, a, 0u, 0u, AONRTCCurrentCompareValueGet(), HWREG(AON_RTC_BASE + AON_RTC_O_CH0CMP),
                HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS), false);
}
static void pm_event(uint8_t kind, uint32_t a, uint32_t b, uint32_t c) {
  (void)pm_put(kind, a, b, c, AONRTCCurrentCompareValueGet(), HWREG(AON_RTC_BASE + AON_RTC_O_CH0CMP),
               HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS), true);
}
/* Completes the open record seq with b, c and the event flags evf, unless the ring has moved
   past it. */
static void pm_close(uint32_t seq, uint32_t b, uint32_t c, uint32_t evf) {
  const uint8_t e = evf3(evf);
  const uintptr_t key = HwiP_disable();
  pm_rec_t *r = &jnl.ring[seq % PM_RING];
  if (seq && r->seq == seq) {
    r->b = b; r->c = c;
    r->evf = (uint8_t)((r->evf & 7u) | e << 4 | PM_EVF_CLOSED);
    r->chk = pm_chk(r);
  }
  HwiP_restore(key);
}

/* Records a planned reset just before it; the next boot reads the cause as prev_cause. */
static void jnl_planned_reset(uint8_t cause, uint32_t detail) {
  jnl.h.cause = cause;
  jnl.h.detail = detail;
  jnl.h.up_s = uptime_s();
  jnl_seal();
  pm_event(PM_K_RESET, cause, detail, jnl.h.up_s);
}
/* An initialisation step failed (1 PIN_init, 2 PIN_open, 3 RF_open): reset and start again. */
static void fail_reset(uint32_t n) {
  jnl_planned_reset(JNL_CAUSE_INIT_FAIL, n);
  SysCtrlSystemReset();
  for (;;) {}
}

/* Power notify, standby entry and exit: called by the power policy with interrupts masked (the
   exit after the RTC is in step again). It must never fail: a non-zero result would cancel the
   standby. About 2-5 us each; a contact edge keeps its hardware capture time and the first
   TRIGGERED is scheduled absolutely, so the latency path does not see it. */
static Power_NotifyObj pm_nobj;
static uint32_t stby_seq;   /* the open STBY record, 0 = none */
static uint32_t stby_in;    /* RTC (16.16 s) at the standby entry */
static int_fast16_t pm_notify(uint_fast16_t event, uintptr_t arg, uintptr_t client) {
  (void)arg; (void)client;
  const uint32_t now = AONRTCCurrentCompareValueGet();
  const uint32_t evf = HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS);
  if (event == PowerCC26XX_ENTERING_STANDBY) {
    if (stby_seq) pm_close(stby_seq, PM_ABORTED, 0u, evf);  /* the last entry had no exit */
    stby_seq = pm_put(PM_K_STBY, HWREG(AON_EVENT_BASE + AON_EVENT_O_MCUWUSEL), 0u, 0u, now,
                      HWREG(AON_RTC_BASE + AON_RTC_O_CH0CMP), evf, false);
    stby_in = now;
  } else if (event == PowerCC26XX_AWAKE_STANDBY) {
    pm_close(stby_seq, now, HWREG(AON_WUC_BASE + AON_WUC_O_RECHARGESTAT), evf);
    stby_seq = 0;
    const uint32_t d = now - stby_in;
    st.stby_n++;
    st.stby_units += d;
    if (d > st.stby_max) st.stby_max = d;
    if (evf & AON_RTC_EVFLAGS_CH0) st.sw_rtc++;
    if (evf & AON_RTC_EVFLAGS_CH2) st.sw_guard++;
    if (evf & AON_RTC_EVFLAGS_CH1) st.sw_edge++;
    if (!(evf & (AON_RTC_EVFLAGS_CH0 | AON_RTC_EVFLAGS_CH1 | AON_RTC_EVFLAGS_CH2))) st.sw_other++;
  }
  return Power_NOTIFYDONE;
}

/* The DC/DC converter is off at every start, whatever a previous image or the CCFG left on:
   DCDC_ACTIVE (bit 2) and DCDC_EN (bit 0) of PWRCTL cleared, EXT_REG_MODE (bit 1, read-only)
   written back unchanged. With the global LDO of this board's CCFG it changes nothing; it is
   the guard for any later DC/DC use. (The power policy's SysCtrl_DCDC_VoltageConditionalControl()
   leaves PWRCTL alone while the CCFG has the DC/DC off, SDK 4.20 sys_ctrl.c, and the CC13x0 power
   driver never writes PWRCTL.) The first statement of app_init().
   pwrctl_clear_dcdc() is the only store to PWRCTL in this file in builds without the real DC/DC
   controller (BOARD_DCDC_RUNTIME 0 and 1): it can only clear bits 0 and 2 (`make check` proves it on
   the compiled code of this file, check/pwrctl_check.py; the linked driverlib function
   SysCtrl_DCDC_VoltageConditionalControl() of the power policy sets bits only with the DC/DC on in
   the CCFG, which BOARD_DCDC=0 keeps off). v: PWRCTL as just read. */
#define PWRCTL_DCDC_BITS (AON_SYSCTL_PWRCTL_DCDC_ACTIVE | AON_SYSCTL_PWRCTL_DCDC_EN)
static void pwrctl_clear_dcdc(uint32_t v) {
  if (v & PWRCTL_DCDC_BITS) {
    HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL) = v & ~PWRCTL_DCDC_BITS;
    (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);  /* the write reaches AON */
  }
}
static void dcdc_off_at_start(void) {
  const uint32_t v = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  pwrctl_at_start = v;
  pwrctl_clear_dcdc(v);
}

/* ---- DC/DC on the fly (BOARD_DCDC_RUNTIME; README.md, "DC/DC on the fly") ----------------------------
   Every boot runs on the global LDO of the CCFG. With the controller, one attempt per boot switches the
   DC/DC converter on in active mode (PWRCTL DCDC_ACTIVE, bit 2; never DCDC_EN, bit 0) and back to the
   LDO at the first trigger; RUNTIME 1 does all of it without writing PWRCTL (dry run).
   Gate (dcdc_boot(), at the start, default deny): allowed after a power-on with a cold journal, or with a
   valid journal after a pin/watchdog or system reset without an open attempt, DC/DC bits found set or a
   failure record of the running image; anything else refuses for the whole boot and writes the
   failure record, which every later boot that keeps SRAM honours (only a power-on that loses SRAM, or
   another image running, clears it).
   Enable (dcdc_poll()): from BOARD_DCDC_AT_S, in the step that accepted a station reply, with the
   radio about to sleep for at least DCDC_ROOM_US, mode ACTIVE, no reboot pending, the image confirmed
   (or a never-confirm trial; a confirmation in this boot at least DCDC_CONFIRM_GAP_US ago) and VDDS
   (idle and under TX load) at least DCDC_VDDS_MIN_MV. The journal records the attempt as open before
   PWRCTL is written, so a reset while on is found at the next boot.
   Revert (dcdc_poll(), and before a flash write or a reboot): PWRCTL not as set, VDDS low, rf errors,
   OTA, a pending reboot, sniff (unless BOARD_DCDC_KEEP_IN_SNIFF), no station reply for 5 s, the lease.
   VDDS, rf, readback, unexpected and stuck are failures: they write the failure record too. Only a
   converter that the controller switched on in this boot and that does not switch off resets the chip
   (dcdc_stuck()); a DC/DC bit found set in any other state is cleared once and recorded, never a reset.
   Time: a 64-bit step clock (dcdc_clock(): the step's event time, extended), no RTC read per step.
   Station-commanded (BOARD_DCDC_REMOTE): the controller never arms itself. The gate, the failure record, the
   reverts and the stuck path are the same; the timer enable is not compiled. The station's DCDC directive
   (protocol 6, plat_dcdc() inside the core step) is accepted only while armed (refused for the boot after
   the gate or a failure) and with every run-time condition met (dcdc_remote_wait(): uptime from
   BOARD_DCDC_AT_S, the image confirmed at least DCDC_CONFIRM_GAP_US ago, VDDS, mode ACTIVE, no reboot or
   OTA, DCDC_SWITCH_GAP_US after the last switch and away from the end of a stay-awake hold); the switch
   follows in dcdc_poll() at the same quiet reply step (REQ). Its off is applied in every state; a benign close
   re-arms (another station request may follow after the gap), a failure close (lost included) refuses for the
   rest of the boot. The DC/DC block (plat_dcdc_block()) tells the station the state; a change of it is
   reported (probe_report()), except the transient WAIT/mode of a closure. */
#define DCDC_VDDS_MIN_MV      2400u      /* LINK_LOWBAT_MV */
#define DCDC_REPLY_MAX_US     2000000u   /* a station reply within 2 s */
#define DCDC_LINK_LOST_US     5000000u   /* no reply for 5 s while on: back to the LDO */
#define DCDC_RF_ERR_N         3u         /* rf errors that revert ... */
#define DCDC_RF_ERR_WINDOW_US 60000000u  /* ... within this time */
#define DCDC_ROOM_US          20000      /* the sleep after the reply window must be at least this long */
#define DCDC_CONFIRM_GAP_US   10000000u  /* a trial's confirmation (a flash write) at least this long before */
#define DCDC_UNEXP_MAX        4u         /* unexpected events recorded (record, ring, log) per boot */
typedef char dcdc_errn_check[DCDC_RF_ERR_N >= 1u && DCDC_RF_ERR_N <= 8u ? 1 : -1];
/* The log line before a system reset when the JTAG power domain is on (plat_reboot()). */
#define REBOOT_JTAG_TEXT "reboot with the JTAG power domain on (debugger session since the last pin reset: " \
                         "the ROM may wait for the debugger; pin reset to recover)"
#if BOARD_DCDC_RUNTIME
/* REQ (station-commanded only): an accepted station on, the switch due at the next quiet reply step. DONE is
   not used there (a close re-arms or refuses). */
enum { DCDC_ST_REFUSED = 1, DCDC_ST_ARMED, DCDC_ST_ON, DCDC_ST_DONE, DCDC_ST_REQ };
/* Blocking reasons of the "waiting" line (persistent ones only), DL_* sub-kinds of LOG_K_DCDC. */
enum { DW_NONE, DW_REBOOT, DW_TRIAL, DW_REPLY, DW_MODE, DW_VDDS };
enum { DL_WAIT, DL_ON, DL_OFF, DL_UNEXP, DL_DIR, DL_LAPSE, DL_CANCEL };
static uint8_t dcdc_st;            /* DCDC_ST_*: 0 before the gate */
static uint8_t dcdc_ref;           /* the primary refusal reason (DCDC_REF_*) of this boot, 0 = none */
static bool dcdc_by_rec;           /* refused by the failure record */
static bool dcdc_rec_cleared;      /* the failure record was cleared at the start: another image wrote it */
static uint32_t dcdc_src;          /* the reset source the gate used (injected in the test variant) */
static uint32_t dcdc_att0, dcdc_rec0;  /* the journal's dcdc[0] / dcdc[1] as found at the start */
static uint64_t dcdc_t64;          /* step clock: 64-bit microsecond uptime of the step (now_us64() base) */
static uint32_t dcdc_t32;          /* its low 32 bits (the step's event time) */
static uint64_t dcdc_on64, dcdc_reply64, dcdc_wake64;  /* on, the last station reply, the last sniff exit */
static uint64_t dcdc_on_total_us;  /* time on in this boot, closed intervals */
static uint32_t dcdc_rf_seen;      /* rf errors counted so far */
static uint64_t dcdc_rf_t[DCDC_RF_ERR_N];  /* step times of the last rf errors while on, newest first */
static uint8_t dcdc_rf_n;
#if !BOARD_DCDC_REMOTE
static uint8_t dcdc_wait_noted;    /* DW_* of the last "waiting" line */
#endif
static uint8_t dcdc_mode_prev;
static uint32_t dcdc_on_mv, dcdc_on_reply_ms;  /* the enable, for its log line */
static bool dcdc_on_never;
static bool dcdc_trial_prev;       /* probe_trial() at the last poll */
static uint64_t dcdc_conf64;       /* step time of a trial confirmation in this boot, 0 = none */
static uint32_t dcdc_unexp_p;      /* PWRCTL of the last unexpected event recorded in this boot, 0 = none */
static uint8_t dcdc_unexp_n;       /* unexpected events recorded in this boot */
static bool dcdc_unexp_took;       /* the last clear of an unexpected bit took */
#if BOARD_DCDC_REMOTE
#define DCDC_SWITCH_GAP_US 10000000u  /* a switch-on at least this long after the last switch (off is exempt) */
#define DCDC_REQ_MAX_US    2000000u   /* an accepted on that finds no quiet reply step this long lapses */
#define DCDC_REPORT_GAP_US 10000000u  /* block reports that only flip WAIT/READY (or the wait reason): at most this often */
static uint8_t dcdc_req_id, dcdc_req_keep;  /* the accepted request (REQ) */
static uint16_t dcdc_req_lease_s;
static uint64_t dcdc_req64;
static uint8_t dcdc_att_id, dcdc_keep;      /* the running attempt (ON), else this boot's last one */
static uint16_t dcdc_lease_s;               /* the station's lease of the running attempt, s (0 = none) */
static uint64_t dcdc_lease64;               /* the lease runs from here (restarted by a station on while on) */
static bool dcdc_off_req;                   /* the station's off, executed by dcdc_poll() in the same step */
static bool dcdc_switched;                  /* dcdc_switch64 holds the last switch (on or off) of this boot */
static uint64_t dcdc_switch64;
static uint8_t dcdc_close_last;             /* DCDC_OFF_* of this boot's last close, 0 = none */
static uint64_t dcdc_last_on_us;            /* time on of this boot's last closed attempt */
static uint8_t dcdc_attempts;               /* attempts in this boot (saturating) */
static bool dcdc_failed;                    /* a failure close (or an unexpected bit while armed) in this boot */
static uint32_t dcdc_mv_last;               /* the last poll's VDDS (the block's WAIT reason) */
static uint32_t dcdc_blk_major, dcdc_blk_minor;  /* the block as last reported (dcdc_report_poll()) */
static uint64_t dcdc_blk_rep64;             /* step time of the last report, 0 = none */
#endif
#if BOARD_UART_LOG
#define DCDC_LOG(sub, v, v2) log_push2(LOG_K_DCDC, NULL, (v), (v2), (sub))
#else
#define DCDC_LOG(sub, v, v2) ((void)0)
#endif

/* Image fingerprint: the running slot and its header CRC, so a failure record belongs to the image
   that failed. It changes only when another image runs (an OTA that confirmed, a debugger flash of
   other content), not on anything in the other slot (an aborted or failed OTA, a trial that rolled
   back to the failed image), a trial count, a confirmation or a rejection (state words outside the
   CRC span). */
static uint16_t dcdc_fp(void) {
  const uint32_t x = pimg_rd32((const uint8_t *)(uintptr_t)(pimg_slot_base(running_slot) + PIMG_OFF_HEADER_CRC)) ^
                     (running_slot == PIMG_SLOT_B ? 0x5A5A5A5Au : 0u);
  return (uint16_t)(x ^ x >> 16);
}
static uint32_t dcdc_up(void) { return (uint32_t)(dcdc_t64 / 1000000u); }
static void dcdc_record(uint8_t ref, uint32_t src) {
  jnl.h.dcdc[1] = ref | (src & 0xFu) << 4 | (jnl.h.boot & 0xFFu) << 8 | (uint32_t)dcdc_fp() << 16;
}
static void dcdc_ring(uint32_t a, uint32_t pwrctl) {
  pm_event(PM_K_DCDC, a, pwrctl, dcdc_up() | (BOARD_DCDC_RUNTIME == 1 ? DCE_DRY : 0u));
}
/* The failure record a close reason writes (0: a benign close). Station-commanded: lost too (DCDC_ACTIVE cleared
   outside the controller, which nothing in this image explains: the SDK never writes PWRCTL), recorded as an
   unexpected PWRCTL state, so the boot refuses instead of re-arming for the station's next on. */
static uint8_t dcdc_fail_ref(uint8_t why) {
  switch (why) {
    case DCDC_OFF_VDDS: return DCDC_REF_VDDS;
    case DCDC_OFF_RF: return DCDC_REF_RF;
    case DCDC_OFF_READBACK: return DCDC_REF_READBACK;
    case DCDC_OFF_UNEXPECTED: return DCDC_REF_UNEXPECTED;
    case DCDC_OFF_STUCK: return DCDC_REF_STUCK;
#if BOARD_DCDC_REMOTE
    case DCDC_OFF_LOST: return DCDC_REF_UNEXPECTED;
#endif
    default: return 0u;
  }
}

/* Gate, in jnl_boot() before the journal is sealed (two flash reads, no peripheral): src is the reset
   source (injected in the test variant), valid the journal's state found; an invalid journal is
   already zeroed. Default deny, the first match decides:
     power-on (src 0) with a cold journal               allowed
     src other than 0, 1 (pin, watchdog), 6 (system)    refused, DCDC_REF_SRC
     journal lost (src 1 or 6)                          refused, DCDC_REF_LOST
     attempt open (a reset while on)                    refused, DCDC_REF_OPEN (the attempt: BROKEN)
     DC/DC bits found set (cleared by F2b)              refused, DCDC_REF_PWRCTL
     failure record of the running image                refused by the record (kept unchanged)
     failure record of another image                    cleared, then allowed
     otherwise                                          allowed
   A refusal writes the failure record (the newest one wins) and closes an open attempt as BROKEN. */
static void dcdc_boot(uint32_t src, bool valid) {
  dcdc_src = src;
  dcdc_att0 = jnl.h.dcdc[0];
  dcdc_rec0 = jnl.h.dcdc[1];
  dcdc_st = DCDC_ST_ARMED;
  if (!valid && src == SRC_POWER_ON) return;
  const bool open = (dcdc_att0 & DCDC_ATT_M) == DCDC_ATT_OPEN;
  uint8_t ref = 0;
  if (src != SRC_POWER_ON && src != SRC_PIN && src != SRC_SYSRESET) ref = DCDC_REF_SRC;
  else if (!valid) ref = DCDC_REF_LOST;
  else if (open) ref = DCDC_REF_OPEN;
  else if (pwrctl_at_start & PWRCTL_DCDC_BITS) ref = DCDC_REF_PWRCTL;
  if (ref) {
    dcdc_ref = ref;
    dcdc_st = DCDC_ST_REFUSED;
    dcdc_record(ref, src);
    if (open) jnl.h.dcdc[0] = (dcdc_att0 & ~DCDC_ATT_M) | DCDC_ATT_BROKEN;
  } else if (dcdc_rec0) {
    if ((dcdc_rec0 >> 16) == dcdc_fp()) {
      dcdc_by_rec = true;
      dcdc_st = DCDC_ST_REFUSED;
    } else {
      jnl.h.dcdc[1] = 0;
      dcdc_rec_cleared = true;
    }
  }
}
/* The refusal in the ring, after the boot record. */
static void dcdc_boot_ring(void) {
  if (dcdc_st != DCDC_ST_REFUSED) return;
  dcdc_ring(dcdc_by_rec ? DCE_REFUSED_REC | (dcdc_rec0 & 0xFu) << 8 | dcdc_src << 16
                        : DCE_REFUSED | (uint32_t)dcdc_ref << 8 | dcdc_src << 16, pwrctl_at_start);
}

#if BOARD_TEST_RESET_REASON
/* Bench variant (board.h): the reset source the gate, the banner and the HELLO see. A power-on with a
   cold journal arms (test_state 1, count 0); each later boot that is not a power-on and finds a valid,
   armed journal injects the next of the sources 2..5 (count 1..4, then done: test_state 3); a lost
   journal or a valid one at a power-on disarms. It never resets by itself. */
enum { DT_OFF, DT_ARMED, DT_DISARMED_POR, DT_LOST, DT_INJECTED, DT_DONE };
static uint8_t dt_msg;
static uint32_t dt_real;
static uint32_t dcdc_test_boot(uint32_t src, bool valid) {
  dt_real = src;
  if (src == SRC_POWER_ON) {
    if (!valid) { jnl.h.test_state = 1; jnl.h.test_count = 0; dt_msg = DT_ARMED; }
    else { jnl.h.test_state = 0; dt_msg = DT_DISARMED_POR; }
    return src;
  }
  if (!valid) { jnl.h.test_state = 0; dt_msg = DT_LOST; return src; }
  if (jnl.h.test_state == 1u && jnl.h.test_count < 4u) {
    const uint32_t inj = 2u + jnl.h.test_count;
    if (++jnl.h.test_count == 4u) jnl.h.test_state = 3;
    dt_msg = DT_INJECTED;
    return inj;
  }
  dt_msg = jnl.h.test_state == 3u ? DT_DONE : DT_OFF;
  return src;
}
#define DCDC_GATE_SRC(src, valid) dcdc_test_boot((src), (valid))
#else
#define DCDC_GATE_SRC(src, valid) (src)
#endif

#if BOARD_DCDC_RUNTIME == 2
/* The only code in this file that sets a PWRCTL bit (`make check`: check/pwrctl_check.py; the driverlib
   function above stays inert with the CCFG on the LDO). Bit 2 (DCDC_ACTIVE)
   only; bit 0 (DCDC_EN, recharge on the DC/DC) is cleared on every write; bit 1 (EXT_REG_MODE) is
   read-only and written back as read. Called only between radio commands; interrupts are masked for
   the read-modify-write and the AON sync (about 30-60 us). Returns PWRCTL after the sync. */
static __attribute__((noinline)) uint32_t dcdc_hw_set(bool on) {
  const uintptr_t key = HwiP_disable();
  const uint32_t v = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL) =
      on ? (v | AON_SYSCTL_PWRCTL_DCDC_ACTIVE) & ~AON_SYSCTL_PWRCTL_DCDC_EN : v & ~PWRCTL_DCDC_BITS;
  SysCtrlAonSync();
  const uint32_t rb = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  HwiP_restore(key);
  return rb;
}
/* The converter does not switch off: failure record, planned reset (cause dcdc-stuck), and the next
   boot starts on the LDO of the CCFG, clears the bits (F2b) and refuses. Reached only through
   dcdc_hw_off() while on, i.e. after the controller itself set bit 2 in this boot (dcdc_clear()): the
   only reset the controller can cause, and the next boots that keep SRAM refuse (bits found set, or
   the record), so they never get here. */
static void dcdc_stuck(uint32_t rb) {
  dcdc_record(DCDC_REF_STUCK, 0u);
  if ((jnl.h.dcdc[0] & DCDC_ATT_M) == DCDC_ATT_OPEN)
    jnl.h.dcdc[0] = (jnl.h.dcdc[0] & ~(DCDC_ATT_M | 0xF0u)) | DCDC_ATT_CLOSED | (uint32_t)DCDC_OFF_STUCK << 4;
  dcdc_ring(DCE_OFF | (uint32_t)DCDC_OFF_STUCK << 8, rb);
  jnl_planned_reset(JNL_CAUSE_DCDC_STUCK, rb);
#if BOARD_UART_LOG
  log_flush(false, NULL);
  EVLOG(log_kv("dcdc: off failed: pwrctl=0x", rb, 8); log_str(" after a retry, failure record written, system reset"));
#endif
  LOG_MSG(jtag_pd_on() ? REBOOT_JTAG_TEXT : "reboot", 0);
  SysCtrlSystemReset();
  for (;;) {}
}
/* Both DC/DC bits cleared, once more if bit 2 stays set; still set: the stuck path. Only while on. */
static uint32_t dcdc_hw_off(void) {
  uint32_t rb = dcdc_hw_set(false);
  if (rb & AON_SYSCTL_PWRCTL_DCDC_ACTIVE) rb = dcdc_hw_set(false);
  if (rb & AON_SYSCTL_PWRCTL_DCDC_ACTIVE) dcdc_stuck(rb);
  return rb;
}
#endif

/* Clears both DC/DC bits; returns PWRCTL after it. p: PWRCTL as just read. While on in RUNTIME 2 (the
   controller set bit 2 in this boot) with the retry and the stuck path; in every other state and in a
   dry run one plain clear (the F2b store), which never resets. */
static uint32_t dcdc_clear(uint32_t p) {
#if BOARD_DCDC_RUNTIME == 2
  if (dcdc_st == DCDC_ST_ON) return dcdc_hw_off();
#endif
  pwrctl_clear_dcdc(p);
  return HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
}

/* Closes the attempt: journal (a failure also writes the record), ring, time on, log line (none for
   UNEXPECTED: dcdc_unexpected() logged it). No re-enable in this boot; station-commanded: a benign close
   re-arms (the station may ask again), a failure refuses for the rest of the boot. */
static void dcdc_close(uint8_t why, uint32_t rb) {
  jnl.h.dcdc[0] = (jnl.h.dcdc[0] & ~(DCDC_ATT_M | 0xF0u)) | DCDC_ATT_CLOSED | (uint32_t)why << 4;
  const uint8_t ref = dcdc_fail_ref(why);
  if (ref) dcdc_record(ref, 0u);
  jnl_seal();
  dcdc_ring(DCE_OFF | (uint32_t)why << 8, rb);
  const uint64_t on = dcdc_t64 > dcdc_on64 ? dcdc_t64 - dcdc_on64 : 0u;
  dcdc_on_total_us += on;
#if BOARD_DCDC_REMOTE
  dcdc_close_last = why;
  dcdc_last_on_us = on;
  dcdc_switch64 = dcdc_t64;
  dcdc_switched = true;
  if (ref) {
    dcdc_failed = true;
    dcdc_ref = ref;
    dcdc_st = DCDC_ST_REFUSED;
  } else {
    dcdc_st = DCDC_ST_ARMED;
  }
#else
  dcdc_st = DCDC_ST_DONE;
#endif
  const uint32_t s = (uint32_t)(on / 1000000u);
  if (why != DCDC_OFF_UNEXPECTED) DCDC_LOG(DL_OFF, rb, (s > 0xFFFFFFu ? 0xFFFFFFu : s) | (uint32_t)why << 24);
  (void)s;
}
static void dcdc_off(uint8_t why) {
#if BOARD_DCDC_RUNTIME == 2
  const uint32_t rb = dcdc_hw_off();
#else
  const uint32_t rb = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
#endif
  dcdc_close(why, rb);
}
/* A DC/DC bit set that the controller did not set (any bit in a dry run or while off, bit 0 while
   on): cleared (dcdc_clear()), failure record; an attempt in progress closes with UNEXPECTED, an armed
   gate refuses for the rest of the boot. Outside an attempt the record, the ring record and the log
   line come once per new PWRCTL value and at most DCDC_UNEXP_MAX times per boot, so a bit that stays
   set or keeps coming back neither floods the log nor overwrites the post-mortem ring (a bit that
   stays set shows as pwr=ERR in the stats); while the clears take, a repeat is cleared again
   silently. */
static void dcdc_unexpected(uint32_t p) {
  const bool on = dcdc_st == DCDC_ST_ON;
  if (!on && (p == dcdc_unexp_p || dcdc_unexp_n >= DCDC_UNEXP_MAX)) {
    if (dcdc_unexp_took) dcdc_unexp_took = !(dcdc_clear(p) & PWRCTL_DCDC_BITS);
    return;
  }
  dcdc_unexp_p = p;
  dcdc_unexp_n++;
  const uint32_t rb = dcdc_clear(p);
  dcdc_unexp_took = !(rb & PWRCTL_DCDC_BITS);
  DCDC_LOG(DL_UNEXP, p, (on ? (BOARD_DCDC_RUNTIME == 1 ? 2u : 1u) : 0u) | (rb & PWRCTL_DCDC_BITS) << 8);
  if (on) {
    dcdc_close(DCDC_OFF_UNEXPECTED, rb);
    return;
  }
  dcdc_record(DCDC_REF_UNEXPECTED, 0u);
  jnl_seal();
  dcdc_ring(DCE_UNEXPECTED, p);
#if BOARD_DCDC_REMOTE
  if (dcdc_st == DCDC_ST_ARMED || dcdc_st == DCDC_ST_REQ) {  /* also an accepted on not switched yet */
    dcdc_st = DCDC_ST_REFUSED;
    dcdc_ref = DCDC_REF_UNEXPECTED;
    dcdc_failed = true;
  }
#else
  if (dcdc_st == DCDC_ST_ARMED) dcdc_st = DCDC_ST_REFUSED;
#endif
}

/* Switches on: the journal first (a reset during the write leaves an open attempt) and the ring
   record before the switch (b: the PWRCTL value to be written, so a converter that collapses VDDR at
   once still leaves it in the post-mortem), then PWRCTL (RUNTIME 2) with the readback checked (a
   wrong one goes into the off record) and the log line. A DC/DC bit already set (the poll has just
   checked: a race only) is unexpected, before anything else. */
static void dcdc_on(uint32_t mv) {
  const uint32_t v = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  if (v & PWRCTL_DCDC_BITS) { dcdc_unexpected(v); return; }
  const uint32_t up = dcdc_up();
  jnl.h.dcdc[0] = DCDC_ATT_OPEN | (BOARD_DCDC_RUNTIME == 1 ? DCDC_ATT_DRY : 0u) | (BOARD_DCDC_REMOTE ? DCDC_ATT_REMOTE : 0u) |
                  (jnl.h.boot & 0xFFu) << 8 | (up > 0xFFFFu ? 0xFFFFu : up) << 16;
  jnl.h.up_s = up;
  jnl_seal();
  dcdc_st = DCDC_ST_ON;
  dcdc_on64 = dcdc_t64;
#if BOARD_DCDC_REMOTE
  dcdc_att_id = dcdc_req_id;
  dcdc_lease_s = dcdc_req_lease_s;
  dcdc_keep = dcdc_req_keep;
  dcdc_lease64 = dcdc_t64;
  if (dcdc_attempts != 0xFFu) dcdc_attempts++;
  dcdc_switch64 = dcdc_t64;
  dcdc_switched = true;
#endif
  dcdc_rf_seen = st.rf_post + st.rf_fs + st.rf_guard + st.rf_retry;
  dcdc_rf_n = 0;
  dcdc_on_mv = mv;
  dcdc_on_reply_ms = (uint32_t)((dcdc_t64 - dcdc_reply64) / 1000u);
  dcdc_on_never = probe_trial(&core);
  /* The log record's value2: the uptime (station-commanded: 24 bits, the station's id in bits 24-31). */
#if BOARD_DCDC_REMOTE
  const uint32_t lv2 = (up > 0xFFFFFFu ? 0xFFFFFFu : up) | (uint32_t)dcdc_att_id << 24;
#else
  const uint32_t lv2 = up;
#endif
#if BOARD_DCDC_RUNTIME == 2
  dcdc_ring(DCE_ON, v | AON_SYSCTL_PWRCTL_DCDC_ACTIVE);
  const uint32_t rb = dcdc_hw_set(true);
  DCDC_LOG(DL_ON, rb, lv2);
  if ((rb & PWRCTL_DCDC_BITS) != AON_SYSCTL_PWRCTL_DCDC_ACTIVE) {
    (void)dcdc_hw_off();
    dcdc_close(DCDC_OFF_READBACK, rb);
  }
#else
  dcdc_ring(DCE_ON, v);
  DCDC_LOG(DL_ON, v, lv2);
#endif
  (void)lv2;  /* builds without the log */
}

/* The step's lowest VDDS in mV: the idle reading now and the lowest TX-end reading since the last poll. */
static uint32_t dcdc_vdds_take(void) {
  const uintptr_t key = HwiP_disable();
  const uint32_t tx = dcdc_vdds_min;
  dcdc_vdds_min = VDDS_NONE;
  HwiP_restore(key);
  const uint32_t idle = AONBatMonBatteryVoltageGet();
  return ((tx < idle ? tx : idle) * 1000u) >> 8;
}

/* The step clock, before the core step (so the hooks inside it see this step's time). Steps are at
   most a sniff period (60 s) apart, far below the 71-minute wrap of the 32-bit time. */
static void dcdc_clock(uint32_t now) {
  dcdc_t64 += (uint32_t)(now - dcdc_t32);
  dcdc_t32 = now;
}

#if !BOARD_DCDC_REMOTE
static uint8_t dcdc_wait_reason(probe_mode_t m, uint32_t mv) {
  if (probe_reboot_cause(&core) != PROBE_REBOOT_NONE) return DW_REBOOT;
  /* The confirmation is a flash write: a deferred trial waits for it and DCDC_CONFIRM_GAP_US more. */
  if ((probe_trial(&core) && !BOARD_TRIAL_NEVER) || (dcdc_conf64 && dcdc_t64 - dcdc_conf64 < DCDC_CONFIRM_GAP_US))
    return DW_TRIAL;
  if (dcdc_t64 - dcdc_reply64 > DCDC_REPLY_MAX_US) return DW_REPLY;
  if (m != PROBE_MODE_ACTIVE) return DW_MODE;
  if (mv < DCDC_VDDS_MIN_MV) return DW_VDDS;
  return DW_NONE;
}
#endif

/* Keep through sniff and the lease of the running attempt (0 = none): the build options (F8), the station's
   flag and the shorter non-zero of its lease and BOARD_DCDC_LEASE_S (station-commanded). */
static bool dcdc_keep_now(void) {
#if BOARD_DCDC_REMOTE
  return dcdc_keep != 0u;
#else
  return BOARD_DCDC_KEEP_IN_SNIFF != 0;
#endif
}
static uint64_t dcdc_lease_us(void) {
  uint64_t l = (uint64_t)BOARD_DCDC_LEASE_S * 1000000u;
#if BOARD_DCDC_REMOTE
  const uint64_t s = (uint64_t)dcdc_lease_s * 1000000u;
  if (s && (!l || s < l)) l = s;
#endif
  return l;
}
static uint64_t dcdc_lease_from(void) {
#if BOARD_DCDC_REMOTE
  return dcdc_lease64;
#else
  return dcdc_on64;
#endif
}
/* The next action is a frame of a closure (at most one burst, about 20 ms): the link, lease and station
   reverts wait for it. */
static bool dcdc_closure_next(const probe_action_t *a, probe_mode_t m) {
  return (m == PROBE_MODE_TRIGGERED || m == PROBE_MODE_RELEASING) && a->kind == PROBE_ACT_TX;
}
/* While on: the revert triggers in their order (0 = stay on); counts the rf errors of this step. */
static uint8_t dcdc_trigger(const probe_action_t *a, probe_mode_t m, uint32_t mv) {
  const uint32_t errs = st.rf_post + st.rf_fs + st.rf_guard + st.rf_retry;
  if (errs - dcdc_rf_seen > DCDC_RF_ERR_N) dcdc_rf_seen = errs - DCDC_RF_ERR_N;
  while (dcdc_rf_seen != errs) {  /* each new error enters with this step's time */
    dcdc_rf_seen++;
    for (unsigned i = DCDC_RF_ERR_N - 1u; i; --i) dcdc_rf_t[i] = dcdc_rf_t[i - 1u];
    dcdc_rf_t[0] = dcdc_t64;
    if (dcdc_rf_n < DCDC_RF_ERR_N) dcdc_rf_n++;
  }
  const uint8_t rc = probe_reboot_cause(&core);
  const uint64_t lease = dcdc_lease_us();
  uint8_t why = 0;
  if (mv < DCDC_VDDS_MIN_MV) why = DCDC_OFF_VDDS;
  else if (dcdc_rf_n == DCDC_RF_ERR_N && dcdc_rf_t[0] - dcdc_rf_t[DCDC_RF_ERR_N - 1u] <= DCDC_RF_ERR_WINDOW_US)
    why = DCDC_OFF_RF;
  else if (m == PROBE_MODE_OTA) why = DCDC_OFF_OTA;
  else if (rc != PROBE_REBOOT_NONE)
    why = rc == PROBE_REBOOT_TRIAL || rc == PROBE_REBOOT_TRIAL_END || rc == PROBE_REBOOT_TRIAL_CUT ? DCDC_OFF_TRIAL
                                                                                               : DCDC_OFF_REBOOT;
  else if (m == PROBE_MODE_SNIFF && !dcdc_keep_now()) why = DCDC_OFF_SNIFF;
  else if (!dcdc_closure_next(a, m)) {
    uint64_t from = dcdc_reply64 > dcdc_on64 ? dcdc_reply64 : dcdc_on64;
    if (dcdc_wake64 > from) from = dcdc_wake64;
    if (m != PROBE_MODE_SNIFF && dcdc_t64 - from >= DCDC_LINK_LOST_US) why = DCDC_OFF_LINK;
    else if (lease && dcdc_t64 - dcdc_lease_from() >= lease) why = DCDC_OFF_LEASE;
  }
  return why;
}

/* The bookkeeping of every poll: PWRCTL as read, the step's VDDS and mode; station replies, sniff exits and a
   trial confirmation in this step. */
static uint32_t dcdc_poll_begin(bool reply, uint32_t *mv, probe_mode_t *m) {
  const uint32_t p = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  *mv = dcdc_vdds_take();
  *m = probe_mode(&core);
  if (reply) dcdc_reply64 = dcdc_t64;
  if (dcdc_mode_prev == (uint8_t)PROBE_MODE_SNIFF && *m != PROBE_MODE_SNIFF) dcdc_wake64 = dcdc_t64;
  dcdc_mode_prev = (uint8_t)*m;
  const bool trial = probe_trial(&core);
  if (dcdc_trial_prev && !trial) dcdc_conf64 = dcdc_t64;  /* confirmed in this step */
  dcdc_trial_prev = trial;
  return p;
}
/* PWRCTL as the controller left it: while on (RUNTIME 2) bit 2 alone; otherwise no DC/DC bit. Returns true
   when the poll is over (a bit that the controller did not set, or bit 2 lost while on). */
static bool dcdc_pwrctl_check(uint32_t p) {
  bool unexpected = (p & PWRCTL_DCDC_BITS) != 0;
#if BOARD_DCDC_RUNTIME == 2
  if (dcdc_st == DCDC_ST_ON) {
    unexpected = (p & AON_SYSCTL_PWRCTL_DCDC_EN) != 0;
    if (!unexpected && !(p & AON_SYSCTL_PWRCTL_DCDC_ACTIVE)) { dcdc_close(DCDC_OFF_LOST, p); return true; }
  }
#endif
  if (unexpected) { dcdc_unexpected(p); return true; }
  return false;
}

#if BOARD_DCDC_REMOTE
/* VDDS for a station request inside the core step: the idle reading now and the lowest TX-end reading since
   the last poll, which stays for that poll (not consumed). */
static uint32_t dcdc_vdds_peek(void) {
  const uint32_t tx = dcdc_vdds_min, idle = AONBatMonBatteryVoltageGet();
  return ((tx < idle ? tx : idle) * 1000u) >> 8;
}
/* Why a station on cannot be taken now (LINK_DCW_*, 0 = it can), in this order; *ctx: the number the log
   line shows (uptime s, VDDS mV, the mode, s since the last switch, s to or since the end of the stay-awake hold).
   The end of the hold (power modes 1 and 2: idle or standby allowed again, the JTAG domain off) is a power
   transition like a switch: one at a time, DCDC_SWITCH_GAP_US apart. The debug window's end is already that far
   from BOARD_DCDC_AT_S (board.h); a station's AWAKE can end at any time. */
static uint8_t dcdc_remote_wait(uint32_t mv, uint32_t *ctx) {
  const probe_mode_t m = probe_mode(&core);
  const bool trial = probe_trial(&core);
  *ctx = 0;
  if (dcdc_t64 < (uint64_t)BOARD_DCDC_AT_S * 1000000u) { *ctx = dcdc_up(); return LINK_DCW_UPTIME; }
  /* A trial image (never-confirm ones too), confirmed in this step, or less than 10 s ago (a flash write). */
  if (trial || (dcdc_trial_prev && !trial) || (dcdc_conf64 && dcdc_t64 - dcdc_conf64 < DCDC_CONFIRM_GAP_US))
    return LINK_DCW_TRIAL;
  if (mv < DCDC_VDDS_MIN_MV) { *ctx = mv; return LINK_DCW_VDDS; }
  if (m != PROBE_MODE_ACTIVE && m != PROBE_MODE_OTA) { *ctx = (uint32_t)m; return LINK_DCW_MODE; }
  if (probe_reboot_cause(&core) != PROBE_REBOOT_NONE) return LINK_DCW_REBOOT;
  if (m == PROBE_MODE_OTA) return LINK_DCW_OTA;
  if (dcdc_switched && dcdc_t64 - dcdc_switch64 < DCDC_SWITCH_GAP_US) {
    *ctx = (uint32_t)((dcdc_t64 - dcdc_switch64) / 1000000u);
    return LINK_DCW_GAP;
  }
#if BOARD_POWER_MODE >= 1
  if (boot_awake ? (hold_end_us < dcdc_t64 + DCDC_SWITCH_GAP_US)
                 : (hold_off_us != 0u && dcdc_t64 - hold_off_us < DCDC_SWITCH_GAP_US)) {
    const uint64_t d = boot_awake ? (hold_end_us > dcdc_t64 ? hold_end_us - dcdc_t64 : 0u) : dcdc_t64 - hold_off_us;
    *ctx = (uint32_t)(d / 1000000u);
    return LINK_DCW_AWAKE;
  }
#endif
  return 0u;
}
static uint8_t dcdc_ref_now(void) { return dcdc_by_rec ? (uint8_t)(dcdc_rec0 & 0xFu) : dcdc_ref; }
static uint8_t dcdc_src_now(void) {
  return dcdc_by_rec ? (uint8_t)((dcdc_rec0 >> 4) & 0xFu) : dcdc_failed ? 0u : (uint8_t)(dcdc_src & 0xFu);
}
/* The DC/DC block (LinkProtocol.h) as of this step. */
static void dcdc_block_fill(link_dcdc_t *d) {
  __builtin_memset(d, 0, sizeof *d);
  d->dry = BOARD_DCDC_RUNTIME == 1;
  d->close = dcdc_close_last;
  d->attempt = dcdc_att_id;
  const uint64_t at = (uint64_t)BOARD_DCDC_AT_S * 1000000u;
  if (dcdc_t64 < at) {
    const uint64_t left = (at - dcdc_t64 + 999999u) / 1000000u;
    d->left = left > 255u ? 255u : (uint8_t)left;
  }
  if ((dcdc_att0 & DCDC_ATT_M) == DCDC_ATT_OPEN) d->flags |= LINK_DCB_OPEN_AT_BOOT;
  if (dcdc_by_rec) d->flags |= LINK_DCB_REC;
  uint64_t on = dcdc_last_on_us;
  uint32_t ctx;
  switch (dcdc_st) {
    case DCDC_ST_REFUSED: d->state = LINK_DCS_REFUSED; d->refusal = dcdc_ref_now(); d->src = dcdc_src_now(); break;
    case DCDC_ST_ON:
      d->state = LINK_DCS_ON;
      if (dcdc_keep) d->flags |= LINK_DCB_KEEP;
      if (dcdc_lease_us()) d->flags |= LINK_DCB_LEASE;
      on = dcdc_t64 - dcdc_on64;
      break;
    case DCDC_ST_REQ: d->state = LINK_DCS_PENDING; d->attempt = dcdc_req_id; break;
    default:
      d->wait = dcdc_remote_wait(dcdc_mv_last, &ctx);
      d->state = d->wait ? LINK_DCS_WAIT : LINK_DCS_READY;
      break;
  }
  const uint64_t s = on / 1000000u;
  d->on_s = s > 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)s;
}
static void plat_dcdc_block(void *ctx, link_dcdc_t *out) { (void)ctx; dcdc_block_fill(out); }
/* The number a busy line shows for a reason the core found (the mode for a closure, its debounce or repeats). */
static uint32_t dcdc_busy_ctx(uint8_t busy) { return busy == LINK_DCW_MODE ? (uint32_t)probe_mode(&core) : 0u; }
/* The DCDC directive (probe_platform_t.dcdc), inside the core step of the station's reply. One log record:
   value = id | mode << 8 | result << 16 | det << 24, value2 by result (off: 1 was on, 2 was pending, 0 already
   off; accepted: lease | keep << 16 | update << 17 | pending << 18 | the previous id << 24; busy: the reason's number; range:
   the value; format: n). A DIRECTIVE is a station reply, so "linked" holds by construction. */
static uint8_t plat_dcdc(void *ctx, uint8_t id, const uint8_t *a, uint8_t n, uint8_t busy, uint8_t *det) {
  (void)ctx;
  const uint8_t mode = a[0];
  const uint16_t lease = n >= 3u ? link_get16(a + 1) : 0u;
  const uint8_t flags = n >= 4u ? a[3] : 0u, keep = (flags & LINK_DCDC_F_KEEP) ? 1u : 0u;
  uint8_t res, d = 0;
  uint32_t v2 = 0;
  if (mode > LINK_DCDC_MODE_ACTIVE) {
    res = LINK_DR_RANGE; v2 = mode;  /* 2 = recharge on the DC/DC: never */
  } else if (mode == LINK_DCDC_MODE_LDO) {  /* "no": applied in every state */
    res = LINK_DR_APPLIED;
    if (dcdc_st == DCDC_ST_ON) { dcdc_off_req = true; v2 = 1; }
    else if (dcdc_st == DCDC_ST_REQ) { dcdc_st = DCDC_ST_ARMED; v2 = 2; }
  } else if (n < LINK_DCDC_ARGS) {
    res = LINK_DR_FORMAT; v2 = n;
  } else if (lease > LINK_DCDC_LEASE_MAX_S) {
    res = LINK_DR_RANGE; d = 1; v2 = lease;
  } else if (flags & ~LINK_DCDC_F_KEEP) {
    res = LINK_DR_RANGE; d = 3; v2 = flags;
  } else if (keep && !BOARD_DCDC_KEEP_IN_SNIFF) {
    res = LINK_DR_UNSUPPORTED; d = LINK_DU_BUILD;
  } else if (dcdc_st == DCDC_ST_REFUSED) {
    res = LINK_DR_REFUSED; d = dcdc_ref_now();
  } else if (busy) {
    res = LINK_DR_BUSY; d = busy; v2 = dcdc_busy_ctx(busy);
  } else if (dcdc_st == DCDC_ST_ON || dcdc_st == DCDC_ST_REQ) {  /* again: the lease restarts now, this id */
    res = LINK_DR_ACCEPTED;
    v2 = lease | (uint32_t)keep << 16 | 1u << 17 | (dcdc_st == DCDC_ST_REQ ? 1u << 18 : 0u) |
         (uint32_t)(dcdc_st == DCDC_ST_ON ? dcdc_att_id : dcdc_req_id) << 24;
    if (dcdc_st == DCDC_ST_ON) { dcdc_att_id = id; dcdc_lease_s = lease; dcdc_keep = keep; dcdc_lease64 = dcdc_t64; }
    else { dcdc_req_id = id; dcdc_req_lease_s = lease; dcdc_req_keep = keep; dcdc_req64 = dcdc_t64; }
  } else if ((d = dcdc_remote_wait(dcdc_vdds_peek(), &v2)) != 0u) {
    res = LINK_DR_BUSY;
  } else {
    res = LINK_DR_ACCEPTED;
    dcdc_st = DCDC_ST_REQ;
    dcdc_req_id = id; dcdc_req_lease_s = lease; dcdc_req_keep = keep; dcdc_req64 = dcdc_t64;
    v2 = lease | (uint32_t)keep << 16;
  }
  DCDC_LOG(DL_DIR, id | (uint32_t)mode << 8 | (uint32_t)res << 16 | (uint32_t)d << 24, v2);
  (void)v2;  /* builds without the log */
  *det = d;
  return res;
}
/* A change of the block is reported (probe_report(): a status tail at the next reply window): at once for the
   state class (refused, armed, pending, on), the close, the refusal, the attempt and the flags; at most every
   DCDC_REPORT_GAP_US for a WAIT/READY flip or another wait reason. WAIT/mode (a closure, its release, sniff) is
   no report of its own: it is transient, the station gates on the contact itself, and a report would put a
   longer tailed heartbeat right after each release, where the next closure is most likely. */
static void dcdc_report_poll(void) {
  link_dcdc_t d;
  dcdc_block_fill(&d);
  const uint32_t cls = d.state == LINK_DCS_READY ? LINK_DCS_WAIT : d.state;
  const uint32_t major = cls | (uint32_t)d.close << 4 | (uint32_t)d.refusal << 8 | (uint32_t)d.attempt << 12 |
                         (uint32_t)d.flags << 20;
  const uint32_t minor = d.state == LINK_DCS_WAIT && d.wait == LINK_DCW_MODE ? dcdc_blk_minor
                                                                           : d.state | (uint32_t)d.wait << 4;
  if (major == dcdc_blk_major && (minor == dcdc_blk_minor || (dcdc_blk_rep64 && dcdc_t64 - dcdc_blk_rep64 < DCDC_REPORT_GAP_US)))
    return;
  dcdc_blk_major = major;
  dcdc_blk_minor = minor;
  dcdc_blk_rep64 = dcdc_t64;
  probe_report(&core);
}
/* At the start: the block of the boot, as reported by the first HELLO (no report of its own). */
static void dcdc_report_init(void) {
  link_dcdc_t d;
  dcdc_block_fill(&d);
  dcdc_blk_major = (d.state == LINK_DCS_READY ? LINK_DCS_WAIT : d.state) | (uint32_t)d.close << 4 |
                   (uint32_t)d.refusal << 8 | (uint32_t)d.attempt << 12 | (uint32_t)d.flags << 20;
  dcdc_blk_minor = d.state | (uint32_t)d.wait << 4;
}

/* Once per main-loop step, after the core step: a the action it returned, reply: the step accepted a station
   reply. The station's off first (not while the next action is a frame of a closure), then the triggers while
   on, then an accepted on at the quiet reply step (or it lapses), then the block report. */
static void dcdc_remote_step(const probe_action_t *a, bool reply, uint32_t p, uint32_t mv, probe_mode_t m) {
  if (dcdc_pwrctl_check(p)) return;
  if (dcdc_off_req && !dcdc_closure_next(a, m)) {
    dcdc_off_req = false;
    if (dcdc_st == DCDC_ST_ON) { dcdc_off(DCDC_OFF_STATION); return; }
  }
  if (dcdc_st == DCDC_ST_ON) {
    const uint8_t why = dcdc_trigger(a, m, mv);
    if (why) dcdc_off(why);
    return;
  }
  if (dcdc_st != DCDC_ST_REQ) return;
  uint32_t ctx;
  const uint8_t w = dcdc_remote_wait(mv, &ctx);
  if (dcdc_t64 - dcdc_req64 >= DCDC_REQ_MAX_US) {
    dcdc_st = DCDC_ST_ARMED;
    DCDC_LOG(DL_LAPSE, dcdc_req_id, w | ctx << 8);
    return;
  }
  /* The step of a reply, the radio about to sleep with room to spare, no contact edge waiting. */
  if (w || !reply || a->kind != PROBE_ACT_SLEEP || (int32_t)(a->wake_at_us - dcdc_t32) < DCDC_ROOM_US ||
      (contact_armed && edge_pending)) return;
  rf_sleep();
  dcdc_on(mv);
}
static void dcdc_poll(const probe_action_t *a, bool reply) {
  uint32_t mv;
  probe_mode_t m;
  const uint32_t p = dcdc_poll_begin(reply, &mv, &m);
  dcdc_mv_last = mv;
  dcdc_remote_step(a, reply, p, mv, m);
  dcdc_report_poll();
}
#else
/* Once per main-loop step, after the core step: a the action it returned, reply: the step accepted
   a station reply. */
static void dcdc_poll(const probe_action_t *a, bool reply) {
  uint32_t mv;
  probe_mode_t m;
  const uint32_t p = dcdc_poll_begin(reply, &mv, &m);
  if (dcdc_pwrctl_check(p)) return;
  if (dcdc_st == DCDC_ST_ON) {
    const uint8_t why = dcdc_trigger(a, m, mv);
    if (why) dcdc_off(why);
    return;
  }
  if (dcdc_st != DCDC_ST_ARMED || dcdc_t64 < (uint64_t)BOARD_DCDC_AT_S * 1000000u) return;
  const uint8_t w = dcdc_wait_reason(m, mv);
  if (w) {
    if (w != dcdc_wait_noted) {
      dcdc_wait_noted = w;
      DCDC_LOG(DL_WAIT, w, w == DW_VDDS ? mv : (uint32_t)m);
    }
    return;
  }
  /* The step of the reply, the radio about to sleep with room to spare, no contact edge waiting. */
  if (!reply || a->kind != PROBE_ACT_SLEEP || (int32_t)(a->wake_at_us - dcdc_t32) < DCDC_ROOM_US ||
      (contact_armed && edge_pending)) return;
  rf_sleep();
  dcdc_on(mv);
}
#endif

/* Before a flash erase or program (inside the core step, no radio command running): an OTA (or a
   flash write of any other kind, which the enable conditions rule out) runs on the LDO. Station-commanded:
   an accepted on not switched yet is cancelled. */
static void dcdc_before_flash(void) {
  if (dcdc_st == DCDC_ST_ON) dcdc_off(probe_mode(&core) == PROBE_MODE_OTA ? DCDC_OFF_OTA : DCDC_OFF_FLASH);
#if BOARD_DCDC_REMOTE
  else if (dcdc_st == DCDC_ST_REQ) { dcdc_st = DCDC_ST_ARMED; DCDC_LOG(DL_CANCEL, dcdc_req_id, 0u); }
#endif
}
/* Before a planned reboot (OTA, the station's RESET, a trial expiry). */
static void dcdc_before_reboot(uint8_t why) {
  if (dcdc_st == DCDC_ST_ON)
    dcdc_off(why == PROBE_REBOOT_TRIAL || why == PROBE_REBOOT_TRIAL_END || why == PROBE_REBOOT_TRIAL_CUT ? DCDC_OFF_TRIAL
                                                                                                         : DCDC_OFF_REBOOT);
#if BOARD_DCDC_REMOTE
  else if (dcdc_st == DCDC_ST_REQ) { dcdc_st = DCDC_ST_ARMED; DCDC_LOG(DL_CANCEL, dcdc_req_id, 1u); }
#endif
}
#define DCDC_BEFORE_FLASH() dcdc_before_flash()
#define DCDC_BEFORE_REBOOT(why) dcdc_before_reboot(why)
#else
#define DCDC_BEFORE_FLASH() ((void)0)
#define DCDC_BEFORE_REBOOT(why) ((void)0)
#endif

/* Stack high-water mark: the lower 0x600 bytes of the 2 KiB stack window are painted at the
   start, before any interrupt runs (app_init() itself runs about 0xB0 bytes below the top);
   the first word no longer painted marks the deepest use. At least 512 bytes are reported. */
extern uint32_t __stack_limit__[];  /* bottom of the stack window (linker/app_common.ld) */
#define STACK_BYTES       0x800u    /* __stack_size, asserted by the linker script */
#define STACK_PAINT_BYTES 0x600u
#define STACK_PAINT_WORD  0x5A17C0DEu
static void stack_paint(void) {
  volatile uint32_t mark = 0;
  if ((uintptr_t)&mark < (uintptr_t)__stack_limit__ + STACK_PAINT_BYTES + 0x40u) return;  /* never paint the live stack */
  for (uint32_t i = 0; i < STACK_PAINT_BYTES / 4u; ++i) __stack_limit__[i] = STACK_PAINT_WORD;
}
/* Read by the stats lines (bring-up log) and a debugger; unused in builds without the log. */
static __attribute__((unused)) uint32_t stack_used(void) {
  uint32_t i = 0;
  while (i < STACK_PAINT_BYTES / 4u && __stack_limit__[i] == STACK_PAINT_WORD) ++i;
  return STACK_BYTES - 4u * i;
}

#if BOARD_TEST_RESETS
/* Bench test resets (board.h): the decision at the start (test_reset_boot()), the action at the
   first stats minute (test_reset_poll()). A power-on with a cold journal only arms (state 1,
   count 0); a boot that is not a power-on and finds a valid journal in state 1 or 2 with fewer
   than 2 test resets performs test 1 or 2; an invalid journal or a valid one at a power-on
   disarms. Each action counts and moves the state on before the reset, and only an arming sets
   the count back, so there are at most 2 test resets per power cycle that lost SRAM. */
enum { TR_OFF, TR_ARMED, TR_DISARMED_POR, TR_LOST, TR_SKIP_JTAG, TR_SKIP_TRIAL, TR_TEST, TR_DONE };
static uint8_t tr_msg, tr_k;  /* tr_k: the test this boot performs, 0 = none */
static uint32_t tr_src;
static void test_reset_boot(uint32_t src, bool valid, bool trial) {
  tr_src = src;
  if (src == SRC_POWER_ON) {
    if (!valid) { jnl.h.test_state = 1; jnl.h.test_count = 0; tr_msg = TR_ARMED; }
    else { jnl.h.test_state = 0; tr_msg = TR_DISARMED_POR; }
  } else if (!valid) {
    jnl.h.test_state = 0;  /* the new journal is zeroed anyway */
    tr_msg = TR_LOST;
  } else if (jnl.h.test_state == 1 || jnl.h.test_state == 2) {
    if (jnl.h.test_count >= 2u) { jnl.h.test_state = 3; tr_msg = TR_DONE; }
    else if (jtag_pd_on()) { jnl.h.test_state = 0; tr_msg = TR_SKIP_JTAG; }  /* a reset may stop in the boot ROM */
    else if (trial) { jnl.h.test_state = 0; tr_msg = TR_SKIP_TRIAL; }
    else { tr_k = jnl.h.test_state; tr_msg = TR_TEST; }
  } else {
    tr_msg = jnl.h.test_state == 3 ? TR_DONE : TR_OFF;
  }
}
#endif

#if BOARD_TEST_CLOCKP_DROP
/* ClockP drop test (board.h): the decision at the start (drop_test_boot()), the drop at 300 s
   (clockp_drop()). Only a power-on with a cold journal arms it, for that boot alone. The journal
   says "done" before the compare is moved, so the reset that follows if the guard fails (the
   watchdog: the debug window is WFI) does not repeat it, nor does any later boot until a power
   cycle that loses SRAM: at most one drop per such power cycle, and a power-on boot never resets
   on its own. A valid journal at a power-on, a lost journal, or the JTAG power domain on (a
   debugger session: a reset could stop in the boot ROM; checked again just before the drop)
   disarms it. */
#define DR_TEXT_JTAG "clockp drop: skipped and disarmed (JTAG power domain on: debugger session since power-on)"
enum { DR_OFF, DR_ARMED, DR_DISARMED_POR, DR_LOST, DR_SKIP_JTAG, DR_DONE };
static uint8_t dr_msg;
static uint32_t dr_src;
static bool dr_armed;  /* this boot drops one ClockP event at 300 s */
static void drop_test_boot(uint32_t src, bool valid) {
  dr_src = src;
  if (src != SRC_POWER_ON) {
    dr_msg = !valid ? DR_LOST : jnl.h.test_state == 3u ? DR_DONE : DR_OFF;
    if (jnl.h.test_state != 3u) jnl.h.test_state = 0;  /* also an arming boot that ended before its drop */
  } else if (valid) {
    jnl.h.test_state = 0;
    dr_msg = DR_DISARMED_POR;
  } else if (jtag_pd_on()) {
    jnl.h.test_state = 0;
    dr_msg = DR_SKIP_JTAG;
  } else {
    jnl.h.test_state = 1;
    dr_armed = true;
    dr_msg = DR_ARMED;
  }
}
#endif

/* At the start, before anything can reset or write the ring (init failures, the guard
   interrupt, the power notify): takes the journal over or makes a new one, counts the boot,
   moves the planned cause to prev_cause and records the raw reset diagnostics. It touches no
   peripheral and costs less than 0.1 ms. hdr: the running image's header. */
static void jnl_boot(const uint8_t *hdr) {
  const uint32_t resetctl = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_RESETCTL);
  const uint32_t src = SysCtrlResetSourceGet();
  const uint32_t rtc = (uint32_t)(AONRTCCurrent64BitValueGet() >> 16);
  const uint32_t evf = HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS);
  const bool valid = jnl_valid();
  jnl_state = valid ? (src != SRC_POWER_ON ? JNL_VALID : JNL_VALID_POR) : (src != SRC_POWER_ON ? JNL_LOST : JNL_COLD);
  jnl_other = !valid && jnl.h.magic == JNL_MAGIC && jnl.h.magic_inv == ~JNL_MAGIC &&
              (jnl.h.layout != JNL_LAYOUT || jnl.h.size != (uint16_t)sizeof jnl);
  jnl_other_layout = jnl.h.layout;
  pm_last_prev = 0;
  if (valid) {
    jnl.h.prev_cause = jnl.h.cause;
    jnl.h.prev_up_s = jnl.h.up_s;
    jnl.h.cause = JNL_CAUSE_NONE;
    jnl.h.detail = 0;
    jnl.h.boot++;
    for (uint32_t i = 0; i < PM_RING; ++i) {
      const uint32_t s = jnl.ring[i].seq;
      if (s % PM_RING == i && pm_ok(s) && s > pm_last_prev) pm_last_prev = s;
    }
  } else {
    __builtin_memset(&jnl, 0, sizeof jnl);
    jnl.h.magic = JNL_MAGIC;
    jnl.h.magic_inv = ~JNL_MAGIC;
    jnl.h.layout = JNL_LAYOUT;
    jnl.h.size = (uint16_t)sizeof jnl;
    jnl.h.boot = 1;
  }
  pm_seq = pm_last_prev + 1u;
  jnl.h.fw_version = pimg_rd32(hdr + PIMG_OFF_FW_VERSION);
  jnl.h.up_s = 0;
  jnl.h.resetctl = resetctl;
  jnl.h.ctl1 = HWREG(AON_WUC_BASE + AON_WUC_O_CTL1);
  jnl.h.warmreset = HWREG(PRCM_BASE + PRCM_O_WARMRESET);
  jnl.h.pwrctl_boot = pwrctl_at_start;
  jnl.h.rtc_boot = rtc;
  jnl.h.evflags_boot = evf;
#if BOARD_TEST_RESETS
  test_reset_boot(src, valid, pimg_is_set(pimg_rd32(hdr + PIMG_OFF_PENDING)) &&
                              !pimg_is_set(pimg_rd32(hdr + PIMG_OFF_CONFIRMED)));
#endif
#if BOARD_TEST_CLOCKP_DROP
  drop_test_boot(src, valid);
#endif
#if BOARD_DCDC_RUNTIME
  dcdc_boot(DCDC_GATE_SRC(src, valid), valid);
#endif
  jnl_seal();
  pm_event(PM_K_BOOT, resetctl, rtc, jnl.h.boot | (uint32_t)jnl_state << 24);
#if BOARD_DCDC_RUNTIME
  dcdc_boot_ring();
#endif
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
   count, so sleeps of any length (60 s in sniff) need no feed. Whenever this code holds
   DISALLOW_STANDBY (the debug window after start, an AWAKE, power modes 0 and 1 for good) the
   sleep is spent in WFI or TI's idle mode, where the watchdog counts: it is split into chunks
   of at most BOARD_BOOT_AWAKE_CHUNK_US (ending at the end of the window or AWAKE), with a feed
   before each, so the longest watchdog-counted time without a feed is about 1 s plus one step.
   In mode 2 after the window a sleep is one piece in standby with no feed; one that stays in
   idle because a driver keeps a standby constraint is counted: if it lasts longer than the
   watchdog time-out, the watchdog resets the chip, which also ends the idle current drain. */
/* Bring-up log: sleeps longer than this are logged with their wake-up reason. With the
   contact input disarmed (sniff) the "sleep" line is printed at once (the wake time is
   absolute, so the line delays nothing); otherwise it is recorded like the wake-up, which
   is always recorded (event ring), so no line sits between a wake-up and its TX or RX. The
   10 Hz heartbeat sleeps get no line. */
#define LOG_SLEEP_MIN_US 2000000
/* A sleep must have this much time left for the recorded event lines to be printed. */
#define LOG_ROOM_US      30000

#if BOARD_TEST_CLOCKP_DROP
/* Fault injection (board.h): the compare of the ClockP timeout just started is moved 4 RTC units
   behind the counter, so it matches only when the RTC wraps (18 h), and its pending event is
   cleared: the signature of the hang (CH0CMP in the past, no event). The guard must rescue it
   within one period. In standby the power policy reprograms the compare for its own early
   wake-up, which would heal it: the test runs in the debug window (WFI). Once, in the boot
   drop_test_boot() armed; recorded as done in the journal first. */
static void clockp_drop(void) {
  dr_armed = false;
  if (jtag_pd_on()) {  /* a debugger connected since the start */
    jnl.h.test_state = 0;
    jnl_seal();
    LOG_EVENT(LOG_K_TEXT, DR_TEXT_JTAG, 0, 0);
    return;
  }
  jnl.h.test_state = 3;
  jnl_seal();
  const uintptr_t key = HwiP_disable();
  const uint32_t tick = HWREG(AON_RTC_BASE + AON_RTC_O_CH0CMP);
  const uint32_t v = AONRTCCurrentCompareValueGet() - 4u;
  AONRTCCompareValueSet(AON_RTC_CH0, v);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
  AONRTCEventClear(AON_RTC_CH0);
  HwiP_clearInterrupt(INT_AON_RTC_COMB);
  HwiP_restore(key);
  pm_event(PM_K_DROP, tick, v, 0u);
  LOG_EVENT(LOG_K_DROP, NULL, (uint32_t)(((uint64_t)(tick - v) * 1000u) >> 16), 0);
}
#endif

/* End of a sleep: the wake-up reason (1 timer, 2 contact) for the stats and the ring. */
static void sleep_end(uint32_t pm, uint32_t why, uint32_t chunks) {
  if (why == 1u) st.wake_t++;
  else st.wake_c++;
  pm_close(pm, AONRTCCurrentCompareValueGet(), why | chunks << 8, HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS));
}

static probe_ev_kind_t do_sleep(const probe_action_t *a) {
  rf_sleep();
  const int32_t planned = (int32_t)(a->wake_at_us - now_us());
  const uint32_t pm = pm_open(PM_K_SLEEP, planned > 0 ? (uint32_t)planned : 0u);
  uint32_t chunks = 0;
#if BOARD_UART_LOG
  const bool logged = planned > LOG_SLEEP_MIN_US;
  if (logged) {
    if (contact_armed) LOG_EVENT(LOG_K_SLEEP, NULL, (uint32_t)planned / 1000u, 0);
    else EVLOG(log_str("sleep "); log_dec((uint32_t)planned / 1000u); log_str(" ms"));
  }
#define SLEEP_RETURN(ev, why, n) \
  do { sleep_end(pm, (n), chunks); if (logged) LOG_EVENT(LOG_K_WAKE, (why), 0, 0); return (ev); } while (0)
#else
#define SLEEP_RETURN(ev, why, n) do { sleep_end(pm, (n), chunks); return (ev); } while (0)
#endif
  for (;;) {
    if (contact_armed && edge_pending) SLEEP_RETURN(PROBE_EV_CONTACT, "contact", 2u);
    boot_awake_poll();
    int32_t left = (int32_t)(a->wake_at_us - now_us());
    if (left <= 0) SLEEP_RETURN(PROBE_EV_WAKE, "timer", 1u);
    if (stby_held) {  /* standby not allowed: WFI or TI's idle mode, where the watchdog counts */
      wdt_kick();
      if (boot_awake) {  /* the chunk ends at the end of the window or AWAKE (one RTC read, as before) */
        const uint64_t n = now_us64();
        const uint64_t d = hold_end_us > n ? hold_end_us - n : 0u;
        const int32_t to_end = d > BOARD_BOOT_AWAKE_CHUNK_US ? (int32_t)BOARD_BOOT_AWAKE_CHUNK_US : (int32_t)d;
        if (left > to_end) left = to_end > 0 ? to_end : 1;
      }
      if (left > (int32_t)BOARD_BOOT_AWAKE_CHUNK_US) left = (int32_t)BOARD_BOOT_AWAKE_CHUNK_US;
    }
    timer_start((uint32_t)left);
    chunks++;
#if BOARD_TEST_CLOCKP_DROP
    if (dr_armed && left >= 20000 && uptime_s() >= 300u) clockp_drop();
#endif
    IDLE_WHILE(!clk_fired && !(contact_armed && edge_pending));
    ClockP_stop(clk);
  }
#undef SLEEP_RETURN
}

/* ---- Platform services for the core ------------------------------------------------------ */
static bool in_range(uint32_t addr, uint32_t len, uint32_t base, uint32_t size) {
  return addr >= base && len <= size && addr - base <= size - len;
}

/* Only the inactive slot may be erased. An erase (about 10 ms with interrupts masked) is the
   longest single operation in a step, and an OTA_DATA step may erase a sector and program:
   the watchdog is fed around it. */
static int plat_flash_erase(void *ctx, uint32_t addr) {
  DCDC_BEFORE_FLASH();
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
  DCDC_BEFORE_FLASH();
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
   reset; the log line below says when the domain is on so a missing banner is explained.
   The journal records the cause first (the core's reason: OTA, the station's RESET, a trial
   expiry, the planned end of a never-confirm trial, a closure cut by the trial reset). The
   planned trial reboots are system resets too: on the bench a pin reset must follow every
   DSLite session before a trial image runs (the boot line of a deferred or never-confirm trial
   warns when the domain is on), or the trial cap goes on only after a pin reset. */
static uint8_t jnl_cause_of(uint8_t why) {
  switch (why) {
    case PROBE_REBOOT_OTA: return JNL_CAUSE_OTA;
    case PROBE_REBOOT_RESET: return JNL_CAUSE_STATION_RESET;
    case PROBE_REBOOT_TRIAL: return JNL_CAUSE_TRIAL;
    case PROBE_REBOOT_TRIAL_END: return JNL_CAUSE_TRIAL_END;
    case PROBE_REBOOT_TRIAL_CUT: return JNL_CAUSE_TRIAL_CUT;
    default: return JNL_CAUSE_REBOOT;
  }
}
static void plat_reboot(void *ctx) {
  (void)ctx;
  const uint8_t why = probe_reboot_cause(&core);
  DCDC_BEFORE_REBOOT(why);  /* back to the LDO first (DC/DC controller) */
  jnl_planned_reset(jnl_cause_of(why), why);
#if BOARD_UART_LOG
  log_flush(false, NULL);  /* the reset follows: nothing recorded may be lost, no timing is left to keep */
#if BOARD_TRIAL_DEFER_S || BOARD_TRIAL_NEVER
  if (why == PROBE_REBOOT_TRIAL) EVLOG(log_kd("trial: expired at ", jnl.h.up_s); log_str(" s, not confirmed"));
  else if (why == PROBE_REBOOT_TRIAL_END) EVLOG(log_kd("trial: end at ", jnl.h.up_s); log_str(" s, never confirmed"));
  else if (why == PROBE_REBOOT_TRIAL_CUT)
    EVLOG(log_kd("trial: expired at ", APP_TRIAL_EXPIRE_S); log_kd(" s, a closure cut after ", BOARD_TRIAL_HOLD_S);
          log_kd(" s (now ", jnl.h.up_s); log_str(" s)"));
#endif
#endif
  LOG_MSG(jtag_pd_on() ? REBOOT_JTAG_TEXT : "reboot", 0);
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
  /* The receiver counts of the RX action that ended (do_radio()), for the RX quality counts. */
  const bool rx_end = kind == PROBE_EV_RX_FRAME || kind == PROBE_EV_RX_TIMEOUT;
  ev->rx_bad = rx_end ? ev_rx_bad : 0u;
  ev->rx_sync = rx_end ? ev_rx_sync : 0u;
  ev->rx_bad_rssi = rx_end ? ev_rx_bad_rssi : (int8_t)LINK_RSSI_NONE;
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
   A late tick costs at most one guard period. The period, 1.037 s, is no multiple of the
   100 ms heartbeat, so the guard does not keep meeting the same phase of the loop.
   Counting: the guard interrupt (priority level 6) runs below ClockP's RTC interrupt (level 4)
   but above the NoRTOS SWI that runs ClockP's work (PendSV, level 7), so a tick that is merely
   being serviced also reads as 0 ticks left. Only a compare more than CLOCKP_RESCUE_MIN (2 ms)
   behind the RTC counts as a rescue (a real stall); a nearer one is counted as "due". Both are
   posted (harmless: ClockP ignores an interrupt with nothing due) and recorded in the
   post-mortem ring with the RTC, the compare, the event flags (read before anything is
   cleared) and the interrupt control state (a pending PendSV tells a tick in service from a
   stall, e.g. after a 10 ms masked flash erase). */
#define CLOCKP_GUARD_PERIOD 67961u  /* RTC compare units (1/65536 s): 1.0370 s */
#define CLOCKP_RESCUE_MIN   131u    /* 2 ms */
static HwiP_Struct guard_hwi;
static volatile uint32_t clockp_rescues;  /* overdue ticks the guard has kicked (stats, debugger) */
static volatile uint32_t clockp_due;      /* guard calls that found a tick merely due */
static volatile uint32_t guard_calls;

static void clockp_guard_isr(uintptr_t arg) {
  (void)arg;
  const uint32_t evf = HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS);  /* evidence before any clear */
  const uint32_t cmp0 = HWREG(AON_RTC_BASE + AON_RTC_O_CH0CMP);
  const uint32_t now = AONRTCCurrentCompareValueGet();
  const uint32_t icsr = HWREG(NVIC_INT_CTRL);
  guard_calls++;
  AONRTCEventClear(AON_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);  /* the clear reaches AON before returning */
  if (ClockP_getTicksUntilInterrupt() != 0u) return;
  const int32_t overdue = (int32_t)(now - cmp0);
  if (overdue > (int32_t)CLOCKP_RESCUE_MIN) {
    const uint32_t n = ++clockp_rescues;
    pm_put(PM_K_RESCUE, (uint32_t)overdue, icsr, n, now, cmp0, evf, true);
    LOG_EVENT(LOG_K_RESCUE, NULL, (uint32_t)(((uint64_t)(uint32_t)overdue * 1000u) >> 16), 0);
  } else {
    const uint32_t n = ++clockp_due;
    pm_put(PM_K_DUE, overdue > 0 ? (uint32_t)overdue : 0u, icsr, n, now, cmp0, evf, true);
  }
  HwiP_post(INT_AON_RTC_COMB);
}

/* Boot race: the channel 2 configuration and the AON_PROG0 routing survive a warm reset, and
   until they are set again AON_PROG0 carries the reset default (the JTAG event) or the previous
   boot's channel 2 with a stale event flag, and its NVIC pending bit may have latched since the
   reset. So the interrupt is constructed disabled, channel 2 and the routing are set up, the
   pending bit is cleared, and only then are the channel and the interrupt enabled (each write
   to the channel control reaches AON before the next step). */
static void clockp_guard_start(void) {
  AONRTCChannelDisable(AON_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
  AONRTCModeCh2Set(AON_RTC_MODE_CH2_CONTINUOUS);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
  AONRTCIncValueCh2Set(CLOCKP_GUARD_PERIOD);
  AONRTCCompareValueSet(AON_RTC_CH2, AONRTCCurrentCompareValueGet() + CLOCKP_GUARD_PERIOD);
  AONRTCEventClear(AON_RTC_CH2);
  AONEventMcuSet(AON_EVENT_MCU_EVENT0, AON_EVENT_RTC_CH2);
  AONEventMcuWakeUpSet(AON_EVENT_MCU_WU2, AON_EVENT_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
  HwiP_Params hp;
  HwiP_Params_init(&hp);
  hp.priority = (uint32_t)~0;  /* the NoRTOS HwiP makes it level 6: below the RTC interrupt (level 4) */
  hp.enableInt = false;
  HwiP_construct(&guard_hwi, INT_AON_PROG0, clockp_guard_isr, &hp);
  HwiP_clearInterrupt(INT_AON_PROG0);  /* pending latched before the routing */
  AONRTCChannelEnable(AON_RTC_CH2);
  (void)HWREG(AON_RTC_BASE + AON_RTC_O_SYNC);
  HwiP_enableInterrupt(INT_AON_PROG0);
}

static void platform_init(void) {
  Power_registerNotify(&pm_nobj, PowerCC26XX_ENTERING_STANDBY | PowerCC26XX_AWAKE_STANDBY, pm_notify, 0);
  pins = PIN_open(&pin_state, pin_list);
  if (!pins) fail_reset(2u);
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
  if (!rf) fail_reset(3u);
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
        if (BOARD_TEST_RESET_REASON && reset_reason != SysCtrlResetSourceGet()) log_str(" (injected)");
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
#if BOARD_TRIAL_DEFER_S || BOARD_TRIAL_NEVER
static bool noted_trial;  /* a deferred trial still unconfirmed (set at the start) */
#endif
#if BOARD_BOOT_HELLO_S
static bool noted_hello;  /* the boot HELLO phase runs */
#endif
#if BOARD_RX_DIAG
/* Link event lines (LOG_K_LINK, aux 0 lost, 1 up; value = the link_ev slot), from the core's RX
   quality counts after every step: "lost" when the probe sniffed on its own (an unanswered
   check-in, probe_rxq()->losses), "up" when it linked. Two slots: printed within a sleep. The
   counts are those since the last stats snapshot (rq_last, also the base of the stats lines).
   "down" is measured on the 64-bit RTC from the loss record (so it has no reach limit), once. */
typedef struct {
  uint32_t ms;                /* lost: age of the last reply; up: time to the first reply (last_gap_us) */
  uint32_t down_s;            /* up: since the loss record not yet used by an "up" (down_known) */
  uint16_t down_ms;
  bool down_known;
  int8_t rssi;                /* the last station frame for this probe */
  uint16_t win, ok, bad, sil;
} link_ev_t;
static link_ev_t link_ev[2];
static uint8_t link_ev_next;
static uint64_t link_lost_rtc;
static bool link_lost_seen;
static uint8_t noted_losses;
static bool noted_up;
static struct { uint16_t win, ok, bad, silent; uint8_t losses, checkins, links; } rq_last;  /* totals at the last snapshot */
static void link_note(uint32_t now, bool up) {
  const probe_rxq_t *q = probe_rxq(&core);
  const uint64_t rtc = AONRTCCurrent64BitValueGet();
  const uint8_t slot = link_ev_next;
  link_ev_t *e = &link_ev[slot];
  link_ev_next ^= 1u;
  e->rssi = probe_last_rssi(&core);
  e->win = (uint16_t)(q->win - rq_last.win); e->ok = (uint16_t)(q->ok - rq_last.ok);
  e->bad = (uint16_t)(q->bad - rq_last.bad); e->sil = (uint16_t)(q->silent - rq_last.silent);
  if (up) {
    e->ms = q->last_gap_us / 1000u;
    e->down_known = link_lost_seen;
    if (link_lost_seen) {
      const uint64_t d = rtc - link_lost_rtc;
      e->down_s = (uint32_t)(d >> 32);
      e->down_ms = (uint16_t)((((uint64_t)(uint32_t)d) * 1000u) >> 32);
    }
    link_lost_seen = false;  /* one "down" per loss: a later link without a new loss record (after a
                                SLEEP, or an AWAKE that ended unlinked) prints "-" */
  } else {
    const int32_t age = (int32_t)(now - q->last_ok_us);
    e->ms = age > 0 ? (uint32_t)age / 1000u : 0u;
    link_lost_rtc = rtc;
    link_lost_seen = true;
  }
  log_push_at(rtc, LOG_K_LINK, NULL, slot, 0u, up ? 1u : 0u);
}
static void log_link_rssi(int8_t v) { if (v == RSSI_NONE) log_str("none"); else log_sd(v); }
/* "link lost: no reply <s.mmm> s, rssi <dBm|none>, win <n> ok <n> bad <n> sil <n>"
   "link up: down <s.mmm|-> s, first reply <s.mmm> s, rssi <dBm>, win <n> ok <n> bad <n> sil <n>" */
static void log_link(const log_rec_t *r) {
  const link_ev_t *e = &link_ev[r->value & 1u];
  if (r->aux) {
    log_str("link up: down ");
    if (e->down_known) log_sms(e->down_s, e->down_ms);
    else log_str("-");
    log_str(" s, first reply ");
  } else {
    log_str("link lost: no reply ");
  }
  log_sms(e->ms / 1000u, e->ms % 1000u);
  log_str(" s, rssi "); log_link_rssi(e->rssi);
  log_kd(", win ", e->win); log_kd(" ok ", e->ok); log_kd(" bad ", e->bad); log_kd(" sil ", e->sil);
}
#endif
static void log_note_mode(uint32_t now) {
#if BOARD_RX_DIAG
  if (probe_rxq(&core)->losses != noted_losses) {
    noted_losses = probe_rxq(&core)->losses;
    link_note(now, false);
  }
  const bool up = probe_linked(&core);
  if (up && !noted_up) link_note(now, true);
  noted_up = up;
#else
  (void)now;
#endif
#if BOARD_TRIAL_DEFER_S || BOARD_TRIAL_NEVER
  if (noted_trial && !probe_trial(&core)) {  /* the deferred confirmation was written */
    noted_trial = false;
    log_push(LOG_K_TRIAL, NULL, 0u, 0);
  }
#endif
#if BOARD_BOOT_HELLO_S
  if (probe_boot_hello(&core) != noted_hello) {
    noted_hello = !noted_hello;
    log_push(LOG_K_HELLO, NULL, noted_hello ? HELLO_LOG_START : probe_linked(&core) ? HELLO_LOG_LINKED
                                : probe_mode(&core) == PROBE_MODE_SNIFF ? HELLO_LOG_SLEEP : HELLO_LOG_OVER, 0);
  }
#endif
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

/* Journal, reset diagnostics and post-mortem ring at the start (after the debug window line). */
static const char *jnl_state_name(uint32_t s) {
  static const char *const names[] = {"cold", "lost", "valid", "valid-por"};
  return s < sizeof names / sizeof names[0] ? names[s] : "?";
}
static const char *jnl_cause_name(uint32_t c) {
  static const char *const names[JNL_CAUSE_COUNT] = {"none", "ota", "station-reset", "trial-expiry", "init-fail",
                                                     "wdt-test", "test", "reboot", "trial-end", "trial-cut",
                                                     "dcdc-stuck"};
  return c < JNL_CAUSE_COUNT ? names[c] : "?";
}
/* DC/DC close reasons (DCDC_OFF_*) and failure reasons (DCDC_REF_*), also for the ring records an image
   with the controller left in the journal. */
static const char *dcdc_why_name(uint32_t w) {
  static const char *const names[] = {"?", "lease", "link", "sniff", "vdds", "rf", "ota", "flash", "reboot", "trial",
                                      "readback", "unexpected", "lost", "stuck", "station"};
  return w < sizeof names / sizeof names[0] ? names[w] : "?";
}
static const char *dcdc_ref_name(uint32_t r) {
  static const char *const names[] = {"?", "src", "lost", "open", "pwrctl", "vdds", "rf", "readback", "unexpected", "stuck"};
  return r < sizeof names / sizeof names[0] ? names[r] : "?";
}
/* State and boot count; for a valid journal the previous boot's planned cause and uptime (the
   last minute written if no planned reset recorded it), and what the reset source says. */
static void log_journal(uint32_t src) {
  log_str("journal: "); log_str(jnl_state_name(jnl_state)); log_kd(" boot=", jnl.h.boot);
  if (jnl_state == JNL_VALID || jnl_state == JNL_VALID_POR) {
    const uint8_t pc = jnl.h.prev_cause;
    log_str(" prev_cause="); log_str(jnl_cause_name(pc));
    log_kd(pc ? " prev_up=" : " prev_up>=", jnl.h.prev_up_s);
    if (pc == JNL_CAUSE_NONE) {
      if (src == SRC_SYSRESET) log_str(" (unplanned: fault handler or debugger)");
      else if (src != SRC_POWER_ON) log_str(" (unplanned)");
    } else if (src != (pc == JNL_CAUSE_WDT_TEST ? SRC_PIN : SRC_SYSRESET)) {
      log_kd(" (planned reset did not complete: src ", src); log_str(")");
    }
  } else if (jnl_other) {
    log_kd(" (other layout ", jnl_other_layout); log_str(")");
  }
}
static void log_evf2(const pm_rec_t *r) {  /* event flags at the open / at the close */
  log_kd(" evf=", r->evf & 7u);
  if (r->evf & PM_EVF_CLOSED) log_kd("/", (r->evf >> 4) & 7u);
  else log_str("/-");
}
static void log_pwr_vdds(const pm_rec_t *r) { log_kv(" pwr=0x", r->pwr, 2); log_kd(" vdds=", (uint32_t)r->vdds * 1000u / 64u); }
/* One post-mortem record (times as seconds.milliseconds of the RTC of its boot). */
static void log_pm(const pm_rec_t *r) {
  const bool closed = (r->evf & PM_EVF_CLOSED) != 0;
  log_kd("pm ", r->seq);
  switch (r->kind) {
    case PM_K_BOOT:
      log_str(" boot t="); log_t16(r->rtc); log_kv(" resetctl=0x", r->a, 8); log_str(" rtc_start="); log_t16(r->b);
      log_kd(" boot=", r->c & 0xFFFFFFu); log_str(" jnl="); log_str(jnl_state_name(r->c >> 24));
      break;
    case PM_K_SLEEP:
      log_str(" sleep t="); log_t16(r->rtc); log_kd(" plan=", r->a / 1000u); log_str(" end=");
      if (closed) { log_t16(r->b); log_str((r->c & 0xFFu) == 2u ? " contact" : " timer"); log_kd(" chunks=", r->c >> 8); }
      else log_str("open");
      log_str(" cmp="); log_t16(r->ch0cmp); log_evf2(r); log_pwr_vdds(r);
      break;
    case PM_K_STBY:
      log_str(" stby t="); log_t16(r->rtc); log_str(" cmp="); log_t16(r->ch0cmp); log_kv(" wusel=0x", r->a, 8);
      log_str(" out=");
      if (!closed) log_str("open");
      else if (r->b == PM_ABORTED) log_str("aborted");
      else log_t16(r->b);
      log_evf2(r); log_kv(" rech=0x", r->c, 8); log_pwr_vdds(r);
      break;
    case PM_K_RESCUE:
      log_str(" rescue t="); log_t16(r->rtc); log_str(" cmp="); log_t16(r->ch0cmp);
      log_kd(" overdue=", (uint32_t)(((uint64_t)r->a * 1000u) >> 16)); log_kd(" evf=", r->evf & 7u);
      log_kv(" icsr=0x", r->b, 8); log_kd(" n=", r->c);
      break;
    case PM_K_DUE:
      log_str(" due t="); log_t16(r->rtc); log_str(" cmp="); log_t16(r->ch0cmp);
      log_kd(" overdue=", (uint32_t)(((uint64_t)r->a * 1000000u) >> 16)); log_kd("us evf=", r->evf & 7u);
      log_kv(" icsr=0x", r->b, 8);
      break;
    case PM_K_RESET:
      log_str(" reset t="); log_t16(r->rtc); log_str(" cause="); log_str(jnl_cause_name(r->a));
      log_kd(" detail=", r->b); log_kd(" up=", r->c);
      break;
    case PM_K_DROP:
      log_str(" drop t="); log_t16(r->rtc); log_str(" tick="); log_t16(r->a); log_str(" cmp="); log_t16(r->b);
      break;
    case PM_K_DCDC: {  /* DC/DC controller: see DCE_* */
      const uint32_t ev = r->a & 0xFFu, why = (r->a >> 8) & 0xFFu;
      log_str(" dcdc t="); log_t16(r->rtc);
      if (ev == DCE_REFUSED || ev == DCE_REFUSED_REC) {
        log_str(ev == DCE_REFUSED ? " refused reason=" : " refused record="); log_str(dcdc_ref_name(why));
        log_kd(" src=", (r->a >> 16) & 0xFFu);
      } else {
        if (ev == DCE_ON) log_str(" on");
        else if (ev == DCE_OFF) { log_str(" off reason="); log_str(dcdc_why_name(why)); }
        else if (ev == DCE_UNEXPECTED) log_str(" unexpected");
        else log_kd(" event ", ev);
        log_kv(" pwrctl=0x", r->b, 8);
      }
      log_kd(" up=", r->c & ~DCE_DRY);
      if (r->c & DCE_DRY) log_str(" dry");
      break;
    }
    default: log_kd(" kind ", r->kind); break;
  }
}
/* The records written before this boot, oldest first (a valid journal only). */
static void log_post_mortem(void) {
  uint32_t n = 0, first = 0, last = 0;
  if (jnl_state == JNL_VALID || jnl_state == JNL_VALID_POR) {
    for (uint32_t s = pm_last_prev > PM_RING ? pm_last_prev - PM_RING + 1u : 1u; s && s <= pm_last_prev; ++s) {
      if (!pm_ok(s)) continue;
      if (!n) first = s;
      last = s;
      n++;
    }
  }
  if (!n) {
    EVLOG(log_str("post-mortem: none (journal "); log_str(jnl_state_name(jnl_state)); log_str(")"));
    return;
  }
  EVLOG(log_kd("post-mortem: ", n); log_kd(" records, seq ", first); log_kd("..", last));
  for (uint32_t s = first; s && s <= last; ++s)
    if (pm_ok(s)) EVLOG(log_pm(&jnl.ring[s % PM_RING]));
}
#if BOARD_TEST_RESETS
#define TR_TEXT_JTAG "test resets: skipped and disarmed (JTAG power domain on: debugger session since power-on)"
static void log_test_resets(void) {
  switch (tr_msg) {
    case TR_ARMED:
      log_str("test resets: armed (power-on, cold journal): test 1 (watchdog) at 60 s of the next boot that is not a power-on");
      break;
    case TR_DISARMED_POR: log_str("test resets: disarmed (power-on with a valid journal)"); break;
    case TR_LOST:
      log_kd("test resets: disarmed (journal lost on reset source ", tr_src); log_str(") until the next power-on");
      break;
    case TR_SKIP_JTAG: log_str(TR_TEXT_JTAG); break;
    case TR_SKIP_TRIAL: log_str("test resets: skipped and disarmed (trial image)"); break;
    case TR_TEST: log_kd("test resets: test ", tr_k); log_str(" at 60 s"); break;
    case TR_DONE: log_kd("test resets: done (", jnl.h.test_count); log_str(" test resets since the power-on)"); break;
    default: log_str("test resets: disarmed until a power-on with a cold journal"); break;
  }
}
#endif
#if BOARD_TEST_CLOCKP_DROP
static void log_drop_test(void) {
  switch (dr_msg) {
    case DR_ARMED: log_str("clockp drop: armed (power-on, cold journal): one ClockP event dropped at 300 s of this boot"); break;
    case DR_DISARMED_POR: log_str("clockp drop: disarmed (power-on with a valid journal)"); break;
    case DR_LOST:
      log_kd("clockp drop: disarmed (journal lost on reset source ", dr_src); log_str(") until the next power-on");
      break;
    case DR_SKIP_JTAG: log_str(DR_TEXT_JTAG); break;
    case DR_DONE: log_str("clockp drop: done (dropped since the power-on), not repeated before a power-on with a cold journal"); break;
    default: log_str("clockp drop: disarmed until a power-on with a cold journal"); break;
  }
}
#endif
#if BOARD_DCDC_RUNTIME
/* DC/DC controller lines: at the start (log_dcdc_boot(), printed at once after "opts:") and at run time
   (LOG_K_DCDC records, printed at the next sleeps with the time of the event). */
static void log_dcdc_attempt(uint32_t d0) {  /* "boot 7 at 180 s" of an attempt record */
  log_kd("boot ", (d0 >> 8) & 0xFFu); log_kd(" at ", d0 >> 16); log_str(" s");
}
static void log_dcdc_src(uint32_t src) { log_kd("reset src ", src); log_str(" "); log_str(reset_name(src)); }
/* The reason of a failure record, as the refusal line names it. */
static void log_dcdc_ref(uint32_t rec) {
  switch (rec & 0xFu) {
    case DCDC_REF_SRC: log_dcdc_src((rec >> 4) & 0xFu); break;
    case DCDC_REF_LOST: log_str("journal lost"); break;
    case DCDC_REF_OPEN: log_str("open attempt"); break;
    case DCDC_REF_PWRCTL: log_str("DC/DC bits set at start"); break;
    default: log_str(dcdc_ref_name(rec & 0xFu)); break;
  }
}
static void log_dcdc_gate(void) {
  const uint32_t a = dcdc_att0;
  if (dcdc_st != DCDC_ST_REFUSED) {
    if (jnl_state == JNL_COLD) { log_str("dcdc: allowed (power-on, cold journal)"); return; }
    log_str("dcdc: allowed ("); log_dcdc_src(dcdc_src);
    log_str(", journal valid, no open attempt, no failure record; last attempt: ");
    if ((a & DCDC_ATT_M) == DCDC_ATT_NONE) {
      log_str("none");
    } else {
      log_dcdc_attempt(a);
      if ((a & DCDC_ATT_M) == DCDC_ATT_CLOSED) { log_str(", closed: "); log_str(dcdc_why_name((a >> 4) & 0xFu)); }
      else log_str(", broken (reset while on)");
      if (a & DCDC_ATT_DRY) log_str(" (dry run)");
    }
    log_str(")");
    return;
  }
  log_str("dcdc: refused (");
  switch (dcdc_ref) {
    case DCDC_REF_SRC: log_dcdc_src(dcdc_src); break;
    case DCDC_REF_LOST:
      log_str("journal lost");
      if (jnl_other) log_kd(": other layout ", jnl_other_layout);
      log_kd(", reset src ", dcdc_src);
      break;
    case DCDC_REF_OPEN: log_str("open attempt from "); log_dcdc_attempt(a); log_str(": reset while on"); break;
    case DCDC_REF_PWRCTL: log_kv("DC/DC bits set at start: pwrctl_boot=0x", pwrctl_at_start, 8); break;
    default: log_kd("failure record from boot ", (dcdc_rec0 >> 8) & 0xFFu); log_str(": "); log_dcdc_ref(dcdc_rec0); break;
  }
  if ((dcdc_ref == DCDC_REF_SRC || dcdc_ref == DCDC_REF_LOST) && (a & DCDC_ATT_M) == DCDC_ATT_OPEN) {
    log_str("; open attempt from "); log_dcdc_attempt(a);
  }
  log_str("): LDO until a power-on or a reflash");
}
#if BOARD_TEST_RESET_REASON
static void log_dcdc_test(void) {
  switch (dt_msg) {
    case DT_ARMED:
      log_str("dcdc test: armed (power-on, cold journal): reset reasons 2, 3, 4, 5 injected at the next 4 boots that are "
              "not a power-on");
      break;
    case DT_DISARMED_POR: log_str("dcdc test: disarmed (power-on with a valid journal)"); break;
    case DT_LOST: log_kd("dcdc test: disarmed (journal lost on reset source ", dt_real); log_str(") until the next power-on"); break;
    case DT_INJECTED:
      log_str("dcdc test: "); log_dcdc_src(dcdc_src); log_kd(" injected (real src ", dt_real);
      log_kd("), ", jnl.h.test_count); log_str(" of 4");
      break;
    case DT_DONE: log_str("dcdc test: done (4 reasons injected since the power-on)"); break;
    default: log_str("dcdc test: disarmed until a power-on with a cold journal"); break;
  }
}
#endif
static void log_dcdc_boot(void) {
#if BOARD_DCDC_REMOTE
  EVLOG(log_kd("dcdc: runtime=", BOARD_DCDC_RUNTIME);
        log_str(BOARD_DCDC_RUNTIME == 1 ? " remote dry run (sets no PWRCTL bit)" : " remote (station-commanded)");
        log_kd(", earliest at ", (uint32_t)BOARD_DCDC_AT_S); log_str(" s, lease cap ");
        if (BOARD_DCDC_LEASE_S) { log_dec((uint32_t)BOARD_DCDC_LEASE_S); log_str(" s"); } else log_str("none");
        log_kd(", keep_in_sniff allowed=", BOARD_DCDC_KEEP_IN_SNIFF); log_kd(", vdds_min=", DCDC_VDDS_MIN_MV); log_str(" mV"));
#else
  EVLOG(log_kd("dcdc: runtime=", BOARD_DCDC_RUNTIME); log_str(BOARD_DCDC_RUNTIME == 1 ? " dry run (sets no PWRCTL bit)" : "");
        log_kd(", enable at ", (uint32_t)BOARD_DCDC_AT_S); log_str(" s, lease ");
        if (BOARD_DCDC_LEASE_S) { log_dec((uint32_t)BOARD_DCDC_LEASE_S); log_str(" s"); } else log_str("none");
        log_kd(", keep_in_sniff=", BOARD_DCDC_KEEP_IN_SNIFF); log_kd(", vdds_min=", DCDC_VDDS_MIN_MV); log_str(" mV"));
#endif
#if BOARD_TEST_RESET_REASON
  EVLOG(log_dcdc_test());
#endif
  if (dcdc_rec_cleared) {
    EVLOG(log_kd("dcdc: failure record cleared (written by another image at boot ", (dcdc_rec0 >> 8) & 0xFFu); log_str(")"));
  }
  EVLOG(log_dcdc_gate());
}
#if BOARD_DCDC_REMOTE
static void log_dcdc_lease(const char *k, uint32_t s) {
  log_str(k);
  if (s) { log_dec(s); log_str(" s"); } else log_str("none");
}
/* A wait reason (LINK_DCW_*) with its number, as the busy lines name it. */
static void log_dcdc_wait(uint32_t w, uint32_t ctx) {
  switch (w) {
    case LINK_DCW_UPTIME: log_kd("uptime ", ctx); log_kd(" s < ", (uint32_t)BOARD_DCDC_AT_S); log_str(" s"); break;
    case LINK_DCW_TRIAL: log_str("trial image"); break;
    case LINK_DCW_VDDS: log_kd("vdds ", ctx); log_kd(" mV < ", DCDC_VDDS_MIN_MV); log_str(" mV"); break;
    case LINK_DCW_MODE: log_str("mode "); log_str(mode_name((probe_mode_t)ctx)); break;
    case LINK_DCW_REBOOT: log_str("reboot pending"); break;
    case LINK_DCW_OTA: log_str("OTA"); break;
    case LINK_DCW_GAP:
      log_dec(ctx); log_kd(" s after the last switch, ", DCDC_SWITCH_GAP_US / 1000000u); log_str(" s apart");
      break;
    case LINK_DCW_AWAKE:
      log_kd("stay-awake end ", ctx); log_kd(" s away, ", DCDC_SWITCH_GAP_US / 1000000u); log_str(" s apart");
      break;
    default: log_kd("reason ", w); break;
  }
}
/* "dcdc: station on id=17 lease none keep_in_sniff=0: accepted", "...: busy (...)", "dcdc: station off id=18: was
   on" (DL_DIR, see plat_dcdc()). */
static void log_dcdc_dir(uint32_t v, uint32_t v2) {
  const uint32_t id = v & 0xFFu, mode = (v >> 8) & 0xFFu, res = (v >> 16) & 0xFFu, det = v >> 24;
  if (mode == LINK_DCDC_MODE_LDO) {
    log_kd("dcdc: station off id=", id);
    log_str(v2 == 1u ? ": was on" : v2 == 2u ? ": was pending" : ": already off");
    return;
  }
  if (mode > LINK_DCDC_MODE_ACTIVE) {
    log_kd("dcdc: station id=", id); log_kd(": range (mode ", mode); log_str("; 0 off, 1 on)");
    return;
  }
  log_kd("dcdc: station on id=", id);
  switch (res) {
    case LINK_DR_ACCEPTED:
      if (v2 & (1u << 17)) {
        log_str(v2 & (1u << 18) ? ": already pending (request " : ": already on (attempt ");
        log_dec(v2 >> 24); log_str(")");
        log_dcdc_lease(", lease ", v2 & 0xFFFFu);
        if (v2 & 0xFFFFu) log_str(" from now");
      } else {
        log_dcdc_lease(" lease ", v2 & 0xFFFFu); log_kd(" keep_in_sniff=", (v2 >> 16) & 1u); log_str(": accepted");
      }
      break;
    case LINK_DR_BUSY: log_str(": busy ("); log_dcdc_wait(det, v2); log_str(")"); break;
    case LINK_DR_REFUSED:
      log_str(": refused (");
      if (dcdc_by_rec) { log_kd("failure record from boot ", (dcdc_rec0 >> 8) & 0xFFu); log_str(": "); log_dcdc_ref(dcdc_rec0); }
      else if (dcdc_failed) { log_str("failed in this boot: "); log_str(dcdc_ref_name(det)); }
      else { log_str("at boot: "); log_dcdc_ref(det | (dcdc_src & 0xFu) << 4); }
      log_str(")");
      break;
    case LINK_DR_RANGE:
      if (det == 1u) { log_kd(": range (lease ", v2); log_kd(" s > ", LINK_DCDC_LEASE_MAX_S); log_str(")"); }
      else { log_kv(": range (flags 0x", v2, 2); log_str(")"); }
      break;
    case LINK_DR_FORMAT: log_kd(": format (", v2); log_kd(" argument bytes, ", LINK_DCDC_ARGS); log_str(" needed)"); break;
    default: log_str(": unsupported (keep_in_sniff not allowed by this build)"); break;
  }
}
#endif
/* "dcdc: waiting: ...", "dcdc: on ..." / "dcdc: would enable ...", "dcdc: off ..." / "dcdc: would revert ...",
   "dcdc: unexpected ..."; station-commanded: "dcdc: station ...". */
static void log_dcdc_rec(const log_rec_t *r) {
  switch (r->aux) {
    case DL_WAIT:
      log_str("dcdc: waiting: ");
      switch (r->value) {
        case DW_REPLY: log_kd("no station reply for ", DCDC_REPLY_MAX_US / 1000000u); log_str(" s"); break;
        case DW_VDDS: log_kd("vdds ", r->value2); log_kd(" mV < ", DCDC_VDDS_MIN_MV); log_str(" mV"); break;
        case DW_TRIAL: log_str("trial image, confirmation pending or under 10 s ago"); break;
        case DW_MODE: log_str("mode "); log_str(mode_name((probe_mode_t)r->value2)); break;
        default: log_str("reboot pending"); break;
      }
      break;
    case DL_ON: {
#if BOARD_DCDC_REMOTE
      const uint32_t at = r->value2 & 0xFFFFFFu;
#else
      const uint32_t at = r->value2;
#endif
#if BOARD_DCDC_RUNTIME == 1
      log_kd("dcdc: would enable at ", at); log_kd(" s (dry run): up ", at);
      log_kd(" >= ", (uint32_t)BOARD_DCDC_AT_S); log_kd(" s, reply ", dcdc_on_reply_ms); log_kd(" ms ago, vdds ", dcdc_on_mv);
      log_str(dcdc_on_never ? " mV, never-confirm trial" : " mV, image confirmed");
      log_str(", no OTA, no reboot pending, radio idle");
#else
      log_kv("dcdc: on pwrctl=0x", r->value, 8); log_kd(" at ", at); log_kd(" s: reply ", dcdc_on_reply_ms);
      log_kd(" ms ago, vdds ", dcdc_on_mv); log_str(dcdc_on_never ? " mV, never-confirm trial" : " mV, image confirmed");
#endif
#if BOARD_DCDC_REMOTE
      log_kd(", station id ", r->value2 >> 24); log_dcdc_lease(", lease ", dcdc_lease_us() / 1000000u);
#endif
      break;
    }
    case DL_OFF: {
      const uint8_t why = (uint8_t)(r->value2 >> 24);
#if BOARD_DCDC_REMOTE
      const char *const after = dcdc_fail_ref(why) ? ", failure record written, refused for this boot"
                                                   : ", LDO until the next station request";
#endif
#if BOARD_DCDC_RUNTIME == 1
      log_str("dcdc: would revert reason="); log_str(dcdc_why_name(why)); log_kd(" after ", r->value2 & 0xFFFFFFu);
      log_str(" s (dry run)");
#if BOARD_DCDC_REMOTE
      log_str(after);
#else
      if (dcdc_fail_ref(why)) log_str(", failure record written");
#endif
#else
      log_str("dcdc: off reason="); log_str(dcdc_why_name(why)); log_kv(" pwrctl=0x", r->value, 8);
      log_kd(" after ", r->value2 & 0xFFFFFFu); log_str(" s");
#if BOARD_DCDC_REMOTE
      if (why == DCDC_OFF_LOST) log_str(" (DCDC_ACTIVE cleared outside the controller)");
      log_str(after);
#else
      log_str(why == DCDC_OFF_LOST ? " (DCDC_ACTIVE cleared outside the controller)"
              : dcdc_fail_ref(why) ? ", failure record written" : ", LDO until the next boot");
#endif
#endif
      break;
    }
#if BOARD_DCDC_REMOTE
    case DL_DIR: log_dcdc_dir(r->value, r->value2); break;
    case DL_LAPSE:  /* value: the request's id; value2: the wait reason then | its number << 8 */
      log_kd("dcdc: station on id=", r->value); log_kd(": lapsed (no quiet reply step in ", DCDC_REQ_MAX_US / 1000000u);
      log_str(" s");
      if (r->value2 & 0xFFu) {
        log_str(": ");
        if ((r->value2 & 0xFFu) == LINK_DCW_VDDS) { log_kd("vdds ", r->value2 >> 8); log_str(" mV"); }
        else log_dcdc_wait(r->value2 & 0xFFu, r->value2 >> 8);
      }
      log_str(")");
      break;
    case DL_CANCEL:
      log_kd("dcdc: station on id=", r->value); log_str(r->value2 ? ": cancelled (reboot)" : ": cancelled (flash write)");
      break;
#endif
    default: {  /* value2: 0 off, 1 on, 2 dry | the DC/DC bits still set after the clear << 8 */
      const uint32_t s = r->value2 & 0xFFu;
      log_kv("dcdc: unexpected pwrctl=0x", r->value, 8);
      log_str(s == 1u ? " (state on" : s == 2u ? " (state dry" : " (state off");
      log_str(r->value2 >> 8 ? "): not cleared" : "): cleared");
      log_str(", failure record written");
      break;
    }
  }
}
#endif
/* After the existing banner lines: the raw reset registers, PWRCTL and the JTAG power domain,
   the journal, the build options that matter on the bench, then the post-mortem ring. "mode" is
   the power mode after the window (BOARD_POWER_MODE), "trial" the trial confirmation (0 = at the
   first station reply, T = from T s, never/E = never, planned reset at E s), "hello" the boot
   HELLO phase in s (printed only when on). A trial image of a deferred or never-confirm build
   says when it expires, and warns when the JTAG power domain is on: its planned reboot is a
   system reset, which then stops in the boot ROM until a pin reset. */
static void log_boot_diag(void) {
  const uint32_t src = SysCtrlResetSourceGet();
  EVLOG(log_kd("reset: src=", src); log_kv(" resetctl=0x", jnl.h.resetctl, 8); log_kv(" ctl1=0x", jnl.h.ctl1, 8);
        log_kv(" warmreset=0x", jnl.h.warmreset, 8); log_str(" rtc_start="); log_t16(jnl.h.rtc_boot));
  EVLOG(log_kv("power: pwrctl_boot=0x", jnl.h.pwrctl_boot, 8);
        log_kv(" pwrctl=0x", HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL), 8);
        log_str(jtag_pd_on() ? " jtag_pd=1" : " jtag_pd=0");
        log_str(jnl.h.pwrctl_boot & (AON_SYSCTL_PWRCTL_DCDC_ACTIVE | AON_SYSCTL_PWRCTL_DCDC_EN) ? " (DC/DC bits cleared)" : ""));
  EVLOG(log_journal(src));
  EVLOG(log_kd("opts: window=", (uint32_t)BOARD_BOOT_AWAKE_MS); log_kd(" mode=", BOARD_POWER_MODE);
        log_kd(" sim=", BOARD_CONTACT_SIM); log_kd(" dcdc=", BOARD_DCDC); log_kd("/", BOARD_DCDC_RUNTIME);
        if (BOARD_DCDC_REMOTE) log_str(" dcdc_remote=1");
        if (BOARD_TRIAL_NEVER) log_kd(" trial=never/", (uint32_t)BOARD_TRIAL_NEVER_S);
        else log_kd(" trial=", (uint32_t)BOARD_TRIAL_DEFER_S);
        if (BOARD_BOOT_HELLO_S) log_kd(" hello=", (uint32_t)BOARD_BOOT_HELLO_S);
        log_kd(" test_resets=", BOARD_TEST_RESETS);
        log_kd(" clockp_drop=", BOARD_TEST_CLOCKP_DROP); log_kd(" jtag_pd_off=", BOARD_JTAG_PD_OFF);
        log_kd(" guard_ms=", CLOCKP_GUARD_PERIOD * 1000u >> 16));
#if BOARD_DCDC_RUNTIME
  log_dcdc_boot();
#endif
#if BOARD_TRIAL_DEFER_S || BOARD_TRIAL_NEVER
  noted_trial = probe_trial(&core);
  if (noted_trial) {
    if (BOARD_TRIAL_NEVER) EVLOG(log_kd("trial: expire at ", APP_TRIAL_EXPIRE_S); log_str(" s (never confirmed)"));
    else EVLOG(log_kd("trial: expire at ", APP_TRIAL_EXPIRE_S); log_kd(" s unless confirmed (from ", (uint32_t)BOARD_TRIAL_DEFER_S);
               log_str(" s, at a station reply)"));
    if (jtag_pd_on())
      EVLOG(log_str("trial: JTAG power domain on (debugger session since the last pin reset): the planned reboot stops in "
                    "the boot ROM until a pin reset"));
  }
#endif
#if BOARD_TEST_RESETS
  EVLOG(log_test_resets());
#endif
#if BOARD_TEST_CLOCKP_DROP
  EVLOG(log_drop_test());
#endif
  log_post_mortem();
}

/* Stats lines (every 60 s): a snapshot of the counters, printed as LOG_STATS_LINES event lines
   of at most 62 characters (64 with the line end, about 5.6 ms), so a touch waits for at most
   one of them. The counts are per interval: what each total of `st` grew by since the previous
   stats lines (about a minute; a skipped snapshot folds into the next one), so the lines do not
   grow however long the probe runs; the totals stay in `st` for a RAM read-out. rescue (at most
   one per guard period) and skip are totals since the start; stby_max, fs_max and vdds_min (with
   the idle reading at the snapshot) are the extremes of the interval. A snapshot whose lines are
   still waiting is not overwritten: the minute is counted as skipped.
   Width: "[<uptime>.<ms>] stats " takes 21 characters up to 10^8 s (3 years), which leaves 41
   for the fields; every line fits with a boot count below 10^6, per-interval counts below 10^5
   (wfi 10^6; guard, due and sw_guard 10^3, one per guard period), rescue below 10^5, skip below
   10^4 and a radio start below 1 s (tests/verify_mkimage.py checks it with large totals). */
/* With BOARD_RX_DIAG eight more lines: receiver counts, sniff windows and RSSI, temperature, and
   the core's RX quality counts of the station's replies (rq_*: reply windows ended, with a valid
   reply, with rejected entries, silent; unanswered check-ins and check-ins; the RSSI of the valid
   replies and the highest of the rejected entries; the longest gap without a valid reply in the
   interval and since boot, links), all per interval except gap_ms's second value. */
/* With the DC/DC controller one more line, the last: "stats pwr=<LDO|DCA|DRY|ERR> on_ms=<n> on_s=<n>
   st=<ref|arm|wait|on|done>": the converter as PWRCTL and the controller say (DCA: bit 2 set while on;
   DRY: virtually on in a dry run; ERR: a DC/DC bit set that the controller did not set), the time on in
   the interval (ms) and in this boot (s), the controller's state (wait: armed, past BOARD_DCDC_AT_S).
   Station-commanded (BOARD_DCDC_REMOTE): st=<ref|fail|wait|arm|req|on> (ref: refused by the gate, fail: a failure
   in this boot, wait: an on now would be busy, arm: ready for a station on, req: accepted, switch pending) and
   one line more, the last: "stats id=<n> n=<n> close=<reason|->": the attempt (the station's dir_id), the
   attempts in this boot and the last close reason (a line of its own: the 41 characters left after the time
   stamp do not hold all of it). */
#define LOG_STATS_LINES ((BOARD_RX_DIAG ? 17u : 9u) + (BOARD_DCDC_RUNTIME ? 1u : 0u) + (BOARD_DCDC_REMOTE ? 1u : 0u))
static struct {
  stats_t s;  /* per interval */
  uint32_t up, skip, rescues, due, guard, pwrctl, stack;
  uint16_t vdds_min;
  bool jtag;
#if BOARD_RX_DIAG
  int32_t temp;                /* chip temperature at the snapshot, degrees C (BATMON) */
  int8_t rssi_min, rssi_max;   /* RSSI extremes of the RX-only windows of the interval */
  probe_rxq_ivl_t rq;          /* the core's RX quality extremes of the interval */
  uint16_t rq_win, rq_ok, rq_bad, rq_sil;
  uint8_t rq_loss, rq_chk, rq_link;
#endif
#if BOARD_DCDC_RUNTIME
  const char *dcdc_pwr, *dcdc_st;
  uint32_t dcdc_on_ms, dcdc_on_s;
#endif
#if BOARD_DCDC_REMOTE
  uint8_t dcdc_id, dcdc_n, dcdc_close;
#endif
} snap;
#if BOARD_DCDC_RUNTIME
static uint64_t dcdc_on_snap_us;  /* time on at the last snapshot */
/* The stats line's fields at the snapshot; rtc: the snapshot's RTC reading. */
static void dcdc_snapshot(uint64_t rtc, uint32_t pwrctl) {
  const uint64_t t = (uint64_t)(uint32_t)(rtc >> 32) * 1000000u + (((uint64_t)(uint32_t)rtc * 1000000u) >> 32);
  const bool on = dcdc_st == DCDC_ST_ON;
  const uint64_t total = dcdc_on_total_us + (on && t > dcdc_on64 ? t - dcdc_on64 : 0u);
  snap.dcdc_on_ms = (uint32_t)((total - dcdc_on_snap_us) / 1000u);
  snap.dcdc_on_s = (uint32_t)(total / 1000000u);
  dcdc_on_snap_us = total;
  const uint32_t bits = pwrctl & PWRCTL_DCDC_BITS;
  if ((bits & AON_SYSCTL_PWRCTL_DCDC_EN) || (bits && !(BOARD_DCDC_RUNTIME == 2 && on))) snap.dcdc_pwr = "ERR";
  else if (BOARD_DCDC_RUNTIME == 2) snap.dcdc_pwr = bits ? "DCA" : "LDO";
  else snap.dcdc_pwr = on ? "DRY" : "LDO";
#if BOARD_DCDC_REMOTE
  uint32_t ctx;
  snap.dcdc_st = dcdc_st == DCDC_ST_REFUSED ? (dcdc_failed ? "fail" : "ref") : on ? "on" : dcdc_st == DCDC_ST_REQ ? "req"
               : dcdc_remote_wait(dcdc_mv_last, &ctx) ? "wait" : "arm";
  snap.dcdc_id = dcdc_st == DCDC_ST_REQ ? dcdc_req_id : dcdc_att_id;
  snap.dcdc_n = dcdc_attempts;
  snap.dcdc_close = dcdc_close_last;
#else
  snap.dcdc_st = dcdc_st == DCDC_ST_REFUSED ? "ref" : on ? "on" : dcdc_st == DCDC_ST_DONE ? "done"
               : dcdc_t64 >= (uint64_t)BOARD_DCDC_AT_S * 1000000u ? "wait" : "arm";
#endif
}
#endif
static stats_t st_last;               /* the totals at the last snapshot */
static uint32_t due_last, guard_last;
static uint32_t stats_skip;
static void stats_snapshot(uint32_t up) {
  if (stats_pending) { stats_skip++; return; }
  const uint32_t idle_vdds = AONBatMonBatteryVoltageGet();
  const uint64_t rtc = AONRTCCurrent64BitValueGet();
  const uintptr_t key = HwiP_disable();
  const stats_t now = st;
  const uint32_t due = clockp_due, guard = guard_calls;
  snap.rescues = clockp_rescues;
  snap.vdds_min = st_vdds_min;
  st.stby_max = 0;
  st.fs_max_us = 0;
  st_vdds_min = VDDS_NONE;
  HwiP_restore(key);
#define ST_DELTA(f) snap.s.f = now.f - st_last.f;
  ST_COUNTS(ST_DELTA)
#undef ST_DELTA
  snap.s.stby_units = now.stby_units - st_last.stby_units;
  snap.s.stby_max = now.stby_max;
  snap.s.fs_max_us = now.fs_max_us;
  snap.due = due - due_last;
  snap.guard = guard - guard_last;
  st_last = now;
  due_last = due;
  guard_last = guard;
  if (idle_vdds < snap.vdds_min) snap.vdds_min = (uint16_t)idle_vdds;
  snap.up = up;
  snap.skip = stats_skip;
  snap.pwrctl = HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL);
  snap.jtag = jtag_pd_on();
  snap.stack = stack_used();
#if BOARD_RX_DIAG
  snap.temp = AONBatMonTemperatureGetDegC();
  snap.rssi_min = st_rssi_min;
  snap.rssi_max = st_rssi_max;
  st_rssi_min = st_rssi_max = RSSI_NONE;
  rx_dump_bad_left = RX_DUMP_BAD;
  rx_dump_ok_left = RX_DUMP_OK;
  /* RX quality: the extremes from the core (restarted there), the counts as wrap-safe
     differences of its totals against those of the last snapshot. */
  probe_rxq_interval(&core, rtc_to_us(rtc), &snap.rq);
  const probe_rxq_t *q = probe_rxq(&core);
  snap.rq_win = (uint16_t)(q->win - rq_last.win); snap.rq_ok = (uint16_t)(q->ok - rq_last.ok);
  snap.rq_bad = (uint16_t)(q->bad - rq_last.bad); snap.rq_sil = (uint16_t)(q->silent - rq_last.silent);
  snap.rq_loss = (uint8_t)(q->losses - rq_last.losses); snap.rq_chk = (uint8_t)(q->checkins - rq_last.checkins);
  snap.rq_link = (uint8_t)(q->links - rq_last.links);
  rq_last.win = q->win; rq_last.ok = q->ok; rq_last.bad = q->bad; rq_last.silent = q->silent;
  rq_last.losses = q->losses; rq_last.checkins = q->checkins; rq_last.links = q->links;
#endif
#if BOARD_DCDC_RUNTIME
  dcdc_snapshot(rtc, snap.pwrctl);
#endif
  stats_pending = LOG_STATS_LINES;
  for (uint8_t i = 0; i < LOG_STATS_LINES; ++i) log_push_at(rtc, LOG_K_STATS, NULL, 0u, 0u, i);
}
static void log_stats_line(uint8_t line) {
  const stats_t *s = &snap.s;
  log_str("stats ");
  switch (line) {
    case 0: log_kd("up=", snap.up); log_kd(" boot=", jnl.h.boot); log_str(" jnl="); log_str(jnl_state_name(jnl_state)); break;
    case 1:  /* the interval's standby time stays far below the 32-bit wrap of its milliseconds */
      log_kd("stby=", s->stby_n); log_kd(" stby_ms=", (uint32_t)((s->stby_units * 1000u) >> 16));
      log_kd(" stby_max=", (uint32_t)(((uint64_t)s->stby_max * 1000u) >> 16));
      break;
    case 2: log_kd("idle=", s->idle_n); log_kd(" wfi=", s->wfi_n); log_kv(" pwrctl=0x", snap.pwrctl, 8); break;
    case 3: log_kd("wake_t=", s->wake_t); log_kd(" wake_c=", s->wake_c); log_kd(" sw_rtc=", s->sw_rtc); break;
    case 4: log_kd("sw_guard=", s->sw_guard); log_kd(" sw_edge=", s->sw_edge); log_kd(" sw_other=", s->sw_other); break;
    case 5: log_kd("rescue=", snap.rescues); log_kd(" due=", snap.due); log_kd(" guard=", snap.guard); log_kd(" skip=", snap.skip); break;
    case 6: log_kd("rf_post=", s->rf_post); log_kd(" rf_fs=", s->rf_fs); log_kd(" fs_max=", s->fs_max_us); break;
    case 7: log_kd("rf_guard=", s->rf_guard); log_kd(" rf_retry=", s->rf_retry); log_kd(" tx_late=", s->tx_late); break;
#if BOARD_RX_DIAG
    case 8:
#else
    default:
#endif
      log_kd("vdds_min=", ((uint32_t)snap.vdds_min * 1000u) >> 8); log_str(snap.jtag ? " jtag_pd=1" : " jtag_pd=0");
      log_kd(" stack=", snap.stack); log_kd("/", STACK_BYTES);
      break;
#if BOARD_RX_DIAG
    case 9: log_kd("rx_win=", s->rx_win); log_kd(" rx_frm=", s->rx_frm); log_kd(" rx_bad=", s->rx_bad); break;
    case 10: log_kd("rx_fgn=", s->rx_fgn); log_kd(" rx_sync=", s->rx_sync); log_kd(" rx_stop=", s->rx_stop); break;
    case 11: log_kd("snf_win=", s->snf_win); log_kd(" snf_frm=", s->snf_frm); log_str(" temp="); log_sd(snap.temp); break;
    case 12:  /* "none": no RSSI reading in an RX-only window this interval */
      log_str("snf_rssi=");
      if (snap.rssi_min == RSSI_NONE) log_str("none");
      else { log_sd(snap.rssi_min); log_str("/"); log_sd(snap.rssi_max); }
      break;
    case 13: log_kd("rq_win=", snap.rq_win); log_kd(" rq_ok=", snap.rq_ok); log_kd(" rq_bad=", snap.rq_bad); break;
    case 14: log_kd("rq_sil=", snap.rq_sil); log_kd(" loss=", snap.rq_loss); log_kd(" chk=", snap.rq_chk); break;
    case 15:  /* "none": no valid reply / no rejected entry this interval */
      log_str("rq_rssi=");
      if (snap.rq.rssi_min == RSSI_NONE) log_str("none");
      else { log_sd(snap.rq.rssi_min); log_str("/"); log_sd(snap.rq.rssi_avg); log_str("/"); log_sd(snap.rq.rssi_max); }
      log_str(" bad_rssi="); log_link_rssi(snap.rq.bad_rssi);
      break;
    default:  /* the longest time without a valid reply: this interval / since boot (an ongoing gap included) */
      log_kd("gap_ms=", snap.rq.gap_us / 1000u); log_kd("/", snap.rq.gap_boot_us / 1000u); log_kd(" link=", snap.rq_link);
      break;
#endif
#if BOARD_DCDC_RUNTIME
    case LOG_STATS_LINES - 1u - BOARD_DCDC_REMOTE:
      log_str("pwr="); log_str(snap.dcdc_pwr); log_kd(" on_ms=", snap.dcdc_on_ms); log_kd(" on_s=", snap.dcdc_on_s);
      log_str(" st="); log_str(snap.dcdc_st);
      break;
#endif
#if BOARD_DCDC_REMOTE
    case LOG_STATS_LINES - 1u:
      log_kd("id=", snap.dcdc_id); log_kd(" n=", snap.dcdc_n);
      log_str(" close="); log_str(snap.dcdc_close ? dcdc_why_name(snap.dcdc_close) : "-");
      break;
#endif
  }
}

#if BOARD_TEST_RESETS
/* The bench test of this boot (test_reset_boot()), at the first stats minute (60-63 s), inside
   the debug window, with the radio down. Everything is recorded before acting. A debugger
   session since the start (JTAG power domain on) cancels it: a reset could stop in the boot
   ROM. */
static void test_reset_poll(void) {
  const uint8_t k = tr_k;
  if (!k) return;
  tr_k = 0;
  if (jtag_pd_on()) {
    jnl.h.test_state = 0;
    jnl_seal();
    log_push(LOG_K_TEXT, TR_TEXT_JTAG, 0u, 0);
    return;
  }
  rf_sleep();
  jnl.h.test_count++;
  jnl.h.test_state = k == 1u ? 2u : 3u;
  jnl_planned_reset(k == 1u ? JNL_CAUSE_WDT_TEST : JNL_CAUSE_TEST, k);
  log_flush(false, NULL);
  if (k != 1u) {
    EVLOG(log_str("test 2: system reset, cause test"));
    SysCtrlSystemReset();
    for (;;) {}
  }
  EVLOG(log_str("test 1: watchdog test, feeding stopped, reset expected within 4 s"));
  for (unsigned i = 0; i < 100u; ++i) CPUdelay(BOARD_DELAY_US(100000u));  /* 10 s without a feed */
  jnl.h.cause = JNL_CAUSE_NONE;
  jnl.h.detail = 0;
  jnl.h.test_state = 3;
  jnl_seal();
  EVLOG(log_str("test 1 failed: no watchdog reset in 10 s"));
}
#endif
#define LOG_BOOT(r) log_boot(r)
#define LOG_BOOT_DIAG() log_boot_diag()
#define LOG_NOTE_MODE(now) log_note_mode(now)
#else
#define LOG_BOOT(r) ((void)0)
#define LOG_BOOT_DIAG() ((void)0)
#define LOG_NOTE_MODE(now) ((void)0)
#endif

/* Once a minute, at the start of a sleep the core has scheduled with room to spare (app_step):
   the uptime into the journal (every build), the stats snapshot (bring-up log) and the bench
   test resets. */
static uint32_t minute_next_s = 60u;
static void minute_poll(void) {
  const uint32_t up = uptime_s();
  if (up < minute_next_s) return;
  minute_next_s = (up / 60u + 1u) * 60u;
  jnl.h.up_s = up;
  jnl_seal();
#if BOARD_UART_LOG
  stats_snapshot(up);
#endif
#if BOARD_TEST_RESETS
  test_reset_poll();
#endif
}

/* Everything up to the BOOT event. */
static void app_init(probe_event_t *ev) {
  /* The DC/DC bits first, then the watchdog, so a hang in the driver initialisation below
     resets the chip too (the bootloader may already have started it for a trial boot; this
     reloads it). The stack is painted and the journal taken over before anything can reset
     or write the ring. */
  dcdc_off_at_start();
  wdt_start();
  stack_paint();
  running_slot = (uint32_t)(uintptr_t)__slot_base == PIMG_SLOT_B_BASE ? PIMG_SLOT_B : PIMG_SLOT_A;
  jnl_boot((const uint8_t *)(uintptr_t)pimg_slot_base(running_slot));
  /* SetupTrimDevice() already ran in the bootloader (see bootloader/boot.c): every reset
     goes through ROM -> bootloader -> application, so it is not repeated here. */
  Power_init();
  if (PIN_init(board_pin_init_table()) != PIN_SUCCESS) fail_reset(1u);
  NoRTOS_start();
  platform_init();
#if BOARD_DCDC_RUNTIME
  /* The DC/DC step clock starts here (one RTC read); every "since" starts at the boot. */
  dcdc_t64 = dcdc_reply64 = dcdc_wake64 = now_us64();
  dcdc_t32 = (uint32_t)dcdc_t64;
  dcdc_mode_prev = (uint8_t)PROBE_MODE_ACTIVE;
#if BOARD_DCDC_REMOTE
  dcdc_mv_last = (AONBatMonBatteryVoltageGet() * 1000u) >> 8;  /* the block of the first HELLO */
#endif
#endif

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
#if BOARD_DCDC_REMOTE
    .dcdc = plat_dcdc,               /* protocol 6: the station's DCDC directive and the DC/DC block */
    .dcdc_block = plat_dcdc_block,
#endif
  };
  const probe_identity_t id = {
    .probe_id = probe_id,
    .running_slot = running_slot,
#if BOARD_TEST_RESET_REASON
    .reset_reason = (uint8_t)dcdc_src,  /* the injected reset source, so the station shows it */
#else
    .reset_reason = (uint8_t)SysCtrlResetSourceGet(),
#endif
  };
  probe_default_config(&core_cfg);
  /* Trial confirmation (board.h): the expiry and the confirmation span, the bounded closure wait. */
#if BOARD_TRIAL_NEVER
  core_cfg.trial_confirm_us = (uint32_t)BOARD_TRIAL_NEVER_S * 1000000u;
  core_cfg.trial_defer_us = PROBE_TRIAL_NEVER;
  core_cfg.trial_hold_us = BOARD_TRIAL_HOLD_S * 1000000u;
#elif BOARD_TRIAL_DEFER_S
  core_cfg.trial_defer_us = (uint32_t)BOARD_TRIAL_DEFER_S * 1000000u;
  core_cfg.trial_confirm_us = core_cfg.trial_defer_us + LINK_TRIAL_CONFIRM_US;
  core_cfg.trial_hold_us = BOARD_TRIAL_HOLD_S * 1000000u;
#endif
  core_cfg.boot_hello_us = (uint32_t)BOARD_BOOT_HELLO_S * 1000000u;
  probe_init(&core, &core_cfg, &plat, &id);
#if BOARD_DCDC_REMOTE
  dcdc_report_init();
#endif
  LOG_BOOT(id.reset_reason);
  boot_awake_start();
  LOG_BOOT_DIAG();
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
#if BOARD_DCDC_RUNTIME
  dcdc_clock(ev->now_us);
  const uint16_t replies = probe_rxq(&core)->ok;  /* station replies so far (the core's RX quality count) */
#endif
  const probe_action_t *a = probe_step(&core, ev);
  LOG_STEP(ev, a, &core);
  LOG_NOTE_MODE(ev->now_us);
#if BOARD_DCDC_RUNTIME
  dcdc_poll(a, probe_rxq(&core)->ok != replies);  /* before the minute's work and the log lines below */
#endif
  /* The minute's journal and stats work (minute_poll()) and the recorded event lines run only
     at the start of a sleep the core has already scheduled, with room to spare and no contact
     edge waiting: the wake time is absolute, so the sleep absorbs them. Anywhere else a line
     would delay a TX, a reply window or a sniff RX, or age the event the core takes as "now"
     (TRIGGERED age, TX lead estimate). A contact edge stops the printing (log_flush), so a
     touch is not held up by more than one line, and it ends LOG_LINE_US before the wake-up. */
  if (a->kind == PROBE_ACT_SLEEP && (int32_t)(a->wake_at_us - now_us()) > LOG_ROOM_US && !(contact_armed && edge_pending)) {
    minute_poll();
#if BOARD_UART_LOG
    log_flush(true, &a->wake_at_us);
#endif
  }
#if BOARD_UART_LOG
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
