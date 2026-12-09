/* HOST TEST ONLY. Behaviour of the host SDK model (host_sdk.h) that runs app/main.c and
   bootloader/boot.c in WebAssembly for tests/verify_mkimage.py.

   Time is a 64-bit microsecond count since power-on. It advances only when the firmware
   lets it: each AON RTC read costs 1 us, CPUdelay() its delay, a UART character 87 us, a
   flash erase 10 ms, and Power_idleFunc() jumps to the next event (timer, radio, scheduled
   contact change). The
   idle function decides standby (radio powered down, nothing blocks standby) or idle; the
   watchdog counts everywhere except in standby. Interrupt callbacks (PIN, RF, ClockP) run
   when the firmware unmasks interrupts, sleeps, or busy-waits in CPUdelay() or on the UART
   (a contact edge during a log line is seen before the next line, as on the chip). A standby calls
   the registered power notifications (entry, exit) with interrupts masked, the exit after the
   RTC event flag of the wake-up source is set.

   ClockP keeps a mirror of the compare it programs (RTC channel 0, CH0CMP). A compare that the
   firmware moved (BOARD_TEST_CLOCKP_DROP) or a match the test drops (clockp_drop_next) stalls
   ClockP until the RTC interrupt is posted (HwiP_post(INT_AON_RTC_COMB)), as on the chip;
   ClockP_getTicksUntilInterrupt() is 0 while the earliest timeout is overdue and not serviced,
   and a service latency (clockp_service_latency) delays every timeout. The opt-in guard model
   (set_guard_model) adds RTC channel 2 events in continuous mode, the AON_PROG0 interrupt from
   the source EVTOMCUSEL selects (reset default: the JTAG event, with a settable level), latched
   pending as long as that source is high, and a storm detector.

   The LF clock (SCLK_LF: RTC, RTC capture, ClockP) may run off by set_lf_ppm() parts per
   million, as an RC oscillator does between calibrations; the CPU clock, the radio timer
   (RX windows) and air times stay exact (crystal or calibrated RCOSC_HF).

   AON_SYSCTL PWRCTL is watched (every change logged, with or without an AON sync, with the
   radio busy or not) and DC/DC faults can be injected (no inductor: a VDDR loss reset; a clear
   or a set of DCDC_ACTIVE that does not take), as well as radio faults (failed posts, CMD_FS
   errors); see "DC/DC: PWRCTL watch and faults".

   Flash is the low 128 KiB of the wasm memory (the module is linked with its data above
   it), so the firmware's absolute flash addresses work unchanged. A reset, a watchdog
   reset, the bootloader hand-off and deep sleep end the call with a trap; the test then
   reads the model state through the exported getters. */
#include "host_sdk.h"

#include <NoRTOS.h>
#include <ti/drivers/PIN.h>
#include <ti/drivers/pin/PINCC26XX.h>
#include <ti/drivers/dpl/ClockP.h>

#include "board.h"
#include "LinkProtocol.h"
#include "smartrf_settings.h"
#include "host_model.h"

/* ---- Objects that smartrf_settings.c and the linker scripts provide on the target ------ */
RF_Mode RF_prop;
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup;
rfc_CMD_FS_t RF_cmdFs;
rfc_CMD_PROP_TX_t RF_cmdPropTx;
rfc_CMD_PROP_RX_t RF_cmdPropRx;
const uint8_t __slot_base[4];  /* not at PIMG_SLOT_B_BASE: the application runs as slot A */

/* ---- Halt, registers ------------------------------------------------------------------------ */
static uint32_t halt_reason, halts[10];

void host_halt(uint32_t reason) {
  halt_reason = reason;
  if (reason < 10u) halts[reason]++;
  __builtin_trap();
}

#define NREG 96
static uint32_t reg_addr[NREG], reg_val[NREG];
static unsigned nreg;
/* PWRCTL watch (see "DC/DC: PWRCTL watch" below): called before every register access, at every AON
   sync and time advance; synced: the access is the AON sync. */
static void pwrctl_watch(bool synced);

volatile uint32_t *host_reg(uint32_t addr) {
  pwrctl_watch(addr == AON_RTC_BASE + AON_RTC_O_SYNC);
  for (unsigned i = 0; i < nreg; ++i) if (reg_addr[i] == addr) return &reg_val[i];
  if (nreg == NREG) host_halt(HOST_HALT_MODEL);
  reg_addr[nreg] = addr;
  reg_val[nreg] = 0;
  return &reg_val[nreg++];
}

/* ---- Time, interrupt mask, watchdog ------------------------------------------------------- */
static uint64_t t_us, standby_us, idle_us, time_limit_us = UINT64_MAX;
static bool masked, standby_blocked;
static void deliver_due(void);

static struct {
  bool locked, inten, resen, stall, ris;
  uint32_t load;
  uint64_t count_h;   /* half WDT ticks left to the next time-out (1.5 ticks per us) */
  uint32_t clears, starts, locked_writes, resets;
  uint64_t last_clear_us, reset_us;
  uint64_t run_us, max_run_us;  /* time the WDT counted since its last clear, and the longest such run */
} wdt = {false, false, false, false, false, 0xFFFFFFFFu, 0, 0, 0, 0, 0, 0, 0, 0, 0};

/* The WDT counts dt microseconds that started at t0. */
static void wdt_count(uint64_t t0, uint64_t dt) {
  if (!wdt.inten) return;
  wdt.run_us += dt;
  if (wdt.run_us > wdt.max_run_us) wdt.max_run_us = wdt.run_us;
  uint64_t dec = 3u * dt, used = 0;
  while (dec >= wdt.count_h) {
    dec -= wdt.count_h;
    used += wdt.count_h;
    wdt.count_h = wdt.load ? 2u * (uint64_t)wdt.load : 1u;
    if (!wdt.ris) {
      wdt.ris = true;
    } else if (wdt.resen) {
      wdt.resets++;
      wdt.reset_us = t0 + used / 3u;
      host_halt(HOST_HALT_WDT_RESET);
    }
  }
  wdt.count_h -= dec;
}

static uint64_t vddr_loss_at = UINT64_MAX;  /* set_dcdc_fault 1 with a delay: the VDDR loss reset */
static void advance(uint64_t dt, bool standby) {
  pwrctl_watch(false);
  const uint64_t t0 = t_us;
  t_us += dt;
  if (t_us >= vddr_loss_at) { t_us = vddr_loss_at > t0 ? vddr_loss_at : t0; vddr_loss_at = UINT64_MAX; host_halt(HOST_HALT_VDDR_LOSS); }
  if (standby) standby_us += dt;
  else { idle_us += dt; wdt_count(t0, dt); }
  if (t_us >= time_limit_us) host_halt(HOST_HALT_TIME_LIMIT);  /* ends loops that never return */
}

uint32_t CPUcpsid(void) { const uint32_t was = masked; masked = true; return was; }
uint32_t CPUcpsie(void) { masked = false; deliver_due(); return 0; }
uintptr_t HwiP_disable(void) { const uintptr_t was = masked; masked = true; return was; }
void HwiP_restore(uintptr_t key) { masked = key != 0; deliver_due(); }
static void run_until(uint64_t until, bool standby);
void CPUdelay(uint32_t count) { run_until(t_us + (uint64_t)count * 3u / (BOARD_CPU_HZ / 1000000u), false); }

static bool wdt_writable(void) {
  if (wdt.locked) wdt.locked_writes++;
  return !wdt.locked;
}
void WatchdogUnlock(void) { wdt.locked = false; }
void WatchdogLock(void) { wdt.locked = true; }
bool WatchdogLockState(void) { return wdt.locked; }
bool WatchdogRunning(void) { return wdt.inten; }
void WatchdogReloadSet(uint32_t load) {
  if (!wdt_writable()) return;
  wdt.load = load;
  if (wdt.inten) wdt.count_h = 2u * (uint64_t)load;
}
void WatchdogIntClear(void) {
  if (!wdt_writable()) return;
  wdt.ris = false;
  wdt.count_h = 2u * (uint64_t)wdt.load;
  wdt.clears++;
  wdt.last_clear_us = t_us;
  wdt.run_us = 0;
}
void WatchdogResetEnable(void) { if (wdt_writable()) wdt.resen = true; }
void WatchdogStallEnable(void) { if (wdt_writable()) wdt.stall = true; }
void WatchdogEnable(void) {
  if (!wdt_writable() || wdt.inten) return;
  wdt.inten = true;
  wdt.count_h = 2u * (uint64_t)wdt.load;
  wdt.starts++;
  wdt.run_us = 0;
}

/* ---- AON RTC (32.768 kHz) and channel 1 capture ---------------------------------------- */
static bool rtc_on, ch1_capture_mode, ch1_enabled, capture_disabled;
static uint32_t rtc_event;

static int32_t lf_ppm;  /* SCLK_LF error: the RTC counts (1 + lf_ppm / 1e6) seconds per second */

/* Time on the LF clock: t scaled by the LF clock error, monotonic. */
static uint64_t lf_time(uint64_t t) {
  if (!lf_ppm) return t;
  const int64_t d = (int64_t)t * lf_ppm;  /* t < 2^43 us, |ppm| < 2^20 */
  return t + (uint64_t)(d >= 0 ? d / 1000000 : -((-d + 999999) / 1000000));
}

static uint64_t rtc_value(uint64_t t) {
  const uint64_t ticks = lf_time(t) * 32768u / 1000000u;
  return (ticks >> 15) << 32 | (ticks & 0x7FFFu) << 17;
}
uint64_t AONRTCCurrent64BitValueGet(void) { advance(1, false); return rtc_value(t_us); }
bool AONRTCActive(void) { return rtc_on; }
void AONRTCEnable(void) { rtc_on = true; }
void AONRTCModeCh1Set(uint32_t mode) { ch1_capture_mode = mode == AON_RTC_MODE_CH1_CAPTURE; }
#define RTC_REG(o) HWREG(AON_RTC_BASE + (o))
static bool ch2_enabled, ch2_continuous, ch2_spent;  /* ch2_spent: a one-shot compare has matched */
void AONRTCChannelEnable(uint32_t channel) {
  if (channel & AON_RTC_CH1) ch1_enabled = true;
  if (channel & AON_RTC_CH2) ch2_enabled = true;
}
void AONRTCChannelDisable(uint32_t channel) {
  if (channel & AON_RTC_CH1) ch1_enabled = false;
  if (channel & AON_RTC_CH2) ch2_enabled = false;
}
bool AONRTCEventGet(uint32_t channel) {
  return channel == AON_RTC_CH1 && (RTC_REG(AON_RTC_O_EVFLAGS) & AON_RTC_EVFLAGS_CH1) != 0;
}
void AONRTCEventClear(uint32_t channel) {
  uint32_t m = 0;
  if (channel & AON_RTC_CH0) m |= AON_RTC_EVFLAGS_CH0;
  if (channel & AON_RTC_CH1) m |= AON_RTC_EVFLAGS_CH1;
  if (channel & AON_RTC_CH2) m |= AON_RTC_EVFLAGS_CH2;
  RTC_REG(AON_RTC_O_EVFLAGS) &= ~m;
}
void AONEventRtcSet(uint32_t event) { rtc_event = event; }
void AONRTCModeCh2Set(uint32_t mode) { ch2_continuous = mode == AON_RTC_MODE_CH2_CONTINUOUS; }
void AONRTCIncValueCh2Set(uint32_t inc) { RTC_REG(AON_RTC_O_CH2CMPINC) = inc; }
void AONRTCCompareValueSet(uint32_t channel, uint32_t value) {
  if (channel & AON_RTC_CH0) RTC_REG(AON_RTC_O_CH0CMP) = value;
  if (channel & AON_RTC_CH1) RTC_REG(AON_RTC_O_CH1CMP) = value;
  if (channel & AON_RTC_CH2) { RTC_REG(AON_RTC_O_CH2CMP) = value; ch2_spent = false; }
}
uint32_t AONRTCCurrentCompareValueGet(void) { return (uint32_t)(AONRTCCurrent64BitValueGet() >> 16); }
/* AON event fabric: one 6-bit source field per programmable event (8 bits apart). */
void AONEventMcuSet(uint32_t mcu_event, uint32_t source) {
  const unsigned sh = 8u * mcu_event;
  HWREG(AON_EVENT_BASE + AON_EVENT_O_EVTOMCUSEL) =
      (HWREG(AON_EVENT_BASE + AON_EVENT_O_EVTOMCUSEL) & ~(0x3Fu << sh)) | (source & 0x3Fu) << sh;
}
void AONEventMcuWakeUpSet(uint32_t wu, uint32_t source) {
  const unsigned sh = 8u * wu;
  HWREG(AON_EVENT_BASE + AON_EVENT_O_MCUWUSEL) =
      (HWREG(AON_EVENT_BASE + AON_EVENT_O_MCUWUSEL) & ~(0x3Fu << sh)) | (source & 0x3Fu) << sh;
}

/* Full (unwrapped) RTC compare value (16.16 s, 2 per RTC tick) at time t; the registers hold
   its low 32 bits. */
static uint64_t cmp_full(uint64_t t) { return 2u * (lf_time(t) * 32768u / 1000000u); }
/* First time from now at which the RTC reaches the 32-bit compare value v; UINT64_MAX for a
   value behind the counter (it would match only when the RTC wraps, after 18 h). */
static uint64_t t_of_cmp(uint32_t v) {
  const uint64_t now = cmp_full(t_us);
  const uint32_t ahead = v - (uint32_t)now;
  if (ahead >= 0x80000000u) return UINT64_MAX;
  const uint64_t target = now + ahead;
  uint64_t lo = t_us, hi = t_us + ((uint64_t)(ahead >> 16) + 2u) * 1100000u;
  while (lo < hi) {
    const uint64_t mid = lo + (hi - lo) / 2u;
    if (cmp_full(mid) >= target) hi = mid; else lo = mid + 1u;
  }
  return lo;
}

/* ---- Interrupts the firmware constructs (HwiP), the ClockP guard model -------------------------- */
#define NIRQ 64
static struct { HwiP_Fxn fn; uintptr_t arg; bool constructed, enabled, pending; } irq[NIRQ];
static bool guard_model, jtag_event;    /* set_guard_model: on, level of the JTAG event */
static uint32_t prog0_calls, comb_posts, ch2_events, storm_n;
static uint64_t storm_t;
static unsigned irq_index(int n) { if (n < 0 || n >= NIRQ) host_halt(HOST_HALT_MODEL); return (unsigned)n; }
void HwiP_Params_init(HwiP_Params *p) { p->arg = 0; p->priority = ~0u; p->enableInt = true; }
HwiP_Handle HwiP_construct(HwiP_Struct *s, int n, HwiP_Fxn f, HwiP_Params *p) {
  const unsigned i = irq_index(n);
  irq[i].fn = f; irq[i].arg = p ? p->arg : 0; irq[i].constructed = true; irq[i].enabled = p ? p->enableInt : true;
  deliver_due();
  return s;
}
void HwiP_post(int n) { irq[irq_index(n)].pending = true; if (n == INT_AON_RTC_COMB) comb_posts++; deliver_due(); }
void HwiP_clearInterrupt(int n) { irq[irq_index(n)].pending = false; }
void HwiP_enableInterrupt(int n) { irq[irq_index(n)].enabled = true; deliver_due(); }
void HwiP_disableInterrupt(int n) { irq[irq_index(n)].enabled = false; }
/* Level of the AON_PROG0 source (EVTOMCUSEL bits 5:0): RTC channel 2's event flag, or the JTAG
   event. Only with the guard model. */
static bool prog0_level(void) {
  if (!guard_model) return false;
  const uint32_t sel = HWREG(AON_EVENT_BASE + AON_EVENT_O_EVTOMCUSEL) & 0x3Fu;
  if (sel == AON_EVENT_RTC_CH2) return (RTC_REG(AON_RTC_O_EVFLAGS) & AON_RTC_EVFLAGS_CH2) != 0;
  if (sel == AON_EVENT_JTAG) return jtag_event;
  return false;
}
static bool prog0_ready(void) {
  return irq[INT_AON_PROG0].constructed && irq[INT_AON_PROG0].enabled && (irq[INT_AON_PROG0].pending || prog0_level());
}
/* Next channel 2 match (guard model, channel enabled). The RTC counts in steps of 2 compare units,
   so an odd compare is passed rather than met: the match time is taken when the compare is set
   (ch2_at for the value ch2_at_cmp), not recomputed at the match. */
static uint64_t ch2_at = UINT64_MAX;
static uint32_t ch2_at_cmp;
static bool ch2_at_valid;
static uint64_t ch2_next(void) {
  if (!guard_model || !ch2_enabled || ch2_spent) return UINT64_MAX;
  if (!ch2_at_valid || RTC_REG(AON_RTC_O_CH2CMP) != ch2_at_cmp) {
    ch2_at_cmp = RTC_REG(AON_RTC_O_CH2CMP);
    ch2_at = t_of_cmp(ch2_at_cmp);
    ch2_at_valid = true;
  }
  return ch2_at;
}
static void ch2_fire(void) {
  RTC_REG(AON_RTC_O_EVFLAGS) |= AON_RTC_EVFLAGS_CH2;
  ch2_events++;
  const uint32_t inc = RTC_REG(AON_RTC_O_CH2CMPINC);
  if (ch2_continuous && inc) RTC_REG(AON_RTC_O_CH2CMP) += inc;  /* the hardware adds the increment */
  else ch2_spent = true;
}

/* ---- BATMON ------------------------------------------------------------------------------------ */
static uint32_t vdds_idle_mv = 3000, vdds_tx_mv = 3000;
static bool in_tx_end;  /* the RF driver is reporting the end of a TX */
void AONBatMonEnable(void) {}
uint32_t AONBatMonBatteryVoltageGet(void) { return ((in_tx_end ? vdds_tx_mv : vdds_idle_mv) << 8) / 1000u; }
static int32_t temp_c = 25;  /* set_temp */
int32_t AONBatMonTemperatureGetDegC(void) { return temp_c; }

/* ---- System control, power ---------------------------------------------------------------- */
static uint32_t uart_dep, sysresets;
static uint8_t ops[64];   /* bootloader shutdown calls, in order (enum below) */
static unsigned nops;
static uint32_t domains_off;
enum { OP_AON_SYNC = 1, OP_AUX_WAKE, OP_AUX_ALLOW_SLEEP, OP_AUX_POWER_OFF, OP_SHUTDOWN_EN, OP_MCU_POWER_OFF,
       OP_DOMAINS_OFF, OP_DEEP_SLEEP, OP_IO_UNFREEZE, OP_IOC_UNLATCH };
static void op(uint8_t o) { if (nops < sizeof ops) ops[nops++] = o; }

void SysCtrlSystemReset(void) { sysresets++; host_halt(HOST_HALT_SYSRESET); }
/* RESETCTL.RESET_SRC (0 after a power-on of the model; tests set the register). */
uint32_t SysCtrlResetSourceGet(void) {
  return (HWREG(AON_SYSCTL_BASE + AON_SYSCTL_O_RESETCTL) & AON_SYSCTL_RESETCTL_RESET_SRC_M) >> AON_SYSCTL_RESETCTL_RESET_SRC_S;
}
void SysCtrlAonSync(void) { pwrctl_watch(true); op(OP_AON_SYNC); }
/* Power constraints the firmware holds, counted per id like the driver does; RAM state of
   the power driver, so Power_init() at every start clears them. DISALLOW_STANDBY blocks
   standby; DISALLOW_IDLE only changes TI's idle into plain WFI, which the model (idle = the
   watchdog counts) does not distinguish. */
#define NCONSTRAINT 8u
static uint32_t constraints[NCONSTRAINT];
#define standby_constraints (constraints[PowerCC26XX_DISALLOW_STANDBY])
/* Power notifications (standby entry and exit), registered by the firmware. */
#define NNOTIFY 4u
static Power_NotifyObj *notify_obj[NNOTIFY];
static unsigned nnotify;
static uint32_t notify_enter, notify_awake, standbys;
int Power_init(void) {
  for (unsigned i = 0; i < NCONSTRAINT; ++i) constraints[i] = 0;
  nnotify = 0;
  return Power_SOK;
}
uint_fast32_t Power_getConstraintMask(void) {
  uint32_t m = 0;
  for (unsigned i = 0; i < NCONSTRAINT; ++i) if (constraints[i]) m |= 1u << i;
  return m;
}
int_fast16_t Power_registerNotify(Power_NotifyObj *o, uint_fast16_t events, Power_NotifyFxn fxn, uintptr_t arg) {
  if (nnotify == NNOTIFY) host_halt(HOST_HALT_MODEL);
  o->eventTypes = events; o->notifyFxn = fxn; o->clientArg = arg;
  notify_obj[nnotify++] = o;
  return Power_SOK;
}
/* A notification that does not return Power_NOTIFYDONE would cancel the standby: a firmware bug. */
static void notify(uint_fast16_t event) {
  for (unsigned i = 0; i < nnotify; ++i)
    if ((notify_obj[i]->eventTypes & event) &&
        notify_obj[i]->notifyFxn(event, 0, notify_obj[i]->clientArg) != Power_NOTIFYDONE) host_halt(HOST_HALT_MODEL);
}
int Power_setDependency(unsigned r) { if (r == PowerCC26XX_PERIPH_UART0) uart_dep++; return Power_SOK; }
int Power_releaseDependency(unsigned r) { if (r == PowerCC26XX_PERIPH_UART0 && uart_dep) uart_dep--; return Power_SOK; }
/* Constraint event log (test infrastructure, no model time): every change of a constraint
   between not held and held, (time, id, set or released), the first NCONS_LOG of them; the
   count goes on past the end. The radio waits' DISALLOW_IDLE on top of a held one is no change. */
#define NCONS_LOG 256u
static struct { uint64_t t; uint8_t id, set; } cons_log[NCONS_LOG];
static uint32_t ncons_log;
static void cons_note(unsigned c, bool set) {
  if (ncons_log < NCONS_LOG) { cons_log[ncons_log].t = t_us; cons_log[ncons_log].id = (uint8_t)c; cons_log[ncons_log].set = set; }
  ncons_log++;
}
int Power_setConstraint(unsigned c) {
  if (c < NCONSTRAINT && !constraints[c]++) cons_note(c, true);
  return Power_SOK;
}
int Power_releaseConstraint(unsigned c) {
  if (c >= NCONSTRAINT || !constraints[c]) host_halt(HOST_HALT_MODEL);  /* the SDK asserts on this */
  if (!--constraints[c]) cons_note(c, false);
  return Power_SOK;
}
void PowerCC26XX_standbyPolicy(void) {}
bool PowerCC26XX_calibrate(unsigned int arg) { (void)arg; return false; }
void NoRTOS_start(void) {}

/* ---- Flash (low 128 KiB of the wasm memory), VIMS ---------------------------------------- */
static uint32_t vims_mode = VIMS_MODE_ENABLED, erases, flash_errors;
static uint32_t flash_refuse = 0xFFFFFFFFu;  /* FlashProgram() fails on a range covering this address */
static volatile uint8_t *flash_mem(uint32_t addr) { return (volatile uint8_t *)(uintptr_t)addr; }
uint32_t FlashSectorErase(uint32_t addr) {
  if ((addr & 0xFFFu) || addr >= 0x20000u || vims_mode != VIMS_MODE_DISABLED || !masked) { flash_errors++; return 1; }
  for (uint32_t i = 0; i < 0x1000u; ++i) flash_mem(addr)[i] = 0xFFu;
  erases++;
  advance(10000, false);
  return FAPI_STATUS_SUCCESS;
}
uint32_t FlashProgram(uint8_t *data, uint32_t addr, uint32_t count) {
  if (addr + count > 0x20000u || vims_mode != VIMS_MODE_DISABLED || !masked) { flash_errors++; return 1; }
  if (flash_refuse - addr < count) return 0x10u;  /* FAPI_STATUS_FSM_ERROR */
  for (uint32_t i = 0; i < count; ++i) flash_mem(addr)[i] &= data[i];
  advance(8u + count, false);
  return FAPI_STATUS_SUCCESS;
}
uint32_t VIMSModeGet(uint32_t base) { (void)base; return vims_mode; }
void VIMSModeSet(uint32_t base, uint32_t mode) { (void)base; vims_mode = mode; }
void VIMSLineBufDisable(uint32_t base) { (void)base; }
void VIMSLineBufEnable(uint32_t base) { (void)base; }

/* ---- Pins ------------------------------------------------------------------------------------ */
#define NPIN 32
/* pull: 0 none, 1 up, 2 down (PIN driver encoding); ie: input buffer enabled. Reset state:
   all zero (input buffer off, no pull, not driven), as the IOC after a reset. */
static struct { bool out_en, ie; uint32_t out, pull, irq; int32_t mux; } pin[NPIN];
static uint32_t pin_init_entries;
/* Two latches hold the pads: I/O pad sleep (AON_SYSCTL SLEEPCTL), set by shutdown and released
   by the boot ROM except after a wake-up from shutdown (IO edge, debugger), and the AON_IOC
   IOCLATCH of standby. A pad follows its configuration only while both are open. */
static bool pad_sleep;             /* I/O pad sleep latch closed */
static bool io_frozen;             /* AON_IOC IO latch closed */
static uint32_t frozen_led_writes;  /* LED writes that a latch kept off the pad */
static PIN_IntCb pin_cb;
static PIN_Handle pin_handle;
static bool contact_closed;      /* the probe is touched; the switch then connects the DIO to GND
                                    if BOARD_CONTACT_NC is 0, and opens if it is 1 */
static bool io_event;            /* AON_EVENT_IO high: an IOC edge flag is pending */
static bool cb_pending;
static uint64_t cb_at;
static uint32_t edge_latency_us = 30, led_writes, tx_pin_lows;

static uint32_t contact_level(void) {
  const bool to_gnd = BOARD_CONTACT_NC ? !contact_closed : contact_closed;
  return pin[BOARD_CONTACT_DIO].pull == 2u ? 0u : to_gnd ? 0u : 1u;
}
/* Level of the debug TX line: 1 idle/high, 0 low, 2 floating. */
static uint32_t tx_pin_level(void) {
  const unsigned d = BOARD_UART_TX_DIO;
  if (pin[d].mux == IOC_PORT_MCU_UART0_TX) return uart_dep ? 1u : 0u;  /* an unpowered UART pulls low */
  return pin[d].out_en ? pin[d].out : 2u;
}
static void tx_pin_check(void) { if (tx_pin_level() == 0u) tx_pin_lows++; }

static void pin_apply(PIN_Config c, PIN_Config mask) {
  const PIN_Id id = (PIN_Id)PIN_ID(c);
  if (id >= NPIN) return;
  if (mask & PIN_BM_PULLING) pin[id].pull = (c >> 13) & 3u;
  if (mask & PIN_BM_INPUT_EN) pin[id].ie = (c & PIN_BM_INPUT_EN) == 0;  /* PIN_INPUT_EN is 0 */
  if (mask & PIN_BM_IRQ) pin[id].irq = (c >> 16) & 7u;
  if (mask & PIN_BM_GPIO_OUTPUT_EN) pin[id].out_en = (c & PIN_BM_GPIO_OUTPUT_EN) != 0;
  if (mask & PIN_BM_GPIO_OUTPUT_VAL) pin[id].out = (c & PIN_BM_GPIO_OUTPUT_VAL) ? 1u : 0u;
}
static unsigned pin_table(const PIN_Config *list) {
  unsigned n = 0;
  for (; PIN_ID(*list) != PIN_TERMINATE; ++list, ++n) {
    pin_apply(*list, PIN_BM_PULLING | PIN_BM_INPUT_EN | PIN_BM_IRQ | PIN_BM_GPIO_OUTPUT_EN | PIN_BM_GPIO_OUTPUT_VAL);
    pin[PIN_ID(*list)].mux = -1;
  }
  return n;
}
/* Like TI's CC13x0 PIN driver, PIN_init opens both latches after configuring the pins. */
PIN_Status PIN_init(const PIN_Config c[]) {
  pin_init_entries = pin_table(c);
  io_frozen = pad_sleep = false;
  return PIN_SUCCESS;
}
static bool pin_open_fails;  /* fail_pin_open: PIN_open returns NULL (an init failure) */
PIN_Handle PIN_open(PIN_State *s, const PIN_Config c[]) {
  if (pin_open_fails) return NULL;
  pin_table(c); pin_handle = s; tx_pin_check(); return s;
}
PIN_Status PIN_registerIntCb(PIN_Handle h, PIN_IntCb cb) { (void)h; pin_cb = cb; return PIN_SUCCESS; }
uint_t PIN_getInputValue(PIN_Id id) { return id == BOARD_CONTACT_DIO ? contact_level() : id < NPIN ? pin[id].out : 0u; }
PIN_Status PIN_setOutputValue(PIN_Handle h, PIN_Id id, uint_t v) {
  (void)h;
  if (id < NPIN) pin[id].out = v ? 1u : 0u;
  return PIN_SUCCESS;
}
PIN_Status PIN_setInterrupt(PIN_Handle h, PIN_Config c) { (void)h; pin_apply(c, PIN_BM_IRQ); return PIN_SUCCESS; }
static void contact_change(bool closed);
/* The contact simulator (BOARD_CONTACT_SIM) drives the contact pin high through R1: a touch. */
PIN_Status PIN_setOutputEnable(PIN_Handle h, PIN_Id id, bool on) {
  (void)h;
  if (id < NPIN) pin[id].out_en = on;
  if (id == BOARD_CONTACT_DIO) contact_change(on);
  return PIN_SUCCESS;
}
PIN_Status PIN_clrPendInterrupt(PIN_Handle h, PIN_Id id) { (void)h; (void)id; io_event = false; return PIN_SUCCESS; }
PIN_Status PIN_setConfig(PIN_Handle h, PIN_Config m, PIN_Config c) { (void)h; pin_apply(c, m); return PIN_SUCCESS; }
PIN_Status PINCC26XX_setMux(PIN_Handle h, PIN_Id id, int32_t mux) {
  (void)h;
  if (id < NPIN) pin[id].mux = mux;
  tx_pin_check();
  return PIN_SUCCESS;
}
PIN_Status PINCC26XX_setWakeup(const PIN_Config c[]) { (void)c; return PIN_SUCCESS; }

/* The switch changes. An edge with the interrupt enabled sets the IOC edge flag (AON_EVENT_IO
   rises: RTC channel 1 captures if configured and the flag was clear) and the callback runs
   edge_latency_us later, once interrupts are unmasked; edges before the callback merge. */
static void contact_change(bool closed) {
  const uint32_t before = contact_level();
  contact_closed = closed;
  const uint32_t after = contact_level(), irq = pin[BOARD_CONTACT_DIO].irq;
  if (before == after) return;
  if (!(irq == 7u || (irq == 4u && after == 0u) || (irq == 5u && after == 1u))) return;
  if (!io_event && !capture_disabled && ch1_capture_mode && ch1_enabled && rtc_event == AON_EVENT_IO) {
    HWREG(AON_RTC_BASE + AON_RTC_O_CH1CAPT) = (uint32_t)(rtc_value(t_us) >> 16);
    HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS) |= AON_RTC_EVFLAGS_CH1;
  }
  io_event = true;
  if (!cb_pending) { cb_pending = true; cb_at = t_us + edge_latency_us; }
}

#define NSCHED 32
static struct { uint64_t t; bool closed; } sched[NSCHED];
static unsigned nsched;

/* ---- GPIO/IOC/PRCM/AON-AUX wake-up (bootloader) -------------------------------------------- */
static bool aux_on = true, shutdown_latched;
void GPIO_writeDio(uint32_t dio, uint32_t v) {
  if (dio < NPIN) pin[dio].out = v ? 1u : 0u;
  if (dio == BOARD_LED_DIO) { led_writes++; if (io_frozen || pad_sleep) frozen_led_writes++; }
}
void IOCPortConfigureSet(uint32_t dio, uint32_t port, uint32_t cfg) {
  if (dio >= NPIN) return;
  static const uint32_t pull[4] = {0u, 2u, 1u, 0u};  /* IOC PULL_CTL -> PIN driver encoding */
  pin[dio].pull = pull[(cfg >> 13) & 3u];
  pin[dio].ie = (cfg & IOC_INPUT_ENABLE) != 0;
  pin[dio].irq = 0;
  pin[dio].mux = port == IOC_PORT_GPIO ? -1 : (int32_t)port;
}
void IOCPinTypeGpioOutput(uint32_t dio) { if (dio < NPIN) { pin[dio].out_en = true; pin[dio].mux = -1; } }
void IOCPinTypeUart(uint32_t base, uint32_t rx, uint32_t tx, uint32_t cts, uint32_t rts) {
  (void)base; (void)rx; (void)cts; (void)rts;
  if (tx < NPIN) pin[tx].mux = IOC_PORT_MCU_UART0_TX;
  tx_pin_check();
}
void PRCMPowerDomainOn(uint32_t d) { (void)d; }
void PRCMPowerDomainOff(uint32_t d) { domains_off |= d; op(OP_DOMAINS_OFF); }
uint32_t PRCMPowerDomainStatus(uint32_t d) { (void)d; return PRCM_DOMAIN_POWER_ON; }
void PRCMPeripheralRunEnable(uint32_t p) { (void)p; }
void PRCMLoadSet(void) {}
bool PRCMLoadGet(void) { return true; }
void PRCMMcuPowerOff(void) { op(OP_MCU_POWER_OFF); }
void PRCMDeepSleep(void) { op(OP_DEEP_SLEEP); host_halt(HOST_HALT_DEEP_SLEEP); }
void AONWUCAuxWakeupEvent(uint32_t mode) {
  if (mode == AONWUC_AUX_WAKEUP) { aux_on = true; op(OP_AUX_WAKE); } else op(OP_AUX_ALLOW_SLEEP);
}
/* JTAG power domain: on after a debugger session (the model starts with it on, as after
   flashing); AONWUCJtagPowerOff() switches it off (no debugger attached in the model). */
static bool jtag_pd = true;
uint32_t AONWUCPowerStatusGet(void) { return (aux_on ? AONWUC_AUX_POWER_ON : 0u) | (jtag_pd ? AONWUC_JTAG_POWER_ON : 0u); }
void AONWUCJtagPowerOff(void) { jtag_pd = false; }
void AONWUCShutDownEnable(void) { shutdown_latched = true; pad_sleep = io_frozen = true; op(OP_SHUTDOWN_EN); }
void AONIOCFreezeDisable(void) { io_frozen = false; op(OP_IOC_UNLATCH); }  /* IOCLATCH only */
void PowerCtrlPadSleepDisable(void) { pad_sleep = false; op(OP_IO_UNFREEZE); }  /* SLEEPCTL only */
void AUXWUCPowerCtrl(uint32_t mode) { if (mode == AUX_WUC_POWER_OFF) { aux_on = false; op(OP_AUX_POWER_OFF); } }

static uint32_t handoff_sp, handoff_pc, handoff_vtor;
void host_handoff(uint32_t sp, uint32_t pc) {
  handoff_sp = sp; handoff_pc = pc; handoff_vtor = HWREG(NVIC_VTABLE);
  host_halt(HOST_HALT_HANDOFF);
}

/* ---- UART -------------------------------------------------------------------------------------- */
static bool uart_en;
static uint8_t uart_out[65536];
static uint32_t uart_len, uart_bad;
void UARTConfigSetExpClk(uint32_t b, uint32_t clk, uint32_t baud, uint32_t cfg) {
  (void)b; (void)clk; (void)baud; (void)cfg;
  if (!uart_dep) uart_bad++;
}
void UARTEnable(uint32_t b) { (void)b; if (!uart_dep) uart_bad++; uart_en = true; tx_pin_check(); }
void UARTDisable(uint32_t b) { (void)b; uart_en = false; tx_pin_check(); }
bool UARTBusy(uint32_t b) { (void)b; return false; }
void UARTCharPut(uint32_t b, uint8_t c) {
  (void)b;
  if (!uart_dep || !uart_en || pin[BOARD_UART_TX_DIO].mux != IOC_PORT_MCU_UART0_TX) { uart_bad++; return; }
  if (uart_len < sizeof uart_out) uart_out[uart_len++] = c;
  run_until(t_us + 87u, false);  /* one character at 115200 baud; interrupts that come due meanwhile run */
}

/* ---- ClockP (NoRTOS, 10 us ticks) ----------------------------------------------------------- */
/* Several instances (the RTC guard timer, the contact simulator's player), told apart by their
   ClockP_Struct. */
#define NCLK 2u
static struct {
  ClockP_Handle h;
  ClockP_Fxn fn;
  uintptr_t arg;
  bool active;
  uint32_t ticks;
  uint64_t deadline;
} clks[NCLK];
static unsigned nclk;
static unsigned clk_of(ClockP_Handle h) {
  for (unsigned i = 0; i < nclk; ++i) if (clks[i].h == h) return i;
  host_halt(HOST_HALT_MODEL);  /* not constructed */
  return 0;
}
uint32_t ClockP_getSystemTickPeriod(void) { return 10u; }
void ClockP_Params_init(ClockP_Params *p) { p->startFlag = false; p->period = 0; p->arg = 0; }
ClockP_Handle ClockP_construct(ClockP_Struct *s, ClockP_Fxn f, uint32_t timeout, ClockP_Params *p) {
  unsigned i = 0;
  while (i < nclk && clks[i].h != (ClockP_Handle)s) ++i;
  if (i == NCLK) host_halt(HOST_HALT_MODEL);
  if (i == nclk) nclk++;
  clks[i].h = (ClockP_Handle)s; clks[i].fn = f; clks[i].ticks = timeout; clks[i].arg = p ? p->arg : 0;
  clks[i].active = false;
  return (ClockP_Handle)s;
}
void ClockP_setTimeout(ClockP_Handle h, uint32_t ticks) { clks[clk_of(h)].ticks = ticks; }
/* The instance that is due first, or NCLK. */
static unsigned clk_next(void) {
  unsigned best = NCLK;
  for (unsigned i = 0; i < nclk; ++i)
    if (clks[i].active && (best == NCLK || clks[i].deadline < clks[best].deadline)) best = i;
  return best;
}
/* The compare ClockP programs (CH0CMP) for its earliest timeout, and its mirror: a compare the
   firmware moved, or a match dropped by clockp_drop_next, stalls ClockP (ch0_dropped) until the
   RTC interrupt is posted. clk_latency_us: RTC interrupt -> ClockP work (the NoRTOS SWI). */
static uint32_t ch0_mirror, clk_latency_us;
static bool ch0_dropped, ch0_drop_next;
static void clk_program(void) {  /* TimerP_setNextTick(): the earliest timeout's compare */
  const unsigned i = clk_next();
  if (i < NCLK) RTC_REG(AON_RTC_O_CH0CMP) = (uint32_t)cmp_full(clks[i].deadline);
  ch0_mirror = RTC_REG(AON_RTC_O_CH0CMP);
  ch0_dropped = false;
}
static void clk_check(void) {
  if (RTC_REG(AON_RTC_O_CH0CMP) != ch0_mirror) { ch0_dropped = true; ch0_mirror = RTC_REG(AON_RTC_O_CH0CMP); }
}
/* ClockP counts on the RTC: a timeout of d LF-clock microseconds lasts d / (1 + lf_ppm 1e-6). A
   timeout earlier than every other one reprograms the compare. */
void ClockP_start(ClockP_Handle h) {
  const unsigned i = clk_of(h);
  clks[i].active = true;
  clks[i].deadline = t_us + (uint64_t)clks[i].ticks * 10u * 1000000u / (uint64_t)(1000000 + lf_ppm);
  if (clk_next() == i) clk_program();
}
void ClockP_stop(ClockP_Handle h) { clks[clk_of(h)].active = false; }
/* 0 while the earliest timeout is overdue and not yet serviced (stalled or in its service
   latency), else the ClockP ticks (10 us) to it. */
uint32_t ClockP_getTicksUntilInterrupt(void) {
  const unsigned i = clk_next();
  if (i == NCLK) return 0x7FFFFFFFu;
  if (clks[i].deadline <= t_us) return 0u;
  return (uint32_t)((clks[i].deadline - t_us + 9u) / 10u);
}
/* When the earliest timeout is to be serviced (UINT64_MAX: stalled or none). */
static uint64_t clk_wake(void) {
  clk_check();
  const unsigned i = clk_next();
  if (i == NCLK || ch0_dropped) return UINT64_MAX;
  return ch0_drop_next ? clks[i].deadline : clks[i].deadline + clk_latency_us;
}
static bool clk_deliverable(void) {
  const uint64_t w = clk_wake();
  if (w > t_us) return false;
  if (ch0_drop_next) { ch0_drop_next = false; ch0_dropped = true; return false; }  /* the match is lost */
  return true;
}

/* ---- RF driver and radio ---------------------------------------------------------------- */
static struct {
  RF_Callback cb;
  RF_Handle h;
  bool busy, powered, tx_pending, has_fs, has_rx, rx_frame;
  uint64_t tx_end, end;
  uint32_t posts, flushes;
} rf;
#define HOST_TX_START_LAG_US 320u  /* start trigger -> first preamble bit (main.c TX_START_LAG_US) */
static uint8_t rx_queued[LINK_FRAME_MAX];  /* frame for the next RX window, [0] = length byte */
static bool rx_is_queued;
static int8_t rx_rssi = -60;
#define NTX 4096
static uint8_t tx_type[NTX];
static uint8_t tx_len[NTX];    /* the frame's length byte */
static uint16_t tx_age[NTX];   /* TRIGGERED: age_us of the frame, else 0xFFFF */
static uint64_t tx_time[NTX];
static uint32_t ntx;
#define NRX 1024
static uint64_t rx_time[NRX];  /* RX windows: start (after any TX in the chain) and length */
static uint32_t rx_window[NRX], nrx;
static uint8_t tail_last[LINK_TAIL_LEN];  /* status tail of the last HELLO / HEARTBEAT that carried one */
static uint32_t ntail;
static uint8_t rxq_last[LINK_RXQ_LEN];    /* RX quality block of the last frame that carried one */
static uint32_t nrxq;
static uint8_t dcdc_last[LINK_DCDC_BLOCK_LEN];  /* DC/DC block (the last bytes of the body) of the last frame with LINK_P_DCDC */
static uint32_t ndcdc;
static uint8_t frame_buf[LINK_FRAME_MAX];  /* queue_frame(): written by the test */

static uint32_t rf_powerup_us = 1000u;  /* radio power-up + XOSC_HF from sleep (set_rf_powerup) */
/* set_rssi_first: the first valid CMD_GET_RSSI reading of each RX post returns rssi_first (the
   receiver start that versions 13-15 logged as 0 dBm). */
static bool rssi_first_on, rssi_first_due;
static int8_t rssi_first;
/* set_rf_fault: the next rf_post_fail posts fail (-1), the next rf_fs_fail CMD_FS end with an error status. */
static uint32_t rf_post_fail, rf_fs_fail;
static uint32_t hello_reset = 0xFFFFFFFFu;  /* reset_reason (body byte 8) of the last HELLO sent */
void RF_Params_init(RF_Params *p) { p->nInactivityTimeout = 0; }
RF_Handle RF_open(RF_Object *o, RF_Mode *m, RF_RadioSetup *s, RF_Params *p) { (void)m; (void)s; (void)p; rf.h = o; return o; }
RF_CmdHandle RF_postCmd(RF_Handle h, RF_Op *op_, RF_Priority pri, RF_Callback cb, RF_EventMask mask) {
  (void)pri; (void)mask;
  if (rf.busy) return -1;
  if (rf_post_fail) { rf_post_fail--; return -1; }
  uint64_t t = t_us + (rf.powered ? 50u : rf_powerup_us);  /* radio power-up + XOSC_HF from sleep */
  rf.has_fs = rf.has_rx = rf.tx_pending = rf.rx_frame = false;
  for (unsigned n = 0; op_; ++n) {
    if (n == 4) host_halt(HOST_HALT_MODEL);
    if (op_ == (RF_Op *)&RF_cmdFs) {
      rf.has_fs = true; t += 100u;
    } else if (op_ == (RF_Op *)&RF_cmdPropTx) {
      /* Absolute start (rf_run's scheduled TX): the radio waits for the radio timer, then
         needs HOST_TX_START_LAG_US to the first preamble bit (main.c TX_START_LAG_US, measured
         on the CC1310); a time already passed starts at once (pastTrig). The RAT is taken as
         true time here. */
      if (RF_cmdPropTx.startTrigger.triggerType == TRIG_ABSTIME) {
        const int32_t ahead = (int32_t)(RF_cmdPropTx.startTime - RF_getCurrentTime()) / 4;
        const uint64_t at = t_us + (ahead > 0 ? (uint64_t)ahead : 0u) + HOST_TX_START_LAG_US;
        if (at > t) t = at;
      }
      if (ntx < NTX) {
        const uint8_t *f = RF_cmdPropTx.pPkt;  /* frame after its length byte: type, id[4], seq, body */
        tx_type[ntx] = RF_cmdPropTx.pktLen ? f[0] : 0u;
        tx_len[ntx] = (uint8_t)RF_cmdPropTx.pktLen;
        tx_age[ntx] = RF_cmdPropTx.pktLen >= 10u && f[0] == LINK_T_TRIGGERED ? (uint16_t)(f[8] | f[9] << 8) : 0xFFFFu;
        tx_time[ntx] = t;
        ntx++;
      }
      {
        const uint8_t *f = RF_cmdPropTx.pPkt;
        const unsigned body = f[0] == LINK_T_HELLO ? LINK_BODY_HELLO : f[0] == LINK_T_HEARTBEAT ? LINK_BODY_HEARTBEAT : 0u;
        const unsigned tailed = LINK_HEADER_LEN + body + LINK_TAIL_LEN + LINK_CRC_LEN;
        if (f[0] == LINK_T_HELLO && RF_cmdPropTx.pktLen >= LINK_HEADER_LEN + LINK_BODY_HELLO) hello_reset = f[LINK_HEADER_LEN + 8u];
        if (body && RF_cmdPropTx.pktLen >= tailed) {
          for (unsigned i = 0; i < LINK_TAIL_LEN; ++i) tail_last[i] = f[LINK_HEADER_LEN + body + i];
          ntail++;
        }
        if (body && RF_cmdPropTx.pktLen >= tailed + LINK_RXQ_LEN && f[LINK_HEADER_LEN + body + LINK_TAIL_LEN] >= 1u) {
          for (unsigned i = 0; i < LINK_RXQ_LEN; ++i) rxq_last[i] = f[LINK_HEADER_LEN + body + LINK_TAIL_LEN + i];
          nrxq++;
        }
        if (body && RF_cmdPropTx.pktLen >= tailed + LINK_DCDC_BLOCK_LEN && (f[LINK_HEADER_LEN + body + 4u] & LINK_P_DCDC)) {
          const unsigned end = RF_cmdPropTx.pktLen - LINK_CRC_LEN;  /* the body ends here (pPkt starts after the length byte) */
          for (unsigned i = 0; i < LINK_DCDC_BLOCK_LEN; ++i) dcdc_last[i] = f[end - LINK_DCDC_BLOCK_LEN + i];
          ndcdc++;
        }
      }
      t += link_airtime_us(RF_cmdPropTx.pktLen);
      rf.tx_end = t; rf.tx_pending = true;
    } else if (op_ == (RF_Op *)&RF_cmdPropRx) {
      rf.has_rx = true;
      rssi_first_due = rssi_first_on;  /* set_rssi_first: the first reading of this RX */
      if (nrx < NRX) { rx_time[nrx] = t; rx_window[nrx] = RF_cmdPropRx.endTime / 4u; nrx++; }
      if (rx_is_queued) { rf.rx_frame = true; t += 200u + link_airtime_us(rx_queued[0]); }
      else t += RF_cmdPropRx.endTime / 4u;
    } else {
      host_halt(HOST_HALT_MODEL);
    }
    op_ = op_->condition.rule == COND_ALWAYS ? op_->pNextOp : NULL;
  }
  rf.end = t; rf.busy = true; rf.powered = true; rf.cb = cb; rf.h = h;
  rf.posts++;
  return (RF_CmdHandle)(rf.posts & 0x7FFFu);
}
static uint64_t rf_next(void) { return rf.tx_pending ? rf.tx_end : rf.end; }
static void rf_fire(void) {
  if (rf.tx_pending) {
    rf.tx_pending = false;
    RF_cmdPropTx.status = 0x3400u;  /* PROP_DONE_OK */
    in_tx_end = true;
    rf.cb(rf.h, 0, RF_EventCmdDone);  /* CMD_PROP_TX raises no TX_DONE */
    in_tx_end = false;
    return;
  }
  if (rf.has_fs) {
    RF_cmdFs.status = 0x0400u;  /* DONE_OK */
    if (rf_fs_fail) { rf_fs_fail--; RF_cmdFs.status = 0x0802u; }  /* set_rf_fault 2: an error status */
  }
  if (rf.has_rx) {
    if (rf.rx_frame) {
      rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)RF_cmdPropRx.pQueue->pCurrEntry;
      uint8_t *d = &e->data;
      for (unsigned i = 0; i <= rx_queued[0]; ++i) d[i] = rx_queued[i];
      d[rx_queued[0] + 1u] = (uint8_t)rx_rssi;
      e->status = DATA_ENTRY_FINISHED;
      rx_is_queued = false;
      if (RF_cmdPropRx.pOutput) {  /* the radio core's packet count (bUseCrc 0: every packet is "OK") */
        rfc_propRxOutput_t *o = (rfc_propRxOutput_t *)RF_cmdPropRx.pOutput;
        o->nRxOk++; o->lastRssi = rx_rssi;
      }
      RF_cmdPropRx.status = 0x3400u;
    } else {
      RF_cmdPropRx.status = 0x3402u;  /* PROP_DONE_RXTIMEOUT */
    }
  }
  rf.busy = false;
  rf.cb(rf.h, 0, RF_EventLastCmdDone);
}
RF_Stat RF_flushCmd(RF_Handle h, RF_CmdHandle ch, uint8_t mode) {
  (void)h; (void)ch; (void)mode;
  if (rf.busy) {
    rf.busy = rf.tx_pending = false;
    rf.flushes++;
    rf.cb(rf.h, 0, RF_EventCmdCancelled);
  }
  return RF_StatSuccess;
}
void RF_yield(RF_Handle h) { (void)h; if (!rf.busy) rf.powered = false; }
/* CMD_GET_RSSI: the channel level (set_rssi_air) while an RX runs; the driver's error value
   while the radio is not receiving (off, CMD_FS, or a TX still in front of the RX). */
static int8_t rssi_air = -100;
static uint32_t rssi_reads;
int8_t RF_getRssi(RF_Handle h) {
  (void)h;
  rssi_reads++;
  if (!(rf.busy && rf.has_rx && !rf.tx_pending)) return (int8_t)RF_GET_RSSI_ERROR_VAL;
  if (rssi_first_due) { rssi_first_due = false; return rssi_first; }
  return rssi_air;
}
/* Radio timer (4 MHz) from the RTC, as the driver computes it while the radio is off. */
uint32_t RF_getCurrentTime(void) {
  const uint64_t v = AONRTCCurrent64BitValueGet();
  return (uint32_t)((v >> 32) * 4000000u + (((v & 0xFFFFFFFFu) * 4000000u) >> 32));
}

/* ---- DC/DC: PWRCTL watch and faults -----------------------------------------------------------
   Every HWREG goes through host_reg(), so a write to AON_SYSCTL PWRCTL is noticed at the next register
   access, AON sync (synced: the AON_RTC SYNC read or SysCtrlAonSync()) or time advance. Each change is
   counted and logged (time, old, new, synced, radio busy, flash erases so far); a test preset
   (set_reg) is no change. The model never touches PWRCTL in standby: it is kept across standby.
   Faults (set_dcdc_fault): 1 no inductor: dcdc_fault_us after bit 2 went 0 -> 1 (0: when the change is
   noticed) a VDDR loss reset (HOST_HALT_VDDR_LOSS); 2 stuck: a clear of bit 2 does not take; 3 no
   take: a set of bit 2 does not take. */
#define PWRCTL_ADDR (AON_SYSCTL_BASE + AON_SYSCTL_O_PWRCTL)
#define NPWR_LOG 32u
static struct { uint64_t t; uint32_t old, val, erases; uint8_t synced, busy; } pwr_log[NPWR_LOG];
static uint32_t pwr_seen, pwr_changes, pwr_unsynced, pwr_busy, pwr_rise2, pwr_bit0;
static uint64_t pwr_on_us, pwr_on_since;
static uint32_t dcdc_fault, dcdc_fault_us;
static int pwr_slot = -1;  /* index of PWRCTL in the register table, once it exists */
static void pwrctl_watch(bool synced) {
  if (pwr_slot < 0) {
    for (unsigned i = 0; i < nreg; ++i) if (reg_addr[i] == PWRCTL_ADDR) pwr_slot = (int)i;
    if (pwr_slot < 0) return;
  }
  uint32_t v = reg_val[pwr_slot];
  if (v == pwr_seen) return;
  const uint32_t old = pwr_seen;
  if (dcdc_fault == 2u && (old & 4u) && !(v & 4u)) v |= 4u;  /* the clear of bit 2 does not take */
  if (dcdc_fault == 3u && !(old & 4u) && (v & 4u)) v &= ~4u; /* the set of bit 2 does not take */
  reg_val[pwr_slot] = v;
  pwr_seen = v;
  if (v == old) return;
  if (pwr_changes < NPWR_LOG) {
    pwr_log[pwr_changes].t = t_us; pwr_log[pwr_changes].old = old; pwr_log[pwr_changes].val = v;
    pwr_log[pwr_changes].erases = erases; pwr_log[pwr_changes].synced = synced; pwr_log[pwr_changes].busy = rf.busy;
  }
  pwr_changes++;
  if (!synced) pwr_unsynced++;
  if (rf.busy) pwr_busy++;
  if (v & 1u) pwr_bit0++;
  if (!(old & 4u) && (v & 4u)) {
    pwr_rise2++;
    pwr_on_since = t_us;
    if (dcdc_fault == 1u) {
      if (!dcdc_fault_us) host_halt(HOST_HALT_VDDR_LOSS);
      vddr_loss_at = t_us + dcdc_fault_us;
    }
  }
  if ((old & 4u) && !(v & 4u)) pwr_on_us += t_us - pwr_on_since;
}

/* ---- Event delivery, idle ------------------------------------------------------------------ */
static bool delivering;
static void deliver_due(void) {
  if (masked || delivering) return;
  delivering = true;
  for (;;) {
    if (prog0_level()) irq[INT_AON_PROG0].pending = true;  /* the NVIC latches a high source */
    if (nsched && sched[0].t <= t_us) {
      const bool closed = sched[0].closed;
      for (unsigned i = 1; i < nsched; ++i) sched[i - 1] = sched[i];
      nsched--;
      contact_change(closed);
    } else if (cb_pending && cb_at <= t_us) {
      cb_pending = false;
      io_event = false;  /* the PIN driver's HWI clears the IOC edge flag */
      if (pin_cb) pin_cb(pin_handle, BOARD_CONTACT_DIO);
    } else if (irq[INT_AON_RTC_COMB].pending) {
      /* The RTC interrupt (posted by the guard): ClockP services what is due and programs the
         compare again, which ends a stall. */
      irq[INT_AON_RTC_COMB].pending = false;
      clk_program();
    } else if (clk_deliverable()) {
      const unsigned i = clk_next();
      clks[i].active = false;
      RTC_REG(AON_RTC_O_EVFLAGS) &= ~AON_RTC_EVFLAGS_CH0;  /* TimerP's interrupt clears the event */
      clks[i].fn(clks[i].arg);
      clk_program();
    } else if (rf.busy && rf_next() <= t_us) {
      rf_fire();
    } else if (ch2_next() <= t_us) {
      ch2_fire();
    } else if (prog0_ready()) {
      /* AON_PROG0 (the guard), level-triggered: it pends again while its source stays high. The
         interrupt control state shows PendSV while a ClockP timeout waits in its service latency. */
      irq[INT_AON_PROG0].pending = false;
      if (t_us - storm_t > 1000u) { storm_t = t_us; storm_n = 0; }
      if (++storm_n > 100u) host_halt(HOST_HALT_STORM);
      prog0_calls++;
      const unsigned c = clk_next();
      HWREG(NVIC_INT_CTRL) = c < NCLK && !ch0_dropped && clks[c].deadline <= t_us ? NVIC_INT_CTRL_PEND_SV : 0u;
      irq[INT_AON_PROG0].fn(irq[INT_AON_PROG0].arg);
      HWREG(NVIC_INT_CTRL) = 0u;
    } else {
      break;
    }
  }
  delivering = false;
}

static uint64_t next_event(void) {
  uint64_t next = UINT64_MAX;
  if (nsched) next = sched[0].t;
  if (cb_pending && cb_at < next) next = cb_at;
  const uint64_t c = clk_wake();
  if (c < next) next = c;
  if (rf.busy && rf_next() < next) next = rf_next();
  const uint64_t g = ch2_next();
  if (g < next) next = g;
  if (irq[INT_AON_RTC_COMB].pending || prog0_ready()) next = t_us;
  return next;
}

/* The source that ends a standby sets its RTC event flag before the exit notification: the
   ClockP compare (channel 0) or the guard (channel 2); a contact edge set channel 1 already
   (capture). */
static void standby_wake_flags(void) {
  const unsigned i = clk_next();
  if (i < NCLK && !ch0_dropped && clks[i].deadline <= t_us) RTC_REG(AON_RTC_O_EVFLAGS) |= AON_RTC_EVFLAGS_CH0;
  if (ch2_next() <= t_us) ch2_fire();
}

/* Time passes up to `until`; with interrupts unmasked, each callback runs at its due time. */
static void run_until(uint64_t until, bool standby) {
  for (uint64_t next; !masked && (next = next_event()) <= until;) {
    if (next > t_us) advance(next - t_us, standby);
    deliver_due();
  }
  if (until > t_us) advance(until - t_us, standby);
  deliver_due();
}

/* Called with interrupts masked (IDLE_WHILE): sleeps until the next event, then lets the
   interrupt callbacks run as the real wake-up would after the caller unmasks. Standby (radio
   powered down, nothing blocks it, more than 1 ms to go, no ClockP timeout overdue) calls the
   power notifications around it, still masked. With nothing to wake it, standby hangs (the
   watchdog does not count there: the ClockP hang), while WFI or TI's idle mode ends in a
   watchdog reset if the watchdog runs. A ClockP match the test drops (clockp_drop_next) does not
   end a standby: no wake-up, no event flag. */
void Power_idleFunc(void) {
  uint64_t next = next_event();
  const bool standby = !rf.powered && !standby_blocked && !standby_constraints && next - t_us > 1000u &&
                       ClockP_getTicksUntilInterrupt() != 0u;
  if (next == UINT64_MAX) {
    if (!standby) advance(10000000u, false);  /* the watchdog (reset 4 s after its last feed) halts it here */
    host_halt(HOST_HALT_IDLE_FOREVER);
  }
  if (next > t_us) {
    if (standby) {
      notify_enter++;
      notify(PowerCC26XX_ENTERING_STANDBY);
      for (;;) {
        advance(next - t_us, true);
        if (!ch0_drop_next || clk_wake() > t_us) break;
        ch0_drop_next = false;  /* the match is lost: the standby goes on until the next source */
        ch0_dropped = true;
        next = next_event();
        if (next == UINT64_MAX) host_halt(HOST_HALT_IDLE_FOREVER);  /* the hang */
        if (next <= t_us) break;
      }
      standbys++;
      standby_wake_flags();
      notify_awake++;
      notify(PowerCC26XX_AWAKE_STANDBY);
    } else {
      advance(next - t_us, false);
    }
  }
  const bool was = masked;
  masked = false;
  deliver_due();
  masked = was;
}

/* ---- Exports for the test ------------------------------------------------------------------- */
HOST_EXPORT(time_us) uint64_t h_time_us(void) { return t_us; }
/* Busy time: the CPU runs (the watchdog counts); interrupts are delivered on time. */
HOST_EXPORT(busy) void h_busy(uint32_t us) { run_until(t_us + us, false); }
/* Standby time: the watchdog does not count. */
HOST_EXPORT(standby) void h_standby(uint32_t us) { run_until(t_us + us, true); }
HOST_EXPORT(set_contact) void h_set_contact(uint32_t closed) { contact_change(closed != 0); deliver_due(); }
HOST_EXPORT(contact_at) void h_contact_at(uint64_t t, uint32_t closed) {
  if (nsched == NSCHED) host_halt(HOST_HALT_MODEL);
  unsigned i = nsched++;
  while (i && sched[i - 1].t > t) { sched[i] = sched[i - 1]; --i; }
  sched[i].t = t; sched[i].closed = closed != 0;
}
HOST_EXPORT(set_edge_latency) void h_set_edge_latency(uint32_t us) { edge_latency_us = us; }
HOST_EXPORT(set_capture_disabled) void h_set_capture_disabled(uint32_t off) { capture_disabled = off != 0; }
HOST_EXPORT(flash_refuse) void h_flash_refuse(uint32_t addr) { flash_refuse = addr; }
HOST_EXPORT(set_vdds) void h_set_vdds(uint32_t idle_mv, uint32_t tx_mv) { vdds_idle_mv = idle_mv; vdds_tx_mv = tx_mv; }
HOST_EXPORT(set_rf_powerup) void h_set_rf_powerup(uint32_t us) { rf_powerup_us = us; }
HOST_EXPORT(set_rssi_air) void h_set_rssi_air(int32_t dbm) { rssi_air = (int8_t)dbm; }
/* The first valid RSSI reading of each RX post returns dbm (on = 0: off). Test instrument, no model time. */
HOST_EXPORT(set_rssi_first) void h_set_rssi_first(uint32_t on, int32_t dbm) { rssi_first_on = on != 0; rssi_first = (int8_t)dbm; }
/* Byte i of the RX quality block of the last frame that carried one (stat 40 counts them). */
HOST_EXPORT(rxq_byte) uint32_t h_rxq_byte(uint32_t i) { return i < LINK_RXQ_LEN ? rxq_last[i] : 0xFFFFFFFFu; }
/* Byte i of the DC/DC block of the last frame whose tail carried LINK_P_DCDC (stat 47 counts them). */
HOST_EXPORT(dcdc_block) uint32_t h_dcdc_block(uint32_t i) { return i < LINK_DCDC_BLOCK_LEN ? dcdc_last[i] : 0xFFFFFFFFu; }
HOST_EXPORT(tx_len) uint32_t h_tx_len(uint32_t i) { return i < ntx ? tx_len[i] : 0xFFFFFFFFu; }
HOST_EXPORT(rssi_reads) uint32_t h_rssi_reads(void) { return rssi_reads; }
HOST_EXPORT(set_temp) void h_set_temp(int32_t c) { temp_c = c; }
HOST_EXPORT(set_standby_blocked) void h_set_standby_blocked(uint32_t b) { standby_blocked = b != 0; }
HOST_EXPORT(constraint) uint32_t h_constraint(uint32_t id) { return id < NCONSTRAINT ? constraints[id] : 0xFFFFFFFFu; }
/* Constraint event log: the number of events (may exceed the NCONS_LOG kept), and event i: k 0 time
   (ms), 1 constraint id, 2 set (1) or released (0). */
HOST_EXPORT(cons_log_n) uint32_t h_cons_log_n(void) { return ncons_log; }
HOST_EXPORT(cons_log) uint32_t h_cons_log(uint32_t i, uint32_t k) {
  if (i >= NCONS_LOG || i >= ncons_log) return 0xFFFFFFFFu;
  return k == 0 ? (uint32_t)(cons_log[i].t / 1000u) : k == 1 ? cons_log[i].id : cons_log[i].set;
}
HOST_EXPORT(set_probe_id) void h_set_probe_id(uint32_t id) { HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_0) = id; }
HOST_EXPORT(set_lf_ppm) void h_set_lf_ppm(int32_t ppm) { lf_ppm = ppm; }
/* Guard model on (RTC channel 2 events, AON_PROG0) with the JTAG event at this level; the
   AON_PROG0 routing starts at its reset default (the JTAG event) unless already written. */
HOST_EXPORT(set_guard_model) void h_set_guard_model(uint32_t on, uint32_t jtag_level) {
  guard_model = on != 0;
  jtag_event = jtag_level != 0;
  if (!HWREG(AON_EVENT_BASE + AON_EVENT_O_EVTOMCUSEL)) HWREG(AON_EVENT_BASE + AON_EVENT_O_EVTOMCUSEL) = 0x002B2B2Bu;
}
HOST_EXPORT(irq_pend) void h_irq_pend(uint32_t n) { irq[irq_index((int)n)].pending = true; }
HOST_EXPORT(set_jtag_pd) void h_set_jtag_pd(uint32_t on) { jtag_pd = on != 0; }
/* The next ClockP compare match is lost (a stall), until the RTC interrupt is posted. */
HOST_EXPORT(clockp_drop_next) void h_clockp_drop_next(void) { ch0_drop_next = true; }
HOST_EXPORT(clockp_service_latency) void h_clockp_service_latency(uint32_t us) { clk_latency_us = us; }
HOST_EXPORT(fail_pin_open) void h_fail_pin_open(uint32_t f) { pin_open_fails = f != 0; }
HOST_EXPORT(set_io_frozen) void h_set_io_frozen(uint32_t f) { io_frozen = f != 0; }
HOST_EXPORT(set_pad_sleep) void h_set_pad_sleep(uint32_t f) { pad_sleep = f != 0; }
/* DIO state: bit 0 output enabled, 1 output level, 2-3 pull (0 none, 1 up, 2 down), 4 input
   buffer on, 5-7 edge interrupt, 8 muxed to a peripheral. */
HOST_EXPORT(pin_state) uint32_t h_pin_state(uint32_t dio) {
  if (dio >= NPIN) return 0xFFFFFFFFu;
  return (uint32_t)pin[dio].out_en | pin[dio].out << 1 | pin[dio].pull << 2 | (uint32_t)pin[dio].ie << 4 |
         pin[dio].irq << 5 | (uint32_t)(pin[dio].mux > 0) << 8;  /* -1 and IOC_PORT_GPIO (0): GPIO */
}
HOST_EXPORT(tx_age) uint32_t h_tx_age(uint32_t i) { return i < ntx ? tx_age[i] : 0xFFFFFFFFu; }
HOST_EXPORT(rx_time) uint64_t h_rx_time(uint32_t i) { return i < nrx ? rx_time[i] : 0u; }
HOST_EXPORT(rx_window) uint32_t h_rx_window(uint32_t i) { return i < nrx ? rx_window[i] : 0xFFFFFFFFu; }
HOST_EXPORT(wdt_forget) void h_wdt_forget(void) { wdt.inten = wdt.resen = wdt.locked = false; }
/* The longest WDT-counted run without a feed (wdt(12)) starts again from the current run. */
HOST_EXPORT(wdt_max_clear) void h_wdt_max_clear(void) { wdt.max_run_us = wdt.run_us; }
HOST_EXPORT(set_time_limit) void h_set_time_limit(uint32_t ms) { time_limit_us = (uint64_t)ms * 1000u; }
HOST_EXPORT(reg) uint32_t h_reg(uint32_t addr) { return HWREG(addr); }
/* A test preset of PWRCTL is no change for the PWRCTL watch. */
HOST_EXPORT(set_reg) void h_set_reg(uint32_t addr, uint32_t v) {
  HWREG(addr) = v;
  if (addr != PWRCTL_ADDR) return;
  if ((v & 4u) && !(pwr_seen & 4u)) pwr_on_since = t_us;  /* the time with bit 2 set counts, the change does not */
  if (!(v & 4u) && (pwr_seen & 4u)) pwr_on_us += t_us - pwr_on_since;
  pwr_seen = v;
}
/* DC/DC faults (see "DC/DC: PWRCTL watch and faults"): kind 0 none, 1 no inductor (VDDR loss delay_us after
   bit 2 rises, 0 = at once), 2 stuck (a clear of bit 2 does not take), 3 no take (a set does not take). */
HOST_EXPORT(set_dcdc_fault) void h_set_dcdc_fault(uint32_t kind, uint32_t delay_us) { dcdc_fault = kind; dcdc_fault_us = delay_us; }
/* Radio faults: kind 1 the next n RF_postCmd fail (-1), kind 2 the next n CMD_FS end with an error status. */
HOST_EXPORT(set_rf_fault) void h_set_rf_fault(uint32_t kind, uint32_t n) { if (kind == 1u) rf_post_fail = n; else rf_fs_fail = n; }
/* PWRCTL change i (stat 41 counts them, the first 32 kept): k 0 time (ms), 1 old, 2 new, 3 synced, 4 radio
   busy, 5 flash erases before it, 6 time (us, low 32 bits). */
HOST_EXPORT(pwr_log) uint32_t h_pwr_log(uint32_t i, uint32_t k) {
  if (i >= NPWR_LOG || i >= pwr_changes) return 0xFFFFFFFFu;
  switch (k) {
    case 0: return (uint32_t)(pwr_log[i].t / 1000u);
    case 1: return pwr_log[i].old;
    case 2: return pwr_log[i].val;
    case 3: return pwr_log[i].synced;
    case 4: return pwr_log[i].busy;
    case 5: return pwr_log[i].erases;
    default: return (uint32_t)pwr_log[i].t;
  }
}
/* reset_reason of the last HELLO sent (0xFFFFFFFF: none yet). */
HOST_EXPORT(hello_reset_reason) uint32_t h_hello_reset_reason(void) { return hello_reset; }
HOST_EXPORT(rtc_capture_value) uint32_t h_rtc_capture_value(uint64_t t) { return (uint32_t)(rtc_value(t) >> 16); }
/* A WAKE for probe id (0 = the FCFG1 id) in the next RX window. */
HOST_EXPORT(queue_wake) void h_queue_wake(uint32_t id) {
  link_encode_wake(rx_queued, id ? id : HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_0), 1u);
  rx_is_queued = true;
}
/* Any station frame written to frame_buf() (n bytes, [0] = length byte) for the next RX window. */
HOST_EXPORT(frame_buf) uint32_t h_frame_buf(void) { return (uint32_t)(uintptr_t)frame_buf; }
HOST_EXPORT(queue_frame) void h_queue_frame(uint32_t n) {
  if (n > sizeof rx_queued || n != frame_buf[0] + 1u) host_halt(HOST_HALT_MODEL);
  for (uint32_t i = 0; i < n; ++i) rx_queued[i] = frame_buf[i];
  rx_is_queued = true;
}
/* Byte i of the status tail of the last HELLO / HEARTBEAT that carried one (stat 31 counts them). */
HOST_EXPORT(tail_byte) uint32_t h_tail_byte(uint32_t i) { return i < LINK_TAIL_LEN ? tail_last[i] : 0xFFFFFFFFu; }
HOST_EXPORT(tx_type) uint32_t h_tx_type(uint32_t i) { return i < ntx ? tx_type[i] : 0xFFFFFFFFu; }
HOST_EXPORT(tx_time) uint64_t h_tx_time(uint32_t i) { return i < ntx ? tx_time[i] : 0u; }
HOST_EXPORT(op_at) uint32_t h_op_at(uint32_t i) { return i < nops ? ops[i] : 0u; }
HOST_EXPORT(uart_byte) uint32_t h_uart_byte(uint32_t i) { return i < uart_len ? uart_out[i] : 0u; }
/* Watchdog state: 0 running, 1 reset enabled, 2 stall, 3 locked, 4 reload, 5 clears (feeds),
   6 starts, 7 writes while locked, 8 resets, 9 last feed time (ms), 10 reset time (ms),
   11 half ticks to the next time-out, 12 the longest WDT-counted time without a feed (ms, since
   the start or wdt_max_clear). */
HOST_EXPORT(wdt) uint32_t h_wdt(uint32_t i) {
  switch (i) {
    case 0: return wdt.inten;
    case 1: return wdt.resen;
    case 2: return wdt.stall;
    case 3: return wdt.locked;
    case 4: return wdt.load;
    case 5: return wdt.clears;
    case 6: return wdt.starts;
    case 7: return wdt.locked_writes;
    case 8: return wdt.resets;
    case 9: return (uint32_t)(wdt.last_clear_us / 1000u);
    case 10: return (uint32_t)(wdt.reset_us / 1000u);
    case 12: return (uint32_t)(wdt.max_run_us / 1000u);
    default: return (uint32_t)wdt.count_h;
  }
}
/* Model statistics. */
HOST_EXPORT(stat) uint32_t h_stat(uint32_t i) {
  switch (i) {
    case 0: return halt_reason;
    case 1: return sysresets;
    case 2: return ntx;
    case 3: return rf.posts;
    case 4: return erases;
    case 5: return flash_errors;
    case 6: return nops;
    case 7: return domains_off;
    case 8: return shutdown_latched;
    case 9: return pin[BOARD_LED_DIO].out;
    case 10: return led_writes;
    case 11: return handoff_sp;
    case 12: return handoff_pc;
    case 13: return handoff_vtor;
    case 14: return uart_len;
    case 15: return uart_bad;
    case 16: return uart_dep;
    case 17: return tx_pin_level();
    case 18: return tx_pin_lows;
    case 19: return (uint32_t)(standby_us / 1000u);
    case 20: return (uint32_t)(idle_us / 1000u);
    case 21: return aux_on;
    case 22: return rx_is_queued;
    case 23: return HWREG(AON_EVENT_BASE + AON_EVENT_O_MCUWUSEL);
    case 24: return HWREG(AON_EVENT_BASE + AON_EVENT_O_AUXWUSEL);
    case 25: return rf.flushes;
    case 26: return nrx;
    case 27: return pin_init_entries;
    case 28: return io_frozen;
    case 29: return frozen_led_writes;
    case 30: return pad_sleep;
    case 31: return ntail;
    case 32: return standbys;
    case 33: return notify_enter;
    case 34: return notify_awake;
    case 35: return prog0_calls;
    case 36: return comb_posts;
    case 37: return ch2_events;
    case 38: return (uint32_t)irq[INT_AON_PROG0].constructed | (uint32_t)irq[INT_AON_PROG0].enabled << 1 |
                    (uint32_t)irq[INT_AON_PROG0].pending << 2;
    case 39: return jtag_pd;
    case 40: return nrxq;
    /* PWRCTL watch: changes, changes not at an AON sync, changes while a radio command ran, rises of bit 2
       (DCDC_ACTIVE), changes to a value with bit 0 (DCDC_EN) set, time with bit 2 set (ms). */
    case 41: return pwr_changes;
    case 42: return pwr_unsynced;
    case 43: return pwr_busy;
    case 44: return pwr_rise2;
    case 45: return pwr_bit0;
    case 46: return (uint32_t)((pwr_on_us + ((pwr_seen & 4u) ? t_us - pwr_on_since : 0u)) / 1000u);
    case 47: return ndcdc;  /* frames with the DC/DC block (LINK_P_DCDC) */
    default: return 0;
  }
}
