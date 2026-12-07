/* HOST TEST ONLY. Behaviour of the host SDK model (host_sdk.h) that runs app/main.c and
   bootloader/boot.c in WebAssembly for tests/verify_mkimage.py.

   Time is a 64-bit microsecond count since power-on. It advances only when the firmware
   lets it: each AON RTC read costs 1 us, CPUdelay() its delay, a flash erase 10 ms, and
   Power_idleFunc() jumps to the next event (timer, radio, scheduled contact change). The
   idle function decides standby (radio powered down, nothing blocks standby) or idle; the
   watchdog counts everywhere except in standby. Interrupt callbacks (PIN, RF, ClockP) run
   when the firmware unmasks interrupts, sleeps, or busy-waits in CPUdelay().

   The LF clock (SCLK_LF: RTC, RTC capture, ClockP) may run off by set_lf_ppm() parts per
   million, as an RC oscillator does between calibrations; the CPU clock, the radio timer
   (RX windows) and air times stay exact (crystal or calibrated RCOSC_HF).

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
static uint32_t halt_reason, halts[8];

void host_halt(uint32_t reason) {
  halt_reason = reason;
  if (reason < 8u) halts[reason]++;
  __builtin_trap();
}

#define NREG 48
static uint32_t reg_addr[NREG], reg_val[NREG];
static unsigned nreg;

volatile uint32_t *host_reg(uint32_t addr) {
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
} wdt = {false, false, false, false, false, 0xFFFFFFFFu, 0, 0, 0, 0, 0, 0, 0};

/* The WDT counts dt microseconds that started at t0. */
static void wdt_count(uint64_t t0, uint64_t dt) {
  if (!wdt.inten) return;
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

static void advance(uint64_t dt, bool standby) {
  const uint64_t t0 = t_us;
  t_us += dt;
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
}
void WatchdogResetEnable(void) { if (wdt_writable()) wdt.resen = true; }
void WatchdogStallEnable(void) { if (wdt_writable()) wdt.stall = true; }
void WatchdogEnable(void) {
  if (!wdt_writable() || wdt.inten) return;
  wdt.inten = true;
  wdt.count_h = 2u * (uint64_t)wdt.load;
  wdt.starts++;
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
void AONRTCChannelEnable(uint32_t channel) { if (channel & AON_RTC_CH1) ch1_enabled = true; }
bool AONRTCEventGet(uint32_t channel) {
  return channel == AON_RTC_CH1 && (HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS) & AON_RTC_EVFLAGS_CH1) != 0;
}
void AONRTCEventClear(uint32_t channel) {
  if (channel & AON_RTC_CH1) HWREG(AON_RTC_BASE + AON_RTC_O_EVFLAGS) &= ~AON_RTC_EVFLAGS_CH1;
}
void AONEventRtcSet(uint32_t event) { rtc_event = event; }
/* ClockP guard: configured, never fires in the model (ClockP here cannot stall). */
void AONRTCChannelDisable(uint32_t channel) { (void)channel; }
void AONRTCModeCh2Set(uint32_t mode) { (void)mode; }
void AONRTCIncValueCh2Set(uint32_t inc) { (void)inc; }
void AONRTCCompareValueSet(uint32_t channel, uint32_t value) { (void)channel; (void)value; }
uint32_t AONRTCCurrentCompareValueGet(void) { return (uint32_t)(AONRTCCurrent64BitValueGet() >> 16); }
void AONEventMcuSet(uint32_t mcu_event, uint32_t source) { (void)mcu_event; (void)source; }
void AONEventMcuWakeUpSet(uint32_t wu, uint32_t source) { (void)wu; (void)source; }
void HwiP_Params_init(HwiP_Params *p) { p->arg = 0; p->priority = ~0u; }
HwiP_Handle HwiP_construct(HwiP_Struct *s, int n, HwiP_Fxn f, HwiP_Params *p) { (void)n; (void)f; (void)p; return s; }
void HwiP_post(int n) { (void)n; }
uint32_t ClockP_getTicksUntilInterrupt(void) { return 1u; }

/* ---- BATMON ------------------------------------------------------------------------------------ */
static uint32_t vdds_idle_mv = 3000, vdds_tx_mv = 3000;
static bool in_tx_end;  /* the RF driver is reporting the end of a TX */
void AONBatMonEnable(void) {}
uint32_t AONBatMonBatteryVoltageGet(void) { return ((in_tx_end ? vdds_tx_mv : vdds_idle_mv) << 8) / 1000u; }

/* ---- System control, power ---------------------------------------------------------------- */
static uint32_t reset_source, uart_dep, sysresets;
static uint8_t ops[64];   /* bootloader shutdown calls, in order (enum below) */
static unsigned nops;
static uint32_t domains_off;
enum { OP_AON_SYNC = 1, OP_AUX_WAKE, OP_AUX_ALLOW_SLEEP, OP_AUX_POWER_OFF, OP_SHUTDOWN_EN, OP_MCU_POWER_OFF,
       OP_DOMAINS_OFF, OP_DEEP_SLEEP, OP_IO_UNFREEZE, OP_IOC_UNLATCH };
static void op(uint8_t o) { if (nops < sizeof ops) ops[nops++] = o; }

void SysCtrlSystemReset(void) { sysresets++; host_halt(HOST_HALT_SYSRESET); }
uint32_t SysCtrlResetSourceGet(void) { return reset_source; }
void SysCtrlAonSync(void) { op(OP_AON_SYNC); }
/* Power constraints the firmware holds, counted per id like the driver does; RAM state of
   the power driver, so Power_init() at every start clears them. DISALLOW_STANDBY blocks
   standby; DISALLOW_IDLE only changes TI's idle into plain WFI, which the model (idle = the
   watchdog counts) does not distinguish. */
#define NCONSTRAINT 8u
static uint32_t constraints[NCONSTRAINT];
#define standby_constraints (constraints[PowerCC26XX_DISALLOW_STANDBY])
int Power_init(void) { for (unsigned i = 0; i < NCONSTRAINT; ++i) constraints[i] = 0; return Power_SOK; }
int Power_setDependency(unsigned r) { if (r == PowerCC26XX_PERIPH_UART0) uart_dep++; return Power_SOK; }
int Power_releaseDependency(unsigned r) { if (r == PowerCC26XX_PERIPH_UART0 && uart_dep) uart_dep--; return Power_SOK; }
int Power_setConstraint(unsigned c) { if (c < NCONSTRAINT) constraints[c]++; return Power_SOK; }
int Power_releaseConstraint(unsigned c) {
  if (c >= NCONSTRAINT || !constraints[c]) host_halt(HOST_HALT_MODEL);  /* the SDK asserts on this */
  constraints[c]--;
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
PIN_Handle PIN_open(PIN_State *s, const PIN_Config c[]) { pin_table(c); pin_handle = s; tx_pin_check(); return s; }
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
static uint8_t uart_out[16384];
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
  advance(87, false);  /* one character at 115200 baud */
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
/* ClockP counts on the RTC: a timeout of d LF-clock microseconds lasts d / (1 + lf_ppm 1e-6). */
void ClockP_start(ClockP_Handle h) {
  const unsigned i = clk_of(h);
  clks[i].active = true;
  clks[i].deadline = t_us + (uint64_t)clks[i].ticks * 10u * 1000000u / (uint64_t)(1000000 + lf_ppm);
}
void ClockP_stop(ClockP_Handle h) { clks[clk_of(h)].active = false; }
/* The instance that is due first, or NCLK. */
static unsigned clk_next(void) {
  unsigned best = NCLK;
  for (unsigned i = 0; i < nclk; ++i)
    if (clks[i].active && (best == NCLK || clks[i].deadline < clks[best].deadline)) best = i;
  return best;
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
static uint16_t tx_age[NTX];   /* TRIGGERED: age_us of the frame, else 0xFFFF */
static uint64_t tx_time[NTX];
static uint32_t ntx;
#define NRX 1024
static uint64_t rx_time[NRX];  /* RX windows: start (after any TX in the chain) and length */
static uint32_t rx_window[NRX], nrx;
static uint8_t tail_last[LINK_TAIL_LEN];  /* status tail of the last HELLO / HEARTBEAT that carried one */
static uint32_t ntail;
static uint8_t frame_buf[LINK_FRAME_MAX];  /* queue_frame(): written by the test */

void RF_Params_init(RF_Params *p) { p->nInactivityTimeout = 0; }
RF_Handle RF_open(RF_Object *o, RF_Mode *m, RF_RadioSetup *s, RF_Params *p) { (void)m; (void)s; (void)p; rf.h = o; return o; }
RF_CmdHandle RF_postCmd(RF_Handle h, RF_Op *op_, RF_Priority pri, RF_Callback cb, RF_EventMask mask) {
  (void)pri; (void)mask;
  if (rf.busy) return -1;
  uint64_t t = t_us + (rf.powered ? 50u : 1000u);  /* radio power-up + XOSC_HF from sleep */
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
        tx_age[ntx] = RF_cmdPropTx.pktLen >= 10u && f[0] == LINK_T_TRIGGERED ? (uint16_t)(f[8] | f[9] << 8) : 0xFFFFu;
        tx_time[ntx] = t;
        ntx++;
      }
      {
        const uint8_t *f = RF_cmdPropTx.pPkt;
        const unsigned body = f[0] == LINK_T_HELLO ? LINK_BODY_HELLO : f[0] == LINK_T_HEARTBEAT ? LINK_BODY_HEARTBEAT : 0u;
        if (body && RF_cmdPropTx.pktLen == LINK_HEADER_LEN + body + LINK_TAIL_LEN + LINK_CRC_LEN) {
          for (unsigned i = 0; i < LINK_TAIL_LEN; ++i) tail_last[i] = f[LINK_HEADER_LEN + body + i];
          ntail++;
        }
      }
      t += link_airtime_us(RF_cmdPropTx.pktLen);
      rf.tx_end = t; rf.tx_pending = true;
    } else if (op_ == (RF_Op *)&RF_cmdPropRx) {
      rf.has_rx = true;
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
  if (rf.has_fs) RF_cmdFs.status = 0x0400u;  /* DONE_OK */
  if (rf.has_rx) {
    if (rf.rx_frame) {
      rfc_dataEntryGeneral_t *e = (rfc_dataEntryGeneral_t *)RF_cmdPropRx.pQueue->pCurrEntry;
      uint8_t *d = &e->data;
      for (unsigned i = 0; i <= rx_queued[0]; ++i) d[i] = rx_queued[i];
      d[rx_queued[0] + 1u] = (uint8_t)rx_rssi;
      e->status = DATA_ENTRY_FINISHED;
      rx_is_queued = false;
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
/* Radio timer (4 MHz) from the RTC, as the driver computes it while the radio is off. */
uint32_t RF_getCurrentTime(void) {
  const uint64_t v = AONRTCCurrent64BitValueGet();
  return (uint32_t)((v >> 32) * 4000000u + (((v & 0xFFFFFFFFu) * 4000000u) >> 32));
}

/* ---- Event delivery, idle ------------------------------------------------------------------ */
static bool delivering;
static void deliver_due(void) {
  if (masked || delivering) return;
  delivering = true;
  for (;;) {
    if (nsched && sched[0].t <= t_us) {
      const bool closed = sched[0].closed;
      for (unsigned i = 1; i < nsched; ++i) sched[i - 1] = sched[i];
      nsched--;
      contact_change(closed);
    } else if (cb_pending && cb_at <= t_us) {
      cb_pending = false;
      io_event = false;  /* the PIN driver's HWI clears the IOC edge flag */
      if (pin_cb) pin_cb(pin_handle, BOARD_CONTACT_DIO);
    } else if (clk_next() < NCLK && clks[clk_next()].deadline <= t_us) {
      const unsigned i = clk_next();
      clks[i].active = false;
      clks[i].fn(clks[i].arg);
    } else if (rf.busy && rf_next() <= t_us) {
      rf_fire();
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
  if (clk_next() < NCLK && clks[clk_next()].deadline < next) next = clks[clk_next()].deadline;
  if (rf.busy && rf_next() < next) next = rf_next();
  return next;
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
   interrupt callbacks run as the real wake-up would after the caller unmasks. */
void Power_idleFunc(void) {
  const uint64_t next = next_event();
  if (next == UINT64_MAX) host_halt(HOST_HALT_IDLE_FOREVER);
  if (next > t_us) advance(next - t_us, !rf.powered && !standby_blocked && !standby_constraints && next - t_us > 1000u);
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
HOST_EXPORT(set_standby_blocked) void h_set_standby_blocked(uint32_t b) { standby_blocked = b != 0; }
HOST_EXPORT(constraint) uint32_t h_constraint(uint32_t id) { return id < NCONSTRAINT ? constraints[id] : 0xFFFFFFFFu; }
HOST_EXPORT(set_probe_id) void h_set_probe_id(uint32_t id) { HWREG(FCFG1_BASE + FCFG1_O_MAC_15_4_0) = id; }
HOST_EXPORT(set_lf_ppm) void h_set_lf_ppm(int32_t ppm) { lf_ppm = ppm; }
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
HOST_EXPORT(set_time_limit) void h_set_time_limit(uint32_t ms) { time_limit_us = (uint64_t)ms * 1000u; }
HOST_EXPORT(reg) uint32_t h_reg(uint32_t addr) { return HWREG(addr); }
HOST_EXPORT(set_reg) void h_set_reg(uint32_t addr, uint32_t v) { HWREG(addr) = v; }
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
   11 half ticks to the next time-out. */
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
    default: return 0;
  }
}
