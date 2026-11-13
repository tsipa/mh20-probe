// CC1310 probe bootloader: bare metal, driverlib only, flash 0x0000-0x1FFF (+ CCFG).
//
// Every reset (power-on, pin, watchdog, SysCtrlSystemReset, wake from shutdown) goes
// ROM -> CCFG IMAGE_VALID -> this vector table at address 0. The bootloader
//   1. trims the device (SetupTrimDevice, see below), parks the DIOs the board does not use
//      (board.h) and releases the IO latches;
//   2. validates both slots (pimg_image_ok: header CRC, slot, link address, size, body CRC)
//      and checks the image's initial stack pointer and reset vector;
//   3. picks an image with pimg_select_boot (ProbeImageFormat.h, shared with the host
//      tests), marks an image whose trials are used up as rejected, and clears one trial
//      bit before a trial boot;
//   4. before a trial boot, starts the watchdog (board/wdt_ops.h): a trial image that hangs
//      before its own watchdog setup still resets and uses up its trials;
//   5. sets VTOR and MSP and jumps to the image's reset handler at slot base + 0x100.
// It never erases flash: it only clears bits in the state words of the image headers. With
// no bootable image it blinks SOS on the LED and shuts the chip down (wake by reset).
// A confirmed image boots without the watchdog running; the application starts it itself.
//
// SetupTrimDevice() runs here and not in the application. It must run after every reset
// before the clocks, flash timing or power system are relied on, and every reset passes
// through the bootloader first, so the application never runs untrimmed. The bootloader
// itself needs the trim for correct flash programming timing (trial/rejected bits) and the
// 48 MHz clock (SOS timing). Running it a second time in the application would only redo
// the same register writes and cost about 1 KiB of flash per slot.
#include <stdbool.h>
#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(inc/hw_nvic.h)
#include DeviceFamily_constructPath(inc/hw_aon_event.h)
#include DeviceFamily_constructPath(driverlib/aon_ioc.h)
#include DeviceFamily_constructPath(driverlib/aon_wuc.h)
#include DeviceFamily_constructPath(driverlib/aux_wuc.h)
#include DeviceFamily_constructPath(driverlib/cpu.h)
#include DeviceFamily_constructPath(driverlib/gpio.h)
#include DeviceFamily_constructPath(driverlib/ioc.h)
#include DeviceFamily_constructPath(driverlib/prcm.h)
#include DeviceFamily_constructPath(driverlib/pwr_ctrl.h)
#include DeviceFamily_constructPath(driverlib/sys_ctrl.h)

#include "board.h"
#include "flash_ops.h"
#include "wdt_ops.h"
#include "ProbeImageFormat.h"

/* Sets MSP and branches to the image's reset handler (never returns). The host tests of the
   boot selection replace it (firmware/probe_cc1310/check/host). */
#ifndef BOOT_HANDOFF
#define BOOT_HANDOFF(sp, pc) __asm volatile("dsb\n\tisb\n\tmsr msp, %0\n\tbx %1\n" : : "r"(sp), "r"(pc) : "memory")
#endif

static inline const uint8_t *slot_mem(uint8_t slot) {
  return (const uint8_t *)(uintptr_t)pimg_slot_base(slot);
}

static inline uint32_t rd32(uint32_t addr) { return *(const volatile uint32_t *)(uintptr_t)addr; }

/* The image's vector table must start with a stack pointer inside SRAM and a Thumb reset
   handler inside the image body. A CRC-valid image always passes; this catches an image
   linked for the wrong address that slipped past the header check. */
static bool vectors_ok(uint8_t slot, const pimg_header_t *h) {
  const uint32_t vt = pimg_slot_base(slot) + PIMG_HEADER_SIZE;
  const uint32_t sp = rd32(vt), pc = rd32(vt + 4u);
  return sp > BOARD_SRAM_BASE && sp <= BOARD_SRAM_BASE + BOARD_SRAM_SIZE && (sp & 3u) == 0u &&
         (pc & 1u) && (pc & ~1u) >= vt + 8u && (pc & ~1u) < vt + h->body_size;
}

/* Clears bits of one header state word. Returns true if the word now reads `value`. */
static bool program_word(uint32_t addr, uint32_t value) {
  flash_ops_program(addr, (const uint8_t *)&value, 4u);
  return rd32(addr) == value;
}

/* ---- IOs ------------------------------------------------------------------------------------
   The DIOs the board does not use (BOARD_UNUSED_DIOS: DIO2, DIO4..DIO9 on the E70 board) are
   parked first thing: input buffer off, pull-down, no edge detection or wake-up; their GPIO
   output enable is clear after any reset. Rationale in board.h; the application's PIN_init
   table keeps the same state. CONTACT, LED and the debug TX pin keep their reset state (input
   buffer off, no pull, not driven) until the application configures them; the no-image path
   drives only the LED.
   Shutdown holds the pads through I/O pad sleep (AON_SYSCTL SLEEPCTL.IO_PAD_SLEEP_DIS = 0);
   the boot ROM releases it after a power-on or pin reset, but not after a wake-up from
   shutdown by an IO edge or a debugger. The standby IO latch (AON_IOC IOCLATCH) is a second
   one. Both are released after the parking (TI's CC13x0 PIN driver does the same in
   PIN_init), so the pads take the configuration just written and the SOS of the no-image
   path is visible however the chip woke. Today no wake-up source is configured, so every
   exit from shutdown is a cold reset; this keeps a later contact wake-up from shutdown safe.
   VERIFY (CC13x0 SDK): IOCPortConfigureSet() and the IOC_* flags as in the CC13x2 driverlib
   that `make check` uses; PowerCtrlIOFreezeDisable() in pwr_ctrl.h (CC13x0: writes SLEEPCTL
   and IOCLATCH; the CC13x2 driverlib splits it into PowerCtrlPadSleepDisable() and
   AONIOCFreezeDisable(), see check/include/check_compat.h). */
static void ios_init(void) {
  for (uint32_t dio = 0; dio < BOARD_DIO_COUNT; ++dio)
    if (BOARD_UNUSED_DIOS & BOARD_DIO_BIT(dio))
      IOCPortConfigureSet(dio, IOC_PORT_GPIO,
                          IOC_IOMODE_NORMAL | IOC_NO_WAKE_UP | IOC_NO_EDGE | IOC_INT_DISABLE | IOC_IOPULL_DOWN |
                          IOC_INPUT_DISABLE | IOC_HYST_DISABLE | IOC_SLEW_DISABLE | IOC_CURRENT_2MA |
                          IOC_STRENGTH_AUTO);
  PowerCtrlIOFreezeDisable();
}

/* ---- No bootable image: SOS, then shutdown ---------------------------------------------- */
static void delay_ms(uint32_t ms) { while (ms--) CPUdelay(BOARD_DELAY_US(1000u)); }

static void led(bool on, uint32_t ms) {
  GPIO_writeDio(BOARD_LED_DIO, on ? 1u : 0u);
  delay_ms(ms);
}

/* Bounded busy wait for a hardware status: the no-image path must end in shutdown even if a
   status bit never comes (a spin would drain the cell at about 2 mA). */
#define WAIT_WHILE(cond) for (uint32_t n_ = 0; (cond) && n_ < 100000u; ++n_) {}

/* Shutdown (about 0.2 uA), the CC13x0 sequence of the CC13x0 SDK's PowerCC26XX
   Power_shutdown(): the CC13x0 driverlib has no SysCtrlShutdown() (that is the CC13x2
   AON_PMCTL version). AUX is woken first so that its registers can be written, then powered
   off and disconnected; no AON event may wake the MCU or AUX; the shutdown request latches
   the IOs (the LED stays off); the MCU power domains are switched off and deep sleep
   enters shutdown. No RTC and no IO wake-up is configured, so only a reset (pin, power
   cycle, debugger) restarts the chip. Power_shutdown()'s clock switch to RCOSC_HF/RCOSC_LF
   is left out: nothing has switched a clock away from its reset source here.
   VERIFY (CC13x0 SDK): names and order against PowerCC26XX.c of the SDK, and on hardware
   that the chip draws shutdown current afterwards (a debugger keeps the JTAG domain on and
   prevents shutdown). */
static void __attribute__((noreturn)) shutdown(void) {
  CPUcpsid();
  AONWUCAuxWakeupEvent(AONWUC_AUX_WAKEUP);
  WAIT_WHILE(!(AONWUCPowerStatusGet() & AONWUC_AUX_POWER_ON));
  AUXWUCPowerCtrl(AUX_WUC_POWER_OFF);
  AONWUCAuxWakeupEvent(AONWUC_AUX_ALLOW_SLEEP);
  HWREG(AON_EVENT_BASE + AON_EVENT_O_MCUWUSEL) = 0x3F3F3F3Fu;  /* all MCU wake-up sources: none */
  HWREG(AON_EVENT_BASE + AON_EVENT_O_AUXWUSEL) = 0x003F3F3Fu;  /* all AUX wake-up sources: none */
  SysCtrlAonSync();
  AONWUCShutDownEnable();  /* latches the IOs; also switches the JTAG power domain off */
  SysCtrlAonSync();
  WAIT_WHILE(AONWUCPowerStatusGet() & AONWUC_AUX_POWER_ON);
  PRCMMcuPowerOff();
  PRCMPowerDomainOff(PRCM_DOMAIN_RFCORE | PRCM_DOMAIN_SERIAL | PRCM_DOMAIN_PERIPH | PRCM_DOMAIN_CPU |
                     PRCM_DOMAIN_VIMS);
  PRCMDeepSleep();
  for (;;) {}
}

static void __attribute__((noreturn)) sos_and_shutdown(void) {
  PRCMPowerDomainOn(PRCM_DOMAIN_PERIPH);
  while (PRCMPowerDomainStatus(PRCM_DOMAIN_PERIPH) != PRCM_DOMAIN_POWER_ON) {}
  PRCMPeripheralRunEnable(PRCM_PERIPH_GPIO);
  PRCMLoadSet();
  while (!PRCMLoadGet()) {}
  IOCPinTypeGpioOutput(BOARD_LED_DIO);
  /* Three times "... --- ...", about 20 s in total, then off. */
  for (int rep = 0; rep < 3; ++rep) {
    for (int i = 0; i < 9; ++i) {
      const bool dash = i >= 3 && i < 6;
      led(true, dash ? 600u : 200u);
      led(false, (i == 2 || i == 5) ? 600u : 200u);
    }
    led(false, 2000u);
  }
  shutdown();
}

/* ---- Hand-off ------------------------------------------------------------------------------ */
static void __attribute__((noreturn)) jump_to_image(uint8_t slot) {
  const uint32_t vt = pimg_slot_base(slot) + PIMG_HEADER_SIZE;
  const uint32_t sp = rd32(vt), pc = rd32(vt + 4u);
  HWREG(NVIC_VTABLE) = vt;
  BOOT_HANDOFF(sp, pc);
  __builtin_unreachable();
}

int main(void) {
  ios_init();
  bool excluded[2] = {false, false};
  int last_resort = -1;  /* image whose trial could not be recorded */
  for (int round = 0; round < 4; ++round) {
    bool valid[2];
    pimg_header_t hdr[2];
    for (uint8_t s = 0; s < 2; ++s) {
      pimg_parse(slot_mem(s), &hdr[s]);
      valid[s] = !excluded[s] && pimg_image_ok(slot_mem(s), s) && vectors_ok(s, &hdr[s]);
    }
    const pimg_boot_t r = pimg_select_boot(valid, hdr);
    if (r.reject_slot < 2u && hdr[r.reject_slot].rejected == PIMG_ERASED)
      program_word(pimg_slot_base(r.reject_slot) + PIMG_OFF_REJECTED, PIMG_SET);
    if (r.kind == PIMG_BOOT_NONE) break;
    if (r.kind == PIMG_BOOT_TRIAL) {
      /* Count the trial before running the image: clear the lowest trial bit still set. A
         reset at any point after this leaves the trial counted. */
      const uint32_t t = hdr[r.slot].trial;
      uint32_t bit = 1u;
      while (bit < (1u << PIMG_MAX_TRIALS) && !(t & bit)) bit <<= 1;
      if (!program_word(pimg_slot_base(r.slot) + PIMG_OFF_TRIAL, t & ~bit)) {
        /* Flash refused the write: never trial-boot an image whose trials cannot be
           counted. Prefer any other image; boot this one only as a last resort. */
        excluded[r.slot] = true;
        last_resort = r.slot;
        continue;
      }
      wdt_start();
    }
    jump_to_image(r.slot);
  }
  if (last_resort >= 0) {
    wdt_start();  /* an unproven image: a hang resets and retries it instead of draining the cell */
    jump_to_image((uint8_t)last_resort);
  }
  sos_and_shutdown();
}
