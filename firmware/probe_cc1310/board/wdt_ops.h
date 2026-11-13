// Watchdog timer (WDT) for the CC13x0, shared by the bootloader and the application.
//
// The WDT counts down from BOARD_WDT_RELOAD at BOARD_WDT_HZ (MCU clock / 32). The first
// time-out only sets its interrupt flag and reloads the counter: the interrupt is neither
// enabled in the NVIC nor routed to the NMI. A second time-out without a feed in between
// resets the chip. A feed (wdt_kick) clears the flag and reloads the counter, so a hang
// resets the chip 2 x BOARD_WDT_RELOAD after the last feed. Once enabled, only a reset
// stops the WDT.
//
// The WDT runs from the MCU clock. It counts in active and idle mode but NOT in standby, so
// it catches busy hangs (a spinning driver or loop, an interrupt storm, a long idle wait)
// but not an image that stays in standby forever. Stall mode stops it while a debugger
// halts the CPU.
//
// SetupTrimDevice sets PRCM WARMRESET.WR_TO_PINRESET on the CC13x0, so a watchdog reset
// becomes a pin reset and HELLO.reset_reason reports 1. VERIFY on hardware.
//
// The registers stay locked except while they are written (unlock, write, lock), as in TI's
// WatchdogCC26XX driver: a stray write cannot stop or reconfigure the WDT. The WDT needs no
// power domain or clock enable (that driver sets no power dependency), so the bootloader
// can start it right after reset.
// VERIFY (CC13x0 SDK): the CC13x0 driverlib watchdog.h is expected to declare the same
// functions as the CC13x2 one that `make check` compiles against.
#ifndef BOARD_WDT_OPS_H
#define BOARD_WDT_OPS_H

#include <stdbool.h>
#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(driverlib/cpu.h)
#include DeviceFamily_constructPath(driverlib/watchdog.h)

#include "board.h"

/* Configures and starts the WDT (reset on the second time-out, stall under a debugger). If
   it already runs (started by the bootloader), the counter is reloaded. */
static inline void wdt_start(void) {
  const uint32_t masked = CPUcpsid();
  WatchdogUnlock();
  WatchdogReloadSet(BOARD_WDT_RELOAD);
  WatchdogIntClear();
  WatchdogResetEnable();
  WatchdogStallEnable();
  WatchdogEnable();
  WatchdogLock();
  if (!masked) CPUcpsie();
}

/* Clears the time-out flag and reloads the counter of a running WDT. */
static inline void wdt_feed(void) {
  const uint32_t masked = CPUcpsid();
  WatchdogUnlock();
  WatchdogIntClear();
  WatchdogLock();
  if (!masked) CPUcpsie();
}

/* Feeds the WDT. A WDT that is not running is started instead: never started, or its
   configuration did not survive standby. TI documents that the WDT only pauses in standby
   and keeps its state, so this branch should never be taken after the first start. VERIFY
   on hardware. */
static inline void wdt_kick(void) {
  if (!WatchdogRunning()) {
    wdt_start();
    return;
  }
  wdt_feed();
}

/* Feeds the WDT only if it already runs, and never starts it. For the BOARD_FAULT_HALT
   loop of the fault handler, which must keep a halted image from being reset (and must not
   start the WDT in the bootloader). */
static inline void wdt_hold(void) {
  if (WatchdogRunning()) wdt_feed();
}

#endif /* BOARD_WDT_OPS_H */
