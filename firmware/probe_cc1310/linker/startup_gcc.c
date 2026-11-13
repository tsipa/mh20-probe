// Startup code for the CC1310 (Cortex-M3) with GCC: vector table, reset handler, .data and
// .bss initialisation. Compiled twice: with -DSTARTUP_BOOTLOADER for the bootloader and
// without for the application. Symbols come from linker/bootloader.ld and app_common.ld.
#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_nvic.h)
#include DeviceFamily_constructPath(driverlib/sys_ctrl.h)
#ifdef STARTUP_BOOTLOADER
#include DeviceFamily_constructPath(driverlib/setup.h)
#endif

#include "board.h"
#if BOARD_FAULT_HALT
#include "wdt_ops.h"
#endif

/* CC13x0: 16 system exceptions + 34 peripheral interrupts. The table is 200 bytes, so VTOR
   needs 256-byte alignment (slot base + 0x100 in the application). */
#define VECTOR_COUNT 50

extern uint32_t __data_load__[], __data_start__[], __data_end__[];
extern uint32_t __bss_start__[], __bss_end__[];
extern uint32_t __stack_top__[];
extern int main(void);

void Reset_Handler(void);
void Fault_Handler(void);

void (*const __vector_table[VECTOR_COUNT])(void) __attribute__((section(".vectors"), used)) = {
  [0] = (void (*)(void))(uintptr_t)__stack_top__,
  [1] = Reset_Handler,
  [2 ... VECTOR_COUNT - 1] = Fault_Handler,  /* NMI, faults, SVC, PendSV, SysTick, IRQs */
};

/* Any fault or unexpected interrupt: reset (an unconfirmed image then uses up one of its
   bootloader trials), or halt for a debugger with BOARD_FAULT_HALT. The application's
   drivers install their handlers in a RAM copy of this table (NoRTOS HwiP / driverlib
   IntRegister copy the table that VTOR points at).
   BOARD_FAULT_HALT spins here with the fault state intact until a debugger attaches. A
   watchdog that already runs (application, or a trial image started by the bootloader) is
   fed every 100 ms, because it would otherwise reset the chip within 4 s: its stall mode
   only stops it while a debugger has halted the CPU. A stopped one is not started. */
void Fault_Handler(void) {
#if BOARD_FAULT_HALT
  for (;;) {
    wdt_hold();
    CPUdelay(BOARD_DELAY_US(100000u));
  }
#else
  SysCtrlSystemReset();
  for (;;) {}
#endif
}

void Reset_Handler(void) {
#ifdef STARTUP_BOOTLOADER
  /* Device trim first, as in TI's startup files (rationale in bootloader/boot.c). It uses
     only the stack and ROM, so it may run before .data/.bss are set up. */
  SetupTrimDevice();
#else
  /* The bootloader already set VTOR before the jump. Set it again for a debugger that
     starts the image at Reset_Handler (after a reset has run the bootloader's trim). */
  HWREG(NVIC_VTABLE) = (uint32_t)(uintptr_t)__vector_table;
#endif
  for (uint32_t *s = __data_load__, *d = __data_start__; d < __data_end__;) *d++ = *s++;
  for (uint32_t *d = __bss_start__; d < __bss_end__;) *d++ = 0u;
  main();
  for (;;) {}
}
