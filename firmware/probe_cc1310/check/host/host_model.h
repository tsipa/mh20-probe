/* HOST TEST ONLY. Interface between the host SDK model (host_model.c) and the test units that
   include the firmware sources (host_app.c, host_boot.c). */
#ifndef HOST_MODEL_H
#define HOST_MODEL_H

#include <stdint.h>

#define HOST_EXPORT(name) __attribute__((export_name(#name)))

/* Ends the current wasm call with a trap after recording why (tests read host_stat). */
void host_halt(uint32_t reason) __attribute__((noreturn));
enum {
  HOST_HALT_NONE = 0,
  HOST_HALT_SYSRESET,     /* SysCtrlSystemReset() */
  HOST_HALT_WDT_RESET,    /* second watchdog time-out without a feed */
  HOST_HALT_DEEP_SLEEP,   /* PRCMDeepSleep() (bootloader shutdown) */
  HOST_HALT_HANDOFF,      /* bootloader jumped to an image */
  HOST_HALT_IDLE_FOREVER, /* Power_idleFunc() with no wake-up source */
  HOST_HALT_MODEL,        /* model misuse (register table full, bad RF chain) */
  HOST_HALT_TIME_LIMIT,   /* model time reached the limit set by the test (set_time_limit) */
  HOST_HALT_STORM,        /* an interrupt kept re-entering (its source never dropped): a storm */
  HOST_HALT_VDDR_LOSS     /* the DC/DC switched on without its inductor (set_dcdc_fault 1): a VDDR loss reset */
};

/* Model time in microseconds since power-on. */
uint64_t h_time_us(void);

/* Bootloader hand-off (BOOT_HANDOFF in bootloader/boot.c). */
void host_handoff(uint32_t sp, uint32_t pc) __attribute__((noreturn));

#endif /* HOST_MODEL_H */
