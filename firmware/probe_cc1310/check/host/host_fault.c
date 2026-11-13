/* HOST TEST ONLY. linker/startup_gcc.c (application variant) compiled for the host model
   (host_model.c), so tests/verify_mkimage.py can run Fault_Handler: a reset, or with
   BOARD_FAULT_HALT=1 the halt loop. The linker symbols of the startup code are dummies;
   Reset_Handler is never called. */
#include "host_model.h"

#include <stdint.h>

uint32_t __data_load__[1], __data_start__[1], __data_end__[1], __bss_start__[1], __bss_end__[1];
uint32_t __stack_top__[1];

#define main probe_fault_main
#include "../../linker/startup_gcc.c"
#undef main
int probe_fault_main(void) { return 0; }

#include "wdt_ops.h"

HOST_EXPORT(fault) void h_fault(void) { Fault_Handler(); }
HOST_EXPORT(wdt_start) void h_wdt_start(void) { wdt_start(); }
