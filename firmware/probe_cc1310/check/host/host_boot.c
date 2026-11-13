/* HOST TEST ONLY. bootloader/boot.c compiled for the host model (host_model.c): the hand-off
   and PRCMDeepSleep() end the call with a trap, and the test reads the model state. */
#include "host_model.h"

#define BOOT_HANDOFF(sp, pc) host_handoff((sp), (pc))
#define main probe_boot_main
#include "../../bootloader/boot.c"
#undef main

HOST_EXPORT(boot_main) void h_boot_main(void) { probe_boot_main(); }
