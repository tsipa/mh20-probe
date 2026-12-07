/* CHECK BUILD ONLY. The CC13x0 driverlib's aon_wuc.h (AON wake-up controller) has no CC13x2
   counterpart (CC13x2: aon_pmctl.h), so `make check` compiles bootloader/boot.c against this
   subset. The names and values are written from the CC13x0 SDK 4.20 driverlib as far as
   known, not copied from it; the bodies do nothing (nothing built by the check runs). The
   release build uses the SDK header. VERIFY (CC13x0 SDK). */
#ifndef CHECK_AON_WUC_H
#define CHECK_AON_WUC_H
#include <stdint.h>

#define AONWUC_AUX_WAKEUP       0x00000001
#define AONWUC_AUX_ALLOW_SLEEP  0x00000000
#define AONWUC_AUX_POWER_ON     0x00000020
#define AONWUC_JTAG_POWER_ON    0x00000040

static inline void AONWUCAuxWakeupEvent(uint32_t ui32Mode) { (void)ui32Mode; }
static inline uint32_t AONWUCPowerStatusGet(void) { return 0; }
static inline void AONWUCShutDownEnable(void) {}
static inline void AONWUCJtagPowerOff(void) {}
#endif
