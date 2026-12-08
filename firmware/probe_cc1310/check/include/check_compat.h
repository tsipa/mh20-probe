/* CHECK BUILD ONLY, force-included by `make check` (-include). Names that the CC13x0 SDK
   defines but the CC13x2 headers used by the check do not. Values do not matter: nothing
   built by the check runs. */
#ifndef CHECK_COMPAT_H
#define CHECK_COMPAT_H
#define RF_MODE_PROPRIETARY_SUB_1 0x05
/* CC13x0-only driverlib names used by the bootloader's shutdown sequence (bootloader/boot.c);
   aon_wuc.h and aux_wuc.h are stubbed in ti/devices/cc13x0/driverlib/. On the CC13x0,
   PRCMMcuPowerOff() is in prcm.h and AON_EVENT_O_AUXWUSEL in hw_aon_event.h. */
#define AON_EVENT_O_AUXWUSEL 0x00000004
#define PRCMMcuPowerOff() ((void)0)
/* CC13x0 register bases and offsets read by the journal of app/main.c (hw_memmap.h,
   hw_prcm.h on the CC13x0; the CC13x2 has AON_PMCTL instead of AON_SYSCTL and AON_WUC, and no
   WARMRESET). The register offsets of AON_SYSCTL and AON_WUC are in the stubs in
   ti/devices/cc13x0/inc/. */
#define AON_SYSCTL_BASE 0x40090000
#define AON_WUC_BASE    0x40091000
#define PRCM_O_WARMRESET 0x00000110
#endif
