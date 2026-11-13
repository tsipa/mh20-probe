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
/* CC13x0 pwr_ctrl.h: opens the I/O pad sleep latch (AON_SYSCTL SLEEPCTL) and the AON_IOC latch
   (bootloader/boot.c ios_init). The CC13x2 driverlib has the two halves under these names. */
#define PowerCtrlIOFreezeDisable() (PowerCtrlPadSleepDisable(), AONIOCFreezeDisable())
#endif
