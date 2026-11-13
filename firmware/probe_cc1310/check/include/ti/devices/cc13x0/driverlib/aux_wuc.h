/* CHECK BUILD ONLY. Subset of the CC13x0 driverlib's aux_wuc.h (AUX wake-up controller),
   which the CC13x2 driverlib does not have, for `make check` of bootloader/boot.c. Written
   from the CC13x0 SDK 4.20 driverlib as far as known; the body does nothing. The release
   build uses the SDK header. VERIFY (CC13x0 SDK). */
#ifndef CHECK_AUX_WUC_H
#define CHECK_AUX_WUC_H
#include <stdint.h>

#define AUX_WUC_POWER_OFF       0x00000001

static inline void AUXWUCPowerCtrl(uint32_t ui32PowerMode) { (void)ui32PowerMode; }
#endif
