/* CHECK BUILD ONLY. Subset of the CC13x0 register header hw_aon_wuc.h (AON wake-up
   controller), which the CC13x2 tree does not have (CC13x2: hw_aon_pmctl.h), for `make check`
   of app/main.c. Names and values as in the CC13x0 SDK 4.20; AON_WUC_BASE is in
   check_compat.h. The release build uses the SDK header. */
#ifndef CHECK_HW_AON_WUC_H
#define CHECK_HW_AON_WUC_H

#define AON_WUC_O_PWRSTAT                   0x00000014
#define AON_WUC_O_CTL1                      0x00000024
#define AON_WUC_O_RECHARGESTAT              0x00000034

#define AON_WUC_PWRSTAT_JTAG_PD_ON          0x00000040
#endif
