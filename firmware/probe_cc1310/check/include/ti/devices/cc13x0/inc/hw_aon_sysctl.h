/* CHECK BUILD ONLY. Subset of the CC13x0 register header hw_aon_sysctl.h (AON system control:
   PWRCTL, RESETCTL), which the CC13x2 tree does not have (CC13x2: hw_aon_pmctl.h), for `make
   check` of app/main.c. Names and values as in the CC13x0 SDK 4.20; AON_SYSCTL_BASE is in
   check_compat.h. The release build uses the SDK header. */
#ifndef CHECK_HW_AON_SYSCTL_H
#define CHECK_HW_AON_SYSCTL_H

#define AON_SYSCTL_O_PWRCTL                 0x00000000
#define AON_SYSCTL_O_RESETCTL               0x00000004
#define AON_SYSCTL_O_SLEEPCTL               0x00000008

#define AON_SYSCTL_PWRCTL_DCDC_ACTIVE       0x00000004
#define AON_SYSCTL_PWRCTL_EXT_REG_MODE      0x00000002
#define AON_SYSCTL_PWRCTL_DCDC_EN           0x00000001

#define AON_SYSCTL_RESETCTL_RESET_SRC_M     0x0000000E
#define AON_SYSCTL_RESETCTL_RESET_SRC_S     1
#endif
