/* HOST TEST ONLY. bootloader/ccfg.c compiled for the host model. Its include of TI's
   startup_files/ccfg.c resolves to host_sdk.h (host/include/ti/devices/DeviceFamily.h), so
   only the SET_CCFG_* settings remain; they are exported for the test, a setting ccfg.c leaves
   to TI's default as 0xFFFFFFFF. That TI's ccfg.c turns them into the right CCFG words is
   checked on the ARM build (Makefile: mkimage.py verify --sclk-lf/--dcdc, check-variants). The
   board options and pin masks of board.h, and the power driver configuration of board.c, are
   exported too. */
#include "host_model.h"
#include "../../bootloader/ccfg.c"

#define HOST_CCFG_UNSET 0xFFFFFFFFu

HOST_EXPORT(ccfg_setting) uint32_t h_ccfg_setting(uint32_t i) {
  switch (i) {
#ifdef SET_CCFG_MODE_CONF_SCLK_LF_OPTION
    case 0: return SET_CCFG_MODE_CONF_SCLK_LF_OPTION;
#endif
#ifdef SET_CCFG_MODE_CONF_DCDC_RECHARGE
    case 1: return SET_CCFG_MODE_CONF_DCDC_RECHARGE;
#endif
#ifdef SET_CCFG_MODE_CONF_DCDC_ACTIVE
    case 2: return SET_CCFG_MODE_CONF_DCDC_ACTIVE;
#endif
#ifdef SET_CCFG_CCFG_TAP_DAP_0_CPU_DAP_ENABLE
    case 3: return SET_CCFG_CCFG_TAP_DAP_0_CPU_DAP_ENABLE;
#endif
#ifdef SET_CCFG_ERASE_CONF_CHIP_ERASE_DIS_N
    case 4: return SET_CCFG_ERASE_CONF_CHIP_ERASE_DIS_N;
#endif
#ifdef SET_CCFG_BL_CONFIG_BOOTLOADER_ENABLE
    case 5: return SET_CCFG_BL_CONFIG_BOOTLOADER_ENABLE;
#endif
    default: return HOST_CCFG_UNSET;
  }
}

extern const PowerCC26XX_Config PowerCC26XX_config;

HOST_EXPORT(board_setting) uint32_t h_board_setting(uint32_t i) {
  switch (i) {
    case 0: return BOARD_LF_RCOSC;
    case 1: return BOARD_DCDC;
    case 2: return BOARD_RF_FRONTEND_MODE;
    case 3: return BOARD_RF_BIAS_MODE;
    case 4: return BOARD_TX_POWER_DBM;
    case 5: return BOARD_CONTACT_DIO;
    case 6: return BOARD_LED_DIO;
    case 7: return BOARD_UART_TX_DIO;
    case 8: return BOARD_UNUSED_DIOS;
    case 9: return BOARD_APP_PARKED_DIOS;
    case 10: return PowerCC26XX_config.calibrateRCOSC_LF;
    case 11: return PowerCC26XX_config.calibrateRCOSC_HF;
    case 12: return BOARD_BOOT_AWAKE_MS;
    case 13: return BOARD_BRINGUP;
    case 14: return BOARD_POWER_MODE;
    case 15: return BOARD_BOOT_HELLO_S;
    case 16: return BOARD_TRIAL_NEVER;
    case 17: return BOARD_TRIAL_NEVER ? (uint32_t)BOARD_TRIAL_NEVER_S : (uint32_t)BOARD_TRIAL_DEFER_S;
    default: return HOST_CCFG_UNSET;
  }
}
