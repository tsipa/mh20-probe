// Customer configuration (CCFG, last 88 bytes of flash at 0x1FFA8), linked into the
// bootloader image. TI's startup_files/ccfg.c builds the structure; the settings below
// override its defaults. The ROM boot code reads these fields at every reset.
#include "board.h"

/* LF clock (board.h BOARD_LF_RCOSC): the internal RC oscillator (E70 board, no 32.768 kHz
   crystal), or a 32.768 kHz crystal on X32K_Q1/Q2. */
#if BOARD_LF_RCOSC
#define SET_CCFG_MODE_CONF_SCLK_LF_OPTION          0x3 /* RCOSC_LF */
#else
#define SET_CCFG_MODE_CONF_SCLK_LF_OPTION          0x2 /* XOSC_LF */
#endif

/* DC/DC converter (board.h BOARD_DCDC). 0 = use, 1 = do not use; TI's default is "use".
   Enabled on a module without the DC/DC inductor, the converter could not supply VDDR and
   the chip would not run (VDDR-loss resets), so BOARD_DCDC=0 sets both to 1 (global LDO).
   VERIFY (CC13x0 SDK): the names are those of the CC13x2 startup_files/ccfg.c. The Makefile
   decodes the produced CCFG (mkimage.py verify --dcdc / --sclk-lf) and fails if TI's ccfg.c
   did not apply them. */
#if BOARD_DCDC
#define SET_CCFG_MODE_CONF_DCDC_RECHARGE           0x0 /* DC/DC recharges VDDR in standby */
#define SET_CCFG_MODE_CONF_DCDC_ACTIVE             0x0 /* DC/DC in active mode */
#else
#define SET_CCFG_MODE_CONF_DCDC_RECHARGE           0x1 /* global LDO in standby recharge */
#define SET_CCFG_MODE_CONF_DCDC_ACTIVE             0x1 /* global LDO in active mode */
#endif

/* +14 dBm needs the VDDR "high" level (see app/smartrf_settings.c). */
#if BOARD_TX_POWER_DBM == 14
#define CCFG_FORCE_VDDR_HH                         1
#endif

/* ROM serial bootloader off, backdoor pin off: nothing on the UART pins can enter it. */
#define SET_CCFG_BL_CONFIG_BOOTLOADER_ENABLE       0x00
#define SET_CCFG_BL_CONFIG_BL_LEVEL                0x0
#define SET_CCFG_BL_CONFIG_BL_PIN_NUMBER           0xFF
#define SET_CCFG_BL_CONFIG_BL_ENABLE               0xFF

/* Debug access stays enabled (0xC5): cJTAG programming and debugging of field units. */
#define SET_CCFG_CCFG_TAP_DAP_0_CPU_DAP_ENABLE     0xC5
#define SET_CCFG_CCFG_TAP_DAP_0_PRCM_TAP_ENABLE    0xC5
#define SET_CCFG_CCFG_TAP_DAP_0_TEST_TAP_ENABLE    0xC5
#define SET_CCFG_CCFG_TAP_DAP_1_PBIST2_TAP_ENABLE  0xC5
#define SET_CCFG_CCFG_TAP_DAP_1_PBIST1_TAP_ENABLE  0xC5
#define SET_CCFG_CCFG_TAP_DAP_1_WUC_TAP_ENABLE     0xC5

/* Chip and bank erase allowed (recovery over JTAG). */
#define SET_CCFG_ERASE_CONF_CHIP_ERASE_DIS_N       0x1
#define SET_CCFG_ERASE_CONF_BANK_ERASE_DIS_N       0x1

/* CC13x0: 0 = the flash image is valid, the ROM boots the vector table at address 0 (the
   bootloader). Any other value starts the ROM serial bootloader. */
#define SET_CCFG_IMAGE_VALID_CONF_IMAGE_VALID      0x00000000

/* Write/erase protection, one bit per 4 KiB sector, 0 = protected. BOOT_WRITE_PROTECT
   protects sectors 0-1 (bootloader) and 31 (CCFG), so no application bug can damage them.
   They can then only be rewritten after a JTAG mass erase (chip erase stays allowed). */
#ifndef BOOT_WRITE_PROTECT
#define BOOT_WRITE_PROTECT 1
#endif
#if BOOT_WRITE_PROTECT
#define SET_CCFG_CCFG_PROT_31_0                    0x7FFFFFFC
#else
#define SET_CCFG_CCFG_PROT_31_0                    0xFFFFFFFF
#endif

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(startup_files/ccfg.c)
