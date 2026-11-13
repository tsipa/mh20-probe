// Driver configuration tables required by the TI CC13x0 SDK drivers (NoRTOS build), and the
// PIN_init table of the board. The configuration objects are the ones the prebuilt driver
// libraries look up by name; the SysConfig generated ti_drivers_config.c of an SDK example
// defines the same symbols.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include <ti/drivers/PIN.h>
#include <ti/drivers/pin/PINCC26XX.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/power/PowerCC26XX.h>
#include <ti/drivers/rf/RF.h>

#include "board.h"

/* ---- Power ------------------------------------------------------------------------------
   The standby policy is run from the platform's idle loop (Power_idleFunc). It enters
   standby whenever no constraint forbids it and the next ClockP timeout is far enough away.
   RCOSC calibration runs each time XOSC_HF has started (here: every radio start-up after a
   sleep). RCOSC_LF calibration is needed when it is the LF clock source (BOARD_LF_RCOSC, the
   E70 default): it measures RCOSC_LF against XOSC_HF and corrects the RTC increment, so the
   RTC keeps time while the probe is active (README.md, "LF clock"). RCOSC_HF calibration
   keeps the UART baud rate accurate. */
const PowerCC26XX_Config PowerCC26XX_config = {
  .policyInitFxn = NULL,
  .policyFxn = &PowerCC26XX_standbyPolicy,
  .calibrateFxn = &PowerCC26XX_calibrate,
  .enablePolicy = true,
  .calibrateRCOSC_LF = BOARD_LF_RCOSC ? true : false,
  .calibrateRCOSC_HF = true,
};

/* ---- PIN ----------------------------------------------------------------------------------
   Initial state of every DIO at boot (PIN_init). LED off. CONTACT disarmed (pull-down, no
   interrupt), so that a closed contact draws no current; app/main.c switches it to pull-up +
   both-edge interrupt while the probe is active. With BOARD_DEBUG_UART the debug TX pin idles
   high as a GPIO (the UART idle level); app/main.c muxes it to UART0 only while it sends a
   line. Every other DIO (BOARD_APP_PARKED_DIOS) is parked as described in board.h, the same
   state the bootloader gave the unused ones. The table lists every DIO of the package, so
   nothing is left to the PIN driver's default. */
#define BOARD_PIN_PARKED (PIN_INPUT_DIS | PIN_PULLDOWN | PIN_GPIO_OUTPUT_DIS | PIN_IRQ_DIS)

static PIN_Config pin_init_table[BOARD_DIO_COUNT + 1u];

const PIN_Config *board_pin_init_table(void) {
  unsigned n = 0;
  pin_init_table[n++] = PIN_ID(BOARD_LED_DIO) | PIN_GPIO_OUTPUT_EN | PIN_GPIO_LOW | PIN_PUSHPULL | PIN_DRVSTR_MIN;
  pin_init_table[n++] = PIN_ID(BOARD_CONTACT_DIO) | PIN_INPUT_EN | PIN_PULLDOWN | PIN_HYSTERESIS | PIN_IRQ_DIS;
#if BOARD_DEBUG_UART
  pin_init_table[n++] = PIN_ID(BOARD_UART_TX_DIO) | PIN_GPIO_OUTPUT_EN | PIN_GPIO_HIGH | PIN_PUSHPULL;
#endif
  for (unsigned dio = 0; dio < BOARD_DIO_COUNT; ++dio)
    if (BOARD_APP_PARKED_DIOS & BOARD_DIO_BIT(dio)) pin_init_table[n++] = PIN_ID(dio) | BOARD_PIN_PARKED;
  pin_init_table[n] = PIN_TERMINATE;
  return pin_init_table;
}

const PINCC26XX_HWAttrs PINCC26XX_hwAttrs = {
  .intPriority = (uint8_t)~0u, /* lowest HWI priority */
  .swiPriority = 0,            /* lowest SWI priority */
};

/* ---- RF -----------------------------------------------------------------------------------
   xoscHfAlwaysNeeded = false: the RF driver requests XOSC_HF only while the radio runs, so
   after RF_yield() the radio powers down, XOSC_HF stops and the power policy can enter
   standby. With true, the power driver would start the 24 MHz crystal on every wake-up. */
const RFCC26XX_HWAttrsV2 RFCC26XX_hwAttrs = {
  .hwiPriority = (uint8_t)~0u, /* lowest HWI priority */
  .swiPriority = 0,            /* lowest SWI priority */
  .xoscHfAlwaysNeeded = false,
  .globalCallback = NULL,
  .globalEventMask = 0,
};
