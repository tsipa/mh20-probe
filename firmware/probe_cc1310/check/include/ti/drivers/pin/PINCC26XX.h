/* CHECK BUILD ONLY. Subset of ti/drivers/pin/PINCC26XX.h (CC13x0 SDK) for `make check`. */
#ifndef CHECK_TI_DRIVERS_PINCC26XX_H
#define CHECK_TI_DRIVERS_PINCC26XX_H
#include <ti/drivers/PIN.h>
typedef struct PINCC26XX_HWAttrs {
  int8_t intPriority;
  int8_t swiPriority;
} PINCC26XX_HWAttrs;
/* PINCC26XX_setMux(): nMux is an IOC_PORT_* peripheral port, or PINCC26XX_MUX_GPIO for the
   GPIO module (the pin then follows its PIN driver output configuration). */
#define PINCC26XX_MUX_GPIO (-1)
extern PIN_Status PINCC26XX_setMux(PIN_Handle handle, PIN_Id pinId, int32_t nMux);
extern PIN_Status PINCC26XX_setWakeup(const PIN_Config aPinCfg[]);
#endif
