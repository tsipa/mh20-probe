/* CHECK BUILD ONLY. The CC13x0 SDK's RF driver header (RFCC26XX.h) is not available; the
   CC13x2 RF driver header declares the same client API (RF_open, RF_postCmd, RF_flushCmd,
   RF_yield, RF_Params, RFCC26XX_HWAttrsV2, events) and is used instead for `make check`. */
#ifndef CHECK_TI_DRIVERS_RFCC26XX_H
#define CHECK_TI_DRIVERS_RFCC26XX_H
#include <ti/drivers/rf/RFCC26X2.h>
#endif
