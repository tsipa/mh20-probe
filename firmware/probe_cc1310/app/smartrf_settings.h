// Radio settings for the probe link (docs/probe-link.md, "Physical layer"):
// 433.92 MHz, 50 kbps 2-GFSK, +-25 kHz deviation, 4 preamble bytes 0xAA, 32-bit sync word
// 0xD391D391 MSB first, variable length (length byte first), no hardware CRC, no whitening.
#ifndef SMARTRF_SETTINGS_H
#define SMARTRF_SETTINGS_H

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_mailbox.h)
#include DeviceFamily_constructPath(driverlib/rf_common_cmd.h)
#include DeviceFamily_constructPath(driverlib/rf_prop_cmd.h)
#include <ti/drivers/rf/RF.h>

extern RF_Mode RF_prop;
extern rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup;
extern rfc_CMD_FS_t RF_cmdFs;
extern rfc_CMD_PROP_TX_t RF_cmdPropTx;
extern rfc_CMD_PROP_RX_t RF_cmdPropRx;

#endif /* SMARTRF_SETTINGS_H */
