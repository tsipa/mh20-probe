// Radio settings for the probe link, CC1310 proprietary 2-GFSK, NoRTOS RF driver.
//
// Derived from the SmartRF Studio 7 export "50 kbps, 2-GFSK, 25 kHz deviation" for the
// CC1310 (CC13x0 SDK format), retuned to 433.92 MHz and changed to the link format in
// docs/probe-link.md. Values that differ between the 868 MHz default and the 433 MHz band,
// or depend on the module's RF front end, are marked VERIFY:
//
//   VERIFY: regenerate this file in SmartRF Studio 7 for CC1310, 433.92 MHz, 50 kbps,
//   25 kHz deviation, with the front end found on the bench (README.md, "RF bring-up"), and
//   copy the override list, txPower, rxBw and intFreq from the export. Then re-apply the
//   link format below (sync word, preamble, length, CRC off) and keep frontEndMode/biasMode
//   on the board options.
//
// Front end (board.h BOARD_RF_FRONTEND_MODE / BOARD_RF_BIAS_MODE): the Ebyte E70-433MT14S
// manual documents only a 50 Ohm antenna pad (pad 6) and DIO6/DIO7 as control outputs for an
// external LNA/PA; it does not say whether the CC1310's RF_P/RF_N go through a differential
// balun or a single-ended network, nor whether the LNA bias is internal or external. The
// default is TI's reference (differential, external bias).
#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_mailbox.h)
#include DeviceFamily_constructPath(driverlib/rf_common_cmd.h)
#include DeviceFamily_constructPath(driverlib/rf_prop_cmd.h)
#include <ti/drivers/rf/RF.h>
#include DeviceFamily_constructPath(rf_patches/rf_patch_cpe_genfsk.h)
#include DeviceFamily_constructPath(rf_patches/rf_patch_rfe_genfsk.h)

#include "board.h"
#include "LinkProtocol.h"
#include "smartrf_settings.h"

/* Carrier from LinkProtocol.h, so the probe follows a LINK_FREQ_HZ override exactly like the
   station's CC1101 table (Cc1101Packet.h): integer MHz plus a 16-bit binary fraction.
   433.92 MHz gives 0x01B1 / 0xEB85 (433.919998 MHz). loDivider 10 covers 431-527 MHz. */
#define SMARTRF_FREQ_MHZ   ((uint16_t)(LINK_FREQ_HZ / 1000000u))
#define SMARTRF_FREQ_FRACT ((uint16_t)(((uint64_t)(LINK_FREQ_HZ % 1000000u) * 65536u + 500000u) / 1000000u))
typedef char smartrf_band_check[(LINK_FREQ_HZ >= 431000000u && LINK_FREQ_HZ <= 527000000u) ? 1 : -1];
#if LINK_FREQ_HZ == 433920000u
typedef char smartrf_freq_check[(SMARTRF_FREQ_MHZ == 0x01B1u && SMARTRF_FREQ_FRACT == 0xEB85u) ? 1 : -1];
#endif

/* Front end: frontEndMode 0 differential, 1 single-ended RF_P, 2 single-ended RF_N (3..7 are
   antenna-diversity and external-switch modes this board cannot use); biasMode 0 internal,
   1 external. */
typedef char smartrf_frontend_check[(BOARD_RF_FRONTEND_MODE <= 2 && BOARD_RF_BIAS_MODE <= 1) ? 1 : -1];

/* TX power register value (CC13x0 format: [5:0] IB, [7:6] GC, [8] boost, [15:9] tempCoeff).
   0 and 10 dBm are TI's 433 MHz PA table entries (CC13x0 SDK 4.20.02.07, CC1350_LAUNCHXL_433
   examples). VERIFY: the 14 dBm value is still from the 868 MHz table. */
#if BOARD_TX_POWER_DBM == 10
#define SMARTRF_TX_POWER 0x46CBu  /* PA entry (11, 3, 0, 35) */
#elif BOARD_TX_POWER_DBM == 0
#define SMARTRF_TX_POWER 0x0EC1u  /* PA entry (1, 3, 0, 7) */
#elif BOARD_TX_POWER_DBM == 14
/* +14 dBm also needs CCFG_FORCE_VDDR_HH = 1 in the CCFG and the PA trim override below. */
#define SMARTRF_TX_POWER 0xA73Fu
#else
#error "BOARD_TX_POWER_DBM: no PA table entry for this power level"
#endif

/* RF mode object: proprietary sub-1 GHz with the generic FSK CPE/RFE patches. */
RF_Mode RF_prop = {
  .rfMode = RF_MODE_PROPRIETARY_SUB_1,
  .cpePatchFxn = &rf_patch_cpe_genfsk,
  .mcePatchFxn = 0,
  .rfePatchFxn = &rf_patch_rfe_genfsk,
};

/* Overrides for CMD_PROP_RADIO_DIV_SETUP. */
static uint32_t pOverrides[] = {
  // override_use_patch_prop_genfsk.xml
  // PHY: Use MCE ROM bank 4, RFE RAM patch
  MCE_RFE_OVERRIDE(0, 4, 0, 1, 0, 0),
  // override_synth_prop_430_510_div10.xml (as in the CC13x0 SDK's CC1350_LAUNCHXL_433 examples)
  // Synth: Set recommended RTRIM to 7
  HW_REG_OVERRIDE(0x4038, 0x0037),
  // Synth: Set Fref to 4 MHz
  (uint32_t)0x000684A3,
  // Synth: Configure fine calibration setting
  HW_REG_OVERRIDE(0x4020, 0x7F00),
  // Synth: Configure fine calibration setting
  HW_REG_OVERRIDE(0x4064, 0x0040),
  // Synth: Configure fine calibration setting
  (uint32_t)0xB1070503,
  // Synth: Configure fine calibration setting
  (uint32_t)0x05330523,
  // Synth: Set loop bandwidth after lock to 20 kHz
  (uint32_t)0x0A480583,
  // Synth: Set loop bandwidth after lock to 20 kHz
  (uint32_t)0x7AB80603,
  // Synth: Configure VCO LDO (in ADI1, set VCOLDOCFG=0x9F to use voltage input reference)
  ADI_REG_OVERRIDE(1, 4, 0x9F),
  // Synth: Configure synth LDO (in ADI1, set SLDOCTL0.COMP_CAP=1)
  ADI_HALFREG_OVERRIDE(1, 7, 0x4, 0x4),
  // Synth: Use 24 MHz XOSC as synth clock, enable extra PLL filtering
  (uint32_t)0x02010403,
  // Synth: Configure extra PLL filtering
  (uint32_t)0x00108463,
  // Synth: Increase synth programming timeout (0x04B0 RAT ticks = 300 us)
  (uint32_t)0x04B00243,
  // override_synth_disable_bias_div10.xml
  // Synth: Set divider bias to disabled
  HW32_ARRAY_OVERRIDE(0x405C, 1),
  // Synth: Set divider bias to disabled (specific for loDivider=10)
  (uint32_t)0x18000280,
  // override_phy_rx_aaf_bw_0xd.xml
  // Rx: Set anti-aliasing filter bandwidth to 0xD (in ADI0, set IFAMPCTL3[7:4]=0xD)
  ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),
  // override_phy_gfsk_rx.xml
  // VERIFY (front end): LNA bias trim, from the LaunchPad (differential, external bias); take
  // the value of the export for the front end found on the bench.
  // Rx: Set LNA bias current trim offset to 3
  (uint32_t)0x00038883,
  // Rx: Freeze RSSI on sync found event
  HW_REG_OVERRIDE(0x6084, 0x35F1),
  // override_phy_gfsk_pa_ramp_agc_reflevel_0x1a.xml
  // Tx: Enable PA ramping (0x41). Rx: Set AGC reference level to 0x1A.
  HW_REG_OVERRIDE(0x6088, 0x411A),
  // Tx: Configure PA ramping setting
  HW_REG_OVERRIDE(0x608C, 0x8213),
  // override_phy_rx_rssi_offset_neg2db.xml
  // VERIFY (front end): RSSI offset, trimmed for the 433 MHz LaunchPad front end.
  // Rx: Set RSSI offset to adjust reported RSSI by -2 dB
  (uint32_t)0x000288A3,
#if BOARD_TX_POWER_DBM == 14
  // Tx: Set PA trim to max (in ADI0, set PACTL0=0xF8), only for +14 dBm
  ADI_REG_OVERRIDE(0, 12, 0xF8),
#endif
  // End of the override list
  (uint32_t)0xFFFFFFFF,
};

/* CMD_PROP_RADIO_DIV_SETUP: 50 kbps 2-GFSK, +-25 kHz, 433.92 MHz band setup. */
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup = {
  .commandNo = 0x3807,
  .status = 0x0000,
  .pNextOp = 0,
  .startTime = 0x00000000,
  .startTrigger.triggerType = 0x0,
  .startTrigger.bEnaCmd = 0x0,
  .startTrigger.triggerNo = 0x0,
  .startTrigger.pastTrig = 0x0,
  .condition.rule = 0x1,
  .condition.nSkip = 0x0,
  .modulation.modType = 0x1,        /* GFSK */
  .modulation.deviation = 0x64,     /* 100 x 250 Hz = 25 kHz */
  .symbolRate.preScale = 0xF,
  .symbolRate.rateWord = 0x8000,    /* 50 kbps with prescaler 15 */
  /* 0x25 = 119 kHz. SmartRF's default for 50 kbps / 25 kHz is 0x24 (98 kHz), about the width
     of the signal itself: on the bench the station's frames arrived about 5 kHz off the
     probe's receiver (the CC1101 heard the probe at 0..-2 kHz), and with 98 kHz about nine
     in ten failed the CRC, always a zero read as a one in the first bytes after the sync
     word (the long zero runs of the length and type bytes, before the offset is tracked);
     -4.8 kHz more at the station and no sync word was found at all, +4.8 kHz and every
     frame passed. The CC1101 receives with 135 kHz and compensates +-34 kHz. */
  .rxBw = 0x25,
  .preamConf.nPreamBytes = LINK_PREAMBLE_BYTES,
  /* 1 = first preamble bit is 1: the preamble is 0xAA like the CC1101's, and it keeps
     alternating into the sync word 0xD3 (first bit 1 after the last preamble bit 0). */
  .preamConf.preamMode = 0x1,
  .formatConf.nSwBits = 8u * LINK_SYNC_BYTES,
  .formatConf.bBitReversal = 0x0,
  .formatConf.bMsbFirst = 0x1,      /* bytes MSB first, as the CC1101 sends them */
  .formatConf.fecMode = 0x0,
  .formatConf.whitenMode = 0x0,     /* no whitening */
  /* Front end of the module: board.h options, determined on the bench (VERIFY). */
  .config.frontEndMode = BOARD_RF_FRONTEND_MODE,
  .config.biasMode = BOARD_RF_BIAS_MODE,
  .config.analogCfgMode = 0x0,
  .config.bNoFsPowerUp = 0x0,
  .txPower = SMARTRF_TX_POWER,
  .pRegOverride = pOverrides,
  .centerFreq = SMARTRF_FREQ_MHZ,   /* 433 MHz */
  .intFreq = 0x8000,                /* VERIFY: 0x8000 = default IF; check the 433 MHz export */
  .loDivider = 0x0A,                /* 433 MHz band: divider 10 */
};

/* CMD_FS: synthesizer to LINK_FREQ_HZ (433 + 0xEB85 / 65536 = 433.920 MHz). */
rfc_CMD_FS_t RF_cmdFs = {
  .commandNo = 0x0803,
  .status = 0x0000,
  .pNextOp = 0,
  .startTime = 0x00000000,
  .startTrigger.triggerType = 0x0,
  .startTrigger.bEnaCmd = 0x0,
  .startTrigger.triggerNo = 0x0,
  .startTrigger.pastTrig = 0x0,
  .condition.rule = 0x1,
  .condition.nSkip = 0x0,
  .frequency = SMARTRF_FREQ_MHZ,
  .fractFreq = SMARTRF_FREQ_FRACT,
  .synthConf.bTxMode = 0x0,
  .synthConf.refFreq = 0x0,
};

/* CMD_PROP_TX: pPkt and pktLen are set per frame by app/main.c. With bVarLen the radio
   sends pktLen as the length byte, then pktLen bytes from pPkt (= frame f[1..L]). */
rfc_CMD_PROP_TX_t RF_cmdPropTx = {
  .commandNo = 0x3801,
  .status = 0x0000,
  .pNextOp = 0,
  .startTime = 0x00000000,
  .startTrigger.triggerType = 0x0,
  .startTrigger.bEnaCmd = 0x0,
  .startTrigger.triggerNo = 0x0,
  .startTrigger.pastTrig = 0x0,
  .condition.rule = 0x1,
  .condition.nSkip = 0x0,
  .pktConf.bFsOff = 0x0,            /* keep the synthesizer on for the following RX/TX */
  .pktConf.bUseCrc = 0x0,           /* CRC-16 is computed in software (LinkProtocol.h) */
  .pktConf.bVarLen = 0x1,
  .pktLen = 0,
  .syncWord = LINK_SYNC_WORD,
  .pPkt = 0,
};

/* CMD_PROP_RX: one frame, length byte included in the stored entry, RSSI appended.
   endType 0: a frame whose sync word was found before the end trigger is received to its
   end. bRepeatNok: a frame rejected by the radio (length > maxPktLen) restarts the sync
   search instead of ending the window. endTrigger/endTime, pQueue are set by app/main.c. */
rfc_CMD_PROP_RX_t RF_cmdPropRx = {
  .commandNo = 0x3802,
  .status = 0x0000,
  .pNextOp = 0,
  .startTime = 0x00000000,
  .startTrigger.triggerType = 0x0,
  .startTrigger.bEnaCmd = 0x0,
  .startTrigger.triggerNo = 0x0,
  .startTrigger.pastTrig = 0x0,
  .condition.rule = 0x1,
  .condition.nSkip = 0x0,
  .pktConf.bFsOff = 0x0,
  .pktConf.bRepeatOk = 0x0,
  .pktConf.bRepeatNok = 0x1,
  .pktConf.bUseCrc = 0x0,
  .pktConf.bVarLen = 0x1,
  .pktConf.bChkAddress = 0x0,
  .pktConf.endType = 0x0,
  .pktConf.filterOp = 0x0,
  .rxConf.bAutoFlushIgnored = 0x0,
  .rxConf.bAutoFlushCrcErr = 0x0,
  .rxConf.bIncludeHdr = 0x1,
  .rxConf.bIncludeCrc = 0x0,
  .rxConf.bAppendRssi = 0x1,
  .rxConf.bAppendTimestamp = 0x0,
  .rxConf.bAppendStatus = 0x0,
  .syncWord = LINK_SYNC_WORD,
  .maxPktLen = LINK_MAX_LEN,
  .address0 = 0,
  .address1 = 0,
  .endTrigger.triggerType = TRIG_REL_START,
  .endTrigger.bEnaCmd = 0x0,
  .endTrigger.triggerNo = 0x0,
  .endTrigger.pastTrig = 0x1,
  .endTime = 0,
  .pQueue = 0,
  .pOutput = 0,
};
