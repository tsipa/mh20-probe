/* HOST TEST ONLY. Model of the parts of the TI CC13x0 SDK (driverlib, RF, Power, DPL) that
   app/main.c, bootloader/boot.c and the board headers use, so that they can be compiled for
   WebAssembly and run by tests/verify_mkimage.py. Names follow the CC13x0 SDK 4.20; register
   values and structure layouts are NOT the SDK's except where noted, and only the fields the
   firmware touches exist. Like the CC13x0 driverlib, it has no SysCtrlShutdown() (that is a
   CC13x2 function). The behaviour is implemented in host_model.c. PIN, PINCC26XX, ClockP and
   NoRTOS come from check/include (shared with `make check`). */
#ifndef HOST_SDK_H
#define HOST_SDK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define __STATIC_INLINE static inline

/* ---- Registers: HWREG reads and writes a table in the model ---------------------------- */
volatile uint32_t *host_reg(uint32_t addr);
#define HWREG(x) (*host_reg((uint32_t)(x)))

#define UART0_BASE          0x40001000u
#define VIMS_BASE           0x40034000u
#define WDT_BASE            0x40080000u
#define PRCM_BASE           0x40082000u
#define AON_SYSCTL_BASE     0x40090000u
#define AON_WUC_BASE        0x40091000u
#define AON_RTC_BASE        0x40092000u
#define AON_EVENT_BASE      0x40093000u
#define FCFG1_BASE          0x50001000u
#define NVIC_INT_CTRL       0xE000ED04u
#define NVIC_VTABLE         0xE000ED08u
#define NVIC_INT_CTRL_PEND_SV 0x10000000u

#define AON_RTC_O_CTL                0x00u
#define AON_RTC_O_EVFLAGS            0x04u
#define AON_RTC_O_CH0CMP             0x18u
#define AON_RTC_O_CH1CMP             0x1Cu
#define AON_RTC_O_CH2CMP             0x20u
#define AON_RTC_O_CH2CMPINC          0x24u
#define AON_RTC_O_CH1CAPT            0x28u
#define AON_RTC_O_SYNC               0x2Cu
#define AON_RTC_CTL_COMB_EV_MASK_CH1 0x00020000u
#define AON_RTC_EVFLAGS_CH0          0x00000001u
#define AON_RTC_EVFLAGS_CH1          0x00000100u
#define AON_RTC_EVFLAGS_CH2          0x00010000u
#define AON_EVENT_O_MCUWUSEL         0x00u
#define AON_EVENT_O_AUXWUSEL         0x04u
#define AON_EVENT_O_EVTOMCUSEL       0x08u
#define AON_SYSCTL_O_PWRCTL          0x00u
#define AON_SYSCTL_O_RESETCTL        0x04u
#define AON_SYSCTL_PWRCTL_DCDC_ACTIVE  0x00000004u
#define AON_SYSCTL_PWRCTL_EXT_REG_MODE 0x00000002u
#define AON_SYSCTL_PWRCTL_DCDC_EN      0x00000001u
#define AON_SYSCTL_RESETCTL_RESET_SRC_M 0x0000000Eu
#define AON_SYSCTL_RESETCTL_RESET_SRC_S 1
#define AON_WUC_O_CTL1               0x24u
#define AON_WUC_O_RECHARGESTAT       0x34u
#define PRCM_O_WARMRESET             0x110u
#define FCFG1_O_MAC_BLE_0            0x2E8u
#define FCFG1_O_MAC_15_4_0           0x2F0u
#define FCFG1_O_ICEPICK_DEVICE_ID    0x318u

/* ---- AON RTC, AON event fabric, BATMON ----------------------------------------------------- */
#define AON_RTC_CH0               0x1u
#define AON_RTC_CH1               0x2u
#define AON_RTC_MODE_CH1_CAPTURE  1u
#define AON_EVENT_IO              0x1Fu
/* ClockP guard (app/main.c): RTC channel 2 in continuous mode, AON_PROG0 interrupt. The model
   generates channel 2 events and the AON_PROG0 interrupt only with its guard model switched on
   (set_guard_model); otherwise the guard is configured but never fires. */
#define AON_RTC_CH2                  0x4u
#define AON_RTC_MODE_CH2_CONTINUOUS  1u
#define AON_EVENT_RTC_CH2            37u
#define AON_EVENT_JTAG               43u  /* the reset default of the AON_PROG0 routing (EVTOMCUSEL) */
#define AON_EVENT_MCU_EVENT0         0u
#define AON_EVENT_MCU_WU2            2u
#define INT_AON_RTC_COMB             20
#define INT_AON_PROG0                45
void AONRTCChannelDisable(uint32_t channel);
void AONRTCModeCh2Set(uint32_t mode);
void AONRTCIncValueCh2Set(uint32_t inc);
void AONRTCCompareValueSet(uint32_t channel, uint32_t value);
uint32_t AONRTCCurrentCompareValueGet(void);
void AONEventMcuSet(uint32_t mcu_event, uint32_t source);
void AONEventMcuWakeUpSet(uint32_t wu, uint32_t source);
uint64_t AONRTCCurrent64BitValueGet(void);
bool AONRTCActive(void);
void AONRTCEnable(void);
void AONRTCModeCh1Set(uint32_t mode);
void AONRTCChannelEnable(uint32_t channel);
bool AONRTCEventGet(uint32_t channel);
void AONRTCEventClear(uint32_t channel);
void AONEventRtcSet(uint32_t event);
void AONBatMonEnable(void);
uint32_t AONBatMonBatteryVoltageGet(void);  /* VDDS in volts, 3.8 fixed point */
int32_t AONBatMonTemperatureGetDegC(void);

/* ---- CPU, system control, watchdog -------------------------------------------------------- */
void CPUdelay(uint32_t count);              /* 3 CPU cycles per count */
uint32_t CPUcpsid(void);
uint32_t CPUcpsie(void);
void SysCtrlSystemReset(void);
uint32_t SysCtrlResetSourceGet(void);
void SysCtrlAonSync(void);
void WatchdogUnlock(void);
void WatchdogLock(void);
bool WatchdogLockState(void);
void WatchdogReloadSet(uint32_t load);
void WatchdogIntClear(void);
void WatchdogResetEnable(void);
void WatchdogStallEnable(void);
void WatchdogEnable(void);
bool WatchdogRunning(void);

/* ---- Flash, VIMS ----------------------------------------------------------------------------- */
#define FAPI_STATUS_SUCCESS  0x00000000u
#define VIMS_MODE_DISABLED   0x00000000u
#define VIMS_MODE_ENABLED    0x00000001u
#define VIMS_MODE_CHANGING   0x00000004u
uint32_t FlashSectorErase(uint32_t addr);
uint32_t FlashProgram(uint8_t *data, uint32_t addr, uint32_t count);
uint32_t VIMSModeGet(uint32_t base);
void VIMSModeSet(uint32_t base, uint32_t mode);
void VIMSLineBufDisable(uint32_t base);
void VIMSLineBufEnable(uint32_t base);

/* ---- GPIO, IOC, AON IO latch, PRCM, AON/AUX wake-up controllers (bootloader) ------------- */
#define IOID_UNUSED            0xFFFFFFFFu
#define IOC_PORT_GPIO          0x00000000
#define IOC_PORT_MCU_UART0_TX  0x00000010
/* IOCFG bits as in driverlib ioc.h (the zero-valued flags only document intent). */
#define IOC_IOMODE_NORMAL      0x00000000u
#define IOC_NO_WAKE_UP         0x00000000u
#define IOC_NO_EDGE            0x00000000u
#define IOC_INT_DISABLE        0x00000000u
#define IOC_IOPULL_DOWN        0x00002000u
#define IOC_IOPULL_UP          0x00004000u
#define IOC_NO_IOPULL          0x00006000u
#define IOC_INPUT_DISABLE      0x00000000u
#define IOC_INPUT_ENABLE       0x20000000u
#define IOC_HYST_DISABLE       0x00000000u
#define IOC_SLEW_DISABLE       0x00000000u
#define IOC_CURRENT_2MA        0x00000000u
#define IOC_STRENGTH_AUTO      0x00000000u
#define PRCM_DOMAIN_RFCORE     0x00000001u
#define PRCM_DOMAIN_SERIAL     0x00000002u
#define PRCM_DOMAIN_PERIPH     0x00000004u
#define PRCM_DOMAIN_VIMS       0x00000008u
#define PRCM_DOMAIN_CPU        0x00000010u
#define PRCM_DOMAIN_POWER_ON   0x00000001u
#define PRCM_PERIPH_GPIO       0x00000505u
#define AONWUC_AUX_WAKEUP      0x00000001u
#define AONWUC_AUX_ALLOW_SLEEP 0x00000000u
#define AONWUC_AUX_POWER_ON    0x00000020u
#define AONWUC_JTAG_POWER_ON   0x00000040u
#define AUX_WUC_POWER_OFF      0x00000001u
void GPIO_writeDio(uint32_t dio, uint32_t value);
void IOCPortConfigureSet(uint32_t dio, uint32_t port, uint32_t config);
void AONIOCFreezeDisable(void);
void PowerCtrlPadSleepDisable(void);
void IOCPinTypeGpioOutput(uint32_t dio);
void IOCPinTypeUart(uint32_t base, uint32_t rx, uint32_t tx, uint32_t cts, uint32_t rts);
void PRCMPowerDomainOn(uint32_t domains);
void PRCMPowerDomainOff(uint32_t domains);
uint32_t PRCMPowerDomainStatus(uint32_t domains);
void PRCMPeripheralRunEnable(uint32_t peripheral);
void PRCMLoadSet(void);
bool PRCMLoadGet(void);
void PRCMMcuPowerOff(void);
void PRCMDeepSleep(void);
void AONWUCAuxWakeupEvent(uint32_t mode);
uint32_t AONWUCPowerStatusGet(void);
void AONWUCShutDownEnable(void);
void AONWUCJtagPowerOff(void);
void AUXWUCPowerCtrl(uint32_t mode);

/* ---- UART (debug log) ----------------------------------------------------------------------- */
#define UART_CONFIG_WLEN_8    0x00000060u
#define UART_CONFIG_STOP_ONE  0x00000000u
#define UART_CONFIG_PAR_NONE  0x00000000u
void UARTConfigSetExpClk(uint32_t base, uint32_t clk, uint32_t baud, uint32_t config);
void UARTEnable(uint32_t base);
void UARTDisable(uint32_t base);
bool UARTBusy(uint32_t base);
void UARTCharPut(uint32_t base, uint8_t c);

/* ---- RF core commands and data queues (rf_mailbox.h, rf_common_cmd.h, rf_prop_cmd.h,
        rf_data_entry.h): the radio operation header shared by every command ------------ */
#define IDLE                0x0000u
#define DONE_OK             0x0400u
#define COND_ALWAYS         0u
#define COND_NEVER          1u
#define TRIG_NOW            0u
#define TRIG_REL_START      2u
#define TRIG_ABSTIME        3u
#define DATA_ENTRY_PENDING  0u
#define DATA_ENTRY_FINISHED 3u
#define DATA_ENTRY_TYPE_GEN 0u
typedef struct rfc_radioOp_s rfc_radioOp_t;
#define HOST_RADIO_OP_HEADER \
  uint16_t commandNo; uint16_t status; rfc_radioOp_t *pNextOp; uint32_t startTime; \
  struct { uint8_t triggerType; uint8_t pastTrig; } startTrigger; struct { uint8_t rule; } condition;
struct rfc_radioOp_s { HOST_RADIO_OP_HEADER };
typedef struct { HOST_RADIO_OP_HEADER } rfc_CMD_FS_t;
typedef struct { HOST_RADIO_OP_HEADER } rfc_CMD_PROP_RADIO_DIV_SETUP_t;
typedef struct { HOST_RADIO_OP_HEADER uint8_t pktLen; uint8_t *pPkt; } rfc_CMD_PROP_TX_t;
typedef struct { uint8_t *pCurrEntry; uint8_t *pLastEntry; } dataQueue_t;
typedef struct {
  HOST_RADIO_OP_HEADER
  struct { uint8_t triggerType; } endTrigger;
  uint32_t endTime;
  dataQueue_t *pQueue;
  uint8_t *pOutput;
} rfc_CMD_PROP_RX_t;
typedef struct {
  uint16_t nRxOk, nRxNok;
  uint8_t nRxIgnored, nRxStopped, nRxBufFull;
  int8_t lastRssi;
  uint32_t timeStamp;
} rfc_propRxOutput_t;
typedef struct {
  uint8_t *pNextEntry;
  uint8_t status;
  struct { uint8_t type : 2; uint8_t lenSz : 2; uint8_t irqIntv : 4; } config;
  uint16_t length;
  uint8_t data;
} rfc_dataEntryGeneral_t;

/* ---- RF driver (ti/drivers/rf/RF.h) ------------------------------------------------------- */
typedef rfc_radioOp_t RF_Op;
typedef struct { int unused; } RF_Object;
typedef RF_Object *RF_Handle;
typedef int16_t RF_CmdHandle;
typedef uint64_t RF_EventMask;
typedef int RF_Stat;
typedef enum { RF_PriorityNormal = 0 } RF_Priority;
typedef void (*RF_Callback)(RF_Handle h, RF_CmdHandle ch, RF_EventMask e);
typedef struct { uint32_t nInactivityTimeout; } RF_Params;
typedef struct { uint8_t rfMode; void (*cpePatchFxn)(void); void (*mcePatchFxn)(void); void (*rfePatchFxn)(void); } RF_Mode;
typedef union { rfc_CMD_PROP_RADIO_DIV_SETUP_t prop_div; } RF_RadioSetup;
#define RF_EventLastCmdDone      ((RF_EventMask)1 << 1)
#define RF_EventCmdDone          ((RF_EventMask)1 << 0)
#define RF_EventRxEntryDone      ((RF_EventMask)1 << 6)
#define RF_EventCmdCancelled     ((RF_EventMask)1 << 62)
#define RF_EventCmdAborted       ((RF_EventMask)1 << 61)
#define RF_EventCmdStopped       ((RF_EventMask)1 << 60)
#define RF_CMDHANDLE_FLUSH_ALL   ((RF_CmdHandle)-1)
#define RF_StatSuccess           0
void RF_Params_init(RF_Params *p);
RF_Handle RF_open(RF_Object *o, RF_Mode *mode, RF_RadioSetup *setup, RF_Params *p);
RF_CmdHandle RF_postCmd(RF_Handle h, RF_Op *op, RF_Priority pri, RF_Callback cb, RF_EventMask mask);
RF_Stat RF_flushCmd(RF_Handle h, RF_CmdHandle ch, uint8_t mode);
void RF_yield(RF_Handle h);
uint32_t RF_getCurrentTime(void);  /* radio timer, 4 MHz */
#define RF_GET_RSSI_ERROR_VAL (-128)
int8_t RF_getRssi(RF_Handle h);

/* ---- Power driver, DPL HwiP ------------------------------------------------------------------ */
#define Power_SOK                  0
#define Power_NOTIFYDONE           0
#define PowerCC26XX_PERIPH_UART0   5u
#define PowerCC26XX_DISALLOW_STANDBY 2u  /* values as in the SDK's PowerCC26XX.h */
#define PowerCC26XX_DISALLOW_IDLE    3u
#define PowerCC26XX_ENTERING_STANDBY 0x1u
#define PowerCC26XX_AWAKE_STANDBY    0x4u
typedef int_fast16_t (*Power_NotifyFxn)(uint_fast16_t eventType, uintptr_t eventArg, uintptr_t clientArg);
typedef struct {
  void *link[2];
  uint_fast16_t eventTypes;
  Power_NotifyFxn notifyFxn;
  uintptr_t clientArg;
} Power_NotifyObj;
int Power_init(void);
void Power_idleFunc(void);
int Power_setDependency(unsigned resource);
int Power_releaseDependency(unsigned resource);
int Power_setConstraint(unsigned constraint);
int Power_releaseConstraint(unsigned constraint);
uint_fast32_t Power_getConstraintMask(void);
int_fast16_t Power_registerNotify(Power_NotifyObj *obj, uint_fast16_t eventTypes, Power_NotifyFxn fxn, uintptr_t clientArg);
uintptr_t HwiP_disable(void);
void HwiP_restore(uintptr_t key);
typedef void (*HwiP_Fxn)(uintptr_t arg);
typedef struct { uintptr_t arg; uint32_t priority; bool enableInt; } HwiP_Params;
typedef struct { uint32_t data[4]; } HwiP_Struct;
typedef HwiP_Struct *HwiP_Handle;
void HwiP_Params_init(HwiP_Params *p);
HwiP_Handle HwiP_construct(HwiP_Struct *s, int interruptNum, HwiP_Fxn fxn, HwiP_Params *p);
void HwiP_post(int interruptNum);
void HwiP_clearInterrupt(int interruptNum);
void HwiP_enableInterrupt(int interruptNum);
void HwiP_disableInterrupt(int interruptNum);
uint32_t ClockP_getTicksUntilInterrupt(void);

/* Driver configuration types of board/board.c (the model does not use the values). */
typedef struct {
  void (*policyInitFxn)(void);
  void (*policyFxn)(void);
  bool (*calibrateFxn)(unsigned int arg);
  bool enablePolicy;
  bool calibrateRCOSC_LF;
  bool calibrateRCOSC_HF;
} PowerCC26XX_Config;
void PowerCC26XX_standbyPolicy(void);
bool PowerCC26XX_calibrate(unsigned int arg);
typedef struct {
  uint8_t hwiPriority;
  uint8_t swiPriority;
  bool xoscHfAlwaysNeeded;
  void *globalCallback;
  uint32_t globalEventMask;
} RFCC26XX_HWAttrsV2;

#endif /* HOST_SDK_H */
