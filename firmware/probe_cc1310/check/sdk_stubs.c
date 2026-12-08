// CHECK BUILD ONLY: empty link stubs for the TI driver libraries of the CC13x0 SDK (RF
// single-mode driver, PIN, Power, NoRTOS DPL) and for the CC13x0 RF patches, so that
// `make check` can link the application without the SDK. Nothing here runs: the check
// proves that the platform code compiles against the driver APIs and that the images link
// and fit; the code size of the real drivers is NOT included (see check/README.md).
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <NoRTOS.h>
#include <ti/drivers/dpl/ClockP.h>
#include <ti/drivers/dpl/HwiP.h>
#include <ti/drivers/PIN.h>
#include <ti/drivers/pin/PINCC26XX.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/power/PowerCC26XX.h>
#include <ti/drivers/rf/RF.h>

void NoRTOS_start(void) {}

PIN_Status PIN_init(const PIN_Config c[]) { (void)c; return PIN_SUCCESS; }
PIN_Handle PIN_open(PIN_State *s, const PIN_Config c[]) { (void)c; return s; }
PIN_Status PIN_registerIntCb(PIN_Handle h, PIN_IntCb cb) { h->pCbFunc = cb; return PIN_SUCCESS; }
uint_t PIN_getInputValue(PIN_Id id) { (void)id; return 1; }
PIN_Status PIN_setOutputValue(PIN_Handle h, PIN_Id id, uint_t v) { (void)h; (void)id; (void)v; return PIN_SUCCESS; }
PIN_Status PIN_setInterrupt(PIN_Handle h, PIN_Config c) { (void)h; (void)c; return PIN_SUCCESS; }
PIN_Status PIN_clrPendInterrupt(PIN_Handle h, PIN_Id id) { (void)h; (void)id; return PIN_SUCCESS; }
PIN_Status PIN_setConfig(PIN_Handle h, PIN_Config m, PIN_Config c) { (void)h; (void)m; (void)c; return PIN_SUCCESS; }
PIN_Status PINCC26XX_setMux(PIN_Handle h, PIN_Id id, int32_t mux) { (void)h; (void)id; (void)mux; return PIN_SUCCESS; }

int_fast16_t Power_init(void) { return Power_SOK; }
void Power_idleFunc(void) {}
int_fast16_t Power_setDependency(uint_fast16_t r) { (void)r; return Power_SOK; }
int_fast16_t Power_releaseDependency(uint_fast16_t r) { (void)r; return Power_SOK; }
int_fast16_t Power_setConstraint(uint_fast16_t c) { (void)c; return Power_SOK; }
int_fast16_t Power_releaseConstraint(uint_fast16_t c) { (void)c; return Power_SOK; }
uint_fast32_t Power_getConstraintMask(void) { return 0; }
int_fast16_t Power_registerNotify(Power_NotifyObj *o, uint_fast16_t ev, Power_NotifyFxn f, uintptr_t arg) {
  (void)o; (void)ev; (void)f; (void)arg; return Power_SOK;
}
void PowerCC26XX_standbyPolicy(void) {}
bool PowerCC26XX_calibrate(unsigned int arg) { (void)arg; return false; }

ClockP_Handle ClockP_construct(ClockP_Struct *s, ClockP_Fxn f, uint32_t t, ClockP_Params *p) {
  (void)f; (void)t; (void)p; return (ClockP_Handle)s;
}
void ClockP_Params_init(ClockP_Params *p) { p->startFlag = false; p->period = 0; p->arg = 0; }
void ClockP_setTimeout(ClockP_Handle h, uint32_t t) { (void)h; (void)t; }
void ClockP_start(ClockP_Handle h) { (void)h; }
void ClockP_stop(ClockP_Handle h) { (void)h; }
uint32_t ClockP_getSystemTickPeriod(void) { return 10; }

uintptr_t HwiP_disable(void) { return 0; }
void HwiP_restore(uintptr_t key) { (void)key; }
void HwiP_Params_init(HwiP_Params *p) { (void)p; }
HwiP_Handle HwiP_construct(HwiP_Struct *s, int n, HwiP_Fxn f, HwiP_Params *p) { (void)n; (void)f; (void)p; return (HwiP_Handle)s; }
void HwiP_post(int n) { (void)n; }
void HwiP_clearInterrupt(int n) { (void)n; }
void HwiP_enableInterrupt(int n) { (void)n; }
uint32_t ClockP_getTicksUntilInterrupt(void) { return 1u; }

void RF_Params_init(RF_Params *p) { (void)p; }
RF_Handle RF_open(RF_Object *o, RF_Mode *m, RF_RadioSetup *s, RF_Params *p) { (void)m; (void)s; (void)p; return o; }
RF_CmdHandle RF_postCmd(RF_Handle h, RF_Op *op, RF_Priority pri, RF_Callback cb, RF_EventMask ev) {
  (void)h; (void)op; (void)pri; (void)cb; (void)ev; return 0;
}
RF_Stat RF_flushCmd(RF_Handle h, RF_CmdHandle ch, uint8_t mode) { (void)h; (void)ch; (void)mode; return RF_StatSuccess; }
void RF_yield(RF_Handle h) { (void)h; }
uint32_t RF_getCurrentTime(void) { return 0u; }
int8_t RF_getRssi(RF_Handle h) { (void)h; return (int8_t)RF_GET_RSSI_ERROR_VAL; }

void rf_patch_cpe_genfsk(void) {}
void rf_patch_rfe_genfsk(void) {}
