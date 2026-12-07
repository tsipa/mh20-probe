/* CHECK BUILD ONLY. Subset of the TI CC13x0/CC26x0 PIN driver API (ti/drivers/PIN.h of the
   CC13x0 SDK), written from its documented interface for `make check`, which has no CC13x0
   SDK. The real build uses the SDK header. Bit encodings follow the SDK header. */
#ifndef CHECK_TI_DRIVERS_PIN_H
#define CHECK_TI_DRIVERS_PIN_H
#include <stdbool.h>
#include <stdint.h>

typedef unsigned int uint_t;
typedef uint32_t PIN_Config;
typedef uint8_t PIN_Id;

#define PIN_ID(x)            ((x) & 0xFF)
#define PIN_TERMINATE        0xFE
#define PIN_UNASSIGNED       0xFF
#define PIN_GEN              (((uint32_t)1) << 31)

#define PIN_INPUT_EN         (PIN_GEN | (0u << 29))
#define PIN_INPUT_DIS        (PIN_GEN | (1u << 29))
#define PIN_HYSTERESIS       (PIN_GEN | (1u << 30))
#define PIN_NOPULL           (PIN_GEN | (0u << 13))
#define PIN_PULLUP           (PIN_GEN | (1u << 13))
#define PIN_PULLDOWN         (PIN_GEN | (2u << 13))
#define PIN_BM_INPUT_EN      (1u << 29)
#define PIN_BM_HYSTERESIS    (1u << 30)
#define PIN_BM_PULLING       (0x3u << 13)
#define PIN_BM_INPUT_MODE    (PIN_BM_INPUT_EN | PIN_BM_HYSTERESIS | PIN_BM_PULLING)

#define PIN_GPIO_OUTPUT_DIS  (PIN_GEN | (0u << 23))
#define PIN_GPIO_OUTPUT_EN   (PIN_GEN | (1u << 23))
#define PIN_GPIO_LOW         (PIN_GEN | (0u << 22))
#define PIN_GPIO_HIGH        (PIN_GEN | (1u << 22))
#define PIN_PUSHPULL         (PIN_GEN | (0u << 25))
#define PIN_OPENDRAIN        (PIN_GEN | (2u << 25))
#define PIN_OPENSOURCE       (PIN_GEN | (3u << 25))
#define PIN_SLEWCTRL         (PIN_GEN | (1u << 12))
#define PIN_DRVSTR_MIN       (PIN_GEN | (0x1u << 8))
#define PIN_DRVSTR_MED       (PIN_GEN | (0x2u << 8))
#define PIN_DRVSTR_MAX       (PIN_GEN | (0x3u << 8))
#define PIN_BM_GPIO_OUTPUT_EN  (1u << 23)
#define PIN_BM_GPIO_OUTPUT_VAL (1u << 22)
#define PIN_BM_OUTPUT_BUF      (0x3u << 25)
#define PIN_BM_DRVSTR          (0xFu << 8)

#define PIN_IRQ_DIS          (PIN_GEN | (0x0u << 16))
#define PIN_IRQ_NEGEDGE      (PIN_GEN | (0x4u << 16))
#define PIN_IRQ_POSEDGE      (PIN_GEN | (0x5u << 16))
#define PIN_IRQ_BOTHEDGES    (PIN_GEN | (0x7u << 16))
#define PIN_BM_IRQ           (0x7u << 16)

typedef enum {
  PIN_SUCCESS = 0,
  PIN_ALREADY_ALLOCATED = 1,
  PIN_NO_ACCESS = 2,
  PIN_UNSUPPORTED = 3
} PIN_Status;

typedef struct PIN_State_s PIN_State;
typedef PIN_State *PIN_Handle;
typedef void (*PIN_IntCb)(PIN_Handle handle, PIN_Id pinId);
struct PIN_State_s {
  PIN_IntCb pCbFunc;
  uint64_t bmPort;
  uintptr_t userArg;
};

extern PIN_Status PIN_init(const PIN_Config aPinCfg[]);
extern PIN_Handle PIN_open(PIN_State *state, const PIN_Config pinList[]);
extern void PIN_close(PIN_Handle handle);
extern PIN_Status PIN_registerIntCb(PIN_Handle handle, PIN_IntCb callbackFxn);
extern uint_t PIN_getInputValue(PIN_Id pinId);
extern PIN_Status PIN_setOutputValue(PIN_Handle handle, PIN_Id pinId, uint_t val);
extern PIN_Status PIN_setOutputEnable(PIN_Handle handle, PIN_Id pinId, bool outputEnable);
extern PIN_Status PIN_setInterrupt(PIN_Handle handle, PIN_Config pinCfg);
extern PIN_Status PIN_clrPendInterrupt(PIN_Handle handle, PIN_Id pinId);
extern PIN_Status PIN_setConfig(PIN_Handle handle, PIN_Config bmMask, PIN_Config pinCfg);
#endif
