/* CHECK BUILD ONLY. TI DPL ClockP API (ti/drivers/dpl/ClockP.h) as in the CC13x0 SDK with the
   NoRTOS kernel, for `make check`: the CC13x2 copy used by the check is modified for Zephyr. */
#ifndef ti_dpl_ClockP__include
#define ti_dpl_ClockP__include
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*ClockP_Fxn)(uintptr_t arg);
#define ClockP_STRUCT_SIZE 36  /* >= every kernel's ClockP object (NoRTOS 32, TI-RTOS 36) */
typedef union ClockP_Struct {
  uint32_t dummy;
  char data[ClockP_STRUCT_SIZE];
} ClockP_Struct;
typedef struct { uint32_t hi; uint32_t lo; } ClockP_FreqHz;
typedef enum { ClockP_OK = 0, ClockP_FAILURE = -1 } ClockP_Status;
typedef void *ClockP_Handle;
#define ClockP_handle(x) ((ClockP_Handle)(x))
extern uint32_t ClockP_tickPeriod;
typedef struct {
  bool startFlag;
  uint32_t period;
  uintptr_t arg;
} ClockP_Params;

extern ClockP_Handle ClockP_construct(ClockP_Struct *clockP, ClockP_Fxn clockFxn, uint32_t timeout, ClockP_Params *params);
extern void ClockP_destruct(ClockP_Struct *clockP);
extern ClockP_Handle ClockP_create(ClockP_Fxn clockFxn, uint32_t timeout, ClockP_Params *params);
extern void ClockP_delete(ClockP_Handle handle);
extern void ClockP_getCpuFreq(ClockP_FreqHz *freq);
extern uint32_t ClockP_getSystemTickPeriod(void);
extern uint32_t ClockP_getSystemTicks(void);
extern uint32_t ClockP_getTicksUntilInterrupt(void);
extern uint32_t ClockP_getTimeout(ClockP_Handle handle);
extern bool ClockP_isActive(ClockP_Handle handle);
extern void ClockP_Params_init(ClockP_Params *params);
extern void ClockP_setTimeout(ClockP_Handle handle, uint32_t timeout);
extern void ClockP_start(ClockP_Handle handle);
extern void ClockP_stop(ClockP_Handle handle);
extern void ClockP_usleep(uint32_t usec);
extern void ClockP_sleep(uint32_t sec);
#endif
