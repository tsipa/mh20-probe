/* HOST TEST ONLY (check/host). Every DeviceFamily_constructPath() include (inc/hw_xxx.h,
   driverlib/xxx.h) resolves to the one host model header. */
#ifndef HOST_DEVICEFAMILY_H
#define HOST_DEVICEFAMILY_H
#define DeviceFamily_constructPath(x) "host_sdk.h"
#endif
