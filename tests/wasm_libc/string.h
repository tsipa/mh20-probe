// Minimal <string.h> for the freestanding wasm host tests (tests/station_link_wasm.cpp defines
// these two; ProbeParamText.h includes the header for the Arduino build).
#pragma once
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif
void *memset(void *dst, int value, size_t n);
void *memcpy(void *dst, const void *src, size_t n);
#ifdef __cplusplus
}
#endif
