// Minimal <stdio.h> for the freestanding wasm host tests: only the formatting that
// firmware/station/ProbeParamText.h uses. tests/station_link_wasm.cpp implements it (flags '-'
// and '0', width, string precision, 'l', d i u x X s c %).
#pragma once
#include <stdarg.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif
int vsnprintf(char *buf, size_t n, const char *fmt, va_list ap) __attribute__((format(printf, 3, 0)));
int snprintf(char *buf, size_t n, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
#ifdef __cplusplus
}
#endif
