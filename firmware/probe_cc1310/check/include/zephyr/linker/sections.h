/* CHECK BUILD ONLY. The CC13x2 startup_files/ccfg.c used by `make check` comes from Zephyr's
   hal_ti copy, which places the CCFG with this macro. */
#ifndef CHECK_ZEPHYR_LINKER_SECTIONS_H
#define CHECK_ZEPHYR_LINKER_SECTIONS_H
#define __ti_ccfg_section __attribute__((section(".ccfg"), used))
#endif
