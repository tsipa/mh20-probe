// Internal flash erase/program for the CC13x0, shared by the bootloader and the application.
//
// Rules from TI (driverlib flash.h, NVSCC26XX driver), applied here:
// - FlashSectorErase()/FlashProgram() execute from ROM, but no code may be fetched from
//   flash while the flash is busy. PRIMASK is set for the duration, so no interrupt handler
//   or vector is fetched from flash (NMI and HardFault cannot be masked; they do not occur
//   in normal operation). An erase takes about 8-10 ms with interrupts masked.
// - The VIMS cache and line buffers are switched off around the operation and back on
//   afterwards; re-entering cache mode invalidates the cache, so no stale line survives.
// - FlashProgram() reads its source while the flash is busy, so the data is copied to a
//   stack buffer in SRAM first (the caller may pass a pointer into flash).
// - A 256-byte flash row may be programmed a limited number of times between erases (83 on
//   CC13x0). Writes are split only at the 64-byte buffer size, so a 48-byte OTA chunk is one
//   program operation.
// Callers must check the address range: these helpers protect nothing.
#ifndef BOARD_FLASH_OPS_H
#define BOARD_FLASH_OPS_H

#include <stdint.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(driverlib/cpu.h)
#include DeviceFamily_constructPath(driverlib/flash.h)
#include DeviceFamily_constructPath(driverlib/vims.h)

static inline uint32_t flash_ops_cache_off(void) {
  uint32_t mode;
  do { mode = VIMSModeGet(VIMS_BASE); } while (mode == VIMS_MODE_CHANGING);
  VIMSLineBufDisable(VIMS_BASE);
  if (mode != VIMS_MODE_DISABLED) {
    VIMSModeSet(VIMS_BASE, VIMS_MODE_DISABLED);
    while (VIMSModeGet(VIMS_BASE) != VIMS_MODE_DISABLED) {}
  }
  return mode;
}

static inline void flash_ops_cache_restore(uint32_t mode) {
  if (mode != VIMS_MODE_DISABLED) VIMSModeSet(VIMS_BASE, mode);
  VIMSLineBufEnable(VIMS_BASE);
}

/* Erases the 4 KiB sector at addr (must be sector aligned). FAPI_STATUS_SUCCESS (0) on
   success. */
static inline uint32_t flash_ops_erase(uint32_t addr) {
  const uint32_t masked = CPUcpsid();  /* previous PRIMASK */
  const uint32_t mode = flash_ops_cache_off();
  const uint32_t st = FlashSectorErase(addr);
  flash_ops_cache_restore(mode);
  if (!masked) CPUcpsie();
  return st;
}

/* Programs len bytes (bits can only be cleared) and reads them back. 0 on success. */
static inline uint32_t flash_ops_program(uint32_t addr, const uint8_t *src, uint32_t len) {
  uint8_t buf[64] __attribute__((aligned(4)));
  while (len) {
    const uint32_t n = len < sizeof buf ? len : (uint32_t)sizeof buf;
    for (uint32_t i = 0; i < n; ++i) buf[i] = src[i];
    const uint32_t masked = CPUcpsid();
    const uint32_t mode = flash_ops_cache_off();
    const uint32_t st = FlashProgram(buf, addr, n);
    flash_ops_cache_restore(mode);
    if (!masked) CPUcpsie();
    if (st != FAPI_STATUS_SUCCESS) return st ? st : 1u;
    /* Programming ANDs the data into the cells: compare with what was asked for. */
    const volatile uint8_t *f = (const volatile uint8_t *)(uintptr_t)addr;
    for (uint32_t i = 0; i < n; ++i) if (f[i] != buf[i]) return 0xFFu;
    addr += n; src += n; len -= n;
  }
  return 0;
}

#endif /* BOARD_FLASH_OPS_H */
