/* Application linked for slot B: image header at 0x10000, vector table at 0x10100.
   Must match firmware/station/ProbeImageFormat.h (PIMG_SLOT_B_BASE, PIMG_SLOT_SIZE). */
__slot_base = 0x00010000;
__slot_size = 0x0000E000;
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00010100, LENGTH = 0x0000DF00
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00005000
}
INCLUDE app_common.ld
