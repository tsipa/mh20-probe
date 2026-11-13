/* CC1310F128 bootloader: flash 0x00000-0x01FFF, CCFG at 0x1FFA8 (last sector), SRAM.
   Must match firmware/station/ProbeImageFormat.h (PIMG_BOOT_SIZE, PIMG_CCFG_SECTOR). */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 0x00002000
  CCFG  (r)   : ORIGIN = 0x0001FFA8, LENGTH = 0x00000058
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00005000
}

ENTRY(Reset_Handler)
__stack_size = 0x400;

SECTIONS
{
  /* The ROM boot code starts the vector table at address 0. */
  .vectors ORIGIN(FLASH) : { KEEP(*(.vectors)) } > FLASH

  .text : ALIGN(4)
  {
    *(.text .text.*)
    *(.rodata .rodata.*)
    . = ALIGN(4);
  } > FLASH

  .ARM.exidx : { *(.ARM.exidx* .gnu.linkonce.armexidx.*) } > FLASH

  .data : ALIGN(4)
  {
    __data_start__ = .;
    *(.data .data.*)
    . = ALIGN(4);
    __data_end__ = .;
  } > SRAM AT > FLASH
  __data_load__ = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {
    __bss_start__ = .;
    *(.bss .bss.* COMMON)
    . = ALIGN(4);
    __bss_end__ = .;
  } > SRAM

  __boot_end__ = LOADADDR(.data) + SIZEOF(.data);

  .ccfg : { KEEP(*(.ccfg)) } > CCFG

  __stack_top__ = ORIGIN(SRAM) + LENGTH(SRAM);
  ASSERT(__bss_end__ + __stack_size <= __stack_top__, "bootloader: SRAM overflow")
  ASSERT(SIZEOF(.ccfg) == 0x58, "bootloader: CCFG must be 88 bytes at 0x1FFA8")
}
