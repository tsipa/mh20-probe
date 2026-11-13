/* Common part of the application link (included by app_slot_a.ld / app_slot_b.ld).
   The image body (what follows the 256-byte header) is everything loaded into FLASH:
   vector table, code, constants and the .data initialisers, contiguous from ORIGIN(FLASH).
   SRAM (20 KiB): RAM vector tables, .data, .bss, then the stack at the top. */
ENTRY(Reset_Handler)
__stack_size = 0x800;

SECTIONS
{
  .vectors ORIGIN(FLASH) : { KEEP(*(.vectors)) } > FLASH

  .text : ALIGN(4)
  {
    *(.text .text.*)
    *(.rodata .rodata.*)
    KEEP(*(.init)) KEEP(*(.fini))
    . = ALIGN(4);
  } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM.exidx : { *(.ARM.exidx* .gnu.linkonce.armexidx.*) } > FLASH

  /* RAM copies of the vector table made by the NoRTOS HwiP (.ramVecs) or by driverlib
     IntRegister (vtable_ram). VTOR needs 256-byte alignment. */
  .ramvecs (NOLOAD) : ALIGN(256)
  {
    _vtable_base_address = .;
    KEEP(*(.ramVecs))
    . = ALIGN(256);
    KEEP(*(vtable_ram .vtable_ram))
  } > SRAM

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

  /* End of the image body in flash; tools/mkimage.py takes the body from objcopy. */
  __image_end__ = LOADADDR(.data) + SIZEOF(.data);

  __stack_top__ = ORIGIN(SRAM) + LENGTH(SRAM);
  /* newlib's _sbrk (nosys) starts the heap here; the firmware does not use malloc. */
  end = __bss_end__;
  _end = __bss_end__;
  ASSERT(__bss_end__ + __stack_size <= __stack_top__, "application: SRAM overflow")
  ASSERT(ORIGIN(FLASH) == __slot_base + 0x100, "application: vector table must be at slot base + 0x100")
  ASSERT(__image_end__ <= __slot_base + __slot_size, "application: image larger than the slot")

  /* The CCFG belongs to the bootloader: an application must never carry one. */
  /DISCARD/ : { *(.ccfg) }
}
