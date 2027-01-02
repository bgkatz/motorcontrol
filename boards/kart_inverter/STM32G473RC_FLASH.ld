/*
 * Kart inverter application: STM32G473RCT6, 256 KB flash in two banks,
 * 96 KB RAM (SRAM1 80 k + SRAM2 16 k, contiguous; the 32 k CCM RAM is unused).
 * Flash map: boards/kart_inverter/flash_map.h.  Symbol names are the ones
 * ST's startup_stm32g473xx.s and Core/Src/sysmem.c expect.
 */
ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size = 0x200;
_Min_Stack_Size = 0x400;

MEMORY
{
  BOOT  (rx)  : ORIGIN = 0x08000000, LENGTH = 16K        /* the bootloader's place: today only the 8-byte start stub */
  FLASH (rx)  : ORIGIN = 0x08006000, LENGTH = 104K       /* BOOT_MAIN_BASE, BOOT_SLOT_SIZE */
  RAM   (xrw) : ORIGIN = 0x20000010, LENGTH = 96K - 16   /* the first 16 bytes carry the bootloader request across a reset */
}

SECTIONS
{
  .boot_stub : { KEEP(*(.boot_stub)) } > BOOT

  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = 0x200;           /* BOOT_HDR_OFFSET: the bootloader looks for the image header here */
    KEEP(*(.image_header))
    . = ALIGN(4);
  } > FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text*)
    *(.glue_7) *(.glue_7t) *(.eh_frame)
    KEEP(*(.init)) KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .rodata : { . = ALIGN(4); *(.rodata*) . = ALIGN(4); } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH

  .preinit_array : { PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .); } > FLASH
  .init_array : { PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) PROVIDE_HIDDEN(__init_array_end = .); } > FLASH
  .fini_array : { PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .); } > FLASH

  _sidata = LOADADDR(.data);
  .data :
  {
    . = ALIGN(8);
    _sdata = .;
    *(.data*)
    . = ALIGN(8);            /* the image ends on a multiple of 8 bytes (tools/fw_image.py) */
    _edata = .;
  } > RAM AT > FLASH

  .bss :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } > RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } > RAM
}
