ENTRY(Reset_Handler)

HEAP_SIZE = 0xC00;
/* dxl_slave keeps a complete packet context while READ/Sync handlers build a
 * response. With 1152-byte DXL packets the worst nested foreground path is
 * about 2.8 KiB, so the generated 1 KiB default is not sufficient. */
STACK_SIZE = 0x1000;
__fault_sram_start = ORIGIN(RAM);
__fault_sram_end = ORIGIN(RAM) + LENGTH(RAM);

MEMORY
{
  ROM (rx)    : ORIGIN = 0x08020000, LENGTH = 128K
  RAM (xrw)   : ORIGIN = 0x20000000, LENGTH = 0x0FFB0
  FAULT_RETAINED (xrw) : ORIGIN = 0x2000FFB0, LENGTH = 0x40
  FAULT_LOG (r) : ORIGIN = 0x08010000, LENGTH = 24K
  EEPROM (r)  : ORIGIN = 0x08018000, LENGTH = 32K
}

ASSERT(ORIGIN(ROM) == 0x08020000 && ORIGIN(ROM) + LENGTH(ROM) == 0x08040000,
       "C5 application must occupy Flash bank 2 only")
ASSERT(ORIGIN(FAULT_LOG) >= 0x08010000 &&
       ORIGIN(FAULT_LOG) + LENGTH(FAULT_LOG) <= 0x08018000,
       "C5 fault log must remain in Flash bank 1")
ASSERT(ORIGIN(EEPROM) == 0x08018000 &&
       ORIGIN(EEPROM) + LENGTH(EEPROM) == 0x08020000,
       "C5 EEPROM must end at the Flash bank 1 boundary")
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == ORIGIN(FAULT_RETAINED),
       "C5 RAM must end at the retained fault capsule")
ASSERT(ORIGIN(FAULT_RETAINED) + LENGTH(FAULT_RETAINED) == 0x2000FFF0,
       "C5 retained fault capsule must end at the boot-entry request")

SECTIONS
{
  .vectors :
  {
    . = ALIGN(8);
    KEEP(*(.vectors));
    KEEP(*(.isr_vector));
    . = ALIGN(8);
  } > ROM

  .text :
  {
    KEEP(*(.cyclo_image_identity));
    . = ALIGN(8);
    *(.text);
    *(.text*);
    *(.glue_7);
    *(.glue_7t);
    *(.eh_frame);
    KEEP (*(.init));
    KEEP (*(.fini));
    . = ALIGN(8);
    _etext = .;
  } > ROM

  .rodata :
  {
    . = ALIGN(8);
    *(.rodata);
    *(.rodata*);
    . = ALIGN(8);
  } > ROM

  .ARM.extab (READONLY) :
  {
    . = ALIGN(8);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(8);
  } > ROM

  .ARM (READONLY) :
  {
    . = ALIGN(8);
    __exidx_start = .;
    *(.ARM.exidx*);
    __exidx_end = .;
    . = ALIGN(8);
  } > ROM

  .preinit_array (READONLY) :
  {
    . = ALIGN(8);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*));
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(8);
  } > ROM

  .init_array (READONLY) :
  {
    . = ALIGN(8);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)));
    KEEP (*(.init_array*));
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(8);
  } > ROM

  .fini_array (READONLY) :
  {
    . = ALIGN(8);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)));
    KEEP (*(.fini_array*));
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(8);
  } > ROM

  .copy.table (READONLY) :
  {
    . = ALIGN(8);
    __copy_table_start__ = .;
    LONG(LOADADDR(.data));
    LONG(ADDR(.data));
    LONG(SIZEOF(.data) / 4);
    __copy_table_end__ = .;
  } > ROM

  .zero.table (READONLY) :
  {
    . = ALIGN(8);
    __zero_table_start__ = .;
    LONG(ADDR(.bss));
    LONG(SIZEOF(.bss) / 4);
    __zero_table_end__ = .;
  } > ROM

  .data :
  {
    . = ALIGN(8);
    _sidata = LOADADDR(.data);
    __data_start__ = .;
    _sdata = .;
    *(.data);
    *(.data*);
    *(.RamFunc);
    *(.RamFunc*);
    . = ALIGN(8);
    _edata = .;
  } > RAM AT> ROM

  .bss :
  {
    . = ALIGN(8);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss);
    *(.bss*);
    *(COMMON);
    . = ALIGN(8);
    _ebss = .;
    __bss_end__ = _ebss;
  } > RAM

  .fault_retained (NOLOAD) :
  {
    . = ALIGN(8);
    KEEP(*(.noinit.k1_fault_log));
    . = ALIGN(8);
  } > FAULT_RETAINED

  ASSERT(SIZEOF(.fault_retained) == 0x40,
         "C5 retained fault capsule must be exactly 64 bytes")

  .noinit (NOLOAD) :
  {
    . = ALIGN(8);
    *(.noinit);
    *(.noinit*);
    . = ALIGN(8);
  } > RAM

  .fault_stack (NOLOAD) :
  {
    . = ALIGN(8);
    __fault_stack_bottom = .;
    . += 0x400;
    __fault_stack_top = .;
  } > RAM

  .heap (NOLOAD) :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    _heap_start = .;
    . += HEAP_SIZE;
    . = ALIGN(8);
    _heap_end = .;
    __HeapLimit = .;
  } > RAM

  .stack (NOLOAD) :
  {
    . = ALIGN(8);
    __StackLimit = .;
    . += STACK_SIZE;
    . = ALIGN(8);
    __StackTop = .;
    _estack = .;
    __stack = .;
  } > RAM

  /DISCARD/ :
  {
    libc.a (*)
    libm.a (*)
    libgcc.a (*)
  }

  .ARM.attributes 0 :
  {
    *(.ARM.attributes)
  }
}
