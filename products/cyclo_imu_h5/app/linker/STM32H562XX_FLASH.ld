ENTRY(Reset_Handler)

/* Safety closure is allocation-free; any heap symbol fails the build report. */
HEAP_SIZE = 0;
STACK_SIZE = 0x4000;
_Min_Heap_Size = HEAP_SIZE;
_Min_Stack_Size = STACK_SIZE;

MEMORY
{
  ROM (rx)    : ORIGIN = 0x08020000, LENGTH = 384K
  RAM (xrw)   : ORIGIN = 0x20000000, LENGTH = 0x3FFF0
  EEPROM (r)  : ORIGIN = 0x080E0000, LENGTH = 128K
  FACTORY_DATA (r) : ORIGIN = 0x080D6000, LENGTH = 16K
  CAL_BACKUP (r) : ORIGIN = 0x080DA000, LENGTH = 16K
}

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

  .cyclo_image_identity ALIGN(4) :
  {
    KEEP(*(.cyclo_image_identity));
  } > ROM

  /*
   * Keep the machine-readable manifest independent from ordinary constants.
   * The exact-size assertion rejects missing and duplicate records at link
   * time.  Exported bounds let post-link tools locate it structurally instead
   * of scanning the binary for a four-byte magic value.
   */
  .imu_build_manifest ALIGN(8) :
  {
    __imu_build_manifest_start__ = .;
    KEEP(*(.imu_build_manifest.record));
    __imu_build_manifest_end__ = .;
  } > ROM
  ASSERT(
    (__imu_build_manifest_end__ - __imu_build_manifest_start__) == 432,
    "exactly one 432-byte IMU build manifest record is required"
  )

  .imu_build_role ALIGN(4) :
  {
    __imu_build_role_start__ = .;
    KEEP(*(.imu_build_manifest.role));
    __imu_build_role_end__ = .;
  } > ROM
  ASSERT(
    (__imu_build_role_end__ - __imu_build_role_start__) == 28,
    "exactly one 28-byte IMU build artifact role marker is required"
  )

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

  .noinit (NOLOAD) :
  {
    . = ALIGN(8);
    *(.noinit);
    *(.noinit*);
    . = ALIGN(8);
  } > RAM

  .heap (NOLOAD) :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    PROVIDE(_end = .);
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

ASSERT(ORIGIN(RAM)+LENGTH(RAM) == 0x2003FFF0, "boot entry capsule must be outside RAM")
