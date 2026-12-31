ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 128K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .isr_vector : { . = ALIGN(256); KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.extab : { *(.ARM.extab*) } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .kbd_debug ORIGIN(RAM) (NOLOAD) : {
    _debug_start = .;
    KEEP(*(.kbd_debug))
    _debug_end = .;
  } > RAM
  .i2c_debug (ORIGIN(RAM) + 220) (NOLOAD) : { KEEP(*(.i2c_debug)) } > RAM
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  ASSERT(ADDR(.kbd_debug) == 0x20000000, "debug base moved")
  ASSERT(SIZEOF(.kbd_debug) == 220, "debug ABI size changed")
  ASSERT(ADDR(.i2c_debug) == 0x200000DC, "i2c debug base moved")
  ASSERT(SIZEOF(.i2c_debug) == 52, "i2c debug size changed")
  ASSERT(_ebss <= _estack - 2048, "RAM/stack collision")
  /DISCARD/ : { *(.comment*) *(.note*) *(.eh_frame*) }
}
