/* App slot 1 at 0x08012000. Trailer lives in the 32 bytes after LENGTH. */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08012000, LENGTH = 57312
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .pd_state ORIGIN(RAM) (NOLOAD) : { KEEP(*(.pd_state)) } > RAM
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  ASSERT(ADDR(.pd_state) == 0x20000000, "pd_state must be at 0x20000000")
  ASSERT(SIZEOF(.pd_state) == 2336, "pd_state size changed (README decode table)")
  ASSERT(_ebss <= _estack - 1024, "RAM/stack collision")
  /DISCARD/ : { *(.comment*) *(.note*) *(.eh_frame*) *(.ARM.exidx*) *(.ARM.extab*) }
}
