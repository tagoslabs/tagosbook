/* STM32G0B1RBT6: 128 KB flash, SRAM from 0x20000000.
   Only the first 128 KB of the 144 KB SRAM are used (stack at top of 128 KB). */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  /* Result struct: fixed address 0x20000000, never touched by startup code. */
  .pd_state ORIGIN(RAM) (NOLOAD) : { KEEP(*(.pd_state)) } > RAM
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  ASSERT(ADDR(.pd_state) == 0x20000000, "pd_state must be at 0x20000000")
  ASSERT(SIZEOF(.pd_state) == 2336, "pd_state size changed (README decode table)")
  ASSERT(_ebss <= _estack - 1024, "RAM/stack collision")
  /DISCARD/ : { *(.comment*) *(.note*) *(.eh_frame*) *(.ARM.exidx*) *(.ARM.extab*) }
}
