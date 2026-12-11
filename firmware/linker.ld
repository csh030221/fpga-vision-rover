ENTRY(_start)
MEMORY { ram (rwx) : ORIGIN = 0, LENGTH = 16K }
SECTIONS {
  .text : { KEEP(*(.text.start)) *(.text*) *(.rodata*) } > ram
  .data : { *(.data*) *(.sdata*) } > ram
  .bss (NOLOAD) : { . = ALIGN(4); _bss_begin = .; *(.bss*) *(.sbss*) *(COMMON) . = ALIGN(4); _bss_end = .; } > ram
  /DISCARD/ : { *(.eh_frame*) }
  _stack_top = ORIGIN(ram) + LENGTH(ram);
  /* The 60-sample Teach path also services UART and stop requests. */
  ASSERT(. + 1184 <= _stack_top, "Insufficient RAM for firmware stack")
}
