OUTPUT_ARCH(riscv)
ENTRY(_start)

SECTIONS
{
  . = 0x80000000;

  .text : {
    KEEP(*(.text.entry))
    *(.text*)
  }

  .rodata : {
    *(.rodata*)
    *(.srodata*)
  }

  .data : {
    *(.data*)
    *(.sdata*)
  }

  .bss : {
    *(.bss*)
    *(.sbss*)
    *(.scommon*)
    *(COMMON)
  }

  . = ALIGN(16);
  _stack_top = .;
  . = . + 0x4000;
  _stack_pointer = .;
}
