.section .text.entry, "ax"
.globl _start
.type _start, @function

_start:
  la sp, _stack_pointer
  call main
  call stop
1:
  j 1b

.size _start, . - _start
