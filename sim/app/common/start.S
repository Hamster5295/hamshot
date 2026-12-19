.section .text.entry, "ax"
.globl _start
.type _start, @function

_start:
  la sp, _stack_pointer
  csrr t0, mhartid
  slli t0, t0, 13
  sub sp, sp, t0
  call main
  call stop
1:
  j 1b

.size _start, . - _start
