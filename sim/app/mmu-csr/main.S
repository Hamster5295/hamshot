.option norvc
.section .text, "ax"
.globl main

main:
  // time CSR must exist and advance
  csrr t0, time
  csrr t1, timeh
  li t2, 64
1:
  addi t2, t2, -1
  bnez t2, 1b
  csrr t3, time
  csrr t4, timeh
  bne t1, t4, 2f
  bgeu t3, t0, 3f
2:
  j fail
3:
  beq t3, t0, fail

  // RV32 envcfg high halves must be legal CSRs
  li t0, 0x12345678
  .word 0x31a29073            // csrw menvcfgh, t0
  .word 0x31a02373           // csrr t1, menvcfgh
  bne t1, t0, fail
  li t0, 0x9abcdef0
  .word 0x11a29073            // csrw senvcfgh, t0
  .word 0x11a02373           // csrr t1, senvcfgh
  bne t1, t0, fail

  // M-mode fence/fence.i/ECALL basics
  fence rw, rw
  .word 0x0000100f           // fence.i
  li a0, 0
  ret

fail:
  li a0, 1
  ret
