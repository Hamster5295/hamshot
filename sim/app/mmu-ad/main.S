.option norvc
.section .text, "ax"
.globl main

// M-mode unexpected trap / S-mode ecall exit
.align 2
m_trap:
  csrr t0, mcause
  li t1, 9                    // ecall from S: pass
  beq t0, t1, m_pass
  li t0, 0xf0000000
  li t1, 1
  sb t1, 0(t0)
1: j 1b
m_pass:
  li t0, 0xf0000000
  sb zero, 0(t0)
2: j 2b

.align 2
s_trap:
  li t0, 0xf0000000
  li t1, 3
  sb t1, 0(t0)
3: j 3b

.macro CHECK_EQ reg, val
  li t6, \val
  bne \reg, t6, fail
.endm

main:
  la t0, m_trap
  csrw mtvec, t0
  la t0, s_trap
  csrw stvec, t0
  csrw medeleg, zero

  // data page contents
  li t0, 0x80020000
  li t1, 0x12345678
  sw t1, 0(t0)

  // code page at 0x80024000: ret
  li t0, 0x80024000
  li t1, 0x00008067
  sw t1, 0(t0)

  // root page table @ 0x80010000
  li t0, 0x80010000
  li t1, 0x200000ef          // root[0x200]: identity 4MiB superpage RWXADG
  li t2, 0x800
  add t3, t0, t2
  sw t1, 0(t3)
  li t1, 0x20004401          // root[0x100] -> leaf table 0x80011000
  li t2, 0x400
  add t3, t0, t2
  sw t1, 0(t3)

  // leaf table @ 0x80011000
  li t0, 0x80011000
  li t1, 0x20008007          // [0] 0x40000000 -> 0x80020000 S RW, A=0 D=0
  sw t1, 0(t0)
  li t1, 0x20008047          // [1] 0x40001000 -> 0x80020000 S RW, A=1 D=0
  sw t1, 4(t0)
  li t1, 0x20009009          // [3] 0x40003000 -> 0x80024000 S X, A=0 D=0
  sw t1, 12(t0)

  li t0, 0x80080010
  csrw satp, t0
  sfence.vma zero, zero

  li t0, (1 << 11)           // MPP=S
  csrw mstatus, t0
  la t0, s_paged
  csrw mepc, t0
  mret

fail:
  li t0, 0xf0000000
  li t1, 2
  sb t1, 0(t0)
4: j 4b

.align 2
s_paged:
  // A=0 load -> hardware sets A only; PTE becomes 0x20008047
  li t0, 0x40000000
  lw t1, 0(t0)
  CHECK_EQ t1, 0x12345678
  li t2, 0x80011000
  lw t3, 0(t2)
  CHECK_EQ t3, 0x20008047

  // write on the same TLB entry (D cached as 0) must rewalk and set D
  li t4, 0x55aa55aa
  sw t4, 0(t0)
  fence rw, rw
  lw t3, 0(t2)
  CHECK_EQ t3, 0x200080c7
  lw t1, 0(t0)
  CHECK_EQ t1, 0x55aa55aa

  // A=1, D=0 leaf: read then store sets D only
  li t0, 0x40001000
  lw t1, 0(t0)
  CHECK_EQ t1, 0x55aa55aa
  li t2, 0x80011004
  lw t3, 0(t2)
  CHECK_EQ t3, 0x20008047
  li t4, 0xa5a5a5a5
  sw t4, 0(t0)
  fence rw, rw
  lw t3, 0(t2)
  CHECK_EQ t3, 0x200080c7
  lw t1, 0(t0)
  CHECK_EQ t1, 0xa5a5a5a5

  // A=0 execute-only leaf: fetch sets A
  li t0, 0x40003000
  la t1, after_exec
  jalr ra, 0(t0)
after_exec:
  fence rw, rw
  li t2, 0x8001100c
  lw t3, 0(t2)
  CHECK_EQ t3, 0x20009049

  // Return to M via ecall (identity-mapped code/stack are global superpage)
  csrw satp, zero
  ecall
