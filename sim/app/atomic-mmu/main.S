.option norvc
.section .text, "ax"
.globl main

.align 2
m_trap:
  csrr t0, mcause
  li t1, 9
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
  csrr t0, scause
  la t3, trap_log
  sw t0, 0(t3)
  csrr t0, sepc
  addi t0, t0, 4
  csrw sepc, t0
  sret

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

  // Physical atomic smoke test on cacheable RAM: cached load/atomic/store coherence.
  li s0, 0x80030000
  li t0, 0x100
  sw t0, 0(s0)
  lw t1, 0(s0)             // populate L1D line
  CHECK_EQ t1, 0x100
  li t1, 5
  amoadd.w t2, t1, (s0)    // old 0x100, new 0x105, L1D line invalidated
  CHECK_EQ t2, 0x100
  lw t2, 0(s0)
  CHECK_EQ t2, 0x105
  li t1, 0x0f0f0f0f
  amoxor.w t2, t1, (s0)
  CHECK_EQ t2, 0x105
  lw t2, 0(s0)
  CHECK_EQ t2, 0x0f0f0e0a

  // LR/SC success, second SC fail, memory updated
  lr.w t2, (s0)
  CHECK_EQ t2, 0x0f0f0e0a
  li t1, 0x55aa55aa
  sc.w t3, t1, (s0)
  CHECK_EQ t3, 0
  sc.w t3, t1, (s0)
  CHECK_EQ t3, 1
  lw t2, 0(s0)
  CHECK_EQ t2, 0x55aa55aa

  // A normal store to the reserved word invalidates the reservation
  lr.w t2, (s0)
  li t1, 0x11112222
  sw t1, 0(s0)
  sc.w t3, t1, (s0)
  CHECK_EQ t3, 1

  // LR at A, SC to B must fail
  li s1, 0x80030004
  li t0, 0x33334444
  sw t0, 0(s1)
  lr.w t2, (s0)
  sc.w t3, t1, (s1)
  CHECK_EQ t3, 1
  lw t2, 0(s1)
  CHECK_EQ t2, 0x33334444

  // Sv32 mapping + hardware A/D update for AMO
  li t0, 0x80010000
  li t1, 0x200000ef
  li t2, 0x800
  add t3, t0, t2
  sw t1, 0(t3)             // identity superpage
  li t1, 0x20004401
  li t2, 0x400
  add t3, t0, t2
  sw t1, 0(t3)             // root[0x100] -> leaf 0x80011000
  li t0, 0x80011000
  li t1, 0x2000c007        // VA 0x40000000 -> PA 0x80030000, S RW, A=0 D=0
  // PPN 0x80030 << 10 = 0x2000c000; +7 = 0x2000c007
  sw t1, 0(t0)
  li t0, 0x80080010
  csrw satp, t0
  sfence.vma zero, zero
  li t0, (1 << 11)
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
  li s0, 0x40000000
  li t1, 7
  amoadd.w t2, t1, (s0)    // hardware sets A/D, returns 0x11112222, new 0x11112229
  CHECK_EQ t2, 0x11112222
  lw t3, 0(s0)
  CHECK_EQ t3, 0x11112229
  li t2, 0x80011000
  lw t3, 0(t2)
  CHECK_EQ t3, 0x2000c0c7  // A=1,D=1

  // LR/SC on translated VA
  lr.w t2, (s0)
  CHECK_EQ t2, 0x11112229
  li t1, 0x77778888
  sc.w t3, t1, (s0)
  CHECK_EQ t3, 0
  lw t2, 0(s0)
  CHECK_EQ t2, 0x77778888

  // AMO on unmapped VA -> store page fault (delegated? medeleg zero -> M trap fail)
  // keep positive path and exit
  csrw satp, zero
  ecall

.data
.align 4
trap_log: .space 16
