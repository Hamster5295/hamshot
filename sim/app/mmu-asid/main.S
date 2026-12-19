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
  li t0, 0xf0000000
  li t1, 3
  sb t1, 0(t0)
3: j 3b

.macro CHECK_EQ reg, val
  li t6, \val
  bne \reg, t6, fail
.endm

// Build root and leaf tables for one ASID.
// a0 = root PA, a1 = leaf VA index (byte offset in leaf table),
// a2 = physical page PPN shifted to PTE PPN field, a3 = flags
// leaf[0] maps 0x40000000 -> pageA, leaf[1] maps 0x40001000 -> pageA+0x1000
// root[0x100] -> leaf table
main:
  la t0, m_trap
  csrw mtvec, t0
  la t0, s_trap
  csrw stvec, t0
  csrw medeleg, zero

  // physical data pages
  li t0, 0x80020000
  li t1, 0x11111111
  sw t1, 0(t0)
  li t0, 0x80021000
  li t1, 0x22222222
  sw t1, 0(t0)
  li t0, 0x80022000
  li t1, 0x33333333
  sw t1, 0(t0)
  li t0, 0x80023000
  li t1, 0x44444444
  sw t1, 0(t0)

  // root A @ 0x80010000, leaf A @ 0x80011000
  li t0, 0x80010000
  li t1, 0x200000ef          // identity superpage global RWXAD
  li t2, 0x800
  add t3, t0, t2
  sw t1, 0(t3)               // root[0x200]
  li t1, 0x20004401          // root[0x100] -> leaf 0x80011000
  li t2, 0x400
  add t3, t0, t2
  sw t1, 0(t3)
  li t0, 0x80011000
  li t1, 0x200080c7          // leafA[0]: 0x40000000 -> 0x80020000, S RWAD
  sw t1, 0(t0)
  li t1, 0x200084c7          // leafA[1]: 0x40001000 -> 0x80021000, S RWAD
  sw t1, 4(t0)

  // root B @ 0x80012000, leaf B @ 0x80013000
  li t0, 0x80012000
  li t1, 0x200000ef
  li t2, 0x800
  add t3, t0, t2
  sw t1, 0(t3)
  li t1, 0x20004c01          // rootB[0x100] -> leaf 0x80013000
  li t2, 0x400
  add t3, t0, t2
  sw t1, 0(t3)
  li t0, 0x80013000
  li t1, 0x200088c7          // leafB[0]: 0x40000000 -> 0x80022000
  sw t1, 0(t0)
  li t1, 0x20008cc7          // leafB[1]: 0x40001000 -> 0x80023000
  sw t1, 4(t0)

  // asid=1 rootA
  li t0, 0x80480010          // MODE=1 | ASID=1<<22 | PPN=0x80010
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
  // TLB entries for ASID 1
  li s0, 0x40000000
  lw t0, 0(s0)
  CHECK_EQ t0, 0x11111111
  li s1, 0x40001000
  lw t0, 0(s1)
  CHECK_EQ t0, 0x22222222

  // switch to ASID 2 rootB without sfence: same VAs must use rootB
  li t0, 0x80880012          // MODE=1 | ASID=2<<22 | PPN=0x80012
  csrw satp, t0
  lw t0, 0(s0)
  CHECK_EQ t0, 0x33333333
  lw t0, 0(s1)
  CHECK_EQ t0, 0x44444444

  // switch back to ASID 1 rootA without sfence: ASID-tagged entries
  li t0, 0x80480010
  csrw satp, t0
  lw t0, 0(s0)
  CHECK_EQ t0, 0x11111111
  lw t0, 0(s1)
  CHECK_EQ t0, 0x22222222

  // Change leafA PTE for VA 0x40000000 -> page 0x80022000, and leafA[1] -> page 0x80023000
  // in physical identity mapping (S-mode dirty stores)
  li t1, 0x200088c7
  li t2, 0x80011000
  sw t1, 0(t2)
  li t1, 0x20008cc7
  sw t1, 4(t2)

  // selective sfence.vma VA 0x40000000, ASID 1
  li t0, 0x40000000
  li t1, 1
  sfence.vma t0, t1

  lw t0, 0(s0)
  CHECK_EQ t0, 0x33333333          // VA0 flushed/remapped
  lw t0, 0(s1)
  CHECK_EQ t0, 0x22222222          // VA1 stale TLB retained

  // flush all ASID 1
  li t1, 1
  sfence.vma zero, t1
  lw t0, 0(s1)
  CHECK_EQ t0, 0x44444444          // VA1 now remapped

  csrw satp, zero
  ecall
