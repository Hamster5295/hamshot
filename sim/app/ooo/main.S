/* Run with Spike difftest. Long divides hold the commit head while the
 * speculative map wraps, overlapping stores fill and wrong-path writers run. */
.option norvc
.text
.balign 8
.globl main
main:
    li a0, 1000003
    li a1, 17
    li a2, 4
    li a4, 9
    li a5, 0
    sw zero, -4(sp)
loop:
    .rept 36
    divu a3, a0, a1
    addi a4, a4, 3
    bnez a3, 1f
    li a4, -1
    li a5, -2
    mul a4, a0, a1
    sw a0, -4(sp)
    li a2, -3
    j fail
1:  add a5, a5, a4
    addi a4, a4, 1
    .endr
    addi a2, a2, -1
    bnez a2, loop
    lw t0, -4(sp)
    bnez t0, fail
    li t0, 585
    bne a4, t0, fail
    li t0, 42912
    bne a5, t0, fail

    li a0, 0x11223344
    li a1, 0x80
    li a2, 0xbeef
    li a3, 0x7a
    divu t1, a0, a2
    sw a0, -4(sp)
    sb a1, -3(sp)
    sh a2, -2(sp)
    lw t0, -4(sp)
    sb a3, -2(sp)
    lh t1, -2(sp)
    li t2, 0xbeef8044
    bne t0, t2, fail
    li t2, 0xffffbe7a
    bne t1, t2, fail
    fence rw, rw
    sh a2, -4(sp)
    sb a1, -1(sp)
    lw t0, -4(sp)
    li t2, 0x807abeef
    bne t0, t2, fail
    li a0, 0
    ret
fail:
    li a0, 1
    ret
