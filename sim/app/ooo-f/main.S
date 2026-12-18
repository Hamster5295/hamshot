/* Unlike x0, f0 participates in same-pair RAW/WAW and rollback. */
.option norvc
.text
.balign 8
.globl main
main:
    li t0, 0x6000
    csrs mstatus, t0
    csrw fcsr, zero
    li a0, 0x3fc00000
    li a1, 0x40000000
    fmv.w.x f1, a1
    .balign 8
    fmv.w.x f0, a0
    fadd.s f2, f0, f0, rne
    fmul.s f0, f2, f1, rne
    fmadd.s f0, f1, f2, f0, rne
    fsw f0, -4(sp)
    fmv.x.w t0, f0
    .balign 8
    fmv.w.x f0, a1
    fmv.w.x f0, a0
    fmv.x.w t1, f0
    flw f0, -4(sp)
    fcvt.w.s t2, f0, rtz
    li t3, 0x41400000
    bne t0, t3, fail
    bne t1, a0, fail
    li t3, 12
    bne t2, t3, fail

    li a0, 1000003
    li a1, 17
    li a2, 1
    fcvt.s.w f1, a2, rne
    fmv.w.x f0, zero
    .rept 40
    divu a3, a0, a1
    fadd.s f0, f0, f1, rne
    bnez a3, 1f
    fmv.w.x f0, zero
    fmul.s f1, f0, f1, rne
    fdiv.s f0, f0, f0, rne
    j fail
1:  fadd.s f0, f0, f1, rne
    .endr
    fcvt.w.s t0, f0, rtz
    li t1, 80
    bne t0, t1, fail
    frflags t1
    bnez t1, fail
    li a0, 0
    ret
fail:
    li a0, 1
    ret
