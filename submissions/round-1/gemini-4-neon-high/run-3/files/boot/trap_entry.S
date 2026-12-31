.option norvc
.option norelax
// Machine trap vector (mtvec direct mode) for the boot ROM and RAM applications.
// Saves the integer registers the selected C ABI may clobber in a 64-byte
// frame on the interrupted stack, calls
// trap_handler(mcause, mepc, mtval, mhartid) and returns with mret. trap_handler
// and the handlers it calls preserve the ABI's saved registers, sp, gp and tp.
// The interrupted sp must be 16-byte aligned with room for this frame plus the
// handler frames.
.section .text
.balign 4 // mtvec direct mode requires a 4-byte-aligned base.
.global trap_entry
trap_entry:
    addi sp, sp, -80

    sw ra,  0(sp)
    sw t0,  4(sp)
    sw t1,  8(sp)
    sw t2, 12(sp)

    sw a0, 16(sp)
    sw a1, 20(sp)
    sw a2, 24(sp)
    sw a3, 28(sp)
    sw a4, 32(sp)
    sw a5, 36(sp)
#ifndef __riscv_32e
    sw a6, 40(sp)
    sw a7, 44(sp)

    sw t3, 48(sp)
    sw t4, 52(sp)
    sw t5, 56(sp)
    sw t6, 60(sp)
#endif
#ifdef __riscv_flen
    sw s0, 64(sp)
    csrr s0, mstatus
    srli s0, s0, 13
    andi s0, s0, 3
    beqz s0, 1f
    csrr t0, fcsr
    sw t0, 68(sp)
    addi sp, sp, -160
#if __riscv_flen == 64
    fsd ft0,   0(sp)
    fsd ft1,   8(sp)
    fsd ft2,  16(sp)
    fsd ft3,  24(sp)
    fsd ft4,  32(sp)
    fsd ft5,  40(sp)
    fsd ft6,  48(sp)
    fsd ft7,  56(sp)
    fsd fa0,  64(sp)
    fsd fa1,  72(sp)
    fsd fa2,  80(sp)
    fsd fa3,  88(sp)
    fsd fa4,  96(sp)
    fsd fa5, 104(sp)
    fsd fa6, 112(sp)
    fsd fa7, 120(sp)
    fsd ft8, 128(sp)
    fsd ft9, 136(sp)
    fsd ft10,144(sp)
    fsd ft11,152(sp)
#else
    fsw ft0,   0(sp)
    fsw ft1,   8(sp)
    fsw ft2,  16(sp)
    fsw ft3,  24(sp)
    fsw ft4,  32(sp)
    fsw ft5,  40(sp)
    fsw ft6,  48(sp)
    fsw ft7,  56(sp)
    fsw fa0,  64(sp)
    fsw fa1,  72(sp)
    fsw fa2,  80(sp)
    fsw fa3,  88(sp)
    fsw fa4,  96(sp)
    fsw fa5, 104(sp)
    fsw fa6, 112(sp)
    fsw fa7, 120(sp)
    fsw ft8, 128(sp)
    fsw ft9, 136(sp)
    fsw ft10,144(sp)
    fsw ft11,152(sp)
#endif
1:
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    beqz s0, 2f
#if __riscv_flen == 64
    fld ft0,   0(sp)
    fld ft1,   8(sp)
    fld ft2,  16(sp)
    fld ft3,  24(sp)
    fld ft4,  32(sp)
    fld ft5,  40(sp)
    fld ft6,  48(sp)
    fld ft7,  56(sp)
    fld fa0,  64(sp)
    fld fa1,  72(sp)
    fld fa2,  80(sp)
    fld fa3,  88(sp)
    fld fa4,  96(sp)
    fld fa5, 104(sp)
    fld fa6, 112(sp)
    fld fa7, 120(sp)
    fld ft8, 128(sp)
    fld ft9, 136(sp)
    fld ft10,144(sp)
    fld ft11,152(sp)
#else
    flw ft0,   0(sp)
    flw ft1,   8(sp)
    flw ft2,  16(sp)
    flw ft3,  24(sp)
    flw ft4,  32(sp)
    flw ft5,  40(sp)
    flw ft6,  48(sp)
    flw ft7,  56(sp)
    flw fa0,  64(sp)
    flw fa1,  72(sp)
    flw fa2,  80(sp)
    flw fa3,  88(sp)
    flw fa4,  96(sp)
    flw fa5, 104(sp)
    flw fa6, 112(sp)
    flw fa7, 120(sp)
    flw ft8, 128(sp)
    flw ft9, 136(sp)
    flw ft10,144(sp)
    flw ft11,152(sp)
#endif
    addi sp, sp, 160
    lw t0, 68(sp)
    csrw fcsr, t0
2:
    lw s0, 64(sp)
#endif

    lw ra,  0(sp)
    lw t0,  4(sp)
    lw t1,  8(sp)
    lw t2, 12(sp)

    lw a0, 16(sp)
    lw a1, 20(sp)
    lw a2, 24(sp)
    lw a3, 28(sp)
    lw a4, 32(sp)
    lw a5, 36(sp)
#ifndef __riscv_32e
    lw a6, 40(sp)
    lw a7, 44(sp)

    lw t3, 48(sp)
    lw t4, 52(sp)
    lw t5, 56(sp)
    lw t6, 60(sp)
#endif

    addi sp, sp, 80

    mret
