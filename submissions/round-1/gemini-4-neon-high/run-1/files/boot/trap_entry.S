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
#ifdef __riscv_flen
    addi sp, sp, -80
#else
    addi sp, sp, -64
#endif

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
    li t0, 0x6000
    and s0, s0, t0
    beqz s0, 1f
#if __riscv_flen == 64
    addi sp, sp, -176
    fsd f0,    0(sp)
    fsd f1,    8(sp)
    fsd f2,   16(sp)
    fsd f3,   24(sp)
    fsd f4,   32(sp)
    fsd f5,   40(sp)
    fsd f6,   48(sp)
    fsd f7,   56(sp)
    fsd f10,  64(sp)
    fsd f11,  72(sp)
    fsd f12,  80(sp)
    fsd f13,  88(sp)
    fsd f14,  96(sp)
    fsd f15, 104(sp)
    fsd f16, 112(sp)
    fsd f17, 120(sp)
    fsd f28, 128(sp)
    fsd f29, 136(sp)
    fsd f30, 144(sp)
    fsd f31, 152(sp)
    frcsr t0
    sw t0,   160(sp)
#else
    addi sp, sp, -96
    fsw f0,   0(sp)
    fsw f1,   4(sp)
    fsw f2,   8(sp)
    fsw f3,  12(sp)
    fsw f4,  16(sp)
    fsw f5,  20(sp)
    fsw f6,  24(sp)
    fsw f7,  28(sp)
    fsw f10, 32(sp)
    fsw f11, 36(sp)
    fsw f12, 40(sp)
    fsw f13, 44(sp)
    fsw f14, 48(sp)
    fsw f15, 52(sp)
    fsw f16, 56(sp)
    fsw f17, 60(sp)
    fsw f28, 64(sp)
    fsw f29, 68(sp)
    fsw f30, 72(sp)
    fsw f31, 76(sp)
    frcsr t0
    sw t0,   80(sp)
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
    lw t0,   160(sp)
    fscsr t0
    fld f0,    0(sp)
    fld f1,    8(sp)
    fld f2,   16(sp)
    fld f3,   24(sp)
    fld f4,   32(sp)
    fld f5,   40(sp)
    fld f6,   48(sp)
    fld f7,   56(sp)
    fld f10,  64(sp)
    fld f11,  72(sp)
    fld f12,  80(sp)
    fld f13,  88(sp)
    fld f14,  96(sp)
    fld f15, 104(sp)
    fld f16, 112(sp)
    fld f17, 120(sp)
    fld f28, 128(sp)
    fld f29, 136(sp)
    fld f30, 144(sp)
    fld f31, 152(sp)
    addi sp, sp, 176
#else
    lw t0,   80(sp)
    fscsr t0
    flw f0,   0(sp)
    flw f1,   4(sp)
    flw f2,   8(sp)
    flw f3,  12(sp)
    flw f4,  16(sp)
    flw f5,  20(sp)
    flw f6,  24(sp)
    flw f7,  28(sp)
    flw f10, 32(sp)
    flw f11, 36(sp)
    flw f12, 40(sp)
    flw f13, 44(sp)
    flw f14, 48(sp)
    flw f15, 52(sp)
    flw f16, 56(sp)
    flw f17, 60(sp)
    flw f28, 64(sp)
    flw f29, 68(sp)
    flw f30, 72(sp)
    flw f31, 76(sp)
    addi sp, sp, 96
#endif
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

#ifdef __riscv_flen
    addi sp, sp, 80
#else
    addi sp, sp, 64
#endif

    mret
