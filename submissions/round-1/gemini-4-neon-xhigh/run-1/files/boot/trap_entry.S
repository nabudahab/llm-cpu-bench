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
    addi sp, sp, -64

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
    csrr t0, mstatus
    li t1, 0x6000
    and t0, t0, t1
    beqz t0, 1f
    addi sp, sp, -176
    frcsr t0
    sw t0, 0(sp)
#if __riscv_flen >= 64
    fsd ft0,   8(sp)
    fsd ft1,  16(sp)
    fsd ft2,  24(sp)
    fsd ft3,  32(sp)
    fsd ft4,  40(sp)
    fsd ft5,  48(sp)
    fsd ft6,  56(sp)
    fsd ft7,  64(sp)
    fsd fa0,  72(sp)
    fsd fa1,  80(sp)
    fsd fa2,  88(sp)
    fsd fa3,  96(sp)
    fsd fa4, 104(sp)
    fsd fa5, 112(sp)
    fsd fa6, 120(sp)
    fsd fa7, 128(sp)
    fsd ft8, 136(sp)
    fsd ft9, 144(sp)
    fsd ft10,152(sp)
    fsd ft11,160(sp)
#else
    fsw ft0,   8(sp)
    fsw ft1,  12(sp)
    fsw ft2,  16(sp)
    fsw ft3,  20(sp)
    fsw ft4,  24(sp)
    fsw ft5,  28(sp)
    fsw ft6,  32(sp)
    fsw ft7,  36(sp)
    fsw fa0,  40(sp)
    fsw fa1,  44(sp)
    fsw fa2,  48(sp)
    fsw fa3,  52(sp)
    fsw fa4,  56(sp)
    fsw fa5,  60(sp)
    fsw fa6,  64(sp)
    fsw fa7,  68(sp)
    fsw ft8,  72(sp)
    fsw ft9,  76(sp)
    fsw ft10, 80(sp)
    fsw ft11, 84(sp)
#endif
1:
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    csrr t0, mstatus
    li t1, 0x6000
    and t0, t0, t1
    beqz t0, 2f
#if __riscv_flen >= 64
    fld ft0,   8(sp)
    fld ft1,  16(sp)
    fld ft2,  24(sp)
    fld ft3,  32(sp)
    fld ft4,  40(sp)
    fld ft5,  48(sp)
    fld ft6,  56(sp)
    fld ft7,  64(sp)
    fld fa0,  72(sp)
    fld fa1,  80(sp)
    fld fa2,  88(sp)
    fld fa3,  96(sp)
    fld fa4, 104(sp)
    fld fa5, 112(sp)
    fld fa6, 120(sp)
    fld fa7, 128(sp)
    fld ft8, 136(sp)
    fld ft9, 144(sp)
    fld ft10,152(sp)
    fld ft11,160(sp)
#else
    flw ft0,   8(sp)
    flw ft1,  12(sp)
    flw ft2,  16(sp)
    flw ft3,  20(sp)
    flw ft4,  24(sp)
    flw ft5,  28(sp)
    flw ft6,  32(sp)
    flw ft7,  36(sp)
    flw fa0,  40(sp)
    flw fa1,  44(sp)
    flw fa2,  48(sp)
    flw fa3,  52(sp)
    flw fa4,  56(sp)
    flw fa5,  60(sp)
    flw fa6,  64(sp)
    flw fa7,  68(sp)
    flw ft8,  72(sp)
    flw ft9,  76(sp)
    flw ft10, 80(sp)
    flw ft11, 84(sp)
#endif
    lw t0, 0(sp)
    fscsr t0
    addi sp, sp, 176
2:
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

    addi sp, sp, 64

    mret
