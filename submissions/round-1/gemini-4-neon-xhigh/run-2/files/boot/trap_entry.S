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
    addi sp, sp, -240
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
    // Save caller-saved FP registers and fcsr only when mstatus.FS != 0.
    csrr t0, mstatus
    li t1, 0x6000
    and t0, t0, t1
    sw t0, 64(sp)
    beqz t0, 1f
    frcsr t0
    sw t0, 68(sp)
#if __riscv_flen == 64
    fsd ft0,   72(sp)
    fsd ft1,   80(sp)
    fsd ft2,   88(sp)
    fsd ft3,   96(sp)
    fsd ft4,  104(sp)
    fsd ft5,  112(sp)
    fsd ft6,  120(sp)
    fsd ft7,  128(sp)
    fsd fa0,  136(sp)
    fsd fa1,  144(sp)
    fsd fa2,  152(sp)
    fsd fa3,  160(sp)
    fsd fa4,  168(sp)
    fsd fa5,  176(sp)
    fsd fa6,  184(sp)
    fsd fa7,  192(sp)
    fsd ft8,  200(sp)
    fsd ft9,  208(sp)
    fsd ft10, 216(sp)
    fsd ft11, 224(sp)
#else
    fsw ft0,   72(sp)
    fsw ft1,   76(sp)
    fsw ft2,   80(sp)
    fsw ft3,   84(sp)
    fsw ft4,   88(sp)
    fsw ft5,   92(sp)
    fsw ft6,   96(sp)
    fsw ft7,  100(sp)
    fsw fa0,  104(sp)
    fsw fa1,  108(sp)
    fsw fa2,  112(sp)
    fsw fa3,  116(sp)
    fsw fa4,  120(sp)
    fsw fa5,  124(sp)
    fsw fa6,  128(sp)
    fsw fa7,  132(sp)
    fsw ft8,  136(sp)
    fsw ft9,  140(sp)
    fsw ft10, 144(sp)
    fsw ft11, 148(sp)
#endif
1:
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    lw t0, 64(sp)
    beqz t0, 2f
    lw t0, 68(sp)
    fscsr t0
#if __riscv_flen == 64
    fld ft0,   72(sp)
    fld ft1,   80(sp)
    fld ft2,   88(sp)
    fld ft3,   96(sp)
    fld ft4,  104(sp)
    fld ft5,  112(sp)
    fld ft6,  120(sp)
    fld ft7,  128(sp)
    fld fa0,  136(sp)
    fld fa1,  144(sp)
    fld fa2,  152(sp)
    fld fa3,  160(sp)
    fld fa4,  168(sp)
    fld fa5,  176(sp)
    fld fa6,  184(sp)
    fld fa7,  192(sp)
    fld ft8,  200(sp)
    fld ft9,  208(sp)
    fld ft10, 216(sp)
    fld ft11, 224(sp)
#else
    flw ft0,   72(sp)
    flw ft1,   76(sp)
    flw ft2,   80(sp)
    flw ft3,   84(sp)
    flw ft4,   88(sp)
    flw ft5,   92(sp)
    flw ft6,   96(sp)
    flw ft7,  100(sp)
    flw fa0,  104(sp)
    flw fa1,  108(sp)
    flw fa2,  112(sp)
    flw fa3,  116(sp)
    flw fa4,  120(sp)
    flw fa5,  124(sp)
    flw fa6,  128(sp)
    flw fa7,  132(sp)
    flw ft8,  136(sp)
    flw ft9,  140(sp)
    flw ft10, 144(sp)
    flw ft11, 148(sp)
#endif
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

#ifdef __riscv_flen
    addi sp, sp, 240
#else
    addi sp, sp, 64
#endif

    mret
