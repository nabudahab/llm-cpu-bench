.option norvc
.option norelax
// Machine trap vector (mtvec direct mode) for the boot ROM and RAM applications.
// Save caller-saved GPRs in 64 bytes. A hard-float build also preserves
// all floating-point registers, fcsr and mstatus.FS. The interrupted stack
// must have 16-byte alignment and room for both this frame and the handlers.
// trap_handler(mcause, mepc, mtval, mhartid) and its callbacks preserve
// the ABI's saved registers, sp, gp and tp before mret.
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
    // The interrupted code may have disabled FS. Enable it for the
    // callback and keep the old field outside the register save area.
#define FP_BYTES (__riscv_flen / 8)
#define FP_AREA (32 * FP_BYTES)
    addi sp, sp, -(FP_AREA + 16)
    li t0, 0x6000               // mstatus.FS mask
    csrrs t1, mstatus, t0
    and t1, t1, t0
    sw t1, (FP_AREA + 4)(sp)
    csrr t0, fcsr
    sw t0, FP_AREA(sp)
    .irp n,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
#if __riscv_flen == 64
    fsd f\n, (\n * FP_BYTES)(sp)
#else
    fsw f\n, (\n * FP_BYTES)(sp)
#endif
    .endr
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    .irp n,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
#if __riscv_flen == 64
    fld f\n, (\n * FP_BYTES)(sp)
#else
    flw f\n, (\n * FP_BYTES)(sp)
#endif
    .endr
    lw t0, FP_AREA(sp)
    csrw fcsr, t0
    lw t1, (FP_AREA + 4)(sp)
    li t0, 0x6000               // Restore FS after the last FP access.
    csrc mstatus, t0
    csrs mstatus, t1
    addi sp, sp, (FP_AREA + 16)
#undef FP_BYTES
#undef FP_AREA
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
