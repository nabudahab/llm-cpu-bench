.option norvc
.option norelax
// Machine trap vector (mtvec direct mode) for the boot ROM and RAM applications.
// Save call-clobbered registers before trap_handler(mcause, mepc, mtval,
// mhartid) dispatches a callback. The integer frame uses 64 bytes. A hard-
// float ABI adds 20 floating registers and 16 bytes for status and alignment.
// Keep sp 16-byte aligned with room for this frame and the handlers' frames.
// The called functions preserve the ABI's saved registers, sp, gp and tp.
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
    // A callback can use floating point even if the interrupted code has
    // FS off. Preserve the interrupted rounding mode and exception flags.
    .set .Lfp_bytes, __riscv_flen / 8
    .set .Lfp_frame, 16 + 20 * .Lfp_bytes
    addi sp, sp, -.Lfp_frame
    li t0, 0x6000               // mstatus.FS
    csrrs t1, mstatus, t0
    and t1, t1, t0
    sw t1, 0(sp)
    csrr t0, fcsr
    sw t0, 4(sp)
    .set .Lsave, 16
    .irp reg, ft0,ft1,ft2,ft3,ft4,ft5,ft6,ft7,ft8,ft9,ft10,ft11,fa0,fa1,fa2,fa3,fa4,fa5,fa6,fa7
#if __riscv_flen == 64
    fsd \reg, .Lsave(sp)
#else
    fsw \reg, .Lsave(sp)
#endif
    .set .Lsave, .Lsave + .Lfp_bytes
    .endr
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    .set .Lrestore, 16
    .irp reg, ft0,ft1,ft2,ft3,ft4,ft5,ft6,ft7,ft8,ft9,ft10,ft11,fa0,fa1,fa2,fa3,fa4,fa5,fa6,fa7
#if __riscv_flen == 64
    fld \reg, .Lrestore(sp)
#else
    flw \reg, .Lrestore(sp)
#endif
    .set .Lrestore, .Lrestore + .Lfp_bytes
    .endr
    lw t0, 4(sp)
    csrw fcsr, t0
    lw t1, 0(sp)
    li t0, 0x6000               // Restore only the interrupted FS field.
    csrc mstatus, t0
    csrs mstatus, t1
    addi sp, sp, .Lfp_frame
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
