.option norvc
.option norelax
// Machine trap vector (mtvec direct mode) for the boot ROM and RAM applications.
// Saves the integer registers the selected C ABI may clobber in a 64-byte
// frame on the interrupted stack, calls
// trap_handler(mcause, mepc, mtval, mhartid) and returns with mret. trap_handler
// and the handlers it calls preserve the ABI's saved registers, sp, gp and tp.
// With hardware FP, another 16 bytes and 32 FP registers preserve the full
// context across callbacks. Keep sp 16-byte aligned and leave room for these
// frames and the handler's stack.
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
#if __riscv_flen == 64
#define FP_STORE fsd
#define FP_LOAD fld
#else
#define FP_STORE fsw
#define FP_LOAD flw
#endif
#define FP_BYTES (__riscv_flen / 8)
#define FP_FRAME (16 + 32 * FP_BYTES)
    // Save FS even when the interrupted code has disabled the unit.
    // Give the callback a clean exception and rounding context.
    addi sp, sp, -FP_FRAME
    li t0, 0x6000               // mstatus.FS mask
    csrrs t1, mstatus, t0
    and t1, t1, t0
    sw t1, 0(sp)
    csrrw t1, fcsr, zero
    sw t1, 4(sp)
    .irp r, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
        FP_STORE f\r, (16 + \r * FP_BYTES)(sp)
    .endr
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    li t0, 0x6000               // enable FP for the register reloads
    csrs mstatus, t0
    .irp r, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
        FP_LOAD f\r, (16 + \r * FP_BYTES)(sp)
    .endr
    lw t1, 4(sp)
    csrw fcsr, t1
    lw t1, 0(sp)
    csrc mstatus, t0
    csrs mstatus, t1
    addi sp, sp, FP_FRAME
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
