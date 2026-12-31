.option norvc
.option norelax
// Machine trap vector (mtvec direct mode) for the boot ROM and RAM applications.
// Saves the integer registers the selected C ABI may clobber in a 64-byte
// frame on the interrupted stack, calls
// trap_handler(mcause, mepc, mtval, mhartid) and returns with mret. trap_handler
// and the handlers it calls preserve the ABI's saved registers, sp, gp and tp.
// The interrupted sp must be 16-byte aligned with room for this frame plus the
// handler frames. A build with floating-point registers adds a FLOAT_FRAME for
// the ones the ABI may clobber and fcsr, and fills it only while mstatus.FS is
// on, because a floating-point instruction traps otherwise.
#ifdef __riscv_flen
#if __riscv_flen == 64
#define FLOAT_SAVE fsd
#define FLOAT_LOAD fld
#else
#define FLOAT_SAVE fsw
#define FLOAT_LOAD flw
#endif
#define FLOAT_FRAME 176 // twenty 8-byte slots, FS at 160, fcsr at 164
.macro float_registers operation
    \operation ft0,    0(sp)
    \operation ft1,    8(sp)
    \operation ft2,   16(sp)
    \operation ft3,   24(sp)
    \operation ft4,   32(sp)
    \operation ft5,   40(sp)
    \operation ft6,   48(sp)
    \operation ft7,   56(sp)
    \operation fa0,   64(sp)
    \operation fa1,   72(sp)
    \operation fa2,   80(sp)
    \operation fa3,   88(sp)
    \operation fa4,   96(sp)
    \operation fa5,  104(sp)
    \operation fa6,  112(sp)
    \operation fa7,  120(sp)
    \operation ft8,  128(sp)
    \operation ft9,  136(sp)
    \operation ft10, 144(sp)
    \operation ft11, 152(sp)
.endm
#endif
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
    addi sp, sp, -FLOAT_FRAME
    csrr t0, mstatus
    li t1, 0x6000 // mstatus.FS
    and t0, t0, t1
    sw t0, 160(sp)
    beqz t0, trap_call
    csrr t0, fcsr
    sw t0, 164(sp)
    float_registers FLOAT_SAVE
trap_call:
#endif

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    csrr a3, mhartid

    call trap_handler

#ifdef __riscv_flen
    lw t0, 160(sp)
    beqz t0, trap_restore
    float_registers FLOAT_LOAD
    lw t0, 164(sp)
    csrw fcsr, t0
trap_restore:
    addi sp, sp, FLOAT_FRAME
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
