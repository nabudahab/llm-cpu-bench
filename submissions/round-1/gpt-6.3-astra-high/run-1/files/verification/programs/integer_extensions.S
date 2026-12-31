// Compare the RV32 Zba, Zbb and Zicond results with Spike. Each input
// also sets the rotate distance, including zero and negative multiples of 32.
.global _start
_start:
    la s0, inputs
    la s1, inputs_end
loop:
    lw a0, 0(s0)
    addi a1, a0, -1
    sh1add a2, a0, a1
    sh2add a2, a2, a1
    sh3add a2, a2, a0
    czero.eqz a3, a2, a0
    czero.nez a4, a2, a0
    andn a2, a0, a1
    orn a3, a0, a1
    xnor a4, a2, a3
    min a2, a0, a1
    max a3, a0, a1
    minu a2, a0, a1
    maxu a3, a0, a1
    rol a2, a1, a0
    ror a3, a2, a0
    rori a4, a3, 31
    rori a5, a0, 0
    zext.h a2, a0
    sext.b a3, a0
    sext.h a4, a0
    clz a2, a0
    ctz a3, a0
    cpop a4, a0
    orc.b a5, a0
    rev8 a5, a5
    rev8 a5, a0
    addi s0, s0, 4
    bne s0, s1, loop
    csrwi mie, 0
    wfi
.balign 4
inputs:
    .word 0, 1, -1, 2, 15, 16, 31, 32, -32
    .word 0x80000000, 0x7fffffff, 0xf0010080, 0x0080ff10, 0x01234567
inputs_end:
