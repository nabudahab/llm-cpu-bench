// Spike compares result registers, dependent stores and final RAM for each
// Zba or Zbb operation. The loop rotates by every RV32 shift amount.
// Run: make sim source/core_tiles/base/performance_core.toml BENCH=datapath_tb CASE=zba_zbb
.global _start
_start:
    li s0, PRISM_RAM_BASE + 0x4000
    li a0, 0x800080ff
    li a1, 0x1234ff00
    sh1add a2, a0, a1
    sh2add a3, a1, a2
    sh3add a4, a0, a3
    andn a5, a4, a1
    orn a6, a2, a5
    xnor a7, a6, a0
    sw a7, 0(s0)
    min a2, a0, a1
    max a3, a0, a1
    minu a4, a0, a1
    maxu a5, a0, a1
    sext.b a6, a0
    sext.h a7, a0
    zext.h t0, a0
    orc.b t1, a0
    rev8 t2, a0
    clz t3, zero
    ctz t4, zero
    cpop t5, zero
    clz t3, a1
    ctz t4, a1
    cpop t5, a1
    rori t6, a1, 31
    li a2, 0
    li a3, 32
rotate_each:
    rol a4, a0, a2
    ror a5, a4, a2
    sw a5, 4(s0)
    addi s0, s0, 4
    addi a2, a2, 1
    bne a2, a3, rotate_each
    wfi
