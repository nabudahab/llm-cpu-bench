// Exercise Zba, Zbb, Zbs and Zicond across all shift counts. Spike checks
// each destination, including the temporary values overwritten in the loop.
// Run: make sim configs/base.toml PROGRAM=verification/programs/bit_ops.S
// Set Base's ISA to rv32imac_zba_zbb_zbs_zicond_zicsr_zifencei first.
.global _start
_start:
    li a0, 0
    li a1, 0
    li a2, 64
1:
    sh1add a3, a0, a1
    sh2add a4, a3, a0
    sh3add a5, a1, a4
    andn t0, a0, a1
    orn t1, a0, a1
    xnor t2, t0, t1
    // Each late result feeds a consumer immediately, including a chain
    // that uses both source positions of min/max.
    clz t0, a0
    add t1, t0, a1
    ctz t2, t1
    max t1, t0, t2
    minu t2, t1, a0
    maxu t1, a0, t2
    min t2, t1, t1
    cpop t1, t2
    xor t0, t1, a0
    ctz t0, a0
    cpop t0, a0
    max t0, a0, a1
    maxu t0, a0, a1
    min t0, a0, a1
    minu t0, a0, a1
    sext.b t0, a0
    sext.h t0, a0
    zext.h t0, a0
    rol t0, a0, a1
    ror t1, t0, a1
    rori t2, t1, 31
    orc.b t0, a0
    rev8 t0, a0
    bclr t0, a0, a1
    bclri t0, a0, 31
    bext t0, a0, a1
    bexti t0, a0, 0
    binv t0, a0, a1
    binvi t0, a0, 23
    bset t0, a0, a1
    bseti t0, a0, 17
    czero.eqz t0, a5, a1
    czero.nez t0, a5, a1

    // The first iteration counts zeros in zero. The odd step spans both
    // signs and mixes the low bits used by the byte and halfword operations.
    li t0, 0x9e3779b9
    add a0, a0, t0
    addi a1, a1, 1
    bne a1, a2, 1b
    wfi
