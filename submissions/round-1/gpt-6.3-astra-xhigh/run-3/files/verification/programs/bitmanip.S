// Spike checks each destination, including intermediate results overwritten
// before the store. The register set also fits RV32E.
// Run: make sim source/core_tiles/base/quartet_core.toml BENCH=core_tile_tb CASE=bitmanip_lat2
_start:
    la s0, results
    la s1, corners
    li t0, 8
outer:
    lw a0, 0(s1)
    la t1, corners
    li t2, 8
inner:
    // A load feeds the first shift-add. The chain uses both bypass operands.
    lw a1, 0(t1)
    sh1add a2, a0, a1
    sh2add a3, a2, a0
    sh3add a4, a2, a3
    andn a2, a4, a0
    orn a3, a0, a2
    xnor a4, a3, a1
    min a2, a0, a1
    minu a3, a0, a1
    max a4, a0, a1
    maxu a5, a0, a1
    sext.b a2, a0
    sext.h a3, a0
    zext.h a4, a0
    rev8 a5, a0
    orc.b a2, a5
    rol a3, a0, a1
    ror a4, a0, a1
    rori a5, a3, 31
    bclr a2, a0, a1
    bclri a3, a2, 31
    bext a4, a0, a1
    bexti a5, a0, 31
    binv a2, a0, a1
    binvi a3, a2, 16
    bset a4, a0, a1
    bseti a5, a4, 0
    czero.eqz a2, a0, a1
    czero.nez a3, a0, a1
    or a4, a2, a3

    // Back-to-back counts, an immediate consumer and a count feeding a store.
    clz a2, a4
    ctz a3, a4
    sh1add a5, a3, a2
    sw a5, 0(s0)
    cpop a2, a0
    sw a2, 4(s0)
    cpop zero, a1
    addi t1, t1, 4
    addi t2, t2, -1
    bnez t2, inner
    addi s1, s1, 4
    addi t0, t0, -1
    bnez t0, outer
    csrwi mie, 0
    wfi

.section .rodata
.balign 4
corners:
    .word 0, 1, 0xffffffff, 0x80000000
    .word 0x7fffffff, 0x000080fd, 0xab00cd10, 0x80000007

.section .data
.balign 4
results:
    .word 0, 0
