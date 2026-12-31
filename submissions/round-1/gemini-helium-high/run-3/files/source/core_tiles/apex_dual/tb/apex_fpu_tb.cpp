#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#include "Vapex_fpu.h"
#include "verilated.h"

#pragma STDC FENV_ACCESS ON

static uint32_t f2u(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static float u2f(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
static uint64_t d2u(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double u2d(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }

static uint64_t box_s(uint32_t u) { return 0xFFFFFFFF00000000ULL | u; }
static uint32_t unbox_s(uint64_t u) { return ((u >> 32) == 0xFFFFFFFFULL) ? (uint32_t)u : 0x7FC00000U; }

static uint32_t get_flags() {
    int f = std::fetestexcept(FE_ALL_EXCEPT);
    uint32_t out = 0;
    if (f & FE_INEXACT)   out |= 1;
    if (f & FE_UNDERFLOW) out |= 2;
    if (f & FE_OVERFLOW)  out |= 4;
    if (f & FE_DIVBYZERO) out |= 8;
    if (f & FE_INVALID)   out |= 16;
    return out;
}

static void set_rm(int rm) {
    switch (rm) {
        case 0: std::fesetround(FE_TONEAREST); break;
        case 1: std::fesetround(FE_TOWARDZERO); break;
        case 2: std::fesetround(FE_DOWNWARD); break;
        case 3: std::fesetround(FE_UPWARD); break;
        default: std::fesetround(FE_TONEAREST); break;
    }
}

static void step(Vapex_fpu *dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

enum Op {
    FOP_NONE=0, FOP_FMADD=1, FOP_FMSUB=2, FOP_FNMSUB=3, FOP_FNMADD=4,
    FOP_FADD=5, FOP_FSUB=6, FOP_FMUL=7, FOP_FDIV=8, FOP_FSQRT=9,
    FOP_FSGNJ=10, FOP_FSGNJN=11, FOP_FSGNJX=12, FOP_FMIN=13, FOP_FMAX=14,
    FOP_FCVT_W_F=15, FOP_FCVT_WU_F=16, FOP_FCVT_F_W=17, FOP_FCVT_F_WU=18,
    FOP_FCVT_S_D=19, FOP_FCVT_D_S=20, FOP_FMV_X_W=21, FOP_FMV_W_X=22,
    FOP_FCLASS=23, FOP_FEQ=24, FOP_FLT=25, FOP_FLE=26
};

static uint32_t canon_f(uint32_t u) {
    if (((u >> 23) & 0xFF) == 0xFF && (u & 0x7FFFFF) != 0) return 0x7FC00000U;
    return u;
}
static uint64_t canon_d(uint64_t u) {
    if (((u >> 52) & 0x7FF) == 0x7FF && (u & 0xFFFFFFFFFFFFFULL) != 0) return 0x7FF8000000000000ULL;
    return u;
}

static std::vector<uint32_t> special_f = {
    0x00000000U, 0x80000000U, 0x00000001U, 0x80000001U,
    0x007FFFFFU, 0x807FFFFFU, 0x00800000U, 0x80800000U,
    0x3F800000U, 0xBF800000U, 0x40000000U, 0xC0000000U,
    0x3F000000U, 0xBF000000U, 0x4F000000U, 0xCF000000U,
    0x4EFFFFFFU, 0xCF000001U, 0x7F7FFFFFU, 0xFF7FFFFFU,
    0x7F800000U, 0xFF800000U, 0x7FC00000U, 0xFFC00001U,
    0x7F800001U, 0xFF800001U, 0x33800000U, 0x34000000U,
    0x00400000U, 0x00C00000U
};

static std::vector<uint64_t> special_d = {
    0x0000000000000000ULL, 0x8000000000000000ULL,
    0x0000000000000001ULL, 0x8000000000000001ULL,
    0x000FFFFFFFFFFFFFULL, 0x800FFFFFFFFFFFFFULL,
    0x0010000000000000ULL, 0x8010000000000000ULL,
    0x3FF0000000000000ULL, 0xBFF0000000000000ULL,
    0x4000000000000000ULL, 0xC000000000000000ULL,
    0x41DFFFFFFFC00000ULL, 0x41DFFFFFFFE00000ULL,
    0x41E0000000000000ULL, 0xC1E0000000000000ULL,
    0x41EFFFFFFFE00000ULL, 0x41F0000000000000ULL,
    0x7FEFFFFFFFFFFFFFULL, 0xFFEFFFFFFFFFFFFFULL,
    0x7FF0000000000000ULL, 0xFFF0000000000000ULL,
    0x7FF8000000000000ULL, 0xFFF8000000000001ULL,
    0x7FF0000000000001ULL, 0xFFF0000000000001ULL,
    0x380FFFFFE0000000ULL, 0x380FFFFFF0000000ULL,
    0x3810000000000000ULL, 0x3690000000000000ULL
};

static int errors = 0;

static void check_f(const char *opname, int rm, uint32_t a, uint32_t b, uint32_t c,
                    uint64_t got, uint32_t gf, uint32_t exp, uint32_t ef, bool strict_uf = true) {
    uint64_t exp_boxed = box_s(exp);
    // x86-64 uses tininess-before-rounding on some ops (SSE), RISC-V uses after-rounding;
    // report UF mismatches separately only if strict_uf.
    bool f_ok = (gf == ef) || (!strict_uf && ((gf ^ ef) == 2));
    if (got != exp_boxed || !f_ok) {
        if (errors < 30) {
            std::printf("FAIL %s rm=%d a=%08x b=%08x c=%08x got=%016llx f=%02x exp=%016llx ef=%02x\n",
                opname, rm, a, b, c, (unsigned long long)got, gf, (unsigned long long)exp_boxed, ef);
        }
        errors++;
    }
}

static void check_d(const char *opname, int rm, uint64_t a, uint64_t b, uint64_t c,
                    uint64_t got, uint32_t gf, uint64_t exp, uint32_t ef, bool strict_uf = true) {
    bool f_ok = (gf == ef) || (!strict_uf && ((gf ^ ef) == 2));
    if (got != exp || !f_ok) {
        if (errors < 30) {
            std::printf("FAIL %s rm=%d a=%016llx b=%016llx c=%016llx got=%016llx f=%02x exp=%016llx ef=%02x\n",
                opname, rm, (unsigned long long)a, (unsigned long long)b, (unsigned long long)c,
                (unsigned long long)got, gf, (unsigned long long)exp, ef);
        }
        errors++;
    }
}

static void run_fma_s(Vapex_fpu *dut, Op op, int rm, uint32_t a, uint32_t b, uint32_t c,
                      uint64_t &res, uint32_t &fl) {
    dut->issue_valid = 1; dut->op = op; dut->is_double = 0; dut->rm = rm;
    dut->fs1 = box_s(a); dut->fs2 = box_s(b); dut->fs3 = box_s(c);
    step(dut);
    dut->issue_valid = 0;
    for (int i = 0; i < 4; i++) {
        if (dut->fma_s_valid) { res = dut->fma_s_res; fl = dut->fma_s_fflags; return; }
        step(dut);
    }
    std::printf("TIMEOUT fma_s\n"); std::exit(1);
}

static void run_fma_d(Vapex_fpu *dut, Op op, int rm, uint64_t a, uint64_t b, uint64_t c,
                      uint64_t &res, uint32_t &fl) {
    dut->issue_valid = 1; dut->op = op; dut->is_double = 1; dut->rm = rm;
    dut->fs1 = a; dut->fs2 = b; dut->fs3 = c;
    step(dut);
    dut->issue_valid = 0;
    for (int i = 0; i < 4; i++) {
        if (dut->fma_d_valid) { res = dut->fma_d_res; fl = dut->fma_d_fflags; return; }
        step(dut);
    }
    std::printf("TIMEOUT fma_d\n"); std::exit(1);
}

static void run_div_s(Vapex_fpu *dut, Op op, int rm, uint32_t a, uint32_t b,
                      uint64_t &res, uint32_t &fl) {
    dut->issue_valid = 1; dut->op = op; dut->is_double = 0; dut->rm = rm;
    dut->fs1 = box_s(a); dut->fs2 = box_s(b);
    step(dut);
    dut->issue_valid = 0;
    for (int i = 0; i < 40; i++) {
        if (dut->div_s_done) { res = dut->div_s_res; fl = dut->div_s_fflags; return; }
        step(dut);
    }
    std::printf("TIMEOUT div_s\n"); std::exit(1);
}

static void run_div_d(Vapex_fpu *dut, Op op, int rm, uint64_t a, uint64_t b,
                      uint64_t &res, uint32_t &fl) {
    dut->issue_valid = 1; dut->op = op; dut->is_double = 1; dut->rm = rm;
    dut->fs1 = a; dut->fs2 = b;
    step(dut);
    dut->issue_valid = 0;
    for (int i = 0; i < 80; i++) {
        if (dut->div_d_done) { res = dut->div_d_res; fl = dut->div_d_fflags; return; }
        step(dut);
    }
    std::printf("TIMEOUT div_d\n"); std::exit(1);
}

int main() {
    Vapex_fpu dut;
    dut.n_rst = 0; dut.flush = 0; dut.issue_valid = 0;
    step(&dut); step(&dut);
    dut.n_rst = 1;
    step(&dut);

    std::mt19937_64 rng(0x123456789ABCDEF0ULL);

    // 1. Test FMA-S / FADD-S / FSUB-S / FMUL-S on special pairs + randoms
    int tests = 0;
    for (int rm = 0; rm < 4; rm++) {
        set_rm(rm);
        for (size_t i = 0; i < 500; i++) {
            uint32_t a = (i < special_f.size()) ? special_f[i] : (uint32_t)rng();
            uint32_t b = (i < 100) ? special_f[rng() % special_f.size()] : (uint32_t)rng();
            uint32_t c = (i < 100) ? special_f[rng() % special_f.size()] : (uint32_t)rng();
            // Also force near-cancellation pairs
            if (i >= 100 && i < 200) {
                float fa = u2f(a), fb = u2f(b);
                c = f2u(-(fa * fb)) ^ ((rng() & 1) ? (uint32_t)(rng() & 0xF) : 0U);
            }
            float fa = u2f(a), fb = u2f(b), fc = u2f(c);
            uint64_t got; uint32_t gf, ef, exp;

            // FADD
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa + fb)); ef = get_flags();
            run_fma_s(&dut, FOP_FADD, rm, a, b, 0, got, gf);
            check_f("fadd.s", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            // FMUL
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa * fb)); ef = get_flags();
            run_fma_s(&dut, FOP_FMUL, rm, a, b, 0, got, gf);
            check_f("fmul.s", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            // FMADD
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(std::fmaf(fa, fb, fc))); ef = get_flags();
            run_fma_s(&dut, FOP_FMADD, rm, a, b, c, got, gf);
            check_f("fmadd.s", rm, a, b, c, got, gf, exp, ef, false);
            tests++;

            // FNMADD: -(a*b) - c
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(std::fmaf(-fa, fb, -fc))); ef = get_flags();
            run_fma_s(&dut, FOP_FNMADD, rm, a, b, c, got, gf);
            check_f("fnmadd.s", rm, a, b, c, got, gf, exp, ef, false);
            tests++;

            // FDIV
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa / fb)); ef = get_flags();
            run_div_s(&dut, FOP_FDIV, rm, a, b, got, gf);
            check_f("fdiv.s", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            // FSQRT
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(sqrtf(fa))); ef = get_flags();
            run_div_s(&dut, FOP_FSQRT, rm, a, 0, got, gf);
            check_f("fsqrt.s", rm, a, 0, 0, got, gf, exp, ef, false);
            tests++;
        }

        // 2. Test FMA-D / FADD-D / FMUL-D / FDIV-D / FSQRT-D
        for (size_t i = 0; i < 400; i++) {
            uint64_t a = (i < special_d.size()) ? special_d[i] : rng();
            uint64_t b = (i < 100) ? special_d[rng() % special_d.size()] : rng();
            uint64_t c = (i < 100) ? special_d[rng() % special_d.size()] : rng();
            double da = u2d(a), db = u2d(b), dc = u2d(c);
            uint64_t got, exp; uint32_t gf, ef;

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_d(d2u(da + db)); ef = get_flags();
            run_fma_d(&dut, FOP_FADD, rm, a, b, 0, got, gf);
            check_d("fadd.d", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_d(d2u(da * db)); ef = get_flags();
            run_fma_d(&dut, FOP_FMUL, rm, a, b, 0, got, gf);
            check_d("fmul.d", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_d(d2u(std::fma(da, db, dc))); ef = get_flags();
            run_fma_d(&dut, FOP_FMADD, rm, a, b, c, got, gf);
            check_d("fmadd.d", rm, a, b, c, got, gf, exp, ef, false);
            tests++;

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_d(d2u(da / db)); ef = get_flags();
            run_div_d(&dut, FOP_FDIV, rm, a, b, got, gf);
            check_d("fdiv.d", rm, a, b, 0, got, gf, exp, ef, false);
            tests++;

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_d(d2u(std::sqrt(da))); ef = get_flags();
            run_div_d(&dut, FOP_FSQRT, rm, a, 0, got, gf);
            check_d("fsqrt.d", rm, a, 0, 0, got, gf, exp, ef, false);
            tests++;

            // fcvt.s.d
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u((float)da)); ef = get_flags();
            dut.issue_valid = 1; dut.op = FOP_FCVT_S_D; dut.is_double = 0; dut.rm = rm; dut.fs1 = a;
            dut.eval();
            check_f("fcvt.s.d", rm, (uint32_t)(a>>32), (uint32_t)a, 0, dut.fast_fpu_res, dut.fast_fflags, (uint32_t)exp, ef, false);
            tests++;
        }

        // 3. Test fcvt.{s,d}.{w,wu}
        for (int i = 0; i < 400; i++) {
            uint32_t x = (i == 0) ? 0 : (i == 1) ? 0x80000000U : (i == 2) ? 0x7FFFFFFFU : (i == 3) ? 0xFFFFFFFFU : (uint32_t)rng();
            std::feclearexcept(FE_ALL_EXCEPT);
            uint32_t exp_s = f2u((float)(int32_t)x); uint32_t ef_s = get_flags();
            dut.issue_valid = 1; dut.op = FOP_FCVT_F_W; dut.is_double = 0; dut.rm = rm; dut.rs1 = x;
            dut.eval();
            check_f("fcvt.s.w", rm, x, 0, 0, dut.fast_fpu_res, dut.fast_fflags, exp_s, ef_s);

            std::feclearexcept(FE_ALL_EXCEPT);
            uint32_t exp_su = f2u((float)x); uint32_t ef_su = get_flags();
            dut.issue_valid = 1; dut.op = FOP_FCVT_F_WU; dut.is_double = 0; dut.rm = rm; dut.rs1 = x;
            dut.eval();
            check_f("fcvt.s.wu", rm, x, 0, 0, dut.fast_fpu_res, dut.fast_fflags, exp_su, ef_su);

            std::feclearexcept(FE_ALL_EXCEPT);
            uint64_t exp_d = d2u((double)(int32_t)x); uint32_t ef_d = get_flags();
            dut.issue_valid = 1; dut.op = FOP_FCVT_F_W; dut.is_double = 1; dut.rm = rm; dut.rs1 = x;
            dut.eval();
            check_d("fcvt.d.w", rm, x, 0, 0, dut.fast_fpu_res, dut.fast_fflags, exp_d, ef_d);

            tests += 3;
        }
    }

    // 4. Exhaustive special_f x special_f for fadd.s / fmul.s / fdiv.s (RNE)
    set_rm(0);
    for (uint32_t a : special_f) {
        for (uint32_t b : special_f) {
            float fa = u2f(a), fb = u2f(b);
            uint64_t got; uint32_t gf, ef, exp;
            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa + fb)); ef = get_flags();
            run_fma_s(&dut, FOP_FADD, 0, a, b, 0, got, gf);
            check_f("exh fadd.s", 0, a, b, 0, got, gf, exp, ef, false);

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa * fb)); ef = get_flags();
            run_fma_s(&dut, FOP_FMUL, 0, a, b, 0, got, gf);
            check_f("exh fmul.s", 0, a, b, 0, got, gf, exp, ef, false);

            std::feclearexcept(FE_ALL_EXCEPT);
            exp = canon_f(f2u(fa / fb)); ef = get_flags();
            run_div_s(&dut, FOP_FDIV, 0, a, b, got, gf);
            check_f("exh fdiv.s", 0, a, b, 0, got, gf, exp, ef, false);
            tests += 3;
        }
    }

    // 5. NaN-boxing test
    dut.issue_valid = 1; dut.op = FOP_FMV_X_W; dut.is_double = 0; dut.fs1 = 0x12345678ABCDEF01ULL;
    dut.eval();
    if (dut.fast_gpr_res != 0xABCDEF01U) { std::printf("FAIL fmv.x.w unboxed\n"); errors++; }
    dut.issue_valid = 1; dut.op = FOP_FCLASS; dut.is_double = 0; dut.fs1 = 0x123456783F800000ULL;
    dut.eval();
    if (dut.fast_gpr_res != 0x200U) { std::printf("FAIL fclass unboxed got=%x\n", dut.fast_gpr_res); errors++; }

    std::printf("FPU test done: %d tests, %d errors\n", tests, errors);
    return errors ? 1 : 0;
}
