/* Interrupts, reported beside the score. A Prism PlatformIO application like board_check, for the board only.
   It prints one line per check, then BOARD CHECK PASS or BOARD CHECK FAIL. A check that can stop the program comes late. */
#include <stdint.h>
#include "prism_irq_handlers.h"
#include "prism_memory_map.h"
#include "riscv.h"
#include "trap.h"

#define MIE_BIT 8u /* mstatus.MIE */
#define TIMER_BIT (UINT32_C(1) << IRQ_TIMER)

static uint32_t failures;

static void put(char c)
{
    while (!(PRISM_UART->status & PRISM_UART_STATUS_TX_READY_MASK)) {
    }
    PRISM_UART->tx = (uint8_t)c;
}

static void text(const char *s)
{
    while (*s) {
        put(*s++);
    }
}

static void check(const char *name, int good, uint32_t detail)
{
    text(good ? "ok   " : "FAIL ");
    text(name);
    if (!good) {
        put(' ');
        for (int shift = 28; shift >= 0; shift -= 4) {
            put("0123456789abcdef"[(detail >> shift) & 15u]);
        }
        failures++;
    }
    put('\n');
}

static uint32_t ticks(void)
{
    return PRISM_TIMER->mtime_low;
}

static void deadline(uint32_t delay)
{
    uint64_t when = (((uint64_t)PRISM_TIMER->mtime_high << 32) | PRISM_TIMER->mtime_low) + delay;
    PRISM_TIMER->mtimecmp_low = UINT32_MAX;
    PRISM_TIMER->mtimecmp_high = (uint32_t)(when >> 32);
    PRISM_TIMER->mtimecmp_low = (uint32_t)when;
}

/* ---- through Prism's own trap entry ---- */

static volatile uint32_t timer_count, timer_early, timer_late, software_count, spi_count, period;

void timer_irq_handler(void)
{
    int32_t late = (int32_t)(ticks() - PRISM_TIMER->mtimecmp_low);
    timer_early += late < 0;
    timer_late += late > 2000;
    timer_count++;
    deadline(period);
}

void software_irq_handler(void)
{
    software_count++;
}

void spi_irq_handler(void)
{
    PRISM_SPI->irq_pending = PRISM_SPI_IRQ_PENDING_COMPLETE_MASK;
    spi_count++;
}

/* noipa: the compiler would otherwise run this once and compare the result with itself. */
static __attribute__((noipa)) uint32_t busy(uint32_t rounds)
{
    uint32_t a = 1, b = 2, c = 3;
    for (uint32_t i = 0; i < rounds; i++) {
        a = a * 5u + b;
        b = (b ^ (c >> 3)) + i;
        c = (c << 1) - a;
    }
    return a ^ b ^ c;
}

/* ---- precise interrupts ----
   kernel() repeats groups of eight instructions in a straight line. irq_vector notes, at every timer interrupt, mepc and
   what the instructions have changed. mepc says how many of them must have taken effect, each exactly once. */

#define GROUPS 64u
#define TURNS 200u
#define RECORDS 256u
#define ROUNDS 16u

typedef struct {
    uint32_t pc, cause, count, loaded, square, threes, turns_left, quotient, total, stored, added;
} record_t;

typedef struct {
    uint32_t saved[3];     /* 0: t3 to t5 */
    record_t *next;        /* 12 */
    volatile void *timer;  /* 16 */
    uint32_t left;         /* 20: records still free */
    uint32_t seed;         /* 24 */
} context_t;

typedef struct {
    uint32_t stored, added;
} cells_t;

static record_t records[RECORDS];
static context_t context;
static cells_t cells;

extern const char kernel_loop[];
void irq_vector(void);
void kernel(cells_t *cells, uint32_t turns, record_t *end);

__asm__(
    ".option push\n.option norvc\n.text\n.balign 64\n"
    "kernel:\n"
    " addi sp, sp, -48\n"
    " sw s2, 0(sp)\n sw s3, 4(sp)\n sw s4, 8(sp)\n sw s5, 12(sp)\n sw s6, 16(sp)\n"
    " sw s7, 20(sp)\n sw s8, 24(sp)\n sw s9, 28(sp)\n sw s10, 32(sp)\n sw s11, 36(sp)\n"
    " mv s3, a0\n addi s9, a0, 4\n mv s6, a1\n li s8, 1\n"
    " li s2, 0\n li s4, 0\n li s5, 0\n li s7, 0\n li s10, 0\n li s11, 0\n"
    " csrsi mstatus, 8\n"
    "kernel_loop:\n"
    ".rept 64\n"
    " addi s2, s2, 1\n"
    " sw s2, 0(s3)\n"
    " lw s4, 0(s3)\n"
    " mul s7, s2, s2\n"
    " addi s5, s5, 3\n"
    " amoadd.w zero, s8, (s9)\n"
    " divu s10, s7, s2\n"
    " add s11, s11, s10\n"
    ".endr\n"
    " addi s6, s6, -1\n"
    " bnez s6, kernel_loop\n"
    " csrci mstatus, 8\n"
    " li t0, 0\n sw t0, 0(a2)\n sw t0, 4(a2)\n"
    " sw s2, 8(a2)\n sw s4, 12(a2)\n sw s7, 16(a2)\n sw s5, 20(a2)\n sw s6, 24(a2)\n sw s10, 28(a2)\n sw s11, 32(a2)\n"
    " lw t0, 0(s3)\n sw t0, 36(a2)\n lw t0, 0(s9)\n sw t0, 40(a2)\n"
    " lw s2, 0(sp)\n lw s3, 4(sp)\n lw s4, 8(sp)\n lw s5, 12(sp)\n lw s6, 16(sp)\n"
    " lw s7, 20(sp)\n lw s8, 24(sp)\n lw s9, 28(sp)\n lw s10, 32(sp)\n lw s11, 36(sp)\n"
    " addi sp, sp, 48\n ret\n"

    ".balign 64\n"
    "irq_vector:\n"
    " csrrw t6, mscratch, t6\n"
    " sw t3, 0(t6)\n sw t4, 4(t6)\n sw t5, 8(t6)\n"
    " lw t5, 16(t6)\n li t4, -1\n sw t4, 8(t5)\n sw t4, 12(t5)\n" /* no deadline */
    " lw t4, 20(t6)\n beqz t4, 1f\n addi t4, t4, -1\n sw t4, 20(t6)\n"
    " lw t5, 12(t6)\n"
    " csrr t4, mepc\n sw t4, 0(t5)\n csrr t4, mcause\n sw t4, 4(t5)\n"
    " sw s2, 8(t5)\n sw s4, 12(t5)\n sw s7, 16(t5)\n sw s5, 20(t5)\n sw s6, 24(t5)\n sw s10, 28(t5)\n sw s11, 32(t5)\n"
    " lw t4, 0(s3)\n sw t4, 36(t5)\n lw t4, 0(s9)\n sw t4, 40(t5)\n"
    " addi t5, t5, 44\n sw t5, 12(t6)\n"
    " lw t4, 24(t6)\n slli t5, t4, 13\n xor t4, t4, t5\n srli t5, t4, 17\n xor t4, t4, t5\n slli t5, t4, 5\n xor t4, t4, t5\n sw t4, 24(t6)\n"
    " andi t4, t4, 255\n addi t4, t4, 40\n"                      /* the next one in 40 to 295 ticks */
    " lw t5, 16(t6)\n lw t3, 4(t5)\n sw t3, 12(t5)\n lw t3, 0(t5)\n add t3, t3, t4\n sw t3, 8(t5)\n"
    "1:\n"
    " lw t3, 0(t6)\n lw t4, 4(t6)\n lw t5, 8(t6)\n"
    " csrrw t6, mscratch, t6\n"
    " mret\n"
    ".option pop\n");

/* Whether a record is what the machine must hold after exactly `done` groups and `step` more instructions. */
static int exact(const record_t *r, uint32_t done, uint32_t step)
{
    uint32_t square = done + (step > 3);
    return r->count == done + (step > 0) && r->stored == done + (step > 1) && r->loaded == done + (step > 2) &&
           r->square == square * square && r->threes == 3 * (done + (step > 4)) && r->added == done + (step > 5) &&
           r->quotient == done + (step > 6) && r->total == done * (done + 1) / 2;
}

static uint32_t taken, wrong, first_wrong, bad_result;

static void judge(const record_t *r)
{
    uint32_t index = (r->pc - (uint32_t)(uintptr_t)kernel_loop) / 4, turn = TURNS - r->turns_left, good;
    if (index < 8 * GROUPS) { /* a core may take interrupts at some of these places only */
        good = exact(r, turn * GROUPS + index / 8, index % 8);
    }
    else if (index == 8 * GROUPS) {
        good = exact(r, (turn + 1) * GROUPS, 0);
    }
    else {
        good = index <= 8 * GROUPS + 2 && exact(r, turn * GROUPS, 0);
    }
    taken++;
    if (!good || r->cause != (0x80000000u | IRQ_TIMER) || (r->pc & 3u)) {
        if (!wrong++) {
            first_wrong = r->pc - (uint32_t)(uintptr_t)kernel_loop;
        }
    }
}

static void precise(void)
{
    uint32_t vector = csr_swap(mtvec, (uint32_t)(uintptr_t)irq_vector), scratch = csr_swap(mscratch, (uint32_t)(uintptr_t)&context);
    static record_t end;
    for (uint32_t round = 0; round < ROUNDS; round++) {
        cells.stored = cells.added = 0;
        context.next = records;
        context.timer = (volatile void *)PRISM_TIMER;
        context.left = RECORDS;
        context.seed = 0x1234567u + 77u * round;
        deadline(200 + 13 * round);
        csr_set(mie, TIMER_BIT);
        kernel(&cells, TURNS, &end);
        csr_clear(mie, TIMER_BIT);
        bad_result += !exact(&end, TURNS * GROUPS, 0);
        for (uint32_t i = 0; i < RECORDS - context.left; i++) {
            judge(&records[i]);
        }
    }
    csr_write(mscratch, scratch);
    csr_write(mtvec, vector);
}

int main(void)
{
    text("BOARD CHECK\n");

    precise();
    check("precise: interrupts arrive", taken >= 100 * ROUNDS, taken);
    check("precise: state at mepc", taken && !wrong, wrong << 16 | (first_wrong & 0xffffu));
    check("precise: result of the interrupted code", !bad_result, bad_result);

    /* The program looks at a device all the time. */
    period = 5000;
    deadline(period);
    csr_set(mie, TIMER_BIT);
    csr_set(mstatus, MIE_BIT);
    uint32_t start = ticks();
    while (timer_count < 5 && ticks() - start < 1000000) {
    }
    csr_clear(mie, TIMER_BIT);
    check("timer interrupt while a device is polled", timer_count >= 5, timer_count);
    check("timer interrupt on time", timer_count && !timer_early && !timer_late, timer_early << 16 | (timer_late & 0xffffu));

    uint32_t quiet = busy(200000);
    timer_count = 0;
    deadline(period);
    csr_set(mie, TIMER_BIT);
    uint32_t noisy = busy(200000);
    csr_clear(mie, TIMER_BIT);
    check("compiled code under timer interrupts", quiet == noisy && timer_count >= 5, timer_count);

    PRISM_SPI->divider = 50;
    PRISM_SPI->irq_pending = PRISM_SPI_IRQ_PENDING_COMPLETE_MASK;
    PRISM_SPI->irq_enable = PRISM_SPI_IRQ_ENABLE_COMPLETE_MASK;
    PRISM_IRQ->enable_set = PRISM_IRQ_SPI_MASK;
    csr_set(mie, UINT32_C(1) << IRQ_EXTERNAL);
    for (uint32_t i = 1; i <= 3; i++) {
        PRISM_SPI->data = i;
        start = ticks();
        while (spi_count < i && ticks() - start < 100000) {
        }
    }
    csr_clear(mie, UINT32_C(1) << IRQ_EXTERNAL);
    check("external interrupt", spi_count == 3, spi_count);

    timer_count = 0;
    deadline(20000);
    csr_set(mie, TIMER_BIT);
    while (timer_count == 0) {
        wfi();
    }
    csr_clear(mie, TIMER_BIT);
    check("wait for interrupt", 1, 0);

    csr_set(mie, UINT32_C(1) << IRQ_SOFTWARE);
    for (uint32_t i = 1; i <= 3; i++) {
        PRISM_IRQ->msip_set = 1;
        start = ticks();
        while (software_count < i && ticks() - start < 100000) {
        }
    }
    csr_clear(mie, UINT32_C(1) << IRQ_SOFTWARE);
    check("software interrupt", software_count == 3, software_count);
    csr_clear(mstatus, MIE_BIT);

    text(failures ? "BOARD CHECK FAIL\n" : "BOARD CHECK PASS\n");
    csr_write(mie, 0);
    for (;;) {
        wfi();
    }
}
