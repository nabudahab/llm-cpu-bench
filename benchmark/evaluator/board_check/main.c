/* Hidden check of the peripherals, interrupts and traps that Prism's software
   contract promises, and of the memory that several harts share. It builds as an ordinary Prism PlatformIO application and
   prints one line per check, then BOARD CHECK PASS or BOARD CHECK FAIL. */
#include <stdint.h>
#include "prism_irq_handlers.h"
#include "prism_memory_map.h"
#include "riscv.h"
#include "trap.h"

#define MIE_BIT 8u /* mstatus.MIE */
#define UNMAPPED ((volatile uint32_t *)(PRISM_RAM_BASE - 0x1000u))
#define ARRAY 16384u /* words: 64 KiB, half of the smallest RAM allowed */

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

static void hex(uint32_t value)
{
    for (int shift = 28; shift >= 0; shift -= 4) {
        put("0123456789abcdef"[(value >> shift) & 15u]);
    }
}

static void check(const char *name, int good, uint32_t detail)
{
    text(good ? "ok   " : "FAIL ");
    text(name);
    if (!good) {
        put(' ');
        hex(detail);
        failures++;
    }
    put('\n');
}

static uint32_t ticks(void)
{
    return PRISM_TIMER->mtime_low;
}

/* ---- GPIO ---- */

static uint32_t gpio_errors(prism_gpio_regs_t *gpio, prism_gpio_regs_t *other)
{
    uint32_t errors = 0;
    other->output = 0x5a;
    other->output_enable = 0x0f;
    for (uint32_t value = 0; value < 256; value++) {
        gpio->output = value;
        errors += gpio->output != value;
        gpio->set = 0x81;
        errors += gpio->output != (value | 0x81u);
        gpio->clear = 0x18;
        errors += gpio->output != ((value | 0x81u) & ~0x18u);
        gpio->toggle = 0xff;
        errors += gpio->output != (~((value | 0x81u) & ~0x18u) & 0xffu);
        gpio->output_enable = value;
        errors += gpio->output_enable != value;
    }
    errors += other->output != 0x5a;
    errors += other->output_enable != 0x0f;
    gpio->output_enable = 0;
    other->output_enable = 0;
    return errors;
}

/* ---- interrupts ---- */

static volatile uint32_t timer_count, timer_early, timer_late, software_count, spi_count;

static void deadline(uint32_t delay)
{
    uint64_t when = (((uint64_t)PRISM_TIMER->mtime_high << 32) | PRISM_TIMER->mtime_low) + delay;
    PRISM_TIMER->mtimecmp_low = UINT32_MAX;
    PRISM_TIMER->mtimecmp_high = (uint32_t)(when >> 32);
    PRISM_TIMER->mtimecmp_low = (uint32_t)when;
}

void timer_irq_handler(void)
{
    int32_t late = (int32_t)(ticks() - PRISM_TIMER->mtimecmp_low);
    timer_early += late < 0;
    timer_late += late > 2000;
    timer_count++;
    deadline(5000);
}

#if PRISM_HART_COUNT > 1
static void shared_memory(uint32_t hart);
#endif

void software_irq_handler(void)
{
#if PRISM_HART_COUNT > 1
    if (csr_read(mhartid) != 0) {
        shared_memory(csr_read(mhartid));
        return;
    }
#endif
    software_count++;
}

void spi_irq_handler(void)
{
    PRISM_SPI->irq_pending = PRISM_SPI_IRQ_PENDING_COMPLETE_MASK;
    spi_count++;
}

/* Interrupts land in the middle of this sum, which must come out unchanged. noipa: the compiler would otherwise
   run it once and compare the result with itself. */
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

/* ---- faults, taken on this program's own vector ---- */

static volatile uint32_t trap_count, trap_cause, trap_pc, trap_value;

/* Records a synchronous trap and skips the 32-bit instruction that raised it. */
__attribute__((interrupt("machine"), aligned(4))) static void skip_fault(void)
{
    trap_count++;
    trap_cause = csr_read(mcause);
    trap_pc = csr_read(mepc);
    trap_value = csr_read(mtval);
    csr_write(mepc, trap_pc + 4);
}

/* Runs one 32-bit instruction and reports the trap it takes. */
#define TRAP_OF(instruction, ...)                                              \
    __extension__({                                                            \
        uint32_t _pc;                                                          \
        trap_count = 0;                                                        \
        trap_cause = 0xffffffffu;                                              \
        __asm__ volatile(".option push\n.option norvc\n la %0, 1f\n"           \
                         "1: " instruction "\n .option pop"                    \
                         : "=&r"(_pc) : __VA_ARGS__ : "t0", "memory");         \
        trap_count == 1 && trap_pc == _pc;                                     \
    })

static void check_faults(void)
{
    uint32_t vector = csr_swap(mtvec, (uint32_t)skip_fault);
    int exact;
    uint32_t misaligned = PRISM_RAM_BASE + 0x1001u;

    exact = TRAP_OF(".word 0x00000000", "r"(0));
    check("illegal instruction", exact && trap_cause == 2, trap_cause);
    exact = TRAP_OF("lw t0, 0(%1)", "r"(UNMAPPED));
    check("load access fault", exact && trap_cause == 5, trap_cause);
    exact = TRAP_OF("sw x0, 0(%1)", "r"(UNMAPPED));
    check("store access fault", exact && trap_cause == 7, trap_cause);
    exact = TRAP_OF("ecall", "r"(0));
    check("environment call", exact && trap_cause == 11, trap_cause);
    exact = TRAP_OF("ebreak", "r"(0));
    check("breakpoint", exact && trap_cause == 3, trap_cause);
    /* A core may complete a misaligned access or raise its exception. The
     * privileged specification lets mtval hold the address or zero. */
    exact = TRAP_OF("lw t0, 0(%1)", "r"(misaligned));
    check("misaligned load", trap_count == 0 || (exact && trap_cause == 4 && (trap_value == misaligned || trap_value == 0)),
          trap_cause);

    /* Hazard3's external interrupt needs its own enable; other cores trap here. */
    (void)TRAP_OF("csrw 0xbe0, %1", "r"(1u << 16));
    csr_write(mtvec, vector);
}

/* ---- memory ---- */

static uint32_t array[ARRAY];

static uint32_t memory_errors(void)
{
    uint32_t errors = 0, value = 0x12345678;
    for (uint32_t i = 0; i < ARRAY; i++) {
        value = value * 1664525u + 1013904223u;
        array[i] = value;
    }
    volatile uint8_t *bytes = (volatile uint8_t *)array;
    for (uint32_t i = 0; i < 4 * ARRAY; i += 257) {
        bytes[i] ^= 0xffu;
    }
    for (uint32_t i = 0; i < 4 * ARRAY; i += 257) {
        bytes[i] ^= 0xffu;
    }
    fence();
    value = 0x12345678;
    for (uint32_t i = 0; i < ARRAY; i++) {
        value = value * 1664525u + 1013904223u;
        errors += array[i] != value;
    }
    return errors;
}

static uint32_t rewritten_code_errors(void)
{
    static uint32_t code[2] __attribute__((aligned(64)));
    uint32_t errors = 0;
    for (uint32_t value = 0; value < 64; value++) {
        code[0] = (value << 20) | 0x513u; /* addi a0, x0, value */
        code[1] = 0x00008067u;            /* ret */
        fence();
        fence_i();
        errors += ((uint32_t(*)(void))code)() != value;
    }
    return errors;
}

/* ---- several harts ---- */

#if PRISM_HART_COUNT > 1
#define HARTS PRISM_HART_COUNT
#define ROUNDS 400u
#define APART __attribute__((aligned(64)))

static uint32_t arrived APART, generation APART;
static uint32_t added APART, reserved APART, lock APART, guarded APART;
static volatile uint32_t neighbours[HARTS] APART;     /* every hart writes its own word of a line */
static volatile uint8_t bytes[HARTS] APART;           /* and its own byte of a word */
static volatile uint32_t payload[8] APART, flag APART; /* message from hart 0 to all others */
static volatile uint32_t acknowledged[HARTS] APART;
static volatile uint32_t left APART, right APART;     /* store buffering between harts 0 and 1 */
static volatile uint32_t seen[2] APART;
static volatile uint32_t stale[HARTS] APART, reordered APART;
static volatile uint32_t old_copies[HARTS] APART;

static void meet(void)
{
    uint32_t now = __atomic_load_n(&generation, __ATOMIC_ACQUIRE);
    if (__atomic_add_fetch(&arrived, 1, __ATOMIC_ACQ_REL) == HARTS) {
        arrived = 0;
        __atomic_store_n(&generation, now + 1, __ATOMIC_RELEASE);
        return;
    }
    while (__atomic_load_n(&generation, __ATOMIC_ACQUIRE) == now) {
    }
}

/* Every hart runs this at the same time. */
static void shared_memory(uint32_t hart)
{
    meet();
    for (uint32_t i = 0; i < ROUNDS; i++) {
        uint32_t old, failed;
        __atomic_fetch_add(&added, hart + 1, __ATOMIC_RELAXED);
        do {
            __asm__ volatile("lr.w %0, %2\n addi %0, %0, 1\n sc.w %1, %0, %2"
                             : "=&r"(old), "=&r"(failed), "+A"(reserved) : : "memory");
        } while (failed);
        while (__atomic_exchange_n(&lock, 1, __ATOMIC_ACQUIRE)) {
        }
        guarded = guarded * 5 + 1; /* the same value in any order */
        __atomic_store_n(&lock, 0, __ATOMIC_RELEASE);
        neighbours[hart] = neighbours[hart] + i;
        bytes[hart] = (uint8_t)(bytes[hart] + 1);
    }

    meet();
    for (uint32_t round = 1; round <= ROUNDS; round++) {
        if (hart == 0) {
            for (uint32_t i = 0; i < 8; i++) {
                payload[i] = round * 8 + i;
            }
            __asm__ volatile("fence w, w" ::: "memory");
            flag = round;
            for (uint32_t other = 1; other < HARTS; other++) {
                while (acknowledged[other] != round) {
                }
            }
            __asm__ volatile("fence r, w" ::: "memory");
        }
        else {
            while (flag != round) {
            }
            __asm__ volatile("fence r, r" ::: "memory");
            for (uint32_t i = 0; i < 8; i++) {
                stale[hart] += payload[i] != round * 8 + i;
            }
            __asm__ volatile("fence rw, w" ::: "memory");
            acknowledged[hart] = round;
        }
    }

    for (uint32_t round = 0; round < ROUNDS; round++) {
        meet();
        if (hart < 2) {
            *(hart ? &right : &left) = 1;
            __asm__ volatile("fence rw, rw" ::: "memory");
            seen[hart] = *(hart ? &left : &right);
        }
        meet();
        if (hart == 0) {
            reordered += seen[0] == 0 && seen[1] == 0;
            left = right = 0;
        }
    }
    meet();

    /* Harts take turns writing one word in every 16 bytes of a region that all
       of them have just read. The regions grow from 256 bytes to 64 KiB, so in
       a cache of any such size old copies of every set are waiting to be found. */
    for (uint32_t words = 64; words <= ARRAY; words *= 4) {
        for (uint32_t round = 0; round < 2 * HARTS; round++) {
            uint32_t offset = round % 4;
            if (round % HARTS == hart) {
                for (uint32_t i = offset; i < words; i += 4) {
                    array[i] = i * 2654435761u + round;
                }
            }
            meet();
            for (uint32_t i = offset; i < words; i += 4) {
                old_copies[hart] += *(volatile uint32_t *)&array[i] != i * 2654435761u + round;
            }
            meet();
        }
    }
}

static void check_harts(void)
{
    uint32_t expected = 0, sum = 0, wrong = 0, late = 0, old = 0;
    for (uint32_t hart = 1; hart < HARTS; hart++) {
        prism_wake_hart(hart);
    }
    shared_memory(0);
    for (uint32_t i = 0; i < ROUNDS * HARTS; i++) {
        expected = expected * 5 + 1;
    }
    for (uint32_t hart = 0; hart < HARTS; hart++) {
        sum += (hart + 1) * ROUNDS;
        wrong += neighbours[hart] != ROUNDS * (ROUNDS - 1) / 2 || bytes[hart] != (uint8_t)ROUNDS;
        late += stale[hart];
        old += old_copies[hart];
    }
    check("atomic add", added == sum, added);
    check("load reserved, store conditional", reserved == ROUNDS * HARTS, reserved);
    check("lock", guarded == expected, guarded);
    check("neighbouring stores", wrong == 0, wrong);
    check("message passing", late == 0, late);
    check("store then load", reordered == 0, reordered);
    check("no old copies", old == 0, old);
}
#endif

int main(void)
{
    text("BOARD CHECK\n");
    check("memory", memory_errors() == 0, 0);
    check("rewritten code", rewritten_code_errors() == 0, 0);
    check("gpio_a", gpio_errors(PRISM_GPIO_A, PRISM_GPIO_B) == 0, 0);
    check("gpio_b", gpio_errors(PRISM_GPIO_B, PRISM_GPIO_A) == 0, 0);

    volatile uint32_t sum;
    uint32_t cycle = cycles(), retired = instret(), time = ticks();
    sum = busy(100);
    (void)sum;
    check("counters", cycles() != cycle && instret() - retired > 300 && ticks() != time, instret() - retired);

    /* An 8-bit frame takes 16 half-periods of DIVIDER peripheral clocks. */
    PRISM_SPI->divider = 50;
    uint32_t start = ticks();
    PRISM_SPI->data = 0xa5;
    while (!(PRISM_SPI->status & PRISM_SPI_STATUS_RX_VALID_MASK) && ticks() - start < 100000) {
    }
    uint32_t taken = ticks() - start;
    check("spi frame", taken >= 700 && taken < 1500, taken);
    (void)PRISM_SPI->data;
    check("spi read clears", !(PRISM_SPI->status & PRISM_SPI_STATUS_RX_VALID_MASK), PRISM_SPI->status);

    __asm__ volatile("ecall");
    __asm__ volatile("ebreak");
    check("boot service resumes", 1, 0);
    check_faults();

    uint32_t quiet = busy(20000);
    deadline(5000);
    csr_set(mie, UINT32_C(1) << IRQ_TIMER);
    csr_set(mstatus, MIE_BIT);
    uint32_t noisy = busy(20000);
    start = ticks();
    while (timer_count < 5 && ticks() - start < 1000000) {
    }
    csr_clear(mie, UINT32_C(1) << IRQ_TIMER);
    check("timer interrupt", timer_count >= 5 && !timer_early && !timer_late, timer_count);
    check("interrupted code", quiet == noisy, noisy);

    timer_count = 0;
    deadline(20000);
    csr_set(mie, UINT32_C(1) << IRQ_TIMER);
    while (timer_count == 0) {
        wfi();
    }
    csr_clear(mie, UINT32_C(1) << IRQ_TIMER);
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
    csr_clear(mstatus, MIE_BIT);

#if PRISM_HART_COUNT > 1
    check_harts();
#endif

    text(failures ? "BOARD CHECK FAIL\n" : "BOARD CHECK PASS\n");
    csr_write(mie, 0);
    for (;;) {
        wfi();
    }
}
