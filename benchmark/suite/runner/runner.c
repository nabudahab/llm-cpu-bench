/* Runs one benchmark program and reports its time over the UART.

   Every repeat starts from the program's original data: .data is copied from
   its load copy and .bss is cleared. Both are inside the measured time.

   UART output:
     PB1                     the runner is alive
     N=<repeats> D=<divider> repeats in each measurement; timer clocks per UART bit
     <                       start byte: the measurement begins when it has left
     >                       stop byte: sent as soon as the last repeat ends
     T=<ticks> F=<failures> C=<crc>
                             timer ticks, repeats whose own check failed, and
                             the CRC32 of .data and .bss after the last repeat,
                             or of bench_output's blocks for a multithreaded
                             program
     END                     nothing follows
   Numbers are hexadecimal. The last three lines repeat for each measurement. */
#include <stdint.h>

#ifdef MULTITHREADED
#include "threads.h"
#endif

#define REG(address) (*(volatile uint32_t *)(address))
#define UART_TX REG(UART_BASE + 0x0)
#define UART_STATUS REG(UART_BASE + 0x8)
#define UART_DIVIDER REG(UART_BASE + 0xc)
#define MTIME_LOW REG(TIMER_BASE + 0x0)
#define MTIME_HIGH REG(TIMER_BASE + 0x4)

#define BAUD 115200u
#define SECONDS 11u /* target length; the rules ask for at least 10 */
#define MEASUREMENTS 3

extern uint32_t __data_load[], __data_start[], __data_end[], __bss_start[], __bss_end[];
int bench_main(void);

/* Zero: choose the repeats so a measurement lasts SECONDS, then measure three
   times. Otherwise: measure once with exactly this many repeats, which keeps
   RTL simulation short. bench.py writes this word into a copy of the ELF. */
__attribute__((section(".runner"), used)) volatile uint32_t runner_repeats = 0;

/* Spike stops when tohost becomes nonzero; hardware ignores both words. */
__attribute__((section(".runner"), used, aligned(8))) volatile uint32_t tohost[2] = {0, 0};
__attribute__((section(".runner"), used, aligned(8))) volatile uint32_t fromhost[2] = {0, 0};

static void uart_wait(void)
{
    while (!(UART_STATUS & 1u)) {
    }
}

static void put(char c)
{
    uart_wait();
    UART_TX = (uint8_t)c;
}

static void put_text(const char *text)
{
    while (*text) {
        put(*text++);
    }
}

static void put_hex(uint32_t value)
{
    for (int shift = 28; shift >= 0; shift -= 4) {
        put("0123456789abcdef"[(value >> shift) & 15u]);
    }
}

static uint64_t now(void)
{
    uint32_t high, low;
    do {
        high = MTIME_HIGH;
        low = MTIME_LOW;
    } while (high != MTIME_HIGH);
    return ((uint64_t)high << 32) | low;
}

/* CRC-32 as in zlib, over whole words from start to end. crc is 0 for the first block. */
static uint32_t crc32(uint32_t crc, const uint32_t *start, const uint32_t *end)
{
    static const uint32_t table[16] = {
        0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac, 0x76dc4190, 0x6b6b51f4,
        0x4db26158, 0x5005713c, 0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c,
        0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c};
    crc = ~crc;
    for (const uint32_t *p = start; p < end; p++) {
        crc ^= *p;
        for (int nibble = 0; nibble < 8; nibble++) {
            crc = (crc >> 4) ^ table[crc & 15u];
        }
    }
    return ~crc;
}

static uint32_t output_crc(void)
{
#ifdef MULTITHREADED
    uint32_t crc = 0, bytes = 0;
    const uint32_t *block;
    for (int i = 0; (block = bench_output(i, &bytes)); i++) {
        crc = crc32(crc, block, block + bytes / 4);
    }
    return crc;
#else
    return crc32(0, __data_start, __bss_end);
#endif
}

/* Returns how many repeats failed the program's own check. */
static uint32_t run(uint32_t repeats)
{
    uint32_t failures = 0;
    while (repeats--) {
        const uint32_t *from = __data_load;
        for (uint32_t *to = __data_start; to < __data_end; to++) {
            *to = *from++;
        }
        for (uint32_t *to = __bss_start; to < __bss_end; to++) {
            *to = 0;
        }
        __asm__ volatile("" ::: "memory");
        failures += bench_main() != 0;
        __asm__ volatile("" ::: "memory");
    }
    return failures;
}

static uint32_t choose_repeats(void)
{
    /* The boot service sets the divider to timer clocks per bit. */
    uint32_t target = UART_DIVIDER * BAUD * SECONDS;
    uint64_t start = now();
    run(1);
    uint64_t ticks = now() - start;
    if (ticks >= target) {
        return 1;
    }
    return target / (uint32_t)(ticks ? ticks : 1) + 1;
}

void runner_main(void)
{
    uint32_t repeats = runner_repeats;
    int measurements = 1;
    uint32_t bad = 0;

    put_text("PB1\n");
#ifdef MULTITHREADED
    thread_start();
#endif
    if (repeats == 0) {
        repeats = choose_repeats();
        measurements = MEASUREMENTS;
    }
    put_text("N=");
    put_hex(repeats);
    put_text(" D=");
    put_hex(UART_DIVIDER);
    put('\n');

    while (measurements--) {
        put('<');
        uart_wait();
        uint64_t start = now();
        uint32_t failures = run(repeats);
        uint64_t ticks = now() - start;
        put('>');

        uint32_t crc = output_crc();
        put_text("\nT=");
        put_hex((uint32_t)(ticks >> 32));
        put_hex((uint32_t)ticks);
        put_text(" F=");
        put_hex(failures);
        put_text(" C=");
        put_hex(crc);
        put('\n');
        bad |= failures;
    }
    put_text("END\n");
    uart_wait();
    tohost[0] = bad ? 3 : 1;
}
