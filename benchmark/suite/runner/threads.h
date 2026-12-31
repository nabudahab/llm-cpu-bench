/* Threads for the multithreaded programs: one per hart, hart n runs thread n.

   All state starts as zero, so the runner's clearing of .bss before a repeat
   also resets every lock, barrier and semaphore. */
#ifndef THREADS_H
#define THREADS_H
#include <stdint.h>

#define THREADS HARTS            /* threads that thread_run can start */
#define THREAD_LINE 64           /* keeps separate threads' data in separate cache lines */
#define THREAD_ALIGNED __attribute__((aligned(THREAD_LINE)))

#if HARTS > 1 && !defined(__riscv_atomic) && !defined(__riscv_zalrsc)
#error "a system with several harts needs the A extension"
#endif

typedef struct { uint32_t held; } thread_lock_t;
typedef struct { uint32_t arrived, generation; } thread_barrier_t;
typedef struct { uint32_t count; } thread_semaphore_t;

static inline uint32_t thread_id(void)
{
#if HARTS > 1
    uint32_t id;
    __asm__ volatile(".option push\n.option arch, +zicsr\ncsrr %0, mhartid\n.option pop" : "=r"(id));
    return id;
#else
    return 0;
#endif
}

static inline uint32_t thread_load(const uint32_t *word)
{
    return *(const volatile uint32_t *)word;
}

static inline uint32_t thread_load_acquire(const uint32_t *word)
{
    uint32_t value = thread_load(word);
#if HARTS > 1
    __asm__ volatile("fence r, rw" ::: "memory");
#endif
    return value;
}

static inline void thread_store_release(uint32_t *word, uint32_t value)
{
#if HARTS > 1
    __asm__ volatile("fence rw, w" ::: "memory");
#endif
    *(volatile uint32_t *)word = value;
}

/* Returns the old value. Acquires and releases. */
static inline uint32_t thread_add(uint32_t *word, uint32_t value)
{
#if HARTS > 1
    return __atomic_fetch_add(word, value, __ATOMIC_ACQ_REL);
#else
    uint32_t old = *word;
    *word = old + value;
    return old;
#endif
}

static inline int thread_try_lock(thread_lock_t *lock)
{
#if HARTS > 1
    return thread_load(&lock->held) == 0 && __atomic_exchange_n(&lock->held, 1, __ATOMIC_ACQUIRE) == 0;
#else
    lock->held = 1;
    return 1;
#endif
}

static inline void thread_lock(thread_lock_t *lock)
{
    while (!thread_try_lock(lock)) {
    }
}

static inline void thread_unlock(thread_lock_t *lock)
{
    thread_store_release(&lock->held, 0);
}

/* Wait until count threads have arrived. */
void thread_barrier(thread_barrier_t *barrier, uint32_t count);

static inline void thread_post(thread_semaphore_t *semaphore)
{
    thread_add(&semaphore->count, 1);
}

static inline void thread_wait(thread_semaphore_t *semaphore)
{
    for (;;) {
        uint32_t count = thread_load(&semaphore->count);
        if (count == 0) {
            continue;
        }
#if HARTS > 1
        if (__atomic_compare_exchange_n(&semaphore->count, &count, count - 1, 0, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
            return;
        }
#else
        semaphore->count = count - 1;
        return;
#endif
    }
}

/* Call function(argument) on threads 0 to count - 1 and return when all are done. */
void thread_run(void (*function)(void *), void *argument, uint32_t count);

/* The runner checks the CRC of the program's output, which must not depend on
   the order in which threads ran. bench_output returns block 0, 1, ... and
   their sizes in bytes, then a null pointer. It runs after the measurement. */
const void *bench_output(int block, uint32_t *bytes);

/* Used by the runner. */
void thread_start(void);
#endif
