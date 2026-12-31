/* Threads on bare harts, and a malloc for programs that use one. */
#include "threads.h"

#include <errno.h>
#include <stddef.h>
#include <string.h>

/* Outside .bss: harts wait here while the runner restores the program's data. */
#define RUNNER __attribute__((section(".runner"), aligned(THREAD_LINE)))
static struct {
    uint32_t generation;
    uint32_t count;
    void (*function)(void *);
    void *argument;
} work RUNNER = {0};
static struct { uint32_t count; } running RUNNER = {0};

#if HARTS > 1
/* Entered once by every hart except hart 0, on its own stack. */
void thread_worker(uint32_t hart)
{
    for (uint32_t seen = 0;; seen++) {
        while (thread_load(&work.generation) == seen) {
        }
        __asm__ volatile("fence r, rw" ::: "memory");
        if (hart < work.count) {
            work.function(work.argument);
        }
        thread_add(&running.count, -1u);
    }
}
#endif

/* Wake the other harts. They wait in Prism's boot service for a software interrupt. */
void thread_start(void)
{
#if HARTS > 1
    __asm__ volatile("fence" ::: "memory");
    *(volatile uint32_t *)(IRQ_BASE + 0x20u) = ((1ull << HARTS) - 1u) & ~1u; /* msip_set */
#endif
}

void thread_run(void (*function)(void *), void *argument, uint32_t count)
{
#if HARTS > 1
    work.function = function;
    work.argument = argument;
    work.count = count;
    running.count = HARTS - 1;
    thread_store_release(&work.generation, work.generation + 1);
#endif
    function(argument);
#if HARTS > 1
    while (thread_load(&running.count) != 0) {
    }
    __asm__ volatile("fence r, rw" ::: "memory");
#endif
}

void thread_barrier(thread_barrier_t *barrier, uint32_t count)
{
    uint32_t generation = thread_load(&barrier->generation);
    if (thread_add(&barrier->arrived, 1) == count - 1) {
        barrier->arrived = 0;
        thread_store_release(&barrier->generation, generation + 1);
        return;
    }
    while (thread_load(&barrier->generation) == generation) {
    }
    __asm__ volatile("" ::: "memory");
#if HARTS > 1
    __asm__ volatile("fence r, rw" ::: "memory");
#endif
}

/* malloc never reuses memory. The heap is not cleared between repeats, but
   heap_used is in .bss, so each repeat starts with an empty heap. */
static __attribute__((section(".noinit"), aligned(THREAD_LINE))) char heap[HEAP_BYTES];
static uint32_t heap_used;

void *malloc(size_t bytes)
{
    bytes = (bytes + 15u) & ~15u;
    uint32_t start = thread_add(&heap_used, bytes);
    if (start + bytes > HEAP_BYTES) {
        errno = ENOMEM;
        return NULL;
    }
    return heap + start;
}

void *calloc(size_t count, size_t bytes)
{
    void *memory = malloc(count * bytes);
    return memory ? memset(memory, 0, count * bytes) : NULL;
}

void free(void *memory)
{
    (void)memory;
}
