/* A small OpenMP runtime: the functions that GCC calls for parallel, for,
   single, critical and task. Threads are harts, and a parallel region inside
   another one runs on one thread.

   Each thread keeps its new tasks in its own queue and runs the newest first.
   A thread with nothing to do takes the oldest task of another thread. While a
   task waits for its children, its thread runs only deeper tasks, which bounds
   the use of the stack by the depth of the task tree. */
#include "omp.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

enum { TASK_BYTES = 64, POOL = 24, QUEUE = 64 };

typedef struct task {
    void (*function)(void *);
    struct task *parent;
    uint32_t children;   /* unfinished child tasks */
    uint32_t references; /* children, and 1 until the task itself ends */
    uint32_t depth;
    bool pooled;
    char data[TASK_BYTES] __attribute__((aligned(8)));
} task_t;

typedef struct {
    thread_lock_t lock;
    uint32_t top, bottom; /* tasks top to bottom - 1; the newest is at the bottom */
    task_t *queue[QUEUE];
    uint32_t used;        /* tasks of pool that were handed out for the first time */
    task_t *free;
    uint32_t singles;
    task_t *current;
    task_t root;
    task_t pool[POOL];
} THREAD_ALIGNED thread_state_t;

static thread_state_t states[THREADS];
static struct {
    void (*function)(void *);
    void *data;
    uint32_t threads; /* 0 outside a parallel region */
} team THREAD_ALIGNED;
static struct { uint32_t count; } singles THREAD_ALIGNED;
/* A waiting thread reads only this one cache line while there are no tasks. */
static struct {
    uint32_t arrived, generation;
    uint32_t unfinished; /* tasks of the whole team */
} barrier THREAD_ALIGNED;
static thread_lock_t critical THREAD_ALIGNED;
static thread_lock_t atomic THREAD_ALIGNED;

int omp_get_thread_num(void) { return team.threads ? (int)thread_id() : 0; }
int omp_get_num_threads(void) { return team.threads ? (int)team.threads : 1; }

/* ---- tasks ---- */

static task_t *task_allocate(thread_state_t *self)
{
    task_t *task = self->free;
    if (task) {
        self->free = task->parent;
        return task;
    }
    return self->used < POOL ? &self->pool[self->used++] : NULL;
}

static void task_release(thread_state_t *self, task_t *task)
{
    while (task && thread_add(&task->references, -1u) == 1 && task->pooled) {
        task_t *parent = task->parent;
        task->parent = self->free;
        self->free = task;
        task = parent;
    }
}

static void task_run(thread_state_t *self, task_t *task, void (*function)(void *), void *data)
{
    task_t *before = self->current, *parent = task->parent;
    self->current = task;
    function(data);
    self->current = before;
    thread_add(&parent->children, -1u);
}

/* Run one queued task that is deeper than depth, if there is one. */
static bool task_try(thread_state_t *self, uint32_t depth)
{
    uint32_t mine = (uint32_t)(self - states);
    if (thread_load(&barrier.unfinished) == 0) {
        return false;
    }
    for (uint32_t i = 0; i < team.threads; i++) {
        thread_state_t *from = &states[(mine + i) % team.threads];
        if (thread_load(&from->top) == thread_load(&from->bottom) || !thread_try_lock(&from->lock)) {
            continue;
        }
        task_t *task = NULL;
        if (from->top != from->bottom) {
            uint32_t slot = i ? from->top : from->bottom - 1;
            if (from->queue[slot % QUEUE]->depth > depth) {
                task = from->queue[slot % QUEUE];
                if (i) {
                    from->top++;
                }
                else {
                    from->bottom--;
                }
            }
        }
        thread_unlock(&from->lock);
        if (task) {
            task_run(self, task, task->function, task->data);
            task_release(self, task);
            thread_add(&barrier.unfinished, -1u);
            return true;
        }
    }
    return false;
}

/* The same, but without a task wait about 100 cycles in a loop that fits in any
   instruction cache, so that waiting harts leave the memory to the others. */
static void task_step(thread_state_t *self, uint32_t depth)
{
    if (!task_try(self, depth)) {
        for (int i = 0; i < 32; i++) {
            __asm__ volatile(".word 0x0100000f"); /* pause: a hint, no effect without Zihintpause */
        }
    }
}

void GOMP_taskwait(void)
{
    thread_state_t *self = &states[omp_get_thread_num()];
    task_t *task = self->current;
    if (!team.threads) {
        return;
    }
    while (thread_load_acquire(&task->children) != 0) {
        task_step(self, task->depth);
    }
}

void GOMP_task(void (*function)(void *), void *data, void (*copy)(void *, void *), long bytes, long align,
               bool deferred, unsigned flags, void **depend, int priority, void *detach)
{
    thread_state_t *self = &states[omp_get_thread_num()];
    task_t *task = NULL, local;
    (void)depend, (void)priority, (void)detach;
    if (!team.threads) {
        char buffer[bytes + align];
        char *aligned = (char *)(((uintptr_t)buffer + align - 1) & -(uintptr_t)align);
        copy ? copy(aligned, data) : (void)memcpy(aligned, data, bytes);
        function(aligned);
        return;
    }
    if (deferred && !(flags & 2u) && bytes <= TASK_BYTES && align <= 8 && self->bottom - thread_load(&self->top) < QUEUE) {
        task = task_allocate(self);
    }
    bool queued = task != NULL;
    if (!queued) {
        task = &local;
    }
    task->parent = self->current;
    task->children = 0;
    task->references = 1;
    task->depth = self->current->depth + 1;
    task->pooled = queued;
    thread_add(&self->current->children, 1);
    if (queued) {
        copy ? copy(task->data, data) : (void)memcpy(task->data, data, bytes);
        task->function = function;
        thread_add(&self->current->references, 1);
        thread_add(&barrier.unfinished, 1);
        thread_lock(&self->lock);
        self->queue[self->bottom % QUEUE] = task;
        self->bottom++;
        thread_unlock(&self->lock);
        return;
    }
    char buffer[bytes + align];
    char *aligned = (char *)(((uintptr_t)buffer + align - 1) & -(uintptr_t)align);
    copy ? copy(aligned, data) : (void)memcpy(aligned, data, bytes);
    task_run(self, task, function, aligned);
    /* Its children refer to this stack frame. */
    while (thread_load_acquire(&task->references) != 1) {
        task_step(self, task->depth);
    }
}

/* ---- parallel regions, barriers and single ---- */

void GOMP_barrier(void)
{
    thread_state_t *self = &states[omp_get_thread_num()];
    uint32_t generation = thread_load(&barrier.generation);
    if (!team.threads) {
        return;
    }
    if (thread_add(&barrier.arrived, 1) == team.threads - 1) {
        /* A task counts its children before it ends, so 0 means that all are done. */
        while (thread_load_acquire(&barrier.unfinished) != 0) {
            task_step(self, 0);
        }
        barrier.arrived = 0;
        thread_store_release(&barrier.generation, generation + 1);
        return;
    }
    while (thread_load_acquire(&barrier.generation) == generation) {
        task_step(self, 0);
    }
}

static void member(void *unused)
{
    (void)unused;
    thread_state_t *self = &states[thread_id()];
    self->current = &self->root;
    self->singles = 0;
    team.function(team.data);
    GOMP_barrier();
}

void GOMP_parallel(void (*function)(void *), void *data, unsigned threads, unsigned flags)
{
    (void)flags;
    if (team.threads) { /* nested: this thread is the whole team */
        function(data);
        return;
    }
    team.function = function;
    team.data = data;
    singles.count = 0;
    team.threads = threads && threads < THREADS ? threads : THREADS;
    thread_run(member, NULL, team.threads);
    team.threads = 0;
}

bool GOMP_single_start(void)
{
    thread_state_t *self = &states[omp_get_thread_num()];
    uint32_t mine = self->singles++;
    if (!team.threads) {
        return true;
    }
#if HARTS > 1
    return thread_load(&singles.count) == mine &&
        __atomic_compare_exchange_n(&singles.count, &mine, mine + 1, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
#else
    (void)mine;
    return true;
#endif
}

/* ---- critical and atomic ---- */

void GOMP_critical_start(void) { thread_lock(&critical); }
void GOMP_critical_end(void) { thread_unlock(&critical); }
void GOMP_critical_name_start(void **lock) { thread_lock((thread_lock_t *)lock); }
void GOMP_critical_name_end(void **lock) { thread_unlock((thread_lock_t *)lock); }
void GOMP_atomic_start(void) { thread_lock(&atomic); }
void GOMP_atomic_end(void) { thread_unlock(&atomic); }
