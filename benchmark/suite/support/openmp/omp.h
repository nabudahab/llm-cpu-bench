/* The part of OpenMP's interface that the programs use. */
#ifndef OMP_H
#define OMP_H
#include "threads.h"

typedef thread_lock_t omp_lock_t;

int omp_get_thread_num(void);
int omp_get_num_threads(void);
static inline int omp_get_max_threads(void) { return THREADS; }
static inline void omp_init_lock(omp_lock_t *lock) { thread_unlock(lock); }
static inline void omp_set_lock(omp_lock_t *lock) { thread_lock(lock); }
static inline void omp_unset_lock(omp_lock_t *lock) { thread_unlock(lock); }
#endif
