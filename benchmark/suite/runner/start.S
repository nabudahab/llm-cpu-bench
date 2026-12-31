// Entry point and application header for one benchmark program.
// The nine header words follow Prism's prism_ram_app_v4 layout (boot/image.h).
.section .header,"a"
    .word 0x344d5250            // "PRM4"
    .word __image_end
    .word __boot_bss_start      // empty: the runner clears BSS before every repeat
    .word __boot_bss_start
    .word __ram_limit
    .word _start
    .word ignore_interrupt      // timer callback
#if HARTS > 1
    .word thread_entry          // software callback: thread_start wakes the other harts
#else
    .word ignore_interrupt
#endif
    .word ignore_interrupt      // external callback

.macro enable_units
.option push
.option arch, +zicsr
#if defined(__riscv_flen) || defined(__riscv_vector)
    li t0, 0x6600               // mstatus.FS and mstatus.VS on
    csrs mstatus, t0
#endif
#ifdef __riscv_flen
    csrwi fcsr, 0
#endif
.option pop
.endm

.section .text.start,"ax"
.globl _start
_start:
#if HARTS > 1
.option push
.option arch, +zicsr
    csrr a0, mhartid            // Spike starts every hart here
    bnez a0, thread_entry
.option pop
#endif
    enable_units
    la sp, __ram_limit
    call runner_main
1:  wfi                         // interrupts are masked, so this is final
    j 1b

#if HARTS > 1
// Every hart except hart 0 comes here once, with interrupts masked, and stays.
// Hart n's stack starts n * __thread_stack below the end of RAM.
.balign 4
thread_entry:
.option push
.option arch, +zicsr, +zifencei
    fence.i
    csrr a0, mhartid
.option pop
    enable_units
    la sp, __ram_limit
    lui t1, %hi(__thread_stack)
    addi t1, t1, %lo(__thread_stack)
    mv t0, a0
1:  sub sp, sp, t1
    addi t0, t0, -1
    bnez t0, 1b
    tail thread_worker
#endif

.balign 4
ignore_interrupt:
    ret
