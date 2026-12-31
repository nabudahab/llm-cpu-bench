/* One repeat of an Embench program. The program's result goes into .bss, so the
   runner's CRC covers it as well as the program's own check. */
#include "support.h"

volatile int embench_result;

int bench_main(void)
{
    initialise_benchmark();
    embench_result = benchmark();
    return !verify_benchmark(embench_result);
}
