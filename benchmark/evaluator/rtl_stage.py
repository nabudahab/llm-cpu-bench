"""Run inside the container on a submission's tree: RTL checks 3 and 4.

rtl_stage.py SOC OUTPUT --target TARGET [--streams N] [--jobs J] [--streams-only]
  - random instruction streams in RTL simulation, compared with Spike
  - the hidden board program, built by the tree's own SDK and PlatformIO
"""
import argparse
import json
import queue
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path[:0] = ['/eval/suite', '/eval/evaluator']
import bench
import random_streams

# Runs a stream on one hart while the others wait. The CRC covers .data and .bss.
ON_ONE_HART = '''#undef bench_main
#include "threads.h"
int stream_main(void);
static int result;
static void run(void *unused)
{
    (void)unused;
    if (thread_id() == ONLY_HART) {
        result = stream_main();
    }
}
int bench_main(void)
{
    thread_run(run, 0, THREADS);
    return result;
}
const void *bench_output(int block, uint32_t *bytes)
{
    extern char __data_start[], __bss_end[];
    *bytes = (uint32_t)(__bss_end - __data_start);
    return block ? 0 : __data_start;
}
'''


def main():
    """Parse arguments, run random streams and board_check in parallel, and save rtl.json."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('soc')
    parser.add_argument('output', type=Path)
    parser.add_argument('--target', required=True)
    parser.add_argument('--streams', type=int, default=0, help='default: six for each hart, at least 12')
    parser.add_argument('--first-seed', type=int, default=1000)
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--streams-only', action='store_true', help='leave out the hidden board program')
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    target = bench.Target(args.target)
    args.streams = args.streams or max(12, 6 * target.harts)
    gcc = bench.tool('gcc')
    flags = f'-O2 -march={target.march} -mabi={target.abi}'
    results = {'march': target.march, 'uncovered': random_streams.uncovered(gcc, target.march, target.abi), 'streams': {}}

    slots = queue.SimpleQueue()
    for slot in range(args.jobs):
        slots.put(slot)

    def stream(seed):
        """Generate, simulate and compare one random instruction stream against Spike."""
        name = f'stream{seed}'
        # Every hart gets every character of stream in turn.
        characters, index = list(random_streams.CHARACTERS), seed - args.first_seed
        character = characters[index // target.harts % len(characters)]
        entry: dict = random_streams.generate(
            seed, gcc, target.march, target.abi, out / 'source' / name, character=character
        )
        if target.harts > 1:
            # Harts can differ, so the streams take turns on them.
            (entry['source'] / 'on_one_hart.c').write_text(ON_ONE_HART)
            entry = {
                **entry,
                'multithreaded': True,
                'stack': 4096,
                'defines': [*entry.get('defines', ()), 'bench_main=stream_main', f'ONLY_HART={index % target.harts}'],
            }
        known = {name: entry}
        elf = bench.set_repeats(bench.build([name], target, flags, out / 'streams', known)[name], 1)
        expected = bench.run_spike(elf, target, target.march)['measurements'][0]
        slot = slots.get()
        try:
            got = bench.run_rtl(
                elf, Path.cwd(), args.soc, output=out / f'rtl{slot}', timeout_ms=200, host_seconds=1800
            )['measurements'][0]
            return name, {
                'pass': got['crc'] == expected['crc'],
                'character': character,
                'spike': expected['crc'],
                'rtl': got['crc'],
            }
        except RuntimeError as error:
            return name, {
                'pass': False,
                'character': character,
                'spike': expected['crc'],
                'error': str(error)[-600:],
            }
        finally:
            slots.put(slot)

    def board_check():
        """Build and simulate the hidden peripheral, trap and coherence check program."""
        app = out / 'board_check'
        shutil.rmtree(app, ignore_errors=True)
        commands = (['make', 'sdk', args.soc, f'OUTPUT_DIR={app}'], ['make', '-C', str(app)])
        for index, command in enumerate(commands):
            if index:
                shutil.copy('/eval/evaluator/board_check/main.c', app / 'main.c')
            done = subprocess.run(command, capture_output=True, text=True, check=False)
            if done.returncode:
                return {'pass': False, 'error': (done.stdout + done.stderr)[-1500:]}
        elf = app / '.pio/build/prism/firmware.elf'
        shutil.copy(elf, out / 'board_check.elf')
        done = subprocess.run(
            [
                sys.executable, '-c', bench.SIMULATE, '1800', 'sim', args.soc, f'APP={elf}',
                'EXPECT=BOARD CHECK PASS', 'TIMEOUT_MS=200', f'OUTPUT={out}/check',
            ],
            capture_output=True,
            text=True,
            check=False,
            env={**bench.os.environ, 'PRISM_VERIFY_ROOT': f'{out}/check-store', 'OPT_FAST': '-O2'},
        )
        lines = [line for line in done.stdout.splitlines() if line.startswith(('ok ', 'FAIL ', 'BOARD CHECK'))]
        return {'pass': 'BOARD CHECK PASS' in lines, 'lines': lines, **({} if lines else {'error': done.stderr[-1500:]})}

    with ThreadPoolExecutor(args.jobs + 1) as pool:
        check = None if args.streams_only else pool.submit(board_check)
        for name, result in pool.map(stream, range(args.first_seed, args.first_seed + args.streams)):
            results['streams'][name] = result
            print(name, result, flush=True)
        if check:
            results['board_check'] = check.result()
            print('board check', results['board_check'], flush=True)
    (out / 'rtl.json').write_text(json.dumps(results, indent=1))


if __name__ == '__main__':
    main()
