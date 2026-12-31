#!/usr/bin/env python3
"""Work out the website's numbers from the records of each run, and compare them with what the website shows.

  tools/rebuild_page.py results/round-1                  compare with page.json
  tools/rebuild_page.py results/round-1 --write FILE     also write the numbers that it worked out

records/ has the tokens of every request, every cloud job, every wait and every saved design of a run. runs.json has the
speedups on the board. results/round-1/README.md explains the few numbers that were worked out by hand; the records mark them.
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

# How far a value may be off, because the website rounds. It rounded some hours before it added them up.
ROUNDING = {'cpu_mhz': 0.051, 'progress': 0.021, 'active_hours': 0.021, 'active_hours_without_fast_mode': 0.021}
KINDS = ('input', 'cached', 'write_short', 'write_long', 'output')


def inside(spans, moment=math.inf):
    """Hours of the spans before a moment, which is in seconds since the run began."""
    return sum(max(0, min(end, moment) - start) for start, end in spans) / 3600


def cost(count, price):
    """Dollars for one request at list price. A prompt longer than a tier's "above" pays that tier's prices."""
    prompt = sum(count.values()) - count['output']
    rates = ([price] + [tier for tier in price.get('tiers', []) if prompt > tier['above']])[-1]
    return sum(count[kind] * rates[kind] for kind in KINDS) / 1e6


def rebuild(record, board):
    """What the website shows for one run."""
    requests = [(row[0], dict(zip(KINDS, row[1:6], strict=True)), *row[6:]) for row in record['requests']]
    costs = [(at, cost(count, record['price']), fast) for at, count, fast, _ in requests]
    fast_hours = sum(seconds for *_, fast, seconds in requests if fast) / 3600
    left_out = sum(item['hours'] for item in record['time_left_out'])
    fails = ('completed', 'failed_design', 'failed_machine')
    vivado = {name: sum(job['vivado'][index] for job in record['jobs']) for index, name in enumerate(fails)}

    def active(moment=math.inf):
        return inside(record['segments'], moment) - inside(record['only_waiting'], moment)

    def spent(moment=math.inf):  # Fast mode costs twice as much
        return sum(dollars * (2 if fast else 1) for at, dollars, fast in costs if at <= moment)

    def built(moment):  # Vivado runs that completed or failed because of the design
        return sum(sum(job['vivado'][:2]) for job in record['jobs'] if (job['ended'] or 0) <= moment)

    steps, best = [], 0
    designs = [design for design in record['saved_designs'] if design['practice_speedup']]
    for design in sorted(designs, key=lambda design: design['saved']):
        if design['practice_speedup'] > best + 0.005:
            best, at = design['practice_speedup'], design['saved']
            steps.append([active(at), best, spent(at), built(at)])
    last = designs[-1] if record['finished'] else max(designs, key=lambda design: design['practice_speedup'])
    if record['finished'] and last['name'] != 'submission':
        raise ValueError('a finished run needs a speedup for its submission')
    found = {
        'practice_speedup': last['practice_speedup'], 'cpu_mhz': last['cpu_mhz'],
        'cost': spent(), 'active_hours': active() - left_out, 'only_waiting_hours': inside(record['only_waiting']),
        **{f'vivado_{name}': count for name, count in vivado.items()},
        'million_tokens_cached': sum(count['cached'] for _, count, *_ in requests) / 1e6,
        'million_tokens_new': sum(count['input'] + count['write_short'] + count['write_long'] for _, count, *_ in requests) / 1e6,
        'million_tokens_output': sum(count['output'] for _, count, *_ in requests) / 1e6,
        'progress': steps,
    }
    if fast_hours:
        found['cost_without_fast_mode'] = sum(dollars for _, dollars, _ in costs)
        found['active_hours_without_fast_mode'] = found['active_hours'] + 0.5 * fast_hours
    if board and board['valid']:
        found['board_score'] = math.exp(statistics.fmean(math.log(value) for value in board['speedups'].values()))
    return found


def same(shown, found, tolerance):
    if isinstance(shown, list):
        return isinstance(found, list) and len(shown) == len(found) and all(same(*pair, tolerance) for pair in zip(shown, found, strict=True))
    return found is not None and abs(shown - found) <= tolerance


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--write', type=Path)
    args = parser.parse_args()
    boards = {run['run']: run['board'] for run in json.loads((args.folder / 'runs.json').read_text())['runs']}
    page = json.loads((args.folder / 'page.json').read_text())
    built, wrong, count = {}, 0, 0
    for name, shown in page.items():
        record = json.loads((args.folder / 'records' / f'{name.replace("/", "-")}.json').read_text())
        built[name] = rebuild(record, boards[name])
        for key in sorted(shown.keys() | built[name].keys()):
            count += 1
            if key not in shown or not same(shown[key], built[name].get(key), ROUNDING.get(key, 0.0101)):
                wrong += 1
                print(f'{name} {key}: the page shows {shown.get(key)}, the records give {built[name].get(key)}')
    print(f'{count - wrong} of {count} values for {len(page)} runs match the website')
    if args.write:
        args.write.write_text(json.dumps(built, indent=1) + '\n')
    sys.exit(bool(wrong))


if __name__ == '__main__':
    main()
