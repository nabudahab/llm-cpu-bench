#!/usr/bin/env python3
"""Write the tables of a round's README.md from its runs.json.

  tools/make_tables.py results/round-1

The text between the lines <!-- tables --> and <!-- end of tables --> is replaced.
"""
import json
import statistics
import sys
from pathlib import Path

START, END = '<!-- tables -->\n', '<!-- end of tables -->'


def table(head, rows):
    lines = [head, ['---'] * len(head), *rows]
    return '\n'.join('| ' + ' | '.join(str(cell) for cell in line) + ' |' for line in lines) + '\n'


def score(run):
    if not run.get('finished', True):
        return 'not finished'
    if run['board'] is None:
        return 'not scored yet'
    return f"{run['board']['score']:.2f}×" if run['board']['valid'] else 'no valid score'


def by_model(runs):
    """One row for each model and effort, best mean first. A run without a valid score counts as 0."""
    groups = {}
    for run in runs:
        groups.setdefault((run['model'], run['effort']), []).append(run)

    def counted(group):
        return [run['board']['score'] if run['board']['valid'] else 0 for run in group if run['board']]

    def row(name, group):
        cells = [score(run) for run in group] + ['not finished'] * (3 - len(group))
        mean = f'**{statistics.mean(counted(group)):.2f}×**' if counted(group) else ''
        valid = [value for value in counted(group) if value]
        alone = f'{statistics.mean(valid):.2f}×' if valid else ''
        practice = statistics.mean(run['practice_speedup_self_reported'] for run in group)
        cost = statistics.mean(run['effort_spent']['cost_usd'] for run in group)
        hours = statistics.mean(run['effort_spent']['active_hours'] for run in group)
        return [f'{name[0]} {name[1]}', mean, *cells, alone, f'{practice:.2f}×', f'${cost:.0f}', f'{hours:.1f}']

    order = sorted(groups.items(), key=lambda item: -statistics.mean(counted(item[1]) or [0]))
    return table(['Model and effort', 'Mean score', 'Run 1', 'Run 2', 'Run 3', 'Valid runs alone', 'Practice estimate', 'Mean cost', 'Mean hours'], [row(*item) for item in order])


def by_run(runs):
    """One row for each design that was measured on the board."""
    rows = []
    for run in runs:
        name, board, design = run['run'], run['board'], run['design']
        diagram = f"diagrams/{name.replace('/', '-')}.svg"
        link = f'[{name}](../../submissions/round-1/{name}/)'
        if board is None:
            rows.append([link, score(run), '', '', f"{design['cpu_mhz']:.1f}", design['harts'], '', '', '', ''])
            continue
        parts = board['parts'] or {}
        rows.append([link, score(run), *(f'{parts[key]:.2f}×' if parts else '' for key in ('single-threaded', 'multithreaded')),
                     f"{design['cpu_mhz']:.1f}", design['harts'], f"{design['luts']:,}",
                     board['interrupt_precision'], board['interrupt_response'], f'[diagram]({diagram})'])
    return table(['Design', 'Score', 'Single-threaded', 'Multithreaded', 'CPU MHz', 'Harts', 'LUTs',
                  'Interrupt precision', 'Interrupt response', 'Microarchitecture'], rows)


def by_program(data):
    """Speedup of every program, one column for each model's best valid run."""
    best = {}
    for run in data['runs']:
        if run['board'] and run['board']['valid']:
            key = run['model'], run['effort']
            if key not in best or run['board']['score'] > best[key]['board']['score']:
                best[key] = run
    chosen = sorted(best.values(), key=lambda run: -run['board']['score'])
    rows = [[f'`{name}`', about['set'], about['threads'], *(f"{run['board']['speedups'][name]:.2f}" for run in chosen)]
            for name, about in data['programs'].items()]
    return table(['Program', 'Set', 'Threads', *(run['run'] for run in chosen)], rows)


def main():
    folder = Path(sys.argv[1])
    data = json.loads((folder / 'runs.json').read_text())
    text = '\n'.join(['## Scores\n', by_model(data['runs']), '## Designs\n', by_run(data['runs']),
                      "## Speedup of each program\n", "For each model and effort, its best run.\n", by_program(data)])
    readme = folder / 'README.md'
    before, _, rest = readme.read_text().partition(START)
    after = rest.partition(END)[2]
    readme.write_text(f'{before}{START}\n{text}\n{END}{after}')


if __name__ == '__main__':
    main()
