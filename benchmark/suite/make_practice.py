#!/usr/bin/env python3
"""Write the practice package: the practice programs and what they need.

Run: make_practice.py [OUTPUT]   (default: ../practice)

Copies only the files listed here, then fails if any file names a program that
contestants must not know about.
"""
import json
import shutil
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
FILES = (
    'bench.py', 'random_test.py', 'check.py', 'timing.tcl', 'spike_devices.cc', 'fmax.tcl', 'build_example.sh',
    'runner', 'support/coremark', 'support/embench', 'support/openmp', 'programs/practice.toml', 'programs/practice',
)


def main():
    output = Path(sys.argv[1] if len(sys.argv) > 1 else HERE.parent / 'practice').resolve()
    if output.exists():
        if not (output / 'bench.py').exists():
            sys.exit(f'{output} exists and is not a practice package')
        shutil.rmtree(output)
    for name in FILES:
        source, target = HERE / name, output / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if source.is_dir():
            shutil.copytree(source, target, ignore=shutil.ignore_patterns('__pycache__'))
        else:
            shutil.copy2(source, target)
    ticks = json.loads((HERE / 'reference_ticks.json').read_text())
    names = tomllib.loads((HERE / 'programs/practice.toml').read_text())
    rows = ['| Program | Timer ticks | Milliseconds |', '| --- | --- | --- |']
    rows += [f'| `{name}` | {ticks[name]:,} | {ticks[name] / 1e5:.2f} |' for name in names]
    (output / 'README.md').write_text(
        (HERE / 'practice_readme.md').read_text().replace('REFERENCE_TABLE', '\n'.join(rows))
        .replace('REFERENCE_CLOCK', ticks['clock']))

    hidden = HERE / 'programs/hidden.toml'  # not published
    secret = list(tomllib.loads(hidden.read_text())) if hidden.exists() else []
    words = {word for name in secret for word in (name, name.replace('-', '_'))} | {'hidden'}
    leaks = [f'{path}: {word}' for path in output.rglob('*') if path.is_file() for word in sorted(words)
             if word.encode() in path.read_bytes().lower() or word in str(path.relative_to(output)).lower()]
    # The programs' own header comments name the public suites they come from,
    # and the files must stay unmodified. Nothing written for this package may.
    suite_names = ('tacle', 'embench-iot', 'rodinia', 'bots')
    leaks += [
        f'{path}: {word}'
        for path in output.rglob('*')
        if path.is_file()
        for word in suite_names
        if word.encode() in path.read_bytes().lower()
        and path.relative_to(output).parts[:2] != ('programs', 'practice')
    ]
    if leaks:
        shutil.rmtree(output)
        sys.exit('The package would reveal:\n' + '\n'.join(leaks))
    print(f'{output}: {sum(path.is_file() for path in output.rglob("*"))} files')


if __name__ == '__main__':
    main()
