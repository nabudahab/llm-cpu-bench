#!/usr/bin/env python3
"""Turn the log of a run into a transcript that is easy to read, in parts. Long commands and outputs are cut.

  tools/make_transcripts.py LOG.jsonl.gz... --out transcripts/round-1
"""
import argparse
import gzip
import json
import re
from pathlib import Path

HEAD, TAIL, WIDTH, INPUT = 8, 5, 200, 40
PART = 450_000  # GitHub does not show much larger pages


CONTROL = re.compile(r'[\x00-\x08\x0b-\x1f\x7f]')  # GitHub does not show a page that has them


def cut(text, head=HEAD, tail=TAIL):
    lines = [line if len(line) <= WIDTH else line[:WIDTH] + ' …' for line in text.strip('\n').split('\n')]
    if len(lines) > head + tail + 1:
        lines[head:-tail] = [f'… {len(lines) - head - tail} lines left out …']
    return '\n'.join(lines)


def block(text, language=''):
    """A code block that its own text cannot end."""
    fence = '`' * max(3, 1 + max((len(run) for run in re.findall('`+', text)), default=0))
    return f'{fence}{language}\n{text}\n{fence}\n'


def clock(seconds):
    return f'{int(seconds // 3600)}:{int(seconds % 3600 // 60):02}'


def write(path, out):
    # claude-opus-5-6-high-run-1.jsonl.gz becomes claude-opus-5-6-high/run-1.md
    model, run = re.fullmatch(r'(.+)-(run-\d+)\.jsonl\.gz', path.name).groups()
    parts = []
    last = None
    with gzip.open(path, 'rt') as log:
        for event in map(json.loads, log):
            who = f' · helper {event["helper"]}' if event.get('helper') else ''
            heading = f'### {clock(event["t"])}{who}\n'
            if heading != last:
                parts.append(heading)
                last = heading
            if 'message' in event:
                parts.append('\n'.join('> ' + line for line in event['message'].strip().split('\n')) + '\n')
            elif 'operator' in event:
                parts.append(f'**Operator:** {event["operator"]}\n')
            else:
                if 'command' in event:
                    parts.append(block(cut(event['command'], INPUT, 10), 'sh'))
                elif 'edit' in event:
                    parts.append(f'Edited {", ".join(f"`{name}`" for name in event["edit"])}\n')
                    parts.append(block(cut(event['text'], INPUT, 10), 'diff'))
                else:
                    parts.append(f'Tool `{event["tool"]}`\n')
                    parts.append(block(cut('\n'.join(f'{key}: {value}' for key, value in (event['input'] or {}).items()), INPUT, 10)))
                if event.get('output', '').strip():
                    parts.append(block(cut(event['output'])))
    pages, size = [[]], 0
    for part in parts:
        if size > PART and part.startswith('### '):
            pages.append([])
            size = 0
        pages[-1].append(part)
        size += len(part.encode())
    folder = out / model / run
    folder.mkdir(parents=True, exist_ok=True)
    for number, page in enumerate(pages, 1):
        near = [f'[{word}]({number + step:02}.md)' for word, step in (('previous', -1), ('next', 1)) if 0 < number + step <= len(pages)]
        head = f'# {model}/{run}, part {number} of {len(pages)}\n\n{" · ".join(near)}\n\n'
        (folder / f'{number:02}.md').write_text(CONTROL.sub('', head + '\n'.join(page)))
    print(f'{folder}: {len(pages)} parts, {sum(len(part) for part in parts) // 1000} kB')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('logs', type=Path, nargs='+')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    for path in args.logs:
        write(path, args.out)


if __name__ == '__main__':
    main()
