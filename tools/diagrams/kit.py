"""Draws the microarchitecture diagrams: boxes, groups, stage columns and arrows as a plain SVG.

A diagram file makes a Diagram, adds shapes and calls save(). save() refuses a drawing whose text leaves its box, whose
boxes or texts overlap, or whose arrows cross a box or a text, so every diagram stays readable.

    d = Diagram('Claude Opus 5.6 High, run 1', 'Tandem', ['4 harts', 'RV32IMAFD', '137.9 MHz'])
    d.stages(40, 150, ['F1', 'F2', 'D'], width=150, height=400)
    fetch = d.box(50, 200, 130, 70, 'Instruction cache', ['16 KiB, direct-mapped'], kind='fetch')
    decode = d.box(200, 200, 130, 70, 'Decode', kind='issue')
    d.arrow(fetch.right(), decode.left(), label='4 instructions')
    d.save(__file__)
"""
from html import escape
from pathlib import Path

FONT = 'Inter, "Helvetica Neue", Arial, sans-serif'
INK, GREY, RULE, PAPER = '#1b1613', '#5f564d', '#cfc5b6', '#fbf8f3'
# What a block does decides its colour. A block that the run took over from Prism unchanged is white: new=False.
KINDS = {
    'fetch': ('Fetch and prediction', '#cfe0fb', '#3b6fc4'),
    'issue': ('Decode, registers and issue', '#fbe3b5', '#b27a12'),
    'execute': ('Integer execution', '#f8cdbd', '#c0563a'),
    'float': ('Floating point', '#e3d2f5', '#7d51b3'),
    'memory': ('Loads, stores, caches and RAM', '#c4e8d6', '#1f8259'),
    'system': ('Bus, devices, CSRs and traps', '#dcdcd8', '#6d6a64'),
}
TITLE, BODY, SMALL = 14, 12, 11  # font sizes


def text_width(text, size, bold=False):
    """A slightly high estimate of a text's width in the fonts above."""
    narrow, wide = "iljtf.,:;|'!()[] ", 'mwMW%@'
    units = sum(0.32 if c in narrow else 0.9 if c in wide else 0.68 if c.isupper() else 0.57 for c in text)
    return units * size * (1.06 if bold else 1)


class Box:
    def __init__(self, x, y, w, h, title):
        self.x, self.y, self.w, self.h, self.title = x, y, w, h, title

    # Points on the edges; at is the position along the edge, from 0 to 1.
    def left(self, at=0.5):
        return self.x, self.y + self.h * at

    def right(self, at=0.5):
        return self.x + self.w, self.y + self.h * at

    def top(self, at=0.5):
        return self.x + self.w * at, self.y

    def bottom(self, at=0.5):
        return self.x + self.w * at, self.y + self.h


class Diagram:
    def __init__(self, run, name, facts, width=1600, height=1000):
        self.width, self.height = width, height
        self.back, self.front, self.boxes, self.lines, self.texts, self.faults = [], [], [], [], [], []
        self.kinds, self.old = set(), False
        self.label = f'{run}: {name}. {", ".join(facts)}'
        self.text(40, 50, name, 30, bold=True)
        self.text(40, 78, run, 16, colour=GREY)
        self.text(width - 40, 50, ' · '.join(facts), 16, anchor='end')

    def text(self, x, y, text, size=BODY, bold=False, colour=INK, anchor='start'):
        if size < SMALL:
            self.faults.append(f'text smaller than {SMALL}: {text!r}')
        w = text_width(text, size, bold)
        start = x - {'start': 0, 'middle': w / 2, 'end': w}[anchor]
        if start < 0 or start + w > self.width or y > self.height:
            self.faults.append(f'text leaves the drawing: {text!r}')
        self.texts.append((start, y - size * 0.8, start + w, y + size * 0.2, text))
        self.front.append(f'<text x="{x:g}" y="{y:g}" font-size="{size}" fill="{colour}" text-anchor="{anchor}"'
                          f'{" font-weight=\"600\"" if bold else ""}>{escape(text)}</text>')

    def group(self, x, y, w, h, title, note=''):
        """A frame around related blocks, for example one hart or the shared memory."""
        self.back.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="#ffffff" fill-opacity="0.55" stroke="{RULE}" stroke-width="1.5"/>')
        self.text(x + 14, y + 24, title, 16, bold=True)
        if note:
            self.text(x + 14 + text_width(title, 16, True) + 12, y + 24, note, BODY, colour=GREY)

    def stages(self, x, y, names, width, height):
        """Pipeline stages as columns. width is one number, or one for each stage. Returns each column's left edge."""
        widths = [width] * len(names) if isinstance(width, (int, float)) else width
        edges = []
        for number, (name, w) in enumerate(zip(names, widths)):
            edges.append(x)
            if number % 2 == 0:
                self.back.append(f'<rect x="{x}" y="{y}" width="{w}" height="{height}" fill="#efe8dc" fill-opacity="0.7"/>')
            title, _, note = name.partition('|')
            self.text(x + w / 2, y + 18, title, TITLE, bold=True, anchor='middle')
            if note:
                self.text(x + w / 2, y + 34, note, SMALL, colour=GREY, anchor='middle')
            x += w
        return edges

    def box(self, x, y, w, h, title, lines=(), kind='system', new=True, copies=1):
        """A block. new=False: Prism's own, unchanged. copies draws a stack behind it."""
        _, fill, edge = KINDS[kind]
        self.kinds.add(kind)
        if not new:
            self.old, fill = True, '#ffffff'
        for k in range(min(copies, 4) - 1, 0, -1):
            self.back.append(f'<rect x="{x + 5 * k}" y="{y - 5 * k}" width="{w}" height="{h}" rx="6" fill="{fill}" stroke="{edge}"/>')
        dash = '' if new else ' stroke-dasharray="5 3"'
        self.front.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{fill}" stroke="{edge}" stroke-width="1.5"{dash}/>')
        rows = [(title, TITLE, True)] + [(line, BODY, False) for line in lines]
        height = sum(size + 5 for _, size, _ in rows) - 5
        if height > h - 8:
            self.faults.append(f'text too tall for box {title!r}: needs {height + 8:g}')
        at = y + (h - height) / 2
        for text, size, bold in rows:
            if (need := text_width(text, size, bold)) > w - 10:
                self.faults.append(f'text too wide for box {title!r}: {text!r} needs {need + 10:.0f}')
            at += size
            self.text(x + w / 2, at - 2, text, size, bold, anchor='middle')
            at += 5
        box = Box(x, y, w, h, title)
        for other in self.boxes:
            if x < other.x + other.w and other.x < x + w and y < other.y + other.h and other.y < y + h:
                self.faults.append(f'boxes overlap: {title!r} and {other.title!r}')
        if x < 0 or y < 0 or x + w > self.width or y + h > self.height:
            self.faults.append(f'box leaves the drawing: {title!r}')
        self.boxes.append(box)
        return box

    def arrow(self, *points, label='', at=None, dashed=False, both=False, colour=INK):
        """A line through the points with a head at the end. Give corner points for a path with right angles.
        The label stands above the middle of the longest piece, or at the point `at`."""
        points = [list(point) for point in points]
        for one, two in zip(points, points[1:]):  # a difference of a pixel is a rounding error, not a slant
            for axis in (0, 1):
                if abs(one[axis] - two[axis]) <= 1:
                    two[axis] = one[axis]
        pieces = list(zip(points, points[1:]))
        for (x1, y1), (x2, y2) in pieces:
            if x1 != x2 and y1 != y2:
                self.faults.append(f'slanted arrow from {(x1, y1)} to {(x2, y2)}: add a corner point')
            self.lines.append((x1, y1, x2, y2))
        path = 'M' + ' L'.join(f'{x:g} {y:g}' for x, y in points)
        ends = ' marker-end="url(#head)"' + (' marker-start="url(#tail)"' if both else '')
        self.back.append(f'<path d="{path}" fill="none" stroke="{colour}" stroke-width="1.6"{" stroke-dasharray=\"6 4\"" if dashed else ""}{ends}/>')
        if label:
            if at is None:
                (x1, y1), (x2, y2) = max(pieces, key=lambda p: abs(p[0][0] - p[1][0]) + abs(p[0][1] - p[1][1]))
                at = ((x1 + x2) / 2, (y1 + y2) / 2 - 6) if abs(y1 - y2) < 1 else ((x1 + x2) / 2 + 6 + text_width(label, SMALL) / 2, (y1 + y2) / 2 + 4)
            self.text(*at, label, SMALL, colour=GREY, anchor='middle')

    def note(self, x, y, lines):
        """Loose text, one string per line."""
        for number, line in enumerate(lines):
            self.text(x, y + 18 * number, line, 13, colour=GREY)

    def check(self):
        for x1, y1, x2, y2 in self.lines:
            for b in self.boxes:
                if min(x1, x2) < b.x + b.w - 1 and max(x1, x2) > b.x + 1 and min(y1, y2) < b.y + b.h - 1 and max(y1, y2) > b.y + 1:
                    self.faults.append(f'an arrow crosses box {b.title!r}: {(x1, y1)} to {(x2, y2)}')
            for left, top, right, bottom, text in self.texts:
                if min(x1, x2) < right and max(x1, x2) > left and min(y1, y2) < bottom and max(y1, y2) > top:
                    self.faults.append(f'an arrow crosses the text {text!r}: {(x1, y1)} to {(x2, y2)}')
        for number, (left, top, right, bottom, text) in enumerate(self.texts):
            for left2, top2, right2, bottom2, text2 in self.texts[number + 1:]:
                if left < right2 and left2 < right and top < bottom2 and top2 < bottom:
                    self.faults.append(f'texts overlap: {text!r} and {text2!r}')
        return self.faults

    def legend(self):
        x, y = 40, self.height - 24
        for kind, (name, fill, edge) in KINDS.items():
            if kind in self.kinds:
                self.front.append(f'<rect x="{x}" y="{y - 11}" width="14" height="14" rx="3" fill="{fill}" stroke="{edge}"/>')
                self.text(x + 20, y, name, 13, colour=GREY)
                x += 20 + text_width(name, 13) + 24
        if self.old:
            self.front.append(f'<rect x="{x}" y="{y - 11}" width="14" height="14" rx="3" fill="#ffffff" stroke="{GREY}" stroke-dasharray="4 2"/>')
            self.text(x + 20, y, 'White: unchanged from Prism', 13, colour=GREY)

    def save(self, script):
        """Write results/round-1/diagrams/<name of the script>.svg."""
        self.legend()
        if faults := self.check():
            raise SystemExit('\n'.join(faults))
        script = Path(script).resolve()
        target = script.parents[2] / 'results/round-1/diagrams' / f'{script.stem}.svg'
        head = ('<marker id="{}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="{}">'
                f'<path d="M0 0L10 5L0 10z" fill="{INK}"/></marker>')
        target.write_text('\n'.join([
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.width} {self.height}" font-family="{escape(FONT)}" role="img" aria-label="{escape(self.label)}">',
            f'<defs>{head.format("head", "auto")}{head.format("tail", "auto-start-reverse")}</defs>',
            f'<rect width="{self.width}" height="{self.height}" fill="{PAPER}"/>', *self.back, *self.front, '</svg>', '']))
        print(target)
