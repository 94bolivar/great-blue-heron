"""The paper: SVG in millimetres, measured text, and tables that flow into columns.

The PDF converter ignores dash patterns, clip paths and inherited font properties, so
dashes are drawn as separate strokes, outlines are cut before they are drawn, and every
text element carries its own font. Text is measured with the Helvetica advance widths, which Arial,
Liberation Sans and Nimbus Sans share, so a label box is the same in every viewer.
"""

from __future__ import annotations

from math import hypot
import re
from typing import Callable, NamedTuple
from xml.sax.saxutils import escape, quoteattr

FONT = "Helvetica"
# A capital is 0.729 em high, so this is the smallest size whose capitals are at least 2 mm.
TEXT = 2.8
ASCENT, DESCENT = 0.76, 0.22
HEADING, INK, MUTED, RULE, PAPER = "#111111", "#333333", "#666666", "#cacaca", "#ffffff"
AMBER = "#997014"

_REGULAR = (
    278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
    556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778,
    667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556,
    556, 222, 222, 500, 222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584)
_BOLD = (
    278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556,
    556, 556, 333, 333, 584, 584, 584, 611, 975, 722, 722, 722, 722, 667, 611, 778, 722, 278, 556, 722, 611, 833, 722, 778,
    667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 333, 278, 333, 584, 556, 333, 556, 611, 556, 611, 556, 333, 611,
    611, 278, 278, 556, 278, 889, 611, 611, 611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584)
_OTHER = {"–": 556, "−": 584, "×": 584, "±": 584, "°": 400, "≥": 549, "≤": 549, "Ø": 778, "·": 278, "…": 1000, "→": 1000}


class Area(NamedTuple):
    """A rectangle on the sheet, y downwards."""
    x0: float
    y0: float
    x1: float
    y1: float

    def grown(self, by):
        return Area(self.x0-by, self.y0-by, self.x1+by, self.y1+by)

    def meets(self, other):
        return self.x0 < other.x1 and other.x0 < self.x1 and self.y0 < other.y1 and other.y0 < self.y1


def text_width(value, size=TEXT, bold=False):
    table = _BOLD if bold else _REGULAR
    return size/1000*sum(table[ord(c)-32] if " " <= c <= "~" else _OTHER.get(c, 1000) for c in value)


def text_area(x, y, value, size=TEXT, bold=False, anchor="start"):
    """The box of a text whose baseline starts, centres or ends at x, y."""
    wide = text_width(value, size, bold)
    left = x-{"start": 0., "middle": .5, "end": 1.}[anchor]*wide
    return Area(left, y-ASCENT*size, left+wide, y+DESCENT*size)


# A size such as 3.5 × 3 × 3.5 is one word, and so is a number with its unit.
_WORD = re.compile(r"\S+(?: × \S+)*(?: mm\b\S*)?")


def wrap(value, room, size=TEXT, bold=False):
    """Lines no wider than room; a single word longer than that is cut at its last fitting character."""
    lines, line = [], ""
    for word in _WORD.findall(value):
        trial = f"{line} {word}" if line else word
        if text_width(trial, size, bold) <= room:
            line = trial
            continue
        if line:
            lines.append(line)
        while text_width(word, size, bold) > room:
            at = next(i for i in range(len(word), 0, -1) if i == 1 or text_width(word[:i], size, bold) <= room)
            lines.append(word[:at])
            word = word[at:]
        line = word
    return (*lines, line) if line or not lines else tuple(lines)


def number(value):
    """A coordinate to 1 µm, without a negative zero."""
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


def dashes(points, pattern):
    """The drawn strokes of a dashed line along points."""
    strokes, stroke, left, on, index = [], [points[0]], pattern[0], True, 0
    for a, b in zip(points, points[1:]):
        size, done = hypot(b[0]-a[0], b[1]-a[1]), 0.
        while size-done > left:
            done += left
            at = (a[0]+(b[0]-a[0])*done/size, a[1]+(b[1]-a[1])*done/size)
            if on:
                strokes.append((*stroke, at))
            index = (index+1) % len(pattern)
            stroke, left, on = [at], pattern[index], not on
        left -= size-done
        stroke.append(b)
    return (*strokes, tuple(stroke)) if on and len(stroke) > 1 else tuple(strokes)


def track(points, closed=False):
    return "M"+"L".join(f"{number(x)} {number(y)}" for x, y in points)+("Z" if closed else "")


class Canvas:
    """SVG elements in drawing order, with the box of every text for the overlap check."""

    def __init__(self):
        self.elements, self.texts = [], []

    def open(self, key, title=None):
        self.elements.append(f"<g id={quoteattr(key)}>" + ("" if title is None else f"<title>{escape(title)}</title>"))

    def close(self):
        self.elements.append("</g>")

    def text(self, x, y, value, size=TEXT, *, bold=False, anchor="start", fill=INK):
        self.texts.append((text_area(x, y, value, size, bold, anchor), value))
        weight = ' font-weight="bold"' if bold else ""
        where = "" if anchor == "start" else f' text-anchor="{anchor}"'
        self.elements.append(f'<text x="{number(x)}" y="{number(y)}" font-family="{FONT}" font-size="{number(size)}"{weight}{where} '
                             f'fill="{fill}">{escape(value)}</text>')

    def path(self, data, **style):
        self._shape("path", f'd="{data}"', **style)

    def rect(self, area, **style):
        self.path(track(((area.x0, area.y0), (area.x1, area.y0), (area.x1, area.y1), (area.x0, area.y1)), True), **style)

    def circle(self, x, y, radius, **style):
        self._shape("circle", f'cx="{number(x)}" cy="{number(y)}" r="{number(radius)}"', **style)

    def _shape(self, kind, where, *, fill="none", stroke="none", width=.25, opacity=None, name=None):
        """name shows when the pointer rests on the shape in a browser."""
        line = "" if stroke == "none" else f' stroke="{stroke}" stroke-width="{number(width)}"'
        clear = "" if opacity is None else f' fill-opacity="{number(opacity)}"'
        end = "/>" if name is None else f"><title>{escape(name)}</title></{kind}>"
        self.elements.append(f'<{kind} {where} fill="{fill}"{clear}{line}{end}')

    def line(self, *points, stroke=INK, width=.25, dash=None):
        strokes = (points,) if dash is None else dashes(points, dash)
        if strokes:
            self.path("".join(track(s) for s in strokes), stroke=stroke, width=width)

    def overlaps(self):
        """Pairs of texts whose boxes meet; a sound sheet has none."""
        rows = sorted(self.texts, key=lambda row: row[0])
        found = []
        for i, (area, value) in enumerate(rows):
            for other, name in rows[i+1:]:
                if other.x0 >= area.x1:
                    break
                if area.meets(other):
                    found.append((value, name))
        return found

    def svg(self, width, height, title, metadata):
        size = f"{number(width)} {number(height)}"
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{number(width)}mm" height="{number(height)}mm" viewBox="0 0 {size}">'
                f"<title>{escape(title)}</title><metadata>{escape(metadata)}</metadata>")
        return "\n".join(('<?xml version="1.0" encoding="UTF-8"?>', head, *self.elements, "</svg>\n")).encode("utf-8")


# --- tables ------------------------------------------------------------------

ROW, HEAD, TITLE = 3.9, 5.2, 7.5
# Clear paper between two columns of a table, and between two tables.
_GAP, _BETWEEN = 1.6, 5.
_FEW = 3


class Cell(NamedTuple):
    text: str
    fill: str = INK
    bold: bool = False
    # A drawn sample in front of the text, called with the canvas and its left end at mid height, and the room it takes.
    mark: Callable[[Canvas, float, float], None] | None = None
    indent: float = 0.
    # Numbers stand flush right under one another.
    right: bool = False


class Table(NamedTuple):
    """Rows of cells; a width is a share of the column the table is set in."""
    key: str
    title: str
    widths: tuple[float, ...]
    head: tuple[str, ...]
    rows: tuple[tuple[Cell, ...], ...]
    note: str = ""


class Piece(NamedTuple):
    """The rows of a table that stand in one column, already broken into lines."""
    table: Table
    lines: tuple[tuple[float, tuple[tuple[str, ...], ...], tuple[Cell, ...]], ...]
    continued: bool
    height: float


def _edges(table, wide):
    total, edges = sum(table.widths), [0.]
    for share in table.widths:
        edges.append(edges[-1]+wide*share/total)
    return edges


def _set(row, edges):
    cells = tuple(wrap(cell.text, b-a-_GAP-cell.indent, TEXT, cell.bold) for cell, a, b in zip(row, edges, edges[1:]))
    return ROW*max(map(len, cells))+.6, cells, row


def _headed(rows, at):
    """Row at, with the cells it leaves empty because they stand further up in the same group."""
    top = next(i for i in range(at, -1, -1) if rows[i][0].text)
    return tuple(cell if cell.text else rows[top][i] for i, cell in enumerate(rows[at]))


def flow(tables, wide, rooms):
    """Tables broken over columns of the given heights: one list of pieces per column, or None when they do not fit."""
    columns, left = [[] for _ in rooms], list(rooms)
    at = 0
    for table in tables:
        edges, start = _edges(table, wide), 0
        lines = [_set(row, edges) for row in table.rows]
        while start < len(lines):
            if at == len(rooms):
                return None
            if start:
                lines[start] = _set(_headed(table.rows, start), edges)
            note = ROW*len(wrap(table.note, wide)) if table.note and not start else 0.
            height = TITLE+(HEAD if table.head else 0.)+note
            end = start
            while end < len(lines) and height+lines[end][0] <= left[at]:
                height += lines[end][0]
                end += 1
            # One or two rows left alone at the foot or the head of a column read badly.
            if 0 < len(lines)-end < _FEW:
                end = max(start, len(lines)-_FEW)
                height = sum((line[0] for line in lines[start:end]), TITLE+(HEAD if table.head else 0.)+note)
            if end-start < min(_FEW, len(lines)-start):
                at += 1
                continue
            columns[at].append(Piece(table, tuple(lines[start:end]), start > 0, height))
            left[at] -= height+_BETWEEN
            start = end
            if start < len(lines):
                at += 1
    return columns


_PANEL_EDGES = {
    "evidence": "#6689ad", "ratings": AMBER, "findings": AMBER, "callouts": AMBER,
    "notes": "#9aabbc", "loops": "#9aabbc", "legend": "#9aabbc", "gauges": "#6689ad",
}


def draw_piece(canvas, x, y, wide, piece):
    """Draw a table piece and return where the next one starts."""
    table = piece.table
    canvas.open(f"table-{table.key}-{number(x)}-{number(y)}")
    if (edge := _PANEL_EDGES.get(table.key)) is not None:
        # The frame sits in the existing gutters, leaving the column and row measures alone.
        where = f'x="{number(x-1.25)}" y="{number(y-.9)}" width="{number(wide+2.5)}" height="{number(piece.height+1.8)}" rx="2"'
        canvas._shape("rect", where, fill=PAPER, stroke=edge, width=.25)
    canvas.text(x, y+4.2, table.title+(" (continued)" if piece.continued else ""), 3.6, bold=True, fill=HEADING)
    y += TITLE-1.6
    canvas.line((x, y), (x+wide, y), stroke=INK, width=.35)
    y += 1.6
    if table.note and not piece.continued:
        for line in wrap(table.note, wide):
            canvas.text(x, y+2.6, line, fill=MUTED)
            y += ROW
    edges = _edges(table, wide)
    if table.head:
        for name, cell, left, end in zip(table.head, table.rows[0], edges, edges[1:]):
            canvas.text(x+(end-_GAP if cell.right else left), y+2.8, name, bold=True, fill=MUTED, anchor="end" if cell.right else "start")
        y += HEAD-1.
        canvas.line((x, y), (x+wide, y), stroke=RULE, width=.18)
        y += 1.
    for height, cells, row in piece.lines:
        for cell, texts, left, end in zip(row, cells, edges, edges[1:]):
            if cell.mark is not None:
                cell.mark(canvas, x+left, y+1.7)
            for i, text in enumerate(texts):
                if text and cell.right:
                    canvas.text(x+end-_GAP, y+2.7+ROW*i, text, bold=cell.bold, fill=cell.fill, anchor="end")
                elif text:
                    canvas.text(x+left+cell.indent, y+2.7+ROW*i, text, bold=cell.bold, fill=cell.fill)
        y += height
        canvas.line((x, y-.35), (x+wide, y-.35), stroke="#e4e9ee", width=.13)
    canvas.close()
    return y+_BETWEEN
