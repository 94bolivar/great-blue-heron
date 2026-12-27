"""One dimensioned sheet per layout, as SVG, PDF and PNG of the same drawing (V-8)."""

from __future__ import annotations

from collections import Counter
from math import isfinite
from pathlib import Path

from . import _draw_export as export, _draw_facts as facts, catalogue, codec, geometry as g, holds, model as m, scene, search, validator
from ._draw_panes import ACCESS, BALLOON, COLOURS, DIMENSIONS, LID_ROOM, UNKNOWN_COLOUR, Painter, Pane, access_kinds, diamond, wires
from ._draw_labels import Placer
from ._draw_projection import FRONT, PLAN, SIDE
from ._draw_sheet import AMBER, HEADING, INK, MUTED, PAPER, ROW, RULE, TEXT, Area, Canvas, Cell, Table, draw_piece, flow, text_width, wrap
from .model import DrawingArtifacts, Inputs, Layout, ValidationEvidence

_PROJECT = "Great Blue Heron – backpack electronics box"
_MARGIN, _GUTTER, _RULER, _CAPTION, _PAD = 10., 8., 13., 9., 9.
# ISO sheets, upright, that a view may choose from; a longer one keeps the width of its size.
_SHEETS = ((420., 594.), (594., 841.), (841., 1189.), (1189., 1682.))
_LENGTHEN = 50.
_BLOCK = 90.
_STAMP = "SVG SHA-256"
_CAUTION = "#795500"
_SEVERITY = {"fail": ("#b3261e", "#ffffff"), "provisional": (_CAUTION, "#ffffff"), "pass": ("#1f6f43", "#ffffff")}
_OUTCOME = {"pass": "#1f6f43", "provisional": _CAUTION, "blocked": "#5d3a8e", "fail": "#b3261e"}


def render_svg(
    inputs: Inputs, layout: Layout, *, scale: float, checkpoint: Path | None = None,
    evidence: ValidationEvidence | None = None,
) -> bytes:
    holds.require_clear()
    return _render(inputs, layout, scale, checkpoint, evidence)


def export_views(
    inputs: Inputs, layout: Layout, svg: bytes, output_stem: Path, *, scale: float, dpi: int = 300,
    checkpoint: Path | None = None, evidence: ValidationEvidence | None = None,
) -> DrawingArtifacts:
    holds.require_clear()
    if type(dpi) is not int or not 72 <= dpi <= 600:
        raise m.SchemaError("dpi must be a whole number from 72 to 600")
    if _render(inputs, layout, scale, checkpoint, evidence) != svg:
        raise m.ApprovalError("this SVG is not the sheet these inputs, layout, scale, checkpoint and evidence give; draw it again")
    document = export.pdf(svg)
    picture = export.png(document, dpi)
    paths = [output_stem.with_name(f"{output_stem.name}.{kind}") for kind in ("svg", "pdf", "png")]
    for path, payload in zip(paths, (svg, document, picture)):
        path.write_bytes(payload)
    return DrawingArtifacts(*paths, export.digest(svg))


def _render(inputs, layout, scale, checkpoint, evidence):
    holds.require_clear()
    if type(scale) not in (int, float) or not isfinite(scale) or not .2 <= scale <= 4.:
        raise m.SchemaError("drawing scale must be a number from 0.2 to 4")
    layout = codec.decode_layout(codec.canonical_bytes(layout))
    report = validator.validate(inputs, layout, evidence=evidence)
    if facts.is_diagnosis(report):
        return _diagnosis(facts.status(inputs, report, False), layout, report, scale, codec._code_digest())
    frozen = catalogue.require_freeze(inputs)
    identity = codec.run_identity(frozen)
    if validator._data_identity(identity) != validator._data_identity(report.identity):
        raise m.ApprovalError("inputs changed while the sheet was drawn")
    if checkpoint is not None:
        search.verify_lineage(frozen, layout, checkpoint, wires=True)
    status = facts.status(frozen.inputs, report, checkpoint is not None)
    try:
        placed = scene.build_scene(frozen.inputs, layout.placement, layout.splices)
    except m.SchemaError:
        # The report already names the binding that failed; there is no geometry to show.
        return _diagnosis(status, layout, report, scale, identity.code_sha256)
    return _Sheet(placed, layout, report, status, float(scale), identity.code_sha256).render()


# --- shared page furniture -------------------------------------------------------

def _banner(canvas, status, wide):
    """The status across the top of the sheet; returns the y below it."""
    fill, ink = _SEVERITY[status.severity]
    size, inner = 15., wide-2*_MARGIN-12.
    while size > 6. and len(wrap(status.headline, inner, size, True)) > 2:
        size -= .5
    lines = wrap(status.headline, inner, size, True)
    canvas.open("status")
    bottom = _MARGIN+5.+len(lines)*size*1.18
    canvas.rect(Area(_MARGIN, _MARGIN, wide-_MARGIN, bottom), fill=fill)
    for i, line in enumerate(lines):
        canvas.text(_MARGIN+6., _MARGIN+2.+size*(.95+1.18*i), line, size, bold=True, fill=ink)
    for text in status.lines:
        rows = wrap(text, inner, 5., True)
        canvas.rect(Area(_MARGIN, bottom, wide-_MARGIN, bottom+2.4+6.2*len(rows)), fill="#fff1c9", stroke=AMBER, width=.35)
        for i, row in enumerate(rows):
            canvas.text(_MARGIN+6., bottom+5.6+6.2*i, row, 5., bold=True, fill="#5f3900")
        bottom += 2.4+6.2*len(rows)
    canvas.close()
    return bottom


def _scale_ratio(scale):
    return f"1:{facts.figure(1/scale, 2)}" if scale <= 1 else f"{facts.figure(scale, 2)}:1"


def _page_title(canvas, y, wide, layout, scale):
    left, room = _MARGIN+6., wide-2*(_MARGIN+6.)
    candidate, scenario = layout.run.candidate_id, layout.run.scenario_id
    line = f"Candidate {candidate}   /   Scenario {scenario}   /   Scale {_scale_ratio(scale)}"
    if text_width(line, TEXT) > room:
        space = room-text_width(f"Candidate    /   Scenario    /   Scale {_scale_ratio(scale)}", TEXT)
        cand_width, scen_width = text_width(candidate, TEXT), text_width(scenario, TEXT)
        cand_room, scen_room = space-min(scen_width, space/2), space-min(cand_width, space/2)
        if cand_width > cand_room:
            candidate = wrap(candidate, cand_room-text_width("…", TEXT))[0]+"…"
        if scen_width > scen_room:
            scenario = wrap(scenario, scen_room-text_width("…", TEXT))[0]+"…"
        line = f"Candidate {candidate}   /   Scenario {scenario}   /   Scale {_scale_ratio(scale)}"
    size = min(5.2, room/text_width(line, 1.))
    canvas.open("sheet-title")
    canvas.text(left, y+12., _PROJECT, 9.6, bold=True, fill=HEADING)
    canvas.text(left, y+19.5, line, size, fill="#444444")
    canvas.close()
    return y+21.5


def _digests(layout, report, checking_code):
    identity = report.identity
    return (("Layout", report.layout_sha256), ("Evidence", report.evidence_sha256 or "none bound"), ("Catalogue", identity.catalogue_sha256),
            ("Schedule", identity.schedule_sha256), ("Rules", identity.rules_sha256), ("Approval", identity.approval_sha256),
            ("Checking code", checking_code), ("Layout code (claimed)", layout.run.identity.code_sha256), ("Start", layout.run.start.start_sha256))


def _title_block(canvas, area, status, layout, report, scale, paper, checking_code):
    """The block at the lower right; returns where the export stamps the SVG digest."""
    canvas.open("title-block")
    canvas.rect(area, fill=PAPER, stroke=INK, width=.5)
    fill, ink = _SEVERITY[status.severity]
    lines = wrap(status.short, area.x1-area.x0-8., 5.2, True)
    foot = area.y0+3.+6.4*len(lines)
    canvas.rect(Area(area.x0, area.y0, area.x1, foot), fill=fill)
    for i, line in enumerate(lines):
        canvas.text(area.x0+4., area.y0+6.1+6.4*i, line, 5.2, bold=True, fill=ink)
    y = foot+6.
    canvas.text(area.x0+4., y, _PROJECT, 4.6, bold=True, fill=HEADING)
    left, value, middle = area.x0+4., area.x0+29., area.x0+(area.x1-area.x0)*.56
    ratio = _scale_ratio(scale)
    pairs = (("Candidate", layout.run.candidate_id), ("Scenario", layout.run.scenario_id), ("Layout checks", report.layout_grade.replace("_", " ")),
             ("Engineering", report.engineering_grade))
    others = (("Scale", ratio), ("Sheet", f"{facts.figure(paper[0])} × {facts.figure(paper[1])} mm"), ("Units", "mm, degrees"),
              ("Projection", "third angle"))
    y += 2.
    for (name, text), (label, other) in zip(pairs, others):
        y += ROW+.3
        canvas.text(left, y, name, fill=MUTED)
        for shown in wrap(text, middle-value-3.)[:1]:
            canvas.text(value, y, shown, bold=True)
        canvas.text(middle, y, label, fill=MUTED)
        canvas.text(middle+20., y, other, bold=True)
    _projection_mark(canvas, area.x1-22., y-7.)
    y += 2.4
    canvas.line((area.x0, y), (area.x1, y), stroke=RULE, width=.25)
    y += .6
    value = left+33.
    for name, digest in (*_digests(layout, report, checking_code), (_STAMP, None)):
        y += ROW
        canvas.text(left, y, name, fill=MUTED)
        if digest is None:
            stamp = value, y, TEXT
            canvas.text(value+106., y, "stamped on export", fill=MUTED)
        else:
            canvas.text(value, y, digest)
    canvas.line((left, y+5.), (left+100., y+5.), stroke=INK, width=.5)
    for tick in range(0, 101, 10):
        canvas.line((left+tick, y+5.), (left+tick, y+(3. if tick % 50 == 0 else 4.)), stroke=INK, width=.3)
    canvas.text(left+104., y+5.4, "100 mm on paper", fill=MUTED)
    canvas.close()
    return stamp


def _projection_mark(canvas, x, y):
    """The third-angle symbol: the end view of the cone stands on the side it is seen from."""
    canvas.circle(x, y, 3.2, stroke=INK, width=.3)
    canvas.circle(x, y, 1.6, stroke=INK, width=.3)
    canvas.path(f"M{x+6} {y-1.6}L{x+14} {y-3.2}L{x+14} {y+3.2}L{x+6} {y+1.6}Z", stroke=INK, width=.3)
    canvas.line((x-4.5, y), (x+15.5, y), stroke=INK, width=.15, dash=(2., .6, .5, .6))


def _finish(canvas, paper, layout, report, scale, stamp, proven):
    holds.require_clear()
    clash = canvas.overlaps()
    if clash:
        raise RuntimeError(f"sheet labels overlap: {clash[:3]}")
    about = {"engineering_grade": report.engineering_grade, "layout_grade": report.layout_grade, "layout_sha256": report.layout_sha256,
             "page_mm": paper, "proven": proven, "scale": scale, "scenario_id": layout.run.scenario_id, "stamp_mm": stamp}
    title = f"{_PROJECT}: {layout.run.candidate_id}"
    return canvas.svg(*paper, title, codec.canonical_bytes(about).decode("utf-8"))


def _diagnosis(status, layout, report, scale, checking_code):
    holds.require_clear()
    canvas, paper = Canvas(), (420., 297.)
    canvas.rect(Area(0., 0., *paper), fill=PAPER)
    y = _page_title(canvas, _banner(canvas, status, paper[0]), paper[0], layout, scale)+12.
    canvas.text(_MARGIN+4., y, "No geometry is drawn, because the check stopped before it could be trusted.", 5.)
    y += 9.
    for finding in facts.findings(report.layout_results)[:12]:
        for line in wrap(f"{finding.check}: {finding.message}", paper[0]-2*_MARGIN-8., 3.6):
            canvas.text(_MARGIN+4., y, line, 3.6)
            y += 5.
    stamp = _title_block(canvas, Area(paper[0]-_MARGIN-185., paper[1]-_MARGIN-_BLOCK, paper[0]-_MARGIN, paper[1]-_MARGIN),
                         status, layout, report, float(scale), paper, checking_code)
    return _finish(canvas, paper, layout, report, float(scale), stamp, False)


# --- the sheet -------------------------------------------------------------------

def _swatch(colour):
    def draw(canvas, x, y):
        canvas.path(f"M{x:.3f} {y:.3f}L{x+7:.3f} {y:.3f}", stroke="#2a323a", width=2.4)
        canvas.path(f"M{x:.3f} {y:.3f}L{x+7:.3f} {y:.3f}", stroke=colour, width=1.9)
    return draw


def _sample(colour, wide):
    def draw(canvas, x, y):
        canvas.path(f"M{x:.3f} {y:.3f}L{x+14:.3f} {y:.3f}", stroke="#2a323a", width=wide)
        canvas.path(f"M{x:.3f} {y:.3f}L{x+14:.3f} {y:.3f}", stroke=colour, width=max(.3, wide-.44))
    return draw


def _patch(fill, stroke, *, opacity=None, dash=None, round_=False):
    def draw(canvas, x, y):
        area = Area(x, y-1.5, x+10., y+1.5)
        if round_:
            canvas.circle(x+5., y, 1.6, fill=fill, stroke=stroke, width=.3)
        elif dash is None:
            canvas.rect(area, fill=fill, stroke=stroke, width=.3, opacity=opacity)
        else:
            canvas.rect(area, fill=fill, opacity=opacity)
            canvas.line((area.x0, area.y0), (area.x1, area.y0), (area.x1, area.y1), (area.x0, area.y1), (area.x0, area.y0),
                        stroke=stroke, width=.3, dash=dash)
    return draw


class _Sheet:
    def __init__(self, placed, layout, report, status, scale, checking_code):
        holds.require_clear()
        self.scene, self.layout, self.report, self.status, self.scale = placed, layout, report, status, scale
        self.checking_code = checking_code
        self.inputs = placed.inputs
        self.wires = wires(self.inputs, layout)
        self.callouts = facts.callouts(placed, layout)
        self.conflicts = tuple(issue for result in report.layout_results if result.outcome == "fail" for issue in result.evidence
                               if issue.code in ("wire_gap", "self_wire_gap", "bundle_overlap")
                               and issue.observed is not None and issue.limit is not None and issue.observed.hi < issue.limit)
        self.conflicting = frozenset(id for issue in self.conflicts for id in issue.subject_ids)
        self.canvas = Canvas()

    def render(self):
        holds.require_clear()
        lo, hi = self._extent()
        s = self.scale
        spans = [s*(b-a) for a, b in zip(lo, hi)]
        need = 2*_MARGIN+_RULER+_GUTTER+spans[0]+spans[2]+LID_ROOM+DIMENSIONS+4*_PAD
        for paper in _SHEETS:
            if paper[0] >= need:
                break
        else:
            paper = 10*(need//10+1), 0.
        wide = paper[0]
        pad = _PAD+min((wide-need)/4, 14.)
        canvas = self.canvas
        canvas.rect(Area(0., 0., wide, 1.), fill=PAPER)
        top = _page_title(canvas, _banner(canvas, self.status, wide), wide, self.layout, s)+_CAPTION+2.
        plan = Area(_MARGIN+_RULER, top, _MARGIN+_RULER+spans[0]+2*pad, top+spans[1]+2*_PAD)
        side = Area(plan.x1+_GUTTER, top, wide-_MARGIN, plan.y1)
        front_top = plan.y1+_CAPTION+_GUTTER
        front = Area(plan.x0, front_top, plan.x1, front_top+spans[2]+DIMENSIONS+2*_PAD)
        # The side view hangs on the right edge, so that the open lid gets the spare width.
        panes = (Pane(PLAN, plan, plan.x0+pad-s*lo[0], plan.y1-_PAD+s*lo[1], s),
                 Pane(FRONT, front, front.x0+pad-s*lo[0], front.y1-_PAD-DIMENSIONS+s*lo[2], s),
                 Pane(SIDE, side, side.x1-_PAD-DIMENSIONS+s*lo[2], plan.y1-_PAD+s*lo[1], s))
        corner = Area(side.x0, front.y0-_CAPTION+_RULER, side.x1, front.y1)
        untagged = self._views(panes)
        bottom, columns, corner_pieces, paper = self._tables(corner, front.y1+_RULER, paper, untagged)
        for piece, x, y, room in (*corner_pieces, *columns):
            draw_piece(canvas, x, y, room, piece)
        block = Area(wide-_MARGIN-self.column, bottom-_BLOCK, wide-_MARGIN, bottom)
        stamp = _title_block(canvas, block, self.status, self.layout, self.report, s, paper, self.checking_code)
        canvas.elements[0] = f'<rect x="0" y="0" width="{wide:g}" height="{paper[1]:g}" fill="{PAPER}"/>'
        canvas.path(f"M{_MARGIN/2} {_MARGIN/2}H{wide-_MARGIN/2}V{paper[1]-_MARGIN/2}H{_MARGIN/2}Z", stroke=INK, width=.5)
        proven = not any(line.startswith(facts.UNPROVEN) for line in self.status.lines)
        return _finish(canvas, paper, self.layout, self.report, s, stamp, proven)

    def _extent(self):
        """World limits of everything that is drawn."""
        boxes = [g.bounds(v) for v in self.scene.solids.values() if v.kind != "cutout"]
        boxes += [g.bounds(p) for wire in self.wires for p in wire.span.pieces]
        return tuple(min(b.lo_mm[i] for b in boxes) for i in range(3)), tuple(max(b.hi_mm[i] for b in boxes) for i in range(3))

    def _views(self, panes):
        canvas = self.canvas
        area = Area(min(p.area.x0 for p in panes), min(p.area.y0 for p in panes), max(p.area.x1 for p in panes), max(p.area.y1 for p in panes))
        painter = Painter(canvas, Placer(area), self.scene, self.layout, panes, self.callouts, self.wires, self.conflicting)
        for pane in panes:
            canvas.open(f"view-{pane.view.key}")
            painter.frame(pane)
            canvas.text(pane.area.x0, pane.area.y0-3., pane.view.title, 4., bold=True, fill=HEADING)
            room = pane.area.x1-pane.area.x0-text_width(pane.view.title, 4., True)-8.
            if text_width(self.status.short, 3.4, True) <= room:
                canvas.text(pane.area.x1, pane.area.y0-3., self.status.short, 3.4, bold=True, anchor="end", fill=_SEVERITY[self.status.severity][0])
            painter.hardware(pane)
            painter.wiring(pane)
            painter.reliefs(pane)
            painter.sight(pane)
            painter.dimensions(pane)
            painter.swing(pane)
            painter.names(pane)
            if pane.view is PLAN:
                painter.balloons(pane)
                painter.walls(pane)
            painter.tags(pane)
            painter.spaces(pane)
            canvas.close()
        plan, front, side = panes
        painter.ruler(plan, 1, "left")
        painter.ruler(front, 0, "bottom")
        painter.ruler(front, 2, "left")
        painter.ruler(side, 2, "bottom")
        return painter.untagged
 
    # --- tables ---
 
    def _tables(self, corner, top, paper, untagged):
        """Set all tables: some beside the front view, the rest in columns below. Returns the lower edge and the pieces."""
        wide = paper[0]
        inner = wide-2*_MARGIN
        count = max(1, round((inner+_GUTTER)/(197.+_GUTTER)))
        self.column = (inner-(count-1)*_GUTTER)/count
        beside, below, high = [], [], corner.y1-corner.y0
        slots = 2 if corner.x1-corner.x0 > 270. else 1
        half = (corner.x1-corner.x0-(slots-1)*_GUTTER)/slots
        # What stands in the way comes first.
        for table in (self._ratings(), self._findings(), self._conflicts(), self._evidence(), self._notes(), self._loops(), self._gauges(), self._legend()):
            if table.rows:
                (beside if flow([*beside, table], half, [high]*slots) is not None else below).append(table)
        # The lowest height that still holds them evens out the two columns.
        while high > 20. and flow(beside, half, [high-5.]*slots) is not None:
            high -= 5.
        pieces = [(piece, corner.x0+i*(half+_GUTTER), y, half)
                  for i, column in enumerate(flow(beside, half, [high]*slots)) for piece, y in _stack(column, corner.y0)]
        below += [t for t in (self._untagged(untagged), self._wires(), self._parts(), self._callouts()) if t.rows]
        length = max(paper[1], top+_BLOCK+_MARGIN)
        while True:
            room = length-_MARGIN-top
            columns = flow(below, self.column, [room]*(count-1)+[room-_BLOCK-_GUTTER])
            if columns is not None:
                break
            length += _LENGTHEN
        # As in the corner, the lowest height that holds the tables evens out the columns.
        while (lower := flow(below, self.column, [room-5.]*(count-1)+[min(room-5., length-_MARGIN-top-_BLOCK-_GUTTER)])) is not None:
            columns, room = lower, room-5.
        placed = [(piece, _MARGIN+i*(self.column+_GUTTER), y, self.column) for i, column in enumerate(columns) for piece, y in _stack(column, top)]
        return length-_MARGIN, placed, pieces, (wide, length)

    def _evidence(self):
        rows = tuple((Cell(facts.EVIDENCE[r.code]), Cell(facts.OUTCOME_WORDS[r.outcome], _OUTCOME[r.outcome], True), Cell(facts.why(r)))
                     for r in self.report.evidence_results)
        return Table("evidence", "Engineering evidence", (2.9, 1.35, 4.7), ("Question", "Result", "Finding"), rows,
                     "All eight must pass before anything is bought, powered, built or worn.")

    def _ratings(self):
        rows = tuple((Cell(r.instance, bold=True), Cell(r.what), Cell(r.documented), Cell(r.required), Cell(facts.OUTCOME_WORDS[r.outcome], _OUTCOME[r.outcome], True))
                     for r in facts.ratings(self.report))
        return Table("ratings", facts.RATING_OPEN, (2., 4., 2., 2., 1.7), ("Part", "Rating", "Documented", "Required", "Result"), rows,
                     "A layout-only exception does not change any of these.")

    def _findings(self):
        rows = tuple((Cell(checks), Cell(facts.OUTCOME_WORDS[outcome], _OUTCOME[outcome], True), Cell(text))
                     for checks, outcome, text in facts.summary(self.report.layout_results))
        return Table("findings", "Layout checks that are not a pass", (3.2, 1.7, 5.4), ("Check", "Result", "Finding"), rows,
                     "A finding may name a comparison that passed next to the one that is open.")

    def _untagged(self, untagged):
        rows = tuple(tuple(Cell(value, bold=i == 2) for i, value in enumerate(row)) for row in sorted(untagged))
        return Table("untagged", "Not tagged in this view", (1.2, 1.6, 5., 2.7), ("View", "Kind", "Label", "Reason"), rows,
                     "Wire tags, parts and numbered callouts are keyed to their own tables.")
 
    def _conflicts(self):
        rows = []
        for issue in self.conflicts:
            point = "Not recorded" if issue.point_mm is None else ", ".join(facts.figure(x, 2) for x in issue.point_mm)
            rows.append((Cell(" / ".join(issue.subject_ids), bold=True), Cell(point),
                         Cell(facts.figure(issue.limit-issue.observed.hi, 3), right=True)))
        return Table("conflicts", "Wire clearance conflicts", (5., 3.4, 2.5), ("Conductors", "Witness X, Y, Z", "Shortfall"),
                     tuple(rows), "Red diamonds mark affected conductors. Points are reported witnesses, not necessarily closest approach. "
                                  "Shortfalls use the upper clearance bound. All values are in mm.")
 
    def _wires(self):
        cuts = {(c.conductor_id, c.span_index): c for c in self.report.cut_lengths}
        rows = []
        for wire in self.wires:
            ends = " to ".join(f"{r.instance_id}.{r.terminal_id}" for r in (wire.span.a, wire.span.b))
            total, cut = sum(g.length(p) for p in wire.span.pieces), cuts.get((wire.id, wire.span_index))
            colour = UNKNOWN_COLOUR if wire.colour is None else COLOURS.get(wire.colour, UNKNOWN_COLOUR)
            bends = sum(isinstance(p, m.Arc) for p in wire.span.pieces)
            affected = wire.id in self.conflicting
            rows.append((Cell(wire.tag, bold=True, mark=diamond if affected else None, indent=2. if affected else 0.),
                         Cell(wire.id, mark=_swatch(colour), indent=8.5), Cell(_gauge(wire.profile)), Cell(ends), Cell(str(bends), right=True),
                         Cell("unknown" if cut is None else facts.figure(cut.routed_inside_mm, 0), right=True),
                         Cell("unknown" if cut is None else facts.figure(max(0., total-cut.routed_inside_mm), 0), right=True),
                         Cell("unknown" if cut is None or cut.cut_mm is None else facts.figure(cut.cut_mm, 0), right=True)))
        metrics = self.report.metrics
        total = "" if metrics is None else (f"{facts.figure(metrics.wire_total_mm/1000, 2)} m of modelled centreline, {metrics.bends} bends, "
                                            f"{metrics.plan_crossings} crossings in plan, {metrics.splice_count} splices. ")
        return Table("wires", "Wires", (1., 4.4, 1.9, 5.9, 1.1, 1.35, 1.5, 1.6), ("No.", "Wire", "Size", "From and to", "Bends", "In box", "Outside", "Cut"),
                     tuple(rows), total+"In box and outside are modelled centreline lengths in mm. Cut is the length to cut.")

    def _parts(self):
        schedule, rows = self.inputs.schedule, []
        inner = Counter()
        poses = self.layout.placement.poses
        for id, instance in schedule.instances.items():
            if instance.role in ("dt_contact", "dt_wedge", "dt_cavity_plug") and id in poses:
                inner[poses[id].mount_id.partition(":")[0], instance.role.removeprefix("dt_").replace("_", " ")] += 1
        for id in sorted(self.scene.frames):
            instance = schedule.instances.get(id)
            if instance is not None and instance.role in ("dt_contact", "dt_wedge", "dt_cavity_plug", "enclosure"):
                continue
            part = self.inputs.parts[instance.part_id.value if instance is not None else self.layout.splices[id].part_id]
            solids = [v for v in self.scene.solids.values() if v.owner == id]
            bodies = sorted((v for v in solids if v.kind in ("body", "board", "flange") and not v.key.endswith(("installed-interior", "hand-off-envelope"))),
                            key=lambda v: v.key)
            boxes = [g.bounds(v) for v in bodies]
            size = "UNKNOWN" if not boxes else " × ".join(facts.figure(max(b.hi_mm[i] for b in boxes)-min(b.lo_mm[i] for b in boxes)) for i in range(3))
            origin = self.scene.frames[id].origin_mm
            where = ", ".join(facts.figure(x) for x in origin)
            seat = poses[id].mount_id if id in poses else "fixed" if instance is not None else "in the wire"
            holes = "; ".join(f"{h.id} {'Ø UNKNOWN' if h.diameter_mm.value is None else 'Ø'+facts.figure(h.diameter_mm.value)}" for h in part.holes)
            opening = next((v for v in solids if v.kind == "cutout" and isinstance(v.solid, m.Cylinder)), None)
            if opening is not None:
                holes = f"wall opening Ø{facts.figure(2*opening.solid.radius_mm)}"
            fitted = ", ".join(f"{n} {role}{'s' if n > 1 else ''}" for (housing, role), n in sorted(inner.items()) if housing == id)
            rows.append((Cell(id, bold=True), Cell(part.mpn.value or "UNKNOWN"), Cell(size), Cell(where), Cell(seat), Cell("; ".join(filter(None, (holes, fitted))) or "–")))
        return Table("parts", "Parts and openings", (2.3, 3., 2.5, 2.5, 1.9, 3.), ("Part", "Type", "Size X × Y × Z", "Datum X, Y, Z", "On", "Holes and contents"),
                     tuple(rows), "Sizes along the box axes, as mounted. Zero is the middle of the inside floor. Do not drill from this sheet.")

    def _loops(self):
        rows = []
        for id, loop in sorted(self.inputs.rules.loops.items()):
            witnesses = [w for route in self.layout.routes.values() for w in route.loop_witnesses if w.loop.id == id]
            paid = facts.figure(min(w.payout_mm for w in witnesses)) if witnesses else "UNKNOWN"
            rows.append((Cell(id, bold=True), Cell(f"{len(witnesses)} of {len(loop.members.value or ())}"), Cell(facts.words(loop.min_extra_mm.value)),
                         Cell(paid), Cell(facts.words(loop.min_recoverable_mm.value))))
        return Table("loops", "Service loops, clamp released for payout", (2., 2.4, 2.6, 2.6, 2.6), ("Loop", "Wires looped", "Extra needed", "Payout modelled", "Payout needed"),
                     tuple(rows), "Lengths in mm, modelled and not measured.")

    def _callouts(self):
        rows = []
        for callout in self.callouts:
            for i, (text, word, sources) in enumerate(callout.rows):
                rows.append((Cell(str(callout.number) if not i else "", bold=True), Cell(callout.label if not i else ""), Cell(text),
                             Cell(word, _CAUTION, True), Cell(sources, MUTED)))
        return Table("callouts", "Unverified dimensions", (.8, 3., 5.2, 2.6, 2.2), ("No.", "Belongs to", "Dimension", "Status", "Source"), tuple(rows),
                     "A yellow balloon identifies each callout that fits on the plan. See Not tagged in this view for others. Measure these before use.")

    def _legend(self):
        rows = [(Cell("part or fitting", mark=_patch("#e3e8ed", INK), indent=12.5),),
                (Cell("part with an unverified dimension", mark=_patch("#e3e8ed", AMBER), indent=12.5),),
                (Cell("terminal or lug", mark=_patch("#e9cf8f", "#7a5d18"), indent=12.5),),
                (Cell("mounting hole, true size", mark=_patch("#ffffff", INK, round_=True), indent=12.5),),
                (Cell("callout of an unverified dimension", mark=_patch(BALLOON, AMBER, round_=True), indent=12.5),),
                (Cell("bundle sleeve in its gland", mark=_patch("#8793a0", "#55606b", opacity=.3), indent=12.5),),
                (Cell("bend envelope, arc centre to wire", mark=_patch("#8c6bb1", "none", opacity=.25), indent=12.5),)]
        kinds = {group for group, _ in access_kinds(self.scene).values()}
        for group, (colour, text) in ACCESS.items():
            if group in kinds:
                rows.append((Cell(text, mark=_patch(colour, colour, opacity=.1, dash=(1.8, .9)), indent=12.5),))
        rows.append((Cell("hot zone", mark=_patch("#d0342c", "#d0342c", opacity=.15, dash=(.8, .8)), indent=12.5),))
        rows.append((Cell("obstacle on the backpack", mark=_patch("#7d6a55", "#7d6a55", opacity=.12, dash=(1., 1.)), indent=12.5),))
        return Table("legend", "Legend", (1.,), (), tuple(rows),
                     "Wires are drawn at their largest diameter and over the parts. A cross tick marks the end of a required straight.")

    def _gauges(self):
        multiple = self.inputs.rules.limits["bend_od_multiple"].value
        used = Counter((wire.profile.id, wire.colour) for wire in self.wires)
        profiles = self.inputs.wire_profiles
        rows = []
        for (id, colour), count in sorted(used.items(), key=lambda row: (-profiles[row[0][0]].od_mm.value, row[0][0], row[0][1] or "")):
            profile = profiles[id]
            largest = profile.od_mm.value+profile.od_tolerance_mm.value
            shown = UNKNOWN_COLOUR if colour is None else COLOURS.get(colour, UNKNOWN_COLOUR)
            rows.append((Cell(colour or "colour UNKNOWN", mark=_sample(shown, largest*self.scale), indent=16.), Cell(_gauge(profile)), Cell(facts.figure(largest, 2), right=True),
                         Cell(facts.figure(multiple*largest), right=True), Cell(str(count), right=True)))
        return Table("gauges", "Wire colours and sizes", (3.6, 2.6, 2., 2., 1.2), ("Colour", "Size", "Largest Ø", "Least bend", "Wires"), tuple(rows),
                     "Least bend is the smallest centreline radius allowed, in mm.")

    def _notes(self):
        said = [f"Drawing scale 1:{facts.figure(1/self.scale, 2)}. All views share it." if self.scale <= 1 else f"Drawing scale {facts.figure(self.scale, 2)}:1. All views share it."]
        rows = tuple((Cell(f"{i}.", MUTED), Cell(text, MUTED)) for i, text in enumerate((*said, *facts.notes(self.scene, self.layout, self.report)), 1))
        return Table("notes", "Notes", (.6, 12.), (), rows)


def _gauge(profile):
    return f"{profile.awg.value} AWG" if profile.awg is not None and profile.awg.value is not None else "no AWG"


def _stack(column, top):
    """Each piece of a column with its y."""
    y, rows = top, []
    for piece in column:
        rows.append((piece, y))
        y += piece.height+5.
    return rows
