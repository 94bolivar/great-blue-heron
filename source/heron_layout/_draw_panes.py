"""The scene and the routed wires, painted into the three views of one sheet."""

from __future__ import annotations

from math import hypot, pi
from typing import NamedTuple

import numpy as np

from . import geometry as g, model as m
from ._checks_common import QUALIFIED
from ._draw_projection import FRONT, PLAN, SIDE, clip, face_on, moved, outline, samples, strokes
from ._draw_sheet import AMBER, ASCENT, INK, MUTED, RULE, TEXT, Area, number, text_width, track
from .scene import _pointer as pointer

BALLOON = "#ffd454"
COLOURS = {
    "red": "#c53030", "black": "#1a1a1a", "orange": "#c05621", "blue": "#2b6cb0", "violet": "#8a4fc7", "white": "#ffffff", "yellow": "#d69e2e",
    "green": "#2f9d57", "grey": "#a3a9b0", "brown": "#8a5a33", "pink": "#ec8bb0",
}
UNKNOWN_COLOUR = "#ff00ff"
CONFLICT = "#b3261e"
ACCESS = {
    "tool": ("#2478ae", "screwdriver or nut tool"), "service": ("#0f8a7e", "fuse, card, board or setting access"),
    "cooling": ("#4aa9d0", "cooling air and spreader space"), "loop": ("#a2379b", "service loop space"),
    "outside": ("#74851f", "hand, plug or cable space outside"),
}
# The colour group and the plain name of the space each service needs.
_USES = {
    "tool": ("tool", "tool"), "service_loop": ("loop", "service loop"), "switch_reach": ("outside", "switch reach"),
    "dt_hand": ("outside", "hand on DT plug"), "dt_withdrawal": ("outside", "DT plug pulls off"), "restraint": ("outside", "cable restraint"),
    "usb_access": ("outside", "USB plug"), "battery_access": ("outside", "battery access"), "battery_release": ("outside", "battery release"),
    "strap_access": ("outside", "strap access"), "breather_exposure": ("outside", "vent stays open"),
    "blade_pull": ("service", "fuse pull"), "carrier_open": ("service", "fuse carrier opens"), "cover_remove": ("service", "cover lifts off"),
    "lvd_adjust": ("service", "LVD setting"), "nano_unplug": ("service", "Nano unplugs"), "nano_lift": ("service", "Nano lifts out"),
    "antenna": ("service", "antenna kept clear"), "sd_extract": ("service", "SD card out"), "lid_swing": ("service", "lid swing"),
}
_DASH = {"tool": (1.6, .9), "service": (2.6, 1.), "cooling": (4., 1.2), "loop": (5., 1.2, 1., 1.2), "outside": (2.6, 1.2)}
_FINE = .3
# A wire longer than this on paper gets a tag near both of its ends.
_LONG = 160.
# Paper beyond the closed lid in which the start of its swing is drawn.
LID_ROOM = 30.
# Paper inside a view for its dimension lines.
DIMENSIONS = 11.


class Pane(NamedTuple):
    """One view on the sheet: view coordinates times scale from the point ox, oy."""
    view: object
    area: Area
    ox: float
    oy: float
    scale: float

    def at(self, p):
        return self.ox+self.scale*p[0], self.oy-self.scale*p[1]

    def of(self, world):
        return self.at(self.view.flat(world))

    def rows(self, points):
        """Sheet positions and depths of many points at once."""
        right, up, toward = (np.array(axis) for axis in self.view[2:])
        return np.stack((self.ox+self.scale*(points@right), self.oy-self.scale*(points@up)), 1), points@toward


class Wire(NamedTuple):
    tag: str
    id: str
    span_index: int
    span: m.Span
    colour: str | None
    profile: m.WireProfile
    # The upper radius that the checks use.
    radius: float


def wires(inputs, layout):
    """Every routed span, numbered in conductor order; the spans of one conductor share a number."""
    rows = []
    for n, (id, route) in enumerate(sorted(layout.routes.items()), 1):
        colour = inputs.schedule.conductors[id].colour.value
        for i, span in enumerate(route.spans):
            profile = inputs.wire_profiles[span.profile_id]
            tag = f"W{n}"+("abcdefgh"[i] if len(route.spans) > 1 else "")
            rows.append(Wire(tag, id, i, span, colour, profile, (profile.od_mm.value+profile.od_tolerance_mm.value)/2))
    return tuple(rows)


def access_kinds(scene):
    """What each reserve is for: its colour group and the plain names of its uses."""
    found = {}
    for service in scene.services.values():
        group, name = _USES[service.kind]
        for key in service.reserve_ids:
            found.setdefault(key, (group, []))[1].append(name)
    for id in scene.inputs.rules.thermal.required_reserve_ids.value or ():
        found.setdefault(id, ("cooling", [id.partition(":")[2].replace("-", " ")]))
    for loop in scene.inputs.rules.loops.values():
        found[f"{loop.gland_id}:{loop.reserve_id}"] = "loop", [f"{loop.id} service loop"]
    for key, volume in scene.solids.items():
        if volume.kind == "reserve" and key not in found:
            found[key] = "outside", [key.partition(":")[2].replace("-", " ").replace("_", " ")]
    return found


def lid_motion(scene):
    enclosure = scene.inputs.enclosure
    return next((motion for key, motion in scene.motions.items() if key.partition(":")[2] == enclosure.lid_motion.id), None)


class Painter:
    def __init__(self, canvas, placer, scene, layout, panes, callouts, numbered, conflicting):
        self.canvas, self.placer, self.scene, self.layout = canvas, placer, scene, layout
        self.panes, self.callouts, self.wires = panes, callouts, numbered
        self.conflicting = conflicting
        self.untagged = []
        schedule = scene.inputs.schedule
        self.roles = {id: instance.role for id, instance in schedule.instances.items()}
        self.case = next(id for id, role in self.roles.items() if role == "enclosure")
        self.access, self.lid = access_kinds(scene), lid_motion(scene)
        self.lidded = frozenset(() if self.lid is None else self.lid.moving_volume_keys)
        self.anchors, self.ends = {}, {}
        self.lines = [samples(wire.span.pieces, .35/panes[0].scale) for wire in numbered]

    def _verified(self, volume):
        return self.scene.provenance[pointer("solids", volume.key)].status in QUALIFIED

    def _shape(self, pane, shape, **style):
        if shape.radius is not None:
            self.canvas.circle(*pane.at(shape.points[0]), shape.radius*pane.scale, **style)
        elif len(shape.points) > 2:
            self.canvas.path(track(map(pane.at, shape.points), True), **style)

    def _dashed(self, pane, shape, colour, pattern, *, width=.25, opacity=.07, name=None):
        self._shape(pane, shape, fill=colour, opacity=opacity, name=name)
        ring = [pane.at(p) for p in shape.ring()]
        self.canvas.line(*ring, ring[0], stroke=colour, width=width, dash=pattern)
        self._edge(ring, 1.5)

    def _edge(self, ring, weight):
        points = np.asarray((*ring, ring[0]))
        for a, b in zip(points, points[1:]):
            n = max(1, int(hypot(*(b-a))/.4))
            self.placer.discourage(a+(b-a)*np.linspace(0., 1., n+1)[:, None], weight)

    # --- hardware ---

    def hardware(self, pane):
        solids = sorted(self.scene.solids.values(), key=lambda v: (pane.view.depth(self._centre(v)), v.key))
        for volume in solids:
            if volume.kind == "external_keepout":
                self._dashed(pane, outline(volume, pane.view), "#7d6a55", (1., 1.), opacity=.1, name=volume.key)
        for volume in solids:
            if volume.owner == self.case and volume.kind in ("flange", "mount_seat"):
                self._shell(pane, volume)
        for kinds in (("mount_seat",), ("flange", "body", "board", "fastener", "lug")):
            for volume in solids:
                if volume.owner != self.case and volume.kind in kinds:
                    self._part(pane, volume)
        for volume in solids:
            if volume.kind == "cutout" and not volume.key.endswith(":cutout-flat"):
                self._opening(pane, volume)
        for volume in solids:
            if volume.kind == "hot_zone":
                self._dashed(pane, outline(volume, pane.view), "#d0342c", (.8, .8), opacity=.12, name=volume.key)
            elif volume.kind == "reserve":
                group = self.access[volume.key][0]
                self._dashed(pane, outline(volume, pane.view), ACCESS[group][0], _DASH[group], name=volume.key)
        self._bundles(pane)
        self._holes(pane)

    def _centre(self, volume):
        box = g.bounds(volume)
        return tuple((a+b)/2 for a, b in zip(box.lo_mm, box.hi_mm))

    def _shell(self, pane, volume):
        if pane.view is PLAN and volume.key in self.lidded:
            return
        broad = face_on(volume, pane.view)
        plate = volume.kind == "mount_seat"
        style = dict(stroke=AMBER if not self._verified(volume) else INK, width=.35 if not plate else .25)
        if not broad:
            style.update(fill="#cdd5dc")
        elif pane.view is PLAN:
            style.update(fill="#fbfcfd" if plate else "#f3f5f7")
        shape = outline(volume, pane.view)
        self._shape(pane, shape, name=volume.key, **style)
        self._edge([pane.at(p) for p in shape.ring()], 2.)

    def _part(self, pane, volume):
        fill, edge, width, opacity = {
            "body": ("#e3e8ed", INK, .3, .8), "board": ("#d8ebdc", INK, .3, .8), "flange": ("#d3dae0", INK, .25, .8),
            "lug": ("#e9cf8f", "#7a5d18", .2, .9), "fastener": ("#9eabb7", INK, .2, .9), "mount_seat": ("none", "#aab5bf", .18, None),
        }[volume.kind]
        shape = outline(volume, pane.view)
        self._shape(pane, shape, fill=fill, stroke=edge if self._verified(volume) else AMBER, width=width, opacity=opacity, name=volume.key)
        if volume.kind != "mount_seat":
            self._edge([pane.at(p) for p in shape.ring()], .8)

    def _opening(self, pane, volume):
        shape = outline(volume, pane.view)
        flat = self.scene.solids.get(volume.key.replace(":cutout", ":cutout-flat"))
        if shape.radius is not None and flat is not None:
            shape = shape._replace(points=clip(shape.ring(), outline(flat, pane.view).bounds()), radius=None)
        self._shape(pane, shape, fill="#ffffff", opacity=.6, stroke=INK if self._verified(volume) else AMBER, width=.25)

    def _bundles(self, pane):
        rules = self.scene.inputs.rules
        for id, bundle in sorted(rules.bundles.items()):
            for local in bundle.local_lane_volume_ids:
                lane = self.scene.solids.get(f"{bundle.mount_instance_id}:{local}")
                if lane is None:
                    continue
                self._dashed(pane, outline(lane, pane.view), "#6a737c", (.7, .7), width=.18, opacity=0.)
                sleeve = None if bundle.sleeve_od_mm is None else bundle.sleeve_od_mm.value
                if sleeve is not None and isinstance(lane.solid, m.Cylinder):
                    jacket = m.PlacedVolume(lane.key, lane.owner, lane.kind, lane.frame,
                                            m.Cylinder(lane.solid.a_mm, lane.solid.b_mm, sleeve/2), lane.inflate_mm, lane.states, ())
                    self._shape(pane, outline(jacket, pane.view), fill="#8793a0", opacity=.3, stroke="#55606b", width=.25, name=f"{id} bundle sleeve")

    def _holes(self, pane):
        """Mounting holes at true size with a centre cross; an unknown centre is only listed."""
        for id, frame in self.scene.frames.items():
            instance = self.scene.inputs.schedule.instances.get(id)
            for hole in self.scene.inputs.parts[instance.part_id.value].holes if instance is not None else ():
                if hole.centre_mm.value is None:
                    continue
                along = g._dot(g._rotate(frame, hole.axis.value or (0., 0., 1.)), pane.view.toward)
                if abs(along) < .99:
                    continue
                wide = hole.diameter_mm.value
                ends = [hole.centre_mm.value]
                if hole.slot_end_mm is not None and hole.slot_end_mm.value is not None:
                    ends.append(hole.slot_end_mm.value)
                known = wide is not None and all(f.status in QUALIFIED for f in (hole.centre_mm, hole.diameter_mm))
                colour, radius = INK if known else AMBER, (wide or 3.)/2*pane.scale
                points = [pane.of(g.transform(frame, p)) for p in ends]
                for x, y in points:
                    self.canvas.circle(x, y, radius, fill="#ffffff", stroke=colour, width=.3)
                    arm = radius+1.
                    self.canvas.path(track(((x-arm, y), (x+arm, y)))+track(((x, y-arm), (x, y+arm))), stroke=colour, width=.15)
                if len(points) > 1:
                    self.canvas.line(*points, stroke=colour, width=.15)

    def swing(self, pane):
        """The closed lid is a section; its open position starts here and runs off the view."""
        if self.lid is None or pane.view is not SIDE or self.lid.sweep_rad is None:
            return
        view, scale = pane.view, pane.scale
        shapes = [v for v in self.scene.solids.values() if v.key in self.lidded]
        limits = [outline(v, view).bounds() for v in shapes]
        near = min(b[0] for b in limits)
        window = near-LID_ROOM/scale, min(b[1] for b in limits)-50., max(b[2] for b in limits), max(b[3] for b in limits)+LID_ROOM/scale
        colour = MUTED
        cut = []
        for volume in shapes:
            points = clip(outline(volume, view, self.lid).points, window)
            for p, q in zip(points, (*points[1:], *points[:1])):
                if abs(p[0]-window[0]) < 1e-6 and abs(q[0]-window[0]) < 1e-6:
                    cut += [p, q]
                    continue
                self.canvas.line(pane.at(p), pane.at(q), stroke=colour, width=.25, dash=(3., 1.))
                self._edge([pane.at(p), pane.at(q)], 2.)
        if cut:
            # A break line: the open lid goes on beyond the view.
            x, low = pane.at(min(cut, key=lambda p: p[1]))
            high, middle = pane.at(max(cut, key=lambda p: p[1]))[1], (low+pane.at(max(cut, key=lambda p: p[1]))[1])/2
            self.canvas.line((x, low+2.), (x, middle+2.), (x-1.8, middle+.8), (x+1.8, middle-.8), (x, middle-2.), (x, high-2.), stroke=colour, width=.25)
        # The latch-side top edge travels farthest.
        corner = max((p for v in shapes for p in g._box_vertices(*_corners(v))), key=lambda p: g._dot(*(g._sub(p, self.lid.origin_mm),)*2))
        arc = [view.flat(moved(self.lid, corner, i/180)) for i in range(181)]
        arc = [pane.at(p) for p in arc[:next((i for i, p in enumerate(arc) if p[0] < window[0]), 181)]]
        if len(arc) > 2:
            self.canvas.line(*arc, stroke=colour, width=.35)
            (ax, ay), (bx, by) = arc[-2:]
            size = hypot(bx-ax, by-ay)
            ux, uy = (bx-ax)/size, (by-ay)/size
            self.canvas.path(track(((bx, by), (bx-3.*ux+.9*uy, by-3.*uy-.9*ux), (bx-3.*ux-.9*uy, by-3.*uy+.9*ux)), True), fill=colour)
            reach = hypot(*(a-b for a, b in zip(view.flat(corner), view.flat(self.lid.origin_mm))))
            self.placer.close_tube(np.array(arc), .6)
            self._note(pane, [arc[len(arc)//2]], f"lid opens {self.lid.sweep_rad*180/pi:.0f}°, reach {reach:.0f} mm", colour)
        hinge = pane.of(self.lid.origin_mm)
        self.canvas.circle(*hinge, 1.1, fill="#ffffff", stroke=INK, width=.35)
        self._note(pane, [hinge], "hinge", INK)

    # --- wires ---

    def wiring(self, pane):
        view, scale, items = pane.view, pane.scale, []
        for index, wire in enumerate(self.wires):
            runs, ends = strokes(wire.span.pieces, view)
            items.extend((run.depth, index, n, run) for n, run in enumerate(runs))
            items.extend((depth, index, 1000+n, point) for n, (point, depth) in enumerate(ends))
            self._bends(pane, wire)
        for _, index, _, item in sorted(items, key=lambda row: row[:3]):
            wire = self.wires[index]
            wide = 2*wire.radius*scale
            colour = UNKNOWN_COLOUR if wire.colour is None else COLOURS.get(wire.colour, UNKNOWN_COLOUR)
            # Keep the dark jacket legible against another black wire or a nearby leader.
            edge = "#6d7580" if wire.colour == "black" else "#2a323a"
            name = f"{wire.tag} {wire.id}"
            if isinstance(item, tuple) and len(item) == 2:
                # End-on: the wire runs towards the viewer.
                x, y = pane.at(item)
                self.canvas.circle(x, y, wide/2+.2, fill="#ffffff")
                self.canvas.circle(x, y, wide/2-.11, fill=colour, stroke=edge, width=.22, name=name)
                self.canvas.circle(x, y, .35, fill=edge)
                continue
            self.canvas.path(self._track(pane, item, 0.), stroke="#ffffff", width=wide+.4)
            self.canvas.path(self._track(pane, item, .02), stroke=edge, width=wide)
            # The colour runs on into its neighbour, or the edges of both would show as a seam.
            self.canvas.path(self._track(pane, item, .2), stroke=colour, width=max(.3, wide-.44), name=name)

    def _track(self, pane, run, over):
        """SVG path data of a run made longer by over at both ends."""
        (x, y), (ux, uy), (vx, vy) = pane.at(run.start), run.leaves, run.arrives
        text = f"M{number(x-over*ux)} {number(y+over*uy)}L{number(x)} {number(y)}"
        for end, arc in run.steps:
            x, y = pane.at(end)
            if arc is None:
                text += f"L{number(x)} {number(y)}"
            else:
                r = number(arc[0]*pane.scale)
                text += f"A{r} {r} 0 0 {int(arc[1])} {number(x)} {number(y)}"
        return text+f"L{number(x+over*vx)} {number(y-over*vy)}"

    def _bends(self, pane, wire):
        """The bend envelope: the sector from the centre of each arc to the wire, where the bend is seen flat."""
        for piece in wire.span.pieces:
            if isinstance(piece, m.Arc) and abs(g._dot(g._cross(piece.radial0, piece.tangent0), pane.view.toward)) > .999:
                centre = pane.of(piece.centre_mm)
                arc = [pane.of(g.point(piece, i/12)) for i in range(13)]
                self.canvas.path(track((centre, *arc), True), fill="#8c6bb1", opacity=.05, stroke="#b9a6d0", width=.12)
                self.canvas.circle(*centre, .4, fill="#b9a6d0")

    def reliefs(self, pane):
        """A tick across the wire where each required straight, with its surplus, may end."""
        surplus = self.scene.inputs.rules.limits["straight_surplus_mm"].value or 0.
        marks = []
        for wire in self.wires:
            for ref, piece, forward in ((wire.span.a, wire.span.pieces[0], True), (wire.span.b, wire.span.pieces[-1], False)):
                terminal = self.scene.terminals.get(ref)
                if terminal is None or not isinstance(piece, m.Straight):
                    continue
                start, far = (piece.a_mm, piece.b_mm) if forward else (piece.b_mm, piece.a_mm)
                way = g._unit(g._sub(far, start))
                x, y = pane.of(g._add(start, g._scale(way, terminal.required_straight_mm+surplus)))
                u, v = pane.view.flat(way)
                if hypot(u, v) > .5:
                    half = wire.radius*pane.scale+.9
                    marks.append(track(((x-v*half, y-u*half), (x+v*half, y+u*half))))
        self.canvas.path("".join(marks), stroke=INK, width=.3)

    def sight(self, pane):
        """Find where each wire is the topmost one, close those places to labels and keep them as anchors."""
        cell, rows = _FINE, []
        x0, y0, x1, y1 = pane.area
        for index, wire in enumerate(self.wires):
            world, along = self.lines[index]
            page, depth = pane.rows(world)
            self.placer.close_tube(page, wire.radius*pane.scale)
            rows.append((index, page, depth, along*pane.scale))
        seen = np.full((int((y1-y0)/cell)+2, int((x1-x0)/cell)+2), -1, np.int32)
        cells, depths, owners = [], [], []
        for index, page, depth, _ in rows:
            reach = int(self.wires[index].radius*pane.scale/cell)+1
            step = np.arange(-reach, reach+1)*cell
            dx, dy = np.meshgrid(step, step)
            near = np.hypot(dx, dy) <= self.wires[index].radius*pane.scale
            spots = page[:, None]+np.stack((dx[near], dy[near]), 1)[None]
            at = np.clip(((spots[..., 1]-y0)/cell).astype(int), 0, seen.shape[0]-1)*seen.shape[1]+np.clip(
                ((spots[..., 0]-x0)/cell).astype(int), 0, seen.shape[1]-1)
            cells.append(at.ravel())
            depths.append(np.repeat(depth, at.shape[1]))
            owners.append(np.full(at.size, index))
        if not rows:
            return
        cells, depths, owners = map(np.concatenate, (cells, depths, owners))
        order = np.lexsort((owners, depths))
        # Of repeated cells the last assignment stays, so nearer wires cover those behind them.
        seen.ravel()[cells[order]] = owners[order]
        for index, page, _, along in rows:
            at = np.clip(((page[:, 1]-y0)/cell).astype(int), 0, seen.shape[0]-1), np.clip(((page[:, 0]-x0)/cell).astype(int), 0, seen.shape[1]-1)
            clear = seen[at] == index
            self.anchors[pane.view.key, index] = _runs(page, along, clear)
            # Where a reader looks for the wire that leaves a terminal, on wires too long to follow by eye.
            if pane.view is PLAN and along[-1] > _LONG:
                reach = min(_LONG/2, along[-1]/3)
                self.ends[index] = [_runs(page, along, clear & near) for near in (along < reach, along > along[-1]-reach)]

    # --- labels ---

    def _place(self, pane, anchors, wide, high, near, reach, *, farther=True):
        if not anchors:
            return None
        view = pane.area.grown(-.8)
        if reach is not None:
            xs, ys = zip(*anchors)
            local = Area(max(view.x0, min(xs)-reach), max(view.y0, min(ys)-reach), min(view.x1, max(xs)+reach), min(view.y1, max(ys)+reach))
            spot = self.placer.place(wide, high, anchors, near=near, within=local)
            if spot is not None or not farther or local == view:
                return spot
        return self.placer.place(wide, high, anchors, near=near, within=view)

    def _text(self, spot, value, size, *, bold=False, fill=INK):
        area = spot.area
        self.canvas.text((area.x0+area.x1)/2, (area.y0+area.y1)/2+size*.36, value, size, bold=bold, anchor="middle", fill=fill)

    def _leader(self, spot, colour, dot=None):
        if hypot(spot.end[0]-spot.start[0], spot.end[1]-spot.start[1]) > .4:
            self.canvas.line(spot.start, spot.end, stroke="#ffffff", width=.55)
            self.canvas.line(spot.start, spot.end, stroke=colour, width=.2)
        if dot is not None:
            self.canvas.circle(*spot.end, .5, fill="#ffffff", stroke=dot, width=.2)

    def _unplaced(self, pane, kind, label, reason):
        self.untagged.append((pane.view.key.capitalize(), kind, label, reason))
 
    def _note(self, pane, anchors, value, colour, *, size=TEXT, bold=False, reach=45., kind="Note"):
        spot = self._place(pane, anchors, text_width(value, size, bold)+1., size*ASCENT+.8, 0., reach)
        if spot is None:
            self._unplaced(pane, kind, value, "No clear leader" if anchors else "Not visible")
            return
        self._leader(spot, colour)
        self._text(spot, value, size, bold=bold, fill=colour)

    def _named(self):
        """Instances that get a name on the sheet; the contents of a connector are listed in the parts table."""
        inner = ("dt_contact", "dt_wedge", "dt_cavity_plug", "enclosure")
        return [id for id in sorted(self.scene.frames) if self.roles.get(id, "splice") not in inner]

    def _spot_of(self, pane, id):
        """Points on the most telling solid of an instance."""
        order = ("body", "board", "flange", "lug", "reserve", "mount_seat")
        own = [v for v in self.scene.solids.values() if v.owner == id and v.kind in order]
        if not own:
            return [pane.of(self.scene.frames[id].origin_mm)] if id in self.scene.frames else None
        volume = min(own, key=lambda v: (order.index(v.kind), v.key.endswith(("installed-interior", "hand-off-envelope")), v.key))
        u0, v0, u1, v1 = outline(volume, pane.view).bounds()
        return [pane.at((u0+(u1-u0)*a, v0+(v1-v0)*b)) for a, b in ((.5, .5), (.5, .9), (.5, .1), (.1, .5), (.9, .5))]

    def walls(self, pane):
        """The wall names the parts table uses, and which way is up when worn."""
        enclosure = self.scene.inputs.enclosure
        for id, wall in sorted(enclosure.walls.items()):
            volume = next((v for s in wall.shell_volume_ids.value or () if (v := self.scene.solids.get(f"{self.case}:{s}")) is not None), None)
            if volume is None:
                continue
            u0, v0, u1, v1 = outline(volume, pane.view).bounds()
            spots = [pane.at((u0+(u1-u0)*a, v0+(v1-v0)*a)) for a in (.12, .88)]
            self._note(pane, spots, {"Y_POS": "Y_POS, hinge side", "Y_NEG": "Y_NEG, latch side"}.get(id, id), MUTED)
        inward = enclosure.walls[self.layout.placement.up_side].inner_surface.basis.value[2]
        u, v = pane.view.flat(tuple(-x for x in inward))
        text = "UP when worn"
        wide, corner = text_width(text, 3.4, True)+2., (pane.area.x0+2., pane.area.y0+2.)
        spot = self.placer.place(wide, 25., [corner], within=pane.area.grown(-1.))
        if spot is None:
            self._unplaced(pane, "Orientation", f"{text}: toward {self.layout.placement.up_side}", "No room for the arrow")
            return
        x, y = (spot.area.x0+spot.area.x1)/2, spot.area.y0+9.
        self.canvas.line((x-7.*u, y+7.*v), (x+5.*u, y-5.*v), stroke=INK, width=1.)
        tip = x+8.*u, y-8.*v
        self.canvas.path(track((tip, (tip[0]-5.*u+2.4*v, tip[1]+5.*v+2.4*u), (tip[0]-5.*u-2.4*v, tip[1]+5.*v-2.4*u)), True), fill=INK)
        self.canvas.text(x, spot.area.y1-2.5, text, 3.4, bold=True, anchor="middle")

    def _dimension(self, pane, a, b, level, start, known):
        """A dimension line from a to b along the lower edge of the front view or the right edge of the side view.

        level counts lines from the outside; start is where the extension lines begin.
        """
        horizontal = pane.view is FRONT
        inside, colour = pane.area, INK if known else AMBER
        at = (inside.y1 if horizontal else inside.x1)-3.-5.*level
        p, q = (pane.ox+pane.scale*a, pane.ox+pane.scale*b) if horizontal else (pane.oy-pane.scale*a, pane.oy-pane.scale*b)

        def place(along, across):
            return (along, across) if horizontal else (across, along)

        for along in (p, q):
            self.canvas.line(place(along, start), place(along, at+1.), stroke=colour, width=.13)
        self.canvas.line(place(p, at), place(q, at), stroke=colour, width=.18)
        for along, way in ((p, 1. if q > p else -1.), (q, -1. if q > p else 1.)):
            self.canvas.path(track((place(along, at), place(along+2.4*way, at-.45), place(along+2.4*way, at+.45)), True), fill=colour)
        text = f"{abs(b-a):.1f}".removesuffix(".0")
        # Texts of neighbouring lines stand clear of one another.
        x, y = place((p+q)/2+12.*level, at)
        area = Area(x-text_width(text)/2-.8, y-1.6, x+text_width(text)/2+.8, y+1.6)
        self.canvas.rect(area, fill="#ffffff")
        self.canvas.text(x, y+1., text, anchor="middle", fill=colour)

    def dimensions(self, pane):
        """Overall sizes of the drawn box: the outer faces, and the inner wall faces."""
        if pane.view is PLAN:
            return
        horizontal = pane.view is FRONT
        axis, walls = (0, ("X_NEG", "X_POS")) if horizontal else (1, ("Y_NEG", "Y_POS"))
        shells = [v for v in self.scene.solids.values() if v.owner == self.case and v.kind == "flange"]
        if not shells:
            return
        known, boxes = all(map(self._verified, shells)), [g.bounds(v) for v in shells]
        lo, hi = min(b.lo_mm[axis] for b in boxes), max(b.hi_mm[axis] for b in boxes)
        floor = min(b.lo_mm[2] for b in boxes)
        edge = pane.oy-pane.scale*floor+.8 if horizontal else pane.ox-pane.scale*floor+.8
        self._dimension(pane, lo, hi, 0, edge, known)
        faces = [self.scene.inputs.enclosure.walls[id].inner_surface.origin_mm for id in walls]
        if all(f.value is not None for f in faces):
            self._dimension(pane, *(f.value[axis] for f in faces), 1, edge, all(f.status in QUALIFIED for f in faces))
        area = pane.area
        self.placer.close(Area(area.x0, area.y1-DIMENSIONS, area.x1, area.y1) if horizontal else Area(area.x1-DIMENSIONS, area.y0, area.x1, area.y1))

    def names(self, pane):
        self.canvas.open(f"{pane.view.key}-names")
        for id in self._named():
            spots = self._spot_of(pane, id)
            visible = [p for p in spots or () if pane.area.x0 < p[0] < pane.area.x1 and pane.area.y0 < p[1] < pane.area.y1]
            self._note(pane, visible, id, INK, size=3.2, bold=True, kind="Part")
        self.canvas.close()

    def spaces(self, pane):
        """Name every space that is not a plain tool column."""
        named = {}
        for key, (group, uses) in sorted(self.access.items()):
            volume = self.scene.solids.get(key)
            if volume is None or group == "tool":
                continue
            corners = outline(volume, pane.view).bounds()
            named.setdefault((group, tuple(round(c, 3) for c in corners)), []).extend(uses)
        self.canvas.open(f"{pane.view.key}-spaces")
        for (group, (u0, v0, u1, v1)), uses in sorted(named.items()):
            spots = [pane.at((u0+(u1-u0)*a, v0+(v1-v0)*b)) for a, b in ((.5, 1.), (.5, 0.), (0., .5), (1., .5))]
            self._note(pane, spots, ", ".join(dict.fromkeys(uses)), ACCESS[group][0], reach=60., kind="Access")
        self.canvas.close()

    def tags(self, pane):
        """Tag visible wires, or list them outside the view; try both ends of long wires in plan."""
        self.canvas.open(f"{pane.view.key}-tags")
        # The wires with the least choice go first.
        order = sorted(range(len(self.wires)), key=lambda i: (len(self.anchors[pane.view.key, i]), i))
        for index in order:
            wire, anywhere = self.wires[index], self.anchors[pane.view.key, index]
            if not anywhere:
                self._unplaced(pane, "Wire", wire.tag, "Behind another wire")
                continue
            near = [spots for spots in self.ends.get(index, ()) if spots] if pane.view is PLAN else []
            placed = [self._tag(pane, wire, spots, 25., farther=False) for spots in near]
            if not any(placed) and not self._tag(pane, wire, anywhere, 45.):
                self._unplaced(pane, "Wire", wire.tag, "No clear leader")
        self.canvas.close()

    def _tag(self, pane, wire, spots, reach, *, farther=True):
        conflict = wire.id in self.conflicting
        wide = text_width(wire.tag, TEXT, True)+(4.4 if conflict else 1.8)
        spot = self._place(pane, spots, wide, TEXT*ASCENT+1.2, 1.2, reach, farther=farther)
        if spot is None:
            return False
        colour = UNKNOWN_COLOUR if wire.colour is None else COLOURS.get(wire.colour, UNKNOWN_COLOUR)
        self._leader(spot, INK, INK)
        self.canvas.rect(spot.area, fill="#ffffff", stroke=INK if wire.colour in ("white", "yellow") else colour, width=.4)
        self._text(spot, wire.tag, TEXT, bold=True)
        if conflict:
            diamond(self.canvas, spot.area.x0+1.1, (spot.area.y0+spot.area.y1)/2)
        return True
 
    def balloons(self, pane):
        """The number of each callout beside the thing it is about, in the plan only."""
        self.canvas.open("callouts")
        for callout in self.callouts:
            spots = self._callout_spots(pane, *callout.subject)
            value = str(callout.number)
            size = max(text_width(value, TEXT, True)+2., 4.6)
            spot = self._place(pane, spots, size, size, 1.5, 35.)
            if spot is None:
                self._unplaced(pane, "Callout", f"{value}: {callout.label}", "No clear leader" if spots else "No plan location")
                continue
            self._leader(spot, AMBER)
            self.canvas.circle((spot.area.x0+spot.area.x1)/2, (spot.area.y0+spot.area.y1)/2, size/2, fill=BALLOON, stroke=AMBER, width=.35)
            self._text(spot, value, TEXT, bold=True)
        self.canvas.close()

    def _callout_spots(self, pane, kind, id):
        if kind == "part":
            owners = [i for i, instance in sorted(self.scene.inputs.schedule.instances.items()) if instance.part_id.value == id]
            owners += [i for i, splice in sorted(self.layout.splices.items()) if splice.part_id == id]
            id = next((i for i in owners if i in self.scene.frames), None)
            if id is None or id == self.case:
                kind = "enclosure"
        if kind in ("part", "fitting", "hand_off"):
            return self._spot_of(pane, id) if id in self.scene.frames else None
        if kind == "profile":
            index = next(i for i, wire in enumerate(self.wires) if wire.profile.id == id)
            return self.anchors[pane.view.key, index] or None
        if kind == "worn":
            volume = self.scene.solids.get(id)
        elif kind == "wall":
            shells = self.scene.inputs.enclosure.walls[id].shell_volume_ids.value or ()
            volume = next((v for s in shells if (v := self.scene.solids.get(f"{self.case}:{s}")) is not None), None)
        elif kind == "enclosure":
            volume = next((v for v in self.scene.solids.values() if v.owner == self.case and v.kind == "mount_seat"), None)
        else:
            return None
        if volume is None:
            return None
        u0, v0, u1, v1 = outline(volume, pane.view).bounds()
        return [pane.at(p) for p in ((u0+(u1-u0)*.25, v0), (u0+(u1-u0)*.25, v1), (u0, v0+(v1-v0)*.25), (u1, v0+(v1-v0)*.25))]

    def ruler(self, pane, axis, side):
        """Millimetre marks from the datum along one edge of a view."""
        horizontal = side == "bottom"
        inside = pane.area
        lo, hi = (inside.x0, inside.x1) if horizontal else (inside.y0, inside.y1)
        sign = 1. if (pane.view.right if horizontal else pane.view.up)[axis] > 0 else -1.
        step = 10 if pane.scale >= .5 else 50
        ends = sorted(sign*((p-pane.ox) if horizontal else (pane.oy-p))/pane.scale for p in (lo, hi))
        for value in range(int(ends[0]//step)*step+step, int(ends[1])+1, step):
            place = pane.ox+sign*value*pane.scale if horizontal else pane.oy-sign*value*pane.scale
            major = value % 50 == 0
            size = 2.4 if major else 1.2
            if horizontal:
                self.canvas.line((place, inside.y1), (place, inside.y1+size), stroke=INK, width=.18)
                if major:
                    self.canvas.text(place, inside.y1+5.2, str(value).replace("-", "−"), anchor="middle", fill=MUTED)
            else:
                self.canvas.line((inside.x0, place), (inside.x0-size, place), stroke=INK, width=.18)
                if major:
                    self.canvas.text(inside.x0-3., place+1., str(value).replace("-", "−"), anchor="end", fill=MUTED)

    def frame(self, pane):
        self.canvas.rect(pane.area, fill="#ffffff", stroke=RULE, width=.25)


def diamond(canvas, x, y):
    canvas.path(track(((x-.8, y), (x, y-.8), (x+.8, y), (x, y+.8)), True), fill=CONFLICT)


def _corners(volume):
    box = g.bounds(volume)
    return box.lo_mm, box.hi_mm


def _runs(page, along, clear):
    """The middles of the longest stretches where a wire is on top, longest first."""
    edges = np.flatnonzero(np.diff(np.concatenate(([0], clear.astype(np.int8), [0]))))
    stretches = sorted(((along[b-1]-along[a], a, b) for a, b in zip(edges[::2], edges[1::2])), key=lambda r: (-r[0], r[1]))
    spots = []
    for size, a, b in stretches[:8]:
        if size < 1. and spots:
            break
        for part in ((.5,) if size < 25. else (.5, .25, .75)):
            spots.append(tuple(page[a+int((b-1-a)*part)]))
    return spots
