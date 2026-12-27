"""Try to prove an accepted layout wrong by sampling its wires (V-9).

Every position is rebuilt here from the input records with `model` and the standard library only. Nothing
is imported from the scene, geometry, router or validator modules, so a shared mistake cannot hide.
A sample that breaks a rule disproves a layout. Finding none proves nothing.
"""

from __future__ import annotations

from collections import defaultdict
from itertools import product
from math import ceil, cos, dist, floor, hypot, inf, pi, sin, sqrt
from typing import Iterator, NamedTuple

from heron_layout import model as m

COARSE_MM = 0.5
FINE_MM = 0.05
# Endpoints and tangents may carry rounding of this size (ARCHITECTURE section 3).
ROUNDING = 1e-6
HARD = frozenset({"body", "lug", "fastener", "flange", "board", "external_keepout"})
SOLID = HARD | {"mount_seat"}
ZERO = (0.0, 0.0, 0.0)
UP = (0.0, 0.0, 1.0)


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _offset(point, axis, mm):
    return tuple(x + mm * v for x, v in zip(point, axis))


def _basis(frame: m.FrameFacts) -> bool:
    return frame.origin_mm.value is not None and frame.basis.value is not None


class Frame(NamedTuple):
    origin: m.Vec3
    basis: tuple[m.Vec3, m.Vec3, m.Vec3]

    def world(self, p: m.Vec3) -> m.Vec3:
        return tuple(self.origin[i] + sum(p[k] * self.basis[k][i] for k in range(3)) for i in range(3))

    def turn(self, v: m.Vec3) -> m.Vec3:
        return tuple(sum(v[k] * self.basis[k][i] for k in range(3)) for i in range(3))

    def local(self, p: m.Vec3) -> m.Vec3:
        d = tuple(a - b for a, b in zip(p, self.origin))
        return tuple(sum(d[i] * axis[i] for i in range(3)) for axis in self.basis)

    def child(self, facts: m.FrameFacts) -> Frame:
        return Frame(self.world(facts.origin_mm.value), tuple(self.turn(axis) for axis in facts.basis.value))


WORLD = Frame((0.0, 0.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))


class Solid(NamedTuple):
    owner: m.ID
    id: m.ID
    kind: str
    terminal: m.ID | None
    frame: Frame
    shape: tuple
    nominal: tuple | None = None

    @property
    def key(self) -> str:
        return f"{self.owner}:{self.id}"

    def distance(self, p: m.Vec3) -> float:
        """Signed distance to this sampled shape, not to an enclosing box."""
        q = self.frame.local(p)
        if self.shape[0] == "box":
            _, lo, hi = self.shape
            out = [max(a - x, x - b) for a, x, b in zip(lo, q, hi)]
            return sqrt(sum(max(0.0, x) ** 2 for x in out)) if max(out) > 0.0 else max(out)
        _, a, b, radius = self.shape
        axis = tuple((y - x) / dist(a, b) for x, y in zip(a, b))
        d = tuple(y - x for x, y in zip(a, q))
        along = sum(x * y for x, y in zip(d, axis))
        out = (sqrt(max(0.0, sum(x * x for x in d) - along * along)) - radius, max(-along, along - dist(a, b)))
        return hypot(*(max(0.0, x) for x in out)) if max(out) > 0.0 else max(out)

    def box(self) -> tuple[m.Vec3, m.Vec3]:
        if self.shape[0] == "box":
            lo, hi = self.shape[1:]
        else:
            _, a, b, r = self.shape
            lo, hi = tuple(min(x, y) - r for x, y in zip(a, b)), tuple(max(x, y) + r for x, y in zip(a, b))
        corners = tuple(map(self.frame.world, product(*zip(lo, hi))))
        return tuple(map(min, *corners)), tuple(map(max, *corners))

    def extent(self, outward: m.Vec3, *, nominal=False) -> float:
        shape = (self.nominal or self.shape) if nominal else self.shape
        normal = tuple(_dot(outward, axis) for axis in self.frame.basis)
        if shape[0] == "box":
            extent = sum(max(x*l, x*h) for x, l, h in zip(normal, *shape[1:]))
        else:
            _, a, b, radius = shape
            unit = tuple((y-x)/dist(a, b) for x, y in zip(a, b))
            extent = max(_dot(normal, a), _dot(normal, b)) + radius * sqrt(max(0., 1.-_dot(normal, unit)**2))
        return extent + _dot(outward, self.frame.origin)

    def rear_of(self, point: m.Vec3, outward: m.Vec3) -> bool:
        return self.extent(outward, nominal=True) <= _dot(point, outward) + ROUNDING


class Wire(NamedTuple):
    id: m.ID
    radius: float
    pieces: tuple[m.Piece, ...]
    ends: tuple[m.TerminalRef, m.TerminalRef]
    span_index: int
    profile_id: m.ID


class Finding(NamedTuple):
    rule: str
    subject: str
    other: str
    amount_mm: float
    at: m.Vec3


class Coverage(NamedTuple):
    wires: tuple[tuple[m.ID, int], ...]
    parts: tuple[m.ID, ...]
    volumes: tuple[str, ...]
    rules: tuple[str, ...]
    coarse_mm: float
    fine_mm: float
    skipped: tuple[tuple[str, str, str], ...]


class Refutation(NamedTuple):
    findings: list[Finding]
    coverage: Coverage


def _shape(solid: m.SolidFacts, inflate: m.Vec3 = ZERO) -> tuple | None:
    if solid.tag == "box" and solid.lo_mm.value is not None and solid.hi_mm.value is not None:
        return "box", tuple(a - t for a, t in zip(solid.lo_mm.value, inflate)), tuple(b + t for b, t in zip(solid.hi_mm.value, inflate))
    if solid.tag == "cylinder":
        a, b, radius = solid.a_mm.value, solid.b_mm.value, solid.radius_mm.value
        if a is None or b is None or radius is None:
            return None
        # An inscribed circular enlargement lies inside the specified box Minkowski sum.
        axes = [i for i, (x, y) in enumerate(zip(a, b)) if x != y]
        if len(axes) == 1:
            i = axes[0]
            direction = 1 if b[i] > a[i] else -1
            a = tuple(x - direction * inflate[i] if j == i else x for j, x in enumerate(a))
            b = tuple(x + direction * inflate[i] if j == i else x for j, x in enumerate(b))
            radius += min(inflate[j] for j in range(3) if j != i)
        return "cylinder", a, b, radius
    return None


def _outer(wall: m.WallDef) -> float | None:
    known = wall.thickness_mm.value
    return known[1] if known is not None else wall.exterior_scenario_mm.value


class World:
    """All frames and solids of a layout, resolved from the records."""

    def __init__(self, inputs: m.Inputs, layout: m.Layout) -> None:
        self.inputs, self.layout = inputs, layout
        self.state = inputs.rules.assembly_states.value[0]
        self.frames: dict[m.ID, Frame | None] = {}
        self.outer_frames: dict[m.ID, Frame] = {}
        self.wall_of: dict[m.ID, m.WallDef] = {}
        self.skipped: set[tuple[str, str, str]] = set()
        self.rules: set[str] = set()
        self.volumes_used: set[str] = set()
        self.parts_used: set[str] = set()
        self.owners = sorted(set(inputs.schedule.instances) | set(layout.splices))
        self.selected: dict[m.ID, set[m.ID]] = defaultdict(set)
        self.landed: dict[m.ID, set[m.ID]] = defaultdict(set)
        for landing in inputs.schedule.landings.values():
            if choice := _expected(self, landing):
                ref = m.TerminalRef(*choice)
                self.selected[ref.instance_id].update(_option(self, ref).occupied_volume_ids)
        for cid, conductor in inputs.schedule.conductors.items():
            for key in (conductor.a_landing_id, conductor.b_landing_id):
                if choice := _expected(self, inputs.schedule.landings[key]):
                    self.landed[choice[0]].add(cid)
        for route in layout.routes.values():
            for span in route.spans:
                for ref in (span.a, span.b):
                    if ref.instance_id in layout.splices:
                        self.selected[ref.instance_id].update(_option(self, ref).occupied_volume_ids)
                        self.landed[ref.instance_id].add(route.conductor_id)
        for wall in inputs.enclosure.walls.values():
            interval = wall.thickness_mm.value
            if interval is None:
                self.skip("wall", wall.id, f"thickness unknown; zero_wall_reach inside, exterior_scenario={_outer(wall)} mm outside")
            elif interval[0] != interval[1]:
                self.skip("wall", wall.id, "thickness interval; only maximum depth sampled")
        self.solids = [s for id in self.owners for s in self._volumes(id)]
        self.solids.extend(self._worn())
        self.by_key = {(s.owner, s.id): s for s in self.solids}
        self.enclosures = {id for id, part in inputs.schedule.instances.items() if part.role == "enclosure"}

    def skip(self, kind: str, key: str, reason: str) -> None:
        self.skipped.add((kind, key, reason))

    def _part(self, id: m.ID) -> m.PartDef:
        splice = self.layout.splices.get(id)
        return self.inputs.parts[splice.part_id if splice else self.inputs.schedule.instances[id].part_id.value]

    def _mount(self, key: m.ID) -> Frame | None:
        owner, _, mount = key.partition(":")
        definitions = self._part(owner).mounts if mount else self.inputs.enclosure.fixed_mounts
        facts = next(x.frame for x in definitions if x.id == (mount or key))
        if not _basis(facts):
            return None
        base = self.local_frame(owner, facts.origin_mm.value[2]) if mount else WORLD
        return base.child(facts) if base is not None else None

    def frame(self, id: m.ID) -> Frame | None:
        if id not in self.frames:
            self.frames[id] = self._resolve(id)
        return self.frames[id]

    def _resolve(self, id: m.ID) -> Frame | None:
        if splice := self.layout.splices.get(id):
            return Frame(splice.origin_mm, splice.basis)
        enclosure, pose = self.inputs.enclosure, self.layout.placement.poses.get(id)
        if pose is None:
            hand_off = enclosure.hand_offs.get(id)
            if hand_off is not None:
                if hand_off.position_mm.value is None:
                    self.skip("part", id, "hand-off position unknown")
                    return None
                gland = hand_off.reserve_id.partition(":")[0]
                self.frame(gland)
                wall = self.wall_of.get(gland)
                return Frame(hand_off.position_mm.value, wall.inner_surface.basis.value) if wall and _basis(wall.inner_surface) else None
            fixed = enclosure.fixed_poses.get(id)
            if fixed is None:
                return WORLD if not self.inputs.schedule.instances[id].mount_ids.value else None
            if fixed.frame.origin_mm.value is None or fixed.frame.basis.value is None:
                return None
            base = WORLD if fixed.space != "worn" else WORLD.child(enclosure.worn_frames[self.layout.placement.up_side])
            return base.child(fixed.frame)
        mount = self._mount(pose.mount_id)
        if mount is None:
            return None
        wall = self._wall(pose.mount_id)
        if wall is not None:
            self.wall_of[id] = wall
        rule = self.inputs.rules.penetrations.get(id)
        c, s = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))[pose.turn % 4]
        u, v, w = mount.basis
        frame = Frame(mount.world((pose.u_mm, pose.v_mm, 0.)),
                      (tuple(c * a + s * b for a, b in zip(u, v)), tuple(c * b - s * a for a, b in zip(u, v)), w))
        if rule is not None and wall is not None:
            depth = _outer(wall)
            if depth is not None:
                self.outer_frames[id] = Frame(_offset(frame.origin, w, -depth), frame.basis)
            if rule.bearing_face.value == "outer" and wall.thickness_mm.value is not None:
                return self.outer_frames[id]
        return frame

    def local_frame(self, id: str, w: float) -> Frame | None:
        frame = self.frame(id)
        rule = self.inputs.rules.penetrations.get(id)
        if w < 0. and id in self.wall_of and rule is not None and rule.bearing_face.value == "outer":
            return self.outer_frames.get(id)
        return frame

    def _wall(self, mount: m.ID) -> m.WallDef | None:
        return next((w for w in self.inputs.enclosure.walls.values() if w.mount_id == mount), None)

    def _volumes(self, id: m.ID) -> Iterator[Solid]:
        part, frame = self._part(id), self.frame(id)
        if frame is None:
            if id not in self.inputs.enclosure.hand_offs or self.inputs.enclosure.hand_offs[id].position_mm.value is not None:
                self.skip("part", id, "pose unknown")
            return
        inst = self.inputs.schedule.instances.get(id)
        shells = {v: wall for wall in self.inputs.enclosure.walls.values() for v in wall.shell_volume_ids.value} if inst and inst.role == "enclosure" else {}
        controlled = {v for t in part.terminals for o in t.options for v in o.occupied_volume_ids}
        wall = self.wall_of.get(id)
        for v in part.volumes:
            key = f"{id}:{v.id}"
            if self.state not in (v.states.value or ()) and v.kind not in {"reserve", "hot_zone"}:
                self.skip("volume", key, "inactive in installed assembly")
                continue
            if v.id in controlled and v.id not in self.selected[id]:
                self.skip("volume", key, "exit option not selected")
                continue
            spread = (v.inflate_mm or part.tolerance_mm).value if v.kind in HARD else ZERO
            nominal = _shape(v.solid)
            if nominal is None:
                self.skip("volume", key, "unknown or unsupported solid (only boxes and cylinders sampled)")
                continue
            if spread is None:
                self.skip("volume", key, "tolerance unknown; nominal shape only")
            shape, place = _shape(v.solid, spread or ZERO), frame
            if v.id in shells:
                shell = shells[v.id]
                depth = _outer(shell)
                if depth is None or not _basis(shell.inner_surface) or nominal[0] != "box":
                    self.skip("volume", key, "wall shell geometry unknown")
                    continue
                place = WORLD.child(shell.inner_surface)
                lo, hi = nominal[1:]
                shape = nominal = ("box", (*lo[:2], -depth), (*hi[:2], 0.0))
            elif wall is not None and id in self.inputs.rules.penetrations:
                rule = self.inputs.rules.penetrations[id]
                if v.kind in {"cutout", "portal"} and nominal[0] == "cylinder" and _outer(wall) is not None:
                    _, a, b, r = nominal
                    if a[:2] == b[:2]:
                        inner = WORLD.child(wall.inner_surface)
                        shift = inner.local(frame.origin)[2]
                        low = min(a[2], b[2], -_outer(wall) - shift)
                        high = max(a[2], b[2], -shift)
                        shape = nominal = ("cylinder", (*a[:2], low), (*b[:2], high), r)
                else:
                    w = min(nominal[1][2], nominal[2][2])
                    if w < 0. and wall.thickness_mm.value is None and max(nominal[1][2], nominal[2][2]) <= 0.:
                        if rule.bearing_face.value == "outer" or v.kind == "reserve":
                            place = self.outer_frames.get(id)
                    elif v.kind == "reserve" and any(s.clear_to == "exterior" and v.id in s.reserve_ids for s in part.services):
                        place = self.outer_frames.get(id)
            if place is None:
                self.skip("volume", key, "outer face unknown")
                continue
            yield Solid(id, v.id, v.kind, v.owner_terminal, place, shape, nominal)

    def _worn(self) -> Iterator[Solid]:
        enclosure = self.inputs.enclosure
        for volume in sorted(enclosure.worn_keepouts, key=lambda v: v.id):
            key = volume.id
            if volume.solid is None or volume.frame is None or not _basis(volume.frame):
                self.skip("volume", key, "worn reserve or obstacle not modelled")
                continue
            shape = _shape(volume.solid)
            if shape is None:
                self.skip("volume", key, "worn solid unknown or unsupported")
                continue
            if volume.owner_id in self.inputs.rules.penetrations:
                self.frame(volume.owner_id)
                frame = self.outer_frames.get(volume.owner_id)
            else:
                worn = enclosure.worn_frames[self.layout.placement.up_side]
                frame = WORLD.child(worn) if _basis(worn) else None
            if frame is None:
                self.skip("volume", key, "worn frame unknown")
                continue
            yield Solid(volume.owner_id, key.removeprefix(f"{volume.owner_id}:"), volume.kind, None, frame.child(volume.frame), shape)


def _length(piece: m.Piece) -> float:
    return dist(piece.a_mm, piece.b_mm) if piece.tag == "line" else piece.radius_mm * abs(piece.sweep_rad)


def _point(piece: m.Piece, t: float) -> m.Vec3:
    if piece.tag == "line":
        return tuple(a + (b - a) * t for a, b in zip(piece.a_mm, piece.b_mm))
    c, s = cos(piece.sweep_rad * t), sin(piece.sweep_rad * t)
    return tuple(o + piece.radius_mm * (c * a + s * b) for o, a, b in zip(piece.centre_mm, piece.radial0, piece.tangent0))


def _tangent(piece: m.Piece, t: float) -> m.Vec3:
    if piece.tag == "line":
        return tuple((b - a) / _length(piece) for a, b in zip(piece.a_mm, piece.b_mm))
    angle, sign = piece.sweep_rad * t, 1.0 if piece.sweep_rad > 0.0 else -1.0
    return tuple(sign * (cos(angle) * b - sin(angle) * a) for a, b in zip(piece.radial0, piece.tangent0))


def _steps(piece: m.Piece, step: float, lo: float = 0.0, hi: float = 1.0) -> Iterator[float]:
    n = max(1, int(_length(piece) * (hi - lo) / step) + 1)
    return (lo + (hi - lo) * i / n for i in range(n + 1))


def _expected(world: World, landing: m.LandingDef) -> tuple[m.ID, m.ID, m.ID, int] | None:
    """The terminal that schedule and placement give this end, or None if the two contradict each other."""
    chosen = world.layout.placement.assignments.get(landing.id)
    if chosen not in (landing.choices.value or ()):
        return None
    for branch in world.inputs.schedule.branches.values():
        if (branch.fuse_instance_id, branch.load_node_id) == (landing.instance_id, landing.node_id):
            # Behind its own fuse: the terminal's node must be the output side of the pair the branch was given.
            terminal = next(t for t in world._part(landing.instance_id).terminals if t.id == chosen.terminal_id)
            if terminal.electrical_node != world.layout.placement.branch_pairs[branch.id][1]:
                return None
    return landing.instance_id, chosen.terminal_id, chosen.exit_option_id, chosen.slot


def _around(piece: m.Piece, t: float) -> tuple[float, float]:
    reach = COARSE_MM / max(_length(piece), COARSE_MM)
    return max(0.0, t - reach), min(1.0, t + reach)


def wires(world: World) -> list[Wire]:
    result = []
    for id in sorted(world.inputs.schedule.conductors):
        route = world.layout.routes.get(id)
        if route is None:
            world.skip("wire", id, "route absent")
            continue
        for index, span in enumerate(route.spans):
            profile = world.inputs.wire_profiles[span.profile_id]
            if profile.od_mm.value is None or profile.od_tolerance_mm.value is None or not span.pieces:
                world.skip("span", f"{id}/{index}", "wire diameter, tolerance or path unknown")
                continue
            radius = (profile.od_mm.value + profile.od_tolerance_mm.value) / 2
            result.append(Wire(id, radius, span.pieces, (span.a, span.b), index, span.profile_id))
    return result


def _option(world: World, ref: m.TerminalRef) -> m.ExitOption:
    terminal = next(t for t in world._part(ref.instance_id).terminals if t.id == ref.terminal_id)
    return next(o for o in terminal.options if o.id == ref.option_id and o.slot == ref.slot)


def _end(world: World, ref: m.TerminalRef):
    option = _option(world, ref)
    local, axis = option.wire_exit_mm.value, option.outward_axis.value
    if local is not None and axis is not None and (frame := world.local_frame(ref.instance_id, local[2])) is not None:
        return frame.world(local), frame.turn(axis)
    return None


def _barrel_end(world: World, ref: m.TerminalRef, option_end):
    barrels = [s for s in world.solids if s.owner == ref.instance_id and s.kind == "body"
               and s.nominal and s.nominal[0] == "cylinder"]
    if len(barrels) != 1:
        world.skip("end",f"{ref.instance_id}:{ref.terminal_id}","no single cylindrical barrel; checked declared terminal only")
        return option_end
    barrel, = barrels
    _, a,b,_ = barrel.nominal
    a,b = barrel.frame.world(a),barrel.frame.world(b)
    if dist(option_end[0],b) < dist(option_end[0],a):
        a,b = b,a
    world.volumes_used.add(barrel.key)
    return a,tuple((x-y)/dist(a,b) for x,y in zip(a,b))


def shapes(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    """Check continuity within each span; a splice intentionally separates two spans."""
    multiple = world.inputs.rules.limits["bend_od_multiple"].value
    surplus = world.inputs.rules.limits["straight_surplus_mm"].value
    max_turn = world.inputs.rules.limits["max_turn_rad"].value
    world.rules.update(("landings", "span ends and tangents", "splice barrel ends", "joints", "bend and terminal straight"))
    for wire in all_wires:
        conductor = world.inputs.schedule.conductors[wire.id]
        route = world.layout.routes[wire.id]
        refs = ((wire.ends[0], wire.pieces[0], 0., 1., conductor.a_landing_id if wire.span_index == 0 else None),
                (wire.ends[1], wire.pieces[-1], 1., -1., conductor.b_landing_id if wire.span_index == len(route.spans)-1 else None))
        for ref, piece, t, sign, landing_id in refs:
            point = _point(piece, t)
            if landing_id is not None:
                landing = world.inputs.schedule.landings[landing_id]
                if (ref.instance_id, ref.terminal_id, ref.option_id, ref.slot) != _expected(world, landing):
                    yield Finding("landing", wire.id, landing.instance_id, inf, point)
            if (end := _end(world, ref)) is None:
                world.skip("end", f"{wire.id}/{wire.span_index}:{ref.instance_id}", "terminal geometry or pose unknown")
                continue
            world.parts_used.add(ref.instance_id)
            away = tuple(sign * x for x in _tangent(piece, t))
            splice = ref.instance_id in world.layout.splices
            if splice:
                end = _barrel_end(world,ref,end)
            offset, angle = dist(point, end[0]), dist(away, end[1])
            if offset > ROUNDING or angle > ROUNDING:
                yield Finding("splice-end" if splice else "end", wire.id, ref.instance_id, offset if offset > ROUNDING else angle, point)
            option = _option(world, ref)
            if surplus is not None and option.required_straight_mm.value is not None:
                if piece.tag != "line" or _length(piece) < option.required_straight_mm.value + surplus - ROUNDING:
                    yield Finding("straight", wire.id, ref.instance_id, _length(piece), point)
            else:
                world.skip("end", f"{wire.id}/{wire.span_index}:{ref.instance_id}", "required straight unknown")
        for a, b in zip(wire.pieces, wire.pieces[1:]):
            miss = dist(_point(a, 1.0), _point(b, 0.0)) + dist(_tangent(a, 1.0), _tangent(b, 0.0))
            if miss > ROUNDING:
                yield Finding("joint", wire.id, wire.id, miss, _point(a, 1.0))
        for piece in wire.pieces:
            if piece.tag == "arc" and (multiple is not None and piece.radius_mm < multiple * 2 * wire.radius - ROUNDING
                                      or max_turn is not None and abs(piece.sweep_rad) > max_turn + ROUNDING):
                yield Finding("bend", wire.id, wire.id, piece.radius_mm, _point(piece, 0.5))
    for sid, splice in sorted(world.layout.splices.items()):
        route = world.layout.routes.get(splice.conductor_id)
        if route is None or sid not in route.splice_ids:
            yield Finding("splice-link",splice.conductor_id,sid,inf,splice.origin_mm)
    for id, route in sorted(world.layout.routes.items()):
        placed = tuple(x for x in route.splice_ids if x in world.layout.splices and world.layout.splices[x].conductor_id == id)
        joints = tuple((a.b, b.a) for a, b in zip(route.spans, route.spans[1:]))
        if (placed != route.splice_ids or len(set(placed)) != len(placed)
            or placed != tuple(a.instance_id for a, _ in joints)
            or any(a.instance_id != b.instance_id or a.terminal_id == b.terminal_id for a, b in joints)):
            yield Finding("splice-link", id, ",".join(route.splice_ids), inf, ZERO)


def _passages(world: World, wire: Wire) -> list[tuple[m.ID, Solid]]:
    via = world.inputs.schedule.conductors[wire.id].via.value
    ways = [world.inputs.rules.waypoints[k] for k in via]
    return [(w.mount_instance_id, portal) for w in ways if w.portal_id is not None
            and (portal := world.by_key.get((w.mount_instance_id, w.portal_id))) is not None and portal.kind == "portal"]


def _above(world: World, id: str) -> Iterator[str]:
    while (pose := world.layout.placement.poses.get(id)) is not None and ":" in pose.mount_id:
        id = pose.mount_id.partition(":")[0]
        yield id


def _assemblies(world: World) -> dict[str, set[str]]:
    positions = world.layout.placement.poses
    scheduled = world.inputs.schedule.instances
    dt_parts = world.inputs.schedule.dt_assemblies

    def seated(id, parent):
        pose = positions.get(id)
        return (pose is not None and pose.mount_id in (scheduled[id].mount_ids.value or ())
                and pose.mount_id.startswith(f"{parent}:") and pose.u_mm == pose.v_mm == pose.turn == 0.)

    groups: dict[str, set[str]] = defaultdict(set)
    for housing, dt in dt_parts.items():
        pose = positions.get(housing)
        parent = pose.mount_id.partition(":")[0] if pose else None
        root = parent if parent in dt_parts and seated(housing,parent) else housing
        groups[root].add(housing)
        for f in (dt.wedge_instance_id, *dt.contacts_by_cavity.values(), *dt.plugs_by_cavity.values()):
            if f.value is not None and seated(f.value,housing):
                groups[root].add(f.value)
    protection = world.inputs.rules.protection
    fuse, holder = protection.main_fuse_instance_id, protection.main_holder_instance_id
    if seated(fuse,holder):
        groups[holder].update((holder,fuse))
    return {member: group for group in groups.values() for member in group}


def _zones(world: World) -> tuple[dict[str, set[m.ID]], set[str]]:
    """Installed wire restrictions for declared reserves and lanes; permissions name exact wires."""
    zones: dict[str, set[m.ID]] = defaultdict(set)
    nuts = set()
    bundles: dict[str, list[m.BundleDef]] = defaultdict(list)
    assemblies = _assemblies(world)
    roles = world.inputs.schedule.instances
    for bundle in world.inputs.rules.bundles.values():
        bundles[bundle.mount_instance_id].append(bundle)
        for local in bundle.local_lane_volume_ids:
            key, members = f"{bundle.mount_instance_id}:{local}", set(bundle.member_ids.value or ())
            zones[key]
            if bundle.sleeve_od_mm is not None or any(b.mount_instance_id == bundle.mount_instance_id
                    and b.sleeve_od_mm is not None and members <= set(b.member_ids.value or ()) for b in world.inputs.rules.bundles.values()):
                zones[key].update(members)
    for id in world.owners:
        gland = id if id in bundles else next((p for p in _above(world, id) if p in bundles), None)
        members = {w for b in bundles.get(gland, ()) for w in b.member_ids.value or ()}
        kin = set(assemblies.get(id, ()))
        for housing, group in assemblies.items():
            if id in _above(world, housing):
                kin.update(group)
        accessible = members | {w for k in kin for w in world.landed[k]}
        penetration = world.inputs.rules.penetrations.get(id)
        for service in world._part(id).services:
            guests = accessible
            if service.kind == "tool":
                guests = set()
                if (penetration and service.target_id == penetration.cutout_id
                    and penetration.interface.value in {"pg16", "usb_cap"}):
                    nuts.update(f"{id}:{r}" for r in service.reserve_ids)
                if roles.get(id) and roles[id].role == "mount_rail" and service.clear_to == "datum":
                    guests = {w for owner, landed in world.landed.items() if id in _above(world, owner) for w in landed}
            elif service.kind in {"nano_unplug", "usb_access"}:
                guests = accessible | world.landed[id]
            for reserve in service.reserve_ids:
                zones[f"{id}:{reserve}"].update(guests)
                if (id, reserve) not in world.by_key:
                    world.skip("reserve", f"{id}:{reserve}", "service space not modelled or not resolved")
        for v in world._part(id).volumes:
            if v.kind == "bundle_lane" and not (penetration and penetration.interface.value == "pg16"):
                zones[f"{id}:{v.id}"].update(world.landed[id])
    for loop in world.inputs.rules.loops.values():
        zones[f"{loop.gland_id}:{loop.reserve_id}"].update(loop.members.value or ())
    plan = world.inputs.rules.thermal
    for key in plan.required_reserve_ids.value or ():
        zones[key]
    return zones, nuts


def obstacles(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    """Every wire against every solid and every space that has to stay free."""
    zones, nuts = _zones(world)
    tested = [(s, *s.box()) for s in world.solids if s.kind in SOLID or s.key in zones]
    world.rules.update(("wire against installed bodies, splices, seats and scheduled zones",
                        "K18(d)/K20 gland nut and relief lanes", "K29(h-i) exact terminal and own lane passage"))
    worst: dict[tuple[str, str], Finding] = {}
    for wire in all_wires:
        passages = _passages(world, wire)
        world.volumes_used.update(p.key for _, p in passages)
        terminals = world.inputs.schedule.dt_assemblies
        terminal_straights = []
        for index, ref, at, direction in ((0, wire.ends[0], 0., 1.), (len(wire.pieces)-1, wire.ends[1], 1., -1.)):
            piece = wire.pieces[index]
            end = _end(world, ref)
            if not end or piece.tag != "line":
                continue
            point, outward = end
            if dist(_point(piece, at), point) > ROUNDING or dist(tuple(direction*v for v in _tangent(piece, at)), outward) > ROUNDING:
                continue
            dt = terminals.get(ref.instance_id)
            contact = dt.contacts_by_cavity.get(ref.terminal_id) if dt else None
            terminal_straights.append((index, ref.instance_id, contact.value if contact else None, point, outward))
        bores = {}
        for gland, portal in passages:
            _, a, b, _ = portal.shape
            axis = portal.frame.turn(tuple((y-x)/dist(a, b) for x, y in zip(a, b)))
            if any(wire.id in (bundle.member_ids.value or ()) for bundle in world.inputs.rules.bundles.values() if bundle.mount_instance_id == gland):
                bores[gland] = {i for i, piece in enumerate(wire.pieces) if piece.tag == "line"
                    and abs(_dot(axis, _tangent(piece, 0.))) >= 1.-ROUNDING
                    and any(_through(portal, _point(piece, t), wire.radius) for t in _steps(piece, COARSE_MM))}

        for index, piece in enumerate(wire.pieces):
            samples = [(t, _point(piece, t)) for t in _steps(piece, COARSE_MM)]
            points = [p for _, p in samples]
            low, high = tuple(map(min, *points)), tuple(map(max, *points))
            for solid, lo, hi in tested:
                if _apart(low, high, lo, hi, wire.radius + COARSE_MM) or wire.id in zones.get(solid.key, ()):
                    continue
                if any(j == index and solid.owner in (owner, contact)
                       and (solid.rear_of(point, axis) or solid.key in nuts and owner == solid.owner
                            and world.inputs.rules.penetrations[owner].interface.value == "usb_cap")
                       for j, owner, contact, point, axis in terminal_straights):
                    continue
                if solid.key in nuts and index in bores.get(solid.owner, ()):
                    continue
                openings = [p for gland, p in passages if solid.owner == gland or solid.owner in world.enclosures
                            and gland in world.wall_of and solid.id in world.wall_of[gland].shell_volume_ids.value]
                world.volumes_used.add(solid.key)
                hit, witness = inf, low
                for t, p in samples:
                    if solid.distance(p) >= wire.radius + COARSE_MM:
                        continue
                    for f in _steps(piece, FINE_MM, *_around(piece, t)):
                        q = _point(piece, f)
                        gap = solid.distance(q) - wire.radius
                        if gap < min(hit, -ROUNDING) and not any(_through(portal, q, wire.radius) for portal in openings):
                            hit, witness = gap, q
                pair = wire.id, solid.key
                if hit < inf and (pair not in worst or hit < worst[pair].amount_mm):
                    worst[pair] = Finding("obstacle", *pair, hit, witness)
    yield from worst.values()


def _apart(lo, hi, other_lo, other_hi, limit=0.):
    return any(a-limit > d or b+limit < c for a, b, c, d in zip(lo, hi, other_lo, other_hi))


def _through(portal: Solid, p: m.Vec3, radius: float) -> bool:
    """The wire's round section at p lies in the bore, between the bore's two ends."""
    _, a, b, bore = portal.shape
    q, axis = portal.frame.local(p), tuple((y - x) / dist(a, b) for x, y in zip(a, b))
    d = tuple(y - x for x, y in zip(a, q))
    along = sum(x * y for x, y in zip(d, axis))
    return -ROUNDING <= along <= dist(a, b) + ROUNDING and sqrt(max(0.0, sum(x * x for x in d) - along * along)) + radius <= bore + ROUNDING


def gaps(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    """Every pair of wires, and every wire against its own far parts, at full diameter, wherever they come close."""
    if not all_wires:
        return
    gap = world.inputs.rules.limits["wire_gap_mm"].value
    multiple = world.inputs.rules.limits["bend_od_multiple"].value
    if gap is None or multiple is None:
        world.skip("rule", "wire gap", "gap or local bend limit unknown")
        return
    world.rules.add("wire gap, including folded portions and common lane exception")
    lanes = []
    for bundle in world.inputs.rules.bundles.values():
        members = set(bundle.member_ids.value or ())
        solids = [lane for v in bundle.local_lane_volume_ids if (lane := world.by_key.get((bundle.mount_instance_id, v))) is not None]
        world.volumes_used.update(lane.key for lane in solids)
        lanes.append((members, solids))
    cell = 2 * max(w.radius for w in all_wires) + gap + COARSE_MM
    grid: dict[tuple[int, int, int], list] = defaultdict(list)
    last: dict[str, tuple[float, m.Vec3]] = {}
    for n, wire in enumerate(all_wires):
        previous = last.get(wire.id)
        station = 0.0 if previous is None else previous[0] + dist(previous[1], _point(wire.pieces[0], 0.))
        for piece in wire.pieces:
            length = _length(piece)
            for t in _steps(piece, COARSE_MM):
                p = _point(piece, t)
                grid[tuple(floor(x / cell) for x in p)].append((n, piece, t, p, station + t * length))
            station += length
        last[wire.id] = station, _point(wire.pieces[-1], 1.)
    near = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)]
    worst: dict[tuple[str, str], Finding] = {}
    for (x, y, z), points in grid.items():
        around = [q for i, j, k in near for q in grid.get((x + i, y + j, z + k), ())]
        for n, piece, t, p, here in points:
            for other, second, s, q, there in around:
                a, b = all_wires[n], all_wires[other]
                # Closer along the wire than half a turn at the smallest bend, two points of one wire are neighbours.
                if other < n or a.id == b.id and there - here < pi * multiple * 2 * max(a.radius, b.radius):
                    continue
                need = a.radius + b.radius + gap
                key = a.id, b.id
                threshold = min(-ROUNDING, worst[key].amount_mm if key in worst else 0.)
                if dist(p, q) >= need + threshold + COARSE_MM:
                    continue
                common = [solids for members, solids in lanes if a.id != b.id and a.id in members and b.id in members]
                def refine(seg, t):
                    for f in _steps(seg, FINE_MM, *_around(seg, t)):
                        point = _point(seg, f)
                        yield point, sum(1 << i for i, solids in enumerate(common) if any(s.distance(point) <= ROUNDING for s in solids))
                mine, theirs = list(refine(piece, t)), list(refine(second, s))
                for u, first in mine:
                    for v, second_lane in theirs:
                        short = dist(u, v) - (need - gap if first & second_lane else need)
                        if short < threshold:
                            threshold = short
                            worst[key] = Finding("gap", *key, short, u)
    yield from worst.values()


def unfused(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    """Length of battery + wire inside the box before the main fuse, up to the holder's own contact."""
    rules = world.inputs.rules
    holder = rules.protection.main_holder_instance_id
    for wire in all_wires:
        if world.inputs.schedule.conductors[wire.id].role.value != "battery_positive" or holder not in {r.instance_id for r in wire.ends}:
            continue
        passages = _passages(world, wire)
        ref = next(r for r in wire.ends if r.instance_id == holder)
        depth = rules.limits["inner_wall_datum_allowance_mm"].value
        limit = rules.limits["unfused_battery_plus_mm"].value
        stock = _option(world, ref).pre_exit_path_mm.value
        if not passages or passages[0][0] not in world.wall_of or depth is None or limit is None or stock is None:
            world.skip("rule", f"unfused:{wire.id}", "inner wall or path allowance unknown")
            continue
        wall = WORLD.child(world.wall_of[passages[0][0]].inner_surface)
        world.rules.add("K16 unfused length to main holder")
        # Count only intervals with both endpoints at least half a sample width inside.
        # A position on an interval is at most half its arclength from one of its endpoints.
        inside = stock + depth
        estimate = inside
        for span in (s for s in all_wires if s.id == wire.id):
            for piece in span.pieces:
                n = max(1, ceil(_length(piece) / FINE_MM))
                step = _length(piece) / n
                for i in range(n):
                    w = wall.local(_point(piece, (i+0.5)/n))[2]
                    if w >= 0.:
                        estimate += step
                    if w >= step/2:
                        inside += step
        if inside > limit:
            yield Finding("unfused", wire.id, holder, estimate, _point(wire.pieces[0], 0.0))


def lead_stock(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    world.rules.add("K30/K34 factory span profile, endpoint admission and length plus stock")
    world.skip("rule", "K34 fuse/ampacity", "electrical protection of direct factory leads not sampled")
    for wire in all_wires:
        for ref in wire.ends:
            lead = world._part(ref.instance_id).lead_specs.get(ref.terminal_id)
            if lead is None:
                continue
            where = _point(wire.pieces[0], 0.)
            if lead.profile_id.value is None:
                world.skip("span", f"{wire.id}/{wire.span_index}", "factory lead profile unknown")
            elif wire.profile_id != lead.profile_id.value:
                yield Finding("lead-profile", wire.id, ref.instance_id, inf, where)
            other = wire.ends[1] if wire.ends[0] == ref else wire.ends[0]
            allowed = _option(world, other).allowed_profiles.value
            if allowed is not None and wire.profile_id not in allowed:
                yield Finding("lead-profile", wire.id, other.instance_id, inf, where)
            stock = [_option(world, end).on_stock_mm.value for end in wire.ends]
            if any(e.instance_id in world.wall_of and e.instance_id in world.inputs.rules.penetrations for e in wire.ends):
                stock.append(world.inputs.rules.limits["inner_wall_datum_allowance_mm"].value)
            required = sum(_length(p) for p in wire.pieces) + sum(x for x in stock if x is not None)
            available = lead.available_mm.value
            if available is not None and required > available + ROUNDING:
                yield Finding("lead-length", wire.id, ref.instance_id, required - available, where)
            elif available is None or None in stock:
                world.skip("span", f"{wire.id}/{wire.span_index}", "factory lead length, termination stock or wall allowance unknown")
            elif lead.trim_policy.value == "retain" and available - required > ROUNDING:
                world.skip("span", f"{wire.id}/{wire.span_index}", f"surplus of {available-required:.6g} mm to fold; stowage not checked")


def _grid(lo, hi, step):
    def stations(a, b):
        n = max(1, ceil((b-a)/step))
        return (a+(b-a)*i/n for i in range(n+1))
    return product(*(stations(a,b) for a,b in zip(lo,hi)))


def _intrusion(first: Solid, second: Solid, aabb, *, touching=False):
    """Look for a point in both actual shapes in the intersection of their broad bounds."""
    lo,hi = aabb
    centre = tuple((a+b)/2 for a,b in zip(lo,hi))
    if first.distance(centre) <= 0. and (gap := second.distance(centre)) < -ROUNDING:
        return gap,centre
    world_boxes = all(s.shape[0] == "box" and all(max(map(abs,a)) >= 1.-ROUNDING for a in s.frame.basis)
                      for s in (first,second))
    if world_boxes and not touching:
        return None
    for p in _grid(lo,hi,COARSE_MM):
        if first.distance(p) <= 0.:
            gap = second.distance(p)
            if gap < -ROUNDING or touching and gap <= 0.:
                return gap,p
    return None


def splice_bodies(world: World) -> Iterator[Finding]:
    if not world.layout.splices:
        return
    world.rules.add("R33 splice barrel against other bodies and seats")
    candidates = [(s,*s.box()) for s in world.solids if s.kind in SOLID]
    for barrel, lo, hi in candidates:
        if barrel.owner not in world.layout.splices or barrel.kind != "body":
            continue
        world.volumes_used.add(barrel.key)
        for other, a, b in candidates:
            if other.owner == barrel.owner or (other.owner in world.layout.splices and other.key < barrel.key):
                continue
            # Loose splice against an enclosure seat: nominal geometry, no tolerance penalty.
            seat = other.kind == "mount_seat" and other.owner in world.enclosures
            body, target = (tuple(s._replace(shape=s.nominal or s.shape) for s in (barrel, other)) if seat else (barrel,other))
            if seat:
                l,h = body.box()
                a,b = target.box()
            else:
                l,h = lo,hi
            if _apart(l,h,a,b):
                continue
            world.volumes_used.add(other.key)
            if hit := _intrusion(body,target,(tuple(map(max,l,a)),tuple(map(min,h,b))),touching=seat):
                yield Finding("splice-solid", barrel.key, target.key, *hit)


def _box_corners(solid: Solid) -> tuple[m.Vec3, ...]:
    return tuple(map(solid.frame.world, product(*zip(*solid.shape[1:]))))


def thermal_fit(world: World) -> Iterator[Finding]:
    plan = world.inputs.rules.thermal
    required = plan.required_reserve_ids.value or ()
    for key in required:
        owner, _, local = key.partition(":")
        target = world.by_key.get((owner,local))
        if target is None:
            world.skip("reserve", key, "required thermal space not modelled")
            continue
        guests = set((plan.reserve_occupant_ids.get(key).value or ()) if key in plan.reserve_occupant_ids else ())
        world.volumes_used.add(key)
        # The parts share their supporting plane; checking nominal intrusion cannot invent a tolerance conflict.
        for body in world.solids:
            if body.kind not in {"body","flange","board"} or body.owner in guests | {owner}:
                continue
            if _apart(*body.box(),*target.box()):
                continue
            world.volumes_used.add(body.key)
            nominal = body._replace(shape=body.nominal or body.shape)
            if nominal.shape[0] == target.shape[0] == "box":
                # Take a witness from the intersection of face-aligned boxes where possible.
                aligned = all(any(abs(_dot(a,b)) >= 1.-ROUNDING for b in target.frame.basis) for a in nominal.frame.basis)
                if aligned:
                    a,b = nominal.box()
                    c,d = target.box()
                    point = tuple((max(l,x)+min(h,y))/2 for l,h,x,y in zip(a,b,c,d))
                    gap = target.distance(point)
                    if gap < -ROUNDING and nominal.distance(point) < -ROUNDING:
                        yield Finding("thermal-reserve", key, body.key, gap, point)
                    continue
            world.skip("pair", f"{key}/{body.key}", "only face-aligned box intrusion sampled for thermal reserves")
        if local != "fan-inlet":
            continue
        world.rules.add("R27/K31 nominal thermal reserve occupancy, fan inlet containment and flow axis")
        required_fans = [id for id in plan.required_instance_ids.value or () if world.inputs.schedule.instances[id].role == "fan"]
        for fan in required_fans:
            bodies = [s for s in world.solids if s.owner == fan and s.kind == "body"]
            for body in bodies:
                nominal = body._replace(shape=body.nominal or body.shape)
                if nominal.shape[0] != "box" or target.shape[0] != "box":
                    world.skip("pair", f"{key}/{body.key}", "fan containment needs a box body and inlet")
                    continue
                world.volumes_used.add(body.key)
                point = max(_box_corners(nominal), key=target.distance)
                if (over := target.distance(point)) > ROUNDING:
                    yield Finding("fan-inlet", fan, key, over, point)
            fin = next((x.local_axis.value for x in plan.orientation_checks
                        if x.instance_id == owner and x.worn_relation.value == "collinear"), None)
            flow = next((x.local_axis.value for x in plan.orientation_checks if x.instance_id == fan), None)
            f, c = world.frame(fan), world.frame(owner)
            if fin is None or flow is None or f is None or c is None:
                world.skip("rule", f"K31:{fan}", "fan or converter axis unknown")
                continue
            world_flow = f.turn(flow)
            along = _dot(world_flow,c.turn(fin))
            toward = _dot(world_flow,tuple(x-y for x,y in zip(c.origin,f.origin)))
            if abs(along) < 1.-ROUNDING or toward <= 0.:
                yield Finding("fan-axis", fan, owner, toward, f.origin)


def tools(world: World) -> Iterator[Finding]:
    cells = [_shape(v.solid) for v in world.inputs.enclosure.base_free_cells]
    rim = max(c[2][2] for c in cells) if cells and all(c is not None and c[0] == "box" for c in cells) else None
    world.rules.add("K20 modeled tool approach and rim reach, terminal and hole axis; rail wire permission")
    world.skip("rule","K20 tool start touch","recess and exact screw-head seating not sampled")
    for owner in world.owners:
        part = world._part(owner)
        frame = world.frame(owner)
        for service in part.services:
            if service.kind != "tool" or frame is None:
                continue
            key = f"{owner}:{service.id}"
            inst = world.inputs.schedule.instances.get(owner)
            fitting = owner in world.wall_of and owner in world.inputs.rules.penetrations
            if (service.clear_to == "exterior" and not fitting
                or service.clear_to == "datum" and not (fitting or owner in world.layout.splices
                     or inst is not None and inst.role in {"enclosure","mount_rail"})):
                yield Finding("tool-approach", key, service.clear_to, inf, frame.origin)
            for id in service.reserve_ids:
                column = world.by_key.get((owner,id))
                if column is None:
                    world.skip("tool",key,"tool column not modelled")
                    continue
                world.volumes_used.add(column.key)
                approach = service.axis.value if service.axis is not None else None
                if approach is None:
                    world.skip("tool",key,"approach axis unknown")
                elif service.clear_to == "rim":
                    top = column.extent(UP)
                    if _dot(column.frame.turn(approach),UP) <= 0.:
                        yield Finding("tool-approach",key,column.key,inf,column.frame.origin)
                    elif rim is None:
                        world.skip("tool",key,"rim height unknown")
                    elif top < rim-ROUNDING:
                        yield Finding("tool-rim",key,column.key,rim-top,column.frame.origin)
                terminal = next((t for t in part.terminals if t.id == service.target_id),None)
                hole = next((h for h in part.holes if service.target_id in (h.id,h.fastener_id)),None)
                if column.shape[0] != "cylinder" or (terminal is None and hole is None):
                    continue
                point = hole.centre_mm.value if hole else terminal.contact_mm.value
                if point is None:
                    world.skip("tool",key,"terminal or hole position unknown")
                    continue
                _, a,b,_ = column.shape
                datum = world.local_frame(owner,point[2])
                if datum is None:
                    world.skip("tool",key,"outer target position unknown")
                    continue
                real = datum.world(point)
                first, last = column.frame.world(a), column.frame.world(b)
                axis = tuple((y-x)/dist(first,last) for x,y in zip(first,last))
                at = _offset(first,axis,_dot(axis,tuple(x-y for x,y in zip(real,first))))
                miss = dist(real,at)
                if miss > ROUNDING:
                    yield Finding("tool-axis",key,column.key,miss,real)
                if hole and hole.axis.value is not None and abs(_dot(axis,datum.turn(hole.axis.value))) < 1.-ROUNDING:
                    yield Finding("tool-axis",key,hole.id,inf,real)


def _seat(world: World, owner: str):
    pose = world.layout.placement.poses.get(owner)
    if pose is None:
        return None
    parent, _, local = pose.mount_id.partition(":")
    mounts = world._part(parent).mounts if local else world.inputs.enclosure.fixed_mounts
    mount = next(m for m in mounts if m.id == (local or parent))
    carrier = parent if local else next(iter(sorted(world.enclosures)), None)
    return carrier, mount.seat_id


def supports(world: World) -> Iterator[Finding]:
    world.rules.add("K29(d) mounted seat present")
    for id, frame in sorted(world.frames.items()):
        if frame is None or not (seat := _seat(world,id)):
            continue
        world.parts_used.add(id)
        if seat in world.by_key:
            world.volumes_used.add(world.by_key[seat].key)
        else:
            owner, local = seat
            if owner in world.owners and any(v.id == local for v in world._part(owner).volumes):
                full = f"{owner}:{local}"
                if ("volume",full,"exit option not selected") in world.skipped or ("volume",full,"inactive in installed assembly") in world.skipped:
                    yield Finding("absent-seat", id, full, inf, frame.origin)
                else:
                    world.skip("seat", full, "seat solid not resolved")
            else:
                world.skip("seat", f"{owner}:{local}", "seat definition not found")


def _intersection(first, second, margin=0.):
    a,b = first
    c,d = second
    if _apart(a,b,c,d,margin):
        return None
    return tuple(max(x,y-margin) for x,y in zip(a,c)),tuple(min(x,y+margin) for x,y in zip(b,d))


def _swept_bounds(solid, axis, travel):
    lo, hi = solid.box()
    return (tuple(map(min,lo,_offset(lo,axis,travel))), tuple(map(max,hi,_offset(hi,axis,travel))))


def _slide(solid, axis, travel):
    return solid._replace(frame=solid.frame._replace(origin=_offset(solid.frame.origin,axis,travel)))


def _slider_contact(solid, axis, travel, obstacle, overlap):
    """Where translation is along a box axis its whole swept solid is a box, not just its AABB."""
    local = [_dot(axis,x) for x in solid.frame.basis]
    if solid.shape[0] == "box" and max(map(abs,local)) >= 1.-ROUNDING:
        _, lo, hi = solid.shape
        slide = solid._replace(shape=("box",tuple(x+min(0.,d*travel) for x,d in zip(lo,local)),
                                            tuple(x+max(0.,d*travel) for x,d in zip(hi,local))))
        return _intrusion(slide,obstacle,overlap)
    for t in range(ceil(travel/COARSE_MM)+1):
        slide = _slide(solid,axis,min(t*COARSE_MM,travel))
        if (box := _intersection(slide.box(),obstacle.box())) and (hit := _intrusion(slide,obstacle,box)):
            return hit
    return None


def _declared_seat_departure(world, mover, obstacle, axis):
    if _seat(world,mover.owner) != (obstacle.owner,obstacle.id):
        return False
    for patch in world._part(mover.owner).contact_patches:
        if patch.a_volume_id != mover.id or patch.b_volume_id != "@seat" or patch.normal.value is None:
            continue
        normal = mover.frame.turn(patch.normal.value)
        opposite = tuple(-x for x in normal)
        if _dot(normal,axis) > ROUNDING and -mover.extent(opposite,nominal=True) >= obstacle.extent(normal,nominal=True)-ROUNDING:
            return True
    return False


def _motion_items(world, assemblies):
    for owner in world.owners:
        definitions = world._part(owner).services
        motions = {m.id:m for m in world._part(owner).motions}
        services = {s.id:s for s in definitions}
        for service in definitions:
            motion = motions.get(service.motion_id)
            if motion is None:
                continue
            key = f"{owner}:{service.id}"
            if motion.kind != "translate" or service.kind in {"dt_withdrawal", "battery_release"}:
                world.skip("motion",key,"hinge or unclipped withdrawal not sampled by straight service-stroke check")
                continue
            movers = [v for id in motion.moving_volume_ids if (v := world.by_key.get((owner,id))) is not None]
            travel = motion.travel_mm.value
            if not movers or motion.axis.value is None or travel is None:
                world.skip("motion",key,"motion solid, travel or axis unknown")
                continue
            # Later services see covers that have been removed, not virtual moving covers.
            gone = set()
            pending = list(service.order_after)
            seen = set()
            while pending:
                prior = services.get(pending.pop())
                if prior is None or prior.id in seen:
                    continue
                seen.add(prior.id)
                prior_motion = motions.get(prior.motion_id)
                if prior_motion and prior.kind in {"cover_remove","nano_unplug"}:
                    gone.update((owner,id) for id in prior_motion.moving_volume_ids)
                pending.extend(prior.order_after)
            axis = movers[0].frame.turn(motion.axis.value)
            if service.kind == "carrier_open":
                # The main fuse sits in the withdrawn carrier; it is not fixed to the holder.
                fuse = world.inputs.rules.protection.main_fuse_instance_id
                if fuse in assemblies.get(owner, ()):
                    movers.extend(s for s in world.solids if s.owner == fuse and s.kind in HARD)
            guests = world.landed[owner] if service.kind == "nano_unplug" else set()
            if guests:
                world.skip("motion",key,f"own cable must follow {travel:g} mm; slack not checked")
            covers = {(owner,id) for s in definitions if s.kind == "cover_remove" and (move := motions.get(s.motion_id))
                      for id in move.moving_volume_ids} if service.kind in {"blade_pull","carrier_open"} else set()
            yield key, movers, axis, travel, gone, guests, covers, False
    for loop in world.inputs.rules.loops.values():
        for group in _stroke_groups(world.inputs,world.layout,loop):
            for cid,(w,forward) in group.items():
                wire = world.layout.routes[cid]
                end = wire.spans[-1].b if forward else wire.spans[0].a
                owner = _withdrawing_root(world.layout,end.instance_id,loop.gland_id)
                if world.frame(owner) is None:
                    world.skip("motion",f"{loop.id}:{owner}","moving hand-off or connector position unknown")
                    continue
                family = assemblies.get(owner,{owner})
                movers = [s for s in world.solids if s.owner in family and s.kind in SOLID]
                if movers:
                    yield f"{loop.id}:{owner}", movers, w.axis, w.payout_mm, set(), set(group), set(), True


def service_strokes(world: World, all_wires: list[Wire]) -> Iterator[Finding]:
    world.rules.add("K17/K29/K33 translation strokes; K18(e) departure from declared seat")
    stationary = [(s,s.box()) for s in world.solids if s.kind in SOLID]
    assemblies = _assemblies(world)
    seen = set()
    for key,movers,axis,travel,gone,guests,covers,payout in _motion_items(world, assemblies):
        if key in seen:
            continue
        seen.add(key)
        moving = {(s.owner,s.id) for s in movers}
        for mover in movers:
            world.volumes_used.add(mover.key)
            sweep = _swept_bounds(mover,axis,travel)
            family = assemblies.get(mover.owner,{mover.owner})
            if payout:
                world.skip("motion",key,"payout hardware versus moving wires not sampled; wire pairs sampled separately")
            for obstacle,bounds in stationary:
                if (obstacle.owner,obstacle.id) in gone | moving or not (overlap := _intersection(sweep,bounds)):
                    continue
                if _declared_seat_departure(world,mover,obstacle,axis):
                    continue
                if obstacle.owner in family and (obstacle.owner,obstacle.id) not in covers and ((initial := _intersection(mover.box(),bounds))
                        and _intrusion(mover,obstacle,initial,touching=True)):
                    continue  # K17: occupancy of the starting slot is already known.
                world.volumes_used.add(obstacle.key)
                wall = world.wall_of.get(mover.owner)
                if (wall is not None and obstacle.owner in world.enclosures and obstacle.id in wall.shell_volume_ids.value
                    and _dot(axis,mover.frame.basis[2]) < -ROUNDING
                    and mover.frame == world.outer_frames.get(mover.owner)):
                    nominal = mover._replace(shape=mover.nominal or mover.shape)
                    inward = mover.frame.basis[2]
                    if nominal.extent(inward) <= _dot(mover.frame.origin,inward) + ROUNDING:
                        continue  # exterior motion departs the carrying wall's nominal face (K29 e,g)
                if hit := _slider_contact(mover,axis,travel,obstacle,overlap):
                    yield Finding("stroke-solid",key,obstacle.key,*hit)
            if payout:
                continue  # Relative payout of two deforming objects is not a stationary-obstacle check.
            for wire in all_wires:
                if wire.id in guests:
                    continue
                lo,hi = sweep
                for piece in wire.pieces:
                    if any(a-wire.radius > b or c+wire.radius < d for a,b,c,d in zip(
                            tuple(map(min,_point(piece,0.),_point(piece,1.))),hi,
                            tuple(map(max,_point(piece,0.),_point(piece,1.))),lo)) and piece.tag == "line":
                        continue
                    hit = None
                    for t in _steps(piece,COARSE_MM):
                        p = _point(piece,t)
                        if any(x+r<l or x-r>h for x,r,l,h in zip(p,(wire.radius,)*3,lo,hi)):
                            continue
                        if any((d:=mover.distance(_offset(p,axis,-min(i*COARSE_MM,travel)))-wire.radius) < -ROUNDING
                               for i in range(ceil(travel/COARSE_MM)+1)):
                            hit = d,p
                            break
                    if hit:
                        yield Finding("stroke-wire",key,wire.id,*hit)
                        break


def _payout_sample(one, two, gap):
    """Find a same-stroke witness for a straight beside a rigid wire piece."""
    p, radius, a, b = one
    q, other, c, d = two
    if not isinstance(p, m.Straight) or c != d:
        p, radius, a, b = two
        q, other, c, d = one
        if not isinstance(p, m.Straight) or c != d:
            return None
    if a == b == c:
        return None  # Already tested in the installed state.
    shifts = tuple(x - y for x, y in zip(a, c)), tuple(x - y for x, y in zip(b, c))
    corners = p.a_mm, p.b_mm, tuple(x + v for x, v in zip(p.a_mm, shifts[0])), tuple(x + v for x, v in zip(p.b_mm, shifts[1]))
    need = radius + other + gap
    if isinstance(q, m.Straight):
        qlo, qhi = tuple(map(min, zip(q.a_mm, q.b_mm))), tuple(map(max, zip(q.a_mm, q.b_mm)))
    else:
        reach = [q.radius_mm * hypot(x, y) for x, y in zip(q.radial0, q.tangent0)]
        qlo, qhi = tuple(x - r for x, r in zip(q.centre_mm, reach)), tuple(x + r for x, r in zip(q.centre_mm, reach))
    if any(min(corner) - hi > need or lo - max(corner) > need for corner, lo, hi in zip(zip(*corners), qlo, qhi)):
        return None
    samples = tuple(_point(q, t) for t in _steps(q, COARSE_MM))
    intervals = max(2, ceil(max(hypot(*shift) for shift in shifts) / COARSE_MM))
    for i in range(intervals + 1):
        t = i / intervals
        start, end = (tuple(x + t*v for x, v in zip(point, shift)) for point, shift in zip((p.a_mm, p.b_mm), shifts))
        line = tuple(y-x for x, y in zip(start, end))
        square = sum(v*v for v in line)
        for at in samples:
            u = 0. if not square else min(1., max(0., sum((x-y)*v for x, y, v in zip(at, start, line))/square))
            near = tuple(x+u*v for x, v in zip(start, line))
            short = dist(at, near) - need
            if short < -ROUNDING:
                return short, tuple(x+t*v for x, v in zip(at, c))
    return None


def _withdrawing_root(layout,owner,gland):
    while owner in layout.placement.poses:
        parent, _, _ = layout.placement.poses[owner].mount_id.partition(":")
        if parent == gland or parent not in layout.placement.poses:
            break
        owner = parent
    return owner


def _stroke_groups(inputs,layout,loop):
    by_connector = defaultdict(dict)
    for cid in loop.members.value or ():
        route = layout.routes.get(cid)
        if route is None:
            continue
        for w in route.loop_witnesses:
            if w.loop.id != loop.id:
                continue
            piece = route.spans[w.loop.span_index].pieces[w.payout_straight_index]
            forward = sum(x*y for x, y in zip(_tangent(piece, 0.), w.axis)) > 0.
            owner = route.spans[-1].b.instance_id if forward else route.spans[0].a.instance_id
            by_connector[_withdrawing_root(layout,owner,loop.gland_id)][cid] = w,forward
    shell = min((b for b in inputs.rules.bundles.values() if b.mount_instance_id == loop.gland_id),
                key=lambda b: (b.clamp_distance_mm is None,b.sleeve_od_mm is None,b.id),default=None)
    jacket = set(shell.member_ids.value or ()) if shell is not None and shell.sleeve_od_mm is not None else set()
    together = {}
    for group in by_connector.values():
        if jacket.intersection(group):
            together.update(group)
        else:
            yield group
    if together:
        yield together


def payout_gaps(inputs: m.Inputs, layout: m.Layout) -> Iterator[Finding]:
    """Independently sample cross-wire payout gaps without inferring clearance between sample stations."""
    fixed = (0., 0., 0.)
    stock = {}
    for cid, route in sorted(layout.routes.items()):
        for si, span in enumerate(route.spans):
            profile = inputs.wire_profiles[span.profile_id]
            if profile.od_mm.value is None or profile.od_tolerance_mm.value is None:
                continue
            radius = (profile.od_mm.value + profile.od_tolerance_mm.value)/2
            stock.update(((cid,si,i),(p,radius,fixed,fixed)) for i,p in enumerate(span.pieces))
    gap = max(.25,inputs.rules.limits["wire_gap_mm"].value)
    for loop in sorted(inputs.rules.loops.values(),key=lambda item: item.id):
        for group in _stroke_groups(inputs,layout,loop):
            moved = {}
            for cid,(w,forward) in group.items():
                pivot = w.loop.span_index,w.payout_straight_index
                step = tuple(a*w.payout_mm for a in w.axis)
                low,hi = min(w.translating_piece_indices),max(w.translating_piece_indices)+1

                def shift(si,n):
                    if si == pivot[0] and low <= n <= hi:
                        return tuple(a/2 for a in step)
                    return step if ((si,n) > pivot if forward else (si,n) <= pivot) else fixed

                for key,(p,radius,_,_) in stock.items():
                    if key[0] == cid:
                        _,si,i = key
                        a,b = shift(si,i),shift(si,i+1)
                        if a != fixed or b != fixed:
                            moved[key] = p,radius,a,b
            worst = {}
            for a,one in moved.items():
                for b,stationary in stock.items():
                    if a[:2] == b[:2] or b in moved and b < a:
                        continue
                    if found := _payout_sample(one,moved.get(b,stationary),gap):
                        pair = tuple(sorted((a[0],b[0])))
                        amount,point = found
                        if pair not in worst or amount < worst[pair].amount_mm:
                            worst[pair] = Finding("gap",*pair,amount,point)
            yield from worst.values()


def refute(inputs: m.Inputs, layout: m.Layout) -> Refutation:
    world = World(inputs, layout)
    all_wires = wires(world)
    found = [f for check in (shapes, obstacles, gaps, unfused, lead_stock) for f in check(world, all_wires)]
    found.extend(splice_bodies(world))
    found.extend(thermal_fit(world))
    found.extend(supports(world))
    found.extend(tools(world))
    found.extend(service_strokes(world, all_wires))
    world.skip("rule","K29(a,e,f)","general fastener/own-seat contacts, reserve-versus-support and lid hinge not sampled")
    world.skip("rule","wall fit/USB flat","wire passage sampled only at scheduled cylindrical portals; rim and cutout hardware fit not sampled")
    world.skip("rule","cylinder tolerances","axis-aligned cylinders use an inscribed tolerance expansion; corner lobes and non-axial expansion not sampled")
    found.extend(payout_gaps(inputs, layout))
    if inputs.rules.loops:
        world.rules.add("payout gaps: one straight versus one rigid piece, same stroke station")
    for solid in world.solids:
        if solid.key in world.volumes_used:
            world.parts_used.add(solid.owner)
        else:
            world.skip("volume", solid.key, "no applicable sample or beyond coarse bounds")
    parts = tuple(sorted(world.parts_used))
    coverage = Coverage(tuple((w.id, w.span_index) for w in all_wires), parts, tuple(sorted(world.volumes_used)),
                        tuple(sorted(world.rules)), COARSE_MM, FINE_MM, tuple(sorted(world.skipped)))
    return Refutation(found, coverage)
