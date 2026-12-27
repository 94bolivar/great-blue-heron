"""Resolve facts to world geometry, retaining dependencies even for absent results.

A wall fitting's exact seat is the mount's seat_id on the enclosure owner,
reachable via Scene.placement.poses and Scene.inputs.enclosure.fixed_mounts.
An installed-interior box keeps the fitting owner and touches that seat at w=0.
Hand-off envelopes keep their endpoint owner; Scene.inputs.enclosure.hand_offs
identifies their one allowed corridor by reserve_id.
"""

from __future__ import annotations

from dataclasses import replace
from math import hypot
from typing import Mapping, get_args

from . import geometry as g, holds
from .geometry import compose, transform
from .model import (
    ID, Box, BoxFacts, Convex, ConvexFacts, Cylinder, CylinderFacts, FactStatus, Frame, Inputs, PlacedVolume,
    Placement, ResolvedMotion, ResolvedPatch, ResolvedProvenance, ResolvedTerminal, Scene, SchemaError,
    SplicePlacement, TerminalRef,
)

_ZERO, _BASIS = g._ZERO, g._AXES
_TURNS = ((_BASIS[0], _BASIS[1]), (_BASIS[1], (-1., 0., 0.)),
          ((-1., 0., 0.), (0., -1., 0.)), ((0., -1., 0.), _BASIS[0]))
_STATUSES = {s: i for i, s in enumerate(get_args(FactStatus))}
_EMPTY = ResolvedProvenance("requirement", (), ())


def _pointer(*items):
    """RFC 6901 pointer of nested keys."""
    return "/" + "/".join(str(s).replace("~", "~0").replace("/", "~1") for s in items)


def _merge(*entries):
    status = max((e.status for e in entries), key=_STATUSES.__getitem__, default="requirement")
    sources = {s for e in entries for s in e.source_ids}
    primary = min((e.source_ids[0] for e in entries if e.status == status and e.source_ids), default=None)
    ordered = (primary, *sorted(sources - {primary})) if primary is not None else tuple(sorted(sources))
    refs = tuple(sorted({s for e in entries for s in e.fact_refs}))
    return ResolvedProvenance(status, ordered, refs)


def _facts(path, record, *fields):
    entries = []
    for field in fields:
        f = getattr(record, field)
        if f is not None:
            ref = f"sources.json#{_pointer('sources', f.source_id)}"
            entries.append(ResolvedProvenance(f.status, (f.source_id,), (*f.inputs, f"{path}/{field}", ref)))
    return _merge(*entries)


def _scenario(name, status):
    return ResolvedProvenance(status, (name,), (f"sources.json#{_pointer('sources', name)}",))


def _frame(src, path):
    if src is None:
        return None, _EMPTY
    prov = _facts(path, src, "origin_mm", "basis")
    if src.origin_mm.value is None or src.basis.value is None:
        return None, prov
    return Frame(src.origin_mm.value, src.basis.value), prov


def _solid(src, path):
    if src is None:
        return None, _EMPTY
    if isinstance(src, BoxFacts):
        names, cls, extra = ("lo_mm", "hi_mm"), Box, ()
    elif isinstance(src, CylinderFacts):
        names, cls, extra = ("a_mm", "b_mm", "radius_mm"), Cylinder, ()
    elif isinstance(src, ConvexFacts):
        names, cls, extra = ("vertices_mm",), Convex, (src.faces,)
    else:
        raise SchemaError(f"{path}: unsupported solid")
    values = tuple(getattr(src, n).value for n in names)
    return (None if None in values else cls(*values, *extra)), _facts(path, src, *names)


def _offset(frame, t):
    return Frame(transform(frame, (0., 0., -t)), frame.basis)


def _depth(solid):
    """Extent of a local solid along the wall normal w."""
    if isinstance(solid, Box):
        return solid.lo_mm[2], solid.hi_mm[2]
    if isinstance(solid, Cylinder):
        delta = tuple(b-a for a, b in zip(solid.a_mm, solid.b_mm))
        radial = solid.radius_mm * hypot(*delta[:2]) / hypot(*delta)
        lo, hi = sorted((solid.a_mm[2], solid.b_mm[2]))
        return lo-radial, hi+radial
    return min(p[2] for p in solid.vertices_mm), max(p[2] for p in solid.vertices_mm)


def _axial(solid):
    return solid.a_mm[:2] == solid.b_mm[:2]


def _zone(solid, lo, hi):
    if isinstance(solid, Box):
        return Box((*solid.lo_mm[:2], lo), (*solid.hi_mm[:2], hi))
    if isinstance(solid, Cylinder) and _axial(solid):
        a, b = (lo, hi) if solid.a_mm[2] < solid.b_mm[2] else (hi, lo)
        return Cylinder((*solid.a_mm[:2], a), (*solid.b_mm[:2], b), solid.radius_mm)
    return None


def _carry(solid, step):
    """Every position of a solid between its own place and one step away, or None if no single solid holds it."""
    if not any(step):
        return solid
    if isinstance(solid, Cylinder):
        axis = tuple(b-a for a, b in zip(solid.a_mm, solid.b_mm))
        if any(g._cross(axis, step)):
            return None
        a, b = solid.a_mm, solid.b_mm
        if g._dot(axis, step) > 0:
            return Cylinder(a, g._add(b, step), solid.radius_mm)
        return Cylinder(g._add(a, step), b, solid.radius_mm)
    if isinstance(solid, Box) and sum(x != 0 for x in step) == 1:
        return Box(tuple(x+min(0., d) for x, d in zip(solid.lo_mm, step)), tuple(x+max(0., d) for x, d in zip(solid.hi_mm, step)))
    corners = solid.vertices_mm if isinstance(solid, Convex) else g._box_vertices(solid.lo_mm, solid.hi_mm)
    points = tuple(dict.fromkeys((*corners, *(g._add(p, step) for p in corners))))
    return Convex(points, g._hull(points))


def _shell(solid, t):
    if isinstance(solid, Convex):
        return Convex(tuple((x, y, z*t) for x, y, z in solid.vertices_mm), solid.faces)
    lo, hi = _depth(solid)
    return _zone(solid, lo*t, hi*t)


class _Builder:
    def __init__(self, inputs, placement, splices):
        holds.require_clear()
        self.inputs, self.placement, self.splices = inputs, placement, splices
        self.enclosure, self.schedule = inputs.enclosure, inputs.schedule
        self.frames, self.solids, self.portals, self.terminals = {}, {}, {}, {}
        self.services, self.motions, self.worn_unknown, self.provenance = {}, {}, {}, {}
        self.free, self.patches = [], []
        self.mounts, self.mount_bindings, self.wall_bindings = {}, {}, {}
        self.parts, self.part_prov, self.wall_shells, self.worn_source = {}, {}, {}, {}
        self.frame_prov, self.selected = {}, {}
        # World steps from the thin to the thick end of a wall thickness interval, for all that rides on that wall.
        self.carried = {}
        self.fixed = self.enclosure.fixed_poses
        if placement.up_side not in self.enclosure.worn_frames:
            raise SchemaError(f"unknown worn up side {placement.up_side}")
        self.worn, self.worn_prov = _frame(self.enclosure.worn_frames[placement.up_side],
            "parts.json#" + _pointer("enclosure", "worn_frames", placement.up_side))
        self.provenance["/frames/worn"] = self.worn_prov

    def _set_frame(self, id, f, prov):
        self.provenance[_pointer("frames", id)] = self.frame_prov[id] = prov
        if f is not None:
            self.frames[id] = f

    def _set_mount(self, id, owner, definition, path):
        local, prov = _frame(definition.frame, path + "/frame")
        self.mounts[id] = (owner, definition, local, _merge(prov, _facts(path, definition, "allowed_turns", "support_outline")))

    def _wall(self, wall):
        w, f, p, path = wall
        measured = w.thickness_mm.value
        exterior = _facts(path, w, "thickness_mm")
        if measured is None:
            t = w.exterior_scenario_mm.value
            outer_prov = _merge(exterior, _facts(path, w, "exterior_scenario_mm"), _scenario("exterior_scenario", "unverified"))
            return (0., 0.), t, _merge(exterior, _scenario("zero_wall_reach", "inferred")), outer_prov
        return measured, measured[1], exterior, exterior

    def _mount_frame(self, key):
        owner, mount, local, prov = self.mounts[key]
        if mount.kind == "wall" and key in self.walls:
            _, frame, wall_prov, _ = self.walls[key]
            return frame, _merge(prov, wall_prov)
        if owner == self.case_id and key == mount.id:
            return local, prov
        parent = self._resolve(owner)
        prov = _merge(prov, self.frame_prov[owner])
        parent_wall = self.wall_bindings.get(owner)
        if parent_wall is not None and local is not None:
            inner, wall, bearing, bearing_prov = parent_wall
            if bearing == "outer" and local.origin_mm[2] < 0 and wall[0].thickness_mm.value is None:
                _, exterior, _, ex_prov = self._wall(wall)
                parent = _offset(inner, exterior) if exterior is not None else None
                prov = _merge(bearing_prov, ex_prov, prov)
        return (compose(parent, local) if parent is not None and local is not None else None), prov

    def _resolve(self, id):
        if id in self.frame_prov:
            return self.frames.get(id)
        if id in self.resolving:
            raise SchemaError(f"cyclic mount binding for {id}")
        self.resolving.add(id)
        frame, prov = self._instance_frame(id)
        self.resolving.remove(id)
        self._set_frame(id, frame, _merge(prov, self.part_prov.get(id, _EMPTY)))
        return frame

    def _instance_frame(self, id):
        if id in self.fixed:
            record = self.fixed[id]
            path = "parts.json#" + _pointer("enclosure", "fixed_poses", id)
            f, p = _frame(record.frame, path + "/frame")
            p = _merge(p, _facts(path, record, "moving_with_lid"))
            if record.space == "worn":
                return (compose(self.worn, f) if self.worn is not None and f is not None else None), _merge(p, self.worn_prov)
            return f, p
        if id in self.enclosure.hand_offs:
            return self._hand_off(id)
        pose = self.placement.poses[id]
        owner, mount, _, _ = self.mounts[pose.mount_id]
        self.mount_bindings[id] = f"{owner}:{mount.seat_id}"
        if mount.allowed_turns.value is not None and pose.turn not in mount.allowed_turns.value:
            raise SchemaError(f"{id}: turn {pose.turn} not allowed by {pose.mount_id}")
        mount_frame, prov = self._mount_frame(pose.mount_id)
        if owner in self.carried:
            self.carried[id] = self.carried[owner]
        instance = self.schedule.instances[id]
        prov = _merge(prov, _facts("schedule.json#" + _pointer("instances", id), instance, "mount_ids"))
        if mount_frame is None or mount.allowed_turns.value is None or instance.mount_ids.value is None:
            return None, prov
        child = Frame((pose.u_mm, pose.v_mm, 0.), (*_TURNS[pose.turn % 4], _BASIS[2]))
        f = compose(mount_frame, child)
        penetration = self.inputs.rules.penetrations.get(id)
        if penetration is None:
            return f, prov
        wall = self.walls.get(pose.mount_id)
        if wall is None:
            raise SchemaError(f"{id}: penetration is not mounted to a wall")
        bearing = penetration.bearing_face.value
        p = _merge(prov, _facts("rules.json#" + _pointer("penetrations", id), penetration, "bearing_face"))
        self.wall_bindings[id] = f, wall, bearing, p
        if bearing is None:
            return None, p
        if bearing == "inner":
            return f, p
        t, _, interior, _ = self._wall(wall)
        if t[0] != t[1]:
            self.carried[id] = _axis(f, (0., 0., t[0]-t[1]))
        return _offset(f, t[0]), _merge(p, interior)

    def _hand_off(self, id):
        ho = self.enclosure.hand_offs[id]
        path = "parts.json#" + _pointer("enclosure", "hand_offs", id)
        prov = _facts(path, ho, "position_mm")
        reserve = self.worn_source.get(ho.reserve_id)
        if reserve is None:
            raise SchemaError(f"{id}: missing hand-off reserve {ho.reserve_id}")
        i, record = reserve
        gland = record.owner_id
        self._resolve(gland)
        wall = self.wall_bindings.get(gland)
        if wall is None:
            return None, _merge(prov, self.frame_prov[gland])
        _, _, _, p = wall
        # The bearing frame turns with the part, but the hand-off takes the wall basis.
        wall_frame, wall_prov = wall[1][1:3]
        prov = _merge(prov, p, wall_prov)
        if ho.position_mm.value is not None:
            return Frame(ho.position_mm.value, wall_frame.basis), prov
        frame, solid, reserve_prov = self._worn_geometry(i, record)
        prov = _merge(prov, reserve_prov, _scenario("hand_off_proxy", "unverified"))
        if frame is None or solid is None:
            return None, prov
        if not isinstance(solid, Box):
            raise SchemaError(f"{record.id}: hand-off reserve must be a wall-aligned box")
        direction = wall_frame.basis[2]
        axis = max(range(3), key=lambda j: abs(sum(a*b for a,b in zip(frame.basis[j], direction))))
        dot = sum(a*b for a,b in zip(frame.basis[axis], direction))
        p = tuple((a+b)/2 if j != axis else a if dot > 0 else b
                  for j, (a, b) in enumerate(zip(solid.lo_mm, solid.hi_mm)))
        return Frame(transform(frame, p), wall_frame.basis), prov

    def _volume_transform(self, id, volume_id, solid, *, force_outer=False):
        wall = self.wall_bindings.get(id)
        if wall is None:
            f, step = self.frames.get(id), self.carried.get(id)
            if None not in (f, step, solid):
                solid = _carry(solid, tuple(g._dot(column, step) for column in f.basis))
            return f, solid, self.frame_prov[id]
        f, spec, bearing, bearing_prov = wall
        if bearing is None:
            return None, solid, bearing_prov
        (a, b), exterior, int_prov, ext_prov = self._wall(spec)
        penetration = self.inputs.rules.penetrations[id]
        if solid is None:
            return None, None, _merge(bearing_prov, int_prov, ext_prov)
        lo, hi = _depth(solid)
        if volume_id == penetration.cutout_id:
            return f, None if exterior is None else _zone(solid, -exterior, 0.), _merge(bearing_prov, ext_prov)
        if volume_id == "off-label" and self.schedule.instances[id].role == "master_switch":
            inner_label = -a if spec[0].thickness_mm.value is not None else -exterior if exterior is not None else None
            return f, None if exterior is None else _zone(solid, -exterior-(hi-lo), inner_label), _merge(bearing_prov, ext_prov)
        if bearing == "inner":
            return f, solid, bearing_prov
        if spec[0].thickness_mm.value is not None:
            return _offset(f, a), _carry(solid, (0., 0., a-b)), _merge(bearing_prov, int_prov)
        if force_outer or hi <= 0.:
            return (None if exterior is None else _offset(f, exterior)), solid, _merge(bearing_prov, ext_prov)
        if lo < 0.:
            # Axial shapes have constant section across the seam. Extending
            # that section through the shell preserves passage continuity,
            # while enabling no permissions beyond the fitting's exact portal.
            return f, None if exterior is None else _zone(solid, lo-exterior, hi), _merge(bearing_prov, int_prov, ext_prov)
        return f, solid, _merge(bearing_prov, int_prov)

    def _place(self, collection, key, owner, kind, frame, solid, tol, states, prov):
        self.provenance[_pointer(collection, key)] = prov
        if None in (frame, solid, tol, states):
            return
        v = PlacedVolume(key, owner, kind, frame, solid, tol, states, prov.fact_refs)
        if collection == "free_cells":
            self.free.append(v)
        else:
            (self.portals if collection == "portals" else self.solids)[key] = v

    def _part_path(self, id):
        return "parts.json#" + _pointer("parts", self.parts[id].id)

    def _volume(self, id, defn, path, *, free=False):
        key = f"{id}:{defn.id}"
        solid, shape = _solid(defn.solid, path + "/solid")
        tol = defn.inflate_mm
        if tol is None or tol.value is None:
            part = self.parts.get(id)
            if part is not None:
                tol = part.tolerance_mm
                shape = _merge(shape, _facts(self._part_path(id), part, "tolerance_mm"))
        extra = _facts(path, defn, "inflate_mm", "states")
        wall = self.wall_shells.get(key)
        if wall is not None:
            _, frame, frame_prov, _ = wall
            if solid is not None and _depth(solid) != (-1., 0.):
                raise SchemaError(f"{key}: a wall shell spans w = -1 to w = 0 in its wall frame, not {_depth(solid)}")
            _, exterior, _, outer_prov = self._wall(wall)
            frame_prov = _merge(frame_prov, outer_prov)
            solid = _shell(solid, exterior) if solid is not None and exterior is not None else None
        else:
            frame, solid, frame_prov = self._volume_transform(id, defn.id, solid)
        prov = _merge(shape, frame_prov, extra)
        self._place("free_cells" if free else "portals" if defn.kind == "portal" else "solids",
                    key, id, defn.kind, frame, solid, None if tol is None else tol.value, defn.states.value, prov)
        penetration = self.inputs.rules.penetrations.get(id)
        if penetration is not None and defn.id == penetration.cutout_id and penetration.cutout_flat_u_mm is not None:
            flat = penetration.cutout_flat_u_mm.value
            p = _merge(prov, _facts("rules.json#" + _pointer("penetrations", id), penetration, "cutout_flat_u_mm"))
            clip = None
            if isinstance(solid, Cylinder) and flat is not None and _axial(solid):
                u, v = solid.a_mm[:2]
                radius = solid.radius_mm
                lo, hi = _depth(solid)
                clip = Box((min(u-radius-1., flat-1.), v-radius-1., lo), (flat, v+radius+1., hi))
            self._place("solids", f"{id}:cutout-flat", id, "cutout", frame, clip, _ZERO, defn.states.value, p)

    def _worn_geometry(self, i, record):
        path = f"parts.json#/enclosure/worn_keepouts/{i}"
        local, fp = _frame(record.frame, path + "/frame")
        solid, sp = _solid(record.solid, path + "/solid")
        if record.owner_id == self.case_id:
            parent, p = self.worn, self.worn_prov
        elif record.wall_id is not None:
            if record.wall_id not in self.enclosure.walls:
                raise SchemaError(f"{record.id}: unknown worn obstacle wall {record.wall_id}")
            _, parent, p, _ = self.walls[self.enclosure.walls[record.wall_id].mount_id]
        else:
            self._resolve(record.owner_id)
            binding = self.wall_bindings.get(record.owner_id)
            if binding is None:
                parent, p = None, self.frame_prov[record.owner_id]
            else:
                inner, wall, _, p = binding
                wall_frame = wall[1]
                parent = Frame(inner.origin_mm, wall_frame.basis)
        f = compose(parent, local) if parent is not None and local is not None else None
        return f, solid, _merge(p, fp, sp, _facts(path, record, "unknown", "states"))

    def _extras(self, id):
        states = self.inputs.rules.assembly_states.value
        # State names choose when a solid is present, not how its envelope is known.
        state_p = _facts("rules.json#", self.inputs.rules, "assembly_states") if states is None else _EMPTY
        penetration = self.inputs.rules.penetrations.get(id)
        if penetration is not None:
            path = "rules.json#" + _pointer("penetrations", id)
            source = _facts(path, penetration, "installed_interior_mm")
            wall = self.wall_bindings.get(id)
            f = Frame(wall[0].origin_mm, wall[1][1].basis) if wall is not None else None
            datum = wall[3] if wall is not None else self.frame_prov[id]
            size = penetration.installed_interior_mm.value
            box = None
            if size is not None:
                x, y, z = size
                box = Box((-x/2, -y/2, 0.), (x/2, y/2, z))
            self._place("solids", f"{id}:installed-interior", id, "body", f, box, _ZERO, states, _merge(source, datum, state_p))
        ho = self.enclosure.hand_offs.get(id)
        if ho is not None:
            path = "parts.json#" + _pointer("enclosure", "hand_offs", id)
            size = ho.envelope_mm.value
            box = Box(tuple(-x/2 for x in size), tuple(x/2 for x in size)) if size is not None else None
            f = Frame(ho.position_mm.value, _BASIS) if ho.position_mm.value is not None else None
            self._place("solids", f"{id}:hand-off-envelope", id, "body", f, box, _ZERO, states,
                        _merge(state_p, _facts(path, ho, "position_mm", "envelope_mm")))
            for field in ("position_mm", "envelope_mm", "release_travel_mm", "cable_length_mm", "cable_od_mm"):
                self.provenance[_pointer("inputs", "enclosure", "hand_offs", id, field)] = _facts(path, ho, field)

    def _holes(self, id, part):
        unknown = set()
        for i, hole in enumerate(part.holes):
            path = self._part_path(id) + f"/holes/{i}"
            prov = _facts(path, hole, "centre_mm", "axis", "diameter_mm", "slot_end_mm", "pilot_only")
            self.provenance[_pointer("inputs", "parts", part.id, "holes", i)] = prov
            if None in (hole.centre_mm.value, hole.diameter_mm.value, hole.axis.value) and hole.fastener_id is not None:
                unknown.add(hole.fastener_id)
        return unknown

    def _terminals(self, id, part):
        dt = self.schedule.dt_assemblies.get(id)
        for i, term in enumerate(part.terminals):
            contact = None if dt is None else dt.contacts_by_cavity.get(term.id)
            contact_id = None if contact is None else contact.value
            pin = self.parts.get(contact_id)
            contact_keys = () if pin is None else tuple(f"{contact_id}:{v.id}" for v in pin.volumes if v.kind in ("body", "lug"))
            binding = _EMPTY if contact_id is None else self.part_prov[contact_id]
            for j, option in enumerate(term.options):
                ref = TerminalRef(id, term.id, option.id, option.slot)
                path = self._part_path(id) + f"/terminals/{i}"
                op = path + f"/options/{j}"
                p = _merge(_facts(path, term, "contact_mm", "capacity"), _facts(op, option, "wire_exit_mm", "outward_axis",
                           "required_straight_mm", "on_stock_mm", "pre_exit_path_mm", "allowed_profiles"),
                           self.selected.get(ref, _EMPTY))
                where = self.frames.get(id)
                frame_prov = self.frame_prov[id]
                if id in self.wall_bindings and option.wire_exit_mm.value is not None:
                    f, wall, bearing, bearing_p = self.wall_bindings[id]
                    _, exterior, _, outer = self._wall(wall)
                    if bearing == "outer" and option.wire_exit_mm.value[2] < 0.:
                        where = _offset(f, exterior) if exterior is not None else None
                        frame_prov = _merge(bearing_p, outer)
                if id in self.carried:
                    # One drawn wire cannot end at every position of a terminal that moves with the wall.
                    where = None
                occupied = (*(f"{id}:{key}" for key in option.occupied_volume_ids), *contact_keys)
                p = _merge(p, frame_prov, binding, *(self.provenance.get(_pointer("solids", key), _EMPTY) for key in occupied))
                self.provenance[_pointer("terminals", f"{id}:{term.id}:{option.id}:{option.slot}")] = p
                vals = (option.wire_exit_mm.value, option.outward_axis.value, option.required_straight_mm.value,
                        option.on_stock_mm.value, option.pre_exit_path_mm.value)
                if where is not None and None not in vals and all(key in self.solids for key in occupied):
                    pt, axis, straight, stock, lead = vals
                    self.terminals[ref] = ResolvedTerminal(ref, transform(where, pt), _axis(where, axis), straight, stock, lead,
                                                           occupied, p.fact_refs)

    def _motion(self, id, definition, path, *, lid=False):
        key = f"{id}:{definition.id}"
        f = self.frames.get(id)
        p = _merge(self.frame_prov[id], _facts(path, definition, "origin_mm", "axis", "travel_mm", "sweep_rad"))
        moving = tuple(f"{id}:{v}" for v in definition.moving_volume_ids)
        if lid:
            explicit = self.enclosure.lid_volume_ids.value
            p = _merge(p, _facts("parts.json#/enclosure", self.enclosure, "lid_volume_ids"),
                       *(_facts("parts.json#"+_pointer("enclosure", "fixed_poses", owner), pose, "moving_with_lid")
                         for owner,pose in self.fixed.items()))
            if explicit is None or any(pose.moving_with_lid.value is None for pose in self.fixed.values()):
                f = None
            else:
                moving = tuple(sorted({*moving, *(f"{id}:{v}" for v in explicit),
                                       *(k for k, v in self.solids.items() if self._moves_with_lid(v.owner))}))
        if definition.kind == "hinge" and id in self.carried:
            f = None
        p = _merge(p, *(self.provenance.get(_pointer("solids", k), _EMPTY) for k in moving))
        self.provenance[_pointer("motions", key)] = p
        if f is not None and None not in (definition.origin_mm.value, definition.axis.value) and all(k in self.solids for k in moving):
            self.motions[key] = ResolvedMotion(definition.kind, moving,
                    transform(f, definition.origin_mm.value), _axis(f, definition.axis.value),
                    None if definition.travel_mm is None else definition.travel_mm.value,
                    None if definition.sweep_rad is None else definition.sweep_rad.value, p.fact_refs)

    def _moves_with_lid(self, id):
        if id in self.fixed:
            return self.fixed[id].moving_with_lid.value is True
        pose = self.placement.poses.get(id)
        if pose is None:
            return False
        parent, mount, _, _ = self.mounts[pose.mount_id]
        return mount.kind == "lid" or parent != id and self._moves_with_lid(parent)

    def _service(self, id, service, path):
        key = f"{id}:{service.id}"
        def qualified(x):
            return x if ":" in x else f"{id}:{x}"
        p = _merge(self.frame_prov[id], _facts(path, service, "axis", "min_travel_mm"))
        axis = service.axis
        f = self.frames.get(id)
        reserves = tuple(qualified(r) for r in service.reserve_ids)
        if reserves:
            p = _merge(p, *(self.provenance.get(_pointer("solids", r), _EMPTY) for r in reserves))
            if reserves[0] in self.solids:
                f = self.solids[reserves[0]].frame
            elif f is not None:
                f = None
        if axis is not None:
            axis = replace(axis, value=_axis(f, axis.value) if f is not None and axis.value is not None else None)
        travel = service.min_travel_mm
        if service.kind == "battery_release" and id in self.enclosure.hand_offs:
            ho = self.enclosure.hand_offs[id]
            travel = ho.release_travel_mm
            p = _merge(p, _facts("parts.json#" + _pointer("enclosure", "hand_offs", id), ho, "release_travel_mm"))
        order = tuple(qualified(x) for x in service.order_after)
        for predecessor in order:
            owner, _, sid = predecessor.partition(":")
            if owner not in self.parts or not any(s.id == sid for s in self.parts[owner].services):
                raise SchemaError(f"{key}: unresolved service predecessor {predecessor}")
        self.services[key] = replace(service, target_id=qualified(service.target_id), axis=axis, reserve_ids=reserves,
                                     order_after=order, min_travel_mm=travel,
                                     motion_id=None if service.motion_id is None else qualified(service.motion_id))
        self.provenance[_pointer("services", key)] = p

    def _patch(self, id, patch, path):
        key, a = f"{id}:{patch.id}", f"{id}:{patch.a_volume_id}"
        if patch.b_volume_id == "@seat":
            partners = (self.mount_bindings.get(id),)
        elif patch.b_volume_id == "@terminal":
            partners = tuple(sorted({f"{id}:{v}" for term in self.parts[id].terminals for op in term.options
                if patch.id in op.mating_patch_ids and TerminalRef(id, term.id, op.id, op.slot) in self.selected
                for v in op.occupied_volume_ids if v != patch.a_volume_id}))
        else:
            partners = (f"{id}:{patch.b_volume_id}",)
        solid, p = _solid(patch.patch, path + "/patch")
        f, solid, frame_prov = self._volume_transform(id, patch.a_volume_id, solid,
            force_outer=id in self.wall_bindings and a in self.solids and
            self.solids[a].frame.origin_mm != self.frames[id].origin_mm)
        p = _merge(p, frame_prov, _facts(path, patch, "normal", "max_engagement_mm"), self.provenance.get(_pointer("solids", a), _EMPTY),
                   *(self.provenance.get(_pointer("solids", b), _EMPTY) for b in partners if b is not None))
        self.provenance[_pointer("contact_patches", key)] = p
        if None in (f, solid, patch.normal.value, patch.max_engagement_mm.value) or a not in self.solids:
            return
        if len(partners) > 1:
            raise SchemaError(f"{key}: terminal patch is not qualified to a single volume pair")
        for b in partners:
            if b in self.solids:
                self.patches.append(ResolvedPatch(key, a, b, f, solid, _axis(f, patch.normal.value),
                                                   patch.max_engagement_mm.value, p.fact_refs))

    def _check_bindings(self):
        placements = self.placement.poses
        dynamic = self.schedule.instances.keys() - self.fixed.keys() - self.enclosure.hand_offs.keys()
        if placements.keys() != dynamic:
            raise SchemaError(f"placement pose IDs differ: missing {sorted(dynamic - placements.keys())}; extra {sorted(placements.keys() - dynamic)}")
        for id, pose in sorted(placements.items()):
            allowed = self.schedule.instances[id].mount_ids.value
            if pose.mount_id not in self.mounts or (allowed is not None and pose.mount_id not in allowed):
                raise SchemaError(f"{id}: impossible mount binding {pose.mount_id}")
        if any(id not in self.schedule.landings for id in self.placement.assignments):
            raise SchemaError("assignment names an unknown landing")
        for id, landing in sorted(self.schedule.landings.items()):
            sel = self.placement.assignments.get(id)
            path = "schedule.json#" + _pointer("landings", id)
            p = _facts(path, landing, "choices")
            self.provenance[_pointer("placement", "assignments", id)] = p
            if landing.choices.value is None or sel is None:
                continue
            if sel not in landing.choices.value:
                raise SchemaError(f"{id}: selection does not name a declared terminal/exit/slot")
            ref = TerminalRef(landing.instance_id, sel.terminal_id, sel.exit_option_id, sel.slot)
            self.selected[ref] = _merge(self.selected.get(ref, _EMPTY), p)
        occupied = set()
        for id, pair in sorted(self.placement.branch_pairs.items()):
            branch = self.schedule.branches.get(id)
            if branch is None:
                raise SchemaError(f"unknown fused branch {id}")
            p = _facts("schedule.json#" + _pointer("branches", id), branch, "pair_candidates")
            self.provenance[_pointer("placement", "branch_pairs", id)] = p
            if branch.pair_candidates.value is not None and pair not in branch.pair_candidates.value:
                raise SchemaError(f"{id}: fused branch input/output pair is not a declared pair")
            use = branch.fuse_instance_id, pair
            if use in occupied:
                raise SchemaError(f"{id}: fused branch pair is occupied twice")
            occupied.add(use)
        for id, assembly in sorted(self.schedule.dt_assemblies.items()):
            refs = _facts("schedule.json#" + _pointer("dt_assemblies", id), assembly, "wedge_instance_id")
            for field in ("contacts_by_cavity", "plugs_by_cavity", "outside_profile_by_cavity"):
                for cavity, candidate in sorted(getattr(assembly, field).items()):
                    ref = f"schedule.json#{_pointer('dt_assemblies', id, field, cavity)}"
                    p = _merge(ResolvedProvenance(candidate.status, (candidate.source_id,), (*candidate.inputs, ref,
                                f"sources.json#{_pointer('sources', candidate.source_id)}")))
                    refs = _merge(refs, p)
                    if field != "outside_profile_by_cavity" and candidate.value is not None:
                        pose = placements.get(candidate.value)
                        if pose is None or pose.mount_id != f"{assembly.housing_instance_id}:{cavity}":
                            raise SchemaError(f"{id}:{cavity}: {candidate.value} is not seated in its cavity")
                        self.part_prov[candidate.value] = _merge(self.part_prov[candidate.value], p)
            if assembly.wedge_instance_id.value is not None:
                wedge = assembly.wedge_instance_id.value
                pose = placements.get(wedge)
                if pose is None or pose.mount_id.split(":", 1)[0] != assembly.housing_instance_id:
                    raise SchemaError(f"{id}: wedge is not mounted to its housing")
            self.provenance[_pointer("inputs", "schedule", "dt_assemblies", id)] = refs

    def build(self):
        self.resolving = set()
        enclosures = [i for i, inst in self.schedule.instances.items() if inst.role == "enclosure"]
        if len(enclosures) != 1:
            raise SchemaError("the scene needs exactly one enclosure instance")
        self.case_id = enclosures[0]
        for id, inst in sorted(self.schedule.instances.items()):
            p = _facts("schedule.json#" + _pointer("instances", id), inst, "part_id")
            self.part_prov[id] = p
            if inst.part_id.value is None:
                self.provenance[_pointer("inputs", "schedule", "instances", id, "part_id")] = p
                continue
            if inst.part_id.value not in self.inputs.parts:
                raise SchemaError(f"{id}: unknown part {inst.part_id.value}")
            self.parts[id] = self.inputs.parts[inst.part_id.value]
        for id, sp in sorted(self.splices.items()):
            if id in self.schedule.instances or id != sp.id or sp.part_id not in self.inputs.parts:
                raise SchemaError(f"{id}: invalid splice ID or part")
            c = self.schedule.conductors.get(sp.conductor_id)
            if c is None or c.splice_part_ids.value is not None and sp.part_id not in c.splice_part_ids.value:
                raise SchemaError(f"{id}: splice part not admitted for {sp.conductor_id}")
            p = _facts("schedule.json#" + _pointer("conductors", sp.conductor_id), c, "splice_part_ids")
            self.parts[id] = self.inputs.parts[sp.part_id]
            self._set_frame(id, Frame(sp.origin_mm, sp.basis) if c.splice_part_ids.value is not None else None, p)
        for i, m in enumerate(self.enclosure.fixed_mounts):
            self._set_mount(m.id, self.case_id, m, f"parts.json#/enclosure/fixed_mounts/{i}")
        self.walls = {}
        for id, w in sorted(self.enclosure.walls.items()):
            path = "parts.json#" + _pointer("enclosure", "walls", id)
            f, p = _frame(w.inner_surface, path + "/inner_surface")
            mount = self.mounts.get(w.mount_id)
            if mount is None or mount[1].kind != "wall" or f is not None and mount[2] is not None and f != mount[2]:
                raise SchemaError(f"{id}: fixed wall mount disagrees with inner surface")
            if mount[2] is None:
                f = None
            wall = w, f, p, path
            self.walls[w.mount_id] = wall
            ids = w.shell_volume_ids.value
            self.provenance[_pointer("inputs", "enclosure", "walls", id, "shell_volume_ids")] = _facts(path, w, "shell_volume_ids")
            for local in ids or ():
                self.wall_shells[f"{self.case_id}:{local}"] = wall
        for id, part in sorted(self.parts.items()):
            for i, m in enumerate(part.mounts):
                self._set_mount(f"{id}:{m.id}", id, m, self._part_path(id) + f"/mounts/{i}")
        for i, v in enumerate(self.enclosure.worn_keepouts):
            self.worn_source[v.id] = i, v
        for id, inst in sorted(self.schedule.instances.items()):
            if inst.role in ("strap_button", "battery_adapter") and id not in self.enclosure.hand_offs:
                raise SchemaError(f"{id}: missing hand-off definition")
            if inst.role in ("gland_mast", "gland_leg", "gland_key", "gland_bat", "usb_passthrough", "master_switch", "breather") and id not in self.inputs.rules.penetrations:
                raise SchemaError(f"{id}: missing penetration definition")
        for obstacle in ("strap", "saddle", "frame"):
            if f"{self.case_id}:{obstacle}" not in self.worn_source:
                raise SchemaError(f"{self.case_id}:{obstacle}: missing worn obstacle definition")
        self._check_bindings()
        for id in sorted(self.schedule.instances):
            self._resolve(id)
        for id, part in sorted(self.parts.items()):
            unknown = self._holes(id, part)
            unknown.update(r for s in part.services if s.kind == "tool" and s.target_id in unknown for r in s.reserve_ids)
            terminals = {o for t in part.terminals for option in t.options for o in option.occupied_volume_ids}
            used = {o for t in part.terminals for option in t.options for o in option.occupied_volume_ids
                    if TerminalRef(id, t.id, option.id, option.slot) in self.selected or id in self.splices}
            for i, v in enumerate(part.volumes):
                path = self._part_path(id) + f"/volumes/{i}"
                if v.id in unknown:
                    self.provenance[_pointer("solids", f"{id}:{v.id}")] = _merge(*(
                        self.provenance[_pointer("inputs", "parts", part.id, "holes", j)] for j in range(len(part.holes))))
                elif v.id not in terminals or v.id in used:
                    self._volume(id, v, path)
            self._extras(id)
        for field in ("base_free_cells", "lid_free_cells"):
            for i, v in enumerate(getattr(self.enclosure, field)):
                self._volume(self.case_id, v, f"parts.json#/enclosure/{field}/{i}", free=True)
        for id, (i, v) in sorted(self.worn_source.items()):
            f, s, p = self._worn_geometry(i, v)
            if f is None or s is None or v.states.value is None:
                self.worn_unknown[id] = v
                self.provenance[_pointer("unresolved_worn", id)] = p
            self._place("solids", id, v.owner_id, v.kind, f, s, _ZERO, v.states.value, p)
        for id, part in sorted(self.parts.items()):
            self._terminals(id, part)
            for i, definition in enumerate(part.services):
                self._service(id, definition, self._part_path(id) + f"/services/{i}")
            for i, definition in enumerate(part.motions):
                if id != self.case_id or definition.id != self.enclosure.lid_motion.id:
                    self._motion(id, definition, self._part_path(id) + f"/motions/{i}")
            for i, patch in enumerate(part.contact_patches):
                self._patch(id, patch, self._part_path(id) + f"/contact_patches/{i}")
        for i, patch in enumerate(self.enclosure.contact_patches):
            self._patch(self.case_id, patch, f"parts.json#/enclosure/contact_patches/{i}")
        self._motion(self.case_id, self.enclosure.lid_motion, "parts.json#/enclosure/lid_motion", lid=True)
        free = tuple(sorted(self.free, key=lambda v: v.key))
        patches = tuple(sorted(self.patches, key=lambda p: p.id))
        for field, values in (("free_cells", (v.key for v in free)), ("contact_patches", (p.id for p in patches))):
            for i,key in enumerate(values):
                self.provenance[_pointer(field, i)] = self.provenance.pop(_pointer(field, key))
        return Scene(self.inputs, self.placement, dict(sorted(self.frames.items())), dict(sorted(self.solids.items())),
                     free, self.terminals, dict(sorted(self.services.items())),
                     dict(sorted(self.motions.items())), patches,
                     dict(sorted(self.portals.items())), dict(sorted(self.splices.items())),
                     dict(sorted(self.worn_unknown.items())), dict(sorted(self.provenance.items())))


def _axis(frame, axis):
    return transform(Frame(_ZERO, frame.basis), axis)


def build_scene(inputs: Inputs, placement: Placement, splices: Mapping[ID, SplicePlacement]) -> Scene:
    holds.require_clear()
    return _Builder(inputs, placement, splices).build()


def add_splices(scene: Scene, splices: Mapping[ID, SplicePlacement]) -> Scene:
    holds.require_clear()
    return _Builder(scene.inputs, scene.placement, splices).build()
