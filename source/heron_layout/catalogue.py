"""Load the source catalogue, resolve its schedule and admit a private freeze."""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Mapping
from dataclasses import dataclass, fields
from math import fsum, pi
from pathlib import Path
import re

from . import codec, holds, model as m
from .model import ApprovedException, ExceptionScope, FrozenInputs, ID, Inputs, Schedule

_POSITIVE = frozenset(("battery_positive", "supply", "branch_positive"))
_FUSIBLE = frozenset(("main_fuse", "branch_fuse_block", "factory_inline_protection"))
_DT = {"dt6_box": m.DT6_CAVITIES, "dt6_harness": m.DT6_CAVITIES,
       "dt8_box": m.DT8_CAVITIES, "dt8_harness": m.DT8_CAVITIES}
_PENETRATIONS = {"gland_mast": "pg16", "gland_leg": "pg16", "gland_key": "pg16", "gland_bat": "pg16",
                 "master_switch": "switch", "usb_passthrough": "usb_cap", "breather": "breather"}
_MAKER_SOURCES = frozenset(("manufacturer_spec", "manufacturer_drawing"))
_DATE = re.compile(r"\b(?:\d{4}-\d{2}-\d{2}|\d{1,2} [A-Za-z]{3,9} \d{4})\b")
_QUOTE = re.compile(r'"[^"\n]+"|“[^”\n]+”')
_REQUIREMENTS = "requirements/"
_SCOPE_SOURCE = "requirements/06-decisions.md#"
_STUD_STACK = "selected-hv-stud-stack"
_STUD_LANDINGS = (("sense-stack-pickup", "hv_bar", "hv_plus"),
                  ("sense-high-side", "resistor", "sense-hv-high"))


def _need(condition, subject, discrepancy):
    if not condition:
        raise m.SchemaError(f"{subject}: {discrepancy}")


def _value(fact):
    return None if fact is None else fact.value


def _keys(mapping, ids, subject):
    for key in ids:
        _need(key in mapping, subject, f"unknown reference {key!r}")


def _unique(items, subject):
    found = set()
    for item in items:
        _need(item not in found, subject, f"duplicate {item!r}")
        found.add(item)
    return found


def _local(items):
    result = {x.id: x for x in items}
    _need(len(result) == len(items), "local records", "duplicate local ID")
    for key in result:
        _need(":" not in key, key, "part-local ID cannot contain a colon")
    return result


def _mapped(items, field="id"):
    for k, v in items.items():
        _need(k == getattr(v, field), k, f"key does not match {field}")


def _numbers(value, subject, low=0.0, *, strict=False):
    for x in value:
        _need(x > low if strict else x >= low, subject, "numeric value outside domain")


def _min(fact, subject, bound=0.0, *, strict=False):
    val = _value(fact)
    if val is not None:
        _numbers((val,), subject, bound, strict=strict)


def _interval(value, subject, *, low=None):
    if value is not None:
        _need(value[0] <= value[1] and (low is None or value[0] >= low), subject, "invalid interval")


def _axis(fact, subject):
    val = _value(fact)
    if val is not None:
        _need(codec.is_unit_vector(val), subject, "expected unit axis")


def _facts(value, path=""):
    if isinstance(value, m.Fact):
        yield path, value
        if value.value is not None:
            yield from _facts(value.value, path + "/value")
    elif type(value) in m._RECORD_TYPES:
        for field in fields(value):
            yield from _facts(getattr(value, field.name), codec.pointer_child(path, field.name))
    elif isinstance(value, Mapping):
        for k, v in value.items():
            yield from _facts(v, codec.pointer_child(path, k))
    elif isinstance(value, tuple):
        for i, v in enumerate(value):
            yield from _facts(v, codec.pointer_child(path, i))


def _pointer(docs, locator):
    name, sep, pointer = locator.partition("#")
    _need(sep and name in docs and (not pointer or pointer.startswith("/")), locator, "not a source document pointer")
    target = docs[name]
    ancestors = []
    for raw in pointer.split("/")[1:]:
        _need(not re.search(r"~(?![01])", raw), locator, "invalid RFC 6901 escape")
        key = raw.replace("~1", "/").replace("~0", "~")
        ancestors.append(target)
        if type(target) is dict:
            _need(key in target, locator, "unknown provenance pointer")
            target = target[key]
        elif type(target) is list:
            _need(len(key) <= 9 and re.fullmatch(r"0|[1-9][0-9]*", key) and int(key) < len(target), locator, "invalid provenance index")
            target = target[int(key)]
        else:
            raise m.SchemaError(f"{locator}: provenance pointer enters a scalar")
    return target, ancestors


def _physical_requirement(loc, value, rules, status="requirement"):
    if status == "approved_decision" and loc.startswith("parts.json#") and loc.endswith("/conditions/nominal_ohm"):
        return False  # Choosing a nominal value does not prove a resistance minimum.
    if loc.startswith("parts.json#"):
        return ("/ratings/" in loc or "/observations/" in loc or loc.endswith("/insulation") or
                (type(value) in (int, float) or isinstance(value, tuple) and value and
                 type(value[0]) in (int, float, tuple)) and not loc.endswith(("/bend_multiplier", "/allowed_turns")))
    if loc.startswith("rules.json#/protection/"):
        key = loc.rpartition("/")[2]
        return key in {"layout_derate_factor", "closed_box_derate_factor", "fuse_continuous_fraction",
                       "temperature_loading_factor", "fuse_temperature_range_c"}
    if loc.startswith("rules.json#/derates/"):
        return loc.endswith("/factor")
    if loc.startswith("rules.json#/current_cases/") and loc.endswith("/bound_a"):
        key = loc.split("/")[2].replace("~1", "/").replace("~0", "~")
        case = rules.current_cases.get(key)
        return case is not None and case.question == "continuous_enforced"
    return False


def _source_status(fact, sources, loc, rules):
    src = sources.get(fact.source_id)
    _need(src is not None, loc, f"unknown source {fact.source_id!r}")
    if fact.status == "measured":
        _need(src.kind == "measurement" and fact.value is not None, loc, "measured requires a non-null measurement fact")
    elif fact.status == "user_reported":
        _need(src.kind == "user_statement", loc, "user_reported requires a dated direct user quote")
    elif fact.status == "approved_decision":
        _need(src.kind == "decision", loc, "approved_decision requires a decision source")
        _need(not _physical_requirement(loc, fact.value, rules, fact.status), loc,
              "approved_decision is not evidence of a physical property or rating")
    elif fact.status == "datasheet":
        _need(src.kind in _MAKER_SOURCES, loc, "datasheet requires a manufacturer source")
    elif fact.status == "requirement":
        _need(src.kind == "requirement", loc, "requirement status requires a requirement source")
        _need(not _physical_requirement(loc, fact.value, rules), loc, "requirement is not evidence of a physical property or rating")


def _provenance(inputs, docs):
    src = inputs.sources
    _mapped(src)
    for k, s in src.items():
        _need(s.locator.strip() and s.note.strip(), k, "empty source locator or note")
        if s.kind == "decision":
            _need(s.revision and s.revision.strip() and s.note.endswith("layout only"), k, "decision revision or layout scope missing")
        elif s.kind == "user_statement":
            _need(re.split(r"[#:]", s.locator, maxsplit=1)[0] in
                  (_REQUIREMENTS + "00-user-instructions.md", _REQUIREMENTS + "06-decisions.md")
                  and _DATE.search(" ".join((s.locator, s.revision or "", s.note))) and _QUOTE.search(s.note),
                  k, "user_statement must cite dated words quoted in 00 or 06")
    documents = {k + ".json": v for k, v in docs.items()}
    ledger = {}
    for name, records in (("parts", {"enclosure": inputs.enclosure, "parts": inputs.parts, "wire_profiles": inputs.wire_profiles}),
                          ("schedule", inputs.schedule), ("rules", inputs.rules), ("approval", inputs.approval)):
        for ptr, fact in _facts(records):
            loc = name + ".json#" + ptr
            _source_status(fact, src, loc, inputs.rules)
            val, _ = _pointer(documents, loc)
            ledger[id(val)] = loc, fact
    deps = {}
    for loc, fact in ledger.values():
        links = set()
        for ptr in fact.inputs:
            obj, parents = _pointer(documents, ptr)
            owner = ledger.get(id(obj)) or next((ledger[id(p)] for p in reversed(parents) if id(p) in ledger), None)
            if owner is not None:
                links.add(owner[0])
        deps[loc] = links
    _acyclic(deps, "provenance pointers")


def _acyclic(graph, subject):
    active, done = set(), set()
    for start in graph:
        if start in done:
            continue
        stack = [(start, iter(graph[start]))]
        active.add(start)
        while stack:
            node, children = stack[-1]
            nxt = next(children, None)
            if nxt is None:
                stack.pop()
                active.remove(node)
                done.add(node)
            elif nxt not in done and nxt in graph:
                _need(nxt not in active, nxt, f"cycle in {subject}")
                active.add(nxt)
                stack.append((nxt, iter(graph[nxt])))


def _solid(solid, loc):
    if solid is None:
        return
    if isinstance(solid, m.BoxFacts):
        lo, hi = solid.lo_mm.value, solid.hi_mm.value
        if lo is not None and hi is not None:
            _need(all(a < b for a, b in zip(lo, hi)), loc, "box is empty or inverted")
    elif isinstance(solid, m.CylinderFacts):
        a, b = solid.a_mm.value, solid.b_mm.value
        _min(solid.radius_mm, loc, strict=True)
        _need(a is None or b is None or a != b, loc, "zero cylinder length")
    elif solid.vertices_mm.value is not None:
        _need(len(solid.vertices_mm.value) >= 4, loc, "convex needs at least four vertices")


def _ratings(part):
    consumed = set()
    for key, rating in part.ratings.items():
        loc = f"{part.id}/ratings/{key}"
        if _value(rating.min) is not None and _value(rating.max) is not None:
            _interval((rating.min.value, rating.max.value), loc)
        if rating.purpose == "limit":
            pair = rating.quantity, rating.applies_to
            _need(pair in m.RATING_CONSUMERS, loc, f"no consumer for {pair}")
            _need(pair not in consumed, loc, f"duplicate limit for {pair}")
            _need(any(x is not None for x in (rating.min, rating.max, rating.code)), loc, "limit has no bound")
            consumed.add(pair)


def _motion(motion, volumes, loc):
    _keys(volumes, motion.moving_volume_ids, loc)
    _axis(motion.axis, loc)
    shift = motion.kind == "translate"
    _need((motion.travel_mm is not None) == shift and (motion.sweep_rad is not None) != shift, loc, "motion parameters contradict motion kind")
    _min(motion.travel_mm if shift else motion.sweep_rad, loc, strict=True)


def _mount(mount, volumes, loc):
    _keys(volumes, (mount.seat_id,), loc)
    seat_kind = volumes[mount.seat_id].kind
    _need(seat_kind in ("mount_seat", "flange") or mount.kind == "board" and seat_kind == "board",
          loc, "invalid mount seat kind")
    if mount.allowed_turns.value is not None:
        turns = _unique(mount.allowed_turns.value, loc)
        _need(turns and turns <= {0, 1, 2, 3}, loc, "invalid or empty turn set")
    if mount.support_outline.value is not None:
        _need(bool(mount.support_outline.value), loc, "empty support outline")


def _xy_turn(vector, turns):
    x, y, z = vector
    return ((x, y, z), (-y, x, z), (-x, -y, z), (y, -x, z))[turns]


def _rotation_signature(part, turns):
    def known(fact):
        _need(fact.value is not None, part.id, "rotation period requires known symmetry geometry")
        return fact.value

    def vector(fact):
        return _xy_turn(known(fact), turns)

    def shape(solid):
        if isinstance(solid, m.BoxFacts):
            a, b = vector(solid.lo_mm), vector(solid.hi_mm)
            return "box", tuple(map(min, zip(a, b))), tuple(map(max, zip(a, b)))
        if isinstance(solid, m.CylinderFacts):
            return "cylinder", tuple(sorted((vector(solid.a_mm), vector(solid.b_mm)))), known(solid.radius_mm)
        vertices = [_xy_turn(p, turns) for p in known(solid.vertices_mm)]
        return "convex", tuple(sorted(tuple(sorted(vertices[i] for i in face)) for face in solid.faces))

    def inflation(fact):
        return tuple(map(abs, vector(fact)))

    def mount_signature(mount):
        u, v, w = map(lambda axis: _xy_turn(axis, turns), known(mount.frame.basis))

        def in_plane(x, y):
            return tuple(fsum((a*x, b*y)) for a, b in zip(u, v))

        outline = tuple(in_plane(x, y) for x, y in known(mount.support_outline))
        cycle = min(outline[i:] + outline[:i] for i in range(len(outline)))
        axes = frozenset(in_plane(*_xy_turn((1.0, 0.0, 0.0), t)[:2]) for t in known(mount.allowed_turns))
        return mount.id, vector(mount.frame.origin_mm), w, cycle, axes

    pinned_kinds = {"reserve", "hot_zone", "external_keepout", "bundle_lane", "portal", "cutout", "mount_seat"}
    pinned_volumes = {v.id for v in part.volumes if v.kind in pinned_kinds}
    pinned_volumes.update(mount.seat_id for mount in part.mounts)
    pinned_volumes.update(h.fastener_id for h in part.holes if h.fastener_id is not None)
    for patch in part.contact_patches:
        pinned_volumes.update((patch.a_volume_id, patch.b_volume_id))
    for service in part.services:
        pinned_volumes.update((service.target_id, *service.reserve_ids))
    for motion in part.motions:
        pinned_volumes.update(motion.moving_volume_ids)
    for t in part.terminals:
        for option in t.options:
            pinned_volumes.update(option.occupied_volume_ids)
    # Unreferenced identical solids may exchange places; a named interface cannot.
    geometry = sorted((v.id if v.id in pinned_volumes else "", v.kind, v.states.value or (),
                       v.owner_terminal or "", shape(v.solid), inflation(v.inflate_mm or part.tolerance_mm))
                      for v in part.volumes)
    terminals = tuple((vector(t.contact_mm), tuple((vector(o.wire_exit_mm), vector(o.outward_axis)) for o in t.options))
                      for t in part.terminals)
    holes = sorted((vector(h.centre_mm), vector(h.axis), () if h.slot_end_mm is None else vector(h.slot_end_mm),
                    known(h.diameter_mm), h.fastener_id or "", known(h.pilot_only)) for h in part.holes)
    patches = tuple((shape(x.patch), vector(x.normal)) for x in part.contact_patches)
    motions = tuple((vector(x.origin_mm), vector(x.axis)) for x in part.motions)
    services = tuple(vector(s.axis) if s.axis is not None else () for s in part.services)
    return (inflation(part.tolerance_mm), geometry, terminals, tuple(map(mount_signature, part.mounts)),
            holes, patches, motions, services)


def _rotation_symmetry(part):
    period = part.rotation_period_turns.value
    _need(period in (1, 2, 4), part.id, "invalid rotation period")
    if period < 4:
        _need(_rotation_signature(part, 0) == _rotation_signature(part, period),
              part.id, f"rotation period {period} does not preserve geometry, terminals, mounts and reserves")


def _part_records(parts, wire, instances, states):
    _mapped(parts)
    _mapped(wire)
    local = {}
    for pid, part in parts.items():
        _need(":" not in pid, pid, "part ID cannot contain a colon")
        _ratings(part)
        if _CONVERTER_ROLES.intersection(part.role_tags.value or ()):
            supply = {n for e in part.internal_edges if e.kind == "isolated_channel" for n in (e.a_node, e.b_node)}
            terminals = {t.id for t in part.terminals if t.electrical_node not in supply}
            ports = [_value(part.observations.get(k)) for k in _RETURN_PORTS]
            for key, terminal in zip(_RETURN_PORTS, ports):
                _need(terminal is None or terminal in terminals, f"{part.id}/{key}", "not a return terminal")
            _need(ports[0] is None or ports[0] != ports[1], part.id, "converter input and output return terminals coincide")
        _need(part.role_tags.value and set(part.role_tags.value) <= m.PART_ROLES, pid, "unknown or absent part role")
        if part.tolerance_mm.value is not None:
            _numbers(part.tolerance_mm.value, pid)
        volumes, terminals, service, mounts, motions, holes, patches = (
            _local(getattr(part, k)) for k in ("volumes", "terminals", "services", "mounts", "motions", "holes", "contact_patches"))
        local[pid] = volumes, terminals, service, mounts
        for obj in volumes.values():
            _need(obj.kind != "free_cell", f"{pid}:{obj.id}", "free cells belong to the enclosure")
            _solid(obj.solid, f"{pid}:{obj.id}")
            _keys(states, obj.states.value or (), f"{pid}:{obj.id}")
            if obj.owner_terminal is not None:
                _keys(terminals, (obj.owner_terminal,), f"{pid}:{obj.id}")
            if _value(obj.inflate_mm) is not None:
                _numbers(obj.inflate_mm.value, f"{pid}:{obj.id}")
        for obj in mounts.values():
            _mount(obj, volumes, f"{pid}:{obj.id}")
        for obj in motions.values():
            _motion(obj, volumes, f"{pid}:{obj.id}")
        for obj in holes.values():
            loc = f"{pid}:{obj.id}"
            _axis(obj.axis, loc)
            _min(obj.diameter_mm, loc, strict=True)
            if obj.fastener_id is not None:
                _need(obj.fastener_id in volumes and volumes[obj.fastener_id].kind == "fastener", loc, "invalid hole fastener")
        for obj in patches.values():
            loc = f"{pid}:{obj.id}"
            _keys(volumes, (obj.a_volume_id,), loc)
            _need(obj.b_volume_id in volumes or obj.b_volume_id in ("@seat", "@terminal"), loc, "unresolved patch pair")
            _axis(obj.normal, loc)
            _min(obj.max_engagement_mm, loc)
            _solid(obj.patch, loc)
        for terminal in terminals.values():
            loc = f"{pid}:{terminal.id}"
            _min(terminal.capacity, loc, strict=True)
            for op in _local(terminal.options).values():
                o = f"{loc}:{op.id}"
                _need(op.slot >= 0, o, "negative stack slot")
                _need(op.termination_id in parts and bool(set(parts[op.termination_id].role_tags.value or ()) & {"termination", "dt_contact"}), o, "unknown or untyped termination")
                _axis(op.outward_axis, o)
                for fact in (op.required_straight_mm, op.on_stock_mm, op.pre_exit_path_mm):
                    _min(fact, o)
                _keys(wire, op.allowed_profiles.value or (), o)
                _keys(volumes, op.occupied_volume_ids, o)
                _keys(patches, op.mating_patch_ids, o)
        for key, lead in part.lead_specs.items():
            _keys(terminals, (key,), pid)
            _keys(wire, (lead.profile_id.value,), f"{pid}:{key}")
            _keys(instances, lead.retained_instance_ids, f"{pid}:{key}")
            if _value(lead.factory_terminal) is not None:
                _keys(terminals, (lead.factory_terminal.value,), f"{pid}:{key}")
            _min(lead.available_mm, f"{pid}:{key}")
        for obj in service.values():
            loc = f"{pid}:{obj.id}"
            _need(obj.target_id in volumes.keys() | terminals.keys() | holes.keys() | mounts.keys()
                  or obj.target_id == "hand-off-envelope" and obj.kind in ("battery_release", "strap_access"), loc, "unknown service target")
            _keys(states, (obj.state,), loc)
            _keys(volumes, obj.reserve_ids, loc)
            if obj.motion_id is not None:
                _keys(motions, (obj.motion_id,), loc)
            _axis(obj.axis, loc)
            _min(obj.min_travel_mm, loc)
        for edge in part.internal_edges:
            _keys(part.ratings, edge.rating_ids, pid)
        _rotation_symmetry(part)
    for pid, (_, _, services, _) in local.items():
        for obj in services.values():
            for target in obj.order_after:
                if ":" in target:
                    inst, _, key = target.partition(":")
                    _need(inst in instances and key in local[instances[inst].part_id.value][2], f"{pid}:{obj.id}", f"unresolved service prerequisite {target}")
                else:
                    _need(target in services, f"{pid}:{obj.id}", f"unresolved service prerequisite {target}")
    for p in wire.values():
        _min(p.awg, p.id, strict=True)
        _min(p.od_mm, p.id, strict=True)
        _min(p.od_tolerance_mm, p.id)
        if p.od_mm.value is not None and p.od_tolerance_mm.value is not None:
            _need(p.od_mm.value > p.od_tolerance_mm.value, p.id, "nonpositive lower OD")
        for fact in (p.base_ampacity_a, p.bend_multiplier, p.voltage_rating_vdc):
            _min(fact, p.id, strict=True)
    return local


def _is_exact(fact, sources, statuses=("measured",)):
    source = sources.get(fact.source_id) if fact is not None else None
    if source is None or fact.value is None or fact.status not in statuses:
        return False
    return source.kind == "measurement" if fact.status == "measured" else source.kind in _MAKER_SOURCES


def _actual(fact, inputs, loc, *, envelope=False):
    if _value(fact) is not None:
        valid = _is_exact(fact, inputs.sources, ("measured", "datasheet") if envelope else ("measured",))
        _need(valid, loc, "installed fact requires a measurement (exact documented envelope also allowed)")


def _enclosure(inputs, local, states):
    e, inst = inputs.enclosure, inputs.schedule.instances
    _keys(inputs.parts, (e.part_id.value,), "enclosure")
    _need(sum(x.role == "enclosure" and x.part_id.value == e.part_id.value for x in inst.values()) == 1, "enclosure", "missing or competing enclosure instance")
    vols = local[e.part_id.value][0]
    fixed = _local(e.fixed_mounts)
    for k, f in fixed.items():
        _mount(f, vols, k)
    _mapped(e.walls)
    _need(set(e.walls) == set(e.worn_frames) == set(m.WALL_IDS), "enclosure", "requires the four side wall and worn-frame keys")
    shell = []
    for k, w in e.walls.items():
        _need(w.mount_id in fixed and fixed[w.mount_id].kind == "wall" and fixed[w.mount_id].frame == w.inner_surface, k, "wall mount must use the same sourced inner frame")
        _keys(vols, w.shell_volume_ids.value or (), k)
        shell.extend(w.shell_volume_ids.value or ())
        _actual(w.thickness_mm, inputs, k + "/thickness_mm")
        _interval(w.thickness_mm.value, k, low=0)
        _min(w.exterior_scenario_mm, k, strict=True)
        if w.exterior_scenario_mm.source_id == "exterior_scenario":
            _need(w.exterior_scenario_mm.status == "unverified", k, "exterior scenario is not an observed wall figure")
        _min(w.min_edge_mm, k)
        if w.inner_surface.basis.value is not None:
            _, v, n = w.inner_surface.basis.value
            sign = 1 if k.endswith("NEG") else -1
            _need(v == (0, 0, 1) and n == ((sign, 0, 0) if k[0] == "X" else (0, sign, 0)), k, "datum does not use vertical +Z and inward wall normal")
    _unique(shell, "wall shell membership")
    _keys(vols, e.lid_volume_ids.value or (), "enclosure lid")
    _motion(e.lid_motion, vols, "enclosure lid")
    _need(set(e.lid_motion.moving_volume_ids) == set(e.lid_volume_ids.value or ()), "enclosure lid", "lid motion volume set differs")
    for cell in _local((*e.base_free_cells, *e.lid_free_cells)).values():
        _need(cell.kind == "free_cell", cell.id, "not a free_cell")
        _solid(cell.solid, cell.id)
        _keys(states, cell.states.value or (), cell.id)
    _keys(inst, e.fixed_poses, "enclosure fixed poses")
    worn = {v.id: v for v in e.worn_keepouts}
    _need(len(worn) == len(e.worn_keepouts), "worn_keepouts", "duplicate worn volume")
    case = next(x.id for x in inst.values() if x.role == "enclosure")
    _keys(worn, (f"{case}:{suffix}" for suffix in ("strap", "saddle", "frame")), "worn_keepouts")
    for k, v in worn.items():
        _keys(inst, (v.owner_id,), k)
        _need(k.partition(":")[0] == v.owner_id and ":" in k, k, "worn record not qualified by owner")
        _need((v.solid is None and v.unknown is not None) or (v.solid is not None and v.frame is not None and v.unknown is None), k, "unresolved worn-solid record shape")
        _solid(v.solid, k)
        _keys(states, v.states.value or (), k)
        if v.wall_id is not None:
            _keys(e.walls, (v.wall_id,), k)
    _mapped(e.hand_offs, "instance_id")
    _need(set(e.hand_offs) == {i.id for i in inst.values() if i.role in ("strap_button", "battery_adapter")}, "hand_offs", "missing or extra hand-off record")
    for k, h in e.hand_offs.items():
        battery = inst[k].role == "battery_adapter"
        _need(k not in e.fixed_poses and inst[k].mount_ids.value == (), k, "hand-off cannot have an independent pose")
        _need((h.release_travel_mm is not None) == battery, k, "wrong release fact applicability")
        reserve = worn.get(h.reserve_id)
        _need(reserve is not None and reserve.kind == "reserve" and reserve.wall_id is None and
              inst[reserve.owner_id].role == ("gland_bat" if battery else "gland_key"), k, "incorrect hand-off reserve owner or binding")
        for name in ("position_mm", "envelope_mm", "release_travel_mm", "cable_length_mm", "cable_od_mm"):
            _actual(getattr(h, name), inputs, f"{k}/{name}", envelope=name == "envelope_mm")
    return fixed


def _part_of(inputs, instance_id):
    return inputs.parts[inputs.schedule.instances[instance_id].part_id.value]


def _lead_definition(part, terminal):
    """Find stock by its device terminal, including a retained factory termination."""
    if part is not None:
        if terminal in part.lead_specs:
            return terminal, part.lead_specs[terminal]
        for key, lead in sorted(part.lead_specs.items()):
            if _value(lead.factory_terminal) == terminal:
                return key, lead
    return None, None


def _limit(part, quantity, applies_to):
    return next((r for r in part.ratings.values() if r.purpose == "limit" and (r.quantity, r.applies_to) == (quantity, applies_to)), None)


def _binding_checks(inputs, local, fixed):
    s = inputs.schedule
    _mapped(s.landings)
    _mapped(s.conductors)
    _mapped(s.branches)
    parents, services = {}, {}
    mounts = set(fixed)
    for iid, inst in s.instances.items():
        mounts.update(f"{iid}:{k}" for k in local[inst.part_id.value][3])
        for k, svc in local[inst.part_id.value][2].items():
            services[f"{iid}:{k}"] = tuple(x if ":" in x else f"{iid}:{x}" for x in svc.order_after)
    _acyclic(services, "service prerequisites")
    for iid, inst in s.instances.items():
        _need(inst.mount_ids.value is not None, iid, "missing mount choices")
        _unique(inst.mount_ids.value, iid)
        _keys(mounts, inst.mount_ids.value, iid)
        parents[iid] = tuple(x.partition(":")[0] for x in inst.mount_ids.value if ":" in x)
    _acyclic(parents, "parent mount choices")
    choices = {}
    for lid, land in s.landings.items():
        _keys(s.instances, (land.instance_id,), lid)
        part = _part_of(inputs, land.instance_id)
        terms = local[part.id][1]
        if land.choices.value is None:
            choices[lid] = ()
            continue
        _need(land.choices.value, lid, "empty landing candidate set")
        _unique(land.choices.value, lid)
        refs = []
        for c in land.choices.value:
            _keys(terms, (c.terminal_id,), lid)
            terminal = terms[c.terminal_id]
            op = next((o for o in terminal.options if o.id == c.exit_option_id), None)
            _need(op is not None and op.slot == c.slot, lid, f"unresolved option or slot: {c.terminal_id}:{c.exit_option_id}:{c.slot}")
            refs.append((terminal, op))
        choices[lid] = tuple(refs)

    def stock_at(lid):
        part = _part_of(inputs, s.landings[lid].instance_id)
        return {_value(lead.profile_id) for terminal, _ in choices[lid]
                if (lead := _lead_definition(part, terminal.id)[1]) is not None} if part.lead_specs else ()

    used = defaultdict(set)
    used_landings = set()
    for cid, wire in s.conductors.items():
        _keys(s.landings, (wire.a_landing_id, wire.b_landing_id), cid)
        _need(wire.a_landing_id != wire.b_landing_id, cid, "conductor repeats one landing")
        lin = {wire.a_landing_id, wire.b_landing_id}
        _need(not lin & used_landings, cid, f"physical landing used by several conductors: {sorted(lin & used_landings)}")
        used_landings.update(lin)
        role, profile = wire.role.value, wire.profile_id.value
        ends = (wire.a_landing_id, wire.b_landing_id)
        left, right = (stock_at(lid) for lid in ends)
        _need(not (left and right), cid, "two factory leads on one conductor are not defined")
        stock = left or right
        if role is not None:
            _need(profile in inputs.wire_profiles, cid, "unknown or null wire profile")
            p = inputs.wire_profiles[profile]
            _need(role == "usb" or p.awg is not None and p.base_ampacity_a is not None, cid, "wire profile requires AWG and base ampacity")
            for lid in ends:
                land = s.landings[lid]
                if role in _POSITIVE or role == "return":
                    _need(land.node_id in m.POWER_NODES, lid, f"unknown power/return node {land.node_id!r}")
                _need(bool(choices[lid]), cid, f"no resolved choices for {lid}")
                for terminal, option in choices[lid]:
                    allowed = option.allowed_profiles.value or ()
                    _need(profile in allowed or any(pid in allowed for pid in stock),
                          lid, f"profile {profile} not rated for selected option, and no factory replacement admitted")
                    if s.instances[land.instance_id].role in _DT:
                        used[land.instance_id].add(terminal.id)
        if role in _POSITIVE:
            _need(wire.paired_return_id.value is not None, cid, "Power conductor is missing its required return")
        if role is not None and wire.paired_return_id.value is not None:
            ret = s.conductors.get(wire.paired_return_id.value)
            _need(ret is not None and ret.role.value == "return" and role != "return", cid, "invalid paired return")
        _keys(inputs.rules.waypoints, wire.via.value or (), cid)
        _unique(wire.via.value or (), cid)
        for wp in wire.via.value or ():
            _need(inputs.rules.waypoints[wp].conductor_id == cid, cid, f"foreign waypoint {wp}")
        for pid in wire.splice_part_ids.value or ():
            _need(pid in inputs.parts and "splice" in inputs.parts[pid].role_tags.value, cid, f"unapproved splice class {pid}")
    stud_edges, stud_fault = _stud_stack_binding(s)
    _need(stud_fault is None, _STUD_STACK, stud_fault)
    if stud_edges:
        for lid, _, node in _STUD_LANDINGS:
            _need(choices[lid] and all(t.electrical_node == node for t, _ in choices[lid]),
                  lid, "stud-stack choices must terminate on the prescribed electrical node")
            used_landings.add(lid)
    candidates = defaultdict(dict)
    for lid in used_landings:
        land = s.landings[lid]
        if choices[lid]:
            candidates[land.instance_id][lid] = {(t.id, op.slot) for t, op in choices[lid]}
    for iid, matching in candidates.items():
        _require_matching(matching, iid, "landing capacity")
    for bid, b in s.branches.items():
        _keys(s.instances, (b.fuse_instance_id,), bid)
        exits = {out for _, out in b.pair_candidates.value or ()}
        terminals = [choices[land.id] for land in s.landings.values()
                     if land.id in used_landings and land.instance_id == b.fuse_instance_id and land.node_id == b.load_node_id]
        _need(len(terminals) == 1 and {t.electrical_node for t, _ in terminals[0]} == exits,
              bid, "branch load candidates do not match the complete physical fuse pairs")
    _dt_records(inputs, local, used)
    return choices


def _stud_stack_binding(schedule):
    """Bind the single conditional joint without assuming any placement."""
    nodes = {_STUD_LANDINGS[0][2], _STUD_LANDINGS[1][2]}
    markers, links = [], []
    for i, edge in enumerate(schedule.fixed_connections):
        if _value(edge.condition) == _STUD_STACK:
            markers.append(i)
        if {edge.a_node, edge.b_node} == nodes:
            links.append(i)
    if not markers and not any(id in schedule.landings for id, _, _ in _STUD_LANDINGS):
        return (), None
    indices = tuple(sorted(set(markers) | set(links)))
    for id, role, node in _STUD_LANDINGS:
        landing = schedule.landings.get(id)
        instance = schedule.instances.get(landing.instance_id) if landing is not None else None
        if instance is None or instance.role != role or landing.node_id != node:
            return indices, "Stud stack requires both prescribed landings on their specified roles and nodes"
    if len(links) != 1 or markers != links or schedule.fixed_connections[links[0]].kind != "common":
        return indices, "Stud stack requires exactly one common edge marked selected-hv-stud-stack"
    return indices, None


def _require_matching(candidates, subject, domain):
    assigned = {}
    by_item = {}
    for item in sorted(candidates, key=lambda k: (len(candidates[k]), k)):
        queue = [item]
        prior = {}
        found = None
        for key in queue:
            for option in sorted(candidates[key]):
                if option in prior:
                    continue
                prior[option] = key
                owner = assigned.get(option)
                if owner is None:
                    found = option
                    break
                queue.append(owner)
            if found is not None:
                break
        _need(found is not None, subject, f"{domain} has no simultaneous assignment at {item}")
        while found is not None:
            key = prior[found]
            assigned[found] = key
            found, by_item[key] = by_item.get(key), found


def _dt_records(inputs, local, used):
    s = inputs.schedule
    _mapped(s.dt_assemblies, "housing_instance_id")
    _need(set(s.dt_assemblies) == {i.id for i in s.instances.values() if i.role in _DT}, "DT", "missing or extra housing assembly")
    hardware = set()
    for iid, a in s.dt_assemblies.items():
        inst = s.instances[iid]
        valid = set(_DT[inst.role])
        box_side = inst.role.endswith("_box")
        contacts, plugs, outside = set(a.contacts_by_cavity), set(a.plugs_by_cavity), set(a.outside_profile_by_cavity)
        _need(not (contacts & plugs) and contacts | plugs <= valid, iid, "DT cavity appears twice or is out of range")
        terms = local[inst.part_id.value][1]
        _need(contacts <= set(terms), iid, f"contact has no housing terminal: {sorted(contacts - set(terms))}")
        _need(used[iid] <= contacts, iid, f"scheduled DT cavity is missing a contact: {sorted(used[iid] - contacts)}")
        if box_side:
            _need(not outside, iid, "outside_profile_by_cavity is not valid on a box half")
        else:
            _need(outside == contacts - used[iid], iid, f"outside_profile_by_cavity mismatch: missing {sorted(contacts - used[iid] - outside)}, extra {sorted(outside - (contacts - used[iid]))}")
            parents = [(mount.partition(":")[0], mount.partition(":")[2]) for mount in inst.mount_ids.value]
            _need(len(parents) == 1 and parents[0][0] in s.dt_assemblies and
                  s.instances[parents[0][0]].role == inst.role.replace("_harness", "_box"), iid, "no compatible box-side mate")
            obox = s.dt_assemblies[parents[0][0]]
            _need(contacts == set(obox.contacts_by_cavity) and plugs == set(obox.plugs_by_cavity), iid, "mated halves disagree on populated cavities")
        for cav, profile in a.outside_profile_by_cavity.items():
            if profile.value is not None:
                _keys(inputs.wire_profiles, (profile.value,), f"{iid}:{cav}")
        for typ, entries in (("dt_contact", a.contacts_by_cavity), ("dt_cavity_plug", a.plugs_by_cavity),
                             ("dt_wedge", {"wedge": a.wedge_instance_id})):
            for target, fact in entries.items():
                key = fact.value
                obj = s.instances.get(key)
                position = obj.mount_ids.value if obj is not None else ()
                owner, _, mount_id = position[0].partition(":") if len(position) == 1 else ("", "", "")
                _need(obj is not None and obj.role == typ and owner == iid and mount_id == target,
                      f"{iid}:{target}", "incompatible DT hardware or mount")
                _need(key not in hardware, key, "DT hardware used more than once")
                hardware.add(key)
                if typ == "dt_contact":
                    part = _part_of(inputs, key)
                    _need(any(op.termination_id == part.id for op in terms[target].options), f"{iid}:{target}",
                          "installed contact does not match housing terminal option")
                    _need(all(_limit(part, q, "contact") is not None for q in ("crimp_awg", "current_a"))
                          and (_limit(part, "insulation_mm", "contact") is not None
                               or _limit(_part_of(inputs, iid), "insulation_mm", "contact") is not None),
                          key, "DT contact or housing has no required rating scope")
    _need(hardware == {iid for iid, obj in s.instances.items() if obj.role in ("dt_contact", "dt_wedge", "dt_cavity_plug")},
          "DT hardware", "orphan contact, wedge or plug instance not bound to an assembly")


def _check_panel(inputs, rule, part):
    loc = rule.instance_id
    _need(rule.bearing_face.value in ("inner", "outer"), loc, "missing bearing_face")
    _need(rule.bearing_face.value == ("inner" if rule.role == "master_switch" else "outer"), loc, "unexpected bearing_face for interface")
    expected = _limit(part, "wall_thickness_mm", "panel")
    if rule.wall_thickness_mm.value is not None:
        _need(_rating_range(expected) == rule.wall_thickness_mm.value, loc, "panel accepted range missing from or contradicts part rating")
        _need(_is_exact(rule.wall_thickness_mm, inputs.sources, ("datasheet", "measured")),
              loc, "panel range requires exact documented or measured evidence")
    _interval(rule.wall_thickness_mm.value, loc, low=0)
    _need((rule.cutout_flat_u_mm is not None) == (rule.interface.value == "usb_cap"), loc, "USB flat applicability")
    _min(rule.cutout_flat_u_mm, loc, strict=True)
    _actual(rule.installed_interior_mm, inputs, loc + "/installed_interior_mm", envelope=True)
    if rule.installed_interior_mm.value is not None:
        _numbers(rule.installed_interior_mm.value, loc, strict=True)


def _qualified_volume(loc, s, local, kind):
    owner, sep, name = loc.partition(":")
    _need(sep and owner in s.instances, loc, "expected qualified volume key")
    part = s.instances[owner].part_id.value
    volume = local[part][0].get(name)
    _need(volume is not None and volume.kind == kind, loc, f"expected {kind} volume")
    return volume


def _thermal_target(target, inst):
    owner, sep, suffix = target.partition(":")
    _need(sep and owner in inst and suffix in m.THERMAL_TARGET_SUFFIXES, target, "undeclared thermal target")
    if suffix in ("wearer-back", "exterior", "lid-open-touch"):
        _need(inst[owner].role == "enclosure", target, "touch surface requires enclosure owner")


def _rule_bindings(inputs, local):
    r, s = inputs.rules, inputs.schedule
    inst = s.instances
    _need("inner_wall_datum_allowance_mm" in r.limits, "inner_wall_datum_allowance_mm", "required datum allowance is missing")
    _min(r.limits["inner_wall_datum_allowance_mm"], "inner_wall_datum_allowance_mm")
    _mapped(r.penetrations, "instance_id")
    _need(r.penetrations.keys() == {i.id for i in inst.values() if i.role in _PENETRATIONS}, "penetrations", "missing or extra penetration")
    for iid, pen in r.penetrations.items():
        part = _part_of(inputs, iid)
        _, _, services, _ = local[part.id]
        role = inst[iid].role
        _need(role == pen.role and pen.interface.value == _PENETRATIONS[role], iid, "wrong penetration interface or role")
        _qualified_volume(iid + ":" + pen.cutout_id, s, local, "cutout")
        gland = pen.interface.value == "pg16"
        _need((pen.portal_id is not None) == gland, iid, "wrong portal applicability")
        if gland:
            _qualified_volume(iid + ":" + pen.portal_id, s, local, "portal")
        _keys(services, pen.service_ids, iid)
        _check_panel(inputs, pen, part)
        if pen.permitted_worn_faces.value is not None:
            _unique(pen.permitted_worn_faces.value, iid)
    for tab in (r.bundles, r.waypoints, r.loops, r.derates, r.touch_criteria, r.thermal.steps):
        _mapped(tab)
    for bid, b in r.bundles.items():
        _keys(inst, (b.mount_instance_id,), bid)
        _keys(s.conductors, b.member_ids.value or (), bid)
        _unique(b.member_ids.value or (), bid)
        for name in b.local_lane_volume_ids:
            _qualified_volume(f"{b.mount_instance_id}:{name}", s, local, "bundle_lane")
        for fact in (b.sleeve_od_mm, b.pack_limit_mm, b.clamp_distance_mm):
            _min(fact, bid, strict=True)
    for key, w in r.waypoints.items():
        _keys(inst, (w.mount_instance_id,), key)
        _keys(s.conductors, (w.conductor_id,), key)
        _need(key in (s.conductors[w.conductor_id].via.value or ()), key, "conductor does not list waypoint")
        _axis(w.local_axis, key)
        _min(w.straight_before_mm, key)
        _min(w.straight_after_mm, key)
        if w.portal_id is not None:
            _qualified_volume(f"{w.mount_instance_id}:{w.portal_id}", s, local, "portal")
        if w.bundle_id is not None:
            b = r.bundles.get(w.bundle_id)
            _need(b is not None and b.mount_instance_id == w.mount_instance_id and w.conductor_id in (b.member_ids.value or ()), key, "wrong waypoint bundle binding")
    for key, lp in r.loops.items():
        _keys(r.penetrations, (lp.gland_id,), key)
        _qualified_volume(f"{lp.gland_id}:{lp.reserve_id}", s, local, "reserve")
        _keys(s.conductors, lp.members.value or (), key)
        mast = inst[lp.gland_id].role == "gland_mast"
        _need((lp.clamp_max_mm is not None) == mast, key, "only the mast has a clamp_max_mm key (and must have it)")
        if mast:
            rule = r.limits.get("mast_clamp_max_mm")
            _need(_value(rule) is not None and lp.clamp_max_mm.value == rule.value, key, "mast clamp disagrees with guarded limit")
        for fact in (lp.min_extra_mm, lp.min_recoverable_mm, lp.clamp_max_mm):
            _min(fact, key, strict=True)
    _need({lp.gland_id for lp in r.loops.values()} == {i.id for i in inst.values() if i.role in ("gland_mast","gland_leg","gland_key")},
          "loops", "expected mast, leg and KEY loop bindings")
    for key, d in r.derates.items():
        _keys(inputs.wire_profiles, d.profile_ids.value or (), key)
        _keys(r.bundles, d.bundle_ids.value or (), key)
        _interval(d.temperature_range_c.value, key)
    t = r.thermal
    _keys(inst, t.required_instance_ids.value or (), t.id)
    for fact, kind in ((t.hot_zone_ids, "hot_zone"), (t.required_reserve_ids, "reserve")):
        for ref in fact.value or ():
            _qualified_volume(ref, s, local, kind)
    for key, members in t.reserve_occupant_ids.items():
        _qualified_volume(key, s, local, "reserve")
        _keys(inst, members.value or (), key)
    for check in t.orientation_checks:
        _keys(inst, (check.instance_id,), t.id)
        _axis(check.local_axis, check.instance_id)
        _min(check.max_deviation_rad, check.instance_id)
    for check in t.contact_checks:
        for ref in (check.a_face_id, check.b_face_id):
            name, _, facet = ref.rpartition(":")
            owner, _, solid = name.partition(":")
            _need(bool(facet) and owner in inst and solid in local[inst[owner].part_id.value][0], ref, "unresolved contact face")
        _axis(check.match_axis, t.id)
    for step in t.steps.values():
        _keys(r.touch_criteria, step.touch_criteria_ids, step.id)
        for target in step.target_limits:
            _thermal_target(target, inst)
    for estimate in t.estimates:
        _thermal_target(estimate.target_id, inst)
        _interval(estimate.range_c.value, estimate.target_id)
    for touch in r.touch_criteria.values():
        for target in touch.target_ids.value or ():
            _thermal_target(target, inst)
        if touch.approval_source_id is not None:
            _keys(inputs.sources, (touch.approval_source_id,), touch.id)
    p = r.protection
    for name, role in (("main_fuse_instance_id", "main_fuse"), ("main_holder_instance_id", "main_fuse_holder"), ("switch_instance_id", "master_switch")):
        obj = inst.get(getattr(p, name))
        _need(obj is not None and obj.role == role, name, f"expects instance with role {role}")
    _keys(inst, p.selectivity_order.value or (), "selectivity order")
    _keys(inputs.sources, p.characteristic_source_ids.value or (), "protection characteristics")


@dataclass(frozen=True, slots=True)
class _Edge:
    owner: str
    a: str
    b: str
    kind: str
    amps: float | None


class _Copper:
    def __init__(self):
        self.parent = {}

    def net(self, node):
        parent = self.parent
        while node in parent:
            if parent[node] in parent:
                parent[node] = parent[parent[node]]
            node = parent[node]
        return node

    def join(self, a, b):
        a, b = sorted((self.net(a), self.net(b)))
        if a != b:
            self.parent[b] = a


_LVD_POLES = (("switched_plus", "lvd_load_plus"), ("battery_minus", "gnd_star"))
_NO_LVD_CUTOFF = "Battery loop lacks a valid directed LVD cutoff"
_GUARDED_TERMINAL_ROLES = {
    "battery_plus": ("battery", "battery_adapter", "main_fuse", "main_fuse_holder"),
    "main_fused_plus": ("main_fuse", "main_fuse_holder", "master_switch"),
    "switched_plus": ("master_switch", "lvd"),
    "battery_minus": ("battery", "battery_adapter", "lvd"),
}
_RETURN_NODES = ("battery_minus", "gnd_star", "logic-return", "nano-return", "audio-return",
                 "five-body-in-minus", "five-body-out-minus")
_POWER_RAILS = ("battery_plus", "main_fused_plus", "switched_plus", "lvd_load_plus", "hv_plus",
                "out_24v", "out_9v", "out_5v", "nano_vin", "br_body", "br_neck_head", "br_leg_l", "br_leg_r")


def _resistor_paths(inputs, pending, powered, returns, sense_pair):
    """Orient resistors from energized copper, without ever supplying a return."""
    energized = set(powered)
    sense_roots = set()
    while pending:
        ready = [item for item in pending if item[2] in energized or item[3] in energized]
        if not ready:
            break
        for item in ready:
            pending.remove(item)
            edge, owner, a, b = item
            line, load = (a, b) if a in energized else (b, a)
            instance = inputs.schedule.instances.get(owner)
            part = inputs.parts.get(instance.part_id.value) if instance is not None else None
            ratings = [(key, rating) for key, rating in part.ratings.items()
                       if (rating.quantity, rating.applies_to, rating.purpose) ==
                       ("resistance_ohm", "whole_part", "limit")] if part else ()
            key, rating = ratings[0] if len(ratings) == 1 else (None, None)
            nominal = rating.conditions.get("nominal_ohm") if rating is not None else None
            source = inputs.sources.get(nominal.source_id) if nominal is not None else None
            sense = (instance is not None and instance.role == "resistor" and (line, load) == sense_pair and
                     source is not None and source.kind == "decision" and nominal.status == "approved_decision")
            if sense or line in sense_roots:
                sense_roots.add(load)
            proven = rating is not None and _is_exact(rating.min, inputs.sources, ("datasheet", "measured"))
            limited = proven or sense or line in sense_roots
            yield edge, line, load, limited, proven, key, rating
            if load not in returns:
                energized.add(load)


def _open_lvd_common(schedule, owner, line, load, kind):
    instance = schedule.instances.get(owner)
    return kind == "common" and instance is not None and instance.role == "lvd" and (
        (line, load) in _LVD_POLES or (load, line) in _LVD_POLES)


def _upstream_faults(inputs, root, node, physical):
    """K25: check edges, wires and terminals on the four guarded copper sets."""
    schedule, plan = inputs.schedule, inputs.rules.protection
    path = (
        ("battery_plus", "battery_adapter", "main_fuse_holder", "battery_positive"),
        ("main_fused_plus", "main_fuse_holder", "master_switch", "supply"),
        ("switched_plus", "master_switch", "lvd", "supply"),
        ("battery_minus", "battery_adapter", "lvd", "return"),
    )
    stages = defaultdict(list)
    for stage, *_ in path:
        stages[root(stage)].append(stage)
    principal = {
        (plan.main_fuse_instance_id, "battery_plus", "main_fused_plus", "fuse"),
        (plan.switch_instance_id, "main_fused_plus", "switched_plus", "switch"),
    }
    seen = set()
    cutoff = False
    for owner, a, b, kind, ref in physical:
        touched = {stage for node in (a, b) for stage in stages.get(root(node), ())}
        if not touched:
            continue
        signature = (owner, a, b, kind)
        board = schedule.instances.get(owner)
        if _open_lvd_common(schedule, owner, a, b, kind):
            a, b = next(pole for pole in _LVD_POLES if pole in ((a, b), (b, a)))
            signature = (owner, a, b, kind)
        allowed = (signature in principal or board is not None and board.role == "lvd" and
                   kind in ("lvd", "common") and (a, b) in _LVD_POLES)
        if not allowed or signature in seen or not touched.issubset((a, b)):
            yield (owner or "fixed connection", *sorted(touched)), "Unauthorized internal connection ahead of the LVD cutoff", ref
        elif kind == "lvd" and root(a) != root(b):
            cutoff = True
        seen.add(signature)
    if not cutoff:
        boards = sorted(iid for iid, instance in schedule.instances.items() if instance.role == "lvd")
        yield (*boards, "battery_minus", "gnd_star"), _NO_LVD_CUTOFF, "schedule.json#/instances"

    permitted = {stage: (frozenset((first, last)), role) for stage, first, last, role in path}
    wires = set()
    for id, conductor in sorted(schedule.conductors.items()):
        a, b = (schedule.landings.get(lid) for lid in (conductor.a_landing_id, conductor.b_landing_id))
        if a is None or b is None:
            continue
        touched = {stage for land in (a, b) for stage in stages.get(root(land.node_id), ())}
        if not touched:
            continue
        endpoint_roles = frozenset(schedule.instances[land.instance_id].role
                                  for land in (a, b) if land.instance_id in schedule.instances)
        stage = next(iter(touched)) if len(touched) == 1 else None
        role = conductor.role.value
        if (stage is None or stage in wires or endpoint_roles != permitted[stage][0] or
                role is not None and role != permitted[stage][1]):
            yield (id, *sorted(touched)), "Unauthorized load or connection ahead of the LVD cutoff", (
                "schedule.json#/conductors" + codec.pointer_child("", id))
        else:
            wires.add(stage)
    for stage, *_ in path:
        if stage not in wires:
            yield (stage,), "Missing scheduled battery path wire", "schedule.json#/conductors"

    def unauthorized(node_id, role):
        touched = stages.get(root(node_id))
        return tuple(sorted(stage for stage in touched if role not in _GUARDED_TERMINAL_ROLES[stage])) if touched else ()

    terminal_fault = "unauthorized terminal ahead of the cutoff"
    for iid, instance in sorted(schedule.instances.items()):
        part = inputs.parts.get(instance.part_id.value)
        if part is None:
            continue
        for i, terminal in enumerate(part.terminals):
            bad = unauthorized(node(iid, terminal.electrical_node), instance.role)
            if bad:
                yield (iid, terminal.id, *bad), terminal_fault, (
                    "parts.json#/parts" + codec.pointer_child("", part.id) + f"/terminals/{i}")
    for id, landing in sorted(schedule.landings.items()):
        instance = schedule.instances.get(landing.instance_id)
        bad = unauthorized(landing.node_id, instance.role if instance is not None else None)
        if bad:
            yield (id, landing.instance_id, *bad), terminal_fault, (
                "schedule.json#/landings" + codec.pointer_child("", id))


class _Trace:
    def __init__(self, inputs, choices):
        self.inputs = inputs
        s = inputs.schedule
        copper = self.copper = _Copper()
        declared = {l.node_id for l in s.landings.values()}
        declared.update(n for e in s.fixed_connections for n in (e.a_node, e.b_node))
        landing_nets = defaultdict(set)
        for key, land in s.landings.items():
            options = choices[key]
            logical = {t.electrical_node for t, _ in options}
            if len(logical) == 1:
                terminal_net, = logical
                if terminal_net not in m.POWER_NODES:
                    landing_nets[land.instance_id, terminal_net].add(land.node_id)

        def node(owner, key):
            if key in m.POWER_NODES:
                return key
            aliases = landing_nets.get((owner, key), ())
            _need(len(aliases) <= 1, f"{owner}:{key}", "ambiguous instance-local node binding")
            if aliases:
                return next(iter(aliases))
            return key if key in declared else f"{owner}:{key}"

        self.node = node

        def plain_edge(owner, definition, part):
            if definition.kind != "fuse":
                amps = None
            else:
                ratings = [part.ratings[k] for k in definition.rating_ids
                           if part.ratings[k].quantity == "current_a"]
                _need(len(ratings) <= 1, owner, "fuse edge has multiple current rating IDs")
                amps = _value(ratings[0].max) if ratings else None
                _need(amps is None or amps > 0, owner, "invalid fuse rating")
            return _Edge(owner, node(owner, definition.a_node), node(owner, definition.b_node), definition.kind, amps)

        logical = []
        physical = []
        candidates = {}
        for iid, i in sorted(s.instances.items()):
            part = _part_of(inputs, iid)
            if i.role == "branch_fuse_block":
                candidates[iid] = {(e.a_node, e.b_node) for e in part.internal_edges if e.kind == "fuse"}
            for index, definition in enumerate(part.internal_edges):
                e = plain_edge(iid, definition, part)
                physical.append((e.owner, e.a, e.b, e.kind,
                                 "parts.json#/parts" + codec.pointer_child("", part.id) + f"/internal_edges/{index}"))
                if not (i.role == "branch_fuse_block" and e.kind == "fuse"):
                    logical.append(e)
        for index, e in enumerate(s.fixed_connections):
            _need(not e.rating_ids and e.kind != "fuse", "fixed connection", "fuse edges and rating IDs need an owning instance")
            e = plain_edge("", e, None)
            logical.append(e)
            physical.append((e.owner, e.a, e.b, e.kind, f"schedule.json#/fixed_connections/{index}"))
        guarded = _Copper()
        for e in logical:
            if e.kind == "common":
                copper.join(e.a, e.b)
                if not _open_lvd_common(s, e.owner, e.a, e.b, e.kind):
                    guarded.join(e.a, e.b)
        for c in s.conductors.values():
            if c.role.value is not None:
                a, b = (s.landings[lid].node_id for lid in (c.a_landing_id, c.b_landing_id))
                copper.join(a, b)
                guarded.join(a, b)
        for subjects, reason, ref in _upstream_faults(inputs, guarded.net, node, physical):
            raise m.SchemaError(f"{', '.join(subjects)}: {reason} ({ref})")

        self.branches = defaultdict(list)
        physical_used = defaultdict(dict)
        for b in s.branches.values():
            owner = b.fuse_instance_id
            pairs = b.pair_candidates.value
            fuses = candidates.get(owner)
            _need(pairs and fuses and set(pairs) <= fuses, b.id, "branch candidates must be complete physical fuse pairs")
            _unique(pairs, b.id)
            supply = {copper.net(node(owner, a)) for a, _ in pairs}
            _need(len(supply) == 1, b.id, "branch candidates use different upstream copper sets")
            _need(b.fuse_rating_a.value is not None and b.fuse_rating_a.value > 0, b.id, "branch fuse rating is null or invalid")
            _need(b.load_node_id in declared, b.id, "branch load node is not scheduled")
            e = _Edge(owner, next(iter(supply)), copper.net(b.load_node_id), "fuse", b.fuse_rating_a.value)
            logical.append(e)
            self.branches[owner].append(e)
            physical_used[owner][b.id] = set(pairs)
        for i, edges in candidates.items():
            alternatives = physical_used[i]
            _need(set().union(*alternatives.values()) == edges, i, "branch fuse candidates omitted")
            _require_matching(alternatives, i, "branch fuse pairs")
        self.incoming = defaultdict(list)
        self.leaving = defaultdict(list)
        self.fuse_values = defaultdict(set)
        self.feeds = defaultdict(list)
        self.terminal_nets = {}
        for iid, instance in s.instances.items():
            part = _part_of(inputs, iid)
            terms = self.terminal_nets[iid] = {copper.net(node(iid, t.electrical_node)) for t in part.terminals}
            terms.update(copper.net(l.node_id) for l in s.landings.values() if l.instance_id == iid and l.choices.value)
            if instance.role == "battery":
                positive = {copper.net(node(iid, t.electrical_node)) for t in part.terminals if t.electrical_node == "battery_plus"}
                for net in positive:
                    self.feeds[net].append((iid, None))
        branch_outputs = set()
        resistors = []
        for e in logical:
            if e.kind == "common":
                continue
            a, b = copper.net(e.a), copper.net(e.b)
            _need(a != b, e.owner or a, f"shorted {e.kind} edge")
            resolved = _Edge(e.owner, a, b, e.kind, e.amps)
            if e.kind == "resistor":
                resistors.append((resolved, e.owner, a, b))
                continue
            self.leaving[a].append(resolved)
            if e.kind in ("switch", "lvd", "fuse"):
                self.incoming[b].append(resolved)
            if e.kind == "isolated_channel":
                self.feeds[b].append((e.owner, a))
            if e.kind == "fuse" and e.amps is not None:
                self.fuse_values[e.owner].add(e.amps)
                if e.owner in self.branches:
                    _need(b not in branch_outputs, e.owner, "distinct branch outputs joined in one copper set")
                    branch_outputs.add(b)
        for iid, branches in self.branches.items():
            self.fuse_values[iid].add(fsum(e.amps for e in branches))
        returns = {copper.net(node) for node in _RETURN_NODES}
        power = {copper.net(node) for node in _POWER_RAILS} | self.incoming.keys()
        power.update(net for net, feeds in self.feeds.items() if any(s.instances[iid].role in
                     {"battery", "conv_24v", "conv_9v", "conv_5v"} for iid, _ in feeds))
        power.difference_update(returns)
        sense = (copper.net("hv_plus"), copper.net("sense_limited"))
        for e, line, load, limited, *_ in _resistor_paths(inputs, resistors, power, returns, sense):
            if load in returns:
                continue
            trace = _Edge(e.owner, line, load, "resistor", None)
            self.leaving[line].append(trace)
            self.incoming[load].append(trace)
            if limited:
                self.feeds[load].append((e.owner, line))
            else:
                power.add(load)
        for e, _, a, b in resistors:  # Non-power signal paths keep their declared orientation.
            self.feeds[b].append((e.owner, a))
            self.leaving[a].append(e)
        self.power = power

    def upstream(self, net, subject):
        visited, edges = set(), []
        while self.incoming[net]:
            incoming = self.incoming[net]
            _need(net not in visited, subject, "cycle in upstream trace")
            _need(len(incoming) == 1, subject, "multiple upstream edges enter the copper set")
            visited.add(net)
            edge, = incoming
            edges.append(edge)
            net = edge.a
        _need(len(self.feeds[net]) == 1, subject, f"positive copper set {net!r} has no unique feeding instance")
        return self.feeds[net][0], edges

    def supply_range(self, supply_net, iid, subject):
        if supply_net is not None:
            (iid, _), _ = self.upstream(supply_net, subject)
        rating = _limit(_part_of(self.inputs, iid), "operating_vdc", "output")
        return _rating_range(rating)

    def enforceable(self, iid, supply_net, scopes, subject):
        part = _part_of(self.inputs, iid)
        if not _read_label(part, self.inputs.sources):
            return None
        limits = [rating for scope in scopes
                  if (rating := _limit(part, "current_limit_a", scope)) is not None
                  and _is_exact(rating.max, self.inputs.sources, ("datasheet", "measured"))]
        if not limits:
            return None
        domain = self.supply_range(supply_net, iid, subject)
        if domain is None:
            return None
        bounds = [r.max.value for r in limits if _limiter_conditions(r, domain)]
        return (min(bounds), domain) if bounds else None


def _rating_range(rating):
    if rating is not None and _value(rating.min) is not None and _value(rating.max) is not None:
        return rating.min.value, rating.max.value
    return None


def _read_label(part, sources):
    return all(_is_exact(f, sources) and sources[f.source_id].kind == "measurement" and
               "label" in (sources[f.source_id].locator + sources[f.source_id].note).lower() for f in (part.mfr, part.mpn))


def _limiter_conditions(rating, domain):
    def cond(k):
        return _value(rating.conditions.get(k))
    lo, hi = cond("vin_min_vdc"), cond("vin_max_vdc")
    if lo is None and hi is None:
        lo = hi = cond("vin_vdc") if "vin_vdc" in rating.conditions else cond("vdc")
    cold, hot = cond("temperature_min_c"), cond("temperature_max_c")
    return (type(lo) is float and type(hi) is float and lo <= domain[0] <= domain[1] <= hi and
            type(cold) is float and type(hot) is float and cold <= hot and
            isinstance(cond("regime"), str) and bool(cond("regime")))


_CONVERTER_ROLES = frozenset(("conv_24v", "conv_9v", "conv_5v"))
_RETURN_PORTS = ("input_return_terminal", "output_return_terminal")


def _return_side(part, landing):
    """Resolve a physical return port; ambiguous terminal choices do not establish a side."""
    choices = {c.terminal_id for c in landing.choices.value or ()}
    return next((index for index, key in enumerate(_RETURN_PORTS)
                 if choices and {_value(part.observations.get(key))} == choices), None)


def _power_directions(inputs, powered):
    """Orient scheduled wires away from their physical sources, before collapsing copper."""
    s = inputs.schedule
    graph = defaultdict(set)
    endpoints = {}
    roots = set()

    def attach(a, b):
        graph[a].add(b)
        graph[b].add(a)

    def point(landing):
        instance = s.instances.get(landing.instance_id)
        part = inputs.parts.get(_value(instance.part_id)) if instance is not None else None
        choices = {choice.terminal_id for choice in landing.choices.value or ()}
        local = {t.electrical_node for t in part.terminals if t.id in choices} if part is not None else set()
        node = next(iter(local)) if len(local) == 1 else landing.node_id
        return landing.instance_id, node

    for iid, instance in s.instances.items():
        part = inputs.parts.get(instance.part_id.value)
        for e in part.internal_edges if part is not None else ():
            if e.kind == "common":
                attach((iid, e.a_node), (iid, e.b_node))
            elif e.kind in ("fuse", "switch", "lvd", "isolated_channel"):
                # The main fuse element and its holder have separate records, not a wire between them.
                owner = inputs.rules.protection.main_holder_instance_id if iid == inputs.rules.protection.main_fuse_instance_id else iid
                roots.add((owner, e.b_node))
        if instance.role == "battery_adapter":
            roots.add((iid, "battery_plus"))
    for id in powered:
        c = s.conductors[id]
        a, b = s.landings.get(c.a_landing_id), s.landings.get(c.b_landing_id)
        if a is not None and b is not None:
            endpoints[id] = a, b, point(a), point(b)
            attach(endpoints[id][2], endpoints[id][3])
    distances = dict.fromkeys(roots, 0)
    queue = list(roots)
    for point in queue:
        for nxt in graph[point]:
            if nxt not in distances:
                distances[nxt] = distances[point] + 1
                queue.append(nxt)
    result = {}
    for id, (a, b, left, right) in endpoints.items():
        l, r = distances.get(left, float("inf")), distances.get(right, float("inf"))
        if l == r:
            # A branch assignment names its own output even if its physical cavity is still a choice.
            if s.instances[a.instance_id].role == "branch_fuse_block" != s.instances[b.instance_id].role:
                result[id] = a, b
            elif s.instances[b.instance_id].role == "branch_fuse_block" != s.instances[a.instance_id].role:
                result[id] = b, a
            elif s.instances[a.instance_id].role == "hv_bar" != s.instances[b.instance_id].role:
                result[id] = a, b
            elif s.instances[b.instance_id].role == "hv_bar" != s.instances[a.instance_id].role:
                result[id] = b, a
        else:
            result[id] = (a, b) if l < r else (b, a)
    return result


def _device_supplies(directions):
    return {(first.instance_id, last.instance_id) for first, last in directions.values()}


def _current_bindings(inputs, choices):
    s, r = inputs.schedule, inputs.rules
    g = _Trace(inputs, choices)
    _mapped(r.current_cases)
    for key, case in r.current_cases.items():
        ids = case.limiter_ids.value
        _need(ids, key, "missing limiter instances")
        _keys(s.instances, ids, key)
        _unique(ids, key)
        _interval(case.voltage_range_vdc.value, key, low=0)
        _min(case.bound_a, key, strict=True)
        _min(case.duration_s, key, strict=True)
        _min(case.fault_estimate_a, key, strict=True)
        roles = {s.instances[i].role for i in ids}
        if case.question == "fuse_sizing":
            _need(case.kind in ("upstream_source", "independent_branches") and roles <= _FUSIBLE and case.duration_s is None and
                  case.bound_a.value is not None and len(ids) == 1, key, "contradictory fuse_sizing kind, limiter or bound")
            _need(case.bound_a.value in g.fuse_values[ids[0]], key, "fuse_sizing bound is not its fuse rating or the full branch sum")
        elif case.question == "continuous_enforced":
            _need(not roles & _FUSIBLE and case.duration_s is None and len(ids) == 1, key, "continuous limiter cannot be a fuse or multiple instances")
            if case.bound_a.value is None:
                _need(case.bound_a.status == "unverified", key, "null enforced bound must be unverified")
            else:
                _need(_read_label(_part_of(inputs, ids[0]), inputs.sources), key, "non-null enforced bound requires a measured unit label")
        elif case.question in ("fault_duty", "closing_inrush"):
            _need(case.kind == "upstream_source", key, "fault or closing-inrush case requires upstream_source kind")
        else:
            raise m.SchemaError(f"{key}: unknown current question {case.question!r}")
    pairs = defaultdict(list)
    returns_at = defaultdict(set)
    incoming_loads = defaultdict(set)
    passive = _FUSIBLE | {"battery_adapter", "main_fuse_holder", "master_switch", "lvd", "hv_bar", "factory_connector", "resistor"}
    power = g.power
    directions = _power_directions(inputs, (c.id for c in s.conductors.values()
                                            if c.role.value in _POSITIVE or
                                            g.copper.net(s.landings[c.a_landing_id].node_id) in power))
    device_supplies = _device_supplies(directions)
    for c in s.conductors.values():
        if c.role.value == "return":
            for lid in (c.a_landing_id, c.b_landing_id):
                owner = s.landings[lid].instance_id
                if s.instances[owner].role != "gnd_bar":
                    returns_at[owner].add(c.id)
    by_wire = {}
    enforced_case_ids = set()
    deferred_returns = set()
    deferred_cases = set()
    for cid, c in s.conductors.items():
        if c.role.value is None:
            # Loading admits unresolved wires for inspection; freeze refuses them.
            # Do not call their dependent return or limiter orphaned before that.
            if c.paired_return_id.value is not None:
                deferred_returns.add(c.paired_return_id.value)
            deferred_cases.update(c.current_case_ids.value or ())
            continue
        ids = c.current_case_ids.value or ()
        _keys(r.current_cases, ids, cid)
        _unique(ids, cid)
        cases = tuple(r.current_cases[i] for i in ids)
        _need(all(k.question in ("continuous_enforced", "fuse_sizing") for k in cases), cid, "conductor lists fault-duty or inrush case")
        by_wire[cid] = cases
        if c.paired_return_id.value is not None:
            pairs[c.paired_return_id.value].append(c)
        first, last = s.landings[c.a_landing_id], s.landings[c.b_landing_id]
        copper_set = g.copper.net(first.node_id)
        if c.role.value == "return" and copper_set not in power:
            continue
        if c.role.value not in _POSITIVE and copper_set not in power:
            for case in cases:
                iid = case.limiter_ids.value[0]
                _need(case.question == "continuous_enforced" and copper_set in g.terminal_nets[iid],
                      cid, "non-power current case does not name a terminal on this copper set")
                if case.bound_a.value is not None:
                    supplies = {a for k, a in g.feeds[copper_set] if k == iid}
                    supplies.update(e.a for e in g.leaving[copper_set] if e.owner == iid and e.kind == "resistor")
                    _need(len(supplies) == 1, cid, "non-power enforced case has no identified feeder")
                    selected = g.enforceable(iid, next(iter(supplies)), ("output", "whole_part"), cid)
                    _need(selected is not None and selected == (case.bound_a.value, case.voltage_range_vdc.value),
                          cid, "non-power enforced case does not match documented limiter")
                    enforced_case_ids.add(case.id)
            continue
        _need(c.role.value in _POSITIVE | {"sense"}, cid, "signal or return wire is connected to a power copper set")
        _need(cases and all(case.kind != "signal" for case in cases), cid, "missing power current case or signal case on power")
        (feeder, supply), crossed = g.upstream(copper_set, cid)
        direction = directions.get(cid)
        if direction is not None:
            _, last = direction
            if s.instances[last.instance_id].role not in passive:
                incoming_loads[last.instance_id].add(cid)
                _need(returns_at[last.instance_id], cid, "powered destination has no return")
            paired_id = c.paired_return_id.value
            if paired_id is not None:
                ret = s.conductors.get(paired_id)
                if ret is not None:
                    for side, pos in zip((1, 0), direction):
                        if s.instances[pos.instance_id].role not in _CONVERTER_ROLES:
                            continue
                        part = _part_of(inputs, pos.instance_id)
                        for lid in (ret.a_landing_id, ret.b_landing_id):
                            land = s.landings[lid]
                            if land.instance_id == pos.instance_id:
                                port = _return_side(part, land)
                                _need(port is None or port == side, cid, "named return is on the opposite converter port")
        candidates = []
        for index, edge in enumerate(crossed):
            if edge.kind in ("switch", "lvd"):
                result = g.enforceable(edge.owner, edge.a, ("output", "input", "whole_part"), cid)
                if result is not None:
                    candidates.append((result[0], index, edge.owner, result[1]))
        result = g.enforceable(feeder, supply, ("output", "whole_part"), cid)
        if result is not None:
            candidates.append((result[0], len(crossed), feeder, result[1]))
        continuous = [k for k in cases if k.question == "continuous_enforced"]
        fuses = [e for e in crossed if e.kind == "fuse"]
        if candidates:
            amps, _, iid, domain = min(candidates)
            _need(len(continuous) == 1 and continuous[0].limiter_ids.value == (iid,) and
                  continuous[0].bound_a.value == amps and continuous[0].voltage_range_vdc.value == domain, cid,
                  f"enforced case must name {iid} at {amps} A over {domain}")
            enforced_case_ids.add(continuous[0].id)
        elif fuses:
            _need(not continuous, cid, "null or unqualified enforced case behind a series fuse")
        else:
            _need(len(continuous) == 1 and continuous[0].limiter_ids.value == (feeder,) and continuous[0].bound_a.value is None,
                  cid, f"missing null continuous bound for feeder {feeder}")
        sizing = [k for k in cases if k.question == "fuse_sizing"]
        rated = [e for e in fuses if e.amps is not None]
        expected = None
        if rated:
            e = rated[0]
            expected = e.owner, e.amps
        elif not fuses:
            outgoing = g.leaving[copper_set]
            if outgoing and all(e.kind == "fuse" for e in outgoing):
                owners = {e.owner for e in outgoing}
                _need(len(owners) == 1 and all(e.amps is not None for e in outgoing), cid, "cannot establish named downstream fuse rating sum")
                expected = next(iter(owners)), fsum(e.amps for e in outgoing)
        if expected is None:
            _need(not sizing, cid, "sizing case does not size a fuse on this trace")
        elif not rated:
            iid, amps = expected
            _need(len(sizing) == 1 and sizing[0].limiter_ids.value == (iid,) and sizing[0].bound_a.value == amps,
                  cid, f"missing required fuse_sizing case for {iid} at {amps} A")
    def power_terminations(wire):
        term_ids = {option.termination_id for lid in (wire.a_landing_id, wire.b_landing_id) for _, option in choices[lid]}
        term_ids.update(option.termination_id for pid in wire.splice_part_ids.value or () for terminal in inputs.parts[pid].terminals
                        for option in terminal.options)
        for pid in sorted(term_ids):
            rating = _limit(inputs.parts.get(pid), "current_a", "contact")
            _need(rating is not None and rating.max is not None, wire.id,
                  f"power termination {pid!r} needs a current_a/contact max fact, even when its value is unknown")
    for cid, cases in by_wire.items():
        wire = s.conductors[cid]
        if wire.role.value != "return":
            if wire.role.value in _POSITIVE or g.copper.net(s.landings[wire.a_landing_id].node_id) in power:
                power_terminations(wire)
            continue
        if cid in deferred_returns:
            continue
        owners = {s.landings[lid].instance_id for lid in (wire.a_landing_id, wire.b_landing_id)}
        mirrored = {c.id for c in pairs[cid]}
        signal = bool(mirrored) and all(s.conductors[id].role.value == "logic" for id in mirrored)
        if not signal:
            for owner in sorted(owners):
                # A wire returning one downstream load to this device cannot
                # carry the other loads on this device's supply side.
                if any((owner, other) in device_supplies for other in owners - {owner}):
                    continue
                incoming = incoming_loads[owner]
                unpaired_here = {id for id in incoming if s.conductors[id].paired_return_id.value not in returns_at[owner]}
                if len(returns_at[owner]) == 1 and s.instances[owner].role not in _CONVERTER_ROLES:
                    mirrored.update(incoming)
                else:
                    mirrored.update(unpaired_here or (incoming if not mirrored else ()))
        _need(mirrored, cid, "return inherits no positive or logic conductors")
        _need(not any(s.conductors[id].role.value == "logic" for id in mirrored) or signal, cid, "signal and power share a paired return")
        if signal:
            forbidden = {"gnd_bar", "lvd", "conv_24v", "conv_9v", "conv_5v", "factory_connector"}
            _need(not any(s.instances[k].role in forbidden for k in owners), cid, "signal return lands on a power terminal instance")
        else:
            power_terminations(wire)
        actual = {k.id for k in cases}
        expected = {k.id for id in mirrored for k in by_wire[id] if not signal or k.kind == "signal"}
        _need(actual == expected and (signal or all(k.kind != "signal" for k in cases)), cid,
              f"return current cases do not match associated positives; missing {sorted(expected - actual)}, extra {sorted(actual - expected)}")
    for key, case in r.current_cases.items():
        if case.question == "continuous_enforced" and case.bound_a.value is not None:
            _need(key in enforced_case_ids or key in deferred_cases, key, "enforced bound has no qualified scheduled use")


_LOWER = {
    "body_nominal_gap_mm": 3, "body_inflated_gap_mm": 2, "floor_wall_margin_mm": 5, "board_gap_mm": 1.27,
    "straight_surplus_mm": 2, "wire_gap_mm": 0.25, "bend_od_multiple": 6, "main_fuse_min_vdc": 58,
    "switch_min_switching_a": 25, "switch_min_switching_vdc": 42, "wg_test_s": 600,
}
_UPPER = {
    "max_turn_rad": pi / 2, "unfused_battery_plus_mm": 178, "mast_clamp_max_mm": 100,
    "wg_case_limit_c": 60, "battery_continuous_max_a": 7,
}


def _guards(inputs):
    rules = inputs.rules
    for bounds, lower in ((_LOWER, True), (_UPPER, False)):
        for name, bound in bounds.items():
            x = _value(rules.limits.get(name))
            _need(x is not None and (x >= bound if lower else 0 < x <= bound), name, f"guard is {'at least' if lower else 'at most'} {bound}")
    _need(_value(rules.limits.get("main_fuse_a")) == 10, "main_fuse_a", "guard requires exactly 10 A")
    branch_amps = {"br_body": 4.0, "br_neck_head": 3.0, "br_leg_l": 1.0, "br_leg_r": 1.0}
    branches = tuple(inputs.schedule.branches.values())
    _need(len(branches) == len(branch_amps) and {b.load_node_id for b in branches} == branch_amps.keys(),
          "branch fuses", "exactly the four approved branches must have fuses")
    for b in branches:
        _need(b.fuse_rating_a.value == branch_amps[b.load_node_id], b.id, "branch fuse does not match the approved value")
    p = rules.protection
    _need(p.layout_derate_factor.value is not None and 0 < p.layout_derate_factor.value <= .7,
          "layout_derate_factor", "guard is at most 0.7")
    _need(p.continuous_design_a.value is not None and 0 < p.continuous_design_a.value <= rules.limits["battery_continuous_max_a"].value,
          "continuous_design_a", "guard is at most the battery continuous limit")
    for obj in rules.penetrations.values():
        required = {"gland_mast": "up", "gland_leg": "down"}.get(obj.role)
        if required is not None:
            _need(obj.permitted_worn_faces.value == (required,), obj.instance_id, f"guard permits only {required}")
    case_targets = {f"{iid}:case" for iid, i in inputs.schedule.instances.items() if i.role == "conv_24v"}
    legacy = [step for step in rules.thermal.steps.values() if step.kind == "legacy_10min"]
    _need(len(legacy) == 1, rules.thermal.id, "exactly one guarded legacy_10min step required")
    step = legacy[0]
    duration = _value(step.duration_s)
    _need(duration is not None and duration >= rules.limits["wg_test_s"].value, step.id, "wg_test_s duration guard")
    limit = rules.limits["wg_case_limit_c"].value
    _need(step.abort_case_c.value is not None and step.abort_case_c.value <= limit, step.id, "abort exceeds wg_case_limit_c guard")
    for k in case_targets:
        x = _value(step.target_limits.get(k))
        _need(x is not None and x <= limit, k, "thermal target exceeds wg_case_limit_c guard")


_D7_SCOPES = frozenset((("ingress_code", "whole_part", "code", None, "D-7", None),
                       ("switching_a", "whole_part", "max", None, "D-7", None),
                       ("switching_a", "whole_part", "condition", "vdc", "D-7", None),
                       ("wall_thickness_mm", "panel", "max", None, "D-7", None)))
_D12_SCOPES = frozenset((("operating_vdc", "input", "range", None, "wg-manual", (27.0, 42.0)),))
_EXCEPTION_IDENTITIES = {
    "D-7": ("null_value", "master_switch", "Carling", "AM1-B0-34-625-501-C", _D7_SCOPES),
    "D-12": ("operating_vdc_range", "conv_24v", "Shenzhen Wengao Electronic Co., Ltd.", "WG18-40S2420", _D12_SCOPES),
}


def _scope_tuple(scope):
    return (scope.quantity, scope.applies_to, scope.bound, scope.condition_key, scope.source_id, scope.required_range)


def _cites(note, text):
    return bool(text) and re.search(r"(?<![A-Za-z0-9_-])" + re.escape(text) + r"(?![A-Za-z0-9_-])", note) is not None


def _exception_key(decision, instance):
    return f"{decision}:{instance}"


def _exact_exception(inputs, entry):
    decision = entry.decision_source_id
    if decision not in _EXCEPTION_IDENTITIES:
        return False
    kind, role, maker, model, allowed = _EXCEPTION_IDENTITIES[decision]
    source = inputs.sources.get(decision)
    i = inputs.schedule.instances.get(entry.instance_id)
    p = inputs.parts.get(entry.part_id)
    if (source is None or i is None or p is None or i.role != role or i.part_id.value != p.id
            or entry.kind != kind or (entry.mfr, entry.mpn) != (maker, model)
            or (p.mfr.value, p.mpn.value) != (maker, model)
            or decision not in inputs.approval.written_source_ids
            or source.kind != "decision" or source.revision != "r1" or entry.decision_revision != "r1"
            or source.locator != _SCOPE_SOURCE + decision or not source.note.endswith("layout only")
            or not _cites(source.note, maker) or not _cites(source.note, model)):
        return False
    selected = {key for key, item in inputs.schedule.instances.items()
                if item.role == role and inputs.approval.selection_approvals.get(key) == decision}
    if selected != {entry.instance_id}:
        return False
    scopes = {_scope_tuple(scope) for scope in entry.scopes}
    return bool(scopes) and len(entry.scopes) == len(scopes) and scopes <= allowed and all(
        _scope_fact(p, scope, kind) for scope in entry.scopes)


def _scope_fact(part, scope, kind):
    rating = _limit(part, scope.quantity, scope.applies_to)
    if rating is None:
        return False
    if scope.bound == "range":
        return (rating.min is not None and rating.max is not None and
                all(f.source_id == scope.source_id for f in (rating.min, rating.max)))
    fact = rating.conditions.get(scope.condition_key) if scope.bound == "condition" else getattr(rating, scope.bound)
    return fact is not None and fact.source_id == scope.source_id and (kind != "null_value" or fact.value is None)


def match_exception(inputs: Inputs, instance_id: ID, scope: ExceptionScope) -> ApprovedException | None:
    for decision in _EXCEPTION_IDENTITIES:
        record = inputs.approval.exceptions.get(_exception_key(decision, instance_id))
        if record is not None and record.instance_id == instance_id and record.decision_source_id == decision and scope in record.scopes and _exact_exception(inputs, record):
            return record
    return None


def _approval_targets(inputs):
    selected = set(inputs.schedule.instances) | {inputs.rules.thermal.id}
    selected.update(pid for c in inputs.schedule.conductors.values() for pid in (c.splice_part_ids.value or ()))
    return selected


def _approval_references(inputs):
    approval = inputs.approval
    _unique(approval.open_ids, "open_ids")
    _unique(approval.written_source_ids, "written_source_ids")
    _keys(inputs.sources, approval.written_source_ids, "written_source_ids")
    _keys(inputs.sources, approval.selection_approvals.values(), "selection_approvals")
    _keys(inputs.sources, approval.assumed_panel_fit.values(), "assumed_panel_fit decisions")
    _keys(_approval_targets(inputs), approval.selection_approvals, "selection_approvals")
    for key, entry in approval.exceptions.items():
        _need(key == _exception_key(entry.decision_source_id, entry.instance_id), key, "exception key differs from decision and instance")
        _keys(inputs.sources, (entry.decision_source_id, *(s.source_id for s in entry.scopes)), key)
        _keys(inputs.schedule.instances, (entry.instance_id,), key)
        _keys(inputs.parts, (entry.part_id,), key)


def _selection_valid(inputs, target, source):
    s = inputs.schedule
    if target == inputs.rules.thermal.id:
        return (source.kind == "decision"
                and source.id in (inputs.rules.thermal.installed_state.source_id, inputs.rules.thermal.rationale.source_id)
                and _cites(source.note, inputs.rules.thermal.installed_state.value))
    i = s.instances.get(target)
    part = inputs.parts.get(target) if i is None else _part_of(inputs, target)
    if part is None:
        return False
    roles = (i.role,) if i else part.role_tags.value
    role = roles[0]
    if role == "conv_24v" and part.mpn.value == "WG18-40S2420" and source.id != "D-12":
        return False
    if source.kind == "project_document":
        return ("#H-1;" in source.locator and "02-hardware-and-dimensions.md:" in source.locator
                and (part.mpn.value is None or _cites(source.note, part.mpn.value)) and _cites(source.note, target))
    if source.kind != "decision":
        return False
    if role in {"mount_rail", "fan", "splice", "thermal_mount", "thermal_spreader"} and (not part.mfr.value or not part.mpn.value):
        return source.id == {"mount_rail": "D-8", "fan": "D-10", "splice": "D-15",
                             "thermal_mount": "D-10", "thermal_spreader": "D-10"}[role]
    return _cites(source.note, part.mfr.value) and _cites(source.note, part.mpn.value)


def _panel_fit_approvals(inputs):
    approval = inputs.approval
    walls_known = all(wall.thickness_mm.value is not None for wall in inputs.enclosure.walls.values())
    for iid, decision in sorted(approval.assumed_panel_fit.items()):
        fitting = inputs.rules.penetrations.get(iid)
        _need(iid in inputs.schedule.instances and fitting is not None, iid, "assumed panel fit requires a scheduled penetration")
        _need(decision in approval.written_source_ids and inputs.sources[decision].kind == "decision",
              iid, "assumed panel fit decision is unwritten or is not a decision")
        _need(not walls_known or fitting.wall_thickness_mm.value is None, iid, "stale assumed panel fit")


def _freeze_data(inputs):
    a, s = inputs.approval, inputs.schedule
    _need(a.frozen is True, "approval", "frozen flag is not set")
    _need(not a.open_ids, "approval open_ids", ", ".join(a.open_ids))
    _need(inputs.rules.layout_tally.value is not None, "layout_tally", "written tally is null")
    for cid, c in s.conductors.items():
        _need(c.role.value is not None, cid, "unresolved conductor role")
    for iid, asm in s.dt_assemblies.items():
        cavities = _DT[s.instances[iid].role]
        _need(set(asm.contacts_by_cavity) | set(asm.plugs_by_cavity) == set(cavities),
              iid, "unresolved DT cavity")
    for target in sorted(_approval_targets(inputs)):
        source_id = a.selection_approvals.get(target)
        _need(source_id in a.written_source_ids and source_id in inputs.sources and _selection_valid(inputs, target, inputs.sources[source_id]),
              target, "missing or nonmatching written selection approval")
    for key, entry in a.exceptions.items():
        _need(key == _exception_key(entry.decision_source_id, entry.instance_id) and _exact_exception(inputs, entry),
              key, "stale or out-of-scope exception")
    _panel_fit_approvals(inputs)
    questions = {case.question for case in inputs.rules.current_cases.values()}
    _need({"fault_duty", "closing_inrush"} <= questions, "current cases", f"missing {sorted({'fault_duty', 'closing_inrush'} - questions)} question")
    _guards(inputs)


def compile_schedule(inputs: Inputs) -> Schedule:
    s = inputs.schedule
    _mapped(s.instances)
    for iid, i in s.instances.items():
        _need(":" not in iid, iid, "instance ID cannot contain a colon")
        p = inputs.parts.get(i.part_id.value)
        _need(p is not None and i.role in m.PART_ROLES and i.role in (p.role_tags.value or ()), iid, "unknown part or mismatched part role")
    states = _unique(inputs.rules.assembly_states.value or (), "assembly_states")
    _need(bool(states), "assembly_states", "no assembly states declared")
    local = _part_records(inputs.parts, inputs.wire_profiles, s.instances, states)
    mounts = _enclosure(inputs, local, states)
    choices = _binding_checks(inputs, local, mounts)
    _rule_bindings(inputs, local)
    _current_bindings(inputs, choices)
    return s


def _check_catalogue(inputs, docs):
    _provenance(inputs, docs)
    _approval_references(inputs)
    compile_schedule(inputs)


def load_inputs(root: Path) -> Inputs:
    data, docs = codec.read_input_documents(root)
    _check_catalogue(data, docs)
    return data


def require_freeze(inputs: Inputs) -> FrozenInputs:
    holds.require_clear()
    try:
        _need(type(inputs) is Inputs, "approval", "expected Inputs record")
        private = codec.decode(Inputs, codec.canonical_bytes(inputs))
        docs = codec.input_documents(private)
        digests = codec.input_digests(docs)
        _need((private.catalogue_sha256, private.schedule_sha256, private.rules_sha256) == digests[:3],
              "approval", "stale stored inputs digest")
        _need(private.approval.payload_sha256 == codec.approval_payload_sha256(private.schema_version, digests),
              "approval", "stale approval payload digest")
        _check_catalogue(private, docs)
        _freeze_data(private)
        _need(digests == codec.input_digests(codec.input_documents(private)), "approval", "private snapshot identity changed")
    except m.SchemaError as exc:
        raise m.ApprovalError(str(exc)) from exc
    return FrozenInputs(private, digests[3])
