"""What a predicate reads, what it finds, and the output drawn from checked geometry.

A predicate never gets the plain context. It gets a View, where reading the value of a
sourced fact, or the geometry of a resolved record, reports that source to the running
Audit. Audit.result() then holds the outcome down to what those sources support, so a
new read cannot forget its status.
"""

from __future__ import annotations

from collections.abc import Mapping
from contextlib import contextmanager
from dataclasses import fields, replace
from heapq import heapify, heappop, heappush
from math import fsum, inf
from types import MappingProxyType

from . import codec, geometry as g, metrics, model as m
from .catalogue import _physical_requirement
from .scene import _pointer as pointer

QUALIFIED = frozenset(("requirement", "approved_decision", "datasheet", "measured"))
BODY = frozenset(("body", "board", "flange"))
HARD = BODY | {"mount_seat", "fastener", "lug"}
SCENARIOS = frozenset(("zero_wall_reach", "exterior_scenario", "hand_off_proxy"))
# Endpoint and tangent representation residual, in mm and rad; never a clearance allowance.
RESIDUAL = 1e-7
ACCESS_SERVICES = frozenset((
    "switch_reach", "dt_hand", "dt_withdrawal", "restraint", "usb_access", "battery_access", "battery_release", "strap_access",
    "breather_exposure",
))
_REPORTED = 1e-4
OUTCOMES = {"pass": 0, "provisional": 1, "blocked": 2, "fail": 3}


def fact_refs(fact, path):
    return (path,) if fact is None else (path, "sources.json#" + pointer("sources", fact.source_id), *fact.inputs)


# --- reported reads --------------------------------------------------------------------

class _Ledger:
    __slots__ = ("reads",)

    def __init__(self):
        self.reads = {}


_RAW = m.Fact.__dict__["value"].__get__


class _ReadFact(m.Fact):
    __slots__ = ("path", "ledger")

    @property
    def value(self):
        self.ledger.reads[self.path] = self
        return _RAW(self)


def _reporting(base, names):
    """A record type whose named fields report the record's resolved source when read."""
    def field(name):
        get = base.__dict__[name].__get__

        def read(self):
            self.ledger.reads[self.pointer] = self.source
            return get(self)
        return property(read)
    return type(f"Read{base.__name__}", (base,), {"__slots__": ("pointer", "source", "ledger"), **{n: field(n) for n in names}})


_READ = {base: _reporting(base, names) for base, names in (
    (m.PlacedVolume, ("frame", "solid", "inflate_mm", "states")),
    (m.Frame, ("origin_mm", "basis")),
    (m.ResolvedTerminal, ("point_mm", "outward_axis", "required_straight_mm", "stock_mm", "pre_exit_path_mm")),
    (m.ServiceDef, ("axis", "min_travel_mm")),
    (m.ResolvedMotion, ("moving_volume_keys", "origin_mm", "axis", "travel_mm", "sweep_rad")),
    (m.ResolvedPatch, ("frame", "solid", "normal", "max_engagement_mm")),
)}
_NAMES = {cls: tuple(f.name for f in fields(cls)) for cls in m._RECORD_TYPES}


def _build(cls, values):
    record = object.__new__(cls)
    for owner in cls.__mro__:
        if owner in _NAMES:
            for name in _NAMES[owner]:
                owner.__dict__[name].__set__(record, values[name])
    for name in cls.__dict__.get("__slots__", ()) if cls not in _NAMES else ():
        cls.__dict__[name].__set__(record, values[name])
    return record


def _watch(value, path, ledger):
    """The same records, with every fact replaced by one that reports its reads."""
    kind = type(value)
    if kind is m.Fact:
        inner = _watch(value.value, path + "/value", ledger)
        return _build(_ReadFact, {"value": inner, "source_id": value.source_id, "status": value.status,
                                  "inputs": value.inputs, "path": path, "ledger": ledger})
    if kind is tuple:
        return tuple(_watch(item, f"{path}/{i}", ledger) for i, item in enumerate(value))
    if kind in _NAMES:
        return _build(kind, {name: _watch(getattr(value, name), f"{path}/{name}", ledger) for name in _NAMES[kind]})
    if isinstance(value, Mapping):
        return MappingProxyType({key: _watch(item, path + pointer(key), ledger) for key, item in value.items()})
    return value


def _watch_scene(scene, inputs, ledger):
    def watched(record, where):
        cls = _READ[type(record)]
        return _build(cls, {**{name: getattr(record, name) for name in _NAMES[type(record)]},
                            "pointer": where, "source": scene.provenance.get(where), "ledger": ledger})

    values = {name: getattr(scene, name) for name in _NAMES[m.Scene]}
    values["inputs"] = inputs
    for field in ("frames", "solids", "services", "motions", "portals"):
        values[field] = MappingProxyType({key: watched(item, pointer(field, key)) for key, item in values[field].items()})
    values["terminals"] = MappingProxyType({ref: watched(item, term_ref(ref)) for ref, item in scene.terminals.items()})
    for field in ("free_cells", "contact_patches"):
        values[field] = tuple(watched(item, pointer(field, i)) for i, item in enumerate(values[field]))
    return _build(m.Scene, values)


class View(m.ValidationContext):
    """One validation context whose facts report every read."""

    def __init__(self, ctx):
        ledger = _Ledger()
        values = {name: getattr(ctx.inputs, name) for name in _NAMES[m.Inputs]}
        for name, path in (("enclosure", "parts.json#/enclosure"), ("parts", "parts.json#/parts"), ("schedule", "schedule.json#"),
                           ("wire_profiles", "parts.json#/wire_profiles"), ("rules", "rules.json#")):
            values[name] = _watch(values[name], path, ledger)
        inputs = _build(m.Inputs, values)
        super().__init__(inputs, ctx.layout, None if ctx.scene is None else _watch_scene(ctx.scene, inputs, ledger),
                         None if ctx.evidence is None else _watch(ctx.evidence, "evidence.json#", ledger))
        self.source, self.ledger, self._shared = ctx, ledger, {}

    @contextmanager
    def reading(self):
        """Collect the reads of a block apart from those of the running predicate."""
        outer, self.ledger.reads = self.ledger.reads, {}
        try:
            yield self.ledger.reads
        finally:
            self.ledger.reads = outer

    def shared(self, make, *args):
        """A value several predicates need, computed once; each user inherits its reads."""
        key = make, args
        if key not in self._shared:
            with self.reading() as reads:
                self._shared[key] = make(self, *args), reads
        value, reads = self._shared[key]
        self.ledger.reads.update(reads)
        return value


def geometry_digest(ctx):
    return codec.layout_geometry_sha256(ctx.source.inputs, ctx.layout)


def is_known(fact):
    """Whether a fact has a value, where the contract itself names what follows from a null."""
    return _RAW(fact) is not None


def _null(source):
    return isinstance(source, m.Fact) and not is_known(source)


def audit_requirement(ctx, a, path, fact):
    kind = {"requirement": "requirement", "approved_decision": "decision"}.get(fact.status)
    if kind is None:
        return
    source = ctx.inputs.sources.get(fact.source_id)
    if source is None or source.kind != kind:
        a.add("fail", _subject(path), f"{fact.status} status requires a {kind} source", refs=fact_refs(fact, path))
    elif _physical_requirement(path, _RAW(fact), ctx.source.inputs.rules, fact.status):
        a.add("fail", _subject(path), f"{fact.status} is not evidence of a physical property or rating", refs=fact_refs(fact, path))


def unqualified(reads):
    """Reads whose source cannot support a pass."""
    return {path: source for path, source in reads.items() if source is None or source.status not in QUALIFIED}


def _source_refs(source, path):
    return fact_refs(source, path) if isinstance(source, m.Fact) else (path, *source.fact_refs)


def _subject(path):
    keys = path.partition("#")[2] or path
    keys = [k.replace("~1", "/").replace("~0", "~") for k in keys.split("/")[1:] if not k.isdecimal()]
    return keys[min(len(keys)-1, 2 if keys[0] == "enclosure" else 1)]


class Audit:
    def __init__(self, view, code, gate, requirements):
        self.view, self.code, self.gate, self.requirements = view, code, gate, requirements
        self.outcome, self.issues, self.refs = "pass", [], set()
        # Pointers a finding already answers for: a weak status under any finding, a null only where that is allowed.
        self.answered, self.settled = set(), set()
        view.ledger.reads = self.reads = {}

    def note(self, *refs):
        self.refs.update(refs)

    @staticmethod
    def rests_on(*volumes):
        """Depend on resolved solids whose presence, not size, is being asserted."""
        for volume in volumes:
            volume.solid

    def add(self, outcome, subjects, message, *, observed=None, limit=None, unit=None, refs=(), point=None,
            rating=None, code=None):
        if outcome == "provisional" and self.code in m.EVIDENCE_CODES:
            outcome = "blocked"
        if OUTCOMES[outcome] > OUTCOMES[self.outcome]:
            self.outcome = outcome
        ids = (subjects,) if isinstance(subjects, str) else tuple(subjects)
        if isinstance(observed, (float, int)):
            observed = m.IntervalBound(float(observed), float(observed))
        self.note(*refs)
        if outcome != "pass":
            self.answered.update(refs)
            self.settled.update(refs if outcome != "provisional" else ())
        self.issues.append(m.Issue(code or self.code, self.gate, self.requirements, ids, observed, limit, unit,
                                   tuple(sorted(set(refs))), point, message, rating))

    def accept_null(self, path):
        """Record that a null is one the contract defines and the predicate deals with."""
        self.settled.add(path)

    def fact(self, fact, path, subjects, *, label=None, null="blocked", weak="provisional"):
        """The value of a fact, with the named outcome where its absence or status needs one."""
        refs = fact_refs(fact, path)
        self.note(*refs)
        name = label or path.rsplit("/", 1)[-1]
        value = None if fact is None else fact.value
        if value is None:
            if null is None:
                self.accept_null(path)
            else:
                self.add(null, subjects, f"{name} unknown", refs=refs)
        elif fact.status not in QUALIFIED:
            self.add(weak, subjects, f"{name} is {fact.status}; not qualified as verified", refs=refs)
        return value

    def lower(self, bound, limit, subjects, label, *, strict=False, refs=(), point=None, unit="mm", code=None):
        if isinstance(bound, (float, int)):
            bound = m.IntervalBound(float(bound), float(bound))
        if (bound.hi <= limit) if strict else (bound.hi < limit):
            outcome, text = "fail", f"{label} below required clearance" if not strict else f"{label} touches or overlaps"
        elif (bound.lo <= limit) if strict else (bound.lo < limit):
            outcome, text = "blocked", f"{label} interval straddles the required clearance"
        else:
            outcome, text = "pass", f"{label} certified"
        self.add(outcome, subjects, text, observed=bound, limit=limit, unit=unit, refs=refs, point=point, code=code)
        return outcome

    def upper(self, bound, limit, subjects, label, *, refs=(), point=None, unit="mm", code=None):
        if isinstance(bound, (float, int)):
            bound = m.IntervalBound(float(bound), float(bound))
        outcome = "fail" if bound.lo > limit else "blocked" if bound.hi > limit else "pass"
        text = (f"{label} exceeds limit" if outcome == "fail" else
                f"{label} interval straddles the limit" if outcome == "blocked" else f"{label} certified")
        self.add(outcome, subjects, text, observed=bound, limit=limit, unit=unit, refs=refs, point=point, code=code)
        return outcome

    def _is_answered(self, path, missing):
        """Whether a finding cites this fact itself, or the record it belongs to."""
        if path in self.settled or path in self.answered:
            return True
        cited, record = self.settled if missing else self.answered | self.settled, path.rpartition("/")[0]
        return record in cited or record.rpartition("/")[0] in cited

    def _hold_to_sources(self):
        """Account for every read that no finding has already answered."""
        weak = {}
        for path, source in sorted(unqualified(self.reads).items()):
            if self._is_answered(path, _null(source)):
                continue
            if source is None:
                self.add("blocked", _subject(path), "geometry has no recorded source", refs=(path,))
            elif _null(source):
                self.add("blocked", _subject(path), f"{path.rsplit('/', 1)[-1]} unknown", refs=fact_refs(source, path))
            else:
                weak.setdefault(source.status, []).append((path, source))
        for status, rows in sorted(weak.items()):
            names = sorted({id for _, s in rows for id in getattr(s, "source_ids", (getattr(s, "source_id", None),)) if id in SCENARIOS})
            refs = [r for path, s in rows for r in _source_refs(s, path)]
            scenario = f" ({', '.join(names)})" if names else ""
            self.add("provisional", sorted({_subject(path) for path, _ in rows}),
                     f"rests on {status} facts{scenario}; not qualified as verified", refs=refs)

    def result(self):
        for path, source in tuple(self.reads.items()):
            if isinstance(source, m.Fact):
                audit_requirement(self.view, self, path, source)
        self._hold_to_sources()
        for path, source in self.reads.items():
            self.note(*((path,) if source is None else _source_refs(source, path)))
        return m.CheckResult(self.code, self.gate, self.outcome, tuple(self.issues), tuple(sorted(self.refs)))


# --- clearances ---------------------------------------------------------------------------

def settle(steps, limit, *, strict=False):
    """Advance a measurement only until it decides a lower limit."""
    for bound in steps:
        if (bound.lo > limit or bound.hi <= limit) if strict else (bound.lo >= limit or bound.hi < limit):
            break
    return bound


class Clearances:
    """Every comparison of one predicate with one limit: decide each, then report the least."""

    def __init__(self, a, limit, label, code=None, *, strict=False):
        self.a, self.limit, self.label, self.code, self.strict = a, limit, label, code, strict
        self.passed, self.others = [], 0

    def far(self, lo, measure, subjects, *, refs=(), point=None):
        """A cheap certified bound already passes; measure() starts the full measurement if it matters."""
        self.passed.append([lo, len(self.passed), inf, measure, subjects, refs, point])

    def keep(self, bound, steps, subjects, *, refs=(), point=None):
        """A comparison that already passes; its remaining steps can still sharpen it."""
        self.passed.append([bound.lo, len(self.passed), bound.hi, steps, subjects, refs, point])

    def fixed(self, steps, subjects, *, refs=(), point=None):
        """A pair whose distance the part itself fixes: it has to pass, but the least gap of a layout is not about it."""
        if self.check(steps, subjects, refs=refs, point=point):
            self.passed.pop()
            self.others += 1

    def check(self, steps, subjects, *, bound=None, refs=(), point=None):
        """Decide one comparison, from a bound already taken from its steps if there is one. True when it passes."""
        steps = iter(steps)
        bound = settle(steps, self.limit, strict=self.strict) if bound is None else bound
        if (bound.lo > self.limit) if self.strict else (bound.lo >= self.limit):
            self.keep(bound, steps, subjects, refs=refs, point=point)
            return True
        self.a.lower(bound, self.limit, subjects, self.label, strict=self.strict, refs=refs, point=point, code=self.code)
        return False

    def report(self):
        """Refine only the comparisons that can still be the least one."""
        if not self.passed:
            return
        heap = [*self.passed]
        heapify(heap)
        best = min(heap, key=lambda row: (row[2], row[1]))
        while True:
            row = heappop(heap)
            if best[2] - row[0] <= _REPORTED:
                break
            if callable(row[3]):
                row[3] = iter(row[3]())
            bound = next(row[3], None)
            if bound is None:
                break
            row[0], row[2] = max(row[0], bound.lo), min(row[2], bound.hi)
            if row[2] < best[2]:
                best = row
            heappush(heap, row)
        _, _, hi, _, subjects, refs, point = best
        self.a.add("pass", subjects, f"{len(self.passed) + self.others} passing comparisons; least {self.label}",
                   observed=m.IntervalBound(min(row[0], hi) + 0., hi + 0.), limit=self.limit, unit="mm", refs=refs, point=point, code=self.code)


# --- parts, terminals and solids ----------------------------------------------------------------

def part(ctx, owner):
    instance = ctx.inputs.schedule.instances.get(owner)
    if instance is not None:
        return ctx.inputs.parts.get(instance.part_id.value)
    splice = ctx.layout.splices.get(owner)
    return ctx.inputs.parts.get(splice.part_id) if splice is not None else None


def role(ctx, owner):
    instance = ctx.inputs.schedule.instances.get(owner)
    return None if instance is None else instance.role


def part_ref(part_id, *items):
    return "parts.json#" + pointer("parts", part_id, *items)


def term_ref(ref):
    return pointer("terminals", f"{ref.instance_id}:{ref.terminal_id}:{ref.option_id}:{ref.slot}")


def rule_limit(ctx, a, key, subjects):
    return a.fact(ctx.inputs.rules.limits.get(key), "rules.json#" + pointer("limits", key), subjects)


def wall_allowance(ctx, a, subjects):
    """How far the real inner face of a side wall may lie outside the modelled one; None when unknown, which is reported."""
    value = rule_limit(ctx, a, "inner_wall_datum_allowance_mm", subjects)
    return None if value is None else max(0., value)


def enclosure_id(ctx):
    return next((i for i, x in ctx.inputs.schedule.instances.items() if x.role == "enclosure"), None)


def mount_for(ctx, owner):
    """The owner and definition of the mount an instance is posed on."""
    pose = ctx.layout.placement.poses.get(owner)
    if pose is None:
        return None, None
    parent, _, local = pose.mount_id.partition(":")
    if local:
        p = part(ctx, parent)
        return parent, next((x for x in p.mounts if x.id == local), None) if p is not None else None
    return enclosure_id(ctx), next((x for x in ctx.inputs.enclosure.fixed_mounts if x.id == parent), None)


def wall_at(ctx, owner):
    """The side wall whose fixed mount carries this instance directly."""
    pose = ctx.layout.placement.poses.get(owner)
    return next((wall for wall in ctx.inputs.enclosure.walls.values() if wall.mount_id == pose.mount_id), None) if pose else None


def wall_shell(ctx, wall, shell):
    return (wall is not None and shell.owner == enclosure_id(ctx) and shell.kind in BODY and
            shell.key.partition(":")[2] in (wall.shell_volume_ids.value or ()))


def at_mount_origin(pose):
    return pose is not None and pose.u_mm == pose.v_mm == 0.


def own_seat(ctx, owner):
    parent, mount = mount_for(ctx, owner)
    return None if mount is None else f"{parent}:{mount.seat_id}"


def mounting_datum(ctx, owner, seat, hole):
    """The hole centre on the face of its owner's resolved seat, not a generic access through the seat."""
    frame, centre = ctx.scene.frames.get(owner), hole.centre_mm.value
    if frame is None or centre is None or seat.kind != "mount_seat" or hole.pilot_only.value is True:
        return None
    point, normal = g.transform(frame, centre), frame.basis[2]
    plane = g._dot(frame.origin_mm, normal)
    if (abs(g._extent(seat,normal)[1]-plane) <= RESIDUAL and abs(g._dot(point,normal)-plane) <= RESIDUAL and
            g._point_solid(seat,point,False).hi <= RESIDUAL):
        return point, normal
    return None


def scheduled_pose(ctx, id):
    """The mount an instance is posed on, when it is one the schedule names for it, else None."""
    instance, pose = ctx.inputs.schedule.instances.get(id), ctx.layout.placement.poses.get(id)
    return pose.mount_id if instance is not None and at_mount_origin(pose) and pose.mount_id in (instance.mount_ids.value or ()) else None


def _assemblies(ctx):
    """The members of the maker-fixed assemblies of K15, each at its exact scheduled mount, by assembly."""
    members, connectors, plan = {}, ctx.inputs.schedule.dt_assemblies, ctx.inputs.rules.protection
    for housing, assembly in connectors.items():
        mount = scheduled_pose(ctx, housing)
        if mount is None:
            continue
        host = mount.partition(":")[0]
        name = host if host in connectors else housing
        members[housing] = name
        wedge = assembly.wedge_instance_id.value
        if (scheduled_pose(ctx, wedge) or "").partition(":")[0] == housing:
            members[wedge] = name
        for slot, fact in (*assembly.contacts_by_cavity.items(), *assembly.plugs_by_cavity.items()):
            if scheduled_pose(ctx, fact.value) == f"{housing}:{slot}":
                members[fact.value] = name
    fuse, holder = plan.main_fuse_instance_id, plan.main_holder_instance_id
    if scheduled_pose(ctx, holder) is not None and (scheduled_pose(ctx, fuse) or "").partition(":")[0] == holder:
        members[holder] = members[fuse] = holder
    return members


def one_assembly(ctx, one, two):
    """Whether two instances belong to one assembly whose inner distances its maker fixed."""
    members = ctx.shared(_assemblies)
    return one != two and one in members and members[one] == members.get(two)


def _fitting(ctx, id):
    """The instance on a wall, the plate or the lid that carries another, or that instance itself."""
    while (parent := mount_for(ctx, id)[0]) in ctx.layout.placement.poses:
        id = parent
    return id


def nut_tool(ctx, owner, service):
    """A wall fitting's tool targeting its penetration or the axial cylindrical flange of that penetration."""
    penetration = ctx.inputs.rules.penetrations.get(owner)
    if service.kind != "tool" or penetration is None or wall_at(ctx, owner) is None:
        return False
    if service.target_id == f"{owner}:{penetration.cutout_id}":
        return True
    target = ctx.scene.solids.get(service.target_id)
    if target is None or target.owner != owner or target.kind != "flange" or not isinstance(target.solid, m.Cylinder):
        return False
    frame = ctx.scene.frames[owner]
    return all(max(abs(x) for x in g._local(frame, g.transform(target.frame, p))[:2]) <= RESIDUAL
               for p in (target.solid.a_mm, target.solid.b_mm))


def _rail_guests(ctx, rail):
    """Parts carried by this rail and wires actually landing on them."""
    children = {}
    for id in ctx.layout.placement.poses:
        parent, mount = mount_for(ctx, id)
        if mount is not None:
            children.setdefault(parent, []).append(id)
    guests, pending = {rail}, list(children.get(rail, ()))
    while pending:
        id = pending.pop()
        if id not in guests:
            guests.add(id)
            pending.extend(children.get(id, ()))
    wires = set()
    schedule = ctx.inputs.schedule
    for id, route in ctx.layout.routes.items():
        conductor = schedule.conductors.get(id)
        if not route.spans or conductor is None:
            continue
        for ref, landing in ((route.spans[0].a, conductor.a_landing_id), (route.spans[-1].b, conductor.b_landing_id)):
            if ref.instance_id != rail and ref.instance_id in guests and expected_end(ctx, landing) == ref:
                wires.add(id)
                break
    return frozenset(guests), frozenset(wires)


def access_guests(ctx, key):
    """Who may be inside the reserves of a service under K18–K20."""
    service, owner = ctx.scene.services[key], key.partition(":")[0]
    if service.kind == "tool" and service.clear_to == "datum" and role(ctx, owner) == "mount_rail":
        return ctx.shared(_rail_guests, owner)
    if service.kind not in ACCESS_SERVICES:
        return frozenset((owner,)), frozenset()
    fitting = _fitting(ctx, owner)
    bundles = [b for b in ctx.inputs.rules.bundles.values() if b.mount_instance_id == fitting]
    if service.kind == "restraint" and owner == fitting and (role(ctx, owner) or "").startswith("gland_"):
        held = [b for b in bundles if b.clamp_distance_mm is not None]
        return frozenset((owner,)), frozenset(cid for b in held or bundles for cid in b.member_ids.value or ())
    bundled = {cid for b in bundles for cid in b.member_ids.value or ()}
    members, schedule = ctx.shared(_assemblies), ctx.inputs.schedule
    carried = {id for id, pose in ctx.layout.placement.poses.items() if pose.mount_id.partition(":")[0] == owner}
    names = {members[id] for id in (owner, *carried) if id in members}
    assembly = {id for id, name in members.items() if name in names}
    ending = {cid for cid, c in schedule.conductors.items() for landing in (c.a_landing_id, c.b_landing_id)
              if landing in schedule.landings and schedule.landings[landing].instance_id in assembly}
    if fitting in ctx.inputs.rules.penetrations:
        assembly.add(fitting)
    return frozenset((owner, *assembly)), frozenset(bundled | ending)


def relief_jacket(ctx,bundle):
    if bundle.sleeve_od_mm is not None or not (role(ctx,bundle.mount_instance_id) or "").startswith("gland_"):
        return None
    members = frozenset(bundle.member_ids.value or ())
    if not members:
        return None
    return next((b.id for b in ctx.inputs.rules.bundles.values() if b.mount_instance_id == bundle.mount_instance_id and
                 b.sleeve_od_mm is not None and members.issubset(b.member_ids.value or ())),None)


def relief_lanes(ctx):
    """The bare-wire lanes backed by a single sleeve on their own gland."""
    lanes = {}
    for bundle in ctx.inputs.rules.bundles.values():
        if relief_jacket(ctx,bundle) is not None:
            for key in bundle.local_lane_volume_ids:
                lanes.setdefault(f"{bundle.mount_instance_id}:{key}",set()).update(bundle.member_ids.value)
    return lanes


def shared_state(a, b):
    return bool(set(a.states) & set(b.states))


def exit_option(ctx, ref):
    definition = part(ctx, ref.instance_id)
    if definition is not None:
        for i, terminal in enumerate(definition.terminals):
            if terminal.id == ref.terminal_id:
                for j, option in enumerate(terminal.options):
                    if option.id == ref.option_id and option.slot == ref.slot:
                        return option, part_ref(definition.id, "terminals", i, "options", j)
    return None, term_ref(ref)


def expected_end(ctx, landing_id):
    landing = ctx.inputs.schedule.landings.get(landing_id)
    selection = ctx.layout.placement.assignments.get(landing_id)
    if landing is None or selection is None:
        return None
    return m.TerminalRef(landing.instance_id, selection.terminal_id, selection.exit_option_id, selection.slot)


def refs_of(*volumes):
    return tuple(sorted({r for v in volumes for r in v.fact_refs}))


def unknown_battery_position(ctx, owner):
    # Classifying the obstacle must not register a geometry read in unrelated interior checks.
    fixed = ctx.source.inputs.enclosure.fixed_poses.get(owner)
    return role(ctx,owner) == "battery" and fixed is not None and fixed.space == "worn" and fixed.frame.origin_mm.value is None


def _unknown_solids(ctx):
    """Declared obstacles without geometry: key, kind, outcome, message, refs and whether they lie outside the box."""
    rows, loose = [], "fastener unknown and unchecked"
    for where in sorted(ctx.scene.provenance):
        if not where.startswith("/solids/"):
            continue
        key = where.removeprefix("/solids/").replace("~1", "/").replace("~0", "~")
        if key in ctx.scene.solids:
            continue
        refs = ctx.scene.provenance[where].fact_refs
        owner, _, local = key.rpartition(":")
        worn = ctx.scene.unresolved_worn.get(key)
        if worn is not None or local == "hand-off-envelope":
            rows.append((key if worn is not None else owner, "external_keepout" if worn is None else worn.kind, "provisional",
                         "obstacle unknown and unchecked", refs, True))
            continue
        if local == "installed-interior":
            rows.append((key, "body", "provisional", "modelled fitting is clear; installed nut, seal and relief unchecked", refs, False))
            continue
        definition = part(ctx, owner)
        kind = next((v.kind for v in definition.volumes if v.id == local), None) if definition is not None else None
        if unknown_battery_position(ctx,owner):
            if kind in HARD:
                rows.append((key, "external_keepout", "provisional", "obstacle unknown and unchecked; position unknown", refs, True))
            continue
        unknown = set() if definition is None or owner in ctx.inputs.rules.penetrations else {
            h.fastener_id for h in definition.holes if not (is_known(h.centre_mm) and is_known(h.diameter_mm))}
        if local in unknown or any(s.kind == "tool" and s.target_id in unknown and local in s.reserve_ids
                                   for s in (definition.services if definition is not None else ())):
            rows.append((key, kind, "provisional", loose, refs, False))
        else:
            rows.append((key, kind, "blocked", "solid geometry unknown", refs, False))
    return tuple(rows)


def report_unknown_solids(ctx, a, kinds, *, exterior=False):
    """An unresolved solid cannot be passed over in silence by a check against all the others."""
    for key, kind, outcome, message, refs, outside in ctx.shared(_unknown_solids):
        if exterior if outside else kind is None or kind in kinds:
            a.add(outcome,key,message,refs=refs,code="worn_unknown" if outside else None)


def solids(ctx, a, kinds):
    """Resolved volumes of the given kinds; whatever is missing from them is reported."""
    report_unknown_solids(ctx, a, kinds)
    return tuple(v for v in ctx.scene.solids.values() if v.kind in kinds)


# --- output drawn from checked geometry ----------------------------------------------------------

def _cut_factors(ctx, id, index, span, cells_qualified, cell_refs):
    clips = [g.clip_arclength(piece, ctx.scene.free_cells) for piece in span.pieces]
    inside, uncertainty = fsum(c.lo for c in clips), fsum(c.hi - c.lo for c in clips)
    total = fsum(g.length(p) for p in span.pieces)
    inside_only = abs(total-inside) <= 1e-6
    refs, stock, outside = {*cell_refs}, [], {}
    conductor = ctx.inputs.schedule.conductors.get(id)
    datum = conductor.via if conductor is not None else ctx.inputs.rules.assembly_states
    source = datum.source_id
    origin = "schedule.json#"+pointer("conductors",id,"via") if conductor is not None else "rules.json#/assembly_states"
    unknown = m.Fact(None, source, "unverified", (origin,))
    for ref in (span.a, span.b):
        option, path = exit_option(ctx, ref)
        end = None if option is None else option.on_stock_mm
        refs.update(fact_refs(end, path + "/on_stock_mm"))
        stock.append(unknown if end is None else end)
        hand = ctx.inputs.enclosure.hand_offs.get(ref.instance_id)
        if hand is not None:
            outside[ref.instance_id] = hand.cable_length_mm
            refs.update(fact_refs(hand.cable_length_mm, "parts.json#" + pointer("enclosure", "hand_offs", ref.instance_id, "cable_length_mm")))
    ext = tuple(outside.values())
    known = uncertainty <= 1e-6 and cells_qualified and (ext or inside_only) and all(
        f.value is not None and f.status in QUALIFIED for f in ext)
    external = (ext[0] if len(ext) == 1 else m.Fact(fsum(f.value for f in ext), source, "requirement", (origin,))) if known else unknown
    # Slack already present in the centreline must not be added a second time.
    zero = m.Fact(0., source, "requirement", (origin,))
    return m.CutFactors(id, index, total if inside_only else inside, external, tuple(stock), zero), refs


def output_facts(ctx, results):
    ctx = ctx.source
    by_code = {x.code: x for x in results}
    if ctx.scene is None or not ctx.scene.free_cells or by_code["route_primitives"].outcome in ("fail", "blocked"):
        return None, ()
    cells = ctx.scene.free_cells
    cells_qualified = (len(cells) == len(ctx.inputs.enclosure.base_free_cells) + len(ctx.inputs.enclosure.lid_free_cells)
                       and all(ctx.scene.provenance[pointer("free_cells", i)].status in QUALIFIED for i in range(len(cells))))
    cell_refs = {r for v in cells for r in v.fact_refs}
    rows = [_cut_factors(ctx, id, index, span, cells_qualified, cell_refs)
            for id, route in sorted(ctx.layout.routes.items()) for index, span in enumerate(route.spans)]
    cuts = tuple(replace(c, fact_refs=tuple(sorted(refs | set(c.fact_refs))))
                 for c, (_, refs) in zip(metrics.cut_lengths(tuple(f for f, _ in rows)), rows))
    observed = {}
    for result in results:
        for issue in result.evidence:
            if issue.observed is not None:
                observed.setdefault(issue.code, []).append(issue)

    def low(code):
        return min((i.observed.lo for i in observed.get(code, ())), default=None)

    hot = {i.subject_ids[-1]: i.observed for i in observed.get("hot_exposure", ())}
    unfused = next((i.observed for i in observed.get("unfused_length", ())), None)
    gaps = m.GapSummary(low("body_nominal_gap"), low("body_inflated_gap"), low("body_inflated_mean"),
                        low("tool_gap"), low("service_gap"), low("wire_gap"), low("wire_gap_mean"),
                        int(low("body_contact_count") or 0), hot, unfused, {x.code: x.fact_refs for x in results if x.fact_refs})
    return metrics.measure(ctx.scene, ctx.layout, gaps), cuts
