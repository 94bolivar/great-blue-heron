"""Electrical checks over the frozen schedule and independently inspected routes."""

from collections import defaultdict
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
from fractions import Fraction
from math import dist

from . import geometry
from ._checks_common import (OUTCOMES, RESIDUAL, at_mount_origin, fact_refs, geometry_digest, mount_for,
                             pointer as _pointer, unqualified)
from .catalogue import (_LVD_POLES, _NO_LVD_CUTOFF, _POWER_RAILS, _RETURN_NODES, _RETURN_PORTS, _STUD_LANDINGS,
                        _device_supplies, _lead_definition, _open_lvd_common, _power_directions, _resistor_paths, _return_side,
                        _stud_stack_binding, _upstream_faults, match_exception)
from .model import (
    CONDUCTOR_ROLES, DT6_CAVITIES, DT8_CAVITIES, POWER_NODES,
    ExceptionScope, IntervalBound, RatingFinding, Straight, TerminalRef,
)

_POSITIVE = frozenset(("battery_positive", "supply", "branch_positive"))
_FUSE_ROLES = frozenset(("main_fuse", "branch_fuse_block", "factory_inline_protection"))
_CONVERTERS = frozenset(("conv_24v", "conv_9v", "conv_5v"))
_SERIES = frozenset(("fuse", "switch", "lvd"))
_TRANSFER = frozenset(("isolated_channel", "resistor"))
_DT_ROLES = frozenset(("dt6_box", "dt6_harness", "dt8_box", "dt8_harness"))
_DOC = frozenset(("manufacturer_spec", "manufacturer_drawing"))
_BRANCH_AMPS = {"br_body": 4.0, "br_neck_head": 3.0, "br_leg_l": 1.0, "br_leg_r": 1.0}
_RAILS = frozenset(_POWER_RAILS)
_PASS_THROUGH = _FUSE_ROLES | {"battery_adapter", "main_fuse_holder", "master_switch", "lvd", "hv_bar",
                               "factory_connector", "resistor"}


def _schedule(*segments):
    return "schedule.json#" + _pointer(*segments)


def _rules(*segments):
    return "rules.json#" + _pointer(*segments)


def _parts(*segments):
    return "parts.json#" + _pointer(*segments)


def _layout(*segments):
    return "layout.json#" + _pointer(*segments)


def _part(inputs, instance_id):
    instance = inputs.schedule.instances.get(instance_id)
    return None if instance is None else inputs.parts.get(instance.part_id.value)


def _role(inputs, instance_id):
    instance = inputs.schedule.instances.get(instance_id)
    return None if instance is None else instance.role


def _note_fact(a, fact, path):
    a.note(*fact_refs(fact, path))


def limit(part, quantity, applies_to):
    """Select a unique limit by declared scope, never by its storage key."""
    if part is not None:
        matches = [(key, rating) for key, rating in part.ratings.items()
                   if rating.purpose == "limit" and (rating.quantity, rating.applies_to) == (quantity, applies_to)]
        if len(matches) == 1:
            return matches[0]
    return None, None


def _value(fact):
    return None if fact is None else fact.value


def _maker_fact(inputs, fact):
    source = inputs.sources.get(fact.source_id) if fact is not None else None
    return bool(source and source.kind in _DOC and fact.status == "datasheet") and fact.value is not None


def label_identified(inputs, part):
    if part is None:
        return False
    for fact in (part.mfr, part.mpn):
        source = inputs.sources.get(fact.source_id)
        if (fact.status != "measured" or source is None or source.kind != "measurement"
                or "label" not in (source.locator + " " + source.note).lower() or not fact.value):
            return False
    return True


def _ends(schedule, conductor):
    return schedule.landings.get(conductor.a_landing_id), schedule.landings.get(conductor.b_landing_id)


def _terminal(part, terminal_id):
    if part is not None:
        return next((item for item in part.terminals if item.id == terminal_id), None)
    return None


@dataclass(frozen=True, slots=True)
class _Edge:
    owner: str | None
    line: str
    load: str
    kind: str
    ref: str
    amps: float | None = None


class _Grid:
    """Copper equivalence and directed protective edges are distinct graphs."""

    def __init__(self, inputs, *, finish=True, open_lvd=False, audit=None, open_stud=()):
        self.inputs = inputs
        self.s = inputs.schedule
        self.parents = {}
        self.bad_branches = []
        self.edges = []
        self.entering = defaultdict(list)
        self.leaving = defaultdict(list)
        self.sources = defaultdict(set)
        self._traces = {}
        declared = {landing.node_id for landing in self.s.landings.values()}
        declared.update(node for edge in self.s.fixed_connections for node in (edge.a_node, edge.b_node))
        self.declared = declared
        self.aliases = {}
        for landing in self.s.landings.values():
            if not landing.choices.value:
                continue
            part = _part(inputs, landing.instance_id)
            terms = [_terminal(part, choice.terminal_id) for choice in landing.choices.value]
            if all(term is not None for term in terms):
                nodes = {term.electrical_node for term in terms}
                if len(nodes) == 1:
                    key = landing.instance_id, nodes.pop()
                    self.aliases.setdefault(key, set()).add(landing.node_id)
        for conductor in self.s.conductors.values():
            start, end = _ends(self.s, conductor)
            if start is not None and end is not None:
                self.join(start.node_id, end.node_id)
        physical = []
        for owner in sorted(self.s.instances):
            part = _part(inputs, owner)
            if part is None:
                continue
            for index, edge in enumerate(part.internal_edges):
                if not open_lvd and edge.kind == "fuse" and self.s.instances[owner].role == "branch_fuse_block":
                    continue
                amp = None
                if edge.kind == "fuse":
                    ratings = [(key, part.ratings[key]) for key in edge.rating_ids if key in part.ratings
                               and part.ratings[key].quantity == "current_a"]
                    if len(ratings) == 1:
                        key, rating = ratings[0]
                        amp = _value(rating.max)
                        if amp is None and audit is not None and _role(inputs, owner) == "factory_inline_protection":
                            path = _parts("parts", part.id, "ratings", key, "max")
                            audit.accept_null(path)
                            audit.note(path)
                path = _parts("parts", part.id, "internal_edges", index)
                physical.append(_Edge(owner, self.node(owner, edge.a_node), self.node(owner, edge.b_node),
                                      edge.kind, path, amp))
        physical.extend(_Edge(None, edge.a_node, edge.b_node, edge.kind, _schedule("fixed_connections", i))
                        for i, edge in enumerate(self.s.fixed_connections) if i not in open_stud)
        for edge in physical:
            if edge.kind == "common" and not (
                    open_lvd and _open_lvd_common(self.s, edge.owner, edge.line, edge.load, edge.kind)):
                self.join(edge.line, edge.load)
        self.physical = physical
        if finish:
            self.finish(audit)

    def node(self, owner, raw):
        if raw in POWER_NODES:
            return raw
        alias = self.aliases.get((owner, raw))
        if alias is not None and len(alias) == 1:
            return next(iter(alias))
        return raw if raw in self.declared else f"{owner}:{raw}"

    def root(self, node):
        root = node
        while root in self.parents:
            root = self.parents[root]
        while node in self.parents and self.parents[node] != root:
            parent = self.parents[node]
            self.parents[node] = root
            node = parent
        return root

    def join(self, left, right):
        l, r = sorted((self.root(left), self.root(right)))
        if l != r:
            self.parents[r] = l

    def finish(self, audit):
        for edge in self.physical:
            if edge.kind != "common":
                self.add_edge(edge)
        for branch_id, branch in sorted(self.s.branches.items()):
            candidates = branch.pair_candidates.value or ()
            lines = {self.root(self.node(branch.fuse_instance_id, pair[0])) for pair in candidates}
            if len(lines) != 1:
                self.bad_branches.append(branch_id)
                continue
            self.add_edge(_Edge(branch.fuse_instance_id, next(iter(lines)), branch.load_node_id, "fuse",
                                _schedule("branches", branch_id), branch.fuse_rating_a.value))
        for owner, instance in sorted(self.s.instances.items()):
            if instance.role == "battery":
                part = _part(self.inputs, owner)
                if part is not None:
                    for terminal in part.terminals:
                        if terminal.electrical_node == "battery_plus":
                            self.sources[self.root("battery_plus")].add(owner)
        for edge in self.edges:
            if edge.kind == "isolated_channel" and edge.owner is not None:
                self.sources[edge.load].add(edge.owner)
        self.return_roots = {self.root(node) for node in _RETURN_NODES}
        self.power_roots = {self.root(rail) for rail in _RAILS}
        self.power_roots.update(root for root, edges in self.entering.items() if any(edge.kind in _SERIES for edge in edges))
        self.power_roots.update(root for root, owners in self.sources.items() if
                                any(_role(self.inputs, owner) in _CONVERTERS | {"battery"} for owner in owners))
        self.power_roots.difference_update(self.return_roots)
        self.resistors = {}
        self.unverified_returns = {}
        pending = [(e, e.owner, e.line, e.load) for e in self.edges if e.kind == "resistor"]
        sense = (self.root("hv_plus"), self.root("sense_limited"))
        for e, line, load, limited, proven, key, rating in _resistor_paths(
                self.inputs, pending, self.power_roots, self.return_roots, sense):
            part = _part(self.inputs, e.owner)
            path = _parts("parts", part.id, "ratings", key) if rating is not None else e.ref
            if audit is not None and not proven and rating is not None:
                # Without a verified minimum the graph does not claim a limit.
                audit.accept_null(path + "/min")
            if limited:
                minimum = rating.min if rating is not None else None
                nominal = rating.conditions.get("nominal_ohm") if rating is not None else None
                self.resistors[e] = (line, load, minimum, nominal, proven, path)
            if load not in self.return_roots:
                self.add_edge(_Edge(e.owner, line, load, "bounded_resistor" if limited else "unproven_resistor", e.ref))
                if not limited:
                    self.power_roots.add(load)
            elif not limited:
                self.unverified_returns[e] = fact_refs(rating.min, path + "/min") if rating is not None else (path,)

    def add_edge(self, edge):
        edge = _Edge(edge.owner, self.root(edge.line), self.root(edge.load), edge.kind, edge.ref, edge.amps)
        self.edges.append(edge)
        # Raw resistor records are physical edges, not directed supply paths.
        if edge.kind != "resistor":
            self.entering[edge.load].append(edge)
            self.leaving[edge.line].append(edge)

    def upstream(self, node):
        origin = self.root(node)
        if origin in self._traces:
            return self._traces[origin]
        links, visited, current = [], {origin}, origin
        while True:
            incoming = [edge for edge in self.entering[current] if edge.kind in _SERIES | {"bounded_resistor", "unproven_resistor"}]
            if not incoming:
                feeding = self.sources[current]
                result = (next(iter(feeding)) if len(feeding) == 1 else None, tuple(links))
                break
            if len(incoming) != 1 or incoming[0].line in visited or self.sources[current]:
                result = (None, tuple(links))
                break
            edge = incoming[0]
            current = edge.line
            links.append(edge)
            visited.add(current)
        self._traces[origin] = result
        return result

    def powered(self, node):
        return self.root(node) in self.power_roots

    def limiter_supply(self, owner):
        if _role(self.inputs, owner) == "battery":
            return owner
        sources = {self.upstream(edge.line)[0] for edge in self.edges
                   if edge.owner == owner and edge.kind in (_TRANSFER | _SERIES)}
        sources.discard(None)
        return next(iter(sources)) if len(sources) == 1 else None


def _case_voltage(a, case, path, subjects):
    signal = case.kind == "signal"
    if signal:
        a.accept_null(path)
    return a.fact(case.voltage_range_vdc, path, subjects, null="provisional" if signal else "blocked")


def _rated_range(part, scope="output"):
    key, rating = limit(part, "operating_vdc", scope)
    if rating is None or _value(rating.min) is None or _value(rating.max) is None or rating.min.value > rating.max.value:
        return None
    return rating.min.value, rating.max.value


def _limiter_specs(grid, owner, *, supply_node=None):
    """Return documented current-limit candidates and their resolved input ranges."""
    inputs = grid.inputs
    part = _part(inputs, owner)
    feeding = grid.limiter_supply(owner) if supply_node is None else grid.upstream(supply_node)[0]
    source_part = _part(inputs, feeding)
    supply = _rated_range(source_part)
    if part is None or supply is None:
        return
    for scope in ("input", "output", "whole_part"):
        key, rating = limit(part, "current_limit_a", scope)
        if rating is not None:
            yield rating, supply, _parts("parts", part.id, "ratings", key), source_part


def _numeric(value):
    return type(value) in (int, float)


def _qualifiers(rating):
    conditions = rating.conditions
    lower, upper = (_value(conditions.get(key)) for key in ("vin_min_vdc", "vin_max_vdc"))
    if lower is None and upper is None:
        lower = upper = _value(conditions.get("vin_vdc", conditions.get("vdc")))
    tmin, tmax = (_value(conditions.get(key)) for key in ("temperature_min_c", "temperature_max_c"))
    regime = _value(conditions.get("regime"))
    return lower, upper, tmin, tmax, regime


def _qualified_limits(grid, owner, a, *, supply_node=None):
    part = _part(grid.inputs, owner)
    if part is None:
        return
    for name in ("mfr", "mpn"):
        _note_fact(a, getattr(part, name), _parts("parts", part.id, name))
    for rating, supply, path, source_part in _limiter_specs(grid, owner, supply_node=supply_node):
        _note_fact(a, rating.max, path + "/max")
        if _value(rating.max) is None:
            a.accept_null(path + "/max")
        key, source_rating = limit(source_part, "operating_vdc", "output")
        for field in ("min", "max"):
            _note_fact(a, getattr(source_rating, field), _parts("parts", source_part.id, "ratings", key, field))
        for key, fact in sorted(rating.conditions.items()):
            _note_fact(a, fact, path + _pointer("conditions", key))
        vmin, vmax, tmin, tmax, regime = _qualifiers(rating)
        cap = _value(rating.max)
        if (cap is not None and cap > 0 and (_maker_fact(grid.inputs, rating.max) or _measurement(grid.inputs.sources, rating.max))
                and all(_numeric(value) for value in (vmin, vmax, tmin, tmax))
                and vmin <= supply[0] <= supply[1] <= vmax and tmin <= tmax and regime
                and label_identified(grid.inputs, part)):
            yield cap, supply, path


class _Currents:
    def __init__(self, ctx, a, *, invalid="fail", subjects=None, grid=None):
        self.grid = _schedule_grid(ctx, a) if grid is None else grid
        self.inputs = ctx.inputs
        self.s = self.grid.s
        self.cases = ctx.inputs.rules.current_cases
        self.a = a
        self.invalid = invalid
        self.subjects = subjects
        self.positive = {}
        self.returns = {}
        self.valid_enforced = set()
        self.authorized_enforced = {}
        self._limits = {}
        self.check_cases()
        self.check_conductors()

    def fail(self, subjects, message, *refs):
        keys = (subjects,) if isinstance(subjects, str) else subjects
        if self.subjects is None or not self.subjects.isdisjoint(keys):
            self.a.add(self.invalid, subjects, message, refs=refs)

    def qualified(self, owner, node=None):
        key = owner, node
        if key not in self._limits:
            self._limits[key] = tuple(_qualified_limits(self.grid, owner, self.a, supply_node=node))
        return self._limits[key]

    def check_cases(self):
        fuse_ratings = defaultdict(list)
        branch_totals = defaultdict(list)
        for edge in self.grid.edges:
            if edge.kind == "fuse" and edge.amps is not None:
                fuse_ratings[edge.owner].append(edge.amps)
        for branch in self.s.branches.values():
            branch_totals[branch.fuse_instance_id].append(branch.fuse_rating_a.value)
        for owner, amps in branch_totals.items():
            if None not in amps:
                fuse_ratings[owner].append(sum(amps))
        aggregates = {(frozenset(edge.owner for edge in edges), sum(edge.amps for edge in edges))
                      for edges in self.grid.leaving.values() if edges and
                      all(edge.kind == "fuse" and edge.amps is not None for edge in edges)}
        for key, case in sorted(self.cases.items()):
            path = _rules("current_cases", key)
            ids = case.limiter_ids.value or ()
            _note_fact(self.a, case.limiter_ids, path + "/limiter_ids")
            roles = [_role(self.inputs, id) for id in ids]
            if (case.id != key or not roles or None in roles or len(ids) != len(set(ids)) or
                    case.kind not in ("upstream_source", "independent_branches", "resistive_limit", "signal")):
                self.fail(key, "Current case must name distinct scheduled limiter instances and a known kind", path)
                continue
            question = case.question
            if question in ("fault_duty", "closing_inrush"):
                if case.kind != "upstream_source":
                    self.fail(key, "Fault-duty and closing-inrush cases must describe the upstream source", path)
                continue
            duration = _value(case.duration_s)
            bound = case.bound_a.value
            _note_fact(self.a, case.bound_a, path + "/bound_a")
            _case_voltage(self.a, case, path + "/voltage_range_vdc", key)
            if question == "fuse_sizing":
                if (case.kind not in ("upstream_source", "independent_branches")
                        or not set(roles) <= _FUSE_ROLES or duration is not None or bound is None
                        or bound <= 0 or not (len(ids) == 1 and bound in fuse_ratings[ids[0]]
                                             or (frozenset(ids), bound) in aggregates)):
                    self.fail(key, "Fuse-sizing case does not equal a documented fuse size or branch sum", path)
            elif question == "continuous_enforced":
                if any(role in _FUSE_ROLES for role in roles) or duration is not None:
                    self.fail(key, "A fuse rating or timed exposure is not an enforced continuous limit", path)
                elif bound is None:
                    self.a.accept_null(path + "/bound_a")
                    if case.bound_a.status != "unverified" or len(ids) != 1:
                        self.fail(key, "A null continuous bound must be unverified and name exactly its feeder", path)
                elif all(any(case.voltage_range_vdc.value == supply and bound >= cap
                             for cap, supply, _ in self.qualified(owner)) for owner in ids):
                    self.valid_enforced.add(key)
                else:
                    self.fail((key, *ids), "Continuous limit lacks an identified, documented limiter covering its actual supply", path)
            else:
                self.fail(key, "Unknown current question", path + "/question")

    def check_conductors(self):
        paired = defaultdict(list)
        returns_at = defaultdict(set)
        incoming_loads = defaultdict(set)
        landings = {id: _ends(self.s, c) for id, c in self.s.conductors.items()}
        powered = {id for id, (first, _) in landings.items() if first is not None and self.grid.powered(first.node_id)}
        directions = _power_directions(self.inputs, powered)
        device_supplies = _device_supplies(directions)
        self.power_links = defaultdict(list)
        for first, last in directions.values():
            self.power_links[first.instance_id].append((first.node_id, last))
        for owner, instance in self.s.instances.items():
            if instance.role not in _CONVERTERS:
                continue
            part = _part(self.inputs, owner)
            if part is not None:
                for key in _RETURN_PORTS:
                    path = _parts("parts", part.id, "observations", key)
                    a_fact = part.observations.get(key)
                    self.a.fact(a_fact, path, owner, weak=self.invalid if self.invalid == "blocked" else "provisional",
                                label="converter " + key.replace("_", " "))
        for id, conductor in sorted(self.s.conductors.items()):
            if conductor.role.value == "return" and id not in powered:
                for landing in landings[id]:
                    if landing is not None and _role(self.inputs, landing.instance_id) != "gnd_bar":
                        returns_at[landing.instance_id].add(id)
        for id, conductor in sorted(self.s.conductors.items()):
            path = _schedule("conductors", id)
            self.a.note(path)
            _note_fact(self.a, conductor.current_case_ids, path + "/current_case_ids")
            _note_fact(self.a, conductor.paired_return_id, path + "/paired_return_id")
            _note_fact(self.a, conductor.role, path + "/role")
            role = conductor.role.value
            if role not in CONDUCTOR_ROLES:
                self.fail(id, "Conductor role is unresolved or invalid", path + "/role")
            return_id = conductor.paired_return_id.value
            if return_id is None:
                if role in _POSITIVE:
                    self.fail(id, "Power conductor is missing its required return", path + "/paired_return_id")
                else:
                    self.a.accept_null(path + "/paired_return_id")
            else:
                other = self.s.conductors.get(return_id)
                if other is None or other.role.value != "return":
                    self.fail((id, return_id), "Paired return is not a scheduled return conductor", path + "/paired_return_id")
                else:
                    paired[return_id].append(id)
            if id in powered or role in _POSITIVE:
                direction = directions.get(id)
                if direction is None:
                    if role != "sense":
                        self.fail(id, "Power conductor direction cannot be established from its source", path)
                else:
                    first, last = direction
                    candidates = self.return_candidates(first, last, returns_at, landings)
                    if return_id is not None and return_id not in candidates:
                        self.fail((id, return_id), "Named return is not on the source or first downstream load",
                                  path + "/paired_return_id")
                    if (return_id is None and role not in _POSITIVE and candidates and
                            _role(self.inputs, last.instance_id) != "resistor"):
                        self.fail(id, "Power conductor is missing its required return", path + "/paired_return_id")
                    if _role(self.inputs, last.instance_id) not in _PASS_THROUGH:
                        incoming_loads[last.instance_id].add(id)
                        if not returns_at[last.instance_id]:
                            self.fail(id, "Powered destination has no return", path)
            ids = conductor.current_case_ids.value
            if ids is None:
                self.fail(id, "Conductor current case association is unresolved", path + "/current_case_ids")
            elif len(ids) != len(set(ids)):
                self.fail(id, "Conductor repeats a current case", path + "/current_case_ids")
            for key in ids or ():
                case = self.cases.get(key)
                if case is None or case.question not in ("continuous_enforced", "fuse_sizing"):
                    self.fail((id, key), "Conductor references a missing or non-conductor current case", path + "/current_case_ids")
        for id in self.grid.bad_branches:
            self.fail(id, "Branch candidates do not share one upstream copper set", _schedule("branches", id, "pair_candidates"))
        for id, conductor in sorted(self.s.conductors.items()):
            path = _schedule("conductors", id, "current_case_ids")
            ids = conductor.current_case_ids.value or ()
            role = conductor.role.value
            cases = [(key, self.cases[key]) for key in ids if key in self.cases]
            if id in powered or role in _POSITIVE:
                self.check_positive(id, conductor, cases, path)
            elif role == "return":
                inherited = set(paired[id])
                signal = bool(inherited) and all(self.s.conductors[key].role.value == "logic" and key not in powered
                                                 for key in inherited)
                if not signal:
                    left, right = landings[id]
                    for landing, other in ((left, right), (right, left)):
                        if landing is None or other is not None and (landing.instance_id, other.instance_id) in device_supplies:
                            continue
                        incoming = incoming_loads[landing.instance_id]
                        unpaired_here = {pos for pos in incoming if
                                         self.s.conductors[pos].paired_return_id.value not in returns_at[landing.instance_id]}
                        if len(returns_at[landing.instance_id]) == 1 and _role(self.inputs, landing.instance_id) not in _CONVERTERS:
                            inherited.update(incoming)
                        else:
                            inherited.update(unpaired_here or (incoming if not inherited else ()))
                if signal:
                    forbidden = _CONVERTERS | {"gnd_bar", "lvd", "factory_connector"}
                    if any(l is not None and _role(self.inputs, l.instance_id) in forbidden
                           for l in _ends(self.s, conductor)):
                        self.fail(id, "Signal-only return lands on a power-return device", path)
                else:
                    self.returns[id] = tuple(sorted(inherited))
                expected = {key for pos in inherited for key in self.s.conductors[pos].current_case_ids.value or ()}
                if signal:
                    expected = {key for key in expected if key in self.cases and self.cases[key].kind == "signal"}
                if (not inherited or not signal and (not expected or any(pos not in self.positive and pos not in powered and
                        self.s.conductors[pos].role.value not in _POSITIVE for pos in inherited))
                        or expected != set(ids) or any((case.kind == "signal") != signal for _, case in cases)):
                    self.fail(id, "Return does not inherit exactly the associated positive (or signal) cases", path)
            else:
                landing, _ = _ends(self.s, conductor)
                if landing is not None:
                    root = self.grid.root(landing.node_id)
                    for key, case in cases:
                        if case.question == "continuous_enforced" and case.bound_a.value is None:
                            owners = case.limiter_ids.value or ()
                            if len(owners) != 1 or not any(
                                self.grid.root(self.grid.node(owners[0], term.electrical_node)) == root
                                for term in getattr(_part(self.inputs, owners[0]), "terminals", ())
                            ):
                                self.fail((id, key), "Null case does not name a device on the conductor's copper set", path)

    def return_candidates(self, first, last, returns_at, landings):
        grid = self.grid
        source, _ = grid.upstream(first.node_id)
        def at(owner, output):
            role = _role(self.inputs, owner)
            if role in {"hv_bar", "branch_fuse_block"}:
                return set()
            if role not in _CONVERTERS:
                return returns_at[owner]
            part = _part(self.inputs, owner)
            if part is None:
                return set()
            if any(_value(part.observations.get(key)) is None for key in _RETURN_PORTS):
                return returns_at[owner]  # The missing port fact separately blocks this result.
            return {id for id in returns_at[owner] if any(
                landing is not None and landing.instance_id == owner and _return_side(part, landing) == output
                for landing in landings[id])}

        candidates = at(first.instance_id, True) | at(last.instance_id, False)
        role = _role(self.inputs, last.instance_id)
        if role == "resistor" and any(edge.owner == last.instance_id for edge in grid.resistors):
            # A bounded measurement tap is not a power supply to a device.
            return set()
        if role in {"main_fuse_holder", "master_switch", "lvd", "hv_bar"} and _role(self.inputs, source) == "battery":
            for iid, instance in self.s.instances.items():
                if instance.role == "battery_adapter":
                    candidates.update(returns_at[iid])
        elif _role(self.inputs, first.instance_id) != "branch_fuse_block":
            candidates.update(at(source, True))
        frontier = [(last.instance_id, grid.root(last.node_id))]
        seen = set()
        while frontier:
            owner, node = frontier.pop()
            if (owner, node) in seen:
                continue
            seen.add((owner, node))
            here = at(owner, False)
            if here:
                candidates.update(here)
                continue
            if _role(self.inputs, owner) not in _PASS_THROUGH or _role(self.inputs, owner) in {"hv_bar", "branch_fuse_block"}:
                continue
            next_nodes = {node, *(edge.load for edge in grid.leaving[node] if edge.owner == owner and
                                  edge.kind in _SERIES | {"resistor", "unproven_resistor"})}
            for copper, landing in self.power_links[owner]:
                if grid.root(copper) in next_nodes:
                    frontier.append((landing.instance_id, grid.root(landing.node_id)))
        for positive, side in ((first, True), (last, False)):
            owner = positive.instance_id
            if _role(self.inputs, owner) in _CONVERTERS:
                candidates.difference_update(returns_at[owner] - at(owner, side))
        return candidates

    def check_positive(self, id, conductor, cases, path):
        first, last = _ends(self.s, conductor)
        if first is None or last is None:
            self.fail(id, "Cannot trace a power conductor with a missing landing", path)
            return
        root = self.grid.root(first.node_id)
        feeder, links = self.grid.upstream(root)
        refs = (path, *(edge.ref for edge in links))
        if feeder is None:
            self.fail(id, "Power conductor does not trace to exactly one upstream source", *refs)
        rated = tuple(edge for edge in links if edge.kind == "fuse" and edge.amps is not None)
        nearest = next((edge for edge in links if edge.kind == "fuse"), None)
        crossed = nearest is not None
        if nearest is not None and nearest.amps is None and _role(self.inputs, nearest.owner) == "factory_inline_protection":
            self.a.add("provisional", (id, nearest.owner), "nearest inline fuse rating unknown; use the upstream rated fuse for sizing",
                       refs=(nearest.ref, path))
        if crossed and not rated:
            self.fail(id, "Upstream fuse has no usable sizing rating", *refs)
        required = (rated[0],) if rated else ()
        sizing = [(key, case) for key, case in cases if case.question == "fuse_sizing"]
        if any(case.kind == "signal" for _, case in cases) or conductor.role.value not in _POSITIVE | {"sense"}:
            self.fail(id, "Signal or return wire is connected to a power copper set", path)
        if not crossed:
            downstream = self.grid.leaving[root]
            if downstream and all(edge.kind == "fuse" for edge in downstream):
                required = tuple(downstream)
        self.positive[id] = (feeder, links, required)
        if required:
            owners = {edge.owner for edge in required}
            amps = None if any(edge.amps is None for edge in required) else sum(edge.amps for edge in required)
            if (None in owners or amps is None or not any(case.bound_a.value == amps and
                    set(case.limiter_ids.value or ()) == owners for _, case in sizing)):
                self.fail(id, "Missing required fuse-sizing case for the traced protective edge(s)",
                          path, *(edge.ref for edge in required))
        ancestors = {(edge.owner, edge.amps) for edge in rated}
        for key, case in sizing:
            owners = case.limiter_ids.value or ()
            if not (len(owners) == 1 and (owners[0], case.bound_a.value) in ancestors or required and
                    None not in (edge.amps for edge in required) and case.bound_a.value == sum(edge.amps for edge in required)
                    and set(owners) == {edge.owner for edge in required}):
                self.fail((id, key), "Fuse-sizing case is not on this conductor's supply trace", path)
        candidates = [(edge.owner, edge.line) for edge in links if edge.kind in ("switch", "lvd")]
        if feeder is not None:
            candidates.append((feeder, None))
        best = None
        for owner, node in candidates:
            for cap, supply, spec in self.qualified(owner, node):
                if best is None or cap < best[0]:
                    best = cap, owner, supply, spec
        enforced = [(key, case) for key, case in cases if case.question == "continuous_enforced" and case.bound_a.value is not None]
        unknown = [case for _, case in cases if case.question == "continuous_enforced" and case.bound_a.value is None]
        if best is not None:
            cap, owner, supply, spec = best
            if (len(enforced) != 1 or enforced[0][0] not in self.valid_enforced or
                    enforced[0][1].limiter_ids.value != (owner,) or enforced[0][1].bound_a.value != cap or
                    enforced[0][1].voltage_range_vdc.value != supply or unknown):
                self.fail(id, "Conductor must name the smallest qualified limiter on its own supply trace", path, spec)
            else:
                self.authorized_enforced[id] = enforced[0][0]
        elif enforced or (crossed and unknown) or (not crossed and
                (len(unknown) != 1 or unknown[0].limiter_ids.value != (feeder,) or unknown[0].bound_a.status != "unverified")):
            self.fail(id, "Missing or inapplicable continuous current case for the traced feeder and fuse arrangement", *refs)
        if not cases:
            self.fail(id, "Power conductor has no continuous or sizing case", path)

    def upstream_fuse_bound(self, id):
        nearest, ancestry = set(), []
        for positive in self.returns.get(id, (id,)):
            trace = self.positive.get(positive)
            rated = [e for e in trace[1] if e.kind == "fuse" and e.amps is not None] if trace else []
            if not rated:
                return None
            nearest.add(rated[0])
            ancestry.append(rated)
        redundant = {first for first, *upstream in ancestry if nearest.intersection(upstream)}
        return sum(edge.amps for edge in nearest - redundant) if nearest else None

    def assessments(self, id):
        positives = self.returns.get(id, (id,))
        fuses = set()
        series_fuses = set()
        sizing = set()
        enforced = {}
        complete = bool(positives)
        unfused = False
        for positive in positives:
            trace = self.positive.get(positive)
            if trace is not None:
                _, links, required = trace
                rated = tuple(edge for edge in links if edge.kind == "fuse" and edge.amps is not None)
                fuses.update(edge for edge in required if edge.amps is not None)
                if rated:
                    # A fuse downstream of another counted fuse contributes no extra return current.
                    series_fuses.update((down, up) for i, down in enumerate(rated) for up in rated[i + 1:])
                else:
                    unfused = True
                for key in self.s.conductors[positive].current_case_ids.value or ():
                    case = self.cases.get(key)
                    if case is not None and case.question == "fuse_sizing" and case.bound_a.value is not None:
                        sizing.add(key)
            key = self.authorized_enforced.get(positive)
            if key is None:
                complete = False
            else:
                case = self.cases[key]
                enforced[case.limiter_ids.value[0]] = (key, case.bound_a.value)
        if id not in self.returns:
            sizing_bound = max((self.cases[key].bound_a.value for key in sizing), default=None)
        else:
            fuses.difference_update(down for down, up in series_fuses if up in fuses)
            sizing_bound = sum(edge.amps for edge in fuses) if fuses else None
        return sizing_bound, tuple(sorted(sizing)), enforced, complete, unfused


def current_traceability(ctx, a):
    _Currents(ctx, a, grid=_Grid(ctx.inputs, audit=a))
    for question in ("fault_duty", "closing_inrush"):
        if not any(case.question == question for case in ctx.inputs.rules.current_cases.values()):
            a.add("fail", question, f"Missing {question} case", refs=(_rules("current_cases"),))


def _exit(part, ref):
    term = _terminal(part, ref.terminal_id)
    if term is None:
        return None, None
    return term, next((option for option in term.options if option.id == ref.option_id and option.slot == ref.slot), None)


def _selected(ctx, a, landing_id):
    landing = ctx.inputs.schedule.landings.get(landing_id)
    path = _schedule("landings", landing_id)
    ref = _layout("placement", "assignments", landing_id)
    if landing is None:
        a.add("fail", landing_id, "Route references a missing scheduled landing", refs=(path,))
        return None
    choices = a.fact(landing.choices, path + "/choices", landing_id)
    selected = ctx.layout.placement.assignments.get(landing_id)
    if selected is None or choices is not None and selected not in choices:
        a.add("fail", landing_id, "Landing has no authorized terminal, exit and slot selection", refs=(path, ref))
        return None
    if choices is None:
        return None
    return TerminalRef(landing.instance_id, selected.terminal_id, selected.exit_option_id, selected.slot)


def _check_exit(ctx, a, id, ref, profile_id, part, path):
    term, option = _exit(part, ref)
    if option is None:
        a.add("fail", (id, ref.instance_id, ref.terminal_id), "Span does not use a declared terminal option and slot", refs=(path,))
        return None
    term_path = _parts("parts", part.id, "terminals", part.terminals.index(term))
    option_path = term_path + _pointer("options", term.options.index(option))
    capacity = a.fact(term.capacity, term_path + "/capacity", (id, ref.instance_id))
    profiles = a.fact(option.allowed_profiles, option_path + "/allowed_profiles", (id, ref.instance_id))
    if (profiles is not None and profile_id is not None and profile_id not in profiles or
            ref.slot < 0 or capacity is not None and ref.slot >= capacity):
        a.add("fail", (id, ref.instance_id, ref.terminal_id), "Wire profile or terminal stack slot is incompatible",
              observed=float(ref.slot), limit=None if capacity is None else float(capacity), refs=(option_path, path))
    return term


def _common_path(part, start, end):
    if start == end:
        return False
    connected = {start}
    while True:
        before = len(connected)
        for edge in part.internal_edges:
            if edge.kind == "common" and (edge.a_node in connected or edge.b_node in connected):
                connected.update((edge.a_node, edge.b_node))
        if end in connected or len(connected) == before:
            return end in connected


def _branch_assignments(ctx, a):
    inputs = ctx.inputs
    placement = ctx.layout.placement
    assigned_outputs = {}
    used_ends = {}
    for id in sorted(set(placement.branch_pairs) - set(inputs.schedule.branches)):
        a.add("fail", id, "Unscheduled fuse branch assignment", refs=(_layout("placement", "branch_pairs", id),))
    for id, branch in sorted(inputs.schedule.branches.items()):
        ref = _layout("placement", "branch_pairs", id)
        source = _schedule("branches", id)
        pair = placement.branch_pairs.get(id)
        allowed = a.fact(branch.pair_candidates, source + "/pair_candidates", id)
        part = _part(inputs, branch.fuse_instance_id)
        physical = {(edge.a_node, edge.b_node) for edge in part.internal_edges if edge.kind == "fuse"} if part else set()
        if pair is None or allowed is not None and pair not in allowed or pair not in physical:
            a.add("fail", (id, branch.fuse_instance_id), "Assignment does not select one intact authorized physical fuse pair",
                  refs=(ref, source))
            continue
        for direction, terminal in enumerate(pair):
            key = branch.fuse_instance_id, direction, terminal
            if key in used_ends:
                a.add("fail", (id, used_ends[key]), "Physical fuse terminal is assigned to two branches", refs=(ref, source))
            used_ends[key] = id
        key = branch.fuse_instance_id, branch.load_node_id
        if key in assigned_outputs:
            a.add("fail", id, "Two selected branch fuses claim the same logical load node", refs=(ref, source))
        assigned_outputs[key] = pair[1]
    return assigned_outputs


def _profile(ctx, a, id, profile_id):
    profile = ctx.inputs.wire_profiles.get(profile_id)
    if profile is None and profile_id is not None:
        a.add("fail", (id, profile_id), "Unknown wire profile", refs=(_parts("wire_profiles", profile_id),))
    return profile


def _landing_leads(ctx, conductor):
    for side, landing in enumerate(_ends(ctx.inputs.schedule, conductor)):
        if landing is not None and (choice := ctx.layout.placement.assignments.get(landing.id)) is not None:
            part = _part(ctx.inputs, landing.instance_id)
            key, lead = _lead_definition(part, choice.terminal_id)
            if lead is not None:
                yield side, lead, _parts("parts", part.id, "lead_specs", key, "profile_id")


def _span_profiles(ctx, a, id, conductor, route, profile_id, *, weak="provisional"):
    """Use the selected factory stock, never the profile claimed by the route."""
    if route is None or not route.spans:
        return (profile_id,)
    profiles = [profile_id] * len(route.spans)
    leads = tuple(_landing_leads(ctx, conductor))
    if len(leads) > 1:
        a.add("fail", id, "two factory leads on one conductor are not defined",
              refs=tuple(path for _, _, path in leads))
    for side, lead, path in leads:
        profiles[0 if side == 0 else -1] = a.fact(lead.profile_id, path, id, weak=weak)
    return profiles


def _schedule_gauge(ctx, a, conductor, profile):
    if profile is None or conductor.role.value == "usb":
        return
    left, right = _ends(ctx.inputs.schedule, conductor)
    roles = {_role(ctx.inputs, landing.instance_id) for landing in (left, right) if landing is not None}
    nodes = {landing.node_id for landing in (left, right) if landing is not None}
    role = conductor.role.value
    expected = None
    if roles & _DT_ROLES:
        expected = 16 if role in _POSITIVE | {"return"} else 20
        if role == "shield":
            a.add("fail", conductor.id, "A DT shield wire is not part of the approved schedule",
                  refs=(_schedule("conductors", conductor.id, "role"),))
    elif role in _POSITIVE | {"return"}:
        if roles & {"battery_adapter", "main_fuse_holder", "master_switch", "lvd"}:
            expected = 12
        elif role != "return" and "conv_24v" in roles:
            expected = 14 if "out_24v" in nodes else 12
        elif role != "return" and "hv_bar" in roles and roles & {"conv_5v", "conv_9v", "factory_connector"}:
            expected = 16
        elif "nano_vin" in nodes or "nano-return" in nodes or "audio-return" in nodes:
            expected = 22
        elif role == "return" and "logic-return" in nodes and {"gnd_bar", "control_board"} <= roles:
            expected = 20
        elif role != "return" and "out_5v" in nodes and roles & {"conv_5v", "factory_connector"}:
            expected = 20
    gauge_path = _parts("wire_profiles", profile.id, "awg")
    awg = a.fact(profile.awg, gauge_path, conductor.id)
    if expected is not None and awg is not None and awg != expected:
        a.add("fail", (conductor.id, profile.id), "Wire gauge does not match its electrical role",
              observed=float(awg), limit=float(expected), unit="AWG", refs=(gauge_path,))


def _factory_leads(inputs):
    leads = defaultdict(list)
    for instance in inputs.schedule.instances.values():
        part = _part(inputs, instance.id)
        for terminal, lead in part.lead_specs.items() if part is not None else ():
            entries = leads[lead.profile_id.value]
            entries.append(((instance.id, terminal), lead.retained_instance_ids))
            alias = _value(lead.factory_terminal)
            if alias is not None and alias != terminal:
                entries.append(((instance.id, alias), lead.retained_instance_ids))
    return leads


def _span_insulation(a, id, profile, span, ends, leads, span_ref):
    if profile is None:
        return
    here = (span.a, span.b)
    factory = retained_profile = False
    for port, retained_ids in leads.get(profile.id, ()):
        def retained(ref):
            return ref is not None and (ref.instance_id, ref.terminal_id) == port

        factory |= any(retained(ref) for ref in here) or all(ref.instance_id in retained_ids for ref in here)
        retained_profile |= any(retained(ref) for ref in ends)
    path = _parts("wire_profiles", profile.id, "insulation")
    insulation = _value(profile.insulation)
    unknown = insulation in (None, "factory insulation unidentified")
    subjects = (id, profile.id)
    if factory and unknown:
        a.accept_null(path)
        a.add("provisional", subjects, "factory insulation unidentified", refs=(span_ref, *fact_refs(profile.insulation, path)))
    elif retained_profile and unknown:
        a.accept_null(path)
        awg = a.fact(profile.awg, _parts("wire_profiles", profile.id, "awg"), id)
        gauge = f"{awg} AWG" if awg is not None else "same gauge"
        a.add("provisional", subjects, f"extension must be stranded silicone, {gauge} (H-33)",
              refs=(span_ref, *fact_refs(profile.insulation, path)))
    else:
        material = a.fact(profile.insulation, path, id)
        if material is not None and not {"stranded", "silicone"} <= set(material.lower().replace("-", " ").split()):
            a.add("pass" if factory else "fail", subjects, f"Factory insulation identified: {material}" if factory else
                  "Harness wire is not identified as stranded silicone", refs=(span_ref, path))


def _check_waypoints(ctx, a, id, conductor):
    via = a.fact(conductor.via, _schedule("conductors", id, "via"), id)
    if via is None:
        return
    rules = ctx.inputs.rules
    required = {key for key, item in rules.waypoints.items() if item.conductor_id == id}
    if set(via) != required or len(via) != len(required):
        a.add("fail", id, "Conductor's waypoint list does not match the declared stations",
              refs=(_schedule("conductors", id, "via"), _rules("waypoints")))
    if conductor.role.value in ("speaker_plus", "speaker_minus"):
        cavity = "c6" if conductor.role.value == "speaker_plus" else "c7"
        if not any(landing is not None and _role(ctx.inputs, landing.instance_id) == "dt8_box"
                   and ctx.layout.placement.assignments.get(landing.id) is not None
                   and ctx.layout.placement.assignments[landing.id].terminal_id == cavity
                   for landing in _ends(ctx.inputs.schedule, conductor)) or not any(
                       name in rules.waypoints and _role(ctx.inputs, rules.waypoints[name].mount_instance_id) == "gland_mast"
                       for name in via):
            a.add("fail", id, "Speaker wire must use its polarity-specific DT8 cavity and the mast gland",
                  refs=(_schedule("conductors", id), _rules("waypoints")))
    route = ctx.layout.routes.get(id)
    if not via or route is None:
        return
    previous = (-1, -1, -1.0)
    for key in via:
        waypoint = rules.waypoints.get(key)
        if waypoint is None or waypoint.conductor_id != id:
            continue
        path = _rules("waypoints", key)
        loc = a.fact(waypoint.local_station_mm, path + "/local_station_mm", (id, key))
        axis = a.fact(waypoint.local_axis, path + "/local_axis", (id, key))
        frame = ctx.scene.frames.get(waypoint.mount_instance_id) if ctx.scene is not None else None
        if frame is None:
            a.add("blocked", (id, key), "Cannot locate the scheduled waypoint without its mounted frame", refs=(path,))
            continue
        if loc is None or axis is None:
            continue
        station = geometry.transform(frame, loc)
        direction = tuple(sum(frame.basis[j][i] * axis[j] for j in range(3)) for i in range(3))
        found = None
        for i, span in enumerate(route.spans):
            for j, piece in enumerate(span.pieces):
                if not isinstance(piece, Straight):
                    continue
                delta = tuple(y - x for x, y in zip(piece.a_mm, piece.b_mm))
                squared = sum(x*x for x in delta)
                if squared == 0 or sum(x*y for x, y in zip(delta, direction)) <= 0:
                    continue
                t = sum((x-y)*d for x, y, d in zip(station, piece.a_mm, delta)) / squared
                if 0.0 < t < 1.0 and (i, j, t) > previous and all(
                    abs(x - (y+t*d)) <= 1e-7 for x, y, d in zip(station, piece.a_mm, delta)
                ):
                    found = (i, j, t)
                    break
            if found is not None:
                break
        if found is None:
            a.add("fail", (id, key), "Route misses the scheduled ordered station on an uninterrupted straight",
                  point=station, refs=(path, _layout("routes", id)))
        else:
            previous = found


def _connector_functions(ctx, a, grid):
    schedule = grid.s
    pins = ctx.inputs.rules.connector_pins
    configured = set()
    functions = {}
    for id, conductor in sorted(schedule.conductors.items()):
        first, last = _ends(schedule, conductor)
        for landing, other in ((first, last), (last, first)):
            if landing is None or other is None:
                continue
            role = _role(ctx.inputs, landing.instance_id)
            if role not in {"dt8_box", "dt6_box"}:
                continue
            option = ctx.layout.placement.assignments.get(landing.id)
            if option is None:
                continue  # Missing assignments are reported by the routing and DT checks.
            key = f"{role[:3]}:{option.terminal_id}"
            subjects = (id, landing.instance_id, option.terminal_id)
            path = _rules("connector_pins", key)
            expected = a.fact(pins.get(key), path, subjects)
            configured.add(key)
            if expected is None:
                continue
            root = grid.root(expected)
            prior, prior_key = functions.setdefault(root, (expected, key))
            if prior != expected:
                a.add("fail", subjects, f"Distinct DT functions {prior} and {expected} share a copper set",
                      refs=(path, _rules("connector_pins", prior_key)))
            if grid.root(other.node_id) != root:
                a.add("fail", subjects, f"DT cavity must carry the approved {expected} function",
                      refs=(path, _schedule("conductors", id), _schedule("landings", landing.id)))
            if expected not in _RAILS and expected != "gnd_star" and grid.powered(other.node_id):
                a.add("fail", subjects, "Power rail reaches a DT signal cavity", refs=(path, _schedule("conductors", id)))
    for key in sorted(pins.keys() - configured):
        a.add("fail", key, "No scheduled conductor reaches the required DT cavity", refs=(_rules("connector_pins", key),))


def routed_schedule(ctx, a):
    _report_stud_stack(ctx, a)
    inputs = ctx.inputs
    schedule, layout = inputs.schedule, ctx.layout
    branches = _branch_assignments(ctx, a)
    leads = _factory_leads(inputs)
    _connector_functions(ctx, a, _actual_grid(ctx, a))
    used_splices = {}
    occupied = {}
    for id in sorted(set(layout.routes) - set(schedule.conductors)):
        a.add("fail", id, "Unscheduled or duplicate conductor route", refs=(_layout("routes", id),))
    for id in sorted(set(layout.placement.assignments) - set(schedule.landings)):
        a.add("fail", id, "Unscheduled landing assignment", refs=(_layout("placement", "assignments", id),))
    for id, conductor in sorted(schedule.conductors.items()):
        path = _schedule("conductors", id)
        role = a.fact(conductor.role, path + "/role", id)
        if role is not None and role not in CONDUCTOR_ROLES:
            a.add("fail", id, "Unknown conductor role", refs=(path + "/role",))
        profile_id = a.fact(conductor.profile_id, path + "/profile_id", id)
        allowed = a.fact(conductor.splice_part_ids, path + "/splice_part_ids", id)
        first = _selected(ctx, a, conductor.a_landing_id)
        last = _selected(ctx, a, conductor.b_landing_id)
        route = layout.routes.get(id)
        route_ref = _layout("routes", id)
        if route is None or route.conductor_id != id or conductor.id != id:
            a.add("fail", id, "Scheduled conductor is missing or does not match its route identity", refs=(path, route_ref))
            continue
        if not route.spans or len(route.spans) != len(route.splice_ids) + 1:
            a.add("fail", id, "Ordered span count does not match placed splice count", refs=(route_ref,))
        if route.spans and ((first is not None and route.spans[0].a != first) or
                            (last is not None and route.spans[-1].b != last)):
            a.add("fail", id, "Route endpoints do not match the scheduled ordered landings", refs=(path, route_ref))
        profiles = _span_profiles(ctx, a, id, conductor, route, profile_id)
        if route.splice_ids or not any(_landing_leads(ctx, conductor)):
            _schedule_gauge(ctx, a, conductor, _profile(ctx, a, id, profile_id))
        landings = _ends(schedule, conductor)
        for ref, landing_id, expected in ((first, conductor.a_landing_id, profiles[0]),
                                          (last, conductor.b_landing_id, profiles[-1])):
            if ref is None:
                continue
            term = _check_exit(ctx, a, id, ref, expected, _part(inputs, ref.instance_id), route_ref)
            landing = schedule.landings[landing_id]
            electrical = branches.get((landing.instance_id, landing.node_id), landing.node_id)
            grid_alias = (term is not None and term.electrical_node not in POWER_NODES and all(
                getattr(_terminal(_part(inputs, ref.instance_id), choice.terminal_id), "electrical_node", None)
                == term.electrical_node for choice in landing.choices.value
            ))
            if term is not None and electrical != term.electrical_node and (
                    not grid_alias or (landing.instance_id, landing.node_id) in branches):
                a.add("fail", (id, landing_id), "Landing has been switched to a different electrical node or fuse output",
                      refs=(_schedule("landings", landing_id), route_ref))
        for i, span in enumerate(route.spans):
            span_ref = _layout("routes", id, "spans", i)
            if role != "usb":
                _span_insulation(a, id, inputs.wire_profiles.get(profiles[i]), span, (first, last), leads, span_ref)
            if profiles[i] is not None and span.profile_id != profiles[i]:
                a.add("fail", (id, span.profile_id), "Physical span uses a different profile from the scheduled lead or extension",
                      refs=(span_ref, path + "/profile_id"))
            for ref in (span.a, span.b):
                slot = (ref.instance_id, ref.terminal_id, ref.slot)
                if slot in occupied:
                    a.add("fail", (id, occupied[slot], ref.instance_id), "Physical terminal slot is occupied more than once",
                          refs=(span_ref,))
                occupied[slot] = id
        for i, splice_id in enumerate(route.splice_ids):
            splice = layout.splices.get(splice_id)
            splice_ref = _layout("splices", splice_id)
            if splice_id in used_splices:
                a.add("fail", (id, splice_id, used_splices[splice_id]), "Physical splice is used more than once", refs=(splice_ref,))
            used_splices[splice_id] = id
            part = inputs.parts.get(splice.part_id) if splice is not None else None
            if (splice is None or splice.id != splice_id or splice.conductor_id != id or part is None or
                    allowed is not None and splice.part_id not in allowed):
                a.add("fail", (id, splice_id), "Splice is missing, belongs to another conductor or is not authorized",
                      refs=(splice_ref, path + "/splice_part_ids"))
                continue
            roles = a.fact(part.role_tags, _parts("parts", part.id, "role_tags"), (id, splice_id))
            if roles is not None and "splice" not in roles:
                a.add("fail", (id, splice_id), "Selected part is not splice hardware", refs=(splice_ref,))
            if i + 1 >= len(route.spans):
                continue
            refs = route.spans[i].b, route.spans[i + 1].a
            if any(ref.instance_id != splice_id for ref in refs):
                a.add("fail", (id, splice_id), "Adjacent ordered spans do not land on opposite sides of the placed splice",
                      refs=(route_ref, splice_ref))
                continue
            ends = [_check_exit(ctx, a, id, ref, profiles[index], part, splice_ref)
                    for index, ref in zip((i, i + 1), refs)]
            if all(ends) and not _common_path(part, ends[0].electrical_node, ends[1].electrical_node):
                a.add("fail", (id, splice_id), "Splice has no declared conductive path between its two occupied ends",
                      refs=(splice_ref, _parts("parts", part.id, "internal_edges")))
        _check_waypoints(ctx, a, id, conductor)
    for id in sorted(set(layout.splices) - set(used_splices)):
        a.add("fail", id, "Placed splice is not traversed by any scheduled route", refs=(_layout("splices", id),))
    _battery_return(ctx, a)


def _battery_return(ctx, a, grid=None):
    inputs = ctx.inputs
    schedule = inputs.schedule
    routed_only = grid is None
    if routed_only:
        grid = _schedule_grid(ctx, a)
    lvd = [id for id, instance in sorted(schedule.instances.items()) if instance.role == "lvd"]
    cutoff = [edge for edge in grid.physical if edge.owner in lvd and edge.kind == "lvd"]
    sides = _LVD_POLES
    if (routed_only and not cutoff) or len(cutoff) > 2 or len({(edge.line, edge.load) for edge in cutoff}) != len(cutoff):
        a.add("fail", (*lvd, "battery_minus", "gnd_star"), _NO_LVD_CUTOFF,
              refs=(_schedule("instances"), *(edge.ref for edge in cutoff)))
    for edge in cutoff:
        if (edge.line, edge.load) not in sides or grid.root(edge.line) == grid.root(edge.load):
            a.add("fail", edge.owner, "LVD cutoff is outside the battery loop or shorted by copper",
                  refs=(edge.ref, _schedule("conductors")))
    if len(lvd) == 1:
        part = _part(inputs, lvd[0])
        poles = []
        paths = []
        for name in ("negative_switch", "positive_common"):
            fact = part.observations.get(name) if part is not None else None
            ref = _parts("parts", part.id, "observations", name) if part else _schedule("instances", lvd[0])
            paths.extend(fact_refs(fact, ref))
            value = _value(fact)
            if type(value) is bool and (_maker_fact(inputs, fact) or _measurement(inputs.sources, fact)):
                poles.append(value)
            elif value is None:
                a.accept_null(ref)
        path = paths[0]
        if len(set(poles)) > 1:
            a.add("fail", lvd[0], "Documented LVD pole statements contradict one another", refs=tuple(paths))
        elif not poles:
            a.add("provisional", lvd[0], "switched pole not verified", refs=tuple(paths))
            if len(cutoff) != 2:
                a.add("fail", lvd[0], "Both LVD poles must be isolated while switched pole is unknown", refs=(path,))
        elif len(cutoff) == 1 and (cutoff[0].line, cutoff[0].load) in sides:
            edge = cutoff[0]
            side = sides.index((edge.line, edge.load))
            other = sides[1 - side]
            if poles[0] is not bool(side) or grid.root(other[0]) != grid.root(other[1]):
                a.add("fail", edge.owner, "LVD cutoff must match the stated pole and the other pole must be common",
                      refs=(edge.ref, path))
        elif len(cutoff) == 2:
            a.add("fail", lvd[0], "A documented LVD may open only its stated pole", refs=(path,))
    from_lvd = []
    for id, conductor in sorted(schedule.conductors.items()):
        first, last = _ends(schedule, conductor)
        if first is None or last is None:
            continue
        for near, far in ((first, last), (last, first)):
            if near.node_id == "gnd_star" and near.instance_id in lvd and _role(inputs, far.instance_id) == "gnd_bar":
                from_lvd.append((id, conductor.role.value))
    if not from_lvd:
        a.add("fail", (*lvd, "gnd_star"), "Battery return does not traverse the scheduled LVD terminals to GND star",
              refs=(_schedule("instances"), _schedule("conductors")))
    for id, role in from_lvd:
        if role != "return":
            a.add("fail", id, "LVD ground-star link must be a return", refs=(_schedule("conductors", id),))


def _stud_stack_contact(ctx):
    indices, fault = _stud_stack_binding(ctx.source.inputs.schedule)
    if not indices and fault is None:
        return (), None, ()
    selection_refs = tuple(_layout("placement", "assignments", id) for id, _, _ in _STUD_LANDINGS)
    refs = (*selection_refs, _schedule("fixed_connections", indices[0]) if len(indices) == 1
            else _schedule("fixed_connections"))
    if fault is not None:
        return indices, fault, refs

    ends = []
    for id, _, node in _STUD_LANDINGS:
        landing = ctx.inputs.schedule.landings[id]
        selection = ctx.layout.placement.assignments.get(id)
        if selection is None or selection not in (landing.choices.value or ()):
            return indices, "Stud stack requires an explicit allowed selection for both landings", refs
        owner = landing.instance_id
        ref = TerminalRef(owner, selection.terminal_id, selection.exit_option_id, selection.slot)
        term, option = _exit(_part(ctx.inputs, owner), ref)
        if option is None or term.electrical_node != node:
            return indices, "Stud stack selection does not terminate on its prescribed electrical node", refs
        ends.append((ref, option))

    pickup, exit_option = ends[0]
    high, _ = ends[1]
    pose = ctx.layout.placement.poses.get(high.instance_id)
    refs = (*refs, _layout("placement", "poses", high.instance_id))
    parent, mount = mount_for(ctx, high.instance_id)
    instance = ctx.inputs.schedule.instances[high.instance_id]
    if (not at_mount_origin(pose) or parent != pickup.instance_id or mount is None or
            mount.seat_id not in exit_option.occupied_volume_ids or
            pose.mount_id not in (instance.mount_ids.value or ()) or pose.turn not in (mount.allowed_turns.value or ())):
        return indices, "Stud stack must use the selected pickup's own seat at zero offset", refs

    if ctx.scene is None or ctx.scene.placement != ctx.layout.placement:
        return indices, "Stud stack cannot be closed without the resolved placement", refs
    a = ctx.scene.terminals.get(pickup)
    b = ctx.scene.terminals.get(high)
    mounting_owner = ctx.scene.frames.get(parent)
    mount_origin = mount.frame.origin_mm.value
    if a is None or b is None or mounting_owner is None or mount_origin is None:
        return indices, "Stud stack cannot be closed without both resolved exits and the mount origin", refs
    origin = geometry.transform(mounting_owner, mount_origin)
    if max(dist(a.point_mm, origin), dist(b.point_mm, origin), dist(a.point_mm, b.point_mm)) > RESIDUAL:
        return indices, "Stud stack exits and carrying mount origin do not coincide", refs
    if dist(a.outward_axis, tuple(-v for v in b.outward_axis)) > RESIDUAL:
        return indices, "Stud stack high-side exit does not face back into the pickup barrel", refs
    return (), None, refs


def _report_stud_stack(ctx, a):
    _, fault, refs = ctx.shared(_stud_stack_contact)
    if refs:
        a.add("fail" if fault is not None else "pass", tuple(id for id, _, _ in _STUD_LANDINGS),
              fault or "Selected ring-terminal stud stack is closed", refs=refs)


def _schedule_grid(ctx, a=None, *, finish=True, open_lvd=False):
    open_stud, _, _ = ctx.shared(_stud_stack_contact)
    return _Grid(ctx.inputs if not open_lvd else ctx.source.inputs, finish=finish, open_lvd=open_lvd,
                 audit=None if open_lvd else a, open_stud=open_stud)


def _actual_grid(ctx, a, *, open_lvd=False):
    grid = _schedule_grid(ctx, a, finish=False, open_lvd=open_lvd)
    for id, splice in sorted(ctx.layout.splices.items()):
        part = ctx.inputs.parts.get(splice.part_id)
        if part is not None and id not in ctx.inputs.schedule.instances:
            for index, edge in enumerate(part.internal_edges):
                line, load = f"{id}:{edge.a_node}", f"{id}:{edge.b_node}"
                if edge.kind == "common":
                    grid.join(line, load)
                if open_lvd:
                    grid.physical.append(_Edge(id, line, load, edge.kind, _parts("parts", part.id, "internal_edges", index)))
    for route in ctx.layout.routes.values():
        for span in route.spans:
            nodes = []
            for ref in (span.a, span.b):
                part = _part(ctx.inputs, ref.instance_id)
                if part is not None:
                    term = _terminal(part, ref.terminal_id)
                    if term is not None:
                        nodes.append(grid.node(ref.instance_id, term.electrical_node))
                elif ref.instance_id in ctx.layout.splices:
                    splice = ctx.layout.splices[ref.instance_id]
                    term = _terminal(ctx.inputs.parts.get(splice.part_id), ref.terminal_id)
                    if term is not None:
                        nodes.append(f"{ref.instance_id}:{term.electrical_node}")
            if len(nodes) == 2:
                grid.join(*nodes)
    if not open_lvd:
        grid.finish(a)
    return grid


def fuse_isolation(ctx, a):
    _fuse_isolation(ctx, a, _actual_grid(ctx, a))


def _fuse_isolation(ctx, a, grid):
    outputs = {}
    branch_ids = {_schedule("branches", key): key for key in grid.s.branches}
    for branch_id in grid.bad_branches:
        a.add("fail", branch_id, "Branch fuse inputs do not share a defined feed", refs=(_schedule("branches", branch_id),))
    for edge in grid.edges:
        if edge.kind != "fuse":
            continue
        line, load = grid.root(edge.line), grid.root(edge.load)
        branch = branch_ids.get(edge.ref)
        witness = branch if branch is not None else edge.owner or edge.load
        if branch is not None:
            pair = ctx.layout.placement.branch_pairs.get(branch)
            if pair is not None:
                physical = grid.root(grid.node(edge.owner, pair[1]))
                # Compare both the physical cavity and its scheduled logical destination.
                if physical != load:
                    outputs.setdefault(physical, []).append((witness, edge.ref))
                if physical == line:
                    a.add("fail", (witness, edge.owner), "Selected fuse output is in its own upstream copper set", refs=(edge.ref,))
        if line == load:
            a.add("fail", witness, "Fuse load and source belong to the same copper set (bypass)", refs=(edge.ref,))
        outputs.setdefault(load, []).append((witness, edge.ref))
    for node, mates in sorted(outputs.items()):
        if len({witness for witness, _ in mates}) > 1:
            a.add("fail", tuple(witness for witness, _ in mates), f"Distinct fuse outputs share copper set {node}",
                  refs=tuple(path for _, path in mates))


def main_fuse_rating(ctx, a):
    inputs = ctx.inputs
    plan = inputs.rules.protection
    fuse, holder = plan.main_fuse_instance_id, plan.main_holder_instance_id
    grid = _schedule_grid(ctx, a)
    if _role(inputs, fuse) != "main_fuse" or _role(inputs, holder) != "main_fuse_holder" or not any(
        edge.owner == fuse and edge.kind == "fuse" and edge.line == grid.root("battery_plus")
        and edge.load == grid.root("main_fused_plus") and edge.line != edge.load for edge in grid.edges
    ):
        a.add("fail", (fuse, holder), "Main fuse is not installed in series on battery positive",
              refs=(_rules("protection"), _schedule("instances", fuse), _schedule("instances", holder)))
    for id, quantity, key, guard, equal in (
        (fuse, "current_a", "main_fuse_a", 10.0, True),
        (fuse, "interruption_vdc", "main_fuse_min_vdc", 58.0, False),
        (holder, "operating_vdc", "main_fuse_min_vdc", 58.0, False),
    ):
        requirement = a.fact(inputs.rules.limits.get(key), _rules("limits", key), id)
        threshold = guard if equal or requirement is None else max(guard, requirement)
        part = _part(inputs, id)
        rating_key, rating = limit(part, quantity, "whole_part")
        path = _parts("parts", part.id, "ratings", rating_key, "max") if rating else _schedule("instances", id)
        maximum = a.fact(rating.max if rating else None, path, id, label=quantity)
        if maximum is not None:
            outcome = "fail" if (maximum != threshold if equal else maximum < threshold) else "pass"
            a.add(outcome, id, f"Main protection {quantity} {'must equal' if equal else 'must meet'} {threshold:g}",
                  observed=maximum, limit=threshold, unit="A" if equal else "V DC", refs=(path, _rules("limits", key)))


def _paired_profiles(ctx, a, positive, returned):
    schedule = ctx.inputs.schedule
    ends, extensions, has_extension, factory = [], [], [], []
    for conductor in (positive, returned):
        sides = _ends(schedule, conductor)
        scheduled = a.fact(conductor.profile_id, _schedule("conductors", conductor.id, "profile_id"), conductor.id)
        route = ctx.layout.routes.get(conductor.id)
        profiles = _span_profiles(ctx, a, conductor.id, conductor, route, scheduled)
        stock = next((side for side, _, _ in _landing_leads(ctx, conductor)), None)
        ends.append({land.instance_id: (profiles[0 if side == 0 else -1], side == stock)
                     for side, land in enumerate(sides) if land is not None})
        extensions.append(scheduled if len(profiles) > 1 else profiles[0])
        has_extension.append(len(profiles) > 1 or stock is None)
        if stock is not None:
            factory.append(profiles[0 if stock == 0 else -1])

    # A fused input can pair its upstream leg to an extension and its
    # downstream leg to the factory return at the converter.
    left, right = ends
    pairs = [(left[id][0], right[id][0]) for id in sorted(left.keys() & right.keys()) if left[id][1] or right[id][1]]
    if not pairs and len(factory) == 2:
        pairs.append(tuple(factory))
    extension = tuple(extensions)
    if (not pairs or all(has_extension)) and extension not in pairs:
        pairs.append(extension)
    return pairs


def return_gauges(ctx, a):
    schedule = ctx.inputs.schedule
    for id, positive in sorted(schedule.conductors.items()):
        if positive.role.value not in _POSITIVE:
            continue
        pair_path = _schedule("conductors", id, "paired_return_id")
        ret_id = positive.paired_return_id.value
        if ret_id is None:
            a.add("fail", id, "Power conductor is missing its required return", refs=(pair_path,))
            continue
        other = schedule.conductors.get(ret_id)
        refs = (id, ret_id)
        a.fact(positive.paired_return_id, pair_path, refs)
        if other is None or other.role.value != "return":
            a.add("fail", refs, "Positive's paired conductor is not a scheduled return", refs=(pair_path,))
            continue
        for profiles in _paired_profiles(ctx, a, positive, other):
            awgs = []
            paths = []
            for conductor, profile_id in zip((positive, other), profiles):
                profile = _profile(ctx, a, conductor.id, profile_id)
                path = (_parts("wire_profiles", profile.id, "awg") if profile is not None
                        else _schedule("conductors", conductor.id, "profile_id"))
                paths.append(path)
                awgs.append(a.fact(profile.awg if profile is not None else None, path, refs))
            if None not in awgs:
                a.add("pass" if awgs[0] == awgs[1] else "fail", refs, "Return gauge must match its paired positive",
                      observed=float(awgs[1]), limit=float(awgs[0]), unit="AWG", refs=(pair_path, *paths))


def power_topology(ctx, a):
    _power_topology(ctx, a, _actual_grid(ctx, a))


def _power_topology(ctx, a, grid):
    _report_stud_stack(ctx, a)
    inputs = ctx.inputs
    schedule = inputs.schedule
    refs = (_schedule("conductors"), _schedule("instances"), _schedule("fixed_connections"))

    def require(condition, subjects, message, *paths):
        if not condition:
            a.add("fail", subjects, message, refs=paths or refs)

    groups = defaultdict(list)
    for id, instance in sorted(schedule.instances.items()):
        groups[instance.role].append(id)
    for role in ("battery", "battery_adapter", "main_fuse", "main_fuse_holder", "master_switch", "lvd",
                 "hv_bar", "gnd_bar", "conv_24v", "conv_9v", "conv_5v", "branch_fuse_block",
                 "nano", "dfplayer"):
        require(len(groups[role]) == 1, (role, *groups[role]), f"Power architecture requires exactly one {role}")

    positive = {key: grid.root(key) for key in ("battery_plus", "main_fused_plus", "switched_plus",
                                               "hv_plus", "out_24v", "out_9v", "out_5v")}
    negative = {key: grid.root(key) for key in ("battery_minus", "gnd_star", "nano-return", "audio-return",
                                               "logic-return", "five-body-in-minus", "five-body-out-minus")}
    for pos, root in positive.items():
        for neg, neg_root in negative.items():
            require(root != neg_root, (pos, neg), "Positive and return nodes share a copper set")
    for key, root in positive.items():
        require(all(root != other or key == node or {key, node} == {"switched_plus", "hv_plus"} and any(
                    edge.owner in groups["lvd"] and edge.kind == "common" and
                    {edge.line, edge.load} == {"switched_plus", "lvd_load_plus"} for edge in grid.physical
                    ) for node, other in positive.items()),
                key, "Distinct power rails or protected supply stages share a copper set")

    for kind, owners, source, dest in (
        ("fuse", groups["main_fuse"], "battery_plus", "main_fused_plus"),
        ("switch", groups["master_switch"], "main_fused_plus", "switched_plus"),
    ):
        require(any(edge.kind == kind and edge.owner in owners and
                    grid.root(edge.line) == positive[source] and grid.root(edge.load) == positive[dest]
                    for edge in grid.edges), (*owners, source, dest), f"Missing required directed {kind} power path")
    _battery_return(ctx, a, grid)

    _connector_functions(ctx, a, grid)
    open_grid = _actual_grid(ctx, a, open_lvd=True)
    physical = ((edge.owner, edge.line, edge.load, edge.kind, edge.ref) for edge in open_grid.physical)
    for subjects, reason, ref in _upstream_faults(inputs, open_grid.root, open_grid.node, physical):
        a.add("fail", subjects, reason, refs=(ref,))
    links = []
    for id, conductor in sorted(schedule.conductors.items()):
        start, end = _ends(schedule, conductor)
        if start is None or end is None:
            require(False, id, "Power topology contains an unknown landing", _schedule("conductors", id))
            continue
        links.append((id, conductor, start, end))
        left, right = grid.root(start.node_id), grid.root(end.node_id)
        endpoint_roles = {_role(inputs, start.instance_id), _role(inputs, end.instance_id)}
        if positive["out_24v"] in (left, right):
            require(endpoint_roles == {"conv_24v", "branch_fuse_block"},
                    id, "Unfused 24 V rail may land only on its converter and branch block feed", _schedule("conductors", id))
        if positive["out_9v"] in (left, right):
            require("conv_9v" in endpoint_roles and bool(endpoint_roles & {"nano", "control_board"}) and
                    any(_role(inputs, landing.instance_id) in {"nano", "control_board"} and landing.node_id == "nano_vin"
                        for landing in (start, end)),
                    id, "The 9 V rail may feed only Nano VIN or its board pad", _schedule("conductors", id))

    def attached(roles, node, wire_role="supply"):
        return any(conductor.role.value == wire_role and
                   {_role(inputs, first.instance_id), _role(inputs, last.instance_id)} == roles and
                   node in (first.node_id, last.node_id) for _, conductor, first, last in links)

    for roles, node, wire_role in (
        ({"lvd", "hv_bar"}, "lvd_load_plus", "supply"),
        ({"conv_24v", "branch_fuse_block"}, "out_24v", "supply"),
    ):
        require(attached(roles, node, wire_role), tuple(sorted(roles)), f"Missing scheduled power link at {node}")
    boards = {landing.instance_id for _, _, first, last in links for landing in (first, last)
              if landing.node_id == "nano_vin" and _role(inputs, landing.instance_id) == "control_board"}
    nano_board = any(
        any(mount.partition(":")[0] in boards for mount in schedule.instances[iid].mount_ids.value or ())
        and any(term.electrical_node == "nano_vin" for term in _part(inputs, iid).terminals)
        for iid in groups["nano"] if _part(inputs, iid) is not None
    )
    require(attached({"conv_9v", "nano"}, "nano_vin") or
            nano_board and attached({"conv_9v", "control_board"}, "nano_vin"),
            "nano_vin", "Missing scheduled 9 V feed to Nano VIN")
    require(grid.upstream("hv_plus")[0] in groups["battery"], "hv_plus",
            "HV bar is not supplied through the battery, main fuse, switch and LVD")

    for role, rail in (("conv_24v", "out_24v"), ("conv_9v", "out_9v"), ("conv_5v", "out_5v")):
        edges = [edge for edge in grid.edges if edge.owner in groups[role] and edge.kind == "isolated_channel"]
        require(any(grid.upstream(edge.line)[0] in groups["battery"] and
                    grid.root(edge.load) == positive[rail] for edge in edges),
                (*groups[role], rail), "Converter transfer does not connect the battery-fed input to its intended output")
    fed = {landing.instance_id for _, _, first, last in links for landing in (first, last)
           if grid.root(landing.node_id) == positive["out_5v"]}
    for role in ("level_shifter", "dfplayer", "fan"):
        for id in groups[role]:
            instance = schedule.instances[id]
            pose = ctx.layout.placement.poses.get(id)
            mounts = instance.mount_ids.value or ()
            mount = pose.mount_id if pose is not None else mounts[0] if len(mounts) == 1 else None
            board = mount.partition(":")[0] if mount is not None and mount in mounts else None
            wired = any(landing.instance_id == id for _, _, first, last in links for landing in (first, last)
                        if grid.powered(landing.node_id))
            child = _part(inputs, id)
            on_board = (board in fed and _role(inputs, board) == "control_board" and not wired and child is not None
                        and any(terminal.electrical_node == "out_5v" for terminal in child.terminals))
            require(id in fed or on_board, id, "Logic load must be supplied by the 5 V rail")
    for edge in grid.edges:
        owner = _role(inputs, edge.owner)
        if (grid.root(edge.line) == positive["out_9v"] or grid.root(edge.load) == positive["out_9v"]) and not (
                edge.kind == "isolated_channel" and owner == "conv_9v" and grid.root(edge.load) == positive["out_9v"]):
            require(False, (edge.owner or edge.load, "out_9v"), "An extra internal edge touches the 9 V rail", edge.ref)
    branches = [branch.load_node_id for branch in schedule.branches.values()]
    require(sorted(branches) == sorted(_BRANCH_AMPS), "branch-fuses", "Exactly the four approved branch loads need individual fuses")
    for branch_id, branch in sorted(schedule.branches.items()):
        node = grid.root(branch.load_node_id)
        path = _schedule("branches", branch_id, "fuse_rating_a")
        amps = a.fact(branch.fuse_rating_a, path, branch_id)
        required = _BRANCH_AMPS.get(branch.load_node_id)
        if amps is not None and amps != required:
            a.add("fail", branch_id, "Branch fuse must match the approved load value",
                  observed=amps, limit=required, unit="A", refs=(path,))
        require(any(edge.kind == "fuse" and edge.owner == branch.fuse_instance_id and grid.root(edge.line) == positive["out_24v"]
                    and grid.root(edge.load) == node and edge.ref == _schedule("branches", branch_id) for edge in grid.edges),
                branch_id, "Branch is not downstream of its own 24 V fuse")
        expected = "dt8_box" if branch.load_node_id in ("br_body", "br_neck_head") else "dt6_box"
        require(any(conductor.role.value == "branch_positive" and
                    any(landing.instance_id == branch.fuse_instance_id and landing.node_id == branch.load_node_id
                        for landing in (first, last)) and
                    any(_role(inputs, landing.instance_id) == expected for landing in (first, last))
                    for _, conductor, first, last in links),
                branch_id, "Branch does not feed the intended DT housing")

    resistors = [edge for edge in grid.edges if edge.kind == "resistor" and edge.owner in groups["resistor"] and
                 grid.root(edge.line) == positive["hv_plus"] and grid.root(edge.load) == grid.root("sense_limited")]
    require(len(resistors) == 1, ("hv_plus", "sense_limited"), "HV sense is not protected by a series resistor")
    if len(resistors) == 1:
        require(not any(grid.root("sense_limited") == root for root in positive.values()),
                (resistors[0].owner, "sense_limited"), "The sense path bypasses its resistor onto a power rail")
    _resistor_capacity(ctx, a, grid)


def _resistor_capacity(ctx, a, grid):
    for edge, refs in grid.unverified_returns.items():
        a.add("provisional", edge.owner or "fixed connection", "resistance not verified", refs=refs)
    if not grid.resistors:
        return
    rule = _rules("protection", "layout_derate_factor")
    factor = a.fact(ctx.inputs.rules.protection.layout_derate_factor, rule, "resistive limits")
    segments = defaultdict(list)
    for edge, (line, load, minimum, nominal, proven, path) in grid.resistors.items():
        if not proven:
            a.note(*fact_refs(minimum, path + "/min"))
            a.accept_null(path + "/min")
            a.add("provisional", edge.owner, "resistance not verified", refs=(path,))
        suffix = "/min" if proven else "/conditions/nominal_ohm"
        ohms = a.fact(minimum if proven else nominal, path + suffix, edge.owner)
        if ohms is None or ohms <= 0:
            if ohms is not None:
                a.add("fail", edge.owner, "Resistance must be positive", refs=(path + suffix,))
            continue
        if load not in grid.return_roots:
            segments[load].append((line, ohms, edge.owner, path + suffix))
    if factor is None or not 0 < factor <= 1:
        return

    # Walk back to the rail before dividing its voltage by the sum of the
    # series minimums. Independent paths rejoining a copper set all count.
    cache = {}
    active = set()

    def bounds(node, subject, ref):
        if node in cache:
            return cache[node]
        if node in active:
            a.add("blocked", subject, "Resistance trace contains a loop without an independent supply proof", refs=(ref,))
            return ()
        paths = []
        active.add(node)
        for line, ohms, owner, path in segments.get(node, ()):
            for voltage, upstream, owners, refs in bounds(line, owner, path):
                paths.append((voltage, upstream + ohms, (*owners, owner), (*refs, path)))
        if node not in segments or grid.powered(node):
            feeder, _ = grid.upstream(node)
            source = _part(ctx.inputs, feeder)
            key, supply = limit(source, "operating_vdc", "output")
            vpath = _rating_refs(source, key, "max") if supply is not None else ref
            voltage = a.fact(supply.max if supply is not None else None, vpath, subject)
            if voltage is not None:
                paths.append((voltage, 0.0, (), (vpath,)))
        active.remove(node)
        cache[node] = paths
        return paths

    loads = defaultdict(list)
    for load, links in segments.items():
        _, _, owner, ref = links[0]
        paths = [(voltage / ohms, owners, refs) for voltage, ohms, owners, refs in bounds(load, owner, ref) if ohms]
        downstream, pending = {load}, [load]
        while pending:
            for branch in grid.leaving[pending.pop()]:
                if (branch.kind in _SERIES and branch.load not in downstream and
                        branch.load not in grid.return_roots):
                    downstream.add(branch.load)
                    pending.append(branch.load)
        for node in downstream:
            loads[node].extend(paths)
    for id, conductor in sorted(grid.s.conductors.items()):
        first, _ = _ends(grid.s, conductor)
        bounds = loads.get(grid.root(first.node_id)) if first is not None else None
        if not bounds:
            continue
        subjects = (id, *dict.fromkeys(owner for _, owners, _ in bounds for owner in owners))
        refs = (rule, *dict.fromkeys(ref for _, _, refs in bounds for ref in refs))
        amps = sum(bound for bound, _, _ in bounds)
        route = ctx.layout.routes.get(id)
        spans = route.spans if route is not None and route.spans else (None,)
        profiles = _span_profiles(ctx, a, id, conductor, route, conductor.profile_id.value)
        for span, pid in zip(spans, profiles):
            profile = ctx.inputs.wire_profiles.get(pid)
            if profile is not None:
                ampacity_path = _parts("wire_profiles", pid, "base_ampacity_a")
                base = a.fact(profile.base_ampacity_a, ampacity_path, id)
                if base is not None:
                    capacity = base * factor
                    a.add("fail" if amps > capacity else "pass", subjects,
                          "Resistor worst-case current compared with derated wire ampacity",
                          observed=amps, limit=capacity, unit="A", refs=(*refs, ampacity_path))
            for owner, contact in _conductor_contacts(ctx, conductor, span):
                _contact_current(ctx, a, subjects, owner, contact, amps, factor)


class _Grades:
    """Collects rating_conformance into one finding per graded bound of a rating.

    Whatever is read or reported while a rating is graded counts against that rating, and what
    was read before, such as the topology, against all of them. No issue is left without a finding.
    """

    def __init__(self, ctx, a):
        self.ctx, self.a, self.rows, self.graded, self.held = ctx, a, {}, [], []

    def note(self, *refs):
        self.a.note(*refs)

    def fact(self, fact, path, subjects, **_):
        """The value of a fact; its reader's finding answers for its status."""
        _note_fact(self.a, fact, path)
        return _value(fact)

    def add(self, outcome, subjects, message, *, observed=None, limit=None, unit=None, refs=(), rating=None):
        if rating is None:
            self.held.append((outcome, message, refs))
        else:
            self.graded.append((outcome, message, limit, unit, refs, rating))

    @contextmanager
    def rating(self, id, part, quantity, applies_to):
        """Grade one rating of one instance."""
        self.graded, self.held = [], []
        with self.ctx.reading() as reads:
            yield
        _, rating = limit(part, quantity, applies_to)
        fact = None if rating is None else rating.max or rating.min
        source = fact.source_id if fact is not None else part.mpn.source_id if part is not None else self.ctx.inputs.rules.id
        scope = ExceptionScope(quantity, applies_to, "max", None, source, None)
        weak = sorted(unqualified(reads))
        self.note(*reads)
        if weak:
            self.held.append(("blocked", "rating rests on facts without qualified evidence", weak))
        blocks = [row for row in self.held if row[0] != "fail"]
        for outcome, message, limit_, unit, refs, finding in self.graded:
            for held, why, cited in blocks:
                refs = (*refs, *cited)
                if OUTCOMES[held] > OUTCOMES[outcome]:
                    outcome, message = held, why
            self._keep(id, part, outcome, message, limit_, unit, refs, finding)
        for outcome, message, refs in self.held if not self.graded else [row for row in self.held if row[0] == "fail"]:
            self._keep(id, part, outcome, message, None, None, refs, RatingFinding(id, scope, None, None, outcome))

    def _keep(self, id, part, outcome, message, limit_, unit, refs, finding):
        key = id, "" if part is None else part.id, *(str(x) for x in _scope_key(finding.scope))
        self.rows.setdefault(key, []).append((outcome, message, limit_, unit, refs, finding))

    def report(self, common):
        weak = sorted(unqualified(common))
        self.note(*common)
        for _, rows in sorted(self.rows.items()):
            outcome, message, limit_, unit, _, finding = max(
                rows, key=lambda row: (OUTCOMES[row[0]], row[5].required.hi if row[5].required is not None else 0.))
            if weak and outcome == "pass":
                outcome, message = "blocked", "power topology rests on facts without qualified evidence"
            finding = RatingFinding(finding.instance_id, finding.scope, finding.documented, finding.required, outcome)
            self.a.add(outcome, finding.instance_id, message, observed=finding.documented, limit=limit_, unit=unit, rating=finding,
                       refs=(*dict.fromkeys(ref for row in rows for ref in row[4]), *(weak if outcome == "blocked" else ())))


def _scope_key(scope):
    return scope.quantity, scope.applies_to, scope.bound, scope.condition_key, scope.source_id, scope.required_range


def _grading(a, id, part, quantity, applies_to):
    return a.rating(id, part, quantity, applies_to) if isinstance(a, _Grades) else nullcontext()


def _rating_refs(part, key, *field):
    return _parts("parts", part.id, "ratings", key, *field)


def _rating_finding(ctx, a, id, part, key, rating, fact, bound, required, *, rejected=False, engineering=False,
                    condition=None, disposition=None, required_range=None, refs=()):
    field = ("conditions", condition) if bound == "condition" else (bound,)
    ref = _rating_refs(part, key, *field) if rating is not None else _schedule("instances", id, "part_id")
    if bound == "range":
        ref = _rating_refs(part, key, "min" if fact is rating.min else "max")
    _note_fact(a, fact, ref)
    value = _value(fact)
    observed = IntervalBound(value, value) if _numeric(value) else None
    if bound == "range" and _numeric(_value(rating.min)) and _numeric(_value(rating.max)) and rating.min.value <= rating.max.value:
        observed = IntervalBound(rating.min.value, rating.max.value)
    source = fact.source_id if fact is not None else part.mpn.source_id
    scope = ExceptionScope(rating.quantity, rating.applies_to, bound, condition, source, required_range)
    if rejected:
        finding = "fail"
    elif value is None or (engineering and (not _maker_fact(ctx.inputs, fact) or not label_identified(ctx.inputs, part))):
        finding = "blocked"
    elif fact.status not in ("requirement", "approved_decision", "datasheet", "measured"):
        finding = "provisional"
    else:
        finding = "pass"
    a.add(disposition or finding, id, f"{scope.quantity}/{scope.applies_to} {condition or bound} {finding}",
          observed=observed, limit=None if required is None else required.hi,
          unit="A" if scope.quantity.endswith("_a") and condition != "vdc" else "V DC" if
          scope.quantity.endswith("_vdc") or condition == "vdc" else None,
          refs=(*fact_refs(fact, ref), *refs), rating=RatingFinding(id, scope, observed, required, finding))


def _input_rating(ctx, a, id, feeder, *, engineering):
    part = _part(ctx.inputs, id)
    if part is None:
        return
    with _grading(a, id, part, "operating_vdc", "input"):
        _supply_range(ctx, a, id, part, feeder, engineering=engineering)
    source = _part(ctx.inputs, feeder)
    if engineering and _role(ctx.inputs, feeder) in _CONVERTERS:
        with _grading(a, feeder, source, "fault_output_vdc", "output"):
            _fault_output(ctx, a, id, part, feeder, source)


def _supply_range(ctx, a, id, part, feeder, *, engineering):
    inputs = ctx.inputs
    source = _part(inputs, feeder)
    key, rating = limit(part, "operating_vdc", "input")
    src_key, src_rating = limit(source, "operating_vdc", "output")
    unknown = "blocked" if engineering else "provisional"
    if rating is None:
        a.add(unknown, (id, feeder), "supply voltage match unknown: fed device has no uniquely scoped input range",
              refs=(_parts("parts", part.id, "ratings"),))
        return
    facts = (src_rating.min, src_rating.max) if src_rating is not None else (None,None)
    refs = (tuple(_rating_refs(source, src_key, field) for field in ("min", "max")) if src_rating is not None
            else (_parts("parts", source.id, "ratings"),) * 2 if source is not None else (_schedule("instances",feeder),) * 2)
    if any(_value(fact) is None for fact in (*facts,rating.min,rating.max)):
        a.add(unknown,(id,feeder),"supply voltage match unknown: source output or device input bound is absent",
              refs=(*refs,_rating_refs(part,key,"min"),_rating_refs(part,key,"max")))
    for fact, ref in zip(facts, refs):
        if engineering:
            _note_fact(a, fact, ref)
            if not _maker_fact(inputs, fact) or not label_identified(inputs, source):
                a.add("blocked", (id, feeder), "Feeding output range lacks exact maker or unit evidence", refs=(ref,))
        else:
            a.fact(fact, ref, (id, feeder), null=None)
    lo, hi = map(_value, facts)
    if lo is not None and hi is not None and lo > hi:
        a.add("fail", (id, feeder), "Feeding output range is reversed", refs=refs)
    if _role(inputs, feeder) == "battery":
        lo = min(27.0, lo) if lo is not None else None
        hi = max(42.0, hi) if hi is not None else None
    required = IntervalBound(lo, hi) if lo is not None and hi is not None and lo <= hi else None
    lower, upper = _value(rating.min), _value(rating.max)
    for bound, fact, applies, violates in (
        ("min", rating.min, lo, lower is not None and lo is not None and lower > lo),
        ("max", rating.max, hi, upper is not None and hi is not None and upper < hi),
    ):
        disposition = unknown if not violates and (applies is None or _value(fact) is None) else None
        field, scope_range = bound, None
        if violates:
            field = "range"
            scope_range = (lo, hi) if required is not None else None
            scope = ExceptionScope("operating_vdc", "input", "range", None, fact.source_id, scope_range)
            if (not engineering and required is not None and (lower, upper) == (18.0, 40.0) and
                    all(_maker_fact(inputs, bound) and bound.source_id == fact.source_id for bound in (rating.min, rating.max)) and
                    match_exception(ctx.source.inputs, id, scope) is not None):
                ckey, continuous = limit(part, "continuous_limit_vdc", "input")
                bound_fact = continuous.max if continuous is not None else None
                ref = (_rating_refs(part, ckey, "max") if continuous is not None else _parts("parts", part.id, "ratings"))
                _note_fact(a, bound_fact, ref)
                if _value(bound_fact) is None or not _maker_fact(inputs, bound_fact):
                    disposition = "blocked"
                elif bound_fact.value < hi:
                    a.add("fail", id, "Documented continuous DC limit does not cover the required range",
                          observed=bound_fact.value, limit=hi, unit="V DC", refs=(ref, *refs))
                else:
                    disposition = "provisional"
        _rating_finding(ctx, a, id, part, key, rating, fact, field, required,
                        rejected=violates and (not engineering or _maker_fact(inputs, fact)),
                        engineering=engineering, disposition=disposition, required_range=scope_range, refs=refs)
    if lower is not None and upper is not None and lower > upper:
        a.add("fail", id, "Input operating voltage range is reversed", refs=(_rating_refs(part, key),))


def _fault_output(ctx, a, id, part, feeder, source):
    """What a fed device may see when its converter fails, against its own input limit."""
    inputs = ctx.inputs
    key, rating = limit(part, "operating_vdc", "input")
    fault_key, fault_rating = limit(source, "fault_output_vdc", "output")
    fact = fault_rating.max if fault_rating is not None else None
    path = _rating_refs(source, fault_key, "max") if fault_rating is not None else _parts("parts", source.id, "ratings")
    _note_fact(a, fact, path)
    if rating is None:
        return
    if _maker_fact(inputs, fact) and _numeric(fact.value):
        upper = _value(rating.max)
        _rating_finding(ctx, a, id, part, key, rating, rating.max, "max", IntervalBound(fact.value, fact.value), engineering=True,
                        rejected=upper is not None and upper < fact.value and _maker_fact(inputs, rating.max),
                        refs=fact_refs(fact, path))
    else:
        scope = ExceptionScope("fault_output_vdc", "output", "max", None, fact.source_id if fact is not None else source.mpn.source_id, None)
        a.add("blocked", (id, feeder), f"fault output voltage of {feeder} unknown", refs=fact_refs(fact, path),
              rating=RatingFinding(feeder, scope, None, None, "blocked"))


def _switch_rating(ctx, a, id, *, engineering):
    inputs = ctx.inputs
    part = _part(inputs, id)
    if part is None:
        a.add("fail", id, "Protection plan does not identify a switch part", refs=(_rules("protection", "switch_instance_id"),))
        return
    key, rating = limit(part, "switching_a", "whole_part")
    if rating is None:
        a.add("blocked", id, "Switch has no uniquely scoped DC switching limit", refs=(_parts("parts", part.id, "ratings"),))
        return
    for bound, condition, fact, rule, minimum in (
        ("max", None, rating.max, "switch_min_switching_a", 25.0),
        ("condition", "vdc", rating.conditions.get("vdc"), "switch_min_switching_vdc", 42.0),
        ("condition", "load_type", rating.conditions.get("load_type"), None, None),
        ("condition", "cycles", rating.conditions.get("cycles"), None, None),
    ):
        if rule is not None:
            threshold = a.fact(inputs.rules.limits.get(rule), _rules("limits", rule), id, weak="blocked" if engineering else "provisional")
            minimum = max(minimum, threshold) if threshold is not None else minimum
        required = None if minimum is None else IntervalBound(minimum, minimum)
        value = _value(fact)
        disposition = None
        if not engineering and value is None:
            dc_fact = rating.conditions.get("vdc")
            scope = (ExceptionScope("switching_a", "whole_part", bound, condition, fact.source_id, None)
                     if fact is not None else None)
            dc_scope = (ExceptionScope("switching_a", "whole_part", "condition", "vdc", dc_fact.source_id, None)
                        if dc_fact is not None and dc_fact.value is None else None)
            # Binding the whole decision can inspect scopes this check does not grade.
            frozen = ctx.source.inputs
            if (scope is not None and match_exception(frozen, id, scope) is not None or
                    condition in {"load_type", "cycles"} and dc_scope is not None and
                    match_exception(frozen, id, dc_scope) is not None):
                disposition = "provisional"
        bad = (value is not None and (not _numeric(value) or value < minimum)) if minimum is not None else (
            value is not None and ((condition == "cycles" and (not _numeric(value) or value <= 0)) or
                                   (condition == "load_type" and (not isinstance(value, str) or not value.strip()))))
        _rating_finding(ctx, a, id, part, key, rating, fact, bound, required,
                        rejected=bad and (not engineering or _maker_fact(inputs, fact)), engineering=engineering,
                        condition=condition, disposition=disposition)


def _case_max(inputs, conductor):
    return max((case.bound_a.value for key in conductor.current_case_ids.value or ()
                if (case := inputs.rules.current_cases.get(key)) is not None
                and case.question in ("continuous_enforced", "fuse_sizing") and case.bound_a.value is not None),
               default=None)


def _feeding_ranges(grid, conductor, inherited=()):
    ids = inherited or (conductor.id,)
    for id in ids:
        item = grid.s.conductors.get(id)
        if item is None:
            continue
        first, _ = _ends(grid.s, item)
        if first is not None:
            feeder, _ = grid.upstream(first.node_id)
            part = _part(grid.inputs, feeder)
            key, rating = limit(part, "operating_vdc", "output")
            if rating is not None:
                yield rating.max, _rating_refs(part, key, "max")


def _power_device_ratings(ctx, a, grid, *, engineering, currents=None):
    inputs = ctx.inputs
    plan = inputs.rules.protection
    supply_paths = defaultdict(set)
    loads = defaultdict(list)
    for id, conductor in sorted(grid.s.conductors.items()):
        if conductor.role.value not in _POSITIVE | {"return", "sense"}:
            continue
        start, end = _ends(grid.s, conductor)
        if start is None or end is None:
            continue
        if currents is not None and (id in currents.positive or id in currents.returns):
            sizing, _, enforced, _, _ = currents.assessments(id)
            amps = max(sizing or 0.0, sum(value for _, value in enforced.values()))
        else:
            amps = _case_max(inputs, conductor)
        for landing in (start, end):
            if amps is not None:
                loads[landing.instance_id].append(amps)
        if conductor.role.value != "return":
            feeder, _ = grid.upstream(start.node_id)
            if feeder is not None:
                for landing in (start, end):
                    role = _role(inputs, landing.instance_id)
                    if conductor.role.value == "sense" and not grid.powered(landing.node_id) and role != "resistor":
                        continue
                    if landing.instance_id != feeder and role not in _DT_ROLES:
                        # A converter's output wire never supplies its own input.
                        outgoing = any(edge.owner == landing.instance_id and edge.kind in _TRANSFER and
                                       edge.load == grid.root(landing.node_id) for edge in grid.edges)
                        if not outgoing:
                            supply_paths[landing.instance_id].add(feeder)
                            if role == "control_board":
                                for iid, instance in grid.s.instances.items():
                                    mounted = any(mount.startswith(landing.instance_id + ":")
                                                  for mount in instance.mount_ids.value or ())
                                    child = _part(inputs, iid)
                                    if mounted and child is not None and any(
                                            grid.root(grid.node(iid, term.electrical_node)) == grid.root(landing.node_id)
                                            for term in child.terminals):
                                        supply_paths[iid].add(feeder)
    # These two supply-side ratings are evaluated at the actual upstream rail.
    for edge in grid.edges:
        if edge.owner is not None and _role(inputs, edge.owner) not in _DT_ROLES | {"main_fuse"}:
            feeder, _ = grid.upstream(edge.line)
            if feeder is not None and feeder != edge.owner:
                supply_paths[edge.owner].add(feeder)
    for id, feeders in sorted(supply_paths.items()):
        part = _part(inputs, id)
        role = _role(inputs, id)
        if role in _CONVERTERS | {"branch_fuse_block", "master_switch", "nano", "lvd", "fan",
                                  "control_board", "dfplayer", "level_shifter", "factory_inline_protection"} or \
                limit(part, "operating_vdc", "input")[1] is not None:
            for feeder in sorted(feeders):
                _input_rating(ctx, a, id, feeder, engineering=engineering)

    branches = defaultdict(list)
    for id, branch in sorted(grid.s.branches.items()):
        value = a.fact(branch.fuse_rating_a, _schedule("branches", id, "fuse_rating_a"), (id, branch.fuse_instance_id),
                       weak="blocked" if engineering else "provisional")
        branches[branch.fuse_instance_id].append((id, value))
    power_path = supply_paths.keys() | loads.keys() | {plan.main_fuse_instance_id, plan.main_holder_instance_id}
    for id, instance in sorted(grid.s.instances.items()):
        part = _part(inputs, id)
        if part is None:
            continue
        if id in loads and instance.role != "factory_inline_protection":
            scopes = [("whole_part", (max(loads[id]),))]
        else:
            scopes = [("whole_part", ())]
        if instance.role == "branch_fuse_block":
            sizes = [amps for _, amps in branches[id] if amps is not None]
            scopes.extend((("per_circuit", sizes), ("aggregate", (sum(sizes),) if sizes else ())))
        for scope, required_values in scopes:
            key, rating = limit(part, "current_a", scope)
            if rating is None and scope == "whole_part":
                continue
            with _grading(a, id, part, "current_a", scope):
                if rating is None:
                    a.add("blocked", id, f"Branch block has no uniquely scoped {scope} current limit",
                          refs=(_parts("parts", part.id, "ratings"),))
                    continue
                maximum = _value(rating.max)
                for required in required_values:
                    _rating_finding(ctx, a, id, part, key, rating, rating.max, "max", IntervalBound(required, required),
                                    rejected=maximum is not None and maximum < required and
                                    (not engineering or _maker_fact(inputs, rating.max)), engineering=engineering,
                                    refs=tuple(_schedule("branches", branch, "fuse_rating_a") for branch, _ in branches[id]))
        for rating_key, rating in sorted(part.ratings.items()):
            if rating.purpose == "limit" and rating.quantity == "current_limit_a":
                with _grading(a, id, part, "current_limit_a", rating.applies_to):
                    _limiter_rating(ctx, a, grid, id, part, rating_key, rating, engineering=engineering)
    for id in sorted({plan.switch_instance_id} | {key for key, instance in grid.s.instances.items()
                                                  if instance.role == "master_switch"}):
        with _grading(a, id, _part(inputs, id), "switching_a", "whole_part"):
            _switch_rating(ctx, a, id, engineering=engineering)
    return power_path


def _limiter_rating(ctx, a, grid, id, part, rating_key, rating, *, engineering):
    inputs = ctx.inputs
    spec_refs = tuple(_rating_refs(part, rating_key, "conditions", name) for name in sorted(rating.conditions))
    declared = next((supply for item, supply, _, _ in _limiter_specs(grid, id) if item is rating), None)
    documented = _value(rating.max)
    vmin, vmax, tmin, tmax, regime = _qualifiers(rating)
    if engineering:
        if declared is None or not all(_numeric(x) for x in (vmin, vmax, tmin, tmax)) or tmin > tmax or not regime:
            a.add("blocked", id, "Limiter conditions do not establish its applicable voltage, temperature and regime",
                  refs=(_rating_refs(part, rating_key), *spec_refs))
        else:
            for name in (("vdc",) if "vdc" in rating.conditions else ("vin_min_vdc", "vin_max_vdc")):
                fact = rating.conditions.get(name)
                bad = ((name == "vdc" and (declared[0] != vmin or declared[1] != vmax)) or
                       (name == "vin_min_vdc" and vmin > declared[0]) or (name == "vin_max_vdc" and vmax < declared[1]))
                _rating_finding(ctx, a, id, part, rating_key, rating, fact, "condition", IntervalBound(*declared),
                                rejected=bad and _maker_fact(inputs, fact), engineering=True, condition=name)
            for name in ("temperature_min_c", "temperature_max_c", "regime"):
                _rating_finding(ctx, a, id, part, rating_key, rating, rating.conditions.get(name), "condition", None,
                                engineering=True, condition=name)
        _rating_finding(ctx, a, id, part, rating_key, rating, rating.max, "max", None, engineering=True, refs=spec_refs)
    elif (_role(inputs, id) == "conv_24v" and documented is not None and _numeric(vmin) and vmin == vmax
            and declared is not None and not declared[0] <= vmin <= declared[1]):
        route = next((conductor for _, conductor in sorted(grid.s.conductors.items())
                      if conductor.role.value == "supply" and any(
                          landing is not None and landing.instance_id == id and landing.node_id == "out_24v"
                          for landing in _ends(grid.s, conductor))), None)
        profiles = _span_profiles(ctx, a, route.id, route, ctx.layout.routes.get(route.id),
                                  route.profile_id.value) if route is not None else ()
        options = (inputs.wire_profiles[pid] for pid in profiles if pid in inputs.wire_profiles)
        profile = min((p for p in options if _value(p.base_ampacity_a) is not None),
                      key=lambda p: p.base_ampacity_a.value, default=None)
        factor = inputs.rules.protection.layout_derate_factor.value
        ampacity = _value(profile.base_ampacity_a) if profile is not None else None
        if ampacity is not None and factor is not None:
            capacity = ampacity * factor
            a.add("provisional", (id, route.id),
                  f"At Vin={vmin:g} V only: {_value(profile.awg)} AWG at {factor:g} carries {capacity:g} A "
                  f"against {documented:g} A; conditional excess {max(0.0, documented-capacity):g} A; not a span bound",
                  observed=documented, limit=capacity, unit="A",
                  refs=(_rating_refs(part, rating_key, "max"), *spec_refs, _parts("wire_profiles", profile.id, "base_ampacity_a"),
                        _rules("protection", "layout_derate_factor")))


def _conductor_contacts(ctx, conductor, span=None):
    inputs = ctx.inputs
    if span is not None:
        refs = (span.a, span.b)
    else:
        refs = []
        for landing in _ends(inputs.schedule, conductor):
            selection = ctx.layout.placement.assignments.get(landing.id) if landing is not None else None
            if selection is not None:
                refs.append(TerminalRef(landing.instance_id, selection.terminal_id, selection.exit_option_id, selection.slot))
    seen = set()
    for ref in refs:
        parent = _part(inputs, ref.instance_id)
        if parent is None and ref.instance_id in ctx.layout.splices:
            parent = inputs.parts.get(ctx.layout.splices[ref.instance_id].part_id)
        _, option = _exit(parent, ref)
        if option is None or ref in seen:
            continue
        seen.add(ref)
        assembly = inputs.schedule.dt_assemblies.get(ref.instance_id)
        contact = assembly.contacts_by_cavity.get(ref.terminal_id) if assembly is not None else None
        if contact is not None:
            yield contact.value or ref.instance_id, _part(inputs, contact.value)
        else:
            yield ref.instance_id, inputs.parts.get(option.termination_id)


def _contact_current(ctx, a, subjects, owner, part, load, factor=1.0, *, engineering=False):
    with _grading(a, owner, part, "current_a", "contact"):
        _contact_load(ctx, a, subjects, owner, part, load, factor, engineering=engineering)


def _contact_load(ctx, a, subjects, owner, part, load, factor, *, engineering):
    key, rating = limit(part, "current_a", "contact")
    if rating is None:
        a.add("blocked", (*subjects, owner), "Termination has no uniquely scoped contact current rating",
              refs=(_schedule("instances", owner),) if part is None else (_parts("parts", part.id, "ratings"),))
        return
    path = _rating_refs(part, key, "max")
    _note_fact(a, rating.max, path)
    capacity = _value(rating.max)
    if capacity is None:
        need = f"must carry at least {load:g} A" if load is not None else "applicable load is unknown"
        a.add("blocked" if engineering else "provisional", (*subjects, owner),
              f"terminal current limit unknown: {need}", observed=load, unit="A", refs=(path,))
        return
    if load is not None and load > capacity * factor and (not engineering or _maker_fact(ctx.inputs, rating.max)):
        a.add("fail", (*subjects, owner), "Contact current exceeds its applicable capacity",
              observed=load, limit=capacity * factor, unit="A", refs=(path,))
    elif engineering and not (_maker_fact(ctx.inputs, rating.max) and label_identified(ctx.inputs, part)):
        a.add("blocked", (*subjects, owner), "Contact capacity lacks exact maker and label evidence", refs=(path,))
    elif not engineering:
        a.fact(rating.max, path, (*subjects, owner))
    if engineering and load is not None:
        _rating_finding(ctx, a, owner, part, key, rating, rating.max, "max", IntervalBound(load, load),
                        rejected=load > capacity * factor and _maker_fact(ctx.inputs, rating.max), engineering=True)


def _assess_rated_spans(ctx, a, currents):
    inputs = ctx.inputs
    rule = _rules("protection", "layout_derate_factor")
    factor = a.fact(inputs.rules.protection.layout_derate_factor, rule, "layout_derate_factor")
    if factor is not None and not 0 < factor <= 0.7:
        a.add("fail", "layout_derate_factor", "Layout derating must be positive and no greater than 0.7",
              observed=factor, limit=0.7, refs=(rule,))
    for id, conductor in sorted(currents.s.conductors.items()):
        role = conductor.role.value
        power = id in currents.positive or id in currents.returns
        if role == "usb" and not power:
            continue
        cpath = _schedule("conductors", id)
        profile_id = a.fact(conductor.profile_id, cpath + "/profile_id", id)
        sizing, sizing_cases, enforced, complete, unfused = currents.assessments(id)
        observed = sum(value for _, value in enforced.values())
        if not power:
            sizing = _case_max(inputs, conductor)
        elif not complete:
            a.add("provisional", id, "continuous bound unknown", refs=(cpath + "/current_case_ids",))
        sizing_refs = []
        for key in sizing_cases:
            case = currents.cases[key]
            path = _rules("current_cases", key)
            for field in ("time_current_135_pct_s", "time_current_200_pct_s"):
                if field in case.conditions:
                    sizing_refs.extend(fact_refs(case.conditions[field], path + _pointer("conditions", field)))
            a.fact(case.bound_a, path + "/bound_a", (id, key))
        for key, _ in sorted(enforced.values()):
            path = _rules("current_cases", key)
            a.fact(currents.cases[key].bound_a, path + "/bound_a", (id, key))
        if sizing is not None and power:
            a.add("pass" if complete else "provisional", id, "fuse-sizing comparison; the fuse is not a cutoff at its rating",
                  observed=sizing, unit="A", refs=(*sizing_refs, *(_rules("current_cases", key) for key in sizing_cases)))
        voltages = []
        for fact, path in _feeding_ranges(currents.grid, conductor, currents.returns.get(id, ())):
            v = a.fact(fact, path, id, null="provisional", label="supply voltage match")
            if v is not None:
                voltages.append(v)
        for key in conductor.current_case_ids.value or ():
            case = currents.cases.get(key)
            if case is None:
                continue
            path = _rules("current_cases", key, "voltage_range_vdc")
            region = _case_voltage(a, case, path, (id, key))
            if region is not None and (case.question != "continuous_enforced" or not voltages):
                voltages.append(max(region))
        if power and not voltages:
            a.add("provisional", id, "supply voltage match unknown: applicable conductor voltage is unresolved",
                  refs=(cpath + "/current_case_ids",))
        route = ctx.layout.routes.get(id)
        spans = (route.spans or (None,)) if route is not None else (None,)
        profiles = _span_profiles(ctx, a, id, conductor, route, profile_id)
        for i, (span, expected) in enumerate(zip(spans, profiles)):
            subjects = (id, f"{id}:{i}")
            profile = _profile(ctx, a, id, expected)
            if span is not None and expected is not None and span.profile_id != expected:
                a.add("fail", (*subjects, span.profile_id), "Routed power span profile differs from the frozen schedule",
                      refs=(_layout("routes", id, "spans", i, "profile_id"), cpath + "/profile_id"))
            if profile is not None:
                path = _parts("wire_profiles", profile.id, "voltage_rating_vdc")
                voltage = a.fact(profile.voltage_rating_vdc, path, subjects, null="provisional")
                if voltage is not None and voltages and voltage < max(voltages):
                    a.add("fail", subjects, "Wire insulation voltage is below its highest applicable supply voltage",
                          observed=voltage, limit=max(voltages), unit="V DC", refs=(path, cpath))
                if power or sizing is not None:
                    path = _parts("wire_profiles", profile.id, "base_ampacity_a")
                    base = a.fact(profile.base_ampacity_a, path, subjects)
                    if base is not None and factor is not None and factor > 0:
                        capacity = base * factor
                        if power and unfused and not complete:
                            a.add("provisional", subjects, "no fuse or known limit protects this wire",
                                  limit=capacity, unit="A", refs=(path, rule, cpath))
                        if sizing is not None and sizing > capacity:
                            a.add("fail", subjects, "Fuse sizing exceeds derated wire ampacity",
                                  observed=sizing, limit=capacity, unit="A", refs=(path, rule, cpath))
                        if enforced:
                            a.add("fail" if observed > capacity else "pass", subjects,
                                  "Enforced current compared with derated wire ampacity",
                                  observed=observed, limit=capacity, unit="A", refs=(path, rule, cpath))
            if power or sizing is not None:
                for owner, contact in _conductor_contacts(ctx, conductor, span):
                    if sizing is not None:
                        _contact_current(ctx, a, subjects, owner, contact, sizing)
                    if enforced and (sizing is None or observed > sizing):
                        _contact_current(ctx, a, subjects, owner, contact, observed)
                    elif sizing is None:
                        _contact_current(ctx, a, subjects, owner, contact, None)


def protection(ctx, a):
    actual = _actual_grid(ctx, a)
    currents = _Currents(ctx, a, grid=actual)
    _power_topology(ctx, a, actual)
    _fuse_isolation(ctx, a, actual)
    _assess_rated_spans(ctx, a, currents)
    _power_device_ratings(ctx, a, currents.grid, engineering=False, currents=currents)


def rating_conformance(ctx, a):
    grades = _Grades(ctx, a)
    with ctx.reading() as common:
        grid = _schedule_grid(ctx)
        power_path = _power_device_ratings(ctx, grades, grid, engineering=True)
        for id, conductor in sorted(grid.s.conductors.items()):
            first, _ = _ends(grid.s, conductor)
            power = first is not None and grid.powered(first.node_id)
            return_power = conductor.role.value == "return" and any(
                key in ctx.inputs.rules.current_cases and ctx.inputs.rules.current_cases[key].kind != "signal"
                for key in conductor.current_case_ids.value or ())
            if not (power or return_power or conductor.role.value in _POSITIVE):
                continue
            required = _case_max(ctx.inputs, conductor)
            route = ctx.layout.routes.get(id)
            for span in (route.spans if route is not None and route.spans else (None,)):
                for owner, contact in _conductor_contacts(ctx, conductor, span):
                    _contact_current(ctx, grades, (id,), owner, contact, required, engineering=True)
        for id in sorted(power_path - {key[0] for key in grades.rows}):
            part = _part(ctx.inputs, id)
            if part is not None and not label_identified(ctx.inputs, part):
                with grades.rating(id, part, "current_a", "whole_part"):
                    grades.add("blocked", id, "Exact maker and model of the installed unit have not been read from its label",
                               refs=(_parts("parts", part.id, "mfr"), _parts("parts", part.id, "mpn")))
    grades.report(common)


def _measurement(sources, fact):
    source = sources.get(fact.source_id) if fact is not None else None
    return bool(source and source.kind == "measurement" and fact.status == "measured" and fact.value is not None)


def continuous_ampacity(ctx, a):
    inputs = ctx.inputs
    evidence = ctx.evidence
    currents = _Currents(ctx, a, invalid="blocked")
    grid = currents.grid
    matches = (evidence is not None and evidence.layout_geometry_sha256 ==
               ctx.shared(geometry_digest))
    rule = _rules("protection", "closed_box_derate_factor")
    general = inputs.rules.protection.closed_box_derate_factor
    _note_fact(a, general, rule)
    if not _measurement(inputs.sources, general):
        a.add("blocked", "closed_box_derate_factor", "Applicable closed-box derating has not been measured", refs=(rule,))
    elif not 0 < general.value <= 1.0:
        a.add("fail", "closed_box_derate_factor", "Measured derating factor must be in (0,1]",
              observed=general.value, limit=1.0, refs=(rule,))
    for id, conductor in sorted(grid.s.conductors.items()):
        if id not in currents.positive and id not in currents.returns:
            continue
        route = ctx.layout.routes.get(id)
        sizing, sizing_ids, enforced, complete, _ = currents.assessments(id)
        enforced_a = sum(value for _, value in enforced.values())
        required_a = max(sizing or 0.0, enforced_a)
        fuse_a = currents.upstream_fuse_bound(id)
        fuse_refs = tuple(_rules("current_cases", key) for key in sizing_ids)
        case_refs = tuple(_rules("current_cases", key) for key, _ in sorted(enforced.values()))
        if route is None or not route.spans:
            a.add("blocked", id, "No routed power span to bind ampacity evidence to", refs=(_layout("routes", id),))
            continue
        profiles = _span_profiles(ctx, a, id, conductor, route, conductor.profile_id.value, weak="blocked")
        for i, (span, expected) in enumerate(zip(route.spans, profiles)):
            profile = inputs.wire_profiles.get(expected)
            record_id = f"{id}:{i}:{span.profile_id}"
            subjects = (id, record_id)
            ref = "evidence.json#" + _pointer("protection_verifications", record_id)
            record = evidence.protection_verifications.get(record_id) if matches else None
            if expected != span.profile_id or profile is None:
                a.add("blocked", subjects, "Routed span cannot bind to its scheduled wire profile", refs=(_layout("routes", id, "spans", i),))
            if not complete:
                a.add("blocked", subjects, "No qualified enforced continuous bound for this span", refs=case_refs)
            if record is None or record.kind != "continuous_ampacity" or record.id != record_id:
                a.add("blocked", subjects, "Missing geometry-bound continuous ampacity measurement for this span", refs=(ref,))
                continue
            source = evidence.sources.get(record.source_id)
            if not (source and source.id == record.source_id and source.locator.strip() and source.kind == "measurement"
                    and inputs.sources.get(source.id, source) == source
                    and _measurement(evidence.sources, record.qualified) and
                    inputs.sources.get(record.qualified.source_id, evidence.sources.get(record.qualified.source_id)) ==
                    evidence.sources.get(record.qualified.source_id)
                    and record.qualified.value is True):
                a.add("blocked", subjects, "Span ampacity evidence lacks measurement provenance or qualification", refs=(ref,))
                continue
            bounds = {}
            for key in ("current_a", "derate_factor", "temperature_min_c", "temperature_max_c"):
                fact = record.bounds.get(key)
                path = ref + _pointer("bounds", key)
                a.note(path)
                if fact is not None:
                    a.note("evidence.json#" + _pointer("sources", fact.source_id), *fact.inputs)
                if not _measurement(evidence.sources, fact) or (
                        inputs.sources.get(fact.source_id, evidence.sources[fact.source_id]) != evidence.sources[fact.source_id]):
                    a.add("blocked", subjects, f"Span ampacity evidence lacks measured {key}", refs=(path,))
                else:
                    bounds[key] = fact.value
            measured, factor = bounds.get("current_a"), bounds.get("derate_factor")
            tmin, tmax = bounds.get("temperature_min_c"), bounds.get("temperature_max_c")
            if tmin is not None and tmax is not None:
                if tmin > tmax:
                    a.add("fail", subjects, "Measured closed-box temperature range is reversed", refs=(ref,))
                for owner in sorted(enforced):
                    for rating, _, path, _ in _limiter_specs(grid, owner):
                        _, _, lo, hi, _ = _qualifiers(rating)
                        if not (_numeric(lo) and _numeric(hi) and lo <= tmin <= tmax <= hi):
                            a.add("blocked", (*subjects, owner), "Limiter proof does not cover measured closed-box conditions",
                                  refs=(ref, path))
            if factor is not None and not 0 < factor <= 1.0 or measured is not None and measured < 0:
                a.add("fail", subjects, "Measured current or derating factor is outside its physical range", refs=(ref,))
            if measured is not None and complete and measured > enforced_a:
                a.add("fail", subjects, "Measured current exceeds the documented enforced bound",
                      observed=measured, limit=enforced_a, unit="A", refs=(ref, *case_refs))
            if measured is not None and fuse_a is not None and measured > fuse_a:
                a.add("blocked", subjects, "Measured continuous current is above the upstream fuse rating",
                      observed=measured, limit=fuse_a, unit="A", refs=(ref, *fuse_refs))
            if factor is not None and _measurement(inputs.sources, general) and factor > general.value:
                a.add("fail", subjects, "Span derating is less conservative than the measured closed-box factor",
                      observed=factor, limit=general.value, refs=(rule, ref))
            if profile is not None and measured is not None and factor is not None and 0 < factor <= 1.0:
                path = _parts("wire_profiles", profile.id, "base_ampacity_a")
                ampacity = a.fact(profile.base_ampacity_a, path, subjects, weak="blocked")
                current = required_a
                if ampacity is not None:
                    capacity = ampacity * factor
                    a.add("fail" if current > capacity else "pass", subjects,
                          "Required current compared with measured derated wire ampacity",
                          observed=current, limit=capacity, unit="A",
                          refs=(ref, path, *case_refs, *fuse_refs))
                for owner, contact in _conductor_contacts(ctx, conductor, span):
                    _contact_current(ctx, a, subjects, owner, contact, current, factor, engineering=True)


def _dt_hardware(ctx, a, housing, slot, fact, role, path, occupied):
    id = a.fact(fact, path, (housing, slot))
    if id is None:
        return None, None
    part = _part(ctx.inputs, id)
    instance = ctx.inputs.schedule.instances.get(id)
    pose = ctx.layout.placement.poses.get(id)
    permitted = a.fact(instance.mount_ids, _schedule("instances", id, "mount_ids"), (housing, slot, id)) if instance else None
    tags = a.fact(part.role_tags, _parts("parts", part.id, "role_tags"), (housing, slot, id)) if part else None
    correct = (at_mount_origin(pose) and pose.mount_id.partition(":")[0] == housing and
               (role == "dt_wedge" or pose.mount_id == f"{housing}:{slot}"))
    if (part is None or _role(ctx.inputs, id) != role or tags is not None and role not in tags or not correct or
            permitted is not None and permitted != (pose.mount_id,)):
        a.add("fail", (housing, slot, id), "DT hardware is not the specified part role mounted in its own socket with zero offset",
              refs=(path, _layout("placement", "poses", id)))
    if id in occupied:
        a.add("fail", (housing, slot, id), "The same DT hardware instance occupies multiple positions",
              refs=(path, occupied[id]))
    occupied[id] = path
    return id, part


def _dt_profile(ctx, a, housing, cavity, contact_id, part, profile):
    subjects = (housing, cavity, contact_id)
    if part is None or profile is None:
        return
    profile_path = _parts("wire_profiles", profile.id)
    od = a.fact(profile.od_mm, profile_path + "/od_mm", subjects)
    tol = a.fact(profile.od_tolerance_mm, profile_path + "/od_tolerance_mm", subjects)
    awg = a.fact(profile.awg, profile_path + "/awg", subjects)
    whole_od = exact_od = None
    if od is not None and tol is not None and 0 <= tol < od:
        # The seal interval and profile are decimal catalogue dimensions; don't reject their common endpoint.
        diameter, tolerance = Fraction(str(od)), Fraction(str(tol))
        exact_od = diameter - tolerance, diameter + tolerance
        whole_od = IntervalBound(*map(float, exact_od))
    if od is not None and tol is not None and (tol < 0 or od - tol <= 0):
        a.add("fail", subjects, "Wire profile OD or tolerance is physically invalid",
              observed=od, limit=max(tol, 0.0), unit="mm", refs=(profile_path,))
    housing_part = _part(ctx.inputs, housing)
    seal, seal_rating = limit(housing_part, "insulation_mm", "contact")
    contact_seal, contact_seal_rating = limit(part, "insulation_mm", "contact")
    crimp, crimp_rating = limit(part, "crimp_awg", "contact")
    limits = [(contact_id, part, crimp, crimp_rating, "crimp_awg", IntervalBound(awg, awg) if awg is not None else None, "AWG")]
    if seal_rating is not None:
        limits.append((housing, housing_part, seal, seal_rating, "insulation_mm", whole_od, "mm"))
    if contact_seal_rating is not None or seal_rating is None:
        limits.append((contact_id, part, contact_seal, contact_seal_rating, "insulation_mm", whole_od, "mm"))
    for owner, rated_part, key, rating, quantity, actual, unit in limits:
        if rating is None:
            a.add("blocked", subjects, f"DT termination has no uniquely scoped {quantity} rating",
                  refs=(_parts("parts", rated_part.id, "ratings"),))
            continue
        for bound, fact in (("min", rating.min), ("max", rating.max)):
            ref = _rating_refs(rated_part, key, bound)
            threshold = a.fact(fact, ref, subjects)
            if threshold is None or actual is None:
                continue
            outlet = actual.lo if bound == "min" else actual.hi
            if quantity == "insulation_mm":
                compared = exact_od[0 if bound == "min" else 1]
                limit_value = Fraction(str(threshold))
            else:
                compared, limit_value = outlet, threshold
            overflow = compared < limit_value if bound == "min" else compared > limit_value
            a.add("fail" if overflow else "pass", subjects,
                  f"DT contact {quantity}: entire profile interval must fit the {bound} bound",
                  observed=actual, limit=threshold, unit=unit, refs=(ref, profile_path),
                  rating=RatingFinding(owner, ExceptionScope(quantity, "contact", bound, None, fact.source_id, None),
                                       IntervalBound(threshold, threshold), IntervalBound(outlet, outlet),
                                       "fail" if overflow else "pass"))


def dt_termination(ctx, a):
    inputs = ctx.inputs
    schedule = inputs.schedule
    assemblies = schedule.dt_assemblies
    on_cavity = defaultdict(list)
    for id, conductor in sorted(schedule.conductors.items()):
        for landing in _ends(schedule, conductor):
            if landing is None or _role(inputs, landing.instance_id) not in _DT_ROLES:
                continue
            ref = _selected(ctx, a, landing.id)
            if ref is not None:
                on_cavity[ref.instance_id, ref.terminal_id].append((id, conductor, ref))
    for id, instance in sorted(schedule.instances.items()):
        if instance.role in _DT_ROLES and id not in assemblies:
            a.add("fail", id, "DT housing has no contact, wedge and plug assembly", refs=(_schedule("instances", id),))
    pairs = {}
    for id, assembly in sorted(assemblies.items()):
        role = _role(inputs, id)
        if role not in _DT_ROLES or assembly.housing_instance_id != id:
            a.add("fail", id, "DT assembly must identify its own scheduled housing", refs=(_schedule("dt_assemblies", id),))
            continue
        pose = ctx.layout.placement.poses.get(id)
        scheduled = a.fact(schedule.instances[id].mount_ids, _schedule("instances", id, "mount_ids"), id)
        mounted = at_mount_origin(pose) and (scheduled is None or pose.mount_id in scheduled)
        if not mounted:
            a.add("fail", id, "DT housing must be on a scheduled mount with zero offset", refs=(_layout("placement", "poses", id),))
        if role.endswith("_harness"):
            parent_id = pose.mount_id.partition(":")[0] if mounted and scheduled is not None else None
            if parent_id not in assemblies or _role(inputs, parent_id) != role.removesuffix("_harness") + "_box":
                a.add("fail", id, "Harness-side DT is not mated to its corresponding box-side housing",
                      refs=(_schedule("dt_assemblies", id), _layout("placement", "poses", id)))
            elif parent_id in pairs:
                a.add("fail", (id, parent_id, pairs[parent_id]), "Two harness halves claim the same DT mate",
                      refs=(_schedule("dt_assemblies", id),))
            else:
                pairs[id] = parent_id
                pairs[parent_id] = id
    occupied = {}
    grid = _actual_grid(ctx, a)
    _connector_functions(ctx, a, grid)
    currents = _Currents(ctx, a, subjects={id for wires in on_cavity.values() for id, _, _ in wires}, grid=grid)
    for housing, assembly in sorted(assemblies.items()):
        role = _role(inputs, housing)
        if role not in _DT_ROLES:
            continue
        cavities = DT8_CAVITIES if role.startswith("dt8") else DT6_CAVITIES
        is_box = role.endswith("_box")
        path = _schedule("dt_assemblies", housing)
        mate_id = pairs.get(housing)
        mate = assemblies.get(mate_id)
        if mate is None:
            a.add("fail", housing, "DT housing has no correctly bound opposite half", refs=(path,))
        _dt_hardware(ctx, a, housing, "wedge", assembly.wedge_instance_id, "dt_wedge", path + "/wedge_instance_id", occupied)
        cavity_keys = set(assembly.contacts_by_cavity) | set(assembly.plugs_by_cavity)
        for cavity in sorted((cavity_keys - set(cavities)) | (set(assembly.outside_profile_by_cavity) - set(cavities))):
            a.add("fail", (housing, cavity), "Unknown cavity for this DT housing width", refs=(path,))
        for cavity in cavities:
            contacts, plugs = assembly.contacts_by_cavity, assembly.plugs_by_cavity
            contact, plug = contacts.get(cavity), plugs.get(cavity)
            wires = on_cavity[housing, cavity]
            outside = assembly.outside_profile_by_cavity.get(cavity)
            if (contact is None) == (plug is None):
                a.add("fail", (housing, cavity), "DT cavity must contain exactly one contact or sealing plug", refs=(path,))
            if mate is not None and ((cavity in mate.contacts_by_cavity) != (contact is not None) or
                                     (cavity in mate.plugs_by_cavity) != (plug is not None)):
                a.add("fail", (housing, cavity, mate_id), "The mated DT halves disagree on cavity use",
                      refs=(path, _schedule("dt_assemblies", mate_id)))
            if plug is not None:
                _dt_hardware(ctx, a, housing, cavity, plug, "dt_cavity_plug", path + _pointer("plugs_by_cavity", cavity), occupied)
            if len(wires) > 1 or wires and contact is None or is_box and contact is not None and not wires:
                a.add("fail", (housing, cavity, *(id for id, _, _ in wires)),
                      "DT scheduled wire incidence does not match its contact or sealed cavity", refs=(path,))
            outside_required = not is_box and contact is not None and not wires
            if outside_required != (outside is not None):
                a.add("fail", (housing, cavity), "Outside wire profile entry does not match this harness contact",
                      refs=(path + _pointer("outside_profile_by_cavity", cavity),))
            if contact is None:
                continue
            ref = path + _pointer("contacts_by_cavity", cavity)
            contact_id, part = _dt_hardware(ctx, a, housing, cavity, contact, "dt_contact", ref, occupied)
            if contact_id is None:
                continue
            housing_part = _part(inputs, housing)
            terminal = _terminal(housing_part, cavity)
            if terminal is None or part is not None and part.id not in {option.termination_id for option in terminal.options}:
                a.add("fail", (housing, cavity, contact_id), "Contact does not match the cavity's termination hardware",
                      refs=(ref,))
            if wires:
                for id, conductor, term in wires:
                    pid = a.fact(conductor.profile_id, _schedule("conductors", id, "profile_id"), (housing, cavity, id))
                    profiles = _span_profiles(ctx, a, id, conductor, ctx.layout.routes.get(id), pid)
                    first = schedule.landings.get(conductor.a_landing_id)
                    profile = _profile(ctx, a, id, profiles[0 if first is not None and first.instance_id == housing else -1])
                    _dt_profile(ctx, a, housing, cavity, contact_id, part, profile)
                    if part is not None and _value(contact) is not None:
                        _, exit_ = _exit(housing_part, term)
                        if exit_ is None or exit_.termination_id != part.id:
                            a.add("fail", (housing, cavity, contact_id, id), "Wire exit does not use its installed DT contact",
                                  refs=(ref, _schedule("conductors", id)))
            elif outside is not None:
                profile_path = path + _pointer("outside_profile_by_cavity", cavity)
                _note_fact(a, outside, profile_path)
                if outside.value is None:
                    a.add("provisional", (housing, cavity), "harness-side wire not in this schedule; seal and crimp fit unchecked",
                          refs=(profile_path,))
                else:
                    a.fact(outside, profile_path, (housing, cavity))
                    _dt_profile(ctx, a, housing, cavity, contact_id, part, _profile(ctx, a, housing, outside.value))
            conductors = wires or on_cavity[mate_id, cavity]
            for id, conductor, _ in conductors:
                sizing, _, enforced, _, _ = currents.assessments(id)
                if id not in currents.positive and id not in currents.returns:
                    sizing = _case_max(inputs, conductor)
                _contact_current(ctx, a, (housing, cavity, id), contact_id, part, sizing)
                if enforced:
                    _contact_current(ctx, a, (housing, cavity, id), contact_id, part,
                                     sum(value for _, value in enforced.values()))
            if not conductors:
                _contact_current(ctx, a, (housing, cavity), contact_id, part, None)
