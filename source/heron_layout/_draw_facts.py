"""What a sheet or report must say about a layout, in words; no geometry is drawn here."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import is_dataclass, replace
from math import isclose
from typing import NamedTuple

from . import geometry as g, model as m, search
from ._checks_common import QUALIFIED, SCENARIOS
from .scene import _pointer as pointer

NOT_APPROVED = "NOT APPROVED – DIAGNOSTIC ONLY"
PROVISIONAL = ("PROVISIONAL LAYOUT ONLY – NOT READY TO BUILD – RATINGS AND COMMISSIONING OPEN – "
               "NOT FOR PURCHASE, POWER, BUILD OR WEAR")
RATING_OPEN = "RATING NOT MET OR UNKNOWN"
UNPROVEN = "NOT A SEARCH RESULT"
WALL_FIT = "wall fit not checked"
_USE = "NOT FOR PURCHASE, POWER, BUILD OR WEAR"
_IDENTITY = frozenset(("v1_freeze", "v1_stale_identity"))

EVIDENCE = {
    "commissioning": "Commissioning tests", "fault_duty": "Fault current the main fuse can break",
    "closing_inrush": "Inrush when the switch closes", "selectivity": "Fuse opens before the switch",
    "main_fuse_loading": "Continuous load on the main fuse", "rating_conformance": "Maker ratings of the exact units",
    "continuous_ampacity": "Continuous current of every wire", "physical_fit": "Measured fit of the real parts",
}
STATUS_WORDS = {
    "user_reported": "user-reported", "listed": "listed, not measured", "inferred": "[INFERENCE]", "unverified": "UNVERIFIED",
    "conflicting": "CONFLICTING sources",
}
OUTCOME_WORDS = {"pass": "PASS", "provisional": "PROVISIONAL", "blocked": "BLOCKED", "fail": "FAIL"}
UNITS = {"vdc": "V DC", "a": "A", "mm": "mm", "c": "°C", "awg": "AWG", "s": "s"}
_QUANTITY = {
    "operating_vdc": "operating voltage", "continuous_limit_vdc": "highest continuous voltage", "interruption_vdc": "breaking voltage", "current_a": "current",
    "interruption_a": "breaking current", "switching_a": "switching current", "current_limit_a": "current limit", "temperature_c": "temperature",
    "ingress_code": "ingress code", "insulation_mm": "insulation size", "clamp_od_mm": "clamped diameter", "crimp_awg": "wire size of the crimp",
    "wall_thickness_mm": "wall thickness", "fault_output_vdc": "output voltage in a fault",
    "make_a": "make current", "nuisance_trip_a": "nuisance-trip current", "clear_time_s": "clearing time",
    "operate_time_s": "operating time", "holder_continuous_a": "continuous current of the fuse holder",
}

# Messages the checks use only for a comparison that passed. Every other message of an open check is shown.
_PASSED = frozenset((
    "service stroke certified against everything else; own housing not modelled", "confirmed non-mating body contacts",
    "payout is a service stroke with its cap loose: clamp released for payout", "mean certified inflated body gap",
    "relief lane inside a sleeved bundle needs no jacket diameter", "mean certified gap of every pair of wires",
    "in-box unfused battery-positive length from the modelled inner wall", "continuous upper-radius wire exposure in the hot zone",
    "Worst-sun design test planned with fan on", "Worst-sun design test planned with fan off",
))
_CONTAINED = " solids lie in the free cells, their own seats or their own wall cutouts"


def figure(value, places=1):
    """A number for people: rounded, without trailing zeros or a negative zero."""
    text = f"{value:.{places}f}"
    text = text.rstrip("0").rstrip(".") if "." in text else text
    return "0" if text == "-0" else text.replace("-", "−")


def words(value):
    """Prose for one fact value."""
    if value is None:
        return "UNKNOWN"
    if type(value) is float:
        return figure(value, 2)
    if isinstance(value, tuple):
        return " × ".join(map(words, value)) if all(type(x) is float for x in value) else ", ".join(map(words, value))
    return str(value)


# --- status --------------------------------------------------------------------

class Status(NamedTuple):
    headline: str
    # What a crop of one view still has to say.
    short: str
    lines: tuple[str, ...]
    severity: str


def is_diagnosis(report):
    """Whether approval or identity stopped the check before any geometry was read."""
    return any(r.code in _IDENTITY for r in report.layout_results)


def status(inputs, report, proven):
    """The labels a layout must carry. proven says that its lineage was replayed from the checkpoint."""
    lines = [] if proven else [f"{UNPROVEN} – no checkpoint proves where this layout came from"]
    if is_diagnosis(report):
        reason = "; ".join(dict.fromkeys(i.message for r in report.layout_results for i in r.evidence))
        return Status(NOT_APPROVED, NOT_APPROVED, (reason, *lines), "fail")
    rating = next(r for r in report.evidence_results if r.code == "rating_conformance")
    if rating.outcome != "pass":
        lines.insert(0, f"{RATING_OPEN} – {', '.join(sorted({f.instance for f in ratings(report)})) or 'see the evidence table'}")
    assumed = sorted(inputs.approval.assumed_panel_fit)
    if assumed:
        lines.append(f"provisional: {WALL_FIT} – {', '.join(assumed)}; measure before drilling or buying more fittings")
    failed = tuple(r for r in report.evidence_results if r.outcome == "fail")
    evidence_names = ", ".join(EVIDENCE[r.code] for r in failed)
    bad = [r.code.replace("_", " ") for r in report.layout_results if r.outcome == "fail"]
    if any(any(issue.rating is None for issue in r.evidence) or not search._covered_rating(inputs, r) for r in failed):
        layout_failure = f"; layout checks failed: {', '.join(bad)}" if bad else ""
        heading = f"ENGINEERING CHECK FAILED – {evidence_names}{layout_failure} – NOT READY TO BUILD"
        return Status(f"{heading} – {_USE}", "ENGINEERING CHECK FAILED – NOT READY TO BUILD", tuple(lines), "fail")
    if report.layout_grade in ("failed", "blocked"):
        word = report.layout_grade.upper()
        if word == "BLOCKED":
            bad = [r.code.replace("_", " ") for r in report.layout_results if r.outcome == "blocked"]
        layout_status = f"{word.lower()}: {', '.join(bad)}"
        if evidence_names:
            layout_status += f"; engineering checks failed: {evidence_names}"
        return Status(f"LAYOUT CHECKS {word} – NOT READY TO BUILD – {_USE}", f"LAYOUT CHECKS {word} – NOT READY TO BUILD",
                      (layout_status, *lines), "fail")
    if report.engineering_grade != "feasible":
        return Status(PROVISIONAL, "PROVISIONAL LAYOUT ONLY – NOT READY TO BUILD", tuple(lines),
                      "fail" if report.engineering_grade == "failed" else "provisional")
    return Status(f"ENGINEERING CHECKS PASSED – NOT A RELEASE – {_USE} WITHOUT A WRITTEN RELEASE",
                  "ENGINEERING CHECKS PASSED – NOT A RELEASE", tuple(lines), "pass")


# --- results -------------------------------------------------------------------

class Finding(NamedTuple):
    check: str
    outcome: str
    message: str
    subjects: tuple[str, ...]


def findings(results):
    """What the checks that did not pass recorded, once per message."""
    rows = {}
    for result in results:
        if result.outcome == "pass":
            continue
        for issue in result.evidence:
            text = issue.message
            certified = text.endswith(" certified") and not text.endswith("not be certified")
            if issue.rating is not None or text in _PASSED or certified or text.endswith(_CONTAINED) or " passing comparisons; " in text:
                continue
            if text == "no fuse or known limit protects this wire" and issue.limit is not None:
                text += f"; wire capacity {words(float(issue.limit))} A"
            rows.setdefault((result.code, result.outcome, text), {}).update(dict.fromkeys(issue.subject_ids))
    return tuple(Finding(*key, tuple(subjects)) for key, subjects in rows.items())


def few(names, limit):
    """A list cut to a limit, saying how much it leaves out."""
    names = tuple(names)
    return ", ".join(names) if len(names) <= limit+1 else f"{', '.join(names[:limit])} and {len(names)-limit} more"


def summary(results):
    """The findings short enough to read: (checks, outcome, text). The validation file lists every subject."""
    rows, weak = {}, {}
    for f in findings(results):
        check = f.check.replace("_", " ")
        if f.message.endswith("not qualified as verified"):
            weak.setdefault(f.outcome, {})[check] = None
            continue
        checks, subjects = rows.setdefault((f.outcome, f.message), ({}, {}))
        checks[check] = None
        subjects.update(dict.fromkeys(f.subjects))
    order = tuple(OUTCOME_WORDS)[::-1]
    short = [(", ".join(checks), outcome, message+(f": {few(subjects, 8)}" if subjects else ""))
             for (outcome, message), (checks, subjects) in sorted(rows.items(), key=lambda row: order.index(row[0][0]))]
    short += [(f"{len(checks)} checks", outcome, f"rest on unverified dimensions, which have their own table: {', '.join(checks)}")
              for outcome, checks in weak.items()]
    return tuple(short)


class RatingRow(NamedTuple):
    instance: str
    what: str
    documented: str
    required: str
    outcome: str


def _range(bound, unit):
    if bound is None:
        return "unknown"
    span = words(float(bound.lo)) if bound.lo == bound.hi else f"{words(float(bound.lo))}–{words(float(bound.hi))}"
    return f"{span} {unit}".strip()


def rating_name(rating, *more):
    """What a rating or the scope of an exception is about."""
    return f"{_QUANTITY[rating.quantity]} ({', '.join((rating.applies_to.replace('_', ' '), *more))})"


def ratings(report):
    """Every maker rating that is not met or not known, including one an exception covers."""
    rows = {}
    for result in report.evidence_results:
        for issue in result.evidence:
            found = issue.rating
            if result.code != "rating_conformance" or found is not None and found.outcome == "pass":
                continue
            if found is None:
                if result.outcome != "pass":
                    rows[RatingRow(", ".join(issue.subject_ids) or "–", issue.message, "unknown", "–", result.outcome)] = None
                continue
            scope, unit = found.scope, issue.unit or UNITS.get(found.scope.quantity.rpartition("_")[2], "")
            bound = scope.bound if scope.condition_key is None else scope.condition_key.replace("_", " ")
            rows[RatingRow(found.instance_id, rating_name(scope, bound), _range(found.documented, unit), _range(found.required, unit), found.outcome)] = None
    order = {"fail": 0, "blocked": 1, "provisional": 2}
    return tuple(sorted(rows, key=lambda r: (order[r.outcome], r)))


def why(result):
    """One line on an evidence result that is not a pass."""
    if result.outcome == "pass":
        return ""
    # What is missing has no observed value; what fails has one.
    telling = tuple(i for i in result.evidence if (i.observed is None) == (result.outcome != "fail"))
    selected = findings((replace(result, evidence=telling),)) or findings((result,))
    messages = list(dict.fromkeys(f.message for f in selected))
    if not messages:
        return "see the rating table" if result.code == "rating_conformance" else "the check gives no reason"
    first = {"no geometry-bound measurements": "nothing has been measured on this layout"}.get(messages[0], messages[0])
    return first+(f" (and {len(messages)-1} more)" if len(messages) > 1 else "")


# --- unverified dimensions ----------------------------------------------------------

class Callout(NamedTuple):
    """One numbered subject and its dimensions that no measurement or maker document supports."""
    number: int
    # part, wall, hand_off, worn, bundle, loop, profile, fitting, limit or enclosure, with the ID it goes by.
    subject: tuple[str, str]
    label: str
    rows: tuple[tuple[str, str, str], ...]


_SKIPPED = frozenset(("observations", "ratings", "contact_patches", "states", "allowed_turns", "support_outline", "moving_with_lid",
                      "member_ids", "members", "interface", "permitted_worn_faces", "drillable_uv", "allowed_profiles", "capacity",
                      "shell_volume_ids", "lid_volume_ids", "pilot_only", "awg", "insulation", "base_ampacity_a", "voltage_rating_vdc",
                      "bend_multiplier", "profile_id", "trim_policy", "rotation_period_turns", "worn_frames", "part_id"))
_FIELD = {"od_mm": "outside diameter", "od_tolerance_mm": "outside diameter tolerance", "thickness_mm": "wall thickness",
          "wall_thickness_mm": "accepted wall thickness", "installed_interior_mm": "installed size inside the wall",
          "bearing_face": "bearing face", "exterior_scenario_mm": "assumed wall for the outside view", "position_mm": "position",
          "envelope_mm": "size", "release_travel_mm": "release travel", "cable_length_mm": "cable length", "cable_od_mm": "cable diameter",
          "sleeve_od_mm": "sleeve diameter", "pack_limit_mm": "pack limit", "clamp_distance_mm": "clamp distance",
          "min_extra_mm": "extra length", "min_recoverable_mm": "payout", "clamp_max_mm": "clamp limit", "outside_size_mm": "outside size",
          "tolerance_mm": "tolerance", "cutout_flat_u_mm": "cutout flat", "local_station_mm": "wire position in the gland",
          "straight_before_mm": "straight before the gland", "straight_after_mm": "straight behind the gland", "inner_surface": "inner face",
          "min_edge_mm": "least edge distance"}


def fact_at(inputs, ref):
    """The fact a pointer names, or None when it names something else."""
    document, _, path = ref.partition("#/")
    keys = [key.replace("~1", "/").replace("~0", "~") for key in path.split("/")]
    node = {"schedule.json": inputs.schedule, "rules.json": inputs.rules}.get(document)
    if document == "parts.json":
        node = getattr(inputs, keys.pop(0), None)
    for key in keys if node is not None else ():
        if is_dataclass(node):
            node = getattr(node, key, None)
        elif isinstance(node, Mapping):
            node = node.get(key)
        elif isinstance(node, tuple) and key.isdecimal() and int(key) < len(node):
            node = node[int(key)]
        else:
            return None
    return node if isinstance(node, m.Fact) else None


def _drawn_refs(scene, layout):
    """Pointers to the facts behind everything the sheet shows."""
    inputs = scene.inputs
    used = {f"{r.instance_id}:{r.terminal_id}:{r.option_id}:{r.slot}" for route in layout.routes.values() for s in route.spans for r in (s.a, s.b)}
    refs = set()
    for where, found in scene.provenance.items():
        kind = where.split("/")[1]
        if kind == "terminals" and where.removeprefix("/terminals/").replace("~1", "/").replace("~0", "~") not in used:
            continue
        if kind in ("contact_patches", "placement"):
            continue
        refs.update(found.fact_refs)
    refs.add("parts.json#/enclosure/outside_size_mm")
    for id in {span.profile_id for route in layout.routes.values() for span in route.spans}:
        refs.update("parts.json#"+pointer("wire_profiles", id, name) for name in ("od_mm", "od_tolerance_mm"))
    rules = inputs.rules
    for name, records, fields in (
        ("penetrations", rules.penetrations, ("wall_thickness_mm", "installed_interior_mm", "bearing_face", "cutout_flat_u_mm")),
        ("bundles", rules.bundles, ("sleeve_od_mm", "pack_limit_mm", "clamp_distance_mm")),
        ("loops", rules.loops, ("min_extra_mm", "min_recoverable_mm", "clamp_max_mm")),
        ("waypoints", rules.waypoints, ("local_station_mm", "straight_before_mm", "straight_after_mm")),
    ):
        refs.update("rules.json#"+pointer(name, id, field) for id in records for field in fields)
    refs.update("rules.json#"+pointer("limits", id) for id in rules.limits if id.endswith("_mm"))
    refs.update("parts.json#"+pointer("enclosure", "walls", id, "thickness_mm") for id in inputs.enclosure.walls)
    for iid, instance in inputs.schedule.instances.items():
        part = inputs.parts.get(instance.part_id.value)
        refs.update("parts.json#"+pointer("parts", part.id, "lead_specs", lead, "available_mm") for lead in (part.lead_specs if part is not None else ()))
    return refs


def _size(solid):
    if isinstance(solid, m.BoxFacts) and None not in (solid.lo_mm.value, solid.hi_mm.value):
        return " "+" × ".join(figure(b-a) for a, b in zip(solid.lo_mm.value, solid.hi_mm.value))
    if isinstance(solid, m.CylinderFacts) and None not in (solid.a_mm.value, solid.b_mm.value, solid.radius_mm.value):
        return f" Ø{figure(2*solid.radius_mm.value)} × {figure(sum((a-b)**2 for a, b in zip(solid.a_mm.value, solid.b_mm.value))**.5)}"
    return ""


def _part_item(part, collection, index):
    """The group of a part's record and its short description."""
    record = getattr(part, collection)[int(index)]
    if collection == "volumes":
        group = {"reserve": "access spaces", "hot_zone": "hot zone", "lug": "terminals and lugs", "fastener": "screws", "mount_seat": "seats",
                 "cutout": "wall opening", "portal": "cable passage", "bundle_lane": "cable passage"}.get(record.kind, "body")
        return group, record.id+_size(record.solid)
    if collection == "holes":
        wide = record.diameter_mm.value
        return "holes", f"{record.id} {'Ø UNKNOWN' if wide is None else 'Ø'+figure(wide)}"+(", position UNKNOWN" if record.centre_mm.value is None else "")
    if collection == "terminals":
        return "wire exits", record.id
    return {"mounts": "mounting faces", "services": "service travel", "motions": "service travel"}[collection], record.id


def _place(inputs, ref):
    """The callout subject, group and item of a drawn fact, or None when it is no dimension."""
    document, _, path = ref.partition("#/")
    keys = [key.replace("~1", "/").replace("~0", "~") for key in path.split("/")]
    if _SKIPPED & set(keys):
        return None
    field = _FIELD.get(keys[-1], keys[-1].replace("_", " "))
    if keys[0] == "parts" and len(keys) > 3:
        part = inputs.parts[keys[1]]
        if keys[2] == "lead_specs":
            return ("part", part.id), "factory leads", f"{keys[3]} {words(part.lead_specs[keys[3]].available_mm.value)}"
        return ("part", part.id), *_part_item(part, keys[2], keys[3])
    if keys[0] == "parts":
        return ("part", keys[1]), "tolerance", words(inputs.parts[keys[1]].tolerance_mm.value)
    if keys[0] == "wire_profiles":
        return ("profile", keys[1]), field, words(getattr(inputs.wire_profiles[keys[1]], keys[2]).value)
    if keys[0] == "enclosure":
        kind = {"walls": "wall", "hand_offs": "hand_off", "worn_keepouts": "worn"}.get(keys[1], "enclosure")
        record = getattr(inputs.enclosure, keys[1])
        if kind == "worn":
            record = record[int(keys[2])]
            return ("worn", record.id), "size and place", "UNKNOWN" if record.solid is None else _size(record.solid).strip()
        if kind == "enclosure":
            if keys[1] == "outside_size_mm":
                return ("enclosure", "box"), field, words(record.value)
            name = record[int(keys[2])].id if isinstance(record, tuple) else keys[2] if isinstance(record, Mapping) else record.id
            return ("enclosure", "box"), keys[1].replace("_", " "), name
        found = fact_at(inputs, ref)
        return (kind, keys[2]), field if kind == "hand_off" or keys[-1] in _FIELD else "inner face", words(found.value)
    if keys[0] == "limits":
        return ("limit", "rules"), keys[1].removesuffix("_mm").replace("_", " "), f"{words(inputs.rules.limits[keys[1]].value)} mm"
    if keys[0] in ("penetrations", "bundles", "loops", "waypoints"):
        found = fact_at(inputs, ref)
        if keys[0] == "waypoints":
            return ("fitting", inputs.rules.waypoints[keys[1]].mount_instance_id), field, keys[1]
        owner = {"penetrations": lambda: keys[1], "bundles": lambda: inputs.rules.bundles[keys[1]].mount_instance_id,
                 "loops": lambda: inputs.rules.loops[keys[1]].gland_id}[keys[0]]()
        return ("fitting", owner), field, words(found.value)
    return None


def callouts(scene, layout):
    """Every unverified or unknown dimension behind the drawing, numbered by the thing it belongs to."""
    inputs, found = scene.inputs, {}
    for ref in sorted(_drawn_refs(scene, layout)):
        fact = fact_at(inputs, ref)
        if fact is None or fact.value is not None and fact.status in QUALIFIED:
            continue
        place = _place(inputs, ref)
        if place is None:
            continue
        subject, group, item = place
        word = "UNKNOWN" if fact.value is None else STATUS_WORDS.get(fact.status, fact.status)
        items, sources = found.setdefault(subject, {}).setdefault((group, word), ({}, set()))
        items[item] = None
        sources.add(fact.source_id)
    users = {}
    for id, instance in sorted(inputs.schedule.instances.items()):
        users.setdefault(instance.part_id.value, []).append(id)
    for id, splice in sorted(layout.splices.items()):
        users.setdefault(splice.part_id, []).append(id)
    order = ("enclosure", "wall", "part", "fitting", "hand_off", "worn", "profile", "limit")
    rows = []
    for number, subject in enumerate(sorted(found, key=lambda s: (order.index(s[0]), s[1])), 1):
        kind, id = subject
        named = {"part": f"{few(users.get(id, ()), 2)} ({id})", "wall": f"wall {id}", "enclosure": "enclosure", "limit": "layout rules",
                 "fitting": f"{id}, fitted", "hand_off": f"{id}, cable end", "worn": id, "profile": f"wire {id}"}[kind]
        lines = tuple((f"{group}: {'; '.join(items)}", word, ", ".join(sorted(sources))) for (group, word), (items, sources) in sorted(found[subject].items()))
        rows.append(Callout(number, subject, named, lines))
    return tuple(rows)


# --- general notes -------------------------------------------------------------

def _scenarios(scene):
    found = {}
    for where, record in scene.provenance.items():
        if where.startswith(("/solids/", "/portals/", "/frames/", "/terminals/")):
            for name in SCENARIOS & set(record.source_ids):
                found.setdefault(name, set()).add(where.split("/")[2].partition(":")[0].replace("~1", "/"))
    return {name: sorted(owners) for name, owners in sorted(found.items())}


def outer_faces(scene):
    """The outside of the drawn shell and lid, as sizes along X, Y and Z."""
    case = next(id for id, i in scene.inputs.schedule.instances.items() if i.role == "enclosure")
    boxes = [g.bounds(v) for v in scene.solids.values() if v.owner == case and v.kind == "flange"]
    return tuple(max(b.hi_mm[i] for b in boxes)-min(b.lo_mm[i] for b in boxes) for i in range(3)) if boxes else None


def notes(scene, layout, report):
    """What a reader must know to use the dimensions; the wording of K15 to K20 and R21 lives here."""
    inputs, messages = scene.inputs, {i.message for r in report.layout_results for i in r.evidence}
    fact = inputs.rules.limits.get("inner_wall_datum_allowance_mm")
    allowance = None if fact is None else fact.value
    extra = "an UNKNOWN wall allowance" if allowance is None else f"{figure(allowance)} mm wall allowance"
    rows = []
    run, limit = None if report.metrics is None else report.metrics.unfused_battery_plus_mm, inputs.rules.limits["unfused_battery_plus_mm"].value
    if run is None:
        rows.append(f"Unfused battery + run inside the box: UNKNOWN; limit {figure(limit)} mm.")
    else:
        rows.append(f"Unfused battery + run inside the box: {figure(run.hi)} mm along the modelled route plus {extra}; limit {figure(limit)} mm.")
    for id, loop in sorted(inputs.rules.loops.items()):
        if loop.clamp_max_mm is None:
            continue
        said = [i for r in report.layout_results if r.code == "service_loops" for i in r.evidence
                if i.subject_ids[:1] == (id,) and "distance to the mast restraint" in i.message and i.observed is not None and len(i.subject_ids) > 1]
        far = max((i.observed.hi-(allowance or 0.) for i in said), default=None)
        rows.append(f"Clamp on the {id} bundle: {'UNKNOWN' if far is None else figure(far)+' mm'} from the inner wall plus {extra}; "
                    f"limit {words(loop.clamp_max_mm.value)} mm.")
    if inputs.rules.loops:
        rows.append("Service loops: gland cap loosened and clamp released for payout. The payout is modelled, not measured.")
    if any("own housing not modelled" in text for text in messages):
        rows.append("Fuse, cover, carrier and card strokes start inside their own part: own housing not modelled. "
                    "They are checked against everything else.")
    if allowance:
        rows.append(f"Wires that cross a side wall are understated by up to {figure(allowance)} mm per crossing: the real inner wall may lie further out.")
    outer, listed = outer_faces(scene), inputs.enclosure.outside_size_mm.value
    if outer is not None and listed is not None:
        size, stated = " × ".join(map(figure, outer[:2])), " × ".join(map(figure, listed[:2]))
        if any(a < b and not isclose(a, b, abs_tol=.05) for a, b in zip(outer, listed)):
            rows.append(f"The drawn outer faces, {size} mm, lie inside the listed {stated} mm. Do not take the wall from this sheet.")
        else:
            rows.append(f"The drawn outer faces are {size} mm; the box is stated as {stated} mm.")
    for id, hand in sorted(inputs.enclosure.hand_offs.items()):
        if hand.position_mm.value is None:
            rows.append(f"{id}: drawn at the hand-off point, not the measured position.")
        if hand.cable_length_mm.value is None:
            rows.append(f"{id}: external cable length unknown.")
    if scene.unresolved_worn:
        rows.append(f"Not drawn: {', '.join(scene.unresolved_worn)} – obstacle unknown and unchecked.")
    for name, owners in _scenarios(scene).items():
        rows.append(f"Modelling scenario {name} places {', '.join(owners)}. It is an assumption, not a dimension; no result that uses it can pass.")
    rows.append("Lengths outside the box are modelled centrelines, not cable lengths. No cut length is given while any part of it is unknown.")
    return tuple(rows)
