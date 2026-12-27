"""The V-10 report: what a campaign found, what it proves, and what is still open."""

from __future__ import annotations

from collections import Counter
import json
from math import dist
from pathlib import Path
from typing import NamedTuple

from . import _draw_facts as facts, catalogue, codec, geometry as g, holds, model as m, scene, search, starts, validator
from .model import ComparisonRow, Inputs, ValidationEvidence

TARGET = 5
_METRICS = (
    ("wire_total_mm", "Wire, modelled", "mm", 0), ("bends", "Bends", "", 0), ("plan_crossings", "Crossings in plan", "", 0),
    ("contacts_3d", "Contacts in 3D", "", 0), ("wire_gap_min_mm", "Least wire gap", "mm", 2), ("wire_gap_mean_mm", "Mean wire gap", "mm", 1),
    ("body_gap_nominal_min_mm", "Least body gap", "mm", 2), ("body_gap_inflated_min_mm", "Least body gap with tolerances", "mm", 2),
    ("body_gap_inflated_mean_mm", "Mean body gap with tolerances", "mm", 1), ("tool_min_mm", "Least tool clearance", "mm", 2),
    ("service_min_mm", "Least service clearance", "mm", 2), ("hot_zone_mm", "Wire in hot zones", "mm", 1),
    ("unfused_battery_plus_mm", "Unfused battery + in the box", "mm", 1), ("splice_count", "Splices", "", 0),
)
_PARTITIONS = ("ranked", "provisional", "diagnostic")
_POLICY = {
    "engineering_only": "Only layouts whose engineering checks all pass count.",
    "include_layout_only": "Layouts without a known geometry or wiring violation count too, labelled provisional and not ready to build.",
}


class _Entry(NamedTuple):
    name: str
    layout: m.Layout
    was: str
    recorded: m.ValidationReport
    now: str | None
    report: m.ValidationReport
    evidence: ValidationEvidence | None
    status: facts.Status
    placed: m.Scene | None = None


def write_report(
    inputs: Inputs, checkpoint: Path, comparisons: tuple[ComparisonRow, ...], output: Path, *,
    evidence: tuple[ValidationEvidence, ...] = (),
) -> None:
    holds.require_clear()
    frozen = catalogue.require_freeze(inputs)
    result, recorded = search.load_result(frozen, checkpoint)
    entries, unmatched = _entries(frozen, result, recorded, evidence)
    counted = _tally(frozen.inputs, entries, result, checkpoint)
    short_list = _replay_shortlist(frozen, checkpoint, entries, counted)
    detailed = tuple(entry._replace(placed=scene.build_scene(frozen.inputs, entry.layout.placement, entry.layout.splices))
                     for entry in short_list)
    text = _compose(frozen, result, entries, detailed, unmatched, counted, comparisons)
    output.write_bytes(text.encode("utf-8"))


def _outcome(path):
    """The counts a report states about itself in its first line."""
    first = path.read_text(encoding="utf-8").splitlines()[0]
    return json.loads(first.removeprefix("<!-- ").removesuffix(" -->"))


# --- what the checkpoint holds ----------------------------------------------------

def _entries(frozen, result, recorded, evidence):
    """Refuse damaged history before using any measurements supplied today."""
    fresh = search._revalidate_archive(frozen, result, recorded)
    bound = {}
    for item in evidence:
        if item.layout_geometry_sha256 in bound:
            raise m.SchemaError(f"two evidence files are bound to geometry {item.layout_geometry_sha256}")
        bound[item.layout_geometry_sha256] = item
    archive = [(was, layout) for was in _PARTITIONS for layout in getattr(result, was)]
    entries = []
    for n, ((was, layout), old, current) in enumerate(zip(archive, recorded, fresh, strict=True), 1):
        own = bound.pop(codec.layout_geometry_sha256(frozen.inputs, layout), None) if bound else None
        report = current if own is None else validator.validate(frozen.inputs, layout, evidence=own)
        if facts.is_diagnosis(report):
            raise m.ApprovalError(f"{layout.run.candidate_id}: the archived layout does not belong to these inputs")
        entries.append(_Entry(f"L{n}", layout, was, old, search._partition(frozen.inputs, report), report, own,
                              facts.status(frozen.inputs, report, True)))
    order = {name: i for i, name in enumerate(_PARTITIONS)}
    entries.sort(key=lambda entry: (order.get(entry.now, len(order)), search._score(entry.layout.run.candidate_id, entry.report)))
    return tuple(entry._replace(name=f"L{n}") for n, entry in enumerate(entries, 1)), tuple(bound)


def _tally(inputs, entries, result, checkpoint):
    """The layouts that count under the written policy: admitted now, of different geometry and from different starts."""
    policy = inputs.rules.layout_tally.value
    admitted = _PARTITIONS if policy == "include_layout_only" else ("ranked",)
    config = search._resume_config(catalogue.require_freeze(inputs), checkpoint)
    counted = []
    for partition in admitted:
        for entry in entries:
            if entry.now == partition and all(
                    entry.layout.run.start.recipe.index != other.layout.run.start.recipe.index
                    and starts.is_distinct(inputs, entry.layout.placement, other.layout.placement, config.diversity) for other in counted):
                counted.append(entry)
    return tuple(counted)


def _replay_shortlist(frozen, checkpoint, entries, counted):
    """Both export paths prove the five strongest layouts and replay the starts of the rest."""
    top = (counted+tuple(entry for entry in entries if entry not in counted))[:TARGET]
    finalists = {entry.name for entry in top}
    for entry in entries:
        search.verify_lineage(frozen, entry.layout, checkpoint, wires=entry.name in finalists)
    return top


def _replay_note(wires):
    return "start and wires replayed" if wires else "start replayed, wires not replayed"


# --- Markdown ----------------------------------------------------------------------

def _cell(value):
    return str(value).replace("\\", "\\\\").replace("|", "\\|").replace("<", "&lt;").replace("\n", " ") or "–"


def _table(head, rows):
    rows = [tuple(map(_cell, row)) for row in rows]
    if not rows:
        return ["None.", ""]
    return ["| "+" | ".join(map(_cell, head))+" |", "|"+" --- |"*len(head), *("| "+" | ".join(row)+" |" for row in rows), ""]


def _rated(rating):
    """The documented value with its direction: an upper limit alone is not a value."""
    unit = facts.UNITS.get(rating.quantity.rpartition("_")[2], "")
    low, high, code = (None if fact is None else facts.words(fact.value) for fact in (rating.min, rating.max, rating.code))
    if code is not None:
        return code
    if low is None or high is None:
        return f"up to {high} {unit}" if low is None else f"from {low} {unit}"
    return f"{low} {unit}" if low == high else f"{low} to {high} {unit}"


def _bullets(rows):
    return [*(f"- {_cell(row)}" for row in rows), ""] if rows else ["None.", ""]


def _shown(value, unit, places):
    if value is None:
        return "n/a"
    if isinstance(value, m.IntervalBound):
        value = value.hi
    return f"{facts.figure(float(value), places)} {unit}".strip()


def _measured(metrics, key):
    if metrics is None:
        return None
    value = getattr(metrics, key)
    return (sum(bound.hi for bound in value.values()) if value else None) if key == "hot_zone_mm" else value


def _summary(counted):
    return {"counted": len(counted), "feasible": sum(entry.now == "ranked" for entry in counted),
            "shortfall": max(0, TARGET-len(counted)), "target": TARGET}


def _compose(frozen, result, entries, detailed, unmatched, counted, comparisons):
    inputs = frozen.inputs
    summary = _summary(counted)
    lines = [f"<!-- {json.dumps(summary, sort_keys=True)} -->", "# Backpack electronics box: layout report", ""]
    lines += _verdict(inputs, result, detailed, counted, summary)
    lines += _locations(inputs, detailed)
    lines += _comparison(inputs, detailed, comparisons)
    names = {entry.name for entry in detailed}
    for entry in detailed:
        lines += _layout(entry, any(item.name == entry.name for item in counted))
    lines += _remaining(tuple(entry for entry in entries if entry.name not in names), counted)
    lines += _campaign(frozen, result, entries)
    lines += _open_work(inputs, detailed, unmatched)
    lines += _unverified(detailed)
    lines += _checklist(inputs)
    lines += _decisions(inputs)
    lines += _lengths(detailed)
    lines += _cable_notes(entries)
    return "\n".join(lines).rstrip()+"\n"


def _number(n, singular):
    return f"{n} {singular}{'' if n == 1 else 's'}"


def _search_overview(result, wire_count):
    counts = result.stage_counts
    made = counts.get("start:done", 0)
    routed = counts.get("route:attempted_starts", 0)
    reasons = (("screen:rejected", "arrangement", "ruled out before wiring"),
               ("route:rejected", "attempt", "found no wire path"),
               ("route:blocked", "wiring attempt", "stopped without a result"),
               ("validate:rejected", "layout", "failed a layout check"),
               ("validate:blocked", "layout", "with a check that could not finish"))
    notes = "; ".join(f"{_number(n, subject)} {reason}" for key, subject, reason in reasons if (n := counts.get(key, 0)))
    abandoned = counts.get("start:rejected", 0)
    placed = ([f"The placement search kept no arrangement for {_number(abandoned, 'attempted start')}. "
               "This does not mean the parts do not fit.", ""] if abandoned else [])
    highest = f" The highest start number tried for wiring was {counts['route:highest_start_index']}." if routed else ""
    complete = counts.get("route:done", 0)
    stop = {"complete": "The campaign finished", "wall_budget": "The time limit stopped the campaign",
            "attempt_budget": "The start attempt limit stopped the campaign", "interrupted": "The campaign was interrupted"}[result.stop_reason]
    return [f"The search made {_number(made, 'starting arrangement')}. It tried wiring {_number(routed, 'start')} "
            f"and produced {_number(complete, 'complete wiring')} of all {_number(wire_count, 'wire')}, "
            f"counting retries after placement changes.{highest}", "", *placed,
            f"Rejections and stops after placement: {notes or 'none recorded'}. {stop}.", ""]


def _verdict(inputs, result, entries, counted, summary):
    policy = inputs.rules.layout_tally.value
    total, feasible = summary["counted"], summary["feasible"]
    lines = [f"**{_number(total, 'layout')} {'counts' if total == 1 else 'count'}; {TARGET} are needed. "
             f"{feasible} {'passes' if feasible == 1 else 'pass'} every engineering check.**", "",
             "No layout here is released. Do not buy, power, build or wear from this report: a release needs its own written approval.", "",
             *_search_overview(result, len(inputs.schedule.conductors))]
    if summary["shortfall"]:
        lines += [f"**Shortfall: {summary['shortfall']}.** The search found fewer layouts than needed. It does not show that the box cannot hold the parts.", ""]
    lines += [f"Counting rule: {_POLICY[policy]} The rule is `{policy}`.", ""]
    labels = dict.fromkeys(entry.status.headline for entry in entries)
    lines += [f"> **{label}**\n" for label in labels]
    names = {entry.name for entry in counted}
    rows = [(entry.name, _count_note(entry, names), _GEOMETRY[entry.report.layout_grade],
             _engineering_note(entry.report, entry.evidence is not None),
             f"{_GEOMETRY[entry.recorded.layout_grade]}; {_engineering_note(entry.recorded, entry.recorded.evidence_sha256 is not None)}")
            for entry in entries]
    return [*lines, "## Layouts", "", "Up to five layouts are shown in detail, with counting layouts first and better clearances ahead of wire savings.", "",
            *_table(("Layout", "Towards the five", "Geometry and wiring checks now", "Engineering checks now", "Checks at search"), rows),
            "The current checks include any hardware evidence supplied for that layout. The last column records what was known at the time of the search.", ""]


_GEOMETRY = {"layout_valid": "Passed", "layout_provisional": "Provisional; some assumptions still unchecked",
             "failed": "A geometry or wiring check failed", "blocked": "A geometry or wiring check could not finish"}


def _engineering_note(verdict, measured):
    if verdict.engineering_grade == "feasible":
        return "All passed"
    if verdict.engineering_grade == "failed":
        return "An engineering check failed; not ready to build"
    if not measured:
        return "No hardware test results supplied; not approved to build"
    return "Hardware test results supplied, but checks are still open; not approved to build"


def _count_note(entry, names):
    if entry.name not in names:
        return "Not counted"
    return "Counted" if entry.now == "ranked" else "Counted for layout only"


_POSITION_ROLES = {"conv_24v": "24 V converter", "dt6_box": "6-pin connector", "dt8_box": "8-pin connector",
                   "usb_passthrough": "USB connector"}
_WALL_WORDS = {"X_NEG": "left wall", "X_POS": "right wall", "Y_NEG": "latch wall", "Y_POS": "hinge wall"}


def _body_ranges(placed, enclosure):
    """Nominal bounds of each part's physical body, excluding lugs, reservations and clearance allowances."""
    ranges = {}
    for solid in placed.solids.values():
        kind = "flange" if solid.owner == enclosure else "body"
        if solid.kind == kind:
            ranges.setdefault(solid.owner, []).append(tuple(g._extent(solid, axis) for axis in g._AXES))
    return {owner: tuple((min(lo for lo, _ in axis), max(hi for _, hi in axis)) for axis in zip(*boxes))
            for owner, boxes in ranges.items()}


def _middle(bounds):
    return tuple((lo+hi)/2 for lo, hi in bounds)


def _outside(body, shell):
    if shell is None:
        return ""
    if any(min(b, d)-max(a, c) < -1e-6 for (a, b), (c, d) in zip(body, shell)):
        return " (outside the box)"
    if any(a < c-1e-6 or b > d+1e-6 for (a, b), (c, d) in zip(body, shell)):
        return " (partly outside the box)"
    return ""


def _locations(inputs, entries):
    """Approximate body centres and wall-fitting heights; no position here specifies a hole."""
    if not entries:
        return []
    base = entries[0]
    enclosure = next(id for id, inst in inputs.schedule.instances.items() if inst.role == "enclosure")
    baseline = _body_ranges(base.placed, enclosure)
    keys = {id: _POSITION_ROLES[inst.role] for id, inst in sorted(inputs.schedule.instances.items()) if inst.role in _POSITION_ROLES}
    walls = {wall.mount_id: _WALL_WORDS[id] for id, wall in inputs.enclosure.walls.items() if id in _WALL_WORDS}
    rows = []
    for entry in entries:
        poses = entry.layout.placement.poses
        bodies = baseline if entry is base else _body_ranges(entry.placed, enclosure)
        shell = bodies.get(enclosure)
        positions = []
        fittings = []
        for id in sorted(keys.keys() | inputs.rules.penetrations.keys()):
            label = f"{keys[id]} ({id})" if id in keys else id
            body = bodies.get(id)
            if body is None:
                positions.append(f"{label}: body position unknown")
                continue
            x, y, z = _middle(body)
            outside = _outside(body, shell)
            wall = walls.get(poses[id].mount_id) if id in poses else None
            if wall is not None:
                height = f"{facts.figure(abs(z), 0)} mm {'above' if z >= 0 else 'below'} the floor"
                fittings.append(f"{label}: {wall}, {height}{outside}")
            if id in keys:
                across = f"{facts.figure(abs(x), 0)} mm {'right' if x > 0 else 'left'}" if abs(x) >= .5 else "centred left to right"
                along = f"{facts.figure(abs(y), 0)} mm toward the {'hinge' if y > 0 else 'latch'}" if abs(y) >= .5 else "midway from hinge to latch"
                positions.append(f"{label}: {across}, {along}{outside}")
        changes = []
        if entry is not base:
            prior = base.layout.placement.poses
            for id, pose in poses.items():
                if id not in prior or pose == prior[id]:
                    continue
                shift = dist(_middle(bodies[id]), _middle(baseline[id])) if id in bodies and id in baseline else 0.
                description = f"moved {facts.figure(shift, 1)} mm" if shift >= .05 else "changed mounting or orientation"
                changes.append((shift, id, description))
        moved = facts.few((f"{id} {what}" for _, id, what in sorted(changes, key=lambda item: (-item[0], item[1]))), 4)
        rows.append((entry.name, "; ".join(positions), "; ".join(fittings),
                     "Reference layout" if entry is base else moved or "Same positions; terminal or branch choices may differ"))
    return ["### Where the parts sit", "", "**For orientation only, do not drill from this table.** Positions refer to the middle of each modelled part body, "
            "not its holes. Offsets are from the centre of the inside floor, with the hinge at the top of the view.", "",
            *_table(("Layout", "Key positions", "Wall fittings and their heights", f"Changes from {base.name}"), rows)]


def _remaining(entries, counted):
    if not entries:
        return []
    names = {entry.name for entry in counted}
    return ["## Other layouts", "", "These layouts were checked again but did not get a full comparison.", "",
            *_table(("Layout", "Candidate", "Towards the five", "Engineering checks at search", "Engineering checks now", "Wire", "Least service clearance", "Replay"), [
                (entry.name, entry.layout.run.candidate_id, _count_note(entry, names),
                 _engineering_note(entry.recorded, entry.recorded.evidence_sha256 is not None), _engineering_note(entry.report, entry.evidence is not None),
                 _shown(_measured(entry.report.metrics, "wire_total_mm"), "mm", 0), _shown(_measured(entry.report.metrics, "service_min_mm"), "mm", 2),
                 _replay_note(False)) for entry in entries])]


def _comparison(inputs, entries, comparisons):
    head = ("Measure", *(entry.name for entry in entries), *(row.label for row in comparisons))
    rows = []
    for key, name, unit, places in _METRICS:
        old = [_shown(row.values[key], unit, places) if key in row.values else "not recorded" for row in comparisons]
        rows.append((name, *(_shown(_measured(entry.report.metrics, key), unit, places) for entry in entries), *old))
    lines = ["## Comparison", "", *_table(head, rows)]
    if entries:
        lines += ["The mean body gap averages all checked pairs of parts, including parts far apart. "
                  "For the tightest fit, read the least body gap with tolerances instead.", ""]
    if comparisons:
        lines += ["Earlier results used other rules, so their numbers are a reference, not a contest:", ""]
        noted = {}
        for row in comparisons:
            noted.setdefault((row.rules_note, row.source_id), []).append(row.label)
        lines += _bullets([f"{'; '.join(labels)}: {note} Source: {source}"+(f", {inputs.sources[source].locator}" if source in inputs.sources else "")+"."
                           for (note, source), labels in noted.items()])
    return lines


def _layout(entry, counts):
    report, run = entry.report, entry.layout.run
    lines = [f"## {entry.name}: {run.candidate_id}", "", f"**{entry.status.headline}**", ""]
    lines += _bullets((*entry.status.lines, "counts towards the target" if counts else "does not count towards the target"))
    lines += ["### Engineering evidence", ""]
    lines += _table(("Question", "Result", "Finding"),
                    [(facts.EVIDENCE[r.code], facts.OUTCOME_WORDS[r.outcome], facts.why(r)) for r in report.evidence_results])
    if entry.evidence is not None:
        lines += _supplied_readings(entry.evidence)
    rated = facts.ratings(report)
    if rated:
        lines += [f"### {facts.RATING_OPEN}", "", *_table(("Part", "Rating", "Documented", "Required", "Result"),
                  [(r.instance, r.what, r.documented, r.required, facts.OUTCOME_WORDS[r.outcome]) for r in rated]),
                  "A layout-only exception changes none of these.", ""]
    lines += ["### Layout checks that are not a pass", "",
              *_table(("Check", "Result", "Finding"),
                      [(checks, facts.OUTCOME_WORDS[outcome], text) for checks, outcome, text in facts.summary(report.layout_results)])]
    lines += ["### Notes", "", *_bullets(facts.notes(entry.placed, entry.layout, report))]
    lines += [f"Lineage: start {run.start.recipe.index} by `{run.start.recipe.generator}` {run.start.recipe.version}. "
             f"The start and wires replayed and matched the recorded start `{run.start.start_sha256}` and layout `{report.layout_sha256}`. "
             f"Scenario `{run.scenario_id}`.", ""]
    return lines


def _supplied_readings(evidence):
    """Show the supplied measurements separately from the verdict they received."""
    lines = []
    if evidence.thermal_readings:
        rows = []
        for reading in sorted(evidence.thermal_readings, key=lambda r: r.step_id):
            for target in sorted(reading.peaks_c.keys() | reading.final_rise_c.keys()):
                window = reading.final_window_s
                peak, rise = reading.peaks_c.get(target), reading.final_rise_c.get(target)
                rows.append((reading.step_id, target, _fact_unit(peak, "°C"), _fact_unit(window, "s"), _fact_unit(rise, "K")))
        lines += ["### Supplied commissioning readings", "",
                  "The check compares peak plus rise at the planned conditions; a reading taken at other conditions is not corrected.", "",
                  *_table(("Step", "Target", "Peak", "Final window", "Rise in final window"), rows)]
    loading = [(record.id, record.limiter_id or "none recorded", _fact_unit(record.bounds.get("battery_vdc"), "V DC"),
                _fact_unit(record.bounds.get("load_w"), "W"), _fact_unit(record.bounds.get("continuous_a"), "A"))
               for _, record in sorted(evidence.protection_verifications.items()) if record.kind == "fuse_loading"]
    if loading:
        lines += ["### Supplied main-fuse loading records", "",
                  *_table(("Record", "Named limiter", "Battery", "Load", "Measured current"), loading)]
    return lines


def _fact_unit(fact, unit):
    return "not recorded" if fact is None else "unknown" if fact.value is None else f"{facts.words(fact.value)} {unit}"


def _campaign(frozen, result, entries):
    identity, counts = codec.run_identity(frozen), Counter(result.stage_counts)
    config = entries[0].layout.run if entries else None
    lines = ["## The search", "", *_bullets((
        f"different starts: {result.completed_starts}; stopped with {result.stop_reason}",
        f"{facts.figure(result.runtime_s, 0)} s of active run time",
        f"archive at search: {', '.join(f'{len(getattr(result, name))} {name}' for name in _PARTITIONS)}",
        *((f"seed {config.run_seed}, search configuration {config.search_config_sha256}",) if config is not None else ()),
    ))]
    lines += _table(("Stage and state", "Count"), sorted(counts.items()))
    lines += _table(("Identity", "SHA-256"), [
        ("catalogue", identity.catalogue_sha256), ("schedule", identity.schedule_sha256), ("rules", identity.rules_sha256),
        ("approval", identity.approval_sha256), ("code", identity.code_sha256)])
    return [*lines, f"Built with {_cell(identity.build_fingerprint)}.", "",
           "An independent review is not recorded by this tool.", ""]


def _open_work(inputs, entries, unmatched):
    lines = ["## What still stands in the way", ""]
    blocked = {}
    for entry in entries:
        for result in entry.report.evidence_results:
            if result.outcome != "pass":
                blocked.setdefault((facts.EVIDENCE[result.code], facts.OUTCOME_WORDS[result.outcome], facts.why(result)), []).append(entry.name)
    lines += _table(("Question", "Result", "Finding", "Layouts"), [(*key, ", ".join(names)) for key, names in blocked.items()])
    lines += ["### Conflicting sources", ""]
    documents = {"parts.json#": {"enclosure": inputs.enclosure, "parts": inputs.parts, "wire_profiles": inputs.wire_profiles}, "rules.json#": inputs.rules,
                 "schedule.json#": inputs.schedule}
    clash = {}
    for name, records in documents.items():
        for path, fact in catalogue._facts(records):
            if fact.status == "conflicting":
                keys = path.split("/")
                clash.setdefault((name+"/".join(keys[:3]), fact.source_id), []).append("/".join(keys[3:]) or "value")
    lines += _table(("Record", "Source", "Values in conflict"), [(record, source, facts.few(paths, 6)) for (record, source), paths in sorted(clash.items())])
    lines += ["### Recorded, but never used to grade", ""]
    support = []
    for id, part in sorted(inputs.parts.items()):
        for key, rating in sorted(part.ratings.items()):
            if rating.purpose == "evidence":
                support.append((id, key.replace("_", " "), facts.rating_name(rating), _rated(rating),
                                "; ".join(f"{name.replace('_', ' ')} {facts.words(fact.value)}" for name, fact in sorted(rating.conditions.items())) or "–"))
    for id, derate in sorted(inputs.rules.derates.items()):
        profiles, bundles, warm = (facts.words(fact.value) for fact in (derate.profile_ids, derate.bundle_ids, derate.temperature_range_c))
        support.append(("wire derating", id, "factor", facts.words(derate.factor.value), f"wire {profiles}; bundle {bundles or 'none'}; {warm.replace(' × ', ' to ')} °C"))
    for estimate in inputs.rules.thermal.estimates:
        c = estimate.conditions
        low_high = estimate.range_c.value
        support.append((estimate.target_id, "temperature estimate", "[INFERENCE]",
                        f"{facts.words(estimate.estimate_c.value)} °C"+("" if low_high is None else f" ({'–'.join(map(facts.words, low_high))})"),
                        f"load {c.load.value}, fan {c.fan.value}, {c.solar.value}, {facts.words(c.ambient_c.value)} °C ambient"))
    lines += _table(("Part", "Record", "Kind", "Value", "Holds only for"), support)
    if unmatched:
        lines += ["### Evidence that fits no layout", "", *_bullets([f"bound to geometry {digest}" for digest in unmatched])]
    return lines


def _unverified(entries):
    rows = {}
    for entry in entries:
        for callout in facts.callouts(entry.placed, entry.layout):
            for text, word, sources in callout.rows:
                rows.setdefault((callout.label, text, word, sources), []).append(entry.name)
    lines = ["## Unverified dimensions", "", "Status words: UNVERIFIED and UNKNOWN have no support; [INFERENCE] is reasoned, not read or measured.", ""]
    return lines+_table(("Belongs to", "Dimension", "Status", "Source", "Layouts"), [(*key, ", ".join(names)) for key, names in rows.items()])


def _checklist(inputs):
    """The readings that validate_physical_fit asks for, the protection tests and the commissioning steps, as things to tick off."""
    enclosure, rules, schedule = inputs.enclosure, inputs.rules, inputs.schedule
    todo = [f"Wall {id}: thickness"+(" (UNKNOWN)" if wall.thickness_mm.value is None else "") for id, wall in sorted(enclosure.walls.items())]
    todo += ["Lid and floor: thickness", "B7: Check the lid opens and closes through its full travel against its own base"]
    for id in sorted(rules.penetrations):
        todo.append(f"Fitting {id}: fits its wall; size inside the wall with nut, seal and relief in place")
    for id in sorted(enclosure.hand_offs):
        todo.append(f"Cable end {id}: position, size, cable length and cable diameter")
    todo += [f"Connector {id}: length when mated" for id in sorted(schedule.dt_assemblies)]
    todo += [f"Service loop {id}: cable that really pays out with the clamp released" for id in sorted(rules.loops)]
    for id, instance in sorted(schedule.instances.items()):
        travels = [s.id for s in inputs.parts[instance.part_id.value].services if s.min_travel_mm is not None or s.kind == "battery_release"]
        if travels:
            todo.append(f"Part {id}: travel of {', '.join(travels)}")
    todo += [f"Backpack obstacle {record.id}: size and place" for record in enclosure.worn_keepouts if record.kind == "external_keepout"]
    todo += ["Every wire: outside diameter of the wire in hand", "Every powered part: read and record the label"]
    tests = ["Main fuse: highest fault current of the installed battery, adapter and leads", "Switch: current when it closes, with its duration",
             "Main fuse and switch: which opens first, at a qualified test place only",
             "Main fuse: continuous current, named limiter, battery voltage and test load",
             "Every powered wire: current, and its derating in the closed box",
             "Steady commissioning runs: log the final window (at least 1800 s) and the rise of each graded target (at most 3 K)"]
    tests += [f"Commissioning step {id}: {step.kind.replace('_', ' ')}, load {step.conditions.load.value}, fan {step.conditions.fan.value}, "
              f"abort at {facts.words(step.abort_case_c.value)} °C" for id, step in sorted(rules.thermal.steps.items())]
    return ["## Measurement checklist", "", "### Fit, before drilling or buying", "", *(f"- [ ] {_cell(row)}" for row in todo), "",
            "### Electrical and thermal, before any wear", "", *(f"- [ ] {_cell(row)}" for row in tests), ""]


def _decisions(inputs):
    approval = inputs.approval
    rows = [(id, inputs.sources[id].locator, inputs.sources[id].note) for id in sorted(approval.written_source_ids)]
    lines = ["## Decisions and limits", "", *_table(("Decision", "Where", "Scope"), rows),
             "### Specified connector cavities", "", "These are the required connections, not a measurement of the connectors. No unlisted cavity is inferred.", "",
             *_table(("Cavity", "Required node", "Source"), [(key, facts.words(node.value), node.source_id)
                    for key, node in sorted(inputs.rules.connector_pins.items())]),
             "The switch terminals are wired before the switch is inserted and need not be reachable in the finished box.",
             "For access to the rail screws, parts on the rail come off first.", ""]
    lines += ["### Exceptions, for the layout only", "", *_table(("Part", "Decision", "Covers"), [
        (e.instance_id, f"{e.decision_source_id} {e.decision_revision}", "; ".join(facts.rating_name(s, s.bound if s.condition_key is None else s.condition_key.replace("_", " ")) for s in e.scopes))
        for _, e in sorted(approval.exceptions.items())])]
    if approval.assumed_panel_fit:
        lines += [f"### provisional: {facts.WALL_FIT}", "",
                  *_bullets([f"{id}: assumed to fit its wall for the drawing only ({source})" for id, source in sorted(approval.assumed_panel_fit.items())])]
    return [*lines, "### Not checked by this tool", "", *_bullets((
        "Drawing style: the sheet follows the bring-up drawing’s palette, typography and information frames. The reference breadboard-bring-up.svg is not in the package.",
        "Visible OFF marking, comfort, weight and balance, and reach while the backpack is worn.",
        "lid travel against its own base not checked",
        "Radio reception and programming with the box closed."))]


def _lengths(entries):
    rows = {}
    for entry in entries:
        for cut in entry.report.cut_lengths:
            shown = "unknown" if cut.cut_mm is None else facts.figure(cut.cut_mm, 0)
            rows.setdefault((cut.conductor_id, cut.span_index), {})[entry.name] = f"{facts.figure(cut.routed_inside_mm, 0)} / {shown}"
    names = [entry.name for entry in entries]
    return ["## Wire lengths", "", "Modelled length inside the box in mm / length to cut. “unknown” means that a part of the length has not been measured.", "",
            *_table(("Wire", "Piece", *names), [(id, index+1, *(found.get(name, "–") for name in names)) for (id, index), found in sorted(rows.items())])]


def _cable_notes(entries):
    retained,unplug = [],[]
    for entry in entries:
        for check in entry.report.layout_results:
            for item in check.evidence:
                if item.code == "retained_lead_surplus":
                    wire,part,terminal = item.subject_ids
                    retained.append((entry.name,wire,f"{part}:{terminal}",item.message))
                elif item.code == "unplug_cable_slack":
                    service,wire = item.subject_ids
                    unplug.append((entry.name,service,wire,item.message))
    lines = []
    if retained:
        lines += ["### Surplus retained leads", "", *_table(("Layout","Wire","Factory terminal","Finding"),retained)]
    if unplug:
        lines += ["### Cable travel when unplugging", "", *_table(("Layout","Service","Wire","Finding"),unplug)]
    return lines
