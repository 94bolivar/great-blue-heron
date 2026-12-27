"""Independent commissioning, protection evidence and fit predicates."""

from collections import defaultdict
from math import dist, isclose, sqrt

from . import _checks_electrical as electric, geometry, model as m
from ._checks_common import QUALIFIED as _STRONG, fact_refs, geometry_digest, pointer

_EVIDENCE = "evidence.json#"
_PLAN = "rules.json#/thermal/steps"
_PROTECTION = "rules.json#/protection"
_LIMITS = "rules.json#/limits"
_CASES = "rules.json#/current_cases"
_MAKER = frozenset(("manufacturer_spec", "manufacturer_drawing"))
_SOURCE_KINDS = {"measured": {"measurement"}, "datasheet": _MAKER,
                 "requirement": {"requirement"}, "approved_decision": {"decision"}}
_CONDITIONS = ("ambient_c", "solar", "fan", "load", "load_w", "back_blocked", "still_air", "efficiency")
_AIR_ROLES = {"lvd", "dfplayer", "conv_5v", "conv_9v"}


def _pointer(name):
    return pointer(name)[1:]


def _part(ctx, a, iid):
    inst = ctx.inputs.schedule.instances.get(iid)
    ip = f"schedule.json#/instances/{_pointer(iid)}/part_id"
    pid = _qualified(ctx, a, inst.part_id if inst else None, ip, iid)
    path = f"parts.json#/parts/{_pointer(pid)}"
    part = ctx.inputs.parts.get(pid)
    if pid is not None and part is None:
        a.add("blocked", iid, "scheduled part record is missing", refs=(ip, path))
    return part, path


def _source(ctx, a, sid, *, evidence=False):
    if sid is None:
        return None
    if evidence:
        a.note(f"{_EVIDENCE}/sources/{_pointer(sid)}")
        source = ctx.evidence.sources.get(sid) if ctx.evidence is not None else None
        original = ctx.inputs.sources.get(sid)
        if original is not None and original != source:
            return None
    else:
        a.note(f"sources.json#/sources/{_pointer(sid)}")
        source = ctx.inputs.sources.get(sid)
    return source if source is not None and source.id == sid and source.locator.strip() else None


def _qualified(ctx, a, fact, path, subjects, *, statuses=_STRONG, evidence=False, allowed_sources=None):
    a.note(path)
    if fact is not None:
        a.note(*fact.inputs)
        source = _source(ctx, a, fact.source_id, evidence=evidence)
        if fact.value is not None and fact.status in statuses and source is not None and (
            allowed_sources is None or fact.source_id in allowed_sources
        ):
            if source.kind in _SOURCE_KINDS[fact.status]:
                return fact.value
    a.add("blocked", subjects, "required value is absent or unqualified", refs=(path,))
    return None


def _measured(ctx, a, fact, path, subjects):
    return _qualified(ctx, a, fact, path, subjects, statuses={"measured"}, evidence=True)


def _maker(ctx, a, fact, path, subjects, *, allowed_sources=None):
    return _qualified(ctx, a, fact, path, subjects, statuses={"datasheet"}, allowed_sources=allowed_sources)


def _identified(ctx, a, iid, part, path):
    if part is not None and not electric.label_identified(ctx.inputs, part):
        a.add("blocked", iid, "Exact installed label has not been read from the hardware",
              refs=(f"{path}/mfr", f"{path}/mpn"))


def _rating(a, iid, part, path, quantity, applies="whole_part", *, required=True):
    found = [(key, r) for key, r in part.ratings.items()
             if r.quantity == quantity and r.applies_to == applies and r.purpose == "limit"] if part else []
    if len(found) != 1:
        if required or found:
            a.add("fail" if found else "blocked", iid, f"{quantity}/{applies} limit is duplicate or absent", refs=(path,))
        return None, path
    key, rating = found[0]
    return rating, f"{path}/ratings/{_pointer(key)}"


def _bound(ctx, a):
    path = f"{_EVIDENCE}/layout_geometry_sha256"
    a.note(path)
    if ctx.evidence is None:
        a.add("blocked", (), "no geometry-bound measurements", refs=(path,))
    elif ctx.evidence.layout_geometry_sha256 != ctx.shared(geometry_digest):
        a.add("blocked", (), "measurements belong to another layout geometry", refs=(path,))
    else:
        for sid in sorted(ctx.evidence.sources.keys() & ctx.inputs.sources.keys()):
            if ctx.evidence.sources[sid] != ctx.inputs.sources[sid]:
                a.add("blocked", sid, "Evidence redefines a frozen catalogue source",
                      refs=(f"{_EVIDENCE}/sources/{_pointer(sid)}", f"sources.json#/sources/{_pointer(sid)}"))
        return ctx.evidence
    return None


def _upper(a, subjects, value, limit, unit, message, refs):
    if value is not None and limit is not None:
        a.add("fail" if value > limit else "pass", subjects, message,
              observed=value, limit=limit, unit=unit, refs=refs)


def _lower(a, subjects, value, limit, unit, message, refs):
    if value is not None and limit is not None:
        a.add("fail" if value < limit else "pass", subjects, message,
              observed=value, limit=limit, unit=unit, refs=refs)


def _roles(ctx, roles):
    return sorted(iid for iid, obj in ctx.inputs.schedule.instances.items() if obj.role in roles)


def _thermal_targets(ctx):
    instances = ctx.inputs.schedule.instances
    case = {f"{iid}:case" for iid in _roles(ctx, {"conv_24v"})}
    air = {f"{iid}:local-air" for iid in _roles(ctx, _AIR_ROLES)}
    touch = {f"{iid}:{key}" for iid in _roles(ctx, {"enclosure"})
             for key in ("exterior", "wearer-back", "lid-open-touch")}
    missing = ({"conv_24v", "enclosure"} | _AIR_ROLES) - {i.role for i in instances.values()}
    return case, air, touch, missing


def _planned(ctx, a, fact, path, subjects, *, engineering):
    if engineering:
        return _qualified(ctx, a, fact, path, subjects)
    return a.fact(fact, path, subjects, null="provisional")


def _check_plan(ctx, a, *, engineering):
    rules = ctx.inputs.rules
    steps = rules.thermal.steps
    case, air, touch, missing_roles = _thermal_targets(ctx)
    absent = "blocked" if engineering else "fail"
    if missing_roles:
        a.add(absent, sorted(missing_roles), "required thermal target role is missing", refs=("schedule.json#/instances",))
    coverage = set()
    pending = set()
    loads = defaultdict(list)
    ambients = defaultdict(list)
    touch_by_step = {}
    count_legacy = 0
    for key, step in sorted(steps.items()):
        path = f"{_PLAN}/{_pointer(key)}"
        if key != step.id:
            a.add("fail", key, "thermal step key does not identify its record", refs=(path,))
        subjects = (key,)
        values = {name: _planned(ctx, a, getattr(step.conditions, name), f"{path}/conditions/{name}", subjects,
                                 engineering=engineering) for name in _CONDITIONS}
        kind, fan, load, solar = step.kind, values["fan"], values["load"], values["solar"]
        if kind == "legacy_10min":
            count_legacy += 1
            if load == "brightness_cap":
                coverage.add((kind,))
            elif load is None:
                pending.add((kind,))
        elif kind == "measure_efficiency":
            if load in {"brightness_cap", "design"}:
                coverage.add((kind,))
            elif load is None:
                pending.add((kind,))
        elif kind == "steady":
            for fan_id in ("on", "off"):
                for load_id in ("brightness_cap", "design"):
                    if fan in (None, fan_id) and load in (None, load_id):
                        (coverage if fan == fan_id and load == load_id else pending).add((kind, fan_id, load_id))
        if kind in {"steady", "corrected_worst_case"} and load in (None, "design") and solar in (None, "worst_sun"):
            if solar == "worst_sun" and load == "design" and fan in {"on", "off"}:
                coverage.add(("worst",))
                a.add("pass", key, f"Worst-sun design test planned with fan {fan}", refs=(f"{path}/conditions/fan",))
            else:
                pending.add(("worst",))
        for name in ("back_blocked", "still_air"):
            if values[name] is False:
                a.add(absent, key, f"thermal safety plan does not cover {name}", refs=(f"{path}/conditions/{name}",))
        watts, efficiency = values["load_w"], values["efficiency"]
        if kind != "measure_efficiency" and load in {"brightness_cap", "design"} and watts is not None:
            loads[load].append((watts, key, f"{path}/conditions/load_w"))
        if kind != "measure_efficiency" and solar is not None and values["ambient_c"] is not None:
            ambients[solar].append((values["ambient_c"], key, f"{path}/conditions/ambient_c"))
        if watts is not None and (watts < 0 or load in {"brightness_cap", "design"} and watts == 0):
            a.add("fail", key, "invalid planned thermal load", observed=watts, unit="W", refs=(f"{path}/conditions/load_w",))
        if efficiency is not None and not 0 < efficiency <= 1:
            a.add("fail", key, "invalid planned efficiency", observed=efficiency, refs=(f"{path}/conditions/efficiency",))
        duration = steady = None
        if step.duration_s is not None:
            duration = _planned(ctx, a, step.duration_s, f"{path}/duration_s", subjects, engineering=engineering)
            if duration is not None and duration <= 0:
                a.add("fail", key, "planned run duration is not positive", observed=duration, unit="s", refs=(f"{path}/duration_s",))
        if step.steady_criterion is not None:
            steady = _planned(ctx, a, step.steady_criterion, f"{path}/steady_criterion", subjects, engineering=engineering)
            if steady is not None and not steady.strip():
                a.add(absent, key, "steady criterion is empty", refs=(f"{path}/steady_criterion",))
        required_field = "steady_criterion" if kind in {"steady", "corrected_worst_case"} else "duration_s"
        if step.kind != "measure_efficiency" and getattr(step, required_field) is None:
            a.add(absent, key, f"required thermal step field {required_field} is missing", refs=(f"{path}/{required_field}",))
        abort = _planned(ctx, a, step.abort_case_c, f"{path}/abort_case_c", subjects, engineering=engineering)
        expected = case if kind == "measure_efficiency" else case | air | touch
        for target in sorted(expected | set(step.target_limits)):
            tp = f"{path}/target_limits/{_pointer(target)}"
            if target not in step.target_limits:
                a.add(absent, (key, target), "thermal target limit is missing", refs=(tp,))
            else:
                _planned(ctx, a, step.target_limits[target], tp, (key, target), engineering=engineering)
        if kind == "legacy_10min":
            seconds = _planned(ctx, a, rules.limits.get("wg_test_s"), f"{_LIMITS}/wg_test_s", subjects, engineering=engineering)
            max_case = _planned(ctx, a, rules.limits.get("wg_case_limit_c"), f"{_LIMITS}/wg_case_limit_c", subjects, engineering=engineering)
            _lower(a, key, duration, max(600.0, seconds) if seconds is not None else 600.0, "s",
                   "planned H-21 run duration", (f"{path}/duration_s", f"{_LIMITS}/wg_test_s"))
            guard = min(60.0, max_case) if max_case is not None else 60.0
            _upper(a, key, abort, guard, "°C", "planned H-21 case abort threshold", (f"{path}/abort_case_c", f"{_LIMITS}/wg_case_limit_c"))
            for target in sorted(case & step.target_limits.keys()):
                _upper(a, (key, target), step.target_limits[target].value, guard, "°C", "planned H-21 case limit",
                       (f"{path}/target_limits/{_pointer(target)}", f"{_LIMITS}/wg_case_limit_c"))
        if kind != "measure_efficiency" or step.touch_criteria_ids:
            limits = _touch_limits(ctx, a, step, path, expected & touch, engineering=engineering)
            if engineering:
                touch_by_step[key] = limits
    for load, group in sorted(loads.items()):
        low, high = min(group), max(group)
        if low[0] != high[0]:
            a.add("fail", (low[1], high[1]), f"thermal runs nominally at {load} declare different test loads",
                  observed=low[0], limit=high[0], unit="W", refs=(low[2], high[2]))
    if ambients["shade"] and ambients["worst_sun"]:
        shade = max(ambients["shade"])
        sun = max(ambients["worst_sun"])
        _lower(a, (sun[1], shade[1]), sun[0], shade[0], "°C",
               "worst-sun plan covers the warmest declared shade test", (sun[2], shade[2]))
    if count_legacy > 1:
        a.add("fail", rules.thermal.id, "multiple guarded legacy cap steps", refs=(_PLAN,))
    required = {("legacy_10min",), ("measure_efficiency",), ("worst",)}
    required.update(("steady", fan, load) for fan in ("on", "off") for load in ("brightness_cap", "design"))
    for row in sorted(required - coverage):
        outcome = "provisional" if not engineering and row in pending else absent
        a.add(outcome, rules.thermal.id, f"required thermal coverage: {' / '.join(row)}", refs=(_PLAN,))
    _planned_design_load(ctx, a, engineering=engineering)
    return touch_by_step


def _touch_limits(ctx, a, step, path, required, *, engineering):
    limits = defaultdict(list)
    covered = set()
    unresolved = False
    for cid in sorted(set(step.touch_criteria_ids)):
        criterion = ctx.inputs.rules.touch_criteria.get(cid)
        cp = f"rules.json#/touch_criteria/{_pointer(cid)}"
        if criterion is None:
            a.add("blocked" if engineering else "fail", (step.id, cid), "touch criterion is absent", refs=(cp,))
            continue
        subject = (step.id, cid)
        targets = _planned(ctx, a, criterion.target_ids, f"{cp}/target_ids", subject, engineering=engineering)
        unresolved |= targets is None
        if targets is not None:
            covered.update(targets)
        material, duration, area, maximum = (
            _planned(ctx, a, getattr(criterion, field), f"{cp}/{field}", subject, engineering=engineering)
            for field in ("material", "contact_duration_s", "area_fraction_upper", "max_c")
        )
        if material is not None and not material.strip():
            a.add("blocked" if engineering else "provisional", subject, "touch criterion has no named material",
                  refs=(f"{cp}/material",))
        if (duration is not None and duration <= 0) or (area is not None and not 0 < area <= 1):
            a.add("fail", subject, "invalid approved touch exposure bounds", refs=(f"{cp}/contact_duration_s", f"{cp}/area_fraction_upper"))
        sid = criterion.approval_source_id
        approval = _source(ctx, a, sid)
        ap = f"{cp}/approval_source_id"
        a.note(ap, "approval.json#/written_source_ids")
        if approval is None or approval.kind != "decision" or sid not in ctx.inputs.approval.written_source_ids:
            a.add("blocked" if engineering else "provisional", subject, "touch criterion has no written approval", refs=(ap,))
        elif targets is not None and maximum is not None and criterion.max_c.status in _STRONG:
            for target in targets:
                limits[target].append((maximum, f"{cp}/max_c"))
    for target in sorted(required - covered):
        a.add("blocked" if engineering else "provisional" if unresolved else "fail", (step.id, target),
              "no touch criterion covers target", refs=(f"{path}/touch_criteria_ids",))
    return limits


def _planned_design_load(ctx, a, *, engineering):
    plan = ctx.inputs.rules.protection
    ceiling = _planned(ctx, a, plan.continuous_design_a, f"{_PROTECTION}/continuous_design_a", plan.main_fuse_instance_id,
                       engineering=engineering)
    maximum = _planned(ctx, a, ctx.inputs.rules.limits.get("battery_continuous_max_a"), f"{_LIMITS}/battery_continuous_max_a",
                       plan.main_fuse_instance_id, engineering=engineering)
    if ceiling is not None:
        _upper(a, plan.main_fuse_instance_id, ceiling, min(7.0, maximum) if maximum is not None else 7.0, "A",
               "commissioning design current respects D-9", (f"{_PROTECTION}/continuous_design_a", f"{_LIMITS}/battery_continuous_max_a"))
    for iid in _roles(ctx, {"battery"}):
        inst = ctx.inputs.schedule.instances[iid]
        part = ctx.inputs.parts.get(inst.part_id.value)
        mans = [(key, r) for key, r in part.ratings.items() if r.purpose == "limit" and
                (r.quantity, r.applies_to) == ("operating_vdc", "output")] if part is not None else []
        if len(mans) != 1:
            a.add("blocked" if engineering else "provisional", iid, "battery voltage floor is unknown for design-load plan",
                  refs=(f"schedule.json#/instances/{_pointer(iid)}/part_id",))
            continue
        key, rating = mans[0]
        vp = f"parts.json#/parts/{_pointer(part.id)}/ratings/{_pointer(key)}/min"
        vin = _planned(ctx, a, rating.min, vp, iid, engineering=engineering)
        if ceiling is None or vin is None:
            continue
        for key, step in sorted(ctx.inputs.rules.thermal.steps.items()):
            conditions = step.conditions
            if conditions.load.value != "design" or conditions.load_w.value is None or conditions.efficiency.value is None:
                continue
            cp = f"{_PLAN}/{_pointer(key)}/conditions"
            _upper(a, key, conditions.load_w.value, vin * ceiling * conditions.efficiency.value, "W",
                   "planned output load within D-9 supply budget at minimum voltage",
                   (f"{cp}/load_w", f"{cp}/efficiency", vp, f"{_PROTECTION}/continuous_design_a"))


def commissioning_plan(ctx, a):
    _check_plan(ctx, a, engineering=False)


def _device_peak(ctx, a, target, step, values, peak, ref):
    iid, _, kind = target.rpartition(":")
    if kind not in {"local-air", "case"} or iid not in ctx.inputs.schedule.instances:
        return
    part, path = _part(ctx, a, iid)
    _identified(ctx, a, iid, part, path)
    rating, rp = _rating(a, iid, part, path, "temperature_c")
    if rating is None:
        return
    limit = _maker(ctx, a, rating.max, f"{rp}/max", (step.id, target))
    applicable = True
    for key, fact in sorted(rating.conditions.items()):
        cp = f"{rp}/conditions/{_pointer(key)}"
        condition = _maker(ctx, a, fact, cp, (step.id, target))
        ambient = values["ambient_c"]
        if key == "temperature_min_c":
            matches = ambient is not None and type(condition) in (int, float) and ambient >= condition
        elif key in {"test_ambient_c", "temperature_max_c"}:
            matches = ambient is not None and type(condition) in (int, float) and ambient <= condition
        elif key == "test_airflow_m_per_s":
            matches = condition == 0
        else:
            matches = False
        if not matches:
            applicable = False
            a.add("blocked", (step.id, target), "no applicable measured condition for device temperature limit", refs=(cp, ref))
    if applicable:
        _upper(a, (step.id, target), peak, limit, "°C", "peak against exact-device temperature limit", (ref, f"{rp}/max"))
        if rating.min is not None:
            minimum = _maker(ctx, a, rating.min, f"{rp}/min", (step.id, target))
            # A qualifying trace below the lower operating limit even at its peak cannot demonstrate operation.
            _lower(a, (step.id, target), peak, minimum, "°C", "peak below exact-device operating minimum", (ref, f"{rp}/min"))


def _thermal_reading(ctx, a, step, reading, rp, path, touch):
    values = {name: _measured(ctx, a, getattr(reading.conditions, name), f"{rp}/conditions/{name}", step.id)
              for name in _CONDITIONS if name != "efficiency"}
    efficiency = reading.conditions.efficiency
    measured_efficiency = reading.measured_efficiency
    values["efficiency"] = (_measured(ctx, a, efficiency, f"{rp}/conditions/efficiency", step.id)
                            if efficiency.value is not None else None)
    planned = step.conditions
    for key in ("solar", "fan", "load", "back_blocked", "still_air", "ambient_c", "load_w"):
        measured = values[key]
        expected = getattr(planned, key).value
        if measured is None or expected is None:
            continue
        covers = measured >= expected if key in {"ambient_c", "load_w"} else measured == expected
        if not covers:
            a.add("blocked", step.id, f"measured {key} does not cover planned condition {expected}",
                  refs=(f"{rp}/conditions/{key}", f"{path}/conditions/{key}"))
    abort = _measured(ctx, a, reading.aborted, f"{rp}/aborted", step.id)
    if abort is True:
        a.add("fail", step.id, "commissioning run aborted for safety", refs=(f"{rp}/aborted",))
    duration = _measured(ctx, a, reading.duration_s, f"{rp}/duration_s", step.id)
    minimum = step.duration_s.value if step.duration_s is not None else 0.0
    if step.kind == "legacy_10min":
        guard = ctx.inputs.rules.limits.get("wg_test_s")
        minimum = max(600.0, minimum or 0.0, guard.value or 0.0 if guard is not None else 0.0)
    if duration is not None and (duration <= 0 or minimum is not None and duration < minimum):
        a.add("blocked" if duration >= 0 else "fail", step.id, "measured run does not cover required duration",
              observed=duration, limit=minimum, unit="s", refs=(f"{rp}/duration_s", f"{path}/duration_s"))
    steady_run = step.kind in {"steady", "corrected_worst_case"}
    if steady_run:
        steady = _measured(ctx, a, reading.achieved_steady, f"{rp}/achieved_steady", step.id)
        if steady is False:
            a.add("blocked", step.id, "steady criterion was not achieved", refs=(f"{rp}/achieved_steady", f"{path}/steady_criterion"))
        window_path = f"{rp}/final_window_s"
        window = _measured(ctx, a, reading.final_window_s, window_path, step.id)
        if window is not None and (window < 1800.0 or duration is not None and window > duration):
            a.add("blocked", step.id, "A steady reading needs at least 1800 s in its final window, within the run",
                  observed=window, limit=1800.0, unit="s", refs=(window_path, f"{rp}/duration_s"))
    efficiency = (_measured(ctx, a, measured_efficiency, f"{rp}/measured_efficiency", step.id)
                  if step.kind == "measure_efficiency" or measured_efficiency.value is not None else None)
    reported = values["efficiency"]
    if reported is not None and not 0 < reported < 1 or (
        efficiency is not None and (not 0 < efficiency < 1 or reported not in (None, efficiency))
    ):
        a.add("blocked", step.id, "Measured efficiency is implausible or contradicts the recorded conditions",
              observed=efficiency, refs=(f"{rp}/measured_efficiency", f"{rp}/conditions/efficiency"))
    for target in sorted(set(step.target_limits) | set(touch) | set(reading.peaks_c)):
        tr = f"{rp}/peaks_c/{_pointer(target)}"
        subjects = (step.id, target)
        peak = _measured(ctx, a, reading.peaks_c.get(target), tr, subjects)
        ambient = values["ambient_c"]
        if peak is not None and ambient is not None and peak < ambient:
            a.add("blocked", subjects, "Measured peak is below the measured ambient temperature",
                  observed=peak, limit=ambient, unit="°C", refs=(tr, f"{rp}/conditions/ambient_c"))
            peak = None
        if steady_run:
            rise_path = f"{rp}/final_rise_c/{_pointer(target)}"
            rise = _measured(ctx, a, reading.final_rise_c.get(target), rise_path, subjects)
            if rise is not None:
                if not 0 <= rise <= 3.0:
                    a.add("fail" if rise < 0 else "blocked", subjects, "Final-window rise must be at most 3 K",
                          observed=rise, limit=3.0, unit="K", refs=(rise_path,))
                if peak is not None:
                    peak += max(0.0, rise)
        limit = step.target_limits.get(target)
        tp = f"{path}/target_limits/{_pointer(target)}"
        if limit is not None and limit.status in _STRONG:
            _upper(a, subjects, peak, limit.value, "°C", "commissioning peak against planned target", (tr, tp))
        if target.endswith(":case"):
            abort_limit = step.abort_case_c.value if step.abort_case_c.status in _STRONG else None
            _upper(a, subjects, peak, abort_limit, "°C", "commissioning case peak against safety abort threshold", (tr, f"{path}/abort_case_c"))
            owner = ctx.inputs.schedule.instances.get(target.rpartition(":")[0])
            if step.kind == "legacy_10min" and owner is not None and owner.role == "conv_24v":
                _upper(a, subjects, peak, 60.0, "°C", "H-21 measured case peak", (tr, f"{_LIMITS}/wg_case_limit_c"))
        for maximum, cp in touch.get(target, ()):
            _upper(a, subjects, peak, maximum, "°C", "commissioning peak against approved touch limit", (tr, cp))
        _device_peak(ctx, a, target, step, values, peak, tr)


def commissioning(ctx, a):
    touch = _check_plan(ctx, a, engineering=True)
    evidence = _bound(ctx, a)
    if evidence is None:
        return
    rows = defaultdict(list)
    steps = ctx.inputs.rules.thermal.steps
    root = f"{_EVIDENCE}/thermal_readings"
    for index, reading in enumerate(evidence.thermal_readings):
        rp = f"{root}/{index}"
        if reading.step_id not in steps:
            a.add("blocked", reading.step_id, "thermal reading does not identify a planned step", refs=(f"{rp}/step_id",))
        else:
            rows[reading.step_id].append((reading, rp))
    for sid, step in sorted(steps.items()):
        path = f"{_PLAN}/{_pointer(sid)}"
        if len(rows[sid]) != 1:
            a.add("blocked", sid, "thermal step requires one identified reading; missing or duplicate", refs=(root, path))
        for reading, rp in rows[sid]:
            _thermal_reading(ctx, a, step, reading, rp, path, touch.get(sid, {}))
    _measured_efficiency_budget(ctx, a, rows)


def _measured_efficiency_budget(ctx, a, rows):
    domain = _source_domain(ctx, a)
    design = [(f"{_PLAN}/{_pointer(sid)}/conditions/load_w", step.conditions.load_w)
              for sid, step in sorted(ctx.inputs.rules.thermal.steps.items()) if step.conditions.load.value == "design"]
    loads = [_qualified(ctx, a, fact, path, "design") for path, fact in design]
    ceiling = ctx.inputs.rules.protection.continuous_design_a
    guard_path = f"{_LIMITS}/battery_continuous_max_a"
    guard = _qualified(ctx, a, ctx.inputs.rules.limits.get("battery_continuous_max_a"), guard_path, "battery")
    limit = _qualified(ctx, a, ceiling, f"{_PROTECTION}/continuous_design_a", "battery")
    steps = ctx.inputs.rules.thermal.steps
    required = [sid for sid, step in steps.items() if step.kind == "measure_efficiency"]
    efficiencies = []
    for sid in sorted(required):
        if not rows.get(sid):
            a.add("blocked", sid, "Missing bound efficiency measurement", refs=(f"{_EVIDENCE}/thermal_readings",))
    for sid, measurements in sorted(rows.items()):
        step = steps.get(sid)
        if step is None:
            continue
        for reading, path in measurements:
            if sid not in required and (step.conditions.load.value != "design" or reading.measured_efficiency.value is None):
                continue
            ref = f"{path}/measured_efficiency"
            efficiency = _measured(ctx, a, reading.measured_efficiency, ref, sid)
            if efficiency is not None and not 0 < efficiency < 1:
                a.add("blocked", sid, "Measured efficiency is outside (0, 1)", observed=efficiency, refs=(ref,))
            elif efficiency is not None:
                if sid in required:
                    efficiencies.append((efficiency, ref))
                if domain is not None and domain[0] > 0 and loads and None not in loads and guard is not None:
                    _upper(a, (sid, ctx.inputs.rules.protection.main_fuse_instance_id),
                           max(loads) / (domain[0] * efficiency), min(7.0, guard, limit if limit is not None else 7.0),
                           "A", "Measured-efficiency design current at minimum battery voltage exceeds D-9",
                           (ref, guard_path, f"{_PROTECTION}/continuous_design_a", *(p for p, _ in design)))
    return domain, efficiencies


def _protection_records(ctx, a, evidence, kind):
    if evidence is None:
        return ()
    root = f"{_EVIDENCE}/protection_verifications"
    records = []
    for key, record in sorted(evidence.protection_verifications.items()):
        if record.kind != kind:
            continue
        rp = f"{root}/{_pointer(key)}"
        if record.id != key:
            a.add("fail", (key, record.id), "protection verification ID contradicts its key", refs=(rp,))
        source = _source(ctx, a, record.source_id, evidence=True)
        if source is None or source.kind != "measurement":
            a.add("blocked", key, "protection verification is not from a measurement source", refs=(f"{rp}/source_id",))
            continue
        qualified = _measured(ctx, a, record.qualified, f"{rp}/qualified", key)
        if qualified is False:
            a.add("blocked", key, "protection test did not qualify the claimed envelope", refs=(f"{rp}/qualified",))
        if qualified is True:
            records.append((record, rp))
    if not records:
        a.add("blocked", kind, "no matching measured protection verification", refs=(root,))
    return records


def _select_record(a, records, subjects, selector=None, *, only_case=True):
    matches = records if only_case else [r for r in records if r[0].id == selector]
    if len(matches) != 1:
        a.add("blocked", subjects, "missing or duplicate verification for this protection case",
              refs=(f"{_EVIDENCE}/protection_verifications", *(rp for _, rp in matches)))
    for record, rp in matches:
        yield record, rp


def _numbers(ctx, a, record, rp, keys):
    result = []
    for key in keys:
        path = f"{rp}/bounds/{_pointer(key)}"
        fact = record.bounds.get(key)
        v = _measured(ctx, a, fact, path, record.id)
        if v is not None and type(v) not in (float, int):
            a.add("fail", record.id, "protection bound is not numeric", refs=(path,))
            v = None
        result.append(v)
    return result


def _repeat_maker(a, record, rp, names, values, *catalogue_refs):
    for name, value in zip(names, values):
        if name in record.bounds and record.bounds[name].value != value:
            a.add("fail", record.id, "Evidence contradicts frozen catalogue maker boundary",
                  observed=record.bounds[name].value, limit=value, refs=(f"{rp}/bounds/{name}", *catalogue_refs))


def _protection_limit(ctx, a, iid, quantity, bound, conditions, *, scope="whole_part", allowed_sources=None):
    part, path = _hardware(ctx, a, iid)
    rating, rp = _rating(a, iid, part, path, quantity, scope)
    if rating is None:
        return (None,) * (1 + len(conditions)), rp
    values = [_maker(ctx, a, getattr(rating, bound), f"{rp}/{bound}", iid, allowed_sources=allowed_sources)]
    for key in conditions:
        ref = f"{rp}/conditions/{key}"
        value = _maker(ctx, a, rating.conditions.get(key), ref, iid, allowed_sources=allowed_sources)
        if value is not None and type(value) not in (float, int):
            a.add("fail", iid, "Maker protection condition must be numeric", refs=(ref,))
            value = None
        values.append(value)
    if set(rating.conditions) - set(conditions):
        a.add("blocked", iid, "Maker protection limit has additional unverified conditions", refs=(f"{rp}/conditions",))
    return values, rp


def _interval(a, subjects, ends, unit, refs, *, nonnegative=True):
    lo, hi = ends
    if lo is None or hi is None:
        return None
    if lo > hi or nonnegative and lo < 0:
        a.add("fail", subjects, "declared interval is reversed or outside its physical domain",
              unit=unit, refs=refs)
        return None
    return lo, hi


def _covers(a, subjects, bounds, required, unit, refs):
    if bounds is not None and required is not None:
        matches = bounds[0] <= required[0] and bounds[1] >= required[1]
        a.add("pass" if matches else "blocked", subjects,
              f"qualified domain {'covers' if matches else 'does not cover'} required {required[0]:g}–{required[1]:g} {unit}",
              observed=m.IntervalBound(*bounds), unit=unit, refs=refs)


def _current_cases(ctx, a, question):
    cases = [(key, case) for key, case in sorted(ctx.inputs.rules.current_cases.items()) if case.question == question]
    if not cases:
        a.add("blocked", question, f"no required {question} current case", refs=(_CASES,))
    return cases


def _hardware(ctx, a, iid, role=None):
    inst = ctx.inputs.schedule.instances.get(iid)
    if inst is not None and role is not None and inst.role != role:
        a.add("fail", iid, f"protection plan expects {role}, not {inst.role}", refs=(f"schedule.json#/instances/{_pointer(iid)}/role",))
        return None, f"schedule.json#/instances/{_pointer(iid)}"
    part, pp = _part(ctx, a, iid)
    _identified(ctx, a, iid, part, pp)
    return part, pp


def _source_domain(ctx, a):
    batteries = _roles(ctx, {"battery"})
    adapters = _roles(ctx, {"battery_adapter"})
    if len(batteries) != 1 or len(adapters) != 1:
        a.add("blocked", (*batteries, *adapters), "installed battery/adapter identity is incomplete or ambiguous",
              refs=("schedule.json#/instances",))
    for adapter in adapters:
        _hardware(ctx, a, adapter)
    if len(batteries) != 1:
        return None
    iid, = batteries
    part, pp = _hardware(ctx, a, iid)
    rating, rp = _rating(a, iid, part, pp, "operating_vdc", "output")
    if rating is None:
        return None
    limits = [_maker(ctx, a, getattr(rating, field), f"{rp}/{field}", iid) for field in ("min", "max")]
    return _interval(a, iid, limits, "V DC", (rp,))


def _case(ctx, a, key, case):
    cp = f"{_CASES}/{_pointer(key)}"
    if key != case.id or case.kind != "upstream_source":
        a.add("fail", (key, case.id), "current-case identity or kind contradicts its evidence question", refs=(cp,))
    limiters = _qualified(ctx, a, case.limiter_ids, f"{cp}/limiter_ids", key)
    if limiters == ():
        a.add("fail", key, "protection case has no nominated installed source", refs=(f"{cp}/limiter_ids",))
    for iid in sorted(set(limiters or ())):
        _hardware(ctx, a, iid)
    for cid, conductor in sorted(ctx.inputs.schedule.conductors.items()):
        if key in (conductor.current_case_ids.value or ()):
            a.add("fail", (key, cid), "fault or closing case is not a conductor ampacity case",
                  refs=(cp, f"schedule.json#/conductors/{_pointer(cid)}/current_case_ids"))
    domain = _qualified(ctx, a, case.voltage_range_vdc, f"{cp}/voltage_range_vdc", key)
    if domain is not None:
        domain = _interval(a, key, domain, "V DC", (f"{cp}/voltage_range_vdc",))
    bound = _qualified(ctx, a, case.bound_a, f"{cp}/bound_a", key)
    if bound is not None and bound < 0:
        a.add("fail", key, "case current bound is negative", observed=bound, unit="A", refs=(f"{cp}/bound_a",))
    for name, fact in sorted(case.conditions.items()):
        _qualified(ctx, a, fact, f"{cp}/conditions/{_pointer(name)}", key)
    if case.fault_estimate_a is not None:
        a.note(f"{cp}/fault_estimate_a", *case.fault_estimate_a.inputs)
    method = _qualified(ctx, a, case.method, f"{cp}/method", key)
    if method is not None and not method.strip():
        a.add("blocked", key, "current bound has no documented method", refs=(f"{cp}/method",))
    return cp, domain, bound


def _case_conditions(ctx, a, case, cp, record, rp, subjects):
    for name, fact in sorted(case.conditions.items()):
        rule = f"{cp}/conditions/{_pointer(name)}"
        value = fact.value
        if value is None:
            continue
        if type(value) in (int, float):
            observed, = _numbers(ctx, a, record, rp, (name,))
            if observed is not None and observed != value:
                a.add("blocked", subjects, f"verified current case does not match required {name}",
                      observed=observed, limit=value, refs=(rule, f"{rp}/bounds/{_pointer(name)}"))
        elif rule not in record.qualified.inputs:
            a.add("blocked", subjects, f"verification does not attest required {name} condition",
                  refs=(rule, f"{rp}/qualified"))


def _case_coverage(a, domains, source, question):
    if source is None:
        return
    covered = source[0]
    for lo, hi in sorted(domain for domain in domains if domain is not None):
        if lo <= covered:
            covered = max(covered, hi)
    if covered < source[1] or not domains:
        a.add("blocked", question, "declared current cases do not cover installed source voltage range",
              observed=m.IntervalBound(*source), unit="V DC", refs=(_CASES,))


def _characteristics(ctx, a, subjects):
    path = f"{_PROTECTION}/characteristic_source_ids"
    ids = _qualified(ctx, a, ctx.inputs.rules.protection.characteristic_source_ids, path, subjects)
    result = set()
    for sid in sorted(set(ids or ())):
        source = _source(ctx, a, sid)
        if source is None or source.kind not in _MAKER:
            a.add("blocked", subjects, f"characteristic source {sid} is not exact maker documentation", refs=(path,))
        else:
            result.add(sid)
    if not result:
        a.add("blocked", subjects, "exact maker characteristics are absent", refs=(path,))
    return result


# Verification.bounds stores named extrema, not isolated test points or typical curves.
_FAULT_MEASURED = ("prospective_a", "voltage_min_vdc", "voltage_max_vdc")
_CLOSING_MEASURED = ("peak_a", "duration_s", "voltage_min_vdc", "voltage_max_vdc")
_CLOSING_MAKER = ("make_a", "nuisance_trip_a", "envelope_duration_s", "envelope_vdc")
_SELECTIVITY_MEASURED = ("current_min_a", "current_max_a", "first_clear_max_s", "backup_operate_min_s")
_SELECTIVITY_MAKER = ("curve_current_min_a", "curve_current_max_a", "curve_first_clear_max_s", "curve_backup_operate_min_s")
_LOADING_MEASURED = ("continuous_a", "enforced_a", "temperature_min_c", "temperature_max_c", "battery_vdc", "load_w")
_LOADING_MAKER = ("holder_continuous_a", "holder_temperature_min_c", "holder_temperature_max_c")


def fault_duty(ctx, a):
    plan = ctx.inputs.rules.protection
    iid = plan.main_fuse_instance_id
    source = _source_domain(ctx, a)
    cases = _current_cases(ctx, a, "fault_duty")
    records = _protection_records(ctx, a, _bound(ctx, a), "fault_duty")
    domains = []
    for key, case in cases:
        cp, required, declared = _case(ctx, a, key, case)
        blocks = [owner for owner in case.limiter_ids.value or () if
                  electric._role(ctx.inputs, owner) == "branch_fuse_block"]
        owner = blocks[0] if len(blocks) == 1 else iid
        if blocks:
            branch_id = _qualified(ctx, a, case.conditions.get("branch_id"), f"{cp}/conditions/branch_id", key)
            branch = ctx.inputs.schedule.branches.get(branch_id)
            if len(blocks) != 1 or branch is None or branch.fuse_instance_id != owner:
                a.add("blocked", key, "Fault case does not identify its own installed branch fuse", refs=(cp,))
                continue
        if not blocks:
            domains.append(required)
        subjects = (owner, key)
        part, pp = _hardware(ctx, a, owner)
        scope = "per_circuit" if blocks else "whole_part"
        rating, ap = _rating(a, owner, part, pp, "interruption_a", scope)
        capacity = dc = None
        vp = pp
        if rating is not None:
            capacity = _maker(ctx, a, rating.max, f"{ap}/max", owner)
            dc = _maker(ctx, a, rating.conditions.get("vdc"), f"{ap}/conditions/vdc", owner)
            if set(rating.conditions) - {"vdc", "standard"}:
                a.add("blocked", owner, "Unverified additional condition on fuse interruption limit", refs=(ap,))
        if not blocks:
            voltage, vp = _rating(a, owner, part, pp, "interruption_vdc")
            vmax = _maker(ctx, a, voltage.max, f"{vp}/max", owner) if voltage is not None else None
            dc = min(dc, vmax) if dc is not None and vmax is not None else None
            if source is not None:
                _upper(a, owner, source[1], dc, "V DC", "Installed source voltage against fuse interruption condition", (ap, vp))
        if required is not None:
            _upper(a, subjects, required[1], dc, "V DC", "fault case exceeds fuse DC interruption condition",
                   (f"{cp}/voltage_range_vdc", f"{ap}/conditions/vdc", f"{vp}/max"))
        _upper(a, subjects, declared, capacity, "A", "declared prospective fault duty against exact fuse interruption capacity",
               (f"{cp}/bound_a", f"{ap}/max"))
        for record, rp in _select_record(a, records, subjects, key, only_case=len(cases) == 1):
            _case_conditions(ctx, a, case, cp, record, rp, subjects)
            prospective, lo, hi = _numbers(ctx, a, record, rp, _FAULT_MEASURED)
            measured_domain = _interval(a, subjects, (lo, hi), "V DC", (f"{rp}/bounds",))
            _covers(a, subjects, measured_domain, required, "V DC", (f"{rp}/bounds", f"{cp}/voltage_range_vdc"))
            if case.duration_s is not None:
                required_time = _qualified(ctx, a, case.duration_s, f"{cp}/duration_s", subjects)
                measured_time, = _numbers(ctx, a, record, rp, ("duration_s",))
                if required_time is not None and measured_time is not None and measured_time < required_time:
                    a.add("blocked", subjects, "fault measurement did not cover the declared duration",
                          observed=measured_time, limit=required_time, unit="s", refs=(f"{cp}/duration_s", f"{rp}/bounds/duration_s"))
            if prospective is not None and prospective <= 0:
                a.add("fail", subjects, "prospective installed-source fault bound must be positive",
                      observed=prospective, unit="A", refs=(f"{rp}/bounds/prospective_a",))
            _upper(a, subjects, prospective, declared, "A", "measured prospective fault duty against declared bound",
                   (f"{rp}/bounds/prospective_a", f"{cp}/bound_a"))
            _upper(a, subjects, prospective, capacity, "A", "measured prospective fault duty against exact fuse interruption capacity",
                   (f"{rp}/bounds/prospective_a", f"{ap}/max"))
    _case_coverage(a, domains, source, "fault_duty")


def closing_inrush(ctx, a):
    plan = ctx.inputs.rules.protection
    iid = plan.switch_instance_id
    _hardware(ctx, a, iid, "master_switch")
    source = _source_domain(ctx, a)
    makers = _characteristics(ctx, a, iid)
    (make, make_time, make_voltage), make_ref = _protection_limit(ctx, a, iid, "make_a", "max", ("duration_s", "vdc"),
                                                                allowed_sources=makers)
    (nuisance, trip_time, trip_voltage), trip_ref = _protection_limit(ctx, a, iid, "nuisance_trip_a", "max", ("duration_s", "vdc"),
                                                                     allowed_sources=makers)
    max_duration = min(make_time, trip_time) if None not in (make_time, trip_time) else None
    max_vdc = min(make_voltage, trip_voltage) if None not in (make_voltage, trip_voltage) else None
    selector = _qualified(ctx, a, plan.closing_waveform_bound_id, f"{_PROTECTION}/closing_waveform_bound_id", iid)
    cases = _current_cases(ctx, a, "closing_inrush")
    records = _protection_records(ctx, a, _bound(ctx, a), "closing_inrush")
    domains = []
    for key, case in cases:
        cp, required, declared = _case(ctx, a, key, case)
        domains.append(required)
        subjects = (iid, key)
        selected = key if len(cases) != 1 else selector
        for record, rp in _select_record(a, records, subjects, selected, only_case=len(cases) == 1):
            _case_conditions(ctx, a, case, cp, record, rp, subjects)
            applicable = {selector} & makers if selector != record.id else makers
            if not applicable:
                a.add("blocked", subjects, "closing waveform-bound selector does not identify the verification or maker envelope",
                      refs=(f"{_PROTECTION}/closing_waveform_bound_id", rp))
            peak, duration, lo, hi = _numbers(ctx, a, record, rp, _CLOSING_MEASURED)
            _repeat_maker(a, record, rp, _CLOSING_MAKER, (make, nuisance, max_duration, max_vdc), make_ref, trip_ref)
            domain = _interval(a, subjects, (lo, hi), "V DC", (f"{rp}/bounds",))
            _covers(a, subjects, domain, required, "V DC", (f"{rp}/bounds", f"{cp}/voltage_range_vdc"))
            if peak is not None and peak < 0 or duration is not None and duration <= 0:
                a.add("fail", subjects, "closing waveform has an invalid peak or duration", refs=(f"{rp}/bounds",))
            if any(value is not None and value <= 0 for value in (make, nuisance, max_duration, max_vdc)):
                a.add("fail", subjects, "maker closing boundary is not positive", refs=(f"{rp}/bounds",))
            if case.duration_s is not None:
                case_duration = _qualified(ctx, a, case.duration_s, f"{cp}/duration_s", subjects)
                _upper(a, subjects, duration, case_duration, "s", "closing duration against declared case bound",
                       (f"{rp}/bounds/duration_s", f"{cp}/duration_s"))
            _upper(a, subjects, peak, declared, "A", "measured closing peak against declared case bound",
                   (f"{rp}/bounds/peak_a", f"{cp}/bound_a"))
            _upper(a, subjects, duration, max_duration, "s", "closing duration against exact maker envelope",
                   (f"{rp}/bounds/duration_s", f"{make_ref}/conditions/duration_s", f"{trip_ref}/conditions/duration_s"))
            if required is not None:
                _upper(a, subjects, required[1], max_vdc, "V DC", "closing supply voltage against exact maker envelope",
                       (f"{cp}/voltage_range_vdc", f"{make_ref}/conditions/vdc", f"{trip_ref}/conditions/vdc"))
            for name, limit, ref in (("make_a", make, make_ref), ("nuisance_trip_a", nuisance, trip_ref)):
                _upper(a, subjects, peak, limit, "A", f"closing peak against exact maker {name} boundary",
                       (f"{rp}/bounds/peak_a", f"{ref}/max"))
    _case_coverage(a, domains, source, "closing_inrush")


def _order(a, subjects, clear, operate, refs):
    for value in (clear, operate):
        if value is not None and value <= 0:
            a.add("fail", subjects, "selectivity timing envelope is not positive", observed=value, unit="s", refs=refs)
    if clear is not None and operate is not None:
        a.add("pass" if clear < operate else "fail", subjects,
              "first device's latest clearing must precede backup's earliest operation throughout the range",
              observed=clear, limit=operate, unit="s", refs=refs)


def selectivity(ctx, a):
    plan = ctx.inputs.rules.protection
    order = _qualified(ctx, a, plan.selectivity_order, f"{_PROTECTION}/selectivity_order", plan.main_fuse_instance_id)
    subjects = order if order is not None else (plan.main_fuse_instance_id,)
    if order is not None:
        if order[0] == order[1]:
            a.add("fail", order[0], "protection device cannot coordinate with itself", refs=(f"{_PROTECTION}/selectivity_order",))
        for iid in sorted(set(order)):
            _hardware(ctx, a, iid)
    makers = _characteristics(ctx, a, subjects)
    sp, fp = f"{_PROTECTION}/selective_current_range_a", f"{_PROTECTION}/fault_range_a"
    domain = _qualified(ctx, a, plan.selective_current_range_a, sp, subjects)
    fault = _qualified(ctx, a, plan.fault_range_a, fp, subjects)
    if domain is not None:
        domain = _interval(a, subjects, domain, "A", (sp,))
    if fault is not None:
        fault = _interval(a, subjects, fault, "A", (fp,))
    _covers(a, subjects, domain, fault, "A", (sp, fp))
    bound = _bound(ctx, a)
    records = _protection_records(ctx, a, bound, "selectivity")
    current = fault[1] if fault is not None else 0.0
    main_cases = [(key, case) for key, case in _current_cases(ctx, a, "fault_duty")
                  if not any(electric._role(ctx.inputs, owner) == "branch_fuse_block" for owner in case.limiter_ids.value or ())]
    faults = _protection_records(ctx, a, bound, "fault_duty")
    for key, case in main_cases:
        cp = f"{_CASES}/{_pointer(key)}"
        declared = _qualified(ctx, a, case.bound_a, f"{cp}/bound_a", key)
        if declared is not None:
            current = max(current, declared)
        for record, rp in _select_record(a, faults, subjects, key, only_case=len(main_cases) == 1 and len(faults) == 1):
            measured, = _numbers(ctx, a, record, rp, ("prospective_a",))
            if measured is not None:
                current = max(current, measured)
    if domain is not None:
        _upper(a, subjects, current, domain[1], "A", "Selectivity range is short of prospective fault current", (sp, fp, _CASES))
    clear = lo = hi = operate = lo2 = hi2 = None
    clear_ref = operate_ref = f"{_PROTECTION}/selectivity_order"
    if order is not None:
        (clear, lo, hi), clear_ref = _protection_limit(ctx, a, order[0], "clear_time_s", "max",
                                                      ("current_min_a", "current_max_a"), allowed_sources=makers)
        (operate, lo2, hi2), operate_ref = _protection_limit(ctx, a, order[1], "operate_time_s", "min",
                                                            ("current_min_a", "current_max_a"), allowed_sources=makers)
    lo = max(lo, lo2) if None not in (lo, lo2) else None
    hi = min(hi, hi2) if None not in (hi, hi2) else None
    exact = (lo, hi, clear, operate)
    for record, rp in _select_record(a, records, subjects):
        measured = _numbers(ctx, a, record, rp, _SELECTIVITY_MEASURED)
        _repeat_maker(a, record, rp, _SELECTIVITY_MAKER, exact, clear_ref, operate_ref)
        measured_refs = tuple(f"{rp}/bounds/{key}" for key in _SELECTIVITY_MEASURED)
        exact_domain_refs = tuple(f"{ref}/conditions/{key}" for ref in (clear_ref, operate_ref)
                                  for key in ("current_min_a", "current_max_a"))
        for bounds, domain_refs, order_refs in (
            (measured, measured_refs[:2], measured_refs[2:]),
            (exact, exact_domain_refs, (f"{clear_ref}/max", f"{operate_ref}/min")),
        ):
            _covers(a, subjects, _interval(a, subjects, bounds[:2], "A", domain_refs), domain, "A", (*domain_refs, sp))
            _upper(a, subjects, current, bounds[1], "A", "Selectivity proof does not reach prospective fault current", (*domain_refs, sp))
            _order(a, subjects, *bounds[2:], order_refs)
        _upper(a, subjects, measured[2], exact[2], "s", "measured first-device clearing against exact maker envelope",
               (f"{rp}/bounds/first_clear_max_s", f"{clear_ref}/max"))
        _lower(a, subjects, measured[3], exact[3], "s", "measured backup operation against exact maker envelope",
               (f"{rp}/bounds/backup_operate_min_s", f"{operate_ref}/min"))


def main_fuse_loading(ctx, a):
    plan = ctx.inputs.rules.protection
    iid, hid = plan.main_fuse_instance_id, plan.main_holder_instance_id
    subjects = (iid, hid)
    fuse, pp = _hardware(ctx, a, iid, "main_fuse")
    holder, hp = _hardware(ctx, a, hid, "main_fuse_holder")
    rating, rp = _rating(a, iid, fuse, pp, "current_a")
    hrating, hrp = _rating(a, hid, holder, hp, "current_a")
    nameplate = _maker(ctx, a, rating.max, f"{rp}/max", iid) if rating is not None else None
    holder_rated = _maker(ctx, a, hrating.max, f"{hrp}/max", hid) if hrating is not None else None
    gp, dp = f"{_LIMITS}/battery_continuous_max_a", f"{_PROTECTION}/continuous_design_a"
    ceiling = _qualified(ctx, a, ctx.inputs.rules.limits.get("battery_continuous_max_a"), gp, subjects)
    design = _qualified(ctx, a, plan.continuous_design_a, dp, subjects)
    if ceiling is not None:
        _upper(a, subjects, ceiling, 7.0, "A", "battery continuous ceiling against D-9 guard", (gp,))
    guard = min(7.0, ceiling) if ceiling is not None else 7.0
    _upper(a, subjects, design, guard, "A", "continuous design current against D-9 guard", (dp, gp))
    if nameplate is not None and nameplate != 10.0:
        a.add("fail", iid, "D-8 requires the exact 10 A fuse element", observed=nameplate, limit=10.0, unit="A", refs=(f"{rp}/max",))
    makers = _characteristics(ctx, a, subjects)
    factors = []
    for name in ("fuse_continuous_fraction", "temperature_loading_factor"):
        path = f"{_PROTECTION}/{name}"
        value = _maker(ctx, a, getattr(plan, name), path, subjects, allowed_sources=makers)
        if value is not None and not 0 < value <= 1:
            a.add("fail", iid, "manufacturer fuse loading factor is outside (0, 1]", observed=value, refs=(path,))
            value = None
        factors.append(value)
    loading = None
    if nameplate is not None and None not in factors:
        basis = plan.fuse_continuous_fraction
        temperature = plan.temperature_loading_factor
        if basis == temperature and factors[0] != 1.0:
            a.add("blocked", iid, "one manufacturer factor is duplicated; independent temperature derating is unproven",
                  refs=(f"{_PROTECTION}/fuse_continuous_fraction", f"{_PROTECTION}/temperature_loading_factor"))
        else:
            loading = nameplate * factors[0] * factors[1]
    ta = f"{_PROTECTION}/fuse_temperature_range_c"
    temp = _maker(ctx, a, plan.fuse_temperature_range_c, ta, iid, allowed_sources=makers)
    if temp is not None:
        temp = _interval(a, iid, temp, "°C", (ta,), nonnegative=False)
    (limit, hmin, hmax), hpath = _protection_limit(ctx, a, hid, "holder_continuous_a", "max",
                                                  ("temperature_min_c", "temperature_max_c"), allowed_sources=makers)
    bound = _bound(ctx, a)
    records = _protection_records(ctx, a, bound, "fuse_loading")
    domain, efficiencies = None, ()
    if bound is not None:
        rows = defaultdict(list)
        for n, reading in enumerate(bound.thermal_readings):
            rows[reading.step_id].append((reading, f"{_EVIDENCE}/thermal_readings/{n}"))
        domain, efficiencies = _measured_efficiency_budget(ctx, a, rows)
    for record, path in _select_record(a, records, subjects):
        cont, enforce, lo, hi, voltage, load = _numbers(ctx, a, record, path, _LOADING_MEASURED)
        _repeat_maker(a, record, path, _LOADING_MAKER, (limit, hmin, hmax), hpath)
        _loading_limiter(ctx, a, record, path, enforce, voltage, load, lo, hi)
        if domain is not None and voltage is not None and not 0.98 * domain[0] <= voltage <= 1.02 * domain[0]:
            a.add("blocked", record.id, "Loading test was not within 2% of minimum battery voltage",
                  observed=voltage, limit=domain[0], unit="V DC", refs=(f"{path}/bounds/battery_vdc",))
        if cont is not None and voltage is not None and voltage > 0 and load is not None and load > 0 and efficiencies:
            expected = [(load / (efficiency * voltage), ref) for efficiency, ref in efficiencies]
            amps, efficiency_ref = min(expected, key=lambda pair: abs(cont / pair[0] - 1.0))
            if abs(cont - amps) > 0.2 * amps:
                a.add("blocked", record.id, "Measured battery current is implausible for the test load, efficiency and voltage",
                      observed=cont, limit=amps, unit="A", refs=(f"{path}/bounds/continuous_a", f"{path}/bounds/load_w",
                                                                f"{path}/bounds/battery_vdc", efficiency_ref))
        measured = _interval(a, subjects, (lo, hi), "°C", (f"{path}/bounds",), nonnegative=False)
        allowed = _interval(a, subjects, (hmin, hmax), "°C", (f"{path}/bounds",), nonnegative=False)
        _covers(a, iid, temp, measured, "°C", (ta, f"{path}/bounds/temperature_min_c", f"{path}/bounds/temperature_max_c"))
        _covers(a, hid, allowed, measured, "°C", (f"{path}/bounds",))
        if limit is not None and limit <= 0:
            a.add("fail", hid, "documented holder continuous limit is not positive", refs=(f"{hpath}/max",))
        for name, current in (("continuous_a", cont), ("enforced_a", enforce)):
            cp = f"{path}/bounds/{name}"
            if current is not None and current <= 0:
                a.add("fail" if current < 0 else "blocked", subjects,
                      "reading does not demonstrate a positive loaded-current regime", observed=current, unit="A", refs=(cp,))
            _upper(a, subjects, current, guard, "A", f"{name} against D-9 battery guard", (cp, gp))
            _upper(a, subjects, current, design, "A", f"{name} against declared continuous design ceiling", (cp, dp))
            if measured is not None and temp is not None:
                _upper(a, iid, current, loading, "A", f"{name} against manufacturer fuse loading limit",
                       (cp, f"{rp}/max", ta, f"{_PROTECTION}/fuse_continuous_fraction", f"{_PROTECTION}/temperature_loading_factor"))
            if measured is not None and allowed is not None:
                _upper(a, hid, current, limit, "A", f"{name} against manufacturer holder continuous limit",
                       (cp, f"{hpath}/max"))
            _upper(a, hid, current, holder_rated, "A", f"{name} against holder nameplate current", (cp, f"{hrp}/max"))
        _upper(a, subjects, cont, enforce, "A", "continuous current contradicts measured enforcement bound",
               (f"{path}/bounds/continuous_a", f"{path}/bounds/enforced_a"))


def _loading_limiter(ctx, a, record, path, enforced, voltage, load, cold, hot):
    inputs, iid = ctx.inputs, record.limiter_id
    ref = f"{path}/limiter_id"
    if iid is None:
        a.add("blocked", record.id, "Measured current alone does not identify an enforcement limiter", refs=(ref,))
        return
    grid = electric._Grid(inputs)
    battery, edges = grid.upstream("hv_plus")
    candidates = {battery: None, **{edge.owner: edge.line for edge in edges if edge.kind in ("lvd", "switch")}}
    if iid not in candidates:
        a.add("blocked", (record.id, iid), "Limiter is not on the battery supply trace", refs=(ref,))
        return
    limiters = [(cap, domain, rp) for cap, domain, rp in electric._qualified_limits(grid, iid, a, supply_node=candidates[iid])
                if any(case.question == "continuous_enforced" and case.limiter_ids.value == (iid,)
                       and case.bound_a.value == cap and case.voltage_range_vdc.value == domain
                       for case in inputs.rules.current_cases.values())]
    if not limiters:
        a.add("blocked", (record.id, iid), "Limiter has no qualified enforced case", refs=(ref, _CASES))
        return
    cap, domain, rp = min(limiters)
    _upper(a, (record.id, iid), enforced, cap, "A", "Measured enforcement above the documented limiter",
           (f"{path}/bounds/enforced_a", f"{rp}/max"))
    for rating, _, rpath, _ in electric._limiter_specs(grid, iid, supply_node=candidates[iid]):
        if rpath != rp:
            continue
        minimum = _qualified(ctx, a, rating.min, f"{rp}/min", iid)
        if enforced is not None and minimum is not None and enforced < minimum:
            a.add("blocked", (record.id, iid), "Measured enforcement below the documented limiter minimum",
                  observed=enforced, limit=minimum, unit="A", refs=(f"{path}/bounds/enforced_a", f"{rp}/min"))
        vmin, vmax, low, high, _regime = electric._qualifiers(rating)
        if voltage is not None and not vmin <= voltage <= vmax:
            a.add("blocked", (record.id, iid), "Enforcement voltage is outside the limiter's documented range",
                  observed=voltage, unit="V DC", refs=(f"{path}/bounds/battery_vdc", rp))
        if cold is not None and hot is not None and not low <= cold <= hot <= high:
            a.add("blocked", (record.id, iid), "Enforcement temperature is outside the limiter's qualified case",
                  refs=(f"{path}/bounds/temperature_min_c", f"{path}/bounds/temperature_max_c", rp))
    loads = [step.conditions.load_w for step in inputs.rules.thermal.steps.values() if step.conditions.load.value == "design"]
    if load is not None and (not loads or any(f.value is None or load < f.value for f in loads)):
        a.add("blocked", (record.id, iid), "Enforcement measurement did not exercise the design load",
              observed=load, unit="W", refs=(f"{path}/bounds/load_w", _PLAN))


_FIT = f"{_EVIDENCE}/fit_readings"
_HANDOFF = (("hand_off_position", "position_mm"), ("hand_off_envelope", "envelope_mm"),
            ("external_cable_length", "cable_length_mm"), ("external_cable_od", "cable_od_mm"))


def _fit_reading(ctx, a, rows, kind, target, state, expected_type):
    key = (kind, target, state)
    entries = rows.pop(key, ())
    if len(entries) != 1:
        a.add("blocked", target, f"{kind} requires one measurement in {state}; missing or duplicate",
              refs=(_FIT, *(path for _, path in entries)))
    value = None
    ref = _FIT
    for reading, path in entries:
        current = _measured(ctx, a, reading.value, path, target)
        if current is None:
            continue
        if type(current) not in expected_type or isinstance(current, tuple) and (
            len(current) != 3 or any(type(x) not in (int, float) for x in current)
        ):
            a.add("fail", target, f"{kind} measurement has the wrong shape", refs=(path,))
            continue
        if (isinstance(current, tuple) and kind != "hand_off_position" and min(current) <= 0 or
            type(current) in (int, float) and (current < 0 or current == 0 and kind != "loop_payout")):
            a.add("fail", target, f"{kind} measurement is outside its physical domain", refs=(path,))
        if value is not None and value != current:
            a.add("fail", target, f"contradictory {kind} measurements for {state}", refs=(ref, path))
        value, ref = current, path
    return value, ref


def _same(a, target, observed, modelled, message, refs):
    if observed is None or modelled is None:
        return
    if type(observed) in (float, int):
        a.add("pass" if observed == modelled else "fail", target, message, observed=observed,
              limit=modelled, unit="mm", refs=refs)
    elif isinstance(observed, tuple) and len(observed) == 3 and all(type(x) in (int, float) for x in observed):
        a.add("pass" if observed == modelled else "fail", target, message, observed=dist(observed, modelled),
              limit=0.0, unit="mm", refs=refs)
    else:
        a.add("pass" if observed == modelled else "fail", target, message, refs=refs)


def _shape_values(ctx, a, solid, path, target, *, observed):
    if solid is None:
        a.add("blocked", target, "actual worn obstacle envelope is unknown", refs=(path,))
        return None
    names = ({
        m.BoxFacts: ("lo_mm", "hi_mm"),
        m.CylinderFacts: ("a_mm", "b_mm", "radius_mm"),
        m.ConvexFacts: ("vertices_mm",),
    })[type(solid)]
    read = _measured if observed else _qualified
    fields = tuple(read(ctx, a, getattr(solid, name), f"{path}/{name}", target) for name in names)
    if None in fields:
        return None
    if isinstance(solid, m.BoxFacts):
        valid = all(lo < hi for lo, hi in zip(*fields))
    elif isinstance(solid, m.CylinderFacts):
        valid = fields[0] != fields[1] and fields[2] > 0
    else:
        valid = len(fields[0]) >= 4 and bool(solid.faces)
        fields = (*fields, solid.faces)
    if not valid:
        a.add("fail", target, "worn obstacle measurement has no valid solid extent", refs=(path,))
    return (solid.tag, *fields)


def _scene_ready(ctx, a, collection, key):
    where = f"/{collection}/{_pointer(key)}"
    if ctx.scene is not None:
        fact = ctx.scene.provenance.get(where)
        if fact is not None:
            a.note(*fact.fact_refs)
            if key in getattr(ctx.scene, collection) and fact.status in _STRONG:
                return getattr(ctx.scene, collection)[key]
    a.add("blocked", key, f"bound fit has no qualified resolved {collection} geometry", refs=(f"scene#{where}",))
    return None


def _fit_handoffs(ctx, a, rows, state):
    root = "parts.json#/enclosure/hand_offs"
    handoffs = ctx.inputs.enclosure.hand_offs
    for iid in _roles(ctx, {"battery_adapter", "strap_button"}):
        if iid not in handoffs:
            a.add("blocked", iid, "required actual hand-off record is missing", refs=(f"{root}/{_pointer(iid)}",))
    for iid, handoff in sorted(handoffs.items()):
        hp = f"{root}/{_pointer(iid)}"
        for kind, name in _HANDOFF:
            path = f"{hp}/{name}"
            source = _qualified(ctx, a, getattr(handoff, name), path, iid,
                                statuses={"measured", "datasheet"} if name == "envelope_mm" else {"measured"})
            reading, rp = _fit_reading(ctx, a, rows, kind, iid, state,
                                       (tuple,) if kind in ("hand_off_position", "hand_off_envelope") else (float, int))
            _same(a, iid, reading, source, f"{kind} agrees with frozen installed hand-off geometry", (rp, path))
            if reading is not None and source is not None and name in {"position_mm", "envelope_mm"}:
                _scene_ready(ctx, a, "frames" if name == "position_mm" else "solids",
                             iid if name == "position_mm" else f"{iid}:hand-off-envelope")


def _fit_penetrations(ctx, a, rows, state):
    walls = {wall.mount_id: (key, wall) for key, wall in ctx.inputs.enclosure.walls.items()}
    roles = {"gland_mast", "gland_leg", "gland_key", "gland_bat", "usb_passthrough", "breather", "master_switch"}
    pens = ctx.inputs.rules.penetrations
    root = "rules.json#/penetrations"
    for iid in _roles(ctx, roles):
        if iid not in pens:
            a.add("blocked", iid, "required actual penetration record is missing", refs=(f"{root}/{_pointer(iid)}",))
    for iid, pen in sorted(pens.items()):
        path = f"{root}/{_pointer(iid)}"
        dim, rp = _fit_reading(ctx, a, rows, "installed_interior", iid, state, (tuple,))
        field = f"{path}/installed_interior_mm"
        source = _qualified(ctx, a, pen.installed_interior_mm, field, iid, statuses={"measured", "datasheet"})
        _same(a, iid, dim, source, "measured installed nut, seal and relief envelope agrees with frozen geometry", (rp, field))
        if dim is not None and source is not None:
            _scene_ready(ctx, a, "solids", f"{iid}:installed-interior")
        fits, fp = _fit_reading(ctx, a, rows, "panel_fit", iid, state, (bool,))
        if fits is False:
            a.add("fail", iid, "measurement reports that the fitting does not fit the panel", refs=(fp, path))
        if fits is not True:
            continue
        pose = ctx.layout.placement.poses.get(iid)
        wp = f"layout.json#/placement/poses/{_pointer(iid)}/mount_id"
        if pose is None or pose.mount_id not in walls:
            a.add("blocked", iid, "no actual wall chosen for measured panel fit", refs=(wp, fp))
            continue
        wall_id, wall = walls[pose.mount_id]
        tp = f"parts.json#/enclosure/walls/{_pointer(wall_id)}/thickness_mm"
        ap = f"{path}/wall_thickness_mm"
        thickness = _qualified(ctx, a, wall.thickness_mm, tp, iid, statuses={"measured"})
        accepted = _qualified(ctx, a, pen.wall_thickness_mm, ap, iid)
        if accepted is not None and thickness is not None:
            contains = accepted[0] <= thickness[0] <= thickness[1] <= accepted[1]
            a.add("pass" if contains else "fail", (iid, wall_id),
                  "measured panel thickness against accepted fitting range",
                  observed=m.IntervalBound(*thickness), unit="mm", refs=(fp, ap, tp, wp))


def _extents(volume, direction, *, inflated=False):
    dot = lambda x, y: sum(a * b for a, b in zip(x, y))
    axis = tuple(dot(direction, col) for col in volume.frame.basis)
    origin = dot(direction, volume.frame.origin_mm)
    solid = volume.solid
    if isinstance(solid, m.Box):
        limits = [sorted((p * lo, p * hi)) for p, lo, hi in zip(axis, solid.lo_mm, solid.hi_mm)]
        lo, hi = (sum(end) for end in zip(*limits))
    elif isinstance(solid, m.Cylinder):
        centre_lo, centre_hi = sorted((dot(axis, solid.a_mm), dot(axis, solid.b_mm)))
        cyl = tuple(b - a for a, b in zip(solid.a_mm, solid.b_mm))
        axial = dot(axis, cyl) / dist(solid.a_mm, solid.b_mm)
        radial = solid.radius_mm * sqrt(max(0.0, dot(axis, axis) - axial * axial))
        lo, hi = centre_lo - radial, centre_hi + radial
    else:
        projections = [dot(axis, point) for point in solid.vertices_mm]
        lo, hi = min(projections), max(projections)
    pad = dot(tuple(abs(x) for x in axis), volume.inflate_mm) if inflated else 0.0
    return origin + lo - pad, origin + hi + pad


def _fit_dt(ctx, a, rows, state):
    assemblies = ctx.inputs.schedule.dt_assemblies
    poses = ctx.layout.placement.poses
    instances = ctx.inputs.schedule.instances
    peers = defaultdict(set)
    for key, assembly in sorted(assemblies.items()):
        iid = assembly.housing_instance_id
        inst = instances.get(iid)
        pose = poses.get(iid)
        if inst is None or pose is None or inst.role not in {"dt6_harness", "dt8_harness"}:
            continue
        mate = pose.mount_id.partition(":")[0]
        expected = inst.role.replace("_harness", "_box")
        if mate in instances and instances[mate].role == expected:
            peers[iid].add(mate)
            peers[mate].add(iid)
    expected = set(_roles(ctx, {"dt6_harness", "dt8_harness", "dt6_box", "dt8_box"}))
    for iid in sorted(expected - {assembly.housing_instance_id for assembly in assemblies.values()}):
        a.add("blocked", iid, "DT housing does not have an assembly record", refs=("schedule.json#/dt_assemblies",))
    for key, assembly in sorted(assemblies.items()):
        iid = assembly.housing_instance_id
        observed, rp = _fit_reading(ctx, a, rows, "dt_mated_length", key, state, (float, int))
        if observed is None:
            continue
        dp = f"schedule.json#/dt_assemblies/{_pointer(key)}"
        if ctx.scene is None or len(peers[iid]) != 1:
            a.add("blocked", key, "DT mated geometry is unresolved or ambiguous", refs=(dp, rp))
            continue
        mate, = peers[iid]
        pair = {iid, mate}
        axes = [term.outward_axis for ref, term in ctx.scene.terminals.items() if ref.instance_id in pair]
        if not axes or any(not isclose(abs(sum(x*y for x, y in zip(axes[0], other))), 1.0, rel_tol=0.0, abs_tol=1e-9)
                           for other in axes[1:]):
            a.add("blocked", (key, mate), "DT halves have no common resolved longitudinal axis", refs=(dp, rp))
            continue
        geometry_refs = [rp, dp, *(f"layout.json#/placement/poses/{_pointer(item)}/mount_id" for item in sorted(pair))]
        extents = []
        nominal = []
        complete = True
        for owner in sorted(pair):
            bodies = [volume for _, volume in sorted(ctx.scene.solids.items()) if volume.owner == owner and volume.kind == "body"]
            if not bodies:
                complete = False
                a.add("blocked", owner, "DT housing body is not resolved", refs=(dp, rp))
            for body in bodies:
                if _scene_ready(ctx, a, "solids", body.key) is None:
                    complete = False
                    continue
                extents.append(_extents(body, axes[0], inflated=True))
                nominal.append(_extents(body, axes[0]))
                geometry_refs.extend(body.fact_refs)
        if complete and nominal:
            length = max(hi for _, hi in nominal) - min(lo for lo, _ in nominal)
            maximum = max(hi for _, hi in extents) - min(lo for lo, _ in extents)
            minimum = max(0.0, 2 * length - maximum)
            observed_span = observed if not isclose(observed, length, rel_tol=0.0, abs_tol=1e-7) else length
            a.add("pass" if minimum <= observed_span <= maximum else "fail", (key, mate),
                  f"measured DT mated length against mounted envelope {minimum:g}–{maximum:g} mm",
                  observed=observed, limit=maximum if observed > maximum else minimum, unit="mm", refs=tuple(geometry_refs))


def _fit_services(ctx, a, rows):
    handoffs = ctx.inputs.enclosure.hand_offs
    released = set()
    schedule = ctx.inputs.schedule
    usb_landings = set()
    for conductor in schedule.conductors.values():
        if conductor.role.value != "usb":
            continue
        landings = tuple(schedule.landings.get(key) for key in (conductor.a_landing_id, conductor.b_landing_id))
        if not any(l is not None and l.instance_id in schedule.instances and
                   schedule.instances[l.instance_id].role == "usb_passthrough" for l in landings):
            continue
        for landing in landings:
            if landing is not None:
                selected = ctx.layout.placement.assignments.get(landing.id)
                choices = (selected,) if selected is not None else landing.choices.value or ()
                usb_landings.update((landing.instance_id, choice.terminal_id) for choice in choices)
    for iid in sorted(ctx.inputs.schedule.instances):
        part, pp = _part(ctx, a, iid)
        if part is None:
            continue
        for index, hole in enumerate(part.holes):
            path = f"{pp}/holes/{index}"
            for field in ("centre_mm", "diameter_mm"):
                _qualified(ctx, a, getattr(hole, field), f"{path}/{field}", (iid, hole.id))
        for index, service in enumerate(part.services):
            key = f"{iid}:{service.id}"
            path = f"{pp}/services/{index}/min_travel_mm"
            fact = service.min_travel_mm
            release = service.kind == "battery_release"
            if release:
                released.add(iid)
                handoff = handoffs.get(iid)
                fact = handoff.release_travel_mm if handoff is not None else None
                path = f"parts.json#/enclosure/hand_offs/{_pointer(iid)}/release_travel_mm"
            if fact is None and not release:
                continue
            observed, rp = _fit_reading(ctx, a, rows, "service_travel", key, service.state, (int, float))
            if release:
                actual = _qualified(ctx, a, fact, path, key, statuses={"measured"})
                _same(a, key, observed, actual, "measured latch travel agrees with frozen hand-off installation", (rp, path))
            elif fact.value is None:
                a.add("blocked", key, "actual service demand is unresolved", refs=(path,))
            else:
                a.note(path, *fact.inputs)
                _lower(a, key, observed, fact.value, "mm", "measured travel against declared service demand", (rp, path))
            if observed is None:
                continue
            resolved = ctx.scene.services.get(key) if ctx.scene is not None else None
            if resolved is None:
                a.add("blocked", key, "measured travel has no resolved mounted service geometry", refs=(path, rp))
                continue
            if resolved.motion_id is not None:
                motion = _scene_ready(ctx, a, "motions", resolved.motion_id)
                if motion is not None and motion.kind == "translate":
                    _same(a, key, observed, motion.travel_mm, "measured travel against modelled swept stroke",
                          (rp, *motion.fact_refs))
                    if motion.travel_mm is None:
                        a.add("blocked", key, "modelled translation has no verified stroke", refs=(rp, *motion.fact_refs))
            elif not resolved.reserve_ids:
                a.add("blocked", key, "measured service travel has no declared reserve or motion", refs=(path, rp))
            if resolved.axis is None or resolved.axis.value is None:
                if resolved.motion_id is None:
                    a.add("blocked", key, "service travel has no resolved axis", refs=(path, rp))
                continue
            extent = []
            refs = [rp, path]
            for reserve in resolved.reserve_ids:
                volume = _scene_ready(ctx, a, "solids", reserve)
                if volume is not None:
                    extent.append(_extents(volume, resolved.axis.value))
                    refs.extend(volume.fact_refs)
            if extent:
                available = max(hi for _, hi in extent) - min(lo for lo, _ in extent)
                _upper(a, key, observed, available, "mm", "measured travel against resolved service reserve extent", tuple(refs))
        for terminal, lead in sorted(part.lead_specs.items()):
            if (iid, terminal) in usb_landings or schedule.instances[iid].role == "usb_passthrough":
                path = f"{pp}/lead_specs/{_pointer(terminal)}"
                for field in ("available_mm", "trim_policy"):
                    _qualified(ctx, a, getattr(lead, field), f"{path}/{field}", (iid, terminal))
    for iid in sorted(set(_roles(ctx, {"battery_adapter"})) - released):
        a.add("blocked", iid, "battery-release service travel record is missing", refs=("schedule.json#/instances",))


def _loop_chord(route, interval):
    if not (0 <= interval.span_index < len(route.spans) and 0 <= interval.s0_mm < interval.s1_mm):
        return None
    start_point = None
    station = 0.0
    for piece in route.spans[interval.span_index].pieces:
        step = geometry.length(piece)
        end = station + step
        if step > 0:
            if start_point is None and interval.s0_mm <= end:
                start_point = geometry.point(piece, (interval.s0_mm - station) / step)
            if start_point is not None and interval.s1_mm <= end:
                return dist(start_point, geometry.point(piece, (interval.s1_mm - station) / step))
        station = end
    return None


def _fit_loops(ctx, a, rows, state):
    for key, loop in sorted(ctx.inputs.rules.loops.items()):
        path = f"rules.json#/loops/{_pointer(key)}"
        observed, rp = _fit_reading(ctx, a, rows, "loop_payout", key, state, (int, float))
        demand = _qualified(ctx, a, loop.min_recoverable_mm, f"{path}/min_recoverable_mm", key)
        extra = _qualified(ctx, a, loop.min_extra_mm, f"{path}/min_extra_mm", key)
        _lower(a, key, observed, demand, "mm", "measured recoverable payout against loop demand",
               (rp, f"{path}/min_recoverable_mm"))
        members = _qualified(ctx, a, loop.members, f"{path}/members", key)
        if members == ():
            a.add("blocked", key, "loop payout has no scheduled members", refs=(f"{path}/members",))
        if observed is None:
            continue
        for cid in sorted(set(members or ())):
            route = ctx.layout.routes.get(cid)
            route_path = f"layout.json#/routes/{_pointer(cid)}/loop_witnesses"
            matches = [(i, w) for i, w in enumerate(route.loop_witnesses) if w.loop.id == key] if route else []
            if len(matches) != 1:
                a.add("blocked", (key, cid), "measured payout has no unique routed loop witness", refs=(rp, route_path))
                continue
            index, witness = matches[0]
            wp = f"{route_path}/{index}"
            chord = _loop_chord(route, witness.loop)
            if chord is None:
                a.add("fail", (key, cid), "routed payout witness refers outside the wire span", refs=(rp, f"{wp}/loop"))
            else:
                slack = witness.loop.s1_mm - witness.loop.s0_mm - chord
                _lower(a, (key, cid), slack, extra, "mm", "routed loop extra length over chord against declared demand",
                       (f"{wp}/loop", f"{path}/min_extra_mm"))
            _lower(a, (key, cid), witness.payout_mm, demand, "mm", "routed payout stroke against declared demand",
                   (f"{wp}/payout_mm", f"{path}/min_recoverable_mm"))
            _lower(a, (key, cid), observed, witness.payout_mm, "mm", "measured available payout against routed stroke",
                   (rp, f"{wp}/payout_mm"))


def physical_fit(ctx, a):
    evidence = _bound(ctx, a)
    rows = defaultdict(list)
    if evidence is not None:
        for i, record in enumerate(evidence.fit_readings):
            rows[record.kind, record.target_id, record.state_id].append((record, f"{_FIT}/{i}/value"))
    # State names select the readings; they are not claims about the hardware.
    declaration = ctx.source.inputs.rules.assembly_states
    states, refs = declaration.value, fact_refs(declaration, "rules.json#/assembly_states")
    if not states:
        a.add("blocked", (), "physical fit requires the first declared assembly state", refs=refs)
        return
    a.note(*refs)
    state = states[0]
    _fit_handoffs(ctx, a, rows, state)
    _fit_penetrations(ctx, a, rows, state)
    _fit_dt(ctx, a, rows, state)
    _fit_services(ctx, a, rows)
    _fit_loops(ctx, a, rows, state)
    for i, record in enumerate(ctx.inputs.enclosure.worn_keepouts):
        if record.kind != "external_keepout":
            continue
        key = record.id
        path = f"parts.json#/enclosure/worn_keepouts/{i}/solid"
        value, rp = _fit_reading(ctx, a, rows, "worn_obstacle_envelope", key, state, (m.BoxFacts, m.CylinderFacts, m.ConvexFacts))
        actual = _shape_values(ctx, a, record.solid, path, key, observed=False)
        if value is not None:
            measured = _shape_values(ctx, a, value, f"{rp}/value", key, observed=True)
            _same(a, key, measured, actual, "measured worn obstacle shape agrees in its declared frame", (rp, path))
            if actual is not None:
                _scene_ready(ctx, a, "solids", key)
    for (kind, target, stated), entries in sorted(rows.items()):
        a.add("blocked", target, f"{kind} reading names an unexpected target or state {stated}", refs=tuple(path for _, path in entries))
