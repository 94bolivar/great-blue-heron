"""Independent checks over a content-bound private snapshot."""

from __future__ import annotations

from hashlib import sha256

from . import catalogue, codec, holds, model as m, scene
from .model import CheckResult, Inputs, Layout, ValidationContext, ValidationEvidence, ValidationReport
from . import _checks_access as access, _checks_electrical as electrical, _checks_evidence as evidence_checks
from . import _checks_payout as payout, _checks_physical as physical, _checks_routes as routes
from ._checks_common import Audit, View, audit_requirement, output_facts


def _diagnosis(subjects, code, message, *, digest=None, identity=None, evidence_digest=None):
    issue = m.Issue(code, "V-1", (), tuple(subjects), None, None, None, (), None, message, None)
    return ValidationReport(digest, identity, evidence_digest,
                            (CheckResult(code, "V-1", "blocked", (issue,), ()),), (), "blocked", "blocked", None, ())


def _data_identity(identity):
    return identity.catalogue_sha256, identity.schedule_sha256, identity.rules_sha256, identity.approval_sha256


def validate(inputs: Inputs, layout: Layout, *, evidence: ValidationEvidence | None = None) -> ValidationReport:
    try:
        holds.require_clear()
    except m.ApprovalError:
        return _diagnosis(holds.PROJECT_HOLDS, "v1_freeze", "project hold active")

    layout = codec.decode_layout(codec.canonical_bytes(layout))
    evidence_bytes = codec.canonical_bytes(evidence) if evidence is not None else None
    evidence = codec.decode(ValidationEvidence, evidence_bytes) if evidence_bytes is not None else None
    evidence_digest = sha256(evidence_bytes).hexdigest() if evidence_bytes is not None else None
    digest = codec.layout_sha256(layout)
    claimed = layout.run.identity
    try:
        # Admission itself round-trips Inputs; use only the private copy
        # it returns rather than copying the catalogue a second time.
        frozen = catalogue.require_freeze(inputs)
    except m.ApprovalError as error:
        return _diagnosis(("approval",), "v1_freeze", str(error), digest=digest, identity=claimed,
                          evidence_digest=evidence_digest)
    actual = codec.run_identity(frozen)
    if _data_identity(claimed) != _data_identity(actual):
        return _diagnosis(("layout",), "v1_stale_identity", f"stale layout data identity; recomputed {_data_identity(actual)}",
                          digest=digest, identity=claimed, evidence_digest=evidence_digest)
    inputs = frozen.inputs
    try:
        resolved = scene.build_scene(inputs, layout.placement, layout.splices)
    except m.SchemaError as error:
        resolved = None
        audit = Audit(View(ValidationContext(inputs, layout, None, evidence)), "v2_scene_binding", "V-2", ("H-43",))
        audit.add("fail", "placement", str(error))
        scene_results = (audit.result(),)
    else:
        scene_results = ()

    ctx = View(ValidationContext(inputs, layout, resolved, evidence))
    layout_results = scene_results + tuple(fn(ctx) for fn in _LAYOUT_CHECKS)
    evidence_results = tuple(fn(ctx) for fn in _EVIDENCE_CHECKS)
    layout_outcomes = {r.outcome for r in layout_results}
    evidence_outcomes = {r.outcome for r in evidence_results}
    layout_grade = ("failed" if "fail" in layout_outcomes else "blocked" if "blocked" in layout_outcomes else
                    "layout_provisional" if "provisional" in layout_outcomes else "layout_valid")
    outcomes = layout_outcomes | evidence_outcomes
    engineering_grade = ("failed" if "fail" in outcomes else "blocked" if "blocked" in outcomes else
                         "provisional" if "provisional" in outcomes else "feasible")
    metrics, cuts = output_facts(ctx, layout_results)
    after_evidence = sha256(codec.canonical_bytes(evidence)).hexdigest() if evidence is not None else None
    if codec.run_identity(frozen) != actual or codec.layout_sha256(layout) != digest or after_evidence != evidence_digest:
        return _diagnosis(("layout",), "v1_stale_identity", "private snapshot identity changed during validation",
                          digest=digest, identity=claimed, evidence_digest=evidence_digest)
    return ValidationReport(digest, claimed, evidence_digest, layout_results, evidence_results,
                            layout_grade, engineering_grade, metrics, cuts)


def _run(ctx, fn, gate, requirements, *, needs_scene=False):
    view = ctx if isinstance(ctx, View) else View(ctx)
    audit = Audit(view, fn.__name__, gate, requirements)
    if needs_scene and view.scene is None:
        audit.add("blocked", "scene", "resolved scene is unavailable")
    else:
        fn(view, audit)
    return audit.result()


def validate_traceability(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    view = ctx if isinstance(ctx, View) else View(ctx)
    audit = Audit(view, "traceability", "V-1", ("H-1", "H-2", "H-32", "H-43"))
    inputs = view.source.inputs
    for name, value in (("parts.json#", {"enclosure": inputs.enclosure, "parts": inputs.parts, "wire_profiles": inputs.wire_profiles}),
                        ("schedule.json#", inputs.schedule), ("rules.json#", inputs.rules)):
        for path, fact in physical._leaves(value, name):
            audit_requirement(view, audit, path, fact)
    physical.traceability(view, audit)
    return audit.result()


def validate_containment(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.containment, "V-2", ("H-10", "H-43"), needs_scene=True)


def validate_body_gaps(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.body_gaps, "V-2", ("H-43", "H-44"), needs_scene=True)


def validate_board_mounts(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.board_mounts, "V-2", ("H-3", "H-43"), needs_scene=True)


def validate_reserved_volumes(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.reserved_volumes, "V-2", ("H-20", "H-44"), needs_scene=True)


def validate_thermal_interfaces(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.thermal_interfaces, "V-3", ("H-20", "H-22"), needs_scene=True)


def validate_thermal_orientation(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.thermal_orientation, "V-3", ("H-20", "H-22"), needs_scene=True)


def validate_sealing(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.sealing, "V-3", ("H-11", "H-12", "H-17"), needs_scene=True)


def validate_hot_zones(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.hot_zones, "V-3", ("H-20", "H-44"), needs_scene=True)


def validate_commissioning_plan(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.commissioning_plan, "V-3", ("H-21",))


def validate_commissioning(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.commissioning, "V-3", ("H-21",))


def validate_worn_walls(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.worn_walls, "V-4", ("H-14", "H-15"))


def validate_external_zones(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.external_zones, "V-4", ("H-14", "H-16", "H-44"), needs_scene=True)


def validate_battery_mount(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.battery_mount, "V-4", ("H-16",), needs_scene=True)


def validate_penetrations(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, physical.penetrations, "V-4", ("H-10", "H-12", "H-13", "H-17"))


def validate_route_primitives(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.route_primitives, "V-5", ("H-42", "H-43"))


def validate_terminations(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.terminations, "V-5", ("H-40", "H-41"))


def validate_bend_radii(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.bend_radii, "V-5", ("H-41",))


def validate_route_topology(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.route_topology, "V-5", ("H-42",))


def validate_wire_obstacles(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.wire_obstacles, "V-5", ("H-43", "H-44"), needs_scene=True)


def validate_wire_gaps(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.wire_gaps, "V-5", ("H-42", "H-43"), needs_scene=True)


def validate_routed_schedule(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.routed_schedule, "V-6", ("H-1", "H-30", "H-33", "H-34", "H-35", "H-39"))


def validate_fuse_isolation(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.fuse_isolation, "V-6", ("H-32", "H-34"))


def validate_unfused_run(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.unfused_run, "V-6", ("H-37",), needs_scene=True)


def validate_protection(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.protection, "V-6", ("H-17", "H-32", "H-33", "H-36", "H-38"))


def validate_rating_conformance(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.rating_conformance, "V-6", ("H-17", "H-32", "H-36", "H-38"))


def validate_continuous_ampacity(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.continuous_ampacity, "V-6", ("H-32", "H-33", "H-36"))


def validate_physical_fit(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.physical_fit, "V-7", ("H-12", "H-14", "H-16", "H-44", "H-53"))


def validate_main_fuse_rating(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.main_fuse_rating, "V-6", ("H-32",))


def validate_main_fuse_loading(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.main_fuse_loading, "V-6", ("H-32",))


def validate_fault_duty(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.fault_duty, "V-6", ("H-32",))


def validate_closing_inrush(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.closing_inrush, "V-6", ("H-17",))


def validate_selectivity(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, evidence_checks.selectivity, "V-6", ("H-32",))


def validate_return_gauges(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.return_gauges, "V-6", ("H-33",))


def validate_power_topology(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.power_topology, "V-6", ("H-30", "H-31", "H-32"))


def validate_dt_termination(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, electrical.dt_termination, "V-6", ("H-13", "H-34", "H-35", "H-36"))


def validate_lead_lengths(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, routes.lead_lengths, "V-6", ("H-1", "H-33"), needs_scene=True)


def validate_tool_paths(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.tool_paths, "V-7", ("H-44", "H-50"), needs_scene=True)


def validate_fuse_service(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.fuse_service, "V-7", ("H-44", "H-50"), needs_scene=True)


def validate_nano_service(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.nano_service, "V-7", ("H-41", "H-51"), needs_scene=True)


def validate_sd_service(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.sd_service, "V-7", ("H-51",), needs_scene=True)


def validate_lvd_service(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.lvd_service, "V-7", ("H-52",), needs_scene=True)


def validate_service_loops(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, payout.service_loops, "V-7", ("H-44", "H-53"), needs_scene=True)


def validate_lid_service(ctx: ValidationContext) -> CheckResult:
    holds.require_clear()
    return _run(ctx, access.lid_service, "V-7", ("H-14", "H-44", "H-50"), needs_scene=True)


_LAYOUT_CHECKS = (
    validate_traceability, validate_containment, validate_body_gaps, validate_board_mounts, validate_reserved_volumes,
    validate_thermal_interfaces, validate_thermal_orientation, validate_sealing, validate_hot_zones, validate_commissioning_plan,
    validate_worn_walls, validate_external_zones, validate_battery_mount, validate_penetrations, validate_route_primitives,
    validate_terminations, validate_bend_radii, validate_route_topology, validate_wire_obstacles, validate_wire_gaps,
    validate_routed_schedule, validate_fuse_isolation, validate_unfused_run, validate_protection, validate_main_fuse_rating,
    validate_return_gauges, validate_power_topology, validate_dt_termination, validate_lead_lengths, validate_tool_paths,
    validate_fuse_service, validate_nano_service, validate_sd_service, validate_lvd_service, validate_service_loops,
    validate_lid_service,
)
_EVIDENCE_CHECKS = (
    validate_commissioning, validate_fault_duty, validate_closing_inrush, validate_selectivity, validate_main_fuse_loading,
    validate_rating_conformance, validate_continuous_ampacity, validate_physical_fit,
)
