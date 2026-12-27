"""Command line: python -B -m heron_layout COMMAND.

Exit codes: 0 the audit is complete or the layout is engineering-feasible; 2 the input,
its schema or its approval was refused; 3 a failed, blocked, provisional or unproven
result; 4 a campaign that can be resumed; 5 a file could not be read or written.
"""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sqlite3
import sys

from . import _draw_export as export, catalogue, codec, drawing, holds, model as m, report, search, validator
from .model import ComparisonRow

DONE, REFUSED, OPEN, UNFINISHED, IO_FAILED = 0, 2, 3, 4, 5
_SCALE = 1.

_REVISED = ("revised assumptions A-2 to A-26 with bends at 4 × OD for silicone wire and the R1 to R5 schedule; "
            "no result was build-ready because R2 and R4 had no approval.")


def _earlier(label, metres, bends, crossings, contacts, wire_gap, unfused, splices):
    over = " The unfused run breaks the 178 mm limit." if unfused > 178 else ""
    return ComparisonRow(f"22 Dec option {label}", "requirements-04", _REVISED+over, {
        "wire_total_mm": metres*1000., "bends": float(bends), "plan_crossings": float(crossings), "contacts_3d": float(contacts),
        "wire_gap_min_mm": wire_gap, "unfused_battery_plus_mm": float(unfused), "splice_count": float(splices)})


# Copied by hand from requirements/04-historical-results.md; reference only, never an input to the search.
_HISTORY = (
    ComparisonRow("20 Dec hand-routed", "requirements-04", "nominal sizes, the older schedule with the JOIN splice and a larger 9 V converter; "
                  "the unfused run is the later recount and breaks the 178 mm limit.",
                  {"wire_total_mm": 8740., "bends": 119., "body_gap_nominal_min_mm": 4.29, "unfused_battery_plus_mm": 294.}),
    _earlier("1, user sketch", 10.23, 141, 169, 3, .37, 171, 4),
    _earlier("2, adopted", 8.91, 143, 112, 0, 1.37, 294, 5),
    _earlier("3, random", 10.36, 144, 204, 10, .64, 240, 4),
    _earlier("4, random", 10.37, 144, 190, 10, .20, 312, 5),
    _earlier("5, random", 11.61, 163, 230, 15, .22, 187, 7),
)


def main(argv: tuple[str, ...] | None = None) -> int:
    try:
        args = _parser().parse_args(argv)
    except SystemExit as stop:
        # argparse has already printed its usage or help.
        return stop.code if type(stop.code) is int else REFUSED
    try:
        return args.run(args)
    except (m.ApprovalError, m.SchemaError, m.StartConstructionError) as error:
        print(f"refused: {error}", file=sys.stderr)
        return REFUSED
    except (OSError, sqlite3.Error) as error:
        print(f"could not read or write: {error}", file=sys.stderr)
        return IO_FAILED


def _parser():
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--data", type=Path, default=argparse.SUPPRESS, metavar="DIR", help="folder with the five input files (default: data)")
    common.add_argument("--out", type=Path, required=True, metavar="DIR", help="folder for the results")
    parser = argparse.ArgumentParser(prog="heron_layout", description="Lay out the sealed backpack electronics box and check each layout.")
    parser.add_argument("--data", type=Path, default=Path("data"), metavar="DIR", help="folder with the five input files (default: data)")
    commands = parser.add_subparsers(required=True, metavar="COMMAND")

    def command(name, run, text):
        added = commands.add_parser(name, parents=[common], help=text, description=text)
        added.set_defaults(run=run)
        return added

    def configured(added):
        choice = added.add_mutually_exclusive_group()
        choice.add_argument("--config", type=Path, metavar="PATH", help="search configuration file")
        choice.add_argument("--seed", type=int, default=0, metavar="INT", help="seed for the default configuration (default: 0)")

    def scheduled(added):
        added.add_argument("--checkpoint", type=Path, required=True, metavar="PATH")
        added.add_argument("--workers", type=int, default=6, metavar="N")
        added.add_argument("--wall-budget-s", type=float, default=None, metavar="S")

    def checked(added, *, checkpoint=True):
        if checkpoint:
            added.add_argument("--checkpoint", type=Path, default=None, metavar="PATH", help="search checkpoint that proves where the layout came from")
        added.add_argument("--evidence", type=Path, default=None, metavar="PATH", help="measurements bound to this layout")

    command("catalogue-audit", _audit, "list what blocks the input data; works while the project is on hold")
    one = command("layout", _layout, "generate, route and check one fresh start")
    one.add_argument("--start-index", type=int, required=True, metavar="N")
    configured(one)
    many = command("search", _search, "start a search campaign")
    configured(many)
    scheduled(many)
    scheduled(command("resume", _resume, "continue a search campaign from its checkpoint"))
    check = command("validate", _validate, "check one layout; while the project is on hold it only says so")
    check.add_argument("layout", type=Path, metavar="LAYOUT")
    checked(check, checkpoint=False)
    draw = command("draw", _draw, "draw one layout as SVG, PDF and PNG")
    draw.add_argument("layout", type=Path, metavar="LAYOUT")
    checked(draw)
    again = command("export", _export, "make PDF and PNG again from the SVG of a layout")
    again.add_argument("svg", type=Path, metavar="SVG")
    again.add_argument("layout", type=Path, metavar="LAYOUT")
    checked(again)
    again.add_argument("--dpi", type=int, default=300, metavar="DPI")
    told = command("report", _report, "report a search campaign")
    told.add_argument("--checkpoint", type=Path, required=True, metavar="PATH")
    told.add_argument("--evidence", type=Path, action="append", default=[], metavar="PATH", help="may be given more than once")
    return parser


def _folder(path):
    path.mkdir(parents=True, exist_ok=True)
    return path


def _config(args, inputs):
    config = search.default_config(args.seed, inputs.rules.id) if args.config is None else codec.read_search_config(args.config)
    if config.scenario_id != inputs.rules.id:
        raise m.SchemaError(f"the search configuration is for scenario {config.scenario_id}, the rules are {inputs.rules.id}")
    return config


def _evidence(path):
    return None if path is None else codec.read_evidence(path)


def _graded(result):
    print(f"layout checks: {result.layout_grade}; engineering: {result.engineering_grade}")
    return DONE if result.engineering_grade == "feasible" else OPEN


# --- diagnosis, allowed while the project is on hold --------------------------------

def _audit(args):
    inputs = catalogue.load_inputs(args.data)
    documents = codec.input_documents(inputs)
    digests = codec.input_digests(documents)
    blockers = []
    for check in (holds.require_clear, lambda: catalogue._freeze_data(inputs)):
        try:
            check()
        except (m.ApprovalError, m.SchemaError) as error:
            blockers.append(str(error))
    if inputs.approval.payload_sha256 != codec.approval_payload_sha256(inputs.schema_version, digests):
        blockers.append("the approval is not for the present input files")
    records = {"parts.json#": {"enclosure": inputs.enclosure, "parts": inputs.parts, "wire_profiles": inputs.wire_profiles},
               "schedule.json#": inputs.schedule, "rules.json#": inputs.rules}
    found = [(name+path, fact) for name, record in records.items() for path, fact in catalogue._facts(record)]
    # An absence that was required or decided is an answer.
    unknown = sorted(path for path, fact in found if fact.value is None and fact.status not in ("requirement", "approved_decision"))
    result = {
        "assumed_panel_fit": dict(inputs.approval.assumed_panel_fit), "blockers": blockers, "conflicting": sorted(p for p, f in found if f.status == "conflicting"),
        "digests": dict(zip(("catalogue", "schedule", "rules", "approval"), digests)), "open_ids": inputs.approval.open_ids,
        "scenario_id": inputs.rules.id, "status_counts": dict(Counter(fact.status for _, fact in found)), "unknown": unknown,
    }
    (_folder(args.out)/"catalogue-audit.json").write_bytes(codec.canonical_bytes(result))
    print(f"{len(blockers)} blockers, {len(unknown)} unknown values, {len(result['conflicting'])} conflicting values")
    for blocker in blockers:
        print(f"blocked: {blocker}")
    return DONE


def _validate(args):
    inputs, layout = catalogue.load_inputs(args.data), codec.read_layout(args.layout)
    result = validator.validate(inputs, layout, evidence=_evidence(args.evidence))
    codec.write_validation(_folder(args.out)/f"{args.layout.stem}.validation.json", result)
    return _graded(result)


# --- operations ----------------------------------------------------------------------

def _layout(args):
    holds.require_clear()
    frozen = catalogue.require_freeze(catalogue.load_inputs(args.data))
    config=search.bind_config(frozen,_config(args,frozen.inputs))
    identity,index=codec.run_identity(frozen),args.start_index
    search.start_recipe(identity, config, index)
    out, name = _folder(args.out), f"start-{index:019d}"
    provenance, start, screened = search._start(frozen, config, identity, search._job(name, index, None, "start"))
    stage = screened if provenance is not None and screened.state == "done" else None
    if stage is not None:
        placement = codec.decode(m.Placement, start.payload)
        stage = search._route(frozen, config, identity, search._job(f"{name}-route", index, screened.id, "route"), placement, provenance, 0.)
    if stage is None or stage.state != "done":
        stopped = stage or screened or start
        (out/f"{name}.stopped.json").write_bytes(stopped.payload)
        print(f"start {index} stopped at {stopped.stage}: {stopped.state}")
        return OPEN
    layout = codec.decode_layout(stage.payload)
    result = validator.validate(frozen.inputs, layout)
    codec.write_layout(out/f"{name}.json", layout)
    codec.write_validation(out/f"{name}.validation.json", result)
    return _graded(result)


def _empty_campaign_folder(path):
    if path.exists() and any(path.iterdir()):
        raise m.ApprovalError("use a new or empty output folder for a campaign; existing files were left untouched")


def _campaign(args, frozen, config, resume):
    if args.checkpoint.resolve().is_relative_to(args.out.resolve()):
        raise m.ApprovalError("put the checkpoint outside the campaign output folder")
    _empty_campaign_folder(args.out)
    result = search.run(frozen, config, args.checkpoint, workers=args.workers, wall_budget_s=args.wall_budget_s, resume=resume)
    archive, recorded = search.load_result(frozen, args.checkpoint)
    entries, _ = report._entries(frozen, archive, recorded, ())
    counted = report._tally(frozen.inputs, entries, archive, args.checkpoint)
    compared = report._replay_shortlist(frozen, args.checkpoint, entries, counted)
    finalists = {entry.name for entry in compared}
    replay = {}
    counts = {"completed_starts": result.completed_starts, "stop_reason": result.stop_reason, "stage_counts": dict(result.stage_counts),
              "ranked": 0, "provisional": 0, "diagnostic": 0, "replay": replay, **report._summary(counted)}
    _empty_campaign_folder(args.out)
    out = _folder(args.out)
    for entry in entries:
        partition = entry.now
        if partition is not None:
            counts[partition] += 1
            name = f"{partition}-{counts[partition]}"
            digest = codec.write_layout(out/f"{name}.json", entry.layout)
            codec.write_validation(out/f"{name}.validation.json", entry.report)
            replay[name] = report._replay_note(entry.name in finalists)
            # Keep the replay note alongside the layout without changing the layout schema.
            (out/f"{name}.replay.json").write_bytes(codec.canonical_bytes({"layout_sha256": digest, "replay": replay[name]}))
    (out/"counts.json").write_bytes(codec.canonical_bytes(counts))
    print(f"{result.stop_reason}; different starts: {result.completed_starts}; {counts['ranked']} ranked, {counts['provisional']} provisional, "
          f"{counts['diagnostic']} diagnostic; {counts['counted']} count, {counts['feasible']} pass every engineering check; "
          f"{counts['shortfall']} short of {counts['target']}")
    return UNFINISHED if result.stop_reason != "complete" else DONE if counts["feasible"] >= counts["target"] else OPEN


def _search(args):
    holds.require_clear()
    frozen = catalogue.require_freeze(catalogue.load_inputs(args.data))
    return _campaign(args, frozen, _config(args, frozen.inputs), False)


def _resume(args):
    holds.require_clear()
    frozen = catalogue.require_freeze(catalogue.load_inputs(args.data))
    return _campaign(args, frozen, search._resume_config(frozen, args.checkpoint), True)


def _drawn(made):
    print(f"{made.svg}\n{made.pdf}\n{made.png}\nsvg-sha256 {made.svg_sha256}")
    about = export.metadata(made.svg.read_bytes())
    return DONE if about["engineering_grade"] == "feasible" and about["proven"] else OPEN


def _converted(make):
    """PDF and PNG need the optional PyMuPDF; its failures are export failures."""
    try:
        return _drawn(make())
    except (ImportError, RuntimeError) as error:
        print(f"could not export: {error}", file=sys.stderr)
        return IO_FAILED


def _draw(args):
    holds.require_clear()
    inputs, layout, evidence = catalogue.load_inputs(args.data), codec.read_layout(args.layout), _evidence(args.evidence)
    svg = drawing.render_svg(inputs, layout, scale=_SCALE, checkpoint=args.checkpoint, evidence=evidence)
    stem = _folder(args.out)/args.layout.stem
    return _converted(lambda: drawing.export_views(inputs, layout, svg, stem, scale=_SCALE, checkpoint=args.checkpoint, evidence=evidence))


def _export(args):
    holds.require_clear()
    inputs, layout, evidence, svg = catalogue.load_inputs(args.data), codec.read_layout(args.layout), _evidence(args.evidence), args.svg.read_bytes()
    stem = _folder(args.out)/args.svg.stem
    return _converted(lambda: drawing.export_views(inputs, layout, svg, stem, scale=_SCALE, dpi=args.dpi, checkpoint=args.checkpoint, evidence=evidence))


def _report(args):
    holds.require_clear()
    path = _folder(args.out)/"report.md"
    report.write_report(catalogue.load_inputs(args.data), args.checkpoint, _HISTORY, path, evidence=tuple(map(codec.read_evidence, args.evidence)))
    found = report._outcome(path)
    print(f"{path}\n{found['counted']} layouts count; {found['target']} are needed. {found['feasible']} pass every engineering check.")
    return DONE if found["feasible"] >= found["target"] else OPEN
