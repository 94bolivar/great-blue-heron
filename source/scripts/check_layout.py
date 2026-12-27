"""Builds the native layout file of one saved state, runs the layout validator on it and draws the sheet.

argv: folder with placement.json, routes.json and joint.json; output folder.
Or, to check an existing file again: layout.json, output folder.
The input data on disk stays unapproved; admission happens in memory only. Every output names the same layout_sha256: the SHA-256 of layout.json without its entry run.runtime_s."""
import dataclasses, hashlib, json, sys, time
from collections import Counter
from collections.abc import Mapping, Set
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, ".")
from heron_layout import catalogue, codec, drawing, model as m, validator

SCALES = 1.0, 1.5, 2.0


def admitted():
    raw = catalogue.load_inputs(Path("data"))
    want = codec.approval_payload_sha256(raw.schema_version, (raw.catalogue_sha256, raw.schedule_sha256, raw.rules_sha256))
    return catalogue.require_freeze(replace(raw, approval=replace(raw.approval, frozen=True, payload_sha256=want)))


def plain(v):
    if dataclasses.is_dataclass(v):
        return {f.name: plain(getattr(v, f.name)) for f in dataclasses.fields(v)}
    if isinstance(v, Mapping):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, Set):
        return sorted(map(plain, v), key=str)
    if isinstance(v, (tuple, list)):
        return [plain(x) for x in v]
    return v if v is None or isinstance(v, (str, int, float, bool)) else str(v)


def assemble(frozen, folder):
    identity = codec.run_identity(frozen); placement = codec.decode(m.Placement, (folder / "placement.json").read_bytes())
    raw = json.loads((folder / "routes.json").read_text(encoding="utf-8"))
    routes = {k: codec.decode(m.Route, codec.canonical_bytes(v)) for k, v in raw["routes"].items()}
    splices = {k: codec.decode(m.SplicePlacement, codec.canonical_bytes(v)) for k, v in raw["splices"].items()}
    # Not a result of the search: the recipe says so instead of naming a seed that would not reproduce it.
    recipe = m.StartRecipe(0, "wrap-up-selection", "1", {}, "deterministic", identity)
    start = m.StartProvenance(recipe, hashlib.sha256(codec.canonical_bytes(placement)).hexdigest())
    return m.Layout(1, placement, routes, splices, m.RunInfo(identity, "strict-wall", 0, start, 0., "heron-r1", "0" * 64))


def main(source, out):
    out.mkdir(parents=True, exist_ok=True); frozen = admitted()
    layout = assemble(frozen, source) if source.is_dir() else codec.decode_layout(source.read_bytes())
    payload = codec.canonical_bytes(layout); (out / "layout.json").write_bytes(payload); digest = codec.layout_sha256(layout)
    if source.is_dir():
        joint = json.loads((source / "joint.json").read_text(encoding="utf-8")); (out / "joint.json").write_text(json.dumps({"layout_sha256": digest, **joint}, indent=1), encoding="utf-8")
    began = time.time(); report = validator.validate(frozen.inputs, layout)
    if report.layout_sha256 != digest:
        raise SystemExit("the report belongs to another layout")
    (out / "validation.json").write_text(json.dumps(plain(report), indent=1), encoding="utf-8")
    print("layout", digest, "validated in", round(time.time() - began, 1), "s:", report.layout_grade, Counter(r.outcome for r in report.layout_results), [r.code for r in report.layout_results if r.outcome == "fail"])
    for scale in SCALES:
        try:
            svg = drawing.render_svg(frozen.inputs, layout, scale=scale)
        except m.SchemaError as problem:
            print("scale", scale, problem); continue
        drawing.export_views(frozen.inputs, layout, svg, out / "layout-sheet", scale=scale, dpi=150); print("sheet at", scale); break


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
