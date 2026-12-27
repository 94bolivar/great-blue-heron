"""Compile a deterministic, barrel-only R33 template from scratch data."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

from heron_layout import _engine
from probe import frozen


ROOT = Path(__file__).resolve().parent


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("orientation", choices=("X_NEG", "X_POS", "Y_NEG", "Y_POS"))
    parser.add_argument("--require-payload", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--require-wg-fan", action="store_true")
    args = parser.parse_args()
    target = (ROOT / args.out).resolve()
    if target.parent != ROOT or target.suffix != ".json":
        parser.error("--out must name a JSON file in joint scratch")
    inputs = frozen(ROOT / "data").inputs
    payload = inputs.approval.payload_sha256
    if payload != args.require_payload:
        parser.error(f"expected payload {args.require_payload}, found {payload}")
    template = _engine._PackingTemplate(inputs, 0, up_side=args.orientation)
    guide = _engine._guide_data(template)
    if args.require_wg_fan:
        guide["requireWgFan"] = True
    guide["traps"]["profileIds"] = sorted(inputs.wire_profiles)
    field = _engine._field_data(inputs, guide)
    for variants in field["splices"]:
        for part in variants:
            if part["access"] is not None or part["accessShape"] is not None:
                raise ValueError(f"{part['id']}: joint engine expects an installed barrel only")
    value = dict(version=1, guide=guide, field=field, initialRules=[])
    raw = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False,
                     ensure_ascii=False, default=lambda n: n.item()).encode("utf-8")
    temporary = target.with_suffix(".tmp")
    temporary.write_bytes(raw)
    temporary.replace(target)
    print(json.dumps({"payload_sha256": payload, "template_sha256": sha256(raw).hexdigest(),
                      "orientation": args.orientation, "bytes": len(raw)}))


if __name__ == "__main__":
    main()
