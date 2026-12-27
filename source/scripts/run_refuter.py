"""Cross-check of a layout by sampling points along its wires. argv: layout.json, output file. Run from the folder source/."""
import json, sys
from collections import Counter
from pathlib import Path

sys.path[:0] = [".", str(Path(__file__).resolve().parent)]
from check_layout import admitted, plain
from heron_layout import codec
import refuter


def record(v):
    if hasattr(v, "_asdict"):
        return {k: record(x) for k, x in v._asdict().items()}
    return [record(x) for x in v] if isinstance(v, (tuple, list)) else {str(k): record(x) for k, x in v.items()} if isinstance(v, dict) else plain(v)


frozen = admitted(); layout = codec.decode_layout(Path(sys.argv[1]).read_bytes())
findings, coverage = refuter.refute(frozen.inputs, layout)
Path(sys.argv[2]).write_text(json.dumps({"layout_sha256": codec.layout_sha256(layout), "coverage": record(coverage), "findings": [record(f) for f in findings]}, indent=1, default=str), encoding="utf-8")
print(len(findings), "findings", Counter(f.rule for f in findings))
