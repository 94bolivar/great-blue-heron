"""Typed JSON boundary and content identities for the layout protocol."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import fields
from functools import cache
from hashlib import sha256
from importlib.metadata import PackageNotFoundError, version
import json
from math import fsum, isfinite
from pathlib import Path
import platform
import re
from types import UnionType
from typing import Literal, NewType, TypeVar, Union, get_args, get_origin, get_type_hints

from . import holds, model as m
from .model import (
    FrozenInputs, Inputs, Layout, Placement, RunIdentity, SHA, SearchConfig, T,
    ValidationEvidence, ValidationReport,
)

_ID = NewType("_ID", str)
_SHA = NewType("_SHA", str)
_MAT3 = NewType("_MAT3", m.Mat3)
_ID_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.:+-]*\Z")
_SHA_RE = re.compile(r"[0-9a-f]{64}\Z")
_SEED_RE = re.compile(r"(?:0|[1-9][0-9]{0,38})\Z")
_HEX_RE = re.compile(r"(?:[0-9a-f]{2})*\Z")
_MAX_BYTES = 32 * 1024 * 1024
_MAX_DEPTH = 64
_NONE = type(None)
_DERIVED_ONLY = frozenset((
    m.Scene, m.ValidationContext, m.PlacedVolume, m.ResolvedTerminal, m.ResolvedPatch,
    m.ResolvedProvenance, m.ResolvedMotion, m.GapSummary, m.CutFactors, m.Tube,
    m.JobRecord, m.CheckpointState, m.DrawingArtifacts, m.FrozenInputs,
))
_RECORDS = m._RECORD_TYPES - _DERIVED_ONLY


def _error(path, message):
    return m.SchemaError(f"{path}: {message}")


def pointer_child(path, key):
    return f"{path}/{str(key).replace('~', '~0').replace('/', '~1')}"


def _reject_constant(token):
    raise _error("$", f"nonfinite number {token}")


def _parse_float(token):
    value = float(token)
    if not isfinite(value):
        _reject_constant(token)
    if value == 0.0 and any(char in "123456789" for char in token.lower().partition("e")[0]):
        raise _error("$", f"nonzero underflow: {token}")
    return value


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise _error("$", f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def _parse(payload):
    if type(payload) is not bytes or len(payload) > _MAX_BYTES:
        raise _error("$", "expected a bounded bytes payload")
    try:
        return json.loads(payload.decode("utf-8"), object_pairs_hook=_unique_pairs,
                          parse_float=_parse_float, parse_constant=_reject_constant)
    except m.SchemaError:
        raise
    except (ValueError, RecursionError) as exc:
        raise _error("$", f"invalid UTF-8 JSON or excessive depth: {exc}") from exc


def _read_bytes(path):
    with path.open("rb") as stream:
        return stream.read(_MAX_BYTES + 1)


@cache
def _members(cls):
    # Statically declared aliases that have different JSON domains from their Python types.
    names = {**vars(m), "ID": _ID, "SHA": _SHA, "Mat3": _MAT3}
    hints = get_type_hints(cls, globalns=names)
    return {f.name: (f, hints[f.name]) for f in fields(cls)}


def _text(value, path):
    if type(value) is not str or any(0xD800 <= ord(c) <= 0xDFFF for c in value):
        raise _error(path, "expected UTF-8 string")
    return value


def _float(value, path):
    if type(value) not in (int, float):
        raise _error(path, "expected a JSON number (not boolean)")
    try:
        value = float(value)
    except OverflowError as exc:
        raise _error(path, "number exceeds finite float range") from exc
    if not isfinite(value):
        raise _error(path, "expected finite number")
    return value if value else 0.0


def _unsigned(value, bits, path):
    if type(value) is not int or not 0 <= value < 1 << bits:
        raise _error(path, f"expected integer in unsigned {bits}-bit range")
    return value


def is_unit_vector(v):
    return abs(fsum(x*x for x in v) - 1.0) <= 1e-9


def _matrix(columns, path):
    a, b, c = columns
    cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
    if not all(map(is_unit_vector, columns)) or any(abs(x-y) > 1e-9 for x, y in zip(cross, c)):
        raise _error(path, "expected a right-handed orthonormal basis")
    return columns


def _vocabulary(values, allowed, path):
    if not set(values) <= set(allowed):
        raise _error(path, f"unregistered value: {sorted(set(values) - set(allowed))}")


def _record_domains(cls, values, path):
    get = values.__getitem__
    fact_value = lambda f: f["value"] if isinstance(f, dict) else f.value
    if "schema_version" in values and get("schema_version") != 1:
        raise _error(pointer_child(path, "schema_version"), "expected schema version 1")
    for name in ("turn", "slot", "index", "span_index", "start_index", "next_index", "payout_straight_index"):
        if name in values and (get(name) < 0 or name == "turn" and get(name) > 3):
            raise _error(pointer_child(path, name), "invalid index")
    if cls is m.SearchConfig:
        _unsigned(get("seed"), 64, pointer_child(path, "seed"))
        for key in ("min_starts", "max_attempts", "full_route_limit", "validation_refinement_limit"):
            if get(key) < 0:
                raise _error(pointer_child(path, key), "negative search budget")
    elif cls is m.RouteConfig:
        for key in ("max_expansions", "max_reorders", "max_ripups", "candidate_limit"):
            if get(key) < 0:
                raise _error(pointer_child(path, key), "negative route budget")
        if any(pitch <= 0 for pitch in get("grid_pitches_mm")):
            raise _error(pointer_child(path, "grid_pitches_mm"), "nonpositive grid pitch")
    elif cls is m.Placement:
        _vocabulary((get("up_side"),), m.WALL_IDS, pointer_child(path, "up_side"))
    elif cls in (m.InstanceDef, m.PenetrationDef):
        _vocabulary((get("role"),), m.PART_ROLES, pointer_child(path, "role"))
    elif cls in (m.PartDef, m.ConductorDef):
        name = "role_tags" if cls is m.PartDef else "role"
        val = fact_value(get(name))
        if val is not None:
            _vocabulary(val if cls is m.PartDef else (val,), m.PART_ROLES if cls is m.PartDef else m.CONDUCTOR_ROLES, pointer_child(path, name))
    elif cls is m.Rating:
        _vocabulary(get("conditions"), m.RATING_CONDITION_KEYS, pointer_child(path, "conditions"))
    elif cls is m.RuleSet:
        keys = {f"dt8:{c}" for c in m.DT8_CAVITIES} | {f"dt6:{c}" for c in m.DT6_CAVITIES}
        _vocabulary(get("connector_pins"), keys, pointer_child(path, "connector_pins"))
    elif cls is m.ExceptionScope:
        _vocabulary((get("quantity"),), get_args(m.RatingQuantity), pointer_child(path, "quantity"))
        _vocabulary((get("applies_to"),), get_args(m.RatingAppliesTo), pointer_child(path, "applies_to"))
        condition = get("condition_key")
        if (condition is not None) != (get("bound") == "condition"):
            raise _error(path, "condition_key is applicable only to a condition bound")
        if condition is not None:
            _vocabulary((condition,), m.RATING_CONDITION_KEYS, pointer_child(path, "condition_key"))
        if get("required_range") is not None and get("required_range")[0] > get("required_range")[1]:
            raise _error(pointer_child(path, "required_range"), "inverted interval")
    elif cls in (m.Convex, m.ConvexFacts):
        vertices = get("vertices_mm")
        if cls is m.ConvexFacts:
            vertices = fact_value(vertices)
        for face in get("faces"):
            if len(face) < 3 or len(set(face)) != len(face) or any(i < 0 or vertices is not None and i >= len(vertices) for i in face):
                raise _error(pointer_child(path, "faces"), "invalid face indices")
    elif cls is m.LoopWitness and any(i < 0 for i in get("translating_piece_indices")):
        raise _error(pointer_child(path, "translating_piece_indices"), "invalid index")
    elif cls is m.IntervalBound and get("lo") > get("hi"):
        raise _error(path, "inverted interval")
    elif cls is m.ValidationReport:
        codes = [c["code"] if isinstance(c, dict) else c.code for c in get("evidence_results")]
        _vocabulary(codes, m.EVIDENCE_CODES, pointer_child(path, "evidence_results"))
        if len(codes) != len(set(codes)):
            raise _error(pointer_child(path, "evidence_results"), "duplicate evidence result")
    elif cls is m.FitReading:
        value = fact_value(get("value"))
        if value is not None:
            kind = get("kind")
            accepted = (bool,) if kind == "panel_fit" else (tuple, list) if kind in (
                "hand_off_position", "hand_off_envelope", "installed_interior") else (
                dict, m.BoxFacts, m.CylinderFacts, m.ConvexFacts) if kind == "worn_obstacle_envelope" else (float,)
            if type(value) not in accepted:
                raise _error(pointer_child(path, "value"), f"wrong value type for {kind}")


def _record(value, cls, args, path, depth, encode):
    members = _members(cls)
    if encode:
        if type(value) is not cls:
            raise _error(path, f"expected {cls.__name__}")
        try:
            data = {name: getattr(value, name) for name in members}
        except AttributeError as exc:
            raise _error(path, f"uninitialized field in {cls.__name__}") from exc
        if cls is m.LoopDef and data["clamp_max_mm"] is None:
            del data["clamp_max_mm"]
    else:
        if type(value) is not dict:
            raise _error(path, f"expected {cls.__name__} object")
        data = value
    missing = members.keys() - data.keys()
    if cls is m.LoopDef:
        missing.discard("clamp_max_mm")
        if "clamp_max_mm" in data and data["clamp_max_mm"] is None:
            raise _error(pointer_child(path, "clamp_max_mm"), "omit a non-mast clamp key, never use JSON null")
    extra = data.keys() - members.keys()
    if missing or extra:
        raise _error(path, f"{cls.__name__} keys: missing {sorted(missing)}, unexpected {sorted(extra)}")
    bound = args[0] if args else float if cls is m.Fact and type(data["value"]) in (int, float) else object
    result = {}
    for name, item in data.items():
        field, ann = members[name]
        loc = pointer_child(path, name)
        if not field.init:
            if item != field.default:
                raise _error(loc, f"expected discriminator {field.default!r}")
            if encode:
                result[name] = field.default
            continue
        if (cls, name) in ((m.StartRecipe, "seed"), (m.RunInfo, "run_seed")):
            if cls is m.StartRecipe and item == "deterministic":
                result[name] = item
            elif encode:
                result[name] = str(_unsigned(item, 128, loc))
            else:
                if type(item) is not str or not _SEED_RE.fullmatch(item):
                    raise _error(loc, "expected canonical decimal seed string")
                result[name] = _unsigned(int(item), 128, loc)
        else:
            result[name] = _convert(item, ann, loc, depth + 1, encode, bound)
    _record_domains(cls, result, path)
    return result if encode else cls(**result)


def _union(value, args, path, depth, encode, bound):
    if value is None and _NONE in args:
        return None
    if isinstance(value, dict) and not encode and "tag" in value:
        for ann in args:
            if ann in m._RECORD_TYPES and "tag" in _members(ann) and _members(ann)["tag"][0].default == value["tag"]:
                return _convert(value, ann, path, depth, encode, bound)
    if encode and type(value) in args:
        return _convert(value, type(value), path, depth, encode, bound)
    if type(value) is int and int in args:
        return _convert(value, int, path, depth, encode, bound)
    errors = []
    for ann in args:
        if ann is _NONE:
            continue
        try:
            return _convert(value, ann, path, depth, encode, bound)
        except m.SchemaError as exc:
            errors.append(exc)
    if len(errors) == 1:
        raise errors[0]
    raise _error(path, "does not match any declared type: " + "; ".join(map(str, errors)))


def _convert(value, ann, path, depth, encode, bound=object):
    if depth > _MAX_DEPTH:
        raise _error(path, "maximum record depth exceeded (or cyclic reference)")
    if isinstance(ann, TypeVar):
        ann = bound
    origin, args = get_origin(ann), get_args(ann)
    if origin in (UnionType, Union):
        return _union(value, args, path, depth, encode, bound)
    if origin is Literal:
        if not any(type(value) is type(a) and value == a for a in args):
            raise _error(path, f"expected one of {args}")
        return value
    if (origin or ann) in _RECORDS:
        cls = origin or ann
        return _record(value, cls, args, path, depth, encode)
    if (origin or ann) in _DERIVED_ONLY:
        raise _error(path, f"{(origin or ann).__name__} has no stored JSON form")
    if ann is _MAT3:
        return _matrix(_convert(value, m.Mat3, path, depth, encode), path)
    if ann in (str, _ID, _SHA):
        val = _text(value, path)
        if (ann is _ID and not _ID_RE.fullmatch(val)) or (ann is _SHA and not _SHA_RE.fullmatch(val)):
            raise _error(path, "invalid ID" if ann is _ID else "invalid SHA-256")
        return val
    if ann in (int, bool, _NONE):
        if type(value) is not ann:
            raise _error(path, f"expected {ann.__name__}")
        return value
    if ann is float:
        return _float(value, path)
    if ann is Path:
        if encode:
            if not isinstance(value, Path):
                raise _error(path, "expected Path")
            return _text(str(value), path)
        return Path(_text(value, path))
    if ann is bytes:
        if encode and type(value) is bytes:
            return value.hex()
        if not encode and type(value) is str and _HEX_RE.fullmatch(value):
            return bytes.fromhex(value)
        raise _error(path, "expected canonical hex byte string")
    if origin is tuple:
        return _array(value, args, path, depth, encode, bound)
    if origin is Mapping:
        return _mapping(value, args, path, depth, encode, bound)
    if ann is object:
        return _plain(value, path, depth, encode)
    raise _error(path, f"unsupported contract type {ann}")


def _array(value, args, path, depth, encode, bound):
    if type(value) not in ((tuple, list) if encode else (list,)):
        raise _error(path, "expected array")
    flexible = len(args) == 2 and args[1] is Ellipsis
    if not flexible and len(value) != len(args):
        raise _error(path, f"expected array of length {len(args)}")
    seq = (_convert(v, args[0] if flexible else args[i], pointer_child(path, i), depth + 1, encode, bound) for i, v in enumerate(value))
    return list(seq) if encode else tuple(seq)


def _mapping(value, args, path, depth, encode, bound):
    key_t, val_t = args
    if key_t not in (_ID, str) and get_origin(key_t) is not Literal:
        raise _error(path, f"no JSON map framing for key type {key_t}")
    if not isinstance(value, Mapping) or not encode and type(value) is not dict:
        raise _error(path, "expected object")
    return {_convert(k, key_t, pointer_child(path, k), depth + 1, encode, bound):
            _convert(v, val_t, pointer_child(path, k), depth + 1, encode, bound) for k, v in value.items()}


def _plain(value, path, depth, encode):
    kind = type(value)
    if kind in _RECORDS:
        return _record(value, kind, (), path, depth, encode)
    if kind in _DERIVED_ONLY:
        raise _error(path, f"{kind.__name__} has no stored JSON form")
    if isinstance(value, Mapping):
        return {_text(k, path): _convert(v, object, pointer_child(path, k), depth + 1, encode) for k, v in value.items()}
    if kind in (list, tuple):
        return _array(value, (object, Ellipsis), path, depth, encode, object)
    if kind is str:
        return _text(value, path)
    if kind is float:
        return _float(value, path)
    if kind in (bool, int, _NONE):
        return value
    raise _error(path, f"unsupported JSON value {kind.__name__}")


def _dump(value):
    try:
        payload = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")
    except (ValueError, RecursionError) as exc:
        raise _error("$", f"cannot encode canonical JSON: {exc}") from exc
    if len(payload) > _MAX_BYTES:
        raise _error("$", "canonical payload exceeds size limit")
    return payload


def canonical_bytes(value: object) -> bytes:
    """Normalize declared types and bare numeric Fact values; plain JSON keeps its integer tokens."""
    return _dump(_convert(value, object, "$", 0, True))


def decode(record_type: type[T], payload: bytes) -> T:
    if (get_origin(record_type) or record_type) not in _RECORDS:
        raise _error("$", f"{getattr(record_type, '__name__', record_type)} has no stored JSON form")
    return _convert(_parse(payload), record_type, "$", 0, False)


def decode_layout(payload: bytes) -> Layout:
    return decode(Layout, payload)


def decode_validation(payload: bytes) -> ValidationReport:
    return decode(ValidationReport, payload)


def read_layout(path: Path) -> Layout:
    return decode_layout(_read_bytes(path))


def read_search_config(path: Path) -> SearchConfig:
    return decode(SearchConfig, _read_bytes(path))


def read_evidence(path: Path) -> ValidationEvidence:
    return decode(ValidationEvidence, _read_bytes(path))


def encode_placement(placement: Placement) -> bytes:
    return _dump(_convert(placement, Placement, "$", 0, True))


def _sha(value):
    return sha256(_dump(value)).hexdigest()


def _frame_documents(version, values):
    if type(version) is not int or version != 1:
        raise _error("$/schema_version", "expected schema version 1")
    framing = {"schema_version": version}
    return {
        **{name: {**framing, **{k: _convert(values[k], t, pointer_child("$", k), 0, True)
                               for k, t in members.items()}}
           for name, members in _GROUPED_DOCUMENTS.items()},
        **{name: {**framing, **_convert(values[name], cls, pointer_child("$", name), 0, True)}
           for name, cls in _FLAT_DOCUMENTS.items()},
    }


def input_documents(inputs):
    """Canonical source framing, excluding the stored digest claims."""
    return _frame_documents(inputs.schema_version, {key: getattr(inputs, key) for key in _INPUT_MEMBERS})


_GROUPED_DOCUMENTS = {
    "sources": {"sources": Mapping[_ID, m.SourceRef]},
    "parts": {"enclosure": m.EnclosureDef, "parts": Mapping[_ID, m.PartDef], "wire_profiles": Mapping[_ID, m.WireProfile]},
}
_FLAT_DOCUMENTS = {"schedule": m.Schedule, "rules": m.RuleSet, "approval": m.Approval}
_INPUT_MEMBERS = tuple(k for group in _GROUPED_DOCUMENTS.values() for k in group) + tuple(_FLAT_DOCUMENTS)


def _read_document(path, name):
    obj = _parse(_read_bytes(path))
    loc = str(path)
    if type(obj) is not dict or type(obj.get("schema_version")) is not int or obj["schema_version"] != 1:
        raise _error(loc, "expected integer schema_version 1")
    del obj["schema_version"]
    if name in _FLAT_DOCUMENTS:
        return {name: _convert(obj, _FLAT_DOCUMENTS[name], loc, 0, False)}
    contract = _GROUPED_DOCUMENTS[name]
    if obj.keys() != contract.keys():
        raise _error(loc, f"expected {sorted(contract)}, got {sorted(obj)}")
    return {k: _convert(obj[k], t, pointer_child(loc, k), 0, False) for k, t in contract.items()}


def read_input_documents(root):
    values = {}
    for name in (*_GROUPED_DOCUMENTS, *_FLAT_DOCUMENTS):
        values.update(_read_document(root / (name + ".json"), name))
    docs = _frame_documents(1, values)
    catalogue, schedule, rules, _ = input_digests(docs)
    inputs = Inputs(schema_version=1, **values, catalogue_sha256=catalogue, schedule_sha256=schedule, rules_sha256=rules)
    return inputs, docs


def input_digests(docs):
    return (_sha([docs["parts"], docs["sources"]]), _sha(docs["schedule"]), _sha(docs["rules"]), _sha(docs["approval"]))


def approval_payload_sha256(version_field, data_digests):
    return _sha([version_field, *data_digests[:3]])


def _layout_digest(shape):
    del shape["run"]["runtime_s"]
    return _sha(shape)


def layout_sha256(layout: Layout) -> SHA:
    return _layout_digest(_convert(layout, Layout, "$", 0, True))


def layout_geometry_sha256(inputs: Inputs, layout: Layout) -> SHA:
    catalogue, schedule, rules, _ = input_digests(input_documents(inputs))
    contract = _members(Layout)
    geometry = {key: _convert(getattr(layout, key), contract[key][1], pointer_child("$", key), 0, True)
                for key in ("placement", "routes", "splices")}
    geometry.update(catalogue_sha256=catalogue, schedule_sha256=schedule, rules_sha256=rules)
    return _sha(geometry)


def _code_digest():
    folder = Path(__file__).resolve().parent
    root = folder.parent
    candidates = sorted((*folder.rglob("*.py"), *(folder / "engine").glob("*.mjs"), root / "pyproject.toml"),
                        key=lambda path: path.relative_to(root).as_posix())
    digest = sha256()
    for path in candidates:
        rel = path.relative_to(root).as_posix().encode("utf-8")
        source = path.read_bytes().replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        for blob in (rel, source):
            digest.update(len(blob).to_bytes(8, "big"))
            digest.update(blob)
    return digest.hexdigest()


@cache
def _build_fingerprint():
    versions = [platform.python_implementation(), platform.python_version(), platform.system(), platform.machine()]
    for name in ("numpy", "scipy", "PyMuPDF"):
        try:
            installed = version(name)
        except PackageNotFoundError:
            installed = "absent"
        versions.append(f"{name}={installed}")
    return ";".join(versions)


def run_identity(frozen: FrozenInputs) -> RunIdentity:
    inputs = frozen.inputs
    catalogue, schedule, rules, approval = input_digests(input_documents(inputs))
    if (approval != frozen.approval_sha256
            or inputs.approval.payload_sha256 != approval_payload_sha256(inputs.schema_version, (catalogue, schedule, rules))):
        raise m.ApprovalError("frozen inputs changed after admission")
    return RunIdentity(catalogue, schedule, rules, _code_digest(), approval, _build_fingerprint())


def write_layout(path: Path, layout: Layout) -> SHA:
    holds.require_clear()
    shape = _convert(layout, Layout, "$", 0, True)
    path.write_bytes(_dump(shape))
    return _layout_digest(shape)


def write_validation(path: Path, validation: ValidationReport) -> None:
    try:
        holds.require_clear()
    except m.ApprovalError:
        issue = m.Issue("v1_freeze", "V-1", (), holds.PROJECT_HOLDS, None, None, None, (), None, "project hold active", None)
        check = m.CheckResult("v1_freeze", "V-1", "blocked", (issue,), ())
        expected = ValidationReport(None, None, None, (check,), (), "blocked", "blocked", None, ())
        try:
            payload = _dump(_convert(validation, ValidationReport, "$", 0, True))
        except m.SchemaError as exc:
            raise m.ApprovalError("not the project hold diagnosis") from exc
        if payload != canonical_bytes(expected):
            raise m.ApprovalError("not the project hold diagnosis")
    else:
        payload = _dump(_convert(validation, ValidationReport, "$", 0, True))
    path.write_bytes(payload)
