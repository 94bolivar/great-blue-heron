"""Shared data and public API contracts; see design/ARCHITECTURE.md §§2–5.

Nullable fields are present even when their value is None. A nullable fact
and a fact with a null value are distinct. The codec validates finiteness,
rejects booleans as numbers, and enforces ID, digest and numeric domains that
Python annotations cannot express.

Input digests use the source JSON shape (before geometry normalization), with
each number converted to its declared type, never coercing a float to int.
Hash sorted-key, compact UTF-8 JSON without a BOM, with finite shortest
round-trip floats and negative zero normalized to positive zero. The
catalogue domain is [parts_document, sources_document]; the schedule, rules
and approval each hash their entire document. All documents include
schema_version. Approval's payload domain is [schema_version,
catalogue_sha256, schedule_sha256, rules_sha256] in that order.

Module protocols use unevaluated annotations. Compare signatures as written,
with str(inspect.signature(...)), not with resolved annotation objects.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from math import isfinite
from pathlib import Path
from types import MappingProxyType
from typing import Final, Generic, Iterable, Iterator, Literal, Mapping, Protocol, TypeAlias, TypeVar, get_args

ID: TypeAlias = str
SHA: TypeAlias = str
Vec2: TypeAlias = tuple[float, float]
Vec3: TypeAlias = tuple[float, float, float]
Mat3: TypeAlias = tuple[Vec3, Vec3, Vec3]
JsonScalar: TypeAlias = float | str | bool | None
GeneratorParameter: TypeAlias = float | int | bool | str
T = TypeVar("T")

SourceKind: TypeAlias = Literal[
    "requirement", "decision", "manufacturer_drawing", "manufacturer_spec",
    "retail", "measurement", "user_statement", "project_document", "inference",
]
FactStatus: TypeAlias = Literal[
    "requirement", "approved_decision", "datasheet", "measured", "user_reported",
    "listed", "inferred", "unverified", "conflicting",
]
VolumeKind: TypeAlias = Literal[
    "body", "lug", "fastener", "flange", "board", "mount_seat", "reserve",
    "hot_zone", "external_keepout", "bundle_lane", "portal", "cutout", "free_cell",
]
MountKind: TypeAlias = Literal["plate", "board", "lid", "wall", "support"]
ServiceKind: TypeAlias = Literal[
    "tool", "blade_pull", "carrier_open", "cover_remove", "battery_release",
    "lvd_adjust", "nano_unplug", "nano_lift", "antenna",
    "sd_extract", "switch_reach", "dt_hand", "dt_withdrawal", "restraint",
    "service_loop", "usb_access", "lid_swing", "battery_access", "strap_access",
    "breather_exposure",
]
ServiceClearTo: TypeAlias = Literal["rim", "exterior", "datum"]
MotionKind: TypeAlias = Literal["translate", "hinge"]
RatingQuantity: TypeAlias = Literal[
    "operating_vdc", "continuous_limit_vdc", "interruption_vdc", "current_a",
    "interruption_a", "switching_a", "current_limit_a", "temperature_c",
    "ingress_code", "insulation_mm", "clamp_od_mm", "crimp_awg", "wall_thickness_mm",
    "fault_output_vdc", "make_a", "nuisance_trip_a", "clear_time_s", "operate_time_s",
    "holder_continuous_a", "resistance_ohm",
]
RatingAppliesTo: TypeAlias = Literal["whole_part", "input", "output", "per_circuit", "aggregate", "contact", "panel"]
RatingPurpose: TypeAlias = Literal["limit", "evidence"]
TrimPolicy: TypeAlias = Literal["trim_allowed", "retain"]
PoseSpace: TypeAlias = Literal["enclosure", "worn"]
EdgeKind: TypeAlias = Literal["common", "fuse", "switch", "lvd", "resistor", "isolated_channel"]
PenetrationInterface: TypeAlias = Literal["pg16", "usb_cap", "switch", "breather"]
BearingFace: TypeAlias = Literal["inner", "outer"]
WornVolumeKind: TypeAlias = Literal["external_keepout", "reserve"]
WornFace: TypeAlias = Literal["up", "down", "left", "right", "lid", "floor"]
WornRelation: TypeAlias = Literal["parallel", "antiparallel", "collinear", "perpendicular"]
SolarCondition: TypeAlias = Literal["shade", "worst_sun"]
FanCondition: TypeAlias = Literal["on", "off"]
ThermalLoad: TypeAlias = Literal["no_load", "brightness_cap", "design"]
ThermalInstalledState: TypeAlias = Literal["base_fan_only", "base_fan_with_spreader"]
ThermalStepKind: TypeAlias = Literal["legacy_10min", "steady", "corrected_worst_case", "measure_efficiency"]
CurrentCaseKind: TypeAlias = Literal["upstream_source", "independent_branches", "resistive_limit", "signal"]
CurrentCaseQuestion: TypeAlias = Literal["continuous_enforced", "fuse_sizing", "fault_duty", "closing_inrush"]
ProtectionVerificationKind: TypeAlias = Literal[
    "fault_duty", "closing_inrush", "selectivity", "fuse_loading", "continuous_ampacity",
]
FitReadingKind: TypeAlias = Literal[
    "loop_payout", "service_travel", "hand_off_position", "hand_off_envelope", "external_cable_length",
    "external_cable_od", "panel_fit", "installed_interior", "dt_mated_length", "worn_obstacle_envelope",
]
LayoutTally: TypeAlias = Literal["engineering_only", "include_layout_only"]
ExceptionKind: TypeAlias = Literal["null_value", "operating_vdc_range"]
ExceptionBound: TypeAlias = Literal["min", "max", "code", "condition", "range"]
GateID: TypeAlias = Literal["V-1", "V-2", "V-3", "V-4", "V-5", "V-6", "V-7", "V-8", "V-9", "V-10"]
ReleaseDisposition: TypeAlias = Literal["not_ready", "build_ready"]
CheckOutcome: TypeAlias = Literal["pass", "provisional", "fail", "blocked"]
LayoutGrade: TypeAlias = Literal["failed", "blocked", "layout_provisional", "layout_valid"]
EngineeringGrade: TypeAlias = Literal["failed", "blocked", "provisional", "feasible"]
EvidenceResultCode: TypeAlias = Literal[
    "commissioning", "fault_duty", "closing_inrush", "selectivity",
    "main_fuse_loading", "rating_conformance", "continuous_ampacity", "physical_fit",
]
RouteFailureKind: TypeAlias = Literal["no_path", "work_limit", "invalid_scene"]
SearchStopReason: TypeAlias = Literal["complete", "wall_budget", "attempt_budget", "interrupted"]
JobStage: TypeAlias = Literal["start", "screen", "route", "validate", "refine"]
JobState: TypeAlias = Literal["pending", "done", "rejected", "blocked"]

PART_ROLES: Final[frozenset[ID]] = frozenset({
    "enclosure", "battery", "battery_adapter", "main_fuse", "main_fuse_holder",
    "mount_rail", "master_switch", "lvd", "hv_bar", "gnd_bar", "branch_fuse_block",
    "conv_24v", "conv_9v", "conv_5v", "control_board", "nano", "level_shifter",
    "dfplayer", "fan", "gland_mast", "gland_leg", "gland_key", "gland_bat",
    "usb_passthrough", "breather", "dt8_box", "dt8_harness", "dt6_box",
    "dt6_harness", "dt_contact", "dt_wedge", "dt_cavity_plug", "termination",
    "splice", "resistor", "thermal_mount", "thermal_spreader", "fastener",
    "cover", "harness_clamp", "factory_inline_protection", "factory_connector",
    "strap_button",
})
CONDUCTOR_ROLES: Final[frozenset[ID]] = frozenset({
    "battery_positive", "supply", "return", "branch_positive", "sense", "logic",
    "speaker_plus", "speaker_minus", "shield", "usb",
})
DT8_CAVITIES: Final[tuple[ID, ...]] = ("c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8")
DT6_CAVITIES: Final[tuple[ID, ...]] = DT8_CAVITIES[:6]
POWER_NODES: Final[frozenset[ID]] = frozenset({
    "battery_plus", "battery_minus", "main_fused_plus", "switched_plus",
    "lvd_load_plus", "hv_plus", "gnd_star", "out_24v", "out_9v", "out_5v",
    "nano_vin", "sense_limited", "br_body", "br_neck_head", "br_leg_l", "br_leg_r",
    "audio-return", "logic-return", "nano-return", "key-external-common", "key-gnd",
    "five-body-in-minus", "five-body-in-plus", "five-body-out-minus", "five-body-out-plus",
    "five-input-protected-plus",
    *(f"dt6p-{cavity}" for cavity in DT6_CAVITIES),
    *(f"dt8p-{cavity}" for cavity in DT8_CAVITIES),
})
WALL_IDS: Final[tuple[ID, ...]] = ("X_NEG", "X_POS", "Y_NEG", "Y_POS")
FACE_IDS: Final[tuple[ID, ...]] = (*WALL_IDS, "FLOOR", "LID")
GATE_IDS: Final[tuple[GateID, ...]] = get_args(GateID)
EVIDENCE_CODES: Final[tuple[ID, ...]] = get_args(EvidenceResultCode)
RATING_CONDITION_KEYS: Final[frozenset[ID]] = frozenset({
    "vdc", "vin_vdc", "vin_min_vdc", "vin_max_vdc", "vout_vdc", "test_ambient_c",
    "temperature_min_c", "temperature_max_c", "test_airflow_m_per_s", "load_type",
    "cycles", "nominal_ohm", "capped", "membrane", "duration_s", "current_fraction",
    "time_current_135_pct_s", "time_current_200_pct_s", "regime", "standard",
    "series_configuration", "current_min_a", "current_max_a",
})
THERMAL_TARGET_SUFFIXES: Final[frozenset[ID]] = frozenset({
    "case", "local-air", "accessible-metal", "wearer-back", "exterior", "lid-open-touch",
})

_K = TypeVar("_K")
_V = TypeVar("_V")


class _FrozenMapping(Mapping[_K, _V]):
    """An immutable snapshot compatible with multiprocessing spawn."""

    __slots__ = ("_data",)

    def __init__(self, entries: Iterable[tuple[_K, _V]]) -> None:
        if hasattr(self, "_data"):
            raise AttributeError(f"{type(self).__name__} is already initialized")
        object.__setattr__(self, "_data", MappingProxyType({
            _immutable(key): _immutable(value) for key, value in entries
        }))

    def __setattr__(self, name: str, value: object) -> None:
        raise AttributeError(f"{type(self).__name__} is immutable")

    def __delattr__(self, name: str) -> None:
        raise AttributeError(f"{type(self).__name__} is immutable")

    def __getitem__(self, key: _K) -> _V:
        return self._data[key]

    def __iter__(self) -> Iterator[_K]:
        return iter(self._data)

    def __len__(self) -> int:
        return len(self._data)

    def __repr__(self) -> str:
        return f"{type(self).__name__}({dict(self._data)!r})"

    def __hash__(self) -> int:
        return hash(frozenset(self._data.items()))

    def __reduce__(self) -> tuple[type[_FrozenMapping], tuple[tuple[tuple[_K, _V], ...]]]:
        return type(self), (tuple(self._data.items()),)


_PATH_TYPE = type(Path())
_SCALAR_TYPES = (str, bytes, int, bool, type(None), _PATH_TYPE)


def _immutable(value: object) -> object:
    kind = type(value)
    if kind in _SCALAR_TYPES or kind is _FrozenMapping:
        return value
    if kind is float and isfinite(value):
        return value
    if isinstance(value, Mapping):
        return _FrozenMapping(value.items())
    if kind is tuple:
        for index, item in enumerate(value):
            frozen = _immutable(item)
            if frozen is not item:
                return (*value[:index], frozen, *(_immutable(rest) for rest in value[index + 1:]))
        return value
    if isinstance(value, (list, tuple)):
        return tuple(_immutable(item) for item in value)
    if kind in _RECORD_TYPES:
        return value
    raise TypeError(f"Unsupported record value: {kind.__name__}")


class _ImmutableCollections:
    __slots__ = ()

    def __post_init__(self) -> None:
        for member in fields(self):
            value = getattr(self, member.name)
            frozen = _immutable(value)
            if frozen is not value:
                object.__setattr__(self, member.name, frozen)


class ApprovalError(ValueError):
    """Inputs do not have a valid freeze for this exact payload."""


class SchemaError(ValueError):
    """An input does not satisfy its declared schema."""


class StartConstructionError(ValueError):
    """The declared start could not be constructed within its legalisation bound."""


@dataclass(frozen=True, slots=True)
class SourceRef(_ImmutableCollections):
    id: ID
    kind: SourceKind
    locator: str
    revision: str | None
    note: str


@dataclass(frozen=True, slots=True)
class Fact(_ImmutableCollections, Generic[T]):
    value: T | None
    source_id: ID
    status: FactStatus
    inputs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class Frame(_ImmutableCollections):
    origin_mm: Vec3
    basis: Mat3


@dataclass(frozen=True, slots=True)
class Box(_ImmutableCollections):
    tag: Literal["box"] = field(default="box", init=False)
    lo_mm: Vec3
    hi_mm: Vec3


@dataclass(frozen=True, slots=True)
class Cylinder(_ImmutableCollections):
    tag: Literal["cylinder"] = field(default="cylinder", init=False)
    a_mm: Vec3
    b_mm: Vec3
    radius_mm: float


@dataclass(frozen=True, slots=True)
class Convex(_ImmutableCollections):
    tag: Literal["convex"] = field(default="convex", init=False)
    vertices_mm: tuple[Vec3, ...]
    faces: tuple[tuple[int, ...], ...]


Solid: TypeAlias = Box | Cylinder | Convex


@dataclass(frozen=True, slots=True)
class BoxFacts(_ImmutableCollections):
    tag: Literal["box"] = field(default="box", init=False)
    lo_mm: Fact[Vec3]
    hi_mm: Fact[Vec3]


@dataclass(frozen=True, slots=True)
class CylinderFacts(_ImmutableCollections):
    tag: Literal["cylinder"] = field(default="cylinder", init=False)
    a_mm: Fact[Vec3]
    b_mm: Fact[Vec3]
    radius_mm: Fact[float]


@dataclass(frozen=True, slots=True)
class ConvexFacts(_ImmutableCollections):
    tag: Literal["convex"] = field(default="convex", init=False)
    vertices_mm: Fact[tuple[Vec3, ...]]
    faces: tuple[tuple[int, ...], ...]


SolidFacts: TypeAlias = BoxFacts | CylinderFacts | ConvexFacts


@dataclass(frozen=True, slots=True)
class FrameFacts(_ImmutableCollections):
    origin_mm: Fact[Vec3]
    basis: Fact[Mat3]


@dataclass(frozen=True, slots=True)
class VolumeDef(_ImmutableCollections):
    id: ID
    kind: VolumeKind
    solid: SolidFacts
    inflate_mm: Fact[Vec3] | None
    states: Fact[tuple[ID, ...]]
    owner_terminal: ID | None


@dataclass(frozen=True, slots=True)
class WornVolumeDef(_ImmutableCollections):
    id: ID
    owner_id: ID
    kind: WornVolumeKind
    wall_id: ID | None
    frame: FrameFacts | None
    solid: SolidFacts | None
    unknown: Fact[str] | None
    states: Fact[tuple[ID, ...]]


@dataclass(frozen=True, slots=True)
class MountDef(_ImmutableCollections):
    id: ID
    kind: MountKind
    frame: FrameFacts
    seat_id: ID
    allowed_turns: Fact[tuple[int, ...]]
    support_outline: Fact[tuple[Vec2, ...]]


@dataclass(frozen=True, slots=True)
class HoleDef(_ImmutableCollections):
    id: ID
    centre_mm: Fact[Vec3]
    axis: Fact[Vec3]
    diameter_mm: Fact[float]
    slot_end_mm: Fact[Vec3] | None
    fastener_id: ID | None
    pilot_only: Fact[bool]


@dataclass(frozen=True, slots=True)
class ContactPatch(_ImmutableCollections):
    id: ID
    a_volume_id: ID
    b_volume_id: ID | Literal["@seat", "@terminal"]
    patch: SolidFacts
    normal: Fact[Vec3]
    max_engagement_mm: Fact[float]


@dataclass(frozen=True, slots=True)
class TerminalDef(_ImmutableCollections):
    id: ID
    electrical_node: ID
    contact_mm: Fact[Vec3]
    capacity: Fact[int]
    options: tuple[ExitOption, ...]


@dataclass(frozen=True, slots=True)
class ExitOption(_ImmutableCollections):
    id: ID
    termination_id: ID
    slot: int
    wire_exit_mm: Fact[Vec3]
    outward_axis: Fact[Vec3]
    required_straight_mm: Fact[float]
    allowed_profiles: Fact[tuple[ID, ...]]
    on_stock_mm: Fact[float]
    pre_exit_path_mm: Fact[float]
    occupied_volume_ids: tuple[ID, ...]
    mating_patch_ids: tuple[ID, ...]


@dataclass(frozen=True, slots=True)
class ServiceDef(_ImmutableCollections):
    id: ID
    kind: ServiceKind
    target_id: ID
    state: ID
    reserve_ids: tuple[ID, ...]
    clear_to: ServiceClearTo
    motion_id: ID | None
    axis: Fact[Vec3] | None
    min_travel_mm: Fact[float] | None
    order_after: tuple[ID, ...]


@dataclass(frozen=True, slots=True)
class MotionDef(_ImmutableCollections):
    id: ID
    moving_volume_ids: tuple[ID, ...]
    kind: MotionKind
    origin_mm: Fact[Vec3]
    axis: Fact[Vec3]
    travel_mm: Fact[float] | None
    sweep_rad: Fact[float] | None


@dataclass(frozen=True, slots=True)
class Rating(_ImmutableCollections):
    quantity: RatingQuantity
    applies_to: RatingAppliesTo
    purpose: RatingPurpose
    min: Fact[float] | None
    max: Fact[float] | None
    code: Fact[str] | None
    conditions: Mapping[ID, Fact[JsonScalar]]


@dataclass(frozen=True, slots=True)
class PartDef(_ImmutableCollections):
    id: ID
    mfr: Fact[str]
    mpn: Fact[str]
    reported_brand: Fact[str] | None
    role_tags: Fact[tuple[ID, ...]]
    tolerance_mm: Fact[Vec3]
    rotation_period_turns: Fact[int]
    volumes: tuple[VolumeDef, ...]
    mounts: tuple[MountDef, ...]
    holes: tuple[HoleDef, ...]
    terminals: tuple[TerminalDef, ...]
    services: tuple[ServiceDef, ...]
    motions: tuple[MotionDef, ...]
    contact_patches: tuple[ContactPatch, ...]
    ratings: Mapping[ID, Rating]
    observations: Mapping[ID, Fact[JsonScalar]]
    lead_specs: Mapping[ID, LeadDef]
    internal_edges: tuple[InternalEdge, ...]


@dataclass(frozen=True, slots=True)
class LeadDef(_ImmutableCollections):
    available_mm: Fact[float]
    profile_id: Fact[ID]
    trim_policy: Fact[TrimPolicy]
    factory_terminal: Fact[ID] | None
    retained_instance_ids: tuple[ID, ...]


@dataclass(frozen=True, slots=True)
class WireProfile(_ImmutableCollections):
    id: ID
    awg: Fact[int] | None
    od_mm: Fact[float]
    od_tolerance_mm: Fact[float]
    base_ampacity_a: Fact[float] | None
    insulation: Fact[str]
    bend_multiplier: Fact[float] | None
    voltage_rating_vdc: Fact[float] | None


@dataclass(frozen=True, slots=True)
class EnclosureDef(_ImmutableCollections):
    part_id: Fact[ID]
    outside_size_mm: Fact[Vec3]
    base_free_cells: tuple[VolumeDef, ...]
    lid_free_cells: tuple[VolumeDef, ...]
    fixed_mounts: tuple[MountDef, ...]
    walls: Mapping[ID, WallDef]
    lid_motion: MotionDef
    lid_volume_ids: Fact[tuple[ID, ...]]
    worn_frames: Mapping[ID, FrameFacts]
    worn_keepouts: tuple[WornVolumeDef, ...]
    fixed_poses: Mapping[ID, FixedPose]
    hand_offs: Mapping[ID, HandOffDef]
    contact_patches: tuple[ContactPatch, ...]


@dataclass(frozen=True, slots=True)
class WallDef(_ImmutableCollections):
    id: ID
    mount_id: ID
    shell_volume_ids: Fact[tuple[ID, ...]]
    inner_surface: FrameFacts
    thickness_mm: Fact[tuple[float, float]]
    exterior_scenario_mm: Fact[float]
    drillable_uv: Fact[tuple[Vec2, ...]]
    min_edge_mm: Fact[float]


@dataclass(frozen=True, slots=True)
class FixedPose(_ImmutableCollections):
    frame: FrameFacts
    space: PoseSpace
    moving_with_lid: Fact[bool]


@dataclass(frozen=True, slots=True)
class HandOffDef(_ImmutableCollections):
    instance_id: ID
    reserve_id: ID
    position_mm: Fact[Vec3]
    envelope_mm: Fact[Vec3]
    release_travel_mm: Fact[float] | None
    cable_length_mm: Fact[float]
    cable_od_mm: Fact[float]


@dataclass(frozen=True, slots=True)
class InstanceDef(_ImmutableCollections):
    id: ID
    role: ID
    part_id: Fact[ID]
    mount_ids: Fact[tuple[ID, ...]]


@dataclass(frozen=True, slots=True)
class LandingDef(_ImmutableCollections):
    id: ID
    instance_id: ID
    node_id: ID
    choices: Fact[tuple[Selection, ...]]


@dataclass(frozen=True, slots=True)
class Selection(_ImmutableCollections):
    terminal_id: ID
    exit_option_id: ID
    slot: int


@dataclass(frozen=True, slots=True)
class InternalEdge(_ImmutableCollections):
    a_node: ID
    b_node: ID
    kind: EdgeKind
    rating_ids: tuple[ID, ...]
    condition: Fact[ID] | None


@dataclass(frozen=True, slots=True)
class ConductorDef(_ImmutableCollections):
    id: ID
    a_landing_id: ID
    b_landing_id: ID
    role: Fact[ID]
    profile_id: Fact[ID]
    colour: Fact[str]
    via: Fact[tuple[ID, ...]]
    splice_part_ids: Fact[tuple[ID, ...]]
    paired_return_id: Fact[ID]
    current_case_ids: Fact[tuple[ID, ...]]


@dataclass(frozen=True, slots=True)
class BranchDef(_ImmutableCollections):
    id: ID
    fuse_instance_id: ID
    pair_candidates: Fact[tuple[tuple[ID, ID], ...]]
    fuse_rating_a: Fact[float]
    load_node_id: ID


@dataclass(frozen=True, slots=True)
class DtAssembly(_ImmutableCollections):
    housing_instance_id: ID
    wedge_instance_id: Fact[ID]
    contacts_by_cavity: Mapping[ID, Fact[ID]]
    plugs_by_cavity: Mapping[ID, Fact[ID]]
    outside_profile_by_cavity: Mapping[ID, Fact[ID]]


@dataclass(frozen=True, slots=True)
class Schedule(_ImmutableCollections):
    instances: Mapping[ID, InstanceDef]
    landings: Mapping[ID, LandingDef]
    conductors: Mapping[ID, ConductorDef]
    branches: Mapping[ID, BranchDef]
    fixed_connections: tuple[InternalEdge, ...]
    dt_assemblies: Mapping[ID, DtAssembly]


@dataclass(frozen=True, slots=True)
class PenetrationDef(_ImmutableCollections):
    instance_id: ID
    role: ID
    interface: Fact[PenetrationInterface]
    permitted_worn_faces: Fact[tuple[WornFace, ...]]
    cutout_id: ID
    portal_id: ID | None
    service_ids: tuple[ID, ...]
    wall_thickness_mm: Fact[tuple[float, float]]
    bearing_face: Fact[BearingFace]
    installed_interior_mm: Fact[Vec3]
    cutout_flat_u_mm: Fact[float] | None


@dataclass(frozen=True, slots=True)
class BundleDef(_ImmutableCollections):
    id: ID
    mount_instance_id: ID
    local_lane_volume_ids: tuple[ID, ...]
    member_ids: Fact[tuple[ID, ...]]
    # No fact means unsleeved; Fact(value=None, ...) means an unknown sleeve OD.
    sleeve_od_mm: Fact[float] | None
    pack_limit_mm: Fact[float]
    clamp_distance_mm: Fact[float] | None


@dataclass(frozen=True, slots=True)
class LoopDef(_ImmutableCollections):
    id: ID
    gland_id: ID
    members: Fact[tuple[ID, ...]]
    reserve_id: ID
    min_extra_mm: Fact[float]
    min_recoverable_mm: Fact[float]
    # None represents the omitted key for non-mast loops, never JSON null.
    clamp_max_mm: Fact[float] | None = None


@dataclass(frozen=True, slots=True)
class WaypointDef(_ImmutableCollections):
    id: ID
    mount_instance_id: ID
    conductor_id: ID
    local_axis: Fact[Vec3]
    local_station_mm: Fact[Vec3]
    straight_before_mm: Fact[float]
    straight_after_mm: Fact[float]
    portal_id: ID | None
    bundle_id: ID | None


@dataclass(frozen=True, slots=True)
class ThermalPlan(_ImmutableCollections):
    id: ID
    installed_state: Fact[ThermalInstalledState]
    required_instance_ids: Fact[tuple[ID, ...]]
    hot_zone_ids: Fact[tuple[ID, ...]]
    contact_checks: tuple[ContactCheck, ...]
    orientation_checks: tuple[OrientationCheck, ...]
    required_reserve_ids: Fact[tuple[ID, ...]]
    reserve_occupant_ids: Mapping[ID, Fact[tuple[ID, ...]]]
    rationale: Fact[str]
    steps: Mapping[ID, ThermalStep]
    estimates: tuple[ThermalEstimate, ...]


@dataclass(frozen=True, slots=True)
class OrientationCheck(_ImmutableCollections):
    instance_id: ID
    local_axis: Fact[Vec3]
    worn_relation: Fact[WornRelation]
    max_deviation_rad: Fact[float]


@dataclass(frozen=True, slots=True)
class ContactCheck(_ImmutableCollections):
    a_face_id: ID
    b_face_id: ID
    match_axis: Fact[Vec3]
    overlap_min_mm2: Fact[float]
    gap_range_mm: Fact[tuple[float, float]]


@dataclass(frozen=True, slots=True)
class ThermalConditions(_ImmutableCollections):
    ambient_c: Fact[float]
    solar: Fact[SolarCondition]
    fan: Fact[FanCondition]
    load: Fact[ThermalLoad]
    load_w: Fact[float]
    back_blocked: Fact[bool]
    still_air: Fact[bool]
    efficiency: Fact[float]


@dataclass(frozen=True, slots=True)
class ThermalEstimate(_ImmutableCollections):
    target_id: ID
    conditions: ThermalConditions
    estimate_c: Fact[float]
    range_c: Fact[tuple[float, float]]


@dataclass(frozen=True, slots=True)
class ThermalStep(_ImmutableCollections):
    id: ID
    kind: ThermalStepKind
    conditions: ThermalConditions
    duration_s: Fact[float] | None
    steady_criterion: Fact[str] | None
    abort_case_c: Fact[float]
    target_limits: Mapping[ID, Fact[float]]
    touch_criteria_ids: tuple[ID, ...]


@dataclass(frozen=True, slots=True)
class ThermalReading(_ImmutableCollections):
    step_id: ID
    conditions: ThermalConditions
    duration_s: Fact[float]
    achieved_steady: Fact[bool]
    aborted: Fact[bool]
    peaks_c: Mapping[ID, Fact[float]]
    measured_efficiency: Fact[float]
    final_window_s: Fact[float] | None
    final_rise_c: Mapping[ID, Fact[float]]


@dataclass(frozen=True, slots=True)
class TouchCriterion(_ImmutableCollections):
    id: ID
    material: Fact[str]
    target_ids: Fact[tuple[ID, ...]]
    contact_duration_s: Fact[float]
    area_fraction_upper: Fact[float]
    max_c: Fact[float]
    approval_source_id: ID | None


@dataclass(frozen=True, slots=True)
class ValidationEvidence(_ImmutableCollections):
    layout_geometry_sha256: SHA
    sources: Mapping[ID, SourceRef]
    thermal_readings: tuple[ThermalReading, ...]
    protection_verifications: Mapping[ID, ProtectionVerification]
    fit_readings: tuple[FitReading, ...]


@dataclass(frozen=True, slots=True)
class FitReading(_ImmutableCollections):
    kind: FitReadingKind
    target_id: ID
    state_id: ID
    value: Fact[float | Vec3 | bool | SolidFacts]


@dataclass(frozen=True, slots=True)
class CurrentCase(_ImmutableCollections):
    id: ID
    kind: CurrentCaseKind
    question: CurrentCaseQuestion
    limiter_ids: Fact[tuple[ID, ...]]
    voltage_range_vdc: Fact[tuple[float, float]]
    bound_a: Fact[float]
    duration_s: Fact[float] | None
    fault_estimate_a: Fact[float] | None
    method: Fact[str]
    conditions: Mapping[ID, Fact[JsonScalar]]


@dataclass(frozen=True, slots=True)
class DerateDef(_ImmutableCollections):
    id: ID
    profile_ids: Fact[tuple[ID, ...]]
    bundle_ids: Fact[tuple[ID, ...]]
    temperature_range_c: Fact[tuple[float, float]]
    factor: Fact[float]


@dataclass(frozen=True, slots=True)
class ProtectionPlan(_ImmutableCollections):
    main_fuse_instance_id: ID
    main_holder_instance_id: ID
    switch_instance_id: ID
    continuous_design_a: Fact[float]
    fuse_temperature_range_c: Fact[tuple[float, float]]
    fuse_continuous_fraction: Fact[float]
    temperature_loading_factor: Fact[float]
    fault_range_a: Fact[tuple[float, float]]
    closing_waveform_bound_id: Fact[ID]
    selectivity_order: Fact[tuple[ID, ID]]
    selective_current_range_a: Fact[tuple[float, float]]
    characteristic_source_ids: Fact[tuple[ID, ...]]
    layout_derate_factor: Fact[float]
    closed_box_derate_factor: Fact[float]


@dataclass(frozen=True, slots=True)
class ProtectionVerification(_ImmutableCollections):
    id: ID
    kind: ProtectionVerificationKind
    source_id: ID
    bounds: Mapping[ID, Fact[float]]
    qualified: Fact[bool]
    limiter_id: ID | None


@dataclass(frozen=True, slots=True)
class RuleSet(_ImmutableCollections):
    id: ID
    limits: Mapping[ID, Fact[float]]
    current_cases: Mapping[ID, CurrentCase]
    derates: Mapping[ID, DerateDef]
    protection: ProtectionPlan
    penetrations: Mapping[ID, PenetrationDef]
    waypoints: Mapping[ID, WaypointDef]
    bundles: Mapping[ID, BundleDef]
    loops: Mapping[ID, LoopDef]
    thermal: ThermalPlan
    touch_criteria: Mapping[ID, TouchCriterion]
    assembly_states: Fact[tuple[ID, ...]]
    connector_pins: Mapping[ID, Fact[ID]]
    layout_tally: Fact[LayoutTally]


@dataclass(frozen=True, slots=True)
class ExceptionScope(_ImmutableCollections):
    quantity: ID
    applies_to: ID
    bound: ExceptionBound
    condition_key: ID | None
    source_id: ID
    required_range: tuple[float, float] | None


@dataclass(frozen=True, slots=True)
class ApprovedException(_ImmutableCollections):
    kind: ExceptionKind
    instance_id: ID
    part_id: ID
    mfr: str
    mpn: str
    decision_source_id: ID
    decision_revision: str
    scopes: tuple[ExceptionScope, ...]


@dataclass(frozen=True, slots=True)
class Approval(_ImmutableCollections):
    frozen: bool
    payload_sha256: SHA | None
    written_source_ids: tuple[ID, ...]
    open_ids: tuple[ID, ...]
    selection_approvals: Mapping[ID, ID]
    exceptions: Mapping[ID, ApprovedException]
    assumed_panel_fit: Mapping[ID, ID]


@dataclass(frozen=True, slots=True)
class Inputs(_ImmutableCollections):
    schema_version: int
    sources: Mapping[ID, SourceRef]
    enclosure: EnclosureDef
    parts: Mapping[ID, PartDef]
    wire_profiles: Mapping[ID, WireProfile]
    schedule: Schedule
    rules: RuleSet
    approval: Approval
    catalogue_sha256: SHA
    schedule_sha256: SHA
    rules_sha256: SHA


@dataclass(frozen=True, slots=True)
class FrozenInputs(_ImmutableCollections):
    inputs: Inputs
    approval_sha256: SHA


@dataclass(frozen=True, slots=True)
class ReleaseAssessment(_ImmutableCollections):
    layout_sha256: SHA
    validation_sha256: SHA
    gate_evidence: Mapping[GateID, ID]
    disposition: ReleaseDisposition
    reviewer_source_id: ID | None


@dataclass(frozen=True, slots=True)
class Pose(_ImmutableCollections):
    mount_id: ID
    u_mm: float
    v_mm: float
    turn: int


@dataclass(frozen=True, slots=True)
class Placement(_ImmutableCollections):
    up_side: ID
    poses: Mapping[ID, Pose]
    assignments: Mapping[ID, Selection]
    branch_pairs: Mapping[ID, tuple[ID, ID]]


@dataclass(frozen=True, slots=True)
class Straight(_ImmutableCollections):
    tag: Literal["line"] = field(default="line", init=False)
    a_mm: Vec3
    b_mm: Vec3


@dataclass(frozen=True, slots=True)
class Arc(_ImmutableCollections):
    tag: Literal["arc"] = field(default="arc", init=False)
    centre_mm: Vec3
    radial0: Vec3
    tangent0: Vec3
    radius_mm: float
    sweep_rad: float


Piece: TypeAlias = Straight | Arc


@dataclass(frozen=True, slots=True)
class Tube(_ImmutableCollections):
    piece: Piece
    radius_mm: float


@dataclass(frozen=True, slots=True)
class TerminalRef(_ImmutableCollections):
    instance_id: ID
    terminal_id: ID
    option_id: ID
    slot: int


@dataclass(frozen=True, slots=True)
class Span(_ImmutableCollections):
    a: TerminalRef
    b: TerminalRef
    profile_id: ID
    pieces: tuple[Piece, ...]


@dataclass(frozen=True, slots=True)
class SplicePlacement(_ImmutableCollections):
    id: ID
    conductor_id: ID
    part_id: ID
    origin_mm: Vec3
    basis: Mat3


@dataclass(frozen=True, slots=True)
class RouteInterval(_ImmutableCollections):
    id: ID
    span_index: int
    s0_mm: float
    s1_mm: float


@dataclass(frozen=True, slots=True)
class LoopWitness(_ImmutableCollections):
    loop: RouteInterval
    payout_mm: float
    axis: Vec3
    translating_piece_indices: tuple[int, ...]
    payout_straight_index: int


@dataclass(frozen=True, slots=True)
class Route(_ImmutableCollections):
    conductor_id: ID
    spans: tuple[Span, ...]
    splice_ids: tuple[ID, ...]
    bundle_intervals: tuple[RouteInterval, ...]
    loop_witnesses: tuple[LoopWitness, ...]


@dataclass(frozen=True, slots=True)
class RunIdentity(_ImmutableCollections):
    catalogue_sha256: SHA
    schedule_sha256: SHA
    rules_sha256: SHA
    code_sha256: SHA
    approval_sha256: SHA
    build_fingerprint: str


@dataclass(frozen=True, slots=True)
class StartRecipe(_ImmutableCollections):
    index: int
    generator: ID
    version: str
    parameters: Mapping[ID, GeneratorParameter]
    seed: int | Literal["deterministic"]
    identity: RunIdentity


@dataclass(frozen=True, slots=True)
class StartProvenance(_ImmutableCollections):
    recipe: StartRecipe
    start_sha256: SHA


@dataclass(frozen=True, slots=True)
class RunInfo(_ImmutableCollections):
    identity: RunIdentity
    scenario_id: ID
    run_seed: int
    start: StartProvenance
    runtime_s: float
    candidate_id: ID
    search_config_sha256: SHA


@dataclass(frozen=True, slots=True)
class Layout(_ImmutableCollections):
    schema_version: int
    placement: Placement
    routes: Mapping[ID, Route]
    splices: Mapping[ID, SplicePlacement]
    run: RunInfo


@dataclass(frozen=True, slots=True)
class PlacedVolume(_ImmutableCollections):
    key: ID
    owner: ID
    kind: ID
    frame: Frame
    solid: Solid
    inflate_mm: Vec3
    states: tuple[ID, ...]
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class ResolvedTerminal(_ImmutableCollections):
    ref: TerminalRef
    point_mm: Vec3
    outward_axis: Vec3
    required_straight_mm: float
    stock_mm: float
    pre_exit_path_mm: float
    volume_keys: tuple[ID, ...]
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class ResolvedPatch(_ImmutableCollections):
    id: ID
    a_key: ID
    b_key: ID
    frame: Frame
    solid: Solid
    normal: Vec3
    max_engagement_mm: float
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class ResolvedProvenance(_ImmutableCollections):
    status: FactStatus
    source_ids: tuple[ID, ...]
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class ResolvedMotion(_ImmutableCollections):
    kind: MotionKind
    moving_volume_keys: tuple[ID, ...]
    origin_mm: Vec3
    axis: Vec3
    travel_mm: float | None
    sweep_rad: float | None
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class Scene(_ImmutableCollections):
    inputs: Inputs
    placement: Placement
    frames: Mapping[ID, Frame]
    solids: Mapping[ID, PlacedVolume]
    free_cells: tuple[PlacedVolume, ...]
    terminals: Mapping[TerminalRef, ResolvedTerminal]
    services: Mapping[ID, ServiceDef]
    motions: Mapping[ID, ResolvedMotion]
    contact_patches: tuple[ResolvedPatch, ...]
    portals: Mapping[ID, PlacedVolume]
    splices: Mapping[ID, SplicePlacement]
    unresolved_worn: Mapping[ID, WornVolumeDef]
    provenance: Mapping[str, ResolvedProvenance]


@dataclass(frozen=True, slots=True)
class IntervalBound(_ImmutableCollections):
    lo: float
    hi: float


@dataclass(frozen=True, slots=True)
class RatingFinding(_ImmutableCollections):
    instance_id: ID
    scope: ExceptionScope
    documented: IntervalBound | None
    required: IntervalBound | None
    outcome: CheckOutcome


@dataclass(frozen=True, slots=True)
class Issue(_ImmutableCollections):
    code: ID
    gate: GateID
    requirements: tuple[ID, ...]
    subject_ids: tuple[ID, ...]
    observed: IntervalBound | None
    limit: float | None
    unit: str | None
    fact_refs: tuple[str, ...]
    point_mm: Vec3 | None
    message: str
    rating: RatingFinding | None


@dataclass(frozen=True, slots=True)
class CheckResult(_ImmutableCollections):
    code: ID
    gate: GateID
    outcome: CheckOutcome
    evidence: tuple[Issue, ...]
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class ValidationReport(_ImmutableCollections):
    layout_sha256: SHA | None
    identity: RunIdentity | None
    evidence_sha256: SHA | None
    layout_results: tuple[CheckResult, ...]
    # In this sequence CheckResult.code is limited to EVIDENCE_CODES.
    evidence_results: tuple[CheckResult, ...]
    layout_grade: LayoutGrade
    engineering_grade: EngineeringGrade
    metrics: Metrics | None
    cut_lengths: tuple[CutLength, ...]


@dataclass(frozen=True, slots=True)
class RouteConfig(_ImmutableCollections):
    max_expansions: int
    max_reorders: int
    max_ripups: int
    grid_pitches_mm: tuple[float, ...]
    candidate_limit: int


@dataclass(frozen=True, slots=True)
class RouteResult(_ImmutableCollections):
    routes: Mapping[ID, Route]
    splices: Mapping[ID, SplicePlacement]
    failure: RouteFailure | None
    work: int


@dataclass(frozen=True, slots=True)
class RouteFailure(_ImmutableCollections):
    kind: RouteFailureKind
    conductor_id: ID | None
    blocker_ids: tuple[ID, ...]
    position_mm: Vec3 | None
    detail: str


@dataclass(frozen=True, slots=True)
class DiversityPolicy(_ImmutableCollections):
    cell_mm: float
    board_cell_mm: float
    min_changed: int
    min_body_changed: int


@dataclass(frozen=True, slots=True)
class ScreenResult(_ImmutableCollections):
    rejected: bool
    issues: tuple[Issue, ...]
    lower_bounds: Mapping[ID, float]
    priority: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class GeneratorSpec(_ImmutableCollections):
    generator: ID
    version: str
    parameters: Mapping[ID, GeneratorParameter]
    share: int


@dataclass(frozen=True, slots=True)
class SearchConfig(_ImmutableCollections):
    seed: int
    min_starts: int
    max_attempts: int
    full_route_limit: int
    validation_refinement_limit: int
    route: RouteConfig
    diversity: DiversityPolicy
    generators: tuple[GeneratorSpec, ...]
    scenario_id: ID


@dataclass(frozen=True, slots=True)
class SearchResult(_ImmutableCollections):
    ranked: tuple[Layout, ...]
    provisional: tuple[Layout, ...]
    diagnostic: tuple[Layout, ...]
    completed_starts: int
    stage_counts: Mapping[ID, int]
    runtime_s: float
    checkpoint_path: Path
    stop_reason: SearchStopReason


@dataclass(frozen=True, slots=True)
class JobRecord(_ImmutableCollections):
    id: ID
    start_index: int
    parent_id: ID | None
    stage: JobStage
    state: JobState
    payload: bytes | None
    work: int


@dataclass(frozen=True, slots=True)
class CheckpointState(_ImmutableCollections):
    identity: RunIdentity
    config: SearchConfig
    next_index: int
    starts: tuple[StartProvenance, ...]
    jobs: tuple[JobRecord, ...]
    runtime_s: float


@dataclass(frozen=True, slots=True)
class ValidationContext(_ImmutableCollections):
    inputs: Inputs
    layout: Layout
    scene: Scene | None
    evidence: ValidationEvidence | None


@dataclass(frozen=True, slots=True)
class GapSummary(_ImmutableCollections):
    body_gap_nominal_min_mm: float | None
    body_gap_inflated_min_mm: float | None
    body_gap_inflated_mean_mm: float | None
    tool_min_mm: float | None
    service_min_mm: float | None
    wire_gap_min_mm: float | None
    wire_gap_mean_mm: float | None
    contacts_3d: int
    hot_zone_mm: Mapping[ID, IntervalBound]
    unfused_battery_plus_mm: IntervalBound | None
    fact_refs: Mapping[ID, tuple[str, ...]]


@dataclass(frozen=True, slots=True)
class Metrics(_ImmutableCollections):
    wire_total_mm: float
    wire_inside_mm: float
    wire_outside_mm: float
    bends: int
    plan_crossings: int
    contacts_3d: int
    wire_gap_min_mm: float | None
    wire_gap_mean_mm: float | None
    body_gap_nominal_min_mm: float | None
    body_gap_inflated_min_mm: float | None
    body_gap_inflated_mean_mm: float | None
    tool_min_mm: float | None
    service_min_mm: float | None
    hot_zone_mm: Mapping[ID, IntervalBound]
    unfused_battery_plus_mm: IntervalBound | None
    splice_count: int
    fact_refs: Mapping[ID, tuple[str, ...]]


@dataclass(frozen=True, slots=True)
class CutFactors(_ImmutableCollections):
    conductor_id: ID
    span_index: int
    routed_inside_mm: float
    external_mm: Fact[float]
    stock_mm: tuple[Fact[float], ...]
    slack_not_in_route_mm: Fact[float]


@dataclass(frozen=True, slots=True)
class CutLength(_ImmutableCollections):
    conductor_id: ID
    span_index: int
    routed_inside_mm: float
    cut_mm: float | None
    fact_refs: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class DrawingArtifacts(_ImmutableCollections):
    svg: Path
    pdf: Path
    png: Path
    svg_sha256: SHA


@dataclass(frozen=True, slots=True)
class ComparisonRow(_ImmutableCollections):
    label: str
    source_id: ID
    rules_note: str
    values: Mapping[ID, float | None]


class HoldsProtocol(Protocol):
    @staticmethod
    def require_clear() -> None: ...


class CatalogueProtocol(Protocol):
    @staticmethod
    def load_inputs(root: Path) -> Inputs: ...
    @staticmethod
    def compile_schedule(inputs: Inputs) -> Schedule: ...
    @staticmethod
    def require_freeze(inputs: Inputs) -> FrozenInputs: ...
    @staticmethod
    def match_exception(inputs: Inputs, instance_id: ID, scope: ExceptionScope) -> ApprovedException | None: ...


class CodecProtocol(Protocol):
    @staticmethod
    def decode(record_type: type[T], payload: bytes) -> T: ...
    @staticmethod
    def decode_layout(payload: bytes) -> Layout: ...
    @staticmethod
    def decode_validation(payload: bytes) -> ValidationReport: ...
    @staticmethod
    def read_layout(path: Path) -> Layout: ...
    @staticmethod
    def write_layout(path: Path, layout: Layout) -> SHA: ...
    @staticmethod
    def encode_placement(placement: Placement) -> bytes: ...
    @staticmethod
    def write_validation(path: Path, validation: ValidationReport) -> None: ...
    @staticmethod
    def read_search_config(path: Path) -> SearchConfig: ...
    @staticmethod
    def read_evidence(path: Path) -> ValidationEvidence: ...
    @staticmethod
    def run_identity(frozen: FrozenInputs) -> RunIdentity: ...
    @staticmethod
    def canonical_bytes(value: object) -> bytes: ...
    @staticmethod
    def layout_sha256(layout: Layout) -> SHA: ...
    @staticmethod
    def layout_geometry_sha256(inputs: Inputs, layout: Layout) -> SHA: ...


class GeometryProtocol(Protocol):
    @staticmethod
    def transform(frame: Frame, point_mm: Vec3) -> Vec3: ...
    @staticmethod
    def compose(parent: Frame, child: Frame) -> Frame: ...
    @staticmethod
    def point(piece: Piece, t: float) -> Vec3: ...
    @staticmethod
    def tangent(piece: Piece, t: float) -> Vec3: ...
    @staticmethod
    def length(piece: Piece) -> float: ...
    @staticmethod
    def bounds(piece: Piece | PlacedVolume) -> Box: ...
    @staticmethod
    def volume_gap(a: PlacedVolume, b: PlacedVolume, *, inflated: bool) -> IntervalBound: ...
    @staticmethod
    def curve_gap(a: Tube, b: Tube | PlacedVolume, *, inflate_solid: bool = True) -> IntervalBound: ...
    @staticmethod
    def contained(volume: PlacedVolume, free: tuple[PlacedVolume, ...], *, inflated: bool = True) -> IntervalBound: ...
    @staticmethod
    def sweep_gap(
        moving: tuple[PlacedVolume | Tube, ...], motion: ResolvedMotion, obstacles: tuple[PlacedVolume | Tube, ...],
    ) -> IntervalBound: ...
    @staticmethod
    def clip_arclength(piece: Piece, regions: tuple[PlacedVolume, ...], *, radius_mm: float = 0) -> IntervalBound: ...


class SceneProtocol(Protocol):
    @staticmethod
    def build_scene(inputs: Inputs, placement: Placement, splices: Mapping[ID, SplicePlacement]) -> Scene: ...
    @staticmethod
    def add_splices(scene: Scene, splices: Mapping[ID, SplicePlacement]) -> Scene: ...


class RouterProtocol(Protocol):
    @staticmethod
    def route_layout(frozen: FrozenInputs, placement: Placement, config: RouteConfig, seed: int) -> RouteResult: ...


class StartsProtocol(Protocol):
    @staticmethod
    def generate_start(frozen: FrozenInputs, recipe: StartRecipe) -> Placement: ...
    @staticmethod
    def replay_start(frozen: FrozenInputs, provenance: StartProvenance) -> Placement: ...
    @staticmethod
    def is_distinct(inputs: Inputs, a: Placement, b: Placement, policy: DiversityPolicy) -> bool: ...


class Checkpoint(Protocol):
    def commit_batch(
        self, next_index: int, starts: tuple[StartProvenance, ...], jobs: tuple[JobRecord, ...], runtime_s: float,
    ) -> None: ...
    def read_state(self) -> CheckpointState: ...
    def close(self) -> None: ...


class CheckpointProtocol(Protocol):
    @staticmethod
    def open_run(path: Path, identity: RunIdentity, config: SearchConfig, *, resume: bool) -> Checkpoint: ...


class SearchProtocol(Protocol):
    @staticmethod
    def screen(frozen: FrozenInputs, placement: Placement) -> ScreenResult: ...
    @staticmethod
    def default_config(seed: int, scenario_id: ID) -> SearchConfig: ...
    @staticmethod
    def start_recipe(identity: RunIdentity, config: SearchConfig, index: int) -> StartRecipe: ...
    @staticmethod
    def run(
        frozen: FrozenInputs, config: SearchConfig, checkpoint: Path, *, workers: int = 6,
        wall_budget_s: float | None = None, resume: bool = False,
    ) -> SearchResult: ...
    @staticmethod
    def load_result(frozen: FrozenInputs, checkpoint: Path) -> tuple[SearchResult, tuple[ValidationReport, ...]]: ...
    @staticmethod
    def verify_lineage(frozen: FrozenInputs, layout: Layout, checkpoint: Path, *, wires: bool = False) -> StartProvenance: ...


class ValidatorProtocol(Protocol):
    @staticmethod
    def validate(inputs: Inputs, layout: Layout, *, evidence: ValidationEvidence | None = None) -> ValidationReport: ...
    @staticmethod
    def validate_traceability(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_containment(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_body_gaps(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_board_mounts(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_reserved_volumes(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_thermal_interfaces(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_thermal_orientation(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_sealing(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_hot_zones(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_commissioning_plan(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_commissioning(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_worn_walls(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_external_zones(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_battery_mount(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_penetrations(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_route_primitives(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_terminations(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_bend_radii(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_route_topology(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_wire_obstacles(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_wire_gaps(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_routed_schedule(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_fuse_isolation(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_unfused_run(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_protection(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_rating_conformance(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_continuous_ampacity(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_physical_fit(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_main_fuse_rating(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_main_fuse_loading(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_fault_duty(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_closing_inrush(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_selectivity(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_return_gauges(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_power_topology(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_dt_termination(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_lead_lengths(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_tool_paths(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_fuse_service(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_nano_service(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_sd_service(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_lvd_service(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_service_loops(ctx: ValidationContext) -> CheckResult: ...
    @staticmethod
    def validate_lid_service(ctx: ValidationContext) -> CheckResult: ...


class MetricsProtocol(Protocol):
    @staticmethod
    def measure(scene: Scene, layout: Layout, gaps: GapSummary) -> Metrics: ...
    @staticmethod
    def cut_lengths(factors: tuple[CutFactors, ...]) -> tuple[CutLength, ...]: ...


class DrawingProtocol(Protocol):
    @staticmethod
    def render_svg(
        inputs: Inputs, layout: Layout, *, scale: float, checkpoint: Path | None = None,
        evidence: ValidationEvidence | None = None,
    ) -> bytes: ...
    @staticmethod
    def export_views(
        inputs: Inputs, layout: Layout, svg: bytes, output_stem: Path, *, scale: float, dpi: int = 300,
        checkpoint: Path | None = None, evidence: ValidationEvidence | None = None,
    ) -> DrawingArtifacts: ...


class ReportProtocol(Protocol):
    @staticmethod
    def write_report(
        inputs: Inputs, checkpoint: Path, comparisons: tuple[ComparisonRow, ...], output: Path, *,
        evidence: tuple[ValidationEvidence, ...] = (),
    ) -> None: ...


class CliProtocol(Protocol):
    @staticmethod
    def main(argv: tuple[str, ...] | None = None) -> int: ...


_RECORD_TYPES = frozenset(
    cls for cls in globals().values() if isinstance(cls, type) and cls.__base__ is _ImmutableCollections
)

_SUPPLY_RATING = ("validate_protection", "validate_rating_conformance")
RATING_CONSUMERS: Final[Mapping[tuple[ID, ID], tuple[ID, ...]]] = _FrozenMapping({
    ("current_a", "whole_part"): ("validate_main_fuse_rating", *_SUPPLY_RATING),
    ("interruption_vdc", "whole_part"): ("validate_main_fuse_rating",),
    ("operating_vdc", "whole_part"): ("validate_main_fuse_rating",),
    ("interruption_a", "whole_part"): ("validate_fault_duty",),
    ("interruption_a", "per_circuit"): ("validate_fault_duty",),
    ("make_a", "whole_part"): ("validate_closing_inrush",),
    ("nuisance_trip_a", "whole_part"): ("validate_closing_inrush",),
    ("clear_time_s", "whole_part"): ("validate_selectivity",),
    ("operate_time_s", "whole_part"): ("validate_selectivity",),
    ("holder_continuous_a", "whole_part"): ("validate_main_fuse_loading",),
    ("resistance_ohm", "whole_part"): ("validate_power_topology", "validate_protection"),
    ("operating_vdc", "input"): _SUPPLY_RATING,
    ("operating_vdc", "output"): _SUPPLY_RATING,
    ("fault_output_vdc", "output"): ("validate_rating_conformance",),
    ("current_a", "per_circuit"): _SUPPLY_RATING,
    ("current_a", "aggregate"): _SUPPLY_RATING,
    ("current_a", "contact"): (*_SUPPLY_RATING, "validate_dt_termination"),
    ("switching_a", "whole_part"): _SUPPLY_RATING,
    ("current_limit_a", "input"): _SUPPLY_RATING,
    ("current_limit_a", "output"): _SUPPLY_RATING,
    ("current_limit_a", "whole_part"): _SUPPLY_RATING,
    ("insulation_mm", "contact"): ("validate_dt_termination",),
    ("crimp_awg", "contact"): ("validate_dt_termination",),
    ("wall_thickness_mm", "panel"): ("validate_penetrations",),
    ("clamp_od_mm", "contact"): ("validate_penetrations",),
    ("ingress_code", "whole_part"): ("validate_penetrations", "validate_sealing"),
    ("temperature_c", "whole_part"): ("validate_commissioning",),
    ("continuous_limit_vdc", "input"): ("validate_protection",),
}.items())
