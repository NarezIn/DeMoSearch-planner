"""
Route file format (the contract with the programs that write route files) and validation.

The route JSON is the planner's only input about the wall. hold_detection
writes it: its 3D pipeline returns schema 5.0 scenes, and its extract_holds
module (hold_detection.scene.extract_holds, formerly in the retired
mesh-processing repo) wrote the 0.1 wallC scans. Schema 5.0 merged 0.1 with
hold_detection's old 4.0 format; see docs/route_format.md. This module defines
the formats the planner reads (0.1 and 5.0) as Pydantic models, checks every
file on load, and fails loudly with readable messages when something looks
wrong (missing field, wrong units, unknown schema_version, broken sign
conventions). It also resolves missing or
unreliable grip features to the documented defaults and records which holds
used them.

Run ``python -m planner.schema`` to regenerate schemas/route.schema.json.
"""

from __future__ import annotations

import json
import math
import warnings
from dataclasses import dataclass, field
from pathlib import Path
from typing import Annotated, Literal, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter, ValidationError, field_validator

from planner.config import HoldDefaults, PlannerConfig

SUPPORTED_SCHEMA_VERSIONS: tuple[str, ...] = ("0.1", "5.0")

# Grip features: nullable hold fields that fall back to defaults when missing.
GRIP_FIELDS: tuple[str, ...] = ("facing", "slope_deg", "incut_angle_deg", "edge_depth_m", "two_hands", "grip_area_m2")

# Schema 5.0 source fields (from 4.0): where a hold's data came from. The planner
# ignores them; they are listed only so that they are not reported as unknown.
SOURCE_HOLD_FIELDS: frozenset[str] = frozenset({
    "object_kind", "observation_ids", "observation_count", "reference_frame_id",
    "position_2d_normalized", "size_2d_normalized",
    "position_3d", "height_3d", "wall_normal_reconstruction",
    "size_3d_m", "aabb_volume_m3", "volume_m3", "surface_normal",
    "type_candidates", "color_group_id", "route_ids", "mesh_correspondence", "ground_truth_match",
})
SCHEMA_PATH = Path(__file__).resolve().parent.parent / "schemas" / "route.schema.json"

# Which way a hold's grip surface opens, as a climber facing the wall sees it. "unknown" (what
# hold_detection writes when it has no evidence) and a missing value mean "up". incut_angle_deg is
# measured toward the opening direction: see opening_vector and _incut_from_facing.
OPENING_DIRECTIONS: tuple[str, ...] = ("up", "right", "down", "left")

Vec3 = tuple[float, float, float]


class RouteFormatError(ValueError):
    """Raised when a route file does not match the expected format."""


def _check_unit(v: Vec3 | None, name: str) -> Vec3 | None:
    """
    Check that a vector is (close to) unit length.

    Args:
        v (Vec3 | None): the vector, or None.
        name (str): field name for the error message.

    Returns:
        Vec3 | None: the vector unchanged.
    """
    if v is None:
        return v
    n = math.sqrt(sum(c * c for c in v))
    if not 0.95 <= n <= 1.05:
        raise ValueError(f"{name} must be a unit vector, got length {n:.3f}")
    return v


class HoldModel(BaseModel):
    """
    One hold as written by extract_holds.py (schema 0.1).

    Every key must be present. Grip features may be null when they could not
    be measured; the planner then uses documented defaults.
    """

    model_config = ConfigDict(extra="allow")

    id: str = Field(min_length=1, description="Unique hold id")
    position: Vec3 = Field(description="Hold center in wall coordinates, meters, +Y up")
    height_m: float = Field(ge=-1.0, le=30.0, description="position.y minus wall_bottom_height, meters")
    facing: Vec3 | None = Field(description="Unit normal of the grippable surface, or null")
    wall_normal: Vec3 = Field(description="Unit wall normal at the hold, pointing toward the climber")
    wall_angle_deg: float = Field(ge=-90, le=90, description="asin(wall_normal.y): negative = overhang")
    wall_kind: Literal["slab", "vertical", "overhang", "roof"]
    protrusion_m: float = Field(ge=0.0, le=0.5, description="How far the hold sticks out of the wall, meters")
    footprint_m: tuple[float, float] = Field(description="Hold extent on the wall [width, height], meters")
    grip_area_m2: float | None = Field(ge=0.0, le=1.0)
    slope_deg: float | None = Field(ge=0.0, le=180.0, description="Angle between facing and +Y")
    incut_angle_deg: float | None = Field(ge=-180.0, le=180.0, description="+ = incut, - = sloping")
    edge_depth_m: float | None = Field(ge=0.0, le=0.3, description="Usable lip depth, meters")
    two_hands: bool | None = Field(description="Whether both hands fit on the hold")
    mean_color: tuple[int, int, int] = Field(description="Mean RGB, 0-255")
    is_start: bool
    is_top: bool
    flags: list[str] = Field(description="Machine flags and human notes about data quality")
    n_faces: int | None = None
    surface_area_m2: float | None = None
    wall_like_area_frac: float | None = None
    plane_inliers: int | None = None
    opening_direction: str | None = Field(default=None, description="Which way the grip surface opens: up, right, "
                                          "down or left as the climber sees it; unknown or null = up")

    @field_validator("opening_direction")
    @classmethod
    def _opening_known(cls, v: str | None) -> str | None:
        """
        Validate that the opening direction is one the planner knows.

        Args:
            v (str | None): opening direction.

        Returns:
            str | None: the value.
        """
        if v is not None and v not in (*OPENING_DIRECTIONS, "unknown"):
            raise ValueError(f"opening_direction must be one of {OPENING_DIRECTIONS} or 'unknown', got {v!r}")
        return v

    @field_validator("facing")
    @classmethod
    def _facing_unit(cls, v: Vec3 | None) -> Vec3 | None:
        """
        Validate that facing is a unit vector.

        Args:
            v (Vec3 | None): facing vector.

        Returns:
            Vec3 | None: the vector.
        """
        return _check_unit(v, "facing")

    @field_validator("wall_normal")
    @classmethod
    def _normal_unit(cls, v: Vec3) -> Vec3:
        """
        Validate that wall_normal is a unit vector.

        Args:
            v (Vec3): wall normal.

        Returns:
            Vec3: the vector.
        """
        return _check_unit(v, "wall_normal")

    @field_validator("footprint_m")
    @classmethod
    def _footprint_range(cls, v: tuple[float, float]) -> tuple[float, float]:
        """
        Validate that the footprint is in meters (0..2 m per side).

        Args:
            v (tuple[float, float]): footprint.

        Returns:
            tuple[float, float]: the footprint.
        """
        if not all(0.0 <= x <= 2.0 for x in v):
            raise ValueError(f"footprint_m={v} is outside 0..2 m; is it in millimeters?")
        return v

    @field_validator("mean_color")
    @classmethod
    def _color_range(cls, v: tuple[int, int, int]) -> tuple[int, int, int]:
        """
        Validate RGB components are 0..255.

        Args:
            v (tuple[int, int, int]): color.

        Returns:
            tuple[int, int, int]: the color.
        """
        if not all(0 <= c <= 255 for c in v):
            raise ValueError("mean_color components must be in 0..255")
        return v


class HoldModelV5(HoldModel):
    """
    One hold in schema 5.0: the 0.1 hold plus the hold type and data-quality fields.

    Every key must be present. A planning field that could not be measured is
    null, and the hold's flags say why; constant placeholders are not allowed.
    """

    hold_type: str | None = Field(description="Hold class from the image classifier (e.g. jug, crimp); "
                                              "null or 'unknown' = not classified")
    hold_type_confidence: float | None = Field(ge=0.0, le=1.0, description="Classifier score for hold_type, 0..1")
    hold_type_source: str | None = Field(description="What produced hold_type (e.g. the model name), or null")
    geometry_reliable: bool = Field(description="False: the writer does not trust this hold's geometry; "
                                                "the planner then uses default grip features")
    geometry_status: str = Field(min_length=1, description="How the geometry was obtained, e.g. mesh_scan, "
                                                           "multi_view, single_view")
    needs_review: bool = Field(description="True: a person should check this hold (reported as a warning)")


class RouteFileModel(BaseModel):
    """Top level of a route file (schema 0.1)."""

    model_config = ConfigDict(extra="allow")

    schema_version: Literal["0.1"]
    units: Literal["meters"]
    up_axis: Literal["y"]
    source_file: str
    wall_object: str
    wall_bottom_height: float = Field(description="Y of the wall bottom (floor), meters")
    wall_bottom_raw_min: float | None = None
    params: dict | None = None
    holds: list[HoldModel] = Field(min_length=1)
    start_hold_ids: list[str] = Field(min_length=1)
    top_hold_id: str
    other_hold_objects: list[str] | None = None


class RouteFileModelV5(RouteFileModel):
    """Top level of a route file (schema 5.0): the 0.1 fields plus the 4.0 top-level fields."""

    schema_version: Literal["5.0"]
    height_reference: str = Field(min_length=1, description="How wall_bottom_height was found, "
                                                            "e.g. mesh_bottom_percentile")
    holds: list[HoldModelV5] = Field(min_length=1)
    limitations: list[str] = Field(description="Codes for limits that apply to the whole file; [] if none")
    analysis_mode: str | None = None
    wall: dict | None = None
    observations: list[dict] | None = None
    review: dict | None = None


_MODELS: dict[str, type[RouteFileModel]] = {"0.1": RouteFileModel, "5.0": RouteFileModelV5}
RouteFile = Annotated[Union[RouteFileModel, RouteFileModelV5], Field(discriminator="schema_version")]


# ---------------------------------------------------------------------------
# Loading and cross-field checks
# ---------------------------------------------------------------------------


def _format_pydantic_error(err: ValidationError, data: dict, source: str) -> str:
    """
    Turn a Pydantic error into a short, readable multi-line message.

    Args:
        err (ValidationError): the error.
        data (dict): raw JSON, used to name holds by id.
        source (str): file name for the message.

    Returns:
        str: formatted message.
    """
    lines = [f"{source}: route file does not match schema {data.get('schema_version')}:"]
    for e in err.errors():
        loc = list(e["loc"])
        where = ".".join(str(x) for x in loc)
        if len(loc) >= 2 and loc[0] == "holds" and isinstance(loc[1], int):
            try:
                hid = data["holds"][loc[1]].get("id", "?")
                where = f"holds[{loc[1]}] (id={hid})." + ".".join(str(x) for x in loc[2:])
            except (IndexError, AttributeError, KeyError):
                pass
        msg = e["msg"]
        if e["type"] == "missing":
            msg = "required field is missing (use null if the value could not be measured)"
        lines.append(f"  - {where}: {msg}")
    return "\n".join(lines)


def _cross_checks(route: RouteFileModel, source: str) -> list[str]:
    """
    Check conventions that single fields cannot check (sign, units, references).

    Args:
        route (RouteFileModel): parsed route.
        source (str): file name for messages.

    Returns:
        list[str]: warnings (errors raise RouteFormatError).
    """
    errors: list[str] = []
    warns: list[str] = []
    ids = [h.id for h in route.holds]
    dup = {i for i in ids if ids.count(i) > 1}
    if dup:
        errors.append(f"duplicate hold ids: {sorted(dup)}")
    idset = set(ids)
    for sid in route.start_hold_ids:
        if sid not in idset:
            errors.append(f"start_hold_ids refers to unknown hold '{sid}'")
    if route.top_hold_id not in idset:
        errors.append(f"top_hold_id refers to unknown hold '{route.top_hold_id}'")
    if route.top_hold_id in route.start_hold_ids:
        errors.append("top_hold_id is also a start hold")
    if len(route.start_hold_ids) > 2:
        errors.append("at most two start holds are supported (one per hand)")

    for h in route.holds:
        tag = f"hold {h.id}"
        # height_m must equal position.y - wall_bottom_height: catches a changed up axis or floor.
        expect = h.position[1] - route.wall_bottom_height
        if abs(h.height_m - expect) > 0.02:
            errors.append(
                f"{tag}: height_m={h.height_m:.3f} but position[1]-wall_bottom_height={expect:.3f}; "
                "did the up axis or floor reference change?"
            )
        # wall_angle_deg must equal asin(wall_normal.y): catches a flipped normal or angle sign.
        ang = math.degrees(math.asin(max(-1.0, min(1.0, h.wall_normal[1]))))
        if abs(ang - h.wall_angle_deg) > 1.0:
            errors.append(
                f"{tag}: wall_angle_deg={h.wall_angle_deg:.2f} but asin(wall_normal.y)={ang:.2f}; "
                "the sign convention (negative = overhang) or the normal direction changed?"
            )
        kind_ok = {
            "slab": h.wall_angle_deg >= -2.5,
            "vertical": abs(h.wall_angle_deg) <= 5.0,
            "overhang": h.wall_angle_deg <= 2.5,
            "roof": h.wall_angle_deg <= -45.0,
        }[h.wall_kind]
        if not kind_ok:
            warns.append(f"{tag}: wall_kind={h.wall_kind} does not match wall_angle_deg={h.wall_angle_deg:.1f}")
        if h.facing is not None:
            f = np.asarray(h.facing, float)
            slope = math.degrees(math.acos(max(-1.0, min(1.0, f[1]))))
            if h.slope_deg is not None and abs(slope - h.slope_deg) > 1.0:
                errors.append(f"{tag}: slope_deg={h.slope_deg:.2f} but angle(facing,+Y)={slope:.2f}")
            n = np.asarray(h.wall_normal, float)
            nh = np.array([n[0], 0.0, n[2]])
            direction = opening_of(h)
            if (np.linalg.norm(nh) > 1e-6 or direction != "up") and h.incut_angle_deg is not None:
                inc = _incut_from_facing(f, n / np.linalg.norm(n), direction)
                if abs(inc - h.incut_angle_deg) > 1.0:
                    errors.append(
                        f"{tag}: incut_angle_deg={h.incut_angle_deg:.2f} but facing gives {inc:.2f} "
                        f"(opening {direction}); the incut sign convention (+ = into the wall) changed?"
                    )
        if h.id in route.start_hold_ids and not h.is_start:
            pass  # schema 0.1 files leave is_start false; start_hold_ids is authoritative
        if h.is_top and h.id != route.top_hold_id:
            warns.append(f"{tag}: is_top=true but top_hold_id is {route.top_hold_id}")
    if isinstance(route, RouteFileModelV5):
        for code in route.limitations:
            warns.append(f"file limitation: {code}")
        for h in route.holds:
            nulls = [name for name in GRIP_FIELDS if getattr(h, name) is None]
            if nulls and not h.flags:
                warns.append(f"hold {h.id}: {', '.join(nulls)} null but flags give no reason")
    # All wall normals should point to the same side of the wall.
    normals = np.array([h.wall_normal for h in route.holds], float)
    mean = normals.mean(axis=0)
    if np.linalg.norm(mean) > 1e-6:
        mean /= np.linalg.norm(mean)
        for h, n in zip(route.holds, normals):
            if n @ mean < 0.0:
                errors.append(f"hold {h.id}: wall_normal points away from the other holds' normals")
    if errors:
        raise RouteFormatError(f"{source}: route file failed consistency checks:\n  - " + "\n  - ".join(errors))
    return warns


def load_route_model(path: str | Path) -> tuple[RouteFileModel, list[str]]:
    """
    Read and validate a route file.

    Args:
        path (str | Path): route JSON file.

    Returns:
        tuple[RouteFileModel, list[str]]: the validated route and non-fatal warnings.
    """
    path = Path(path)
    try:
        with open(path, encoding="utf-8") as fh:
            data = json.load(fh)
    except json.JSONDecodeError as exc:
        raise RouteFormatError(f"{path.name}: not valid JSON ({exc})") from exc
    return validate_route_dict(data, path.name)


def validate_route_dict(data: dict, source: str = "<route>") -> tuple[RouteFileModel, list[str]]:
    """
    Validate a route that is already parsed into a dict.

    Args:
        data (dict): raw route JSON.
        source (str): name used in error messages.

    Returns:
        tuple[RouteFileModel, list[str]]: the validated route and non-fatal warnings.
    """
    if not isinstance(data, dict):
        raise RouteFormatError(f"{source}: top level must be a JSON object")
    version = data.get("schema_version")
    if version is None:
        raise RouteFormatError(f"{source}: missing 'schema_version'")
    if str(version) not in SUPPORTED_SCHEMA_VERSIONS:
        raise RouteFormatError(
            f"{source}: unknown schema_version '{version}'. This planner reads "
            f"{', '.join(SUPPORTED_SCHEMA_VERSIONS)}; 4.0 files must be rewritten as 5.0 "
            "(see docs/route_format.md). If a writer changed the format, update planner/schema.py "
            "and docs/route_format.md first."
        )
    units = data.get("units")
    if units != "meters":
        raise RouteFormatError(f"{source}: units must be 'meters' (got {units!r}); convert lengths before export")
    if data.get("up_axis") != "y":
        raise RouteFormatError(f"{source}: up_axis must be 'y' (got {data.get('up_axis')!r})")
    try:
        route = _MODELS[str(version)].model_validate(data)
    except ValidationError as exc:
        raise RouteFormatError(_format_pydantic_error(exc, data, source)) from None
    warns = _cross_checks(route, source)
    known = set(type(route.holds[0]).model_fields) | SOURCE_HOLD_FIELDS
    extra = sorted({k for h in data["holds"] for k in h if k not in known})
    if extra:
        warns.append(f"unknown hold fields ignored: {extra}")
    return route, warns


# ---------------------------------------------------------------------------
# Resolved holds used by the planner
# ---------------------------------------------------------------------------


@dataclass
class Hold:
    """
    A hold with every grip feature filled in (measured or default).

    Attributes:
        id: hold id from the file.
        short: short label for plots (suffix after the last dot).
        position: (3,) center, meters.
        wall_normal: (3,) unit normal toward the climber.
        facing: (3,) unit normal of the grip surface (measured or default).
        incut_deg: incut angle used (+ incut, - sloping).
        edge_depth_m: lip depth used.
        two_hands: whether a match is allowed.
        protrusion_m, footprint_m, wall_angle_deg, height_m: copied from the file.
        color: RGB in 0..1.
        is_start, is_top: route role (from start_hold_ids / top_hold_id).
        is_route: whether hands may use it.
        defaults_used: names of features that fell back to defaults.
        default_source: where those defaults came from: a hold_type label (e.g. "jug")
            or "generic"; None when every feature was measured.
        warnings: data-quality warnings for this hold.
        is_smear: True for synthetic smear spots on the bare wall.
    """

    id: str
    short: str
    position: np.ndarray
    wall_normal: np.ndarray
    facing: np.ndarray
    incut_deg: float
    edge_depth_m: float
    two_hands: bool
    protrusion_m: float
    footprint_m: tuple[float, float]
    wall_angle_deg: float
    height_m: float
    color: tuple[float, float, float]
    is_start: bool = False
    is_top: bool = False
    is_route: bool = True
    defaults_used: list[str] = field(default_factory=list)
    default_source: str | None = None
    warnings: list[str] = field(default_factory=list)
    is_smear: bool = False


@dataclass
class Route:
    """
    A validated route ready for planning.

    Attributes:
        name: file stem.
        holds: holds by id (route holds only; smear spots are added later).
        start_hold_ids: start holds.
        top_hold_id: finish hold (both hands must reach it).
        wall_bottom_y: Y of the floor.
        warnings: file-level warnings.
        model: the raw validated model.
        scale: factor the file's positions were multiplied by (scene_scale); the
            planner works in the scaled frame, to_scene maps back to the file's.
    """

    name: str
    holds: dict[str, Hold]
    start_hold_ids: list[str]
    top_hold_id: str
    wall_bottom_y: float
    warnings: list[str]
    model: RouteFileModel | None = None
    scale: float = 1.0

    def to_scene(self, p: np.ndarray | list[float]) -> np.ndarray:
        """
        Map a planner position back to the route file's frame (undoes the scale correction).

        Args:
            p (np.ndarray | list[float]): (3,) position in the planner's frame.

        Returns:
            np.ndarray: (3,) position in the file's frame (e.g. the wall GLB).
        """
        p = np.asarray(p, float)
        if self.scale == 1.0:
            return p
        pivot = np.array([0.0, self.wall_bottom_y, 0.0])
        return pivot + (p - pivot) / self.scale


def opening_of(h: HoldModel) -> str:
    """
    The direction a file's hold opens toward: its opening_direction, with "unknown" and a
    missing value read as "up".

    Args:
        h (HoldModel): hold from the file.

    Returns:
        str: one of OPENING_DIRECTIONS.
    """
    v = getattr(h, "opening_direction", None)
    return v if v in OPENING_DIRECTIONS else "up"


def opening_vector(direction: str, normal: np.ndarray) -> np.ndarray:
    """
    The unit direction a grip surface opening toward `direction` faces, as hold_detection
    defines it (extract_holds.opening_vector): "up" and "down" along gravity (+Y), "right" and
    "left" horizontal along the wall, as seen by a climber facing it.

    Args:
        direction (str): one of OPENING_DIRECTIONS.
        normal (np.ndarray): unit wall normal toward the climber.

    Returns:
        np.ndarray: (3,) unit vector.
    """
    up = np.array([0.0, 1.0, 0.0])
    if direction == "up":
        return up
    if direction == "down":
        return -up
    horizontal = np.cross(up, normal)
    if np.linalg.norm(horizontal) < 1e-6:  # roof or floor: hold_detection's fallback
        horizontal = np.cross(up, np.array([1.0, 0.0, 0.0]))
    horizontal /= np.linalg.norm(horizontal)
    if direction == "right":
        return horizontal
    if direction == "left":
        return -horizontal
    raise ValueError(f"unknown opening direction {direction!r}")


def _incut_from_facing(facing: np.ndarray, normal: np.ndarray, direction: str = "up") -> float:
    """
    Compute the incut angle from a facing vector, with the file's convention: how far the
    facing turns from the opening direction back toward the wall (+) or away from it (-).

    For "up" the opening direction is +Y and the angle is measured against the horizontal
    part of the wall normal (as since schema 0.1). For the other directions it is measured
    against the part of the wall normal across the direction (hold_detection's
    extract_holds.incut_toward).

    Args:
        facing (np.ndarray): unit grip-surface normal.
        normal (np.ndarray): unit wall normal.
        direction (str): the opening direction, one of OPENING_DIRECTIONS.

    Returns:
        float: incut angle in degrees (+ tilted into the wall, - tilted out).
    """
    if direction == "up":
        nh = np.array([normal[0], 0.0, normal[2]])
        if np.linalg.norm(nh) < 1e-9:
            return 0.0
        nh /= np.linalg.norm(nh)
        return -math.degrees(math.atan2(float(facing @ nh), float(facing[1])))
    toward = opening_vector(direction, normal)
    out = normal - (normal @ toward) * toward
    if np.linalg.norm(out) < 1e-6:  # the wall faces along the direction: hold_detection's fallback
        horizontal = opening_vector("right", normal)
        out = -np.cross(normal, horizontal)
    out /= np.linalg.norm(out)
    return math.degrees(math.atan2(-float(facing @ out), float(facing @ toward)))


def _type_default_label(h: HoldModel, defaults: HoldDefaults) -> str | None:
    """
    Return the hold_type label whose defaults this hold may use, if any.

    A label counts when it has an entry in defaults.type_defaults and either a
    person set it (hold_type_source "human") or the classifier score reaches
    defaults.type_min_confidence. Schema 0.1 holds have no hold_type.

    Args:
        h (HoldModel): hold from the file (HoldModelV5 for schema 5.0).
        defaults (HoldDefaults): default values, including the per-type table.

    Returns:
        str | None: the label (e.g. "jug"), or None to use the generic defaults.
    """
    label = getattr(h, "hold_type", None)
    if label not in defaults.type_defaults:
        return None
    if getattr(h, "hold_type_source", None) == "human":
        return label
    confidence = getattr(h, "hold_type_confidence", None)
    return label if confidence is not None and confidence >= defaults.type_min_confidence else None


def size_edge_depth(footprint_m: tuple[float, float], defaults: HoldDefaults) -> float | None:
    """
    Lip depth estimated from a hold's size on the wall.

    Args:
        footprint_m (tuple[float, float]): [width, height] in meters.
        defaults (HoldDefaults): size_depth_frac, size_depth_min_m, size_depth_max_m.

    Returns:
        float | None: depth in meters, or None when the rule is off or the size unknown.
    """
    side = min(footprint_m)
    if defaults.size_depth_frac <= 0 or side <= 0:
        return None
    return float(np.clip(defaults.size_depth_frac * side, defaults.size_depth_min_m, defaults.size_depth_max_m))


def resolve_hold(h: HoldModel, defaults: HoldDefaults, role_start: bool, role_top: bool,
                 scale: float = 1.0) -> Hold:
    """
    Fill missing or unreliable grip features of one hold with defaults.

    Per feature, the measured value wins; otherwise the hold type's default is
    used (see _type_default_label); for the lip depth then the hold's size
    (size_edge_depth); else the generic default. In schema 5.0,
    geometry_reliable=false makes the grip features unreliable and
    needs_review=true adds a warning.

    Args:
        h (HoldModel): hold from the file (HoldModelV5 for schema 5.0).
        defaults (HoldDefaults): default values and unreliable-flag rules.
        role_start (bool): hold is listed in start_hold_ids.
        role_top (bool): hold is the top hold.
        scale (float): scene scale the planner will apply (scene_scale); the size
            rules use the footprint at that scale.

    Returns:
        Hold: resolved hold.
    """
    used: list[str] = []
    warns = [f for f in h.flags if f in defaults.warning_flags]
    unreliable = any(f in defaults.unreliable_flags for f in h.flags)
    if defaults.unreliable_above_height_m is not None and h.height_m > defaults.unreliable_above_height_m:
        unreliable = True
        warns.append(f"above {defaults.unreliable_above_height_m} m: grip features treated as unreliable")
    if getattr(h, "geometry_reliable", True) is False:
        unreliable = True
        warns.append(f"geometry_reliable=false (geometry_status={h.geometry_status}): "
                     "grip features treated as unreliable")
    if getattr(h, "needs_review", False):
        warns.append("needs_review=true: the writer asks for a person to check this hold")
    normal = np.asarray(h.wall_normal, float)
    normal /= np.linalg.norm(normal)
    type_label = _type_default_label(h, defaults)
    # A type entry may give one value only (e.g. from a YAML override); the other stays generic.
    fallback = {"edge_depth_m": defaults.edge_depth_m, "incut_angle_deg": defaults.incut_angle_deg,
                **(defaults.type_defaults[type_label] if type_label else {})}

    if h.facing is None or unreliable:
        facing = np.asarray(defaults.facing, float)
        facing /= np.linalg.norm(facing)
        used.append("facing")
        measured_incut = False
    else:
        facing = np.asarray(h.facing, float)
        facing /= np.linalg.norm(facing)
        measured_incut = True
    if h.incut_angle_deg is not None and measured_incut:
        incut = float(h.incut_angle_deg)
    elif measured_incut:
        incut = _incut_from_facing(facing, normal, opening_of(h))
    else:
        incut = float(fallback["incut_angle_deg"])
        used.append("incut_angle_deg")
    footprint = (scale * h.footprint_m[0], scale * h.footprint_m[1])
    by_size = size_edge_depth(footprint, defaults) if not type_label else None
    if h.edge_depth_m is None or unreliable:
        depth = by_size if by_size is not None else float(fallback["edge_depth_m"])
        used.append("edge_depth_m")
    else:
        depth = float(h.edge_depth_m)
        by_size = None
    if role_top:
        two = True  # the climb ends with both hands on the top hold, whatever its size
    elif h.two_hands is None or unreliable:
        two = max(footprint) >= defaults.two_hands_min_width_m
        used.append("two_hands")
    else:
        two = bool(h.two_hands)
    # Only the lip depth and incut come from the type table; facing and two_hands are always generic.
    if type_label and ("incut_angle_deg" in used or "edge_depth_m" in used):
        source = type_label
    elif by_size is not None:
        source = "size"
    else:
        source = "generic" if used else None
    short = h.id.rsplit(".", 1)[-1] if "." in h.id else h.id[-6:]
    return Hold(
        id=h.id,
        short=short,
        position=np.asarray(h.position, float),
        wall_normal=normal,
        facing=facing,
        incut_deg=incut,
        edge_depth_m=depth,
        two_hands=two,
        protrusion_m=float(h.protrusion_m),
        footprint_m=(float(h.footprint_m[0]), float(h.footprint_m[1])),
        wall_angle_deg=float(h.wall_angle_deg),
        height_m=float(h.height_m),
        color=tuple(c / 255.0 for c in h.mean_color),
        is_start=role_start,
        is_top=role_top,
        is_route=True,
        defaults_used=used,
        default_source=source,
        warnings=warns,
    )


def load_route(path: str | Path, cfg: PlannerConfig | None = None) -> Route:
    """
    Load, validate and resolve a route file.

    Args:
        path (str | Path): route JSON.
        cfg (PlannerConfig | None): config (defaults if None).

    Returns:
        Route: the resolved route.
    """
    cfg = cfg or PlannerConfig()
    model, warns = load_route_model(path)
    for w in warns:
        warnings.warn(f"{Path(path).name}: {w}", stacklevel=2)
    route = route_from_model(model, cfg, Path(path).stem, warns)
    if route.scale != 1.0:
        warnings.warn(f"{Path(path).name}: {route.warnings[-1]}", stacklevel=2)
    return route


def scene_scale(model: RouteFileModel, defaults: HoldDefaults) -> tuple[float, str | None]:
    """
    Factor that corrects a 3D scene's bolt-grid scale (holds.bolt_grid_spacing_m).

    Args:
        model (RouteFileModel): validated file content.
        defaults (HoldDefaults): hold settings with the bolt spacing table.

    Returns:
        tuple[float, str | None]: the factor (1.0 when no correction applies) and a note
            for the route warnings.
    """
    wall = getattr(model, "wall", None) or {}
    cal = (wall.get("reconstruction") or {}).get("scale_calibration") or {}
    if cal.get("source") != "bolt_grid" or cal.get("status") != "calibrated":
        return 1.0, None
    real, assumed = defaults.bolt_grid_spacing_m.get(cal.get("grid_type")), cal.get("spacing_m")
    if not real or not assumed or math.isclose(real, assumed):
        return 1.0, None
    k = real / assumed
    return k, (f"scene scaled x{k:.3f}: bolt grid '{cal['grid_type']}' spacing taken as {real} m, "
               f"not hold_detection's {assumed} m (holds.bolt_grid_spacing_m)")


def _scale_hold(h: Hold, k: float, bottom_y: float) -> None:
    """
    Scale a hold's position and sizes by k about the wall bottom (in place).

    Args:
        h (Hold): resolved hold.
        k (float): factor.
        bottom_y (float): Y of the wall bottom, which stays where it is.

    Returns:
        None
    """
    pivot = np.array([0.0, bottom_y, 0.0])
    h.position = pivot + k * (h.position - pivot)
    h.height_m *= k
    h.protrusion_m *= k
    h.footprint_m = (h.footprint_m[0] * k, h.footprint_m[1] * k)
    if "edge_depth_m" not in h.defaults_used:
        h.edge_depth_m *= k  # a measured depth; size defaults were made at this scale already


def route_from_model(model: RouteFileModel, cfg: PlannerConfig, name: str, warns: list[str] | None = None) -> Route:
    """
    Resolve a validated route model into planner holds.

    A 3D scene whose bolt-grid scale is corrected (scene_scale) is scaled here.

    Args:
        model (RouteFileModel): validated file content (RouteFileModelV5 for schema 5.0).
        cfg (PlannerConfig): config with hold defaults.
        name (str): route name.
        warns (list[str] | None): file warnings to keep.

    Returns:
        Route: the resolved route.
    """
    k, note = scene_scale(model, cfg.holds)
    holds = {}
    for h in model.holds:
        holds[h.id] = resolve_hold(h, cfg.holds, h.id in model.start_hold_ids, h.id == model.top_hold_id, scale=k)
    warns = list(warns or [])
    if note:
        for hold in holds.values():
            _scale_hold(hold, k, float(model.wall_bottom_height))
        warns.append(note)
    return Route(
        name=name,
        holds=holds,
        start_hold_ids=list(model.start_hold_ids),
        top_hold_id=model.top_hold_id,
        wall_bottom_y=float(model.wall_bottom_height),
        warnings=warns,
        model=model,
        scale=k,
    )


def export_json_schema(path: str | Path = SCHEMA_PATH) -> dict:
    """
    Write the JSON Schema of the route format to a file.

    Args:
        path (str | Path): output file.

    Returns:
        dict: the schema that was written (one branch per supported schema_version).
    """
    schema = TypeAdapter(RouteFile).json_schema()
    schema = {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": "DeMoSearch route file",
        "description": (
            "Holds of one bouldering route, written by hold_detection (its 3D pipeline or its "
            "extract_holds module) and read by the DeMoSearch planner. Units: meters, +Y up, wall bottom at "
            f"wall_bottom_height. Supported schema_version: {', '.join(SUPPORTED_SCHEMA_VERSIONS)}. "
            "See docs/route_format.md."
        ),
        **schema,
    }
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(schema, indent=2) + "\n", encoding="utf-8")
    return schema


if __name__ == "__main__":
    out = export_json_schema()
    print(f"wrote {SCHEMA_PATH}")
