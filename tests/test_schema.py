"""
Route-format tests: every data file validates; malformed files fail loudly.

The route files in tests/data are current hold_detection exports (schema 5.0, with the opening
direction and the edge-depth cap): wall C yellow V3 and wall B white V3, copied from input/ on
2026-12-22 with the scene-wide "observations" list emptied to keep them small (3.5 MB of it;
the planner does not read it). They replace wallC_yellow_holds.json, a schema 0.1 file that was
deleted as outdated. The full route files in input/ (git-ignored) are validated too when present.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from planner.config import PlannerConfig
import math

import numpy as np

from planner.schema import (SCHEMA_PATH, RouteFileModelV5, RouteFormatError, _incut_from_facing, export_json_schema,
                            load_route, load_route_model, opening_vector, route_from_model, validate_route_dict)
from tests.synthetic import ladder

DATA = Path(__file__).parent / "data"
INPUT = Path(__file__).resolve().parent.parent / "input"
YELLOW = DATA / "route_yellow_v3.json"
MEASURED = "hold_a3e801fe3c64"  # yellow #8: measured grip features, no flags, opens up
NO_GRIP = "hold_ca5f906ad58a"  # yellow #1: its grip features are set to null in the tests (_no_grip)
OTHER = "hold_23bf34b7b178"  # yellow #11
TOP = "hold_eb260afdac20"  # yellow #13, the top hold, 3.14 m high


def _yellow() -> dict:
    """
    Raw JSON of the yellow route, as hold_detection wrote it.

    Returns:
        dict: parsed file.
    """
    return json.loads(YELLOW.read_text(encoding="utf-8"))


def _file_hold(hold_id: str) -> dict:
    """
    One hold of the yellow route file, as written.

    Args:
        hold_id (str): hold id.

    Returns:
        dict: the hold's record.
    """
    return next(h for h in _yellow()["holds"] if h["id"] == hold_id)


def _clean() -> dict:
    """
    The yellow route without what rightly raises warnings: no file limitations, no hold marked
    for review, and none of the hold fields the planner does not know.

    Returns:
        dict: route JSON (schema 5.0).
    """
    d = _yellow()
    d["limitations"] = []
    for h in d["holds"]:
        h["needs_review"] = False
        for key in ("color_rgb", "grip_measurement", "height_from_wall_bottom", "is_finish", "position_3d_m",
                    "position_glb"):
            h.pop(key, None)
    return d


def _no_grip(d: dict, hold_id: str = NO_GRIP) -> dict:
    """
    Make one hold look like a hold whose grip surface could not be measured: every grip
    feature null, with a flag saying why (as hold_detection writes it).

    Args:
        d (dict): route JSON, modified in place.
        hold_id (str): the hold to change.

    Returns:
        dict: the same route dict.
    """
    hold = next(h for h in d["holds"] if h["id"] == hold_id)
    hold.update(facing=None, slope_deg=None, incut_angle_deg=None, edge_depth_m=None, two_hands=None,
                grip_area_m2=None, flags=["no_grip_surface"])
    return d


def _no_grip_v5() -> dict:
    """
    The clean yellow route with NO_GRIP's grip features null.

    Returns:
        dict: route JSON (schema 5.0).
    """
    return _no_grip(_clean())


@pytest.mark.parametrize("path", sorted(DATA.glob("*.json")), ids=lambda p: p.name)
def test_every_data_file_validates(path: Path) -> None:
    """
    Every route file in tests/data passes validation and resolves.

    Args:
        path (Path): route file.

    Returns:
        None
    """
    model, _ = load_route_model(path)
    route = load_route(path)
    assert route.top_hold_id in route.holds
    assert all(s in route.holds for s in route.start_hold_ids)
    assert len(route.holds) == len(model.holds)


@pytest.mark.parametrize("path", sorted(INPUT.glob("route_*.json")), ids=lambda p: p.name)
def test_every_input_route_validates(path: Path) -> None:
    """
    Every full route file in input/ (git-ignored: skipped when there are none) passes
    validation and resolves.

    Args:
        path (Path): route file.

    Returns:
        None
    """
    model, _ = load_route_model(path)
    route = load_route(path)
    assert route.top_hold_id in route.holds
    assert all(s in route.holds for s in route.start_hold_ids)
    assert len(route.holds) == len(model.holds)


def test_data_dir_is_not_empty() -> None:
    """
    The validation test above must have something to check.

    Returns:
        None
    """
    assert list(DATA.glob("*.json"))


def test_exported_schema_is_up_to_date(tmp_path: Path) -> None:
    """
    schemas/route.schema.json matches the Pydantic models.

    Args:
        tmp_path (Path): pytest temp dir.

    Returns:
        None
    """
    fresh = export_json_schema(tmp_path / "s.json")
    assert json.loads(SCHEMA_PATH.read_text(encoding="utf-8")) == fresh, "run: python -m planner.schema"


def test_missing_field_fails() -> None:
    """
    Removing a required hold field gives an error naming the field and hold.

    Returns:
        None
    """
    d = _yellow()
    del d["holds"][2]["wall_normal"]
    with pytest.raises(RouteFormatError) as e:
        validate_route_dict(d, "x.json")
    assert "wall_normal" in str(e.value) and "missing" in str(e.value)
    assert d["holds"][2]["id"] in str(e.value)


def test_null_grip_feature_is_allowed_but_missing_key_is_not() -> None:
    """
    null means "not measured" (fine); an absent key means the format changed (error).

    Returns:
        None
    """
    d = _yellow()
    d["holds"][0]["edge_depth_m"] = None
    validate_route_dict(d, "x.json")
    del d["holds"][0]["edge_depth_m"]
    with pytest.raises(RouteFormatError, match="edge_depth_m"):
        validate_route_dict(d, "x.json")


def test_wrong_units_fail() -> None:
    """
    Units other than meters, and values that look like millimeters, are rejected.

    Returns:
        None
    """
    d = _yellow()
    d["units"] = "millimeters"
    with pytest.raises(RouteFormatError, match="units"):
        validate_route_dict(d, "x.json")
    d = _yellow()
    d["holds"][0]["protrusion_m"] = 33.0
    with pytest.raises(RouteFormatError, match="protrusion_m"):
        validate_route_dict(d, "x.json")
    d = _yellow()
    d["holds"][0]["footprint_m"] = [120.0, 80.0]
    with pytest.raises(RouteFormatError, match="millimeters"):
        validate_route_dict(d, "x.json")


def test_unknown_schema_version_fails() -> None:
    """
    A newer schema (e.g. the 4.0 single-view format) is rejected, not guessed at.

    Returns:
        None
    """
    d = _yellow()
    d["schema_version"] = "4.0"
    with pytest.raises(RouteFormatError, match="unknown schema_version '4.0'"):
        validate_route_dict(d, "x.json")


def test_sign_convention_change_fails() -> None:
    """
    Flipping the wall-angle sign or the floor reference is caught by cross-checks.

    Returns:
        None
    """
    d = _yellow()
    d["holds"][3]["wall_angle_deg"] = -d["holds"][3]["wall_angle_deg"]
    with pytest.raises(RouteFormatError, match="sign convention"):
        validate_route_dict(d, "x.json")
    d = _yellow()
    d["wall_bottom_height"] = 0.5
    with pytest.raises(RouteFormatError, match="height_m"):
        validate_route_dict(d, "x.json")
    d = _yellow()
    h = next(h for h in d["holds"] if h["facing"] is not None)
    h["incut_angle_deg"] = -h["incut_angle_deg"]
    with pytest.raises(RouteFormatError, match="incut"):
        validate_route_dict(d, "x.json")


def test_bad_references_fail() -> None:
    """
    start/top ids must exist.

    Returns:
        None
    """
    d = _yellow()
    d["top_hold_id"] = "nope"
    with pytest.raises(RouteFormatError, match="top_hold_id"):
        validate_route_dict(d, "x.json")


def test_defaults_are_marked() -> None:
    """
    Holds without grip geometry use defaults and say so; measured holds do not; hold flags
    become warnings.

    Returns:
        None
    """
    d = _no_grip(_yellow())
    model, warns = validate_route_dict(d, "x.json")
    route = route_from_model(model, PlannerConfig(), "x", warns)
    no_grip = route.holds[NO_GRIP]
    assert "facing" in no_grip.defaults_used and "edge_depth_m" in no_grip.defaults_used
    measured = route.holds[MEASURED]
    assert measured.defaults_used == []
    assert measured.incut_deg == pytest.approx(_file_hold(MEASURED)["incut_angle_deg"])
    assert "points_behind_wall" in route.holds[OTHER].warnings


def test_unreliable_height_rule() -> None:
    """
    Holds above unreliable_above_height_m fall back to defaults.

    Returns:
        None
    """
    cfg = PlannerConfig()
    cfg.holds.unreliable_above_height_m = 3.0
    route = load_route(YELLOW, cfg)
    assert "facing" in route.holds[TOP].defaults_used
    assert route.holds[MEASURED].defaults_used == []  # 1.96 m: below the limit


def test_synthetic_routes_validate() -> None:
    """
    The hand-made test routes follow the same format.

    Returns:
        None
    """
    for ang in (0.0, -30.0, 10.0):
        validate_route_dict(copy.deepcopy(ladder(angle_deg=ang)), "ladder")


def _sideways_rung(direction: str, incut_deg: float, file_incut_deg: float | None = None) -> dict:
    """
    A vertical ladder whose third rung opens sideways or down, with a facing that has the
    given incut toward that direction.

    Args:
        direction (str): the rung's opening_direction.
        incut_deg (float): incut of its facing toward that direction.
        file_incut_deg (float | None): incut_angle_deg written in the file; None = incut_deg.

    Returns:
        dict: route file content.
    """
    d = copy.deepcopy(ladder(angle_deg=0.0))
    h = d["holds"][2]
    n = np.asarray(h["wall_normal"], float)
    toward = opening_vector(direction, n)
    out = n - (n @ toward) * toward
    out /= np.linalg.norm(out)
    i = math.radians(incut_deg)
    facing = math.cos(i) * toward - math.sin(i) * out
    h.update(opening_direction=direction, facing=facing.tolist(),
             slope_deg=math.degrees(math.acos(facing[1])),
             incut_angle_deg=incut_deg if file_incut_deg is None else file_incut_deg)
    return d


def test_opening_direction_sets_the_incut_frame() -> None:
    """
    incut_angle_deg is measured toward the hold's opening direction, as hold_detection writes
    it; "up", "unknown" and no value keep the schema 0.1 definition.

    Returns:
        None
    """
    n = np.array([0.0, 0.0, 1.0])
    assert opening_vector("right", n) == pytest.approx([1, 0, 0]) and opening_vector("left", n) == pytest.approx([-1, 0, 0])
    assert opening_vector("down", n) == pytest.approx([0, -1, 0])
    facing = np.array([0.0, math.cos(math.radians(10)), -math.sin(math.radians(10))])
    assert _incut_from_facing(facing, n) == pytest.approx(10.0)
    assert _incut_from_facing(facing, n, "up") == pytest.approx(10.0)
    # A lip facing left, turned 10 degrees back toward the wall: 10 degrees incut toward the left.
    left = np.array([-math.cos(math.radians(10)), 0.0, -math.sin(math.radians(10))])
    assert _incut_from_facing(left, n, "left") == pytest.approx(10.0)
    for direction in ("left", "right", "down"):
        model, warns = validate_route_dict(_sideways_rung(direction, 12.0), "x.json")
        route = route_from_model(model, PlannerConfig(), "x", warns)
        rung = route.holds[model.holds[2].id]
        assert rung.incut_deg == pytest.approx(12.0) and rung.defaults_used == []
        assert rung.facing @ opening_vector(direction, rung.wall_normal) > 0.9
    with pytest.raises(RouteFormatError, match="opening left"):
        validate_route_dict(_sideways_rung("left", 12.0, file_incut_deg=-30.0), "x.json")
    bad = _sideways_rung("left", 12.0)
    bad["holds"][2]["opening_direction"] = "sideways"
    with pytest.raises(RouteFormatError, match="opening_direction"):
        validate_route_dict(bad, "x.json")


def test_v5_file_validates_and_resolves() -> None:
    """
    A 5.0 file loads, keeps its measured grip features, and raises no warnings when nothing is wrong.

    Returns:
        None
    """
    model, warns = validate_route_dict(_clean(), "x.json")
    assert isinstance(model, RouteFileModelV5)
    assert warns == []
    route = route_from_model(model, PlannerConfig(), "x", warns)
    measured = route.holds[MEASURED]
    assert measured.defaults_used == []
    assert measured.incut_deg == pytest.approx(_file_hold(MEASURED)["incut_angle_deg"])


def test_v5_source_fields_are_not_reported_as_unknown() -> None:
    """
    The 4.0 source fields kept in 5.0 are accepted silently; dropped duplicates are reported.

    Returns:
        None
    """
    d = _clean()
    d["holds"][0].update(position_3d=[0.0, 0.0, 0.0], mesh_correspondence={"distance_m": 0.0}, route_ids=["y"])
    assert validate_route_dict(d, "x.json")[1] == []
    d["holds"][0]["is_finish"] = False
    warns = validate_route_dict(d, "x.json")[1]
    assert any("unknown hold fields" in w and "is_finish" in w for w in warns)


def test_v5_requires_type_and_quality_keys() -> None:
    """
    In 5.0 the hold-type, quality and limitations keys must be present (null where allowed).

    Returns:
        None
    """
    for key in ("hold_type", "hold_type_confidence", "geometry_reliable", "geometry_status", "needs_review"):
        d = _clean()
        del d["holds"][4][key]
        with pytest.raises(RouteFormatError, match=key):
            validate_route_dict(d, "x.json")
    for key in ("limitations", "height_reference"):
        d = _clean()
        del d[key]
        with pytest.raises(RouteFormatError, match=key):
            validate_route_dict(d, "x.json")
    d = _clean()
    d["holds"][0]["hold_type_confidence"] = 94.0
    with pytest.raises(RouteFormatError, match="hold_type_confidence"):
        validate_route_dict(d, "x.json")


def test_v5_quality_fields_are_used() -> None:
    """
    geometry_reliable=false makes grip features fall back to defaults; needs_review is reported.

    Returns:
        None
    """
    d = _clean()
    by_id = {h["id"]: h for h in d["holds"]}
    by_id[MEASURED].update(geometry_reliable=False, geometry_status="single_view")
    by_id[OTHER]["needs_review"] = True
    model, warns = validate_route_dict(d, "x.json")
    route = route_from_model(model, PlannerConfig(), "x", warns)
    unreliable = route.holds[MEASURED]
    assert "facing" in unreliable.defaults_used and "edge_depth_m" in unreliable.defaults_used
    assert any("geometry_reliable=false" in w and "single_view" in w for w in unreliable.warnings)
    review = route.holds[OTHER]
    assert review.defaults_used == []
    assert any("needs_review" in w for w in review.warnings)


def test_v5_limitations_and_unexplained_nulls_are_reported() -> None:
    """
    File limitations become warnings, and so does a null grip feature without a flag saying why.

    Returns:
        None
    """
    d = _clean()
    d["limitations"] = ["scale_not_verified"]
    h = next(h for h in d["holds"] if h["id"] == MEASURED)
    h["edge_depth_m"] = None
    warns = validate_route_dict(d, "x.json")[1]
    assert "file limitation: scale_not_verified" in warns
    assert any(MEASURED in w and "edge_depth_m null but flags give no reason" in w for w in warns)


def _resolved_v5(d: dict, cfg: PlannerConfig | None = None) -> dict:
    """
    Validate a 5.0 route dict and resolve its holds.

    Args:
        d (dict): route JSON with schema_version 5.0.
        cfg (PlannerConfig | None): config (defaults if None).

    Returns:
        dict: resolved holds by id.
    """
    model, warns = validate_route_dict(d, "x.json")
    return route_from_model(model, cfg or PlannerConfig(), "x", warns).holds


def _typed(d: dict, hold_id: str, label: str | None, confidence: float | None,
           source: str | None = "yolo26_rgb_joint_score") -> dict:
    """
    Set the hold-type fields of one hold in a route dict.

    Args:
        d (dict): route JSON, modified in place.
        hold_id (str): hold to change.
        label (str | None): hold_type.
        confidence (float | None): hold_type_confidence.
        source (str | None): hold_type_source.

    Returns:
        dict: the same route dict.
    """
    hold = next(h for h in d["holds"] if h["id"] == hold_id)
    hold.update(hold_type=label, hold_type_confidence=confidence, hold_type_source=source)
    return d


def test_hold_type_picks_defaults_when_grip_features_are_missing() -> None:
    """
    A confidently classified hold without grip geometry gets its type's lip depth and incut.

    Returns:
        None
    """
    jug = _resolved_v5(_typed(_no_grip_v5(), NO_GRIP, "jug", 0.9))[NO_GRIP]
    assert jug.edge_depth_m == pytest.approx(0.050)
    assert jug.incut_deg == pytest.approx(20.0)
    assert jug.default_source == "jug"
    assert {"facing", "incut_angle_deg", "edge_depth_m"} <= set(jug.defaults_used)
    assert tuple(jug.facing) == pytest.approx((0.0, 1.0, 0.0))  # orientation stays generic
    crimp = _resolved_v5(_typed(_no_grip_v5(), NO_GRIP, "crimp", 0.9))[NO_GRIP]
    assert crimp.edge_depth_m == pytest.approx(0.012)
    assert crimp.default_source == "crimp"


def test_uncertain_or_unknown_type_uses_generic_defaults() -> None:
    """
    Low scores, 'unknown', null and labels outside the table do not pick type defaults:
    the lip depth then comes from the hold's size, or is the generic 25 mm with the size
    rule off.

    Returns:
        None
    """
    no_size = PlannerConfig()
    no_size.holds.size_depth_frac = 0.0
    for label, confidence in (("jug", 0.3), ("unknown", 0.9), (None, None), ("ring", 0.9)):
        d = _typed(_no_grip_v5(), NO_GRIP, label, confidence)
        hold = _resolved_v5(d)[NO_GRIP]
        assert hold.default_source == "size", label
        assert hold.incut_deg == pytest.approx(0.0), label
        hold = _resolved_v5(d, no_size)[NO_GRIP]
        assert hold.edge_depth_m == pytest.approx(0.025), label
        assert hold.default_source == "generic", label
    cfg = PlannerConfig()
    cfg.holds.type_min_confidence = 0.2
    assert _resolved_v5(_typed(_no_grip_v5(), NO_GRIP, "jug", 0.3), cfg)[NO_GRIP].default_source == "jug"


def test_human_hold_type_counts_without_a_score() -> None:
    """
    A label set by a person has no classifier score but still picks the type's defaults.

    Returns:
        None
    """
    hold = _resolved_v5(_typed(_no_grip_v5(), NO_GRIP, "sloper", None, source="human"))[NO_GRIP]
    assert hold.incut_deg == pytest.approx(-30.0)
    assert hold.default_source == "sloper"


def test_measured_grip_features_win_over_hold_type() -> None:
    """
    The type never overrides a measured grip feature.

    Returns:
        None
    """
    hold = _resolved_v5(_typed(_clean(), MEASURED, "crimp", 0.95))[MEASURED]
    assert hold.defaults_used == [] and hold.default_source is None
    assert hold.incut_deg == pytest.approx(_file_hold(MEASURED)["incut_angle_deg"])
    assert hold.edge_depth_m == pytest.approx(_file_hold(MEASURED)["edge_depth_m"])  # scene scale 1 here


def test_hold_detection_hold_uses_type_defaults() -> None:
    """
    A hold as hold_detection writes it (no grip metrics, geometry_reliable=false) gets its type's defaults.

    Returns:
        None
    """
    d = _clean()
    hold = next(h for h in d["holds"] if h["id"] == MEASURED)
    hold.update(facing=None, slope_deg=None, incut_angle_deg=None, edge_depth_m=None, two_hands=None,
                grip_area_m2=None, flags=["grip_surface_metrics_unavailable"], geometry_reliable=False,
                geometry_status="multi_view", needs_review=True, hold_type="jug", hold_type_confidence=0.87,
                hold_type_source="yolo26_rgb_joint_score")
    resolved = _resolved_v5(d)[MEASURED]
    assert resolved.default_source == "jug"
    assert resolved.edge_depth_m == pytest.approx(0.050)
    assert resolved.incut_deg == pytest.approx(20.0)
    assert "two_hands" in resolved.defaults_used  # footprint rule, not the type
    assert any("geometry_reliable=false" in w for w in resolved.warnings)
