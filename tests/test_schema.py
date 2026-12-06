"""Route-format tests: every data file validates; malformed files fail loudly."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from planner.config import PlannerConfig
from planner.schema import (SCHEMA_PATH, RouteFileModelV5, RouteFormatError, export_json_schema, load_route,
                            load_route_model, route_from_model, validate_route_dict)
from tests.synthetic import ladder

DATA = Path(__file__).parent / "data"
YELLOW = DATA / "wallC_yellow_holds.json"
DIAZ_4_0 = Path(__file__).parent.parent / "input" / "diaz_example.json"


def _yellow() -> dict:
    """
    Raw JSON of the yellow route.

    Returns:
        dict: parsed file.
    """
    return json.loads(YELLOW.read_text(encoding="utf-8"))


def _yellow_v5() -> dict:
    """
    The yellow route rewritten as schema 5.0 (the changes extract_holds.py needs).

    Returns:
        dict: route JSON with schema_version 5.0.
    """
    d = _yellow()
    d["schema_version"] = "5.0"
    d["height_reference"] = "mesh_bottom_percentile"
    d["limitations"] = []
    for h in d["holds"]:
        h.update(hold_type=None, hold_type_confidence=None, hold_type_source=None,
                 geometry_reliable=True, geometry_status="mesh_scan", needs_review=False)
    return d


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
    Holds without grip geometry use defaults and say so; measured holds do not.

    Returns:
        None
    """
    route = load_route(YELLOW)
    no_grip = route.holds["yellow_v3_holds.001"]
    assert "facing" in no_grip.defaults_used and "edge_depth_m" in no_grip.defaults_used
    measured = route.holds["yellow_v3_holds.009"]
    assert measured.defaults_used == []
    assert measured.incut_deg == pytest.approx(-54.11)
    assert "points_behind_wall" in route.holds["yellow_v3_holds.008"].warnings


def test_unreliable_height_rule() -> None:
    """
    Holds above unreliable_above_height_m fall back to defaults.

    Returns:
        None
    """
    cfg = PlannerConfig()
    cfg.holds.unreliable_above_height_m = 3.0
    route = load_route(YELLOW, cfg)
    assert "facing" in route.holds["yellow_v3_holds.013"].defaults_used


def test_synthetic_routes_validate() -> None:
    """
    The hand-made test routes follow the same format.

    Returns:
        None
    """
    for ang in (0.0, -30.0, 10.0):
        validate_route_dict(copy.deepcopy(ladder(angle_deg=ang)), "ladder")


def test_v5_file_validates_and_resolves() -> None:
    """
    A 5.0 file loads, keeps its measured grip features, and raises no warnings when nothing is wrong.

    Returns:
        None
    """
    model, warns = validate_route_dict(_yellow_v5(), "x.json")
    assert isinstance(model, RouteFileModelV5)
    assert warns == []
    route = route_from_model(model, PlannerConfig(), "x", warns)
    measured = route.holds["yellow_v3_holds.009"]
    assert measured.defaults_used == []
    assert measured.incut_deg == pytest.approx(-54.11)


def test_v5_source_fields_are_not_reported_as_unknown() -> None:
    """
    The 4.0 source fields kept in 5.0 are accepted silently; dropped duplicates are reported.

    Returns:
        None
    """
    d = _yellow_v5()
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
        d = _yellow_v5()
        del d["holds"][4][key]
        with pytest.raises(RouteFormatError, match=key):
            validate_route_dict(d, "x.json")
    for key in ("limitations", "height_reference"):
        d = _yellow_v5()
        del d[key]
        with pytest.raises(RouteFormatError, match=key):
            validate_route_dict(d, "x.json")
    d = _yellow_v5()
    d["holds"][0]["hold_type_confidence"] = 94.0
    with pytest.raises(RouteFormatError, match="hold_type_confidence"):
        validate_route_dict(d, "x.json")


def test_v5_quality_fields_are_used() -> None:
    """
    geometry_reliable=false makes grip features fall back to defaults; needs_review is reported.

    Returns:
        None
    """
    d = _yellow_v5()
    by_id = {h["id"]: h for h in d["holds"]}
    by_id["yellow_v3_holds.009"].update(geometry_reliable=False, geometry_status="single_view")
    by_id["yellow_v3_holds.011"]["needs_review"] = True
    model, warns = validate_route_dict(d, "x.json")
    route = route_from_model(model, PlannerConfig(), "x", warns)
    unreliable = route.holds["yellow_v3_holds.009"]
    assert "facing" in unreliable.defaults_used and "edge_depth_m" in unreliable.defaults_used
    assert any("geometry_reliable=false" in w and "single_view" in w for w in unreliable.warnings)
    review = route.holds["yellow_v3_holds.011"]
    assert review.defaults_used == []
    assert any("needs_review" in w for w in review.warnings)


def test_v5_limitations_and_unexplained_nulls_are_reported() -> None:
    """
    File limitations become warnings, and so does a null grip feature without a flag saying why.

    Returns:
        None
    """
    d = _yellow_v5()
    d["limitations"] = ["scale_not_verified"]
    h = next(h for h in d["holds"] if h["id"] == "yellow_v3_holds.009")
    h["edge_depth_m"] = None
    warns = validate_route_dict(d, "x.json")[1]
    assert "file limitation: scale_not_verified" in warns
    assert any("yellow_v3_holds.009" in w and "edge_depth_m null but flags give no reason" in w for w in warns)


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


NO_GRIP = "yellow_v3_holds.001"  # flagged no_grip_surface: every grip feature is a default
MEASURED = "yellow_v3_holds.009"  # measured facing, incut -54.11 deg, edge 0.025 m


def test_hold_type_picks_defaults_when_grip_features_are_missing() -> None:
    """
    A confidently classified hold without grip geometry gets its type's lip depth and incut.

    Returns:
        None
    """
    jug = _resolved_v5(_typed(_yellow_v5(), NO_GRIP, "jug", 0.9))[NO_GRIP]
    assert jug.edge_depth_m == pytest.approx(0.050)
    assert jug.incut_deg == pytest.approx(20.0)
    assert jug.default_source == "jug"
    assert {"facing", "incut_angle_deg", "edge_depth_m"} <= set(jug.defaults_used)
    assert tuple(jug.facing) == pytest.approx((0.0, 1.0, 0.0))  # orientation stays generic
    crimp = _resolved_v5(_typed(_yellow_v5(), NO_GRIP, "crimp", 0.9))[NO_GRIP]
    assert crimp.edge_depth_m == pytest.approx(0.012)
    assert crimp.default_source == "crimp"


def test_uncertain_or_unknown_type_uses_generic_defaults() -> None:
    """
    Low scores, 'unknown', null and labels outside the table keep the generic defaults.

    Returns:
        None
    """
    for label, confidence in (("jug", 0.3), ("unknown", 0.9), (None, None), ("ring", 0.9)):
        hold = _resolved_v5(_typed(_yellow_v5(), NO_GRIP, label, confidence))[NO_GRIP]
        assert hold.edge_depth_m == pytest.approx(0.025), label
        assert hold.incut_deg == pytest.approx(0.0), label
        assert hold.default_source == "generic", label
    cfg = PlannerConfig()
    cfg.holds.type_min_confidence = 0.2
    assert _resolved_v5(_typed(_yellow_v5(), NO_GRIP, "jug", 0.3), cfg)[NO_GRIP].default_source == "jug"


def test_human_hold_type_counts_without_a_score() -> None:
    """
    A label set by a person has no classifier score but still picks the type's defaults.

    Returns:
        None
    """
    hold = _resolved_v5(_typed(_yellow_v5(), NO_GRIP, "sloper", None, source="human"))[NO_GRIP]
    assert hold.incut_deg == pytest.approx(-30.0)
    assert hold.default_source == "sloper"


def test_measured_grip_features_win_over_hold_type() -> None:
    """
    The type never overrides a measured grip feature.

    Returns:
        None
    """
    hold = _resolved_v5(_typed(_yellow_v5(), MEASURED, "crimp", 0.95))[MEASURED]
    assert hold.defaults_used == [] and hold.default_source is None
    assert hold.incut_deg == pytest.approx(-54.11)
    assert hold.edge_depth_m == pytest.approx(0.025)


def test_hold_detection_hold_uses_type_defaults() -> None:
    """
    A hold as hold_detection writes it (no grip metrics, geometry_reliable=false) gets its type's defaults.

    Returns:
        None
    """
    d = _yellow_v5()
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


def test_4_0_example_is_rejected() -> None:
    """
    The planner does not read hold_detection's 4.0 files; the error points to 5.0.

    Returns:
        None
    """
    with pytest.raises(RouteFormatError, match="unknown schema_version '4.0'.*rewritten as 5.0"):
        load_route_model(DIAZ_4_0)
