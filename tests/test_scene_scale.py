"""Correction of hold_detection's bolt-grid scale (holds.bolt_grid_spacing_m)."""

from __future__ import annotations

import numpy as np
import pytest

from planner.config import PlannerConfig
from tests.synthetic import ladder, to_route


def _calibrated(grid_type: str = "horizontal_rows") -> dict:
    """
    A ladder route whose scale came from a bolt grid with 0.1524 m spacing.

    Args:
        grid_type (str): the grid type hold_detection recorded.

    Returns:
        dict: route-file dict.
    """
    d = ladder(top_s=1.75)
    d["wall"] = {"reconstruction": {"scale_calibration": {
        "status": "calibrated", "source": "bolt_grid", "grid_type": grid_type, "spacing_m": 0.1524}}}
    return d


def test_scene_is_scaled_and_output_maps_back() -> None:
    """
    Holds are scaled by real / assumed spacing about the wall bottom, and to_scene
    returns the file's positions.

    Returns:
        None
    """
    cfg = PlannerConfig()
    plain = to_route(ladder(top_s=1.75), cfg=cfg)
    route = to_route(_calibrated(), cfg=cfg)
    k = cfg.holds.bolt_grid_spacing_m["horizontal_rows"] / 0.1524
    assert route.scale == pytest.approx(k)
    assert "scene scaled" in route.warnings[-1]
    for hid, hold in plain.holds.items():
        assert route.holds[hid].height_m == pytest.approx(k * hold.height_m)
        assert np.allclose(route.to_scene(route.holds[hid].position), hold.position)


def test_other_grids_and_an_empty_table_keep_the_scale() -> None:
    """
    Only grid types in the table are corrected.

    Returns:
        None
    """
    cfg = PlannerConfig()
    assert to_route(_calibrated("diagonal"), cfg=cfg).scale == 1.0
    cfg.holds.bolt_grid_spacing_m = {}
    assert to_route(_calibrated(), cfg=cfg).scale == 1.0
