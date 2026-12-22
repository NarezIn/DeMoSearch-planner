"""
Quick tests for planner.beta_grid's helpers: photo hold numbers, the median-cost run and
move captions. No drawing.
"""

import json
from pathlib import Path

import pytest

from planner.beta_grid import captions, hold_numbers, median_run, target_text

INPUT = Path(__file__).resolve().parent.parent / "input"


def test_hold_numbers_follow_height_top_last_and_the_photo_fix(tmp_path: Path) -> None:
    """
    On a made-up green_v1 file: holds are numbered by height, the top hold last even when it
    is lower, and the holds ending in 4890a2 and 8d3e4c take numbers 4 and 5 as on the photo.

    Args:
        tmp_path (Path): pytest temp dir.

    Returns:
        None
    """
    heights = {"hold_000000000001": 0.3, "hold_000000000002": 0.5, "hold_000000000003": 0.7,
               "hold_0000008d3e4c": 0.9, "hold_0000004890a2": 0.92, "hold_000000b03703": 0.1}
    route = {"top_hold_id": "hold_000000b03703",
             "holds": [{"id": k, "height_m": v} for k, v in heights.items()]}
    path = tmp_path / "route_green_v1.json"
    path.write_text(json.dumps(route), encoding="utf-8")
    num = hold_numbers(path)
    assert [num[f"hold_00000000000{i}"] for i in (1, 2, 3)] == [1, 2, 3]
    assert num["hold_0000004890a2"] == 4 and num["hold_0000008d3e4c"] == 5  # by height they are 5 and 4
    assert num["hold_000000b03703"] == 6


@pytest.mark.skipif(not (INPUT / "route_blue_v5.json").exists() or not (INPUT / "route_green_v1.json").exists(),
                    reason="the route files in input/ are git-ignored")
def test_hold_numbers_match_the_photos() -> None:
    """
    On the real wall C route files: holds are numbered by height with the top hold last, and
    green_v1's holds 4 and 5 follow the photo (the height order swaps them).

    Returns:
        None
    """
    blue = hold_numbers(INPUT / "route_blue_v5.json")
    by_suffix = {k[-6:]: v for k, v in blue.items()}
    assert by_suffix["d3f0af"] == 1 and by_suffix["33fe19"] == 6 and by_suffix["60c043"] == 9
    green = {k[-6:]: v for k, v in hold_numbers(INPUT / "route_green_v1.json").items()}
    assert green["4890a2"] == 4 and green["8d3e4c"] == 5 and green["b03703"] == 18
    assert sorted(green.values()) == list(range(1, 19))


def test_median_run_picks_the_lower_middle_success() -> None:
    """
    The median-cost successful run is chosen; failed runs are left out; none -> None.

    Returns:
        None
    """
    rows = [dict(success=True, total_cost=50.0, seed=42), dict(success=False, total_cost=None, seed=67),
            dict(success=True, total_cost=30.0, seed=10)]
    assert median_run(rows)["seed"] == 10
    rows.append(dict(success=True, total_cost=40.0, seed=7))
    assert median_run(rows)["seed"] == 7
    assert median_run([dict(success=False, total_cost=None, seed=1)]) is None


def test_captions_use_photo_numbers() -> None:
    """
    Captions name route holds by number, smear spots as smears and removed feet as off.

    Returns:
        None
    """
    numbers = {"hold_aaaaaa111111": 1, "hold_bbbbbb222222": 2}
    assert target_text(None, numbers) == "off"
    assert target_text("hold_bbbbbb222222", numbers) == "#2"
    assert target_text("smear(+0.45,0.90)", numbers, "s+0.45,2.41") == "smear +0.45,2.41"
    bj = {"betas": [{"start": {"contacts": {"LH": {"hold_id": "hold_aaaaaa111111", "kind": "hand"},
                                            "RH": {"hold_id": "hold_aaaaaa111111", "kind": "hand"},
                                            "LF": None, "RF": {"hold_id": "smear(+1.20,-1.20)", "kind": "smear"}}},
                     "moves": [{"limbs": ["RH"], "to_hold": "hold_bbbbbb222222", "to_hold_short": "222222",
                                "contact": "hand", "move_type": "static", "cost": {"total": 5.04},
                                "labels": ["lock-off"], "max_load": {"limb": "LF", "ratio": 0.56}}]}]}
    out = captions(bj, numbers)
    assert out[0] == "start: LH #1, RH #1, LF -, RF smear"
    assert out[1] == "1. RH \u2192 #2 (static, 5.0) [lock-off] max LF 56%"
