"""
Search tests on hand-made ladders with known answers.

These run full A* searches with pose optimizations, so they take a few
minutes; they are marked "slow" (skip them with: pytest -m "not slow").
"""

from __future__ import annotations

import os

import pytest

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import Candidate, MoveModel
from planner.search import Beta, search
from tests.synthetic import ladder, make_hold, route_dict, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)
SHORT = BodyProfile(name="short", height_m=1.60, arm_span_m=1.61, leg_length_m=0.85, weight_kg=55, sex="female")
TALL = BodyProfile(name="tall", height_m=1.90, arm_span_m=1.95, leg_length_m=1.01, weight_kg=82)
WORKERS = max(1, min(8, (os.cpu_count() or 2) - 1))
DYNAMIC = {"deadpoint", "dyno", "dyno_cut", "full_dyno", "double_dyno"}

pytestmark = pytest.mark.slow


def _config() -> PlannerConfig:
    """
    Default config with a single beta (alternatives are not needed here).

    Returns:
        PlannerConfig: config with the admissible heuristic.
    """
    cfg = PlannerConfig()
    cfg.search.n_alternatives = 1
    cfg.search.heuristic = "admissible"
    return cfg


def _best(route: dict, body: BodyProfile, budget: int = 400) -> tuple[MoveModel, Beta]:
    """
    Run the search and return the cheapest beta.

    Args:
        route (dict): route-file dict.
        body (BodyProfile): climber.
        budget (int): max states expanded.

    Returns:
        tuple[MoveModel, Beta]: model and best beta.
    """
    model = MoveModel(to_route(route), body, _config())
    res = search(model, max_states=budget, workers=WORKERS)
    assert res.betas, res.message
    return model, res.betas[0]


def _height(model: MoveModel, hid: str) -> float:
    """
    Height of a hold.

    Args:
        model (MoveModel): model.
        hid (str): hold id.

    Returns:
        float: Y coordinate (m).
    """
    return float(model.pos(hid)[1])


def test_vertical_jug_ladder_goes_straight_up_hand_over_hand() -> None:
    """
    On a vertical ladder of jugs the beta climbs straight up: static moves
    only, hands never go down, hands alternate, both end on the top rung.

    Returns:
        None
    """
    model, beta = _best(ladder(angle_deg=0.0, top_s=2.45, kind="jug"), ME)
    assert not any(mv.move_type in DYNAMIC or mv.move_type == "cut_feet" for mv in beta.moves)
    hand_moves = [mv for mv in beta.moves if mv.limbs[0] in ("LH", "RH")]
    assert len(hand_moves) >= 2
    for mv in hand_moves:
        assert _height(model, mv.to_hold) > _height(model, mv.from_holds[0])
    order = [mv.limbs[0] for mv in hand_moves]
    assert all(a != b for a, b in zip(order, order[1:])), f"hands do not alternate: {order}"
    assert model.is_goal(beta.moves[-1].state_to)


def _gap_ladder() -> dict:
    """
    Vertical jug rungs every 0.35 m up to the start rung (1.35 m), then a
    1.25 m gap to the top rung (2.6 m). Feet may use any rung. From its
    start position the 190 cm climber reaches the top rung statically; the
    160 cm climber is about 12 cm short (see test below).

    Returns:
        dict: route-file dict.
    """
    holds = [make_hold(f"r{i:02d}", 0.0, s, 0.0, "jug") for i, s in enumerate((0.3, 0.65, 1.0, 1.35))]
    holds.append(make_hold("top", 0.0, 2.6, 0.0, "jug"))
    return route_dict(holds, ["r03"], "top")


def _static_reach_from_start(body: BodyProfile) -> tuple[MoveModel, list]:
    """
    Evaluate "right hand from the start rung straight to the top rung" from
    the cheapest start position.

    Args:
        body (BodyProfile): climber.

    Returns:
        tuple[MoveModel, list]: model and the feasible moves of that edge.
    """
    model = MoveModel(to_route(_gap_ladder()), body, _config())
    state, pose = model.start_states()[0]
    moves = model.evaluate(state, pose, Candidate("hand", ("RH",), model.top, "hand"))
    return model, moves


def _extra_before_gap(model: MoveModel, beta: Beta) -> tuple[int, bool]:
    """
    Foot moves made before the first hand reaches the top rung, and whether
    that hand move was dynamic.

    Args:
        model (MoveModel): model.
        beta (Beta): beta.

    Returns:
        tuple[int, bool]: (foot moves before crossing, crossing move is dynamic).
    """
    feet = 0
    for mv in beta.moves:
        if mv.to_hold == model.top and mv.limbs[0] in ("LH", "RH"):
            return feet, mv.move_type in DYNAMIC
        if mv.limbs[0] in ("LF", "RF"):
            feet += 1
    raise AssertionError("no hand reached the top rung")


def test_gap_needs_extra_move_for_short_climber_only() -> None:
    """
    The gap is in static reach of the tall climber from the start position,
    not of the short one: the short climber's beta moves a foot up first or
    jumps.

    Returns:
        None
    """
    _, tall_moves = _static_reach_from_start(TALL)
    assert any(mv.move_type == "static" for mv in tall_moves), "tall climber should reach the gap statically"
    _, short_moves = _static_reach_from_start(SHORT)
    assert not any(mv.move_type == "static" for mv in short_moves), "short climber should not reach statically"

    model_s, beta_s = _best(_gap_ladder(), SHORT)
    feet_s, dyn_s = _extra_before_gap(model_s, beta_s)
    assert feet_s >= 1 or dyn_s
    model_t, beta_t = _best(_gap_ladder(), TALL)
    _, dyn_t = _extra_before_gap(model_t, beta_t)
    assert not dyn_t


def test_overhang_beta_costs_more_than_vertical() -> None:
    """
    The same ladder (same hold layout along the wall) costs more to climb on
    a 30-degree overhang than on a vertical wall.

    Returns:
        None
    """
    _, vert = _best(ladder(angle_deg=0.0, top_s=2.45, kind="jug"), ME)
    _, over = _best(ladder(angle_deg=-30.0, top_s=2.45, kind="jug"), ME, budget=600)
    assert over.cost > vert.cost
