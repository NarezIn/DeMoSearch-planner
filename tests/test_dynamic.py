"""
Dynamic moves: the two-phase launch check, hands that let go and grab again, the climbing style,
the double-dyno preference and the static check after the search.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import Candidate, MoveModel
from planner.search import Beta, SearchResult, _Evaluator, _prefer_static, _splice, static_way_wins
from tests.synthetic import make_hold, route_dict, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)


def _gap_model(top_s: float = 2.6, style: str = "static") -> MoveModel:
    """
    Jug rungs every 0.35 m up to the start rung (1.35 m), then a gap to the top rung.

    Args:
        top_s (float): height of the top rung (m).
        style (str): climbing style (config rules.style).

    Returns:
        MoveModel: model for the 1.70 m climber.
    """
    holds = [make_hold(f"r{i:02d}", 0.0, s, 0.0, "jug") for i, s in enumerate((0.3, 0.65, 1.0, 1.35))]
    holds.append(make_hold("top", 0.0, top_s, 0.0, "jug"))
    cfg = PlannerConfig()
    cfg.rules.style = style
    cfg.search.heuristic = "informed"
    return MoveModel(to_route(route_dict(holds, ["r03"], "top")), ME, cfg)


def test_launch_has_a_push_phase_before_the_flight() -> None:
    """
    The center of mass travels push_distance_m while the limbs push, and only the
    rest of the rise is flight, so the launch speed fits the shorter flight.

    Returns:
        None
    """
    model = _gap_model(top_s=2.3)
    state, pose_a = model.start_states()[0]
    landing = state.with_limb("RH", ("top", "hand")).with_limb("LH", None)
    pose_b = model.pose(landing, q0=pose_a.q)
    assert pose_b.feasible
    dyn = model._dynamic(pose_a, pose_b, ("RH",), feet_cut=False)
    mv, g = model.cfg.moves, model.cfg.strength.g
    total = pose_b.com - np.array([0.0, dyn["catch_drop"], 0.0]) - pose_a.com
    dist = float(np.linalg.norm(total))
    assert math.isclose(dyn["push_distance"], min(mv.push_distance_m, dist))
    flight_rise = float(total[1]) * (1.0 - dyn["push_distance"] / dist)
    assert math.isclose(dyn["vertical_speed"] ** 2 / (2 * g), max(flight_rise, 0.0) + mv.apex_margin_m, rel_tol=1e-6)
    # every limb on the wall in the launch pose helps, the catching hand included
    assert dyn["push_available"] >= sum(c.capacity for c in pose_a.contacts if c.limb in ("LF", "RF"))
    assert dyn["launch_ratio"] == dyn["push_force"] / dyn["push_available"]


def test_free_hand_can_grab_again() -> None:
    """
    After a dyno where the other hand let go, that hand gets hand-move candidates.

    Returns:
        None
    """
    model = _gap_model()
    state, pose_a = model.start_states()[0]
    one_hand = state.with_limb("LH", None)
    pose = model.pose(one_hand, q0=pose_a.q)
    assert pose.feasible
    cands = model.candidates(one_hand, pose)
    assert any(c.kind == "hand" and c.limbs == ("LH",) for c in cands)
    heights = {c.target: float(model.pos(c.target)[1]) for c in cands if c.limbs == ("LH",)}
    assert "r03" in heights  # it can match the other hand's two-hand rung


def test_static_style_charges_dynamic_moves_extra() -> None:
    """
    The default static style multiplies a dynamic move's cost and adds dynamic_penalty;
    the dynamic style does neither.

    Returns:
        None
    """
    costs = {}
    for style in ("static", "dynamic"):
        model = _gap_model(top_s=2.3, style=style)
        state, pose_a = model.start_states()[0]
        landing = state.with_limb("RH", ("top", "hand")).with_limb("LH", None)
        pose_b = model.pose(landing, q0=pose_a.q)
        dyn = model._dynamic(pose_a, pose_b, ("RH",), feet_cut=False)
        cand = Candidate("hand", ("RH",), "top", "hand")
        costs[style] = model._dynamic_move(state, landing, cand, "dyno", pose_a, pose_b, dyn, "RH")
    mv = PlannerConfig().moves
    static, dynamic = costs["static"], costs["dynamic"]
    assert "style" not in dynamic.terms and dynamic.terms["dynamic_extra"] == 0.0
    launch_catch = dynamic.terms["launch"] + dynamic.terms["catch"]
    inner = dynamic.cost - launch_catch
    assert static.terms["style"] == mv.dynamic_penalty
    assert math.isclose(static.cost, mv.dynamic_multiplier * inner + launch_catch + mv.dynamic_penalty)
    with pytest.raises(ValueError, match="rules.style"):
        _gap_model(style="flashy")


def test_score_move_explains_rejections() -> None:
    """
    score_move costs a given move like the search, notes a jump where a reach would do,
    and says why it rejects a move.

    Returns:
        None
    """
    model = _gap_model(top_s=2.3)
    state, _ = model.start_states()[0]
    reach = state.with_limb("RH", ("top", "hand"))
    move, note = model.score_move(state, reach, "RH")
    assert move.move_type == "static" and note == ""
    move, note = model.score_move(state, reach.with_limb("LH", None), "RH", dynamic=True)
    assert move.move_type == "dyno" and "would not jump" in note
    move, note = model.score_move(state, reach.with_limb("LF", None), "RH", dynamic=True)
    assert move is None and "cut both feet" in note
    far = _gap_model(top_s=2.6)
    state, _ = far.start_states()[0]
    move, note = far.score_move(state, state.with_limb("RH", ("top", "hand")), "RH")
    assert move is None and note.startswith("out of static reach")


def test_double_dyno_only_to_a_hold_no_one_hand_move_reaches(monkeypatch) -> None:
    """
    The least dynamic move that works, judged for each hold: a double dyno is evaluated
    only when no hand reaches the hold statically and no one-hand move (static or a jump)
    to it works. The physics is replaced by stand-ins so only that order is tested.

    Args:
        monkeypatch: pytest fixture.

    Returns:
        None
    """
    model = _gap_model(top_s=2.6)
    state, pose_a = model.start_states()[0]
    cand = Candidate("double_dyno", ("LH", "RH"), "top", "hand")
    reach = {"LH": False, "RH": False}
    one_hand = {"LH": [], "RH": []}
    monkeypatch.setattr(model, "reach_pose", lambda b, h, q0=None: SimpleNamespace(feasible=reach[h]))
    monkeypatch.setattr(model, "_eval_hand", lambda s, p, c: one_hand[c.limbs[0]])
    monkeypatch.setattr(model, "pose", lambda b, q0=None: SimpleNamespace(feasible=True, q=None))
    monkeypatch.setattr(model, "_dynamic", lambda *a, **k: {"feasible": True})
    monkeypatch.setattr(model, "_dynamic_move", lambda s, b, c, kind, *a: kind)
    assert model._eval_double_dyno(state, pose_a, cand) == ["double_dyno"]
    one_hand["RH"] = ["a one-hand jump"]
    assert model._eval_double_dyno(state, pose_a, cand) == []
    one_hand["RH"] = []
    reach["LH"] = True
    assert model._eval_double_dyno(state, pose_a, cand) == []


def test_splice_rejoins_the_beta_after_the_position_the_other_way_reaches() -> None:
    """
    A replacing way that ends at a later position of the beta keeps the beta's moves
    after that position; one that ends on the top replaces the rest.

    Returns:
        None
    """
    moves = [SimpleNamespace(state_to=s) for s in "ABCD"]
    rejoin = [SimpleNamespace(state_to=s) for s in "xC"]
    assert [m.state_to for m in _splice(moves, 1, rejoin)] == ["A", "x", "C", "D"]
    to_top = [SimpleNamespace(state_to=s) for s in "xyz"]
    assert [m.state_to for m in _splice(moves, 2, to_top)] == ["A", "B", "x", "y", "z"]


def test_static_check_rule() -> None:
    """
    search.static_check_rule: "any" keeps a static way found even when it costs more than
    the jump (the user's choice, 2026-12-22); "cheaper" keeps it only when it costs less;
    anything else is an error.

    Returns:
        None
    """
    assert static_way_wins("any", 50.0, 30.0) and static_way_wins("any", 20.0, 30.0)
    assert static_way_wins("cheaper", 20.0, 30.0) and not static_way_wins("cheaper", 50.0, 30.0)
    with pytest.raises(ValueError, match="static_check_rule"):
        static_way_wins("cheapest", 1.0, 2.0)
    assert PlannerConfig().search.static_check_rule == "any"


def test_static_check_replaces_a_jump_where_a_static_way_is_cheaper() -> None:
    """
    A beta that jumps to the top where a static reach works gets the static reach and a
    match instead, and the check is reported in the stats.

    Returns:
        None
    """
    model = _gap_model(top_s=2.3)
    state, pose_a = model.start_states()[0]
    jump, _ = model.score_move(state, state.with_limb("RH", ("top", "hand")).with_limb("LH", None), "RH",
                               dynamic=True)
    match, _ = model.score_move(jump.state_to, jump.state_to.with_limb("LH", ("top", "hand")), "LH")
    start_cost = model.cfg.moves.w_end * pose_a.cost
    beta = Beta(rank=1, cost=start_cost + jump.cost + match.cost, start_state=state, start_pose=pose_a,
                start_cost=start_cost, moves=[jump, match])
    res = SearchResult([beta], 0, False, stats={}, message="")
    _prefer_static(model, res, None, _Evaluator(model, 0), {})
    best = res.betas[0]
    assert [m.move_type for m in best.moves] == ["static", "match"]
    assert model.is_goal(best.moves[-1].state_to)
    assert math.isclose(best.cost, start_cost + sum(m.cost for m in best.moves))
    assert best.cost < beta.cost
    (check,) = res.stats["static_check"]
    assert check["replaced"] and check["move_type"] == "dyno" and check["static_moves"] == 2
