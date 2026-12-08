"""Cost terms added after the wallC reference betas: straight arms at rest, hand travel."""

from __future__ import annotations

import numpy as np
import pytest

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import MoveModel, State
from tests.synthetic import ladder, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)

# Both hands on r03, toes on r01 and r00 of the jug ladder (0.30-1.70 m).
START = State(LH=("r03", "hand"), RH=("r03", "hand"), LF=("r01", "toe"), RF=("r00", "toe"))


def _model(**moves_or_costs: float) -> MoveModel:
    """
    Ladder model with some cost weights changed.

    Args:
        **moves_or_costs (float): weights by name, looked up in cfg.costs, then cfg.moves.

    Returns:
        MoveModel: the model.
    """
    cfg = PlannerConfig()
    for name, value in moves_or_costs.items():
        setattr(cfg.costs if hasattr(cfg.costs, name) else cfg.moves, name, value)
    return MoveModel(to_route(ladder(top_s=1.75)), ME, cfg)


def _elbows(model: MoveModel, q: np.ndarray) -> np.ndarray:
    """
    Elbow bend of both arms.

    Args:
        model (MoveModel): model (for the skeleton).
        q (np.ndarray): pose.

    Returns:
        np.ndarray: (left, right) bend in degrees.
    """
    return np.degrees([q[model.sk.didx("l_elbow")], q[model.sk.didx("r_elbow")]])


def test_arms_straighten_at_rest_but_not_while_reaching() -> None:
    """
    With w_bent_arm the held pose hangs on nearly straight arms; reaching poses
    pay nothing for bent arms.

    Returns:
        None
    """
    bent, straight = _model(w_bent_arm=0.0), _model()
    pose_bent, pose_straight = bent.pose(START), straight.pose(START)
    assert pose_bent.feasible and pose_straight.feasible
    assert _elbows(bent, pose_bent.q).max() > 60.0
    assert _elbows(straight, pose_straight.q).max() < 20.0
    mid = straight.reach_pose(START.with_limb("RH", ("r04", "hand")), "RH", q0=pose_straight.q)
    assert mid.feasible and mid.terms["bent_arm"] == 0.0


def test_hand_travel_costs_squared_distance() -> None:
    """
    w_travel adds w * (hold-to-hold distance)^2 for a hand; it is off by default.

    Returns:
        None
    """
    target = START.with_limb("RH", ("r04", "hand"))
    move, _ = _model().score_move(START, target, "RH")
    assert "travel" not in move.terms
    model = _model(w_travel=10.0)
    move, _ = model.score_move(START, target, "RH")
    d = model.route.holds["r04"].position - model.route.holds["r03"].position
    assert move.terms["travel"] == pytest.approx(10.0 * float(d @ d))
