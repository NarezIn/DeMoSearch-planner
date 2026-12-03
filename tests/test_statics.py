"""Static pose-cost tests on hand-made routes with known answers."""

from __future__ import annotations

import numpy as np
import pytest

from planner.body import BodyProfile, StrengthProfile
from planner.config import PlannerConfig
from planner.moves import MoveModel, State
from tests.synthetic import make_hold, route_dict, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)
WEAK = BodyProfile(name="weak", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65,
                   strength=StrengthProfile(max_hang_20mm_added_kg=-30, max_weighted_pullup_added_kg=-20,
                                            max_squat_kg=40, hanging_leg_raise_reps=1))


def _model(angle: float, test_kind: str, body: BodyProfile = ME) -> MoveModel:
    """
    Route with one test hold (both hands) at 1.85 m and two footholds at 0.65 m.

    Args:
        angle (float): wall angle (negative = overhang).
        test_kind (str): hold type of the hand hold ("jug" or "sloper").
        body (BodyProfile): climber.

    Returns:
        MoveModel: model.
    """
    holds = [
        make_hold("hand", 0.0, 1.85, angle, test_kind),
        make_hold("lf", -0.18, 0.65, angle, "foot"),
        make_hold("rf", 0.18, 0.65, angle, "foot"),
        make_hold("top", 0.0, 2.6, angle, "jug"),
    ]
    return MoveModel(to_route(route_dict(holds, ["hand"], "top")), body, PlannerConfig())


STATE = State(("hand", "hand"), ("hand", "hand"), ("lf", "toe"), ("rf", "toe"))


def test_four_point_pose_is_in_equilibrium() -> None:
    """
    Optimized pose satisfies equilibrium; contact forces carry the body weight.

    Returns:
        None
    """
    m = _model(0.0, "jug")
    p = m.pose(STATE)
    assert p.feasible, p.reason
    total = sum(p.forces.values())
    np.testing.assert_allclose(total, [0.0, m.sk.weight_n, 0.0], atol=0.02 * m.sk.weight_n)
    assert p.residuals["pos_m"] < 0.01
    for c in p.contacts:  # every force inside its cone
        f = p.forces[c.limb]
        assert f @ c.axis >= np.cos(c.half_angle) * np.linalg.norm(f) - 1.0


def test_sloper_costs_more_than_jug_on_overhang() -> None:
    """
    Same position on a 30-degree overhang: the sloper costs more than the jug.

    Returns:
        None
    """
    jug = _model(-30.0, "jug").pose(STATE)
    sloper = _model(-30.0, "sloper").pose(STATE)
    assert jug.feasible, jug.reason
    assert sloper.feasible, sloper.reason
    assert sloper.cost > 1.3 * jug.cost
    assert sloper.contact_ratios["LH"] > jug.contact_ratios["LH"]


def test_weak_climber_cannot_hold_sloper_but_can_hold_jug() -> None:
    """
    A weak profile holds the jug but the sloper exceeds the safety limit.

    Returns:
        None
    """
    jug = _model(-30.0, "jug", WEAK).pose(STATE)
    sloper = _model(-30.0, "sloper", WEAK).pose(STATE)
    assert jug.feasible, jug.reason
    assert not sloper.feasible
    assert sloper.reason


def test_overhang_costs_more_than_vertical() -> None:
    """
    Same hold layout: holding it (and reaching from it) costs more on an overhang.

    Returns:
        None
    """
    vert, over = _model(0.0, "jug"), _model(-30.0, "jug")
    pv, po = vert.pose(STATE), over.pose(STATE)
    assert pv.feasible and po.feasible
    assert po.cost > pv.cost
    b = State(("hand", "hand"), ("top", "hand"), ("lf", "toe"), ("rf", "toe"))
    rv = vert.reach_pose(b, "RH", q0=pv.q)
    ro = over.reach_pose(b, "RH", q0=po.q)
    assert rv.feasible and ro.feasible
    assert ro.cost > rv.cost


@pytest.mark.parametrize("angle", [0.0, -30.0])
def test_body_stays_in_front_of_wall(angle: float) -> None:
    """
    No checked body point ends up behind the wall surface.

    Args:
        angle (float): wall angle.

    Returns:
        None
    """
    m = _model(angle, "jug")
    p = m.pose(STATE)
    kin = m.sk.fk(p.q)
    gaps = m.wall.gap(kin.P[m.sk.margin_idx])
    busy = {c.limb for c in p.contacts}
    for k, g, margin in zip(m.sk.margin_idx, gaps, m.sk.margins):
        if m.sk.point_limb[k] in busy:
            continue
        assert g >= margin - 0.01, m.sk.point_names[k]
