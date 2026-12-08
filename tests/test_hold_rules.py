"""Hold rules added after checking the wallC betas against the route photos: grip depth from
hold size, a hand and a foot on one hold only if it is big, and heel hooks near hip height."""

from __future__ import annotations

import numpy as np
import pytest

from planner.body import BodyProfile
from planner.config import HoldDefaults, PlannerConfig
from planner.moves import MoveModel, State
from planner.schema import size_edge_depth
from tests.synthetic import ladder, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)


def test_size_edge_depth() -> None:
    """
    The lip depth grows with the smaller footprint side, within its limits; 0 turns it off.

    Returns:
        None
    """
    d = HoldDefaults()
    assert size_edge_depth((0.07, 0.06), d) == pytest.approx(0.015)
    assert size_edge_depth((0.03, 0.02), d) == pytest.approx(0.010)
    assert size_edge_depth((0.37, 0.52), d) == pytest.approx(0.050)
    d.size_depth_frac = 0.0
    assert size_edge_depth((0.07, 0.06), d) is None


def test_unreliable_holds_take_depth_and_two_hands_from_size() -> None:
    """
    A hold without a trustworthy lip depth or type gets its depth and two_hands from its
    footprint (scaled with the scene); a measured depth is kept.

    Returns:
        None
    """
    d = ladder(top_s=1.75)
    d["holds"][0].update(edge_depth_m=None, two_hands=None, footprint_m=[0.07, 0.06])
    d["holds"][1].update(flags=["no_grip_surface"], two_hands=True, footprint_m=[0.10, 0.06])
    route = to_route(d, cfg=PlannerConfig())
    small, flagged, measured = (route.holds[h["id"]] for h in d["holds"][:3])
    assert small.default_source == "size" and small.edge_depth_m == pytest.approx(0.015)
    assert not small.two_hands
    assert flagged.default_source == "size" and not flagged.two_hands  # 10 cm: no room for two hands
    assert measured.default_source is None and measured.edge_depth_m == pytest.approx(d["holds"][2]["edge_depth_m"])
    d["holds"][-1].update(two_hands=None, footprint_m=[0.10, 0.10])
    assert to_route(d, cfg=PlannerConfig()).holds[d["holds"][-1]["id"]].two_hands  # the top is always matched


def test_hand_and_foot_share_only_big_holds() -> None:
    """
    The ladder's rungs are 16 cm wide: no foot goes on a rung a hand holds, and no hand
    on a rung a foot stands on, unless hand_foot_share_min_m allows it.

    Returns:
        None
    """
    model = MoveModel(to_route(ladder(top_s=1.75)), ME, PlannerConfig())
    state = State(LH=("r03", "hand"), RH=("r03", "hand"), LF=("r01", "toe"), RF=("r00", "toe"))
    pose = model.pose(state)
    feet_to = {c.target for c in model.candidates(state, pose) if c.limbs[0] in ("LF", "RF")}
    assert "r03" not in feet_to
    assert model.shared_small_hold(state.with_limb("LF", ("r03", "toe"))) == model.holds["r03"].short
    move, note = model.score_move(state, state.with_limb("LF", ("r03", "toe")), "LF")
    assert move is None and "share" in note
    loose = PlannerConfig()
    loose.rules.hand_foot_share_min_m = 0.10
    model = MoveModel(to_route(ladder(top_s=1.75)), ME, loose)
    assert model.shared_small_hold(state.with_limb("LF", ("r03", "toe"))) is None


def test_heel_hook_stays_near_hip_height() -> None:
    """
    Hands on the 2.4 m rung and a heel on the 1.0 m rung: the heel would hang about 40 cm
    below the hip, so the pose fails; without the rule it holds. A heel may turn into a
    toe on the same hold.

    Returns:
        None
    """
    state = State(LH=("r06", "hand"), RH=("r06", "hand"), LF=("r02", "heel"), RF=("r01", "toe"))
    loose = PlannerConfig()
    loose.search.heel_min_above_hip_m = -5.0
    for cfg, holds in ((PlannerConfig(), False), (loose, True)):
        model = MoveModel(to_route(ladder(top_s=2.5)), ME, cfg)
        pose = model.pose(state)
        assert pose.feasible == holds
        if holds:
            kin = model.sk.fk(pose.q)
            assert kin.P[model.sk.heel_point["LF"]][1] - kin.P[model.sk.limb_root_point["LF"]][1] < -0.15
        else:
            assert "heel hook" in pose.reason
    model = MoveModel(to_route(ladder(top_s=2.5)), ME, PlannerConfig())
    lower = state.with_limb("LH", ("r05", "hand")).with_limb("RH", ("r05", "hand"))
    pose = model.pose(lower)
    assert pose.feasible
    assert any(c.limbs == ("LF",) and c.target == "r02" and c.contact == "toe" for c in model.candidates(lower, pose))
