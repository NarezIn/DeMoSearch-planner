"""Reference betas written by a person: reading the format and replaying it with the planner's model."""

from __future__ import annotations

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import MoveModel
from planner.reference import _foot_kind, agreement, parse_reference, replay
from tests.synthetic import ladder, to_route

ME = BodyProfile(name="me", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)

# Jug ladder r00..r04 (0.30-1.70 m), start r03, top r04; written like the blue V5 reference.
REFERENCE = {
    "schema_version": "1.0",
    "start_position": {"LH": "r03", "RH": "r03", "LF": "r00", "RF": "r01"},
    "moves": [
        {
            "step": 1, "limb": "RH", "from": "r03", "to": "r04", "technique": "reach", "dynamic": False,
            "setup": {"foot_adjustments": [{"limb": "LF", "to": "r01", "technique": "step up"}]},
            "state_after": {"LH": "r03", "RH": "r04", "LF": "r01", "RF": "r01"},
        },
    ],
    "finish": {
        "limb": "LH", "to": "r04",
        "state_after": {"LH": "r04", "RH": "r04", "LF": "r01", "RF": None, "RF_flag": "back-flag"},
    },
}


def test_reference_is_split_into_planner_moves() -> None:
    """
    Setup foot moves come before the named limb, other changes after it, and the
    finish is the last move.

    Returns:
        None
    """
    ref = parse_reference(REFERENCE, {"r00", "r01", "r02", "r03", "r04"})
    assert not ref.errors
    assert ref.start.hold("LF") == "r00" and ref.start.get("LH") == ("r03", "hand")
    assert [(s.label, s.limb) for s in ref.steps] == [("1 (setup)", "LF"), ("1", "RH"), ("finish", "LH"),
                                                      ("finish (+RF)", "RF")]
    assert ref.steps[0].state_to.get("LF") == ("r01", "toe")
    assert ref.steps[-1].state_to.get("RF") is None
    assert len(ref.notes) == 2


def test_unknown_hold_and_contact_kinds() -> None:
    """
    A hold ID missing from the route is an error; a foot's contact kind comes from
    the explicit field, else the technique text.

    Returns:
        None
    """
    ref = parse_reference(REFERENCE, {"r00", "r01", "r03", "r04"} - {"r01"})
    assert ref.errors and "r01" in ref.errors[0]
    assert _foot_kind("Throw your left heel onto the rim", None) == "heel"
    assert _foot_kind("smear low", None) == "smear"
    assert _foot_kind("heel hook", "toe") == "toe"
    assert _foot_kind("step up", None) == "toe"


def test_replay_costs_every_move() -> None:
    """
    On an easy jug ladder every reference move is accepted, with the move types the
    search would give them.

    Returns:
        None
    """
    route = to_route(ladder(top_s=1.75))
    model = MoveModel(route, ME, PlannerConfig())
    ref = parse_reference(REFERENCE, set(route.holds))
    scored = replay(model, ref)
    assert [s.note for s in scored if s.move is None] == []
    assert [s.move.move_type for s in scored] == ["foot", "static", "match", "foot_off"]
    assert model.is_goal(scored[-1].move.state_to)


def test_agreement_counts_shared_placements_in_order() -> None:
    """
    A planner beta that skips the setup foot move and flags differently shares the
    other placements with the reference.

    Returns:
        None
    """
    ref = parse_reference(REFERENCE, {"r00", "r01", "r02", "r03", "r04"})
    beta = {"moves": [
        {"limbs": ["RH"], "contacts_after": {"RH": {"hold_id": "r04", "kind": "hand"}}},
        {"limbs": ["LH"], "contacts_after": {"LH": {"hold_id": "r04", "kind": "hand"}}},
    ]}
    agree = agreement(ref, beta)
    assert agree == dict(reference=3, planner=2, common=2, reference_hands=2, planner_hands=2, common_hands=2)
