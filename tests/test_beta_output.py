"""beta.json fields the web app reads: structured contacts and stick-figure bones."""

from __future__ import annotations

from planner.body import STICK_SEGMENTS
from planner.cli import BETA_FORMAT_VERSION, contacts_dict
from planner.moves import State


def test_contacts_give_full_ids_and_null_for_free_limbs() -> None:
    """
    Every limb is listed; attached limbs give the full hold id and contact kind, free limbs None.

    Returns:
        None
    """
    state = State(("hold_f5ee4d18c67a", "hand"), None, ("smear(+0.90,-1.20)", "smear"),
                  ("hold_6db76824ba35", "heel"))
    assert contacts_dict(state) == {
        "LH": {"hold_id": "hold_f5ee4d18c67a", "kind": "hand"},
        "RH": None,
        "LF": {"hold_id": "smear(+0.90,-1.20)", "kind": "smear"},
        "RF": {"hold_id": "hold_6db76824ba35", "kind": "heel"},
    }


def test_format_version_and_bones() -> None:
    """
    The format version is major.minor, and every bone joins two distinct named points.

    Returns:
        None
    """
    major, minor = BETA_FORMAT_VERSION.split(".")
    assert major.isdigit() and minor.isdigit()
    assert STICK_SEGMENTS and all(len(seg) == 2 and seg[0] != seg[1] for seg in STICK_SEGMENTS)
