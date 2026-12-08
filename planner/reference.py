"""
Read a beta written by a person (a reference beta) and replay it with the planner's model.

A reference beta is the climber's own solution of a route, to compare with the
planner's beta and to tune the cost weights on. The format is the one of
results/wallC_2026-12-07/static/route_blue_v5/correct_betas/blue_v5_correct_beta.json
(schema_version 1.0); the fields read here are:

    start_position: {"LH": hold ID, "RH": ..., "LF": ..., "RF": ...}  (null = free)
    moves[]: {"step", "limb", "to", "technique", "dynamic", "state_after",
              optional "contact" ("hand", "toe", "heel" or "smear"),
              optional "setup": {"foot_adjustments": [{"limb", "to", "technique"}]}}
    finish: the last move (usually the match on the top hold), same fields.

`state_after` gives every limb's hold ID after the step (null = off the wall); a value
may also be {"hold_id", "kind"} as in the planner's beta.json. A foot's contact kind is
taken from, in order: that, the move's "contact", "heel"/"smear" in its technique, else
"toe". Everything else (cues, grips, alternatives, caveats) is for people and ignored.

The planner moves one limb per move (two for cut_feet and the dynos). A reference
step that changes more limbs is split: its setup foot moves come first, then the named
limb, then any other change (e.g. a foot coming off to flag). In a dynamic hand move the
other hand letting go and the feet cutting loose belong to the move itself.

Run: python -m planner.reference ROUTE REFERENCE --body bodies/me.json [--beta beta.json]
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

from planner.body import FEET, HANDS, LIMBS, load_body
from planner.config import load_config
from planner.moves import Move, MoveModel, State
from planner.schema import load_route


@dataclass
class RefStep:
    """
    One planner-sized move of a reference beta.

    Attributes:
        label: where it comes from, e.g. "2 (setup)" or "finish".
        limb: the limb that moves.
        state_to: every limb's contact after the move.
        dynamic: the reference marks the move as a jump.
        technique: the reference's technique text.
    """

    label: str
    limb: str
    state_to: State
    dynamic: bool
    technique: str


@dataclass
class ReferenceBeta:
    """
    A reference beta as planner states.

    Attributes:
        start: the start position.
        steps: the moves, split to the planner's size.
        notes: how steps were split and what was assumed.
        errors: problems that stop the replay (unknown holds, an unclear step).
    """

    start: State
    steps: list[RefStep]
    notes: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)


def _foot_kind(technique: str, explicit: str | None) -> str:
    """
    Contact kind of a foot placement.

    Args:
        technique (str): the technique text.
        explicit (str | None): an explicit "contact" field, if any.

    Returns:
        str: "toe", "heel" or "smear".
    """
    if explicit:
        return explicit
    text = technique.lower()
    if "heel" in text:
        return "heel"
    if "smear" in text:
        return "smear"
    return "toe"


def _entry(value: str | dict | None, limb: str, kind: str | None = None) -> tuple[str, str] | None:
    """
    Planner contact entry of one state_after value.

    Args:
        value (str | dict | None): hold ID, {"hold_id", "kind"}, or None.
        limb (str): the limb.
        kind (str | None): the kind to use when the value does not say.

    Returns:
        tuple[str, str] | None: (hold ID, contact kind), or None for a free limb.
    """
    if value is None:
        return None
    if isinstance(value, dict):
        return value["hold_id"], value.get("kind") or kind or ("hand" if limb in HANDS else "toe")
    return value, kind or ("hand" if limb in HANDS else "toe")


def _state(contacts: dict) -> State:
    """
    State from a limb -> entry mapping.

    Args:
        contacts (dict): limb -> (hold ID, kind) or None.

    Returns:
        State: the state.
    """
    return State(**{limb: contacts.get(limb) for limb in LIMBS})


def parse_reference(ref: dict, hold_ids: set[str]) -> ReferenceBeta:
    """
    Turn a reference beta into a start state and planner-sized moves.

    Args:
        ref (dict): the reference beta (format in the module docstring).
        hold_ids (set[str]): hold IDs of the route file, to check the references.

    Returns:
        ReferenceBeta: start, steps, notes and errors.
    """
    out = ReferenceBeta(start=State(None, None, None, None), steps=[])
    used = [ref["start_position"].get(limb) for limb in LIMBS]
    for move in [*ref.get("moves", []), ref.get("finish") or {}]:
        used += [move.get("to"), *[a.get("to") for a in (move.get("setup") or {}).get("foot_adjustments", [])]]
        used += [v["hold_id"] if isinstance(v, dict) else v
                 for k, v in (move.get("state_after") or {}).items() if k in LIMBS]
    unknown = sorted({h for h in used if h is not None and h not in hold_ids})
    if unknown:
        out.errors.append("hold IDs not in the route file: " + ", ".join(unknown))
        return out
    cur = {limb: _entry(ref["start_position"].get(limb), limb) for limb in LIMBS}
    out.start = _state(cur)
    moves = list(ref.get("moves", []))
    if ref.get("finish"):
        moves.append(dict(ref["finish"], step="finish"))
    for move in moves:
        step = str(move.get("step", len(out.steps) + 1))
        limb, technique = move["limb"], move.get("technique", "")
        after_raw = {k: v for k, v in move.get("state_after", {}).items() if k in LIMBS}
        for adj in (move.get("setup") or {}).get("foot_adjustments", []):
            kind = _foot_kind(adj.get("technique", ""), adj.get("contact"))
            cur[adj["limb"]] = (adj["to"], kind)
            out.steps.append(RefStep(f"{step} (setup)", adj["limb"], _state(cur), False, adj.get("technique", "")))
            out.notes.append(f"step {step}: setup move {adj['limb']} to {adj['to'][-6:]} ({kind}) comes first")
        kind = "hand" if limb in HANDS else _foot_kind(technique, move.get("contact"))
        target = _entry(move.get("to"), limb, kind)
        if limb in after_raw and _entry(after_raw[limb], limb, kind) != target:
            out.errors.append(f"step {step}: 'to' and state_after[{limb}] disagree")
            return out
        cur[limb] = target
        dynamic = bool(move.get("dynamic")) and limb in HANDS
        if dynamic:
            other = "RH" if limb == "LH" else "LH"
            for extra in (other, *FEET):
                if extra in after_raw and after_raw[extra] is None and cur[extra] is not None:
                    cur[extra] = None
                    out.notes.append(f"step {step}: {extra} comes off during the jump")
        out.steps.append(RefStep(step, limb, _state(cur), dynamic, technique))
        for extra in LIMBS:
            if extra not in after_raw:
                continue
            value = _entry(after_raw[extra], extra, cur[extra][1] if cur[extra] else None)
            if value != cur[extra]:
                if value is not None and cur[extra] is not None and value[0] == cur[extra][0]:
                    cur[extra] = value  # same hold, another contact kind: no move
                    continue
                cur[extra] = value
                what = "comes off" if value is None else f"moves to {value[0][-6:]} ({value[1]})"
                out.notes.append(f"step {step}: {extra} also {what}; replayed as its own move after {limb}")
                out.steps.append(RefStep(f"{step} (+{extra})", extra, _state(cur), False, technique))
    return out


@dataclass
class ScoredStep:
    """
    A reference move replayed with the planner's model.

    Attributes:
        step: the reference move.
        move: the costed move, or None if the model rejects it.
        note: why it is rejected, or a remark.
    """

    step: RefStep
    move: Move | None
    note: str


def replay(model: MoveModel, ref: ReferenceBeta) -> list[ScoredStep]:
    """
    Cost every move of a reference beta with the planner's model.

    A rejected move does not stop the replay: the next move starts from the
    reference's position after the rejected one.

    Args:
        model (MoveModel): the planner's model for the route and climber.
        ref (ReferenceBeta): parsed reference beta.

    Returns:
        list[ScoredStep]: one entry per move.
    """
    out = []
    state, q = ref.start, None
    for step in ref.steps:
        move, note = model.score_move(state, step.state_to, step.limb, step.dynamic, q0=q)
        out.append(ScoredStep(step, move, note))
        q = move.pose_end.q if move is not None else None
        state = step.state_to
    return out


def _lcs(a: list, b: list) -> int:
    """
    Length of the longest common subsequence of two lists.

    Args:
        a (list): first sequence.
        b (list): second sequence.

    Returns:
        int: number of items both have in the same order.
    """
    row = [0] * (len(b) + 1)
    for x in a:
        prev = 0
        for j, y in enumerate(b, 1):
            prev, row[j] = row[j], prev + 1 if x == y else max(row[j], row[j - 1])
    return row[-1]


def placements_of_reference(ref: ReferenceBeta) -> list[tuple[str, str]]:
    """
    Every (limb, hold ID) placement of a reference beta, in order.

    Args:
        ref (ReferenceBeta): parsed reference beta.

    Returns:
        list[tuple[str, str]]: placements; limbs coming off are left out.
    """
    return [(s.limb, s.state_to.hold(s.limb)) for s in ref.steps if s.state_to.get(s.limb) is not None]


def placements_of_beta(beta: dict) -> list[tuple[str, str]]:
    """
    Every (limb, hold ID) placement of one planner beta (a beta.json "betas" entry), in order.

    Args:
        beta (dict): one beta from beta.json (format 1.1).

    Returns:
        list[tuple[str, str]]: placements; limbs coming off are left out.
    """
    out = []
    for move in beta["moves"]:
        for limb in move["limbs"]:
            after = move["contacts_after"].get(limb)
            if after is not None:
                out.append((limb, after["hold_id"]))
    return out


def agreement(ref: ReferenceBeta, beta: dict) -> dict:
    """
    How much of a reference beta a planner beta repeats: placements in the same order.

    Args:
        ref (ReferenceBeta): parsed reference beta.
        beta (dict): one beta from beta.json.

    Returns:
        dict: reference and planner placement counts and how many they share in order,
            for all limbs and for hands only.
    """
    a, b = placements_of_reference(ref), placements_of_beta(beta)
    ah, bh = [x for x in a if x[0] in HANDS], [x for x in b if x[0] in HANDS]
    return dict(reference=len(a), planner=len(b), common=_lcs(a, b),
                reference_hands=len(ah), planner_hands=len(bh), common_hands=_lcs(ah, bh))


def _short(state: State) -> str:
    """
    One-line state with short hold IDs.

    Args:
        state (State): state.

    Returns:
        str: e.g. "LH 18c67a RH 17772b LF off RF 24ba35(heel)".
    """
    parts = []
    for limb in LIMBS:
        entry = state.get(limb)
        if entry is None:
            parts.append(f"{limb} off")
        else:
            kind = "" if entry[1] in ("hand", "toe") else f"({entry[1]})"
            parts.append(f"{limb} {entry[0][-6:]}{kind}")
    return " ".join(parts)


def report(model: MoveModel, ref: ReferenceBeta, scored: list[ScoredStep], beta: dict | None = None) -> str:
    """
    Text report of a replayed reference beta.

    Args:
        model (MoveModel): the model used.
        ref (ReferenceBeta): parsed reference beta.
        scored (list[ScoredStep]): replay result.
        beta (dict | None): the planner's beta.json for the same route, to compare.

    Returns:
        str: the report.
    """
    lines = []
    start_pose = model.pose(ref.start)
    lines.append(f"start {_short(ref.start)}: " + (f"cost {start_pose.cost:.1f}" if start_pose.feasible
                                                    else f"cannot be held ({start_pose.reason})"))
    for item in scored:
        head = f"{item.step.label:>12}  {item.step.limb} -> {_short(item.step.state_to)}"
        if item.move is None:
            lines.append(f"{head}\n{'':14}REJECTED: {item.note}")
        else:
            extra = f"; {item.note}" if item.note else ""
            lines.append(f"{head}\n{'':14}{item.move.move_type}, cost {item.move.cost:.1f}, "
                         f"max load {item.move.pose_end.max_contact[0]} {item.move.pose_end.max_contact[1]:.0%}{extra}")
    ok = [s for s in scored if s.move is not None]
    total = (start_pose.cost if start_pose.feasible else 0.0) + sum(s.move.cost for s in ok)
    lines.append(f"\nreference: {len(scored)} moves, {len(scored) - len(ok)} rejected by the model; "
                 f"cost of the accepted moves with the start: {total:.1f}")
    if not model.is_goal(ref.steps[-1].state_to if ref.steps else ref.start):
        lines.append("note: the reference does not end with both hands on the top hold (the planner's goal)")
    if beta is not None and beta.get("betas"):
        best = beta["betas"][0]
        agree = agreement(ref, best)
        lines.append(f"planner's beta: {best['n_moves']} moves, cost {best['total_cost']:.1f}; it repeats "
                     f"{agree['common']} of the reference's {agree['reference']} placements in order "
                     f"(hands: {agree['common_hands']} of {agree['reference_hands']}; the planner makes "
                     f"{agree['planner']} placements, {agree['planner_hands']} by hands)")
    if ref.notes:
        lines.append("\nhow the reference was read:")
        lines += [f"  - {n}" for n in ref.notes]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    """
    Replay a reference beta from the command line.

    Args:
        argv (list[str] | None): arguments (sys.argv[1:] if None).

    Returns:
        int: 0 if every move was accepted, 1 if some were rejected, 2 on bad input.
    """
    ap = argparse.ArgumentParser(prog="python -m planner.reference", description=__doc__.split("\n\n")[0])
    ap.add_argument("route", help="route JSON the reference refers to (schema 0.1 or 5.0)")
    ap.add_argument("reference", help="reference beta JSON")
    ap.add_argument("--body", required=True, help="body profile JSON")
    ap.add_argument("--config", help="YAML file overriding planner/config.py defaults")
    ap.add_argument("--beta", help="the planner's beta.json for the same route, to compare costs")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    route = load_route(args.route, cfg)
    ref = parse_reference(json.loads(Path(args.reference).read_text(encoding="utf-8")), set(route.holds))
    if ref.errors:
        print("error: " + "; ".join(ref.errors), file=sys.stderr)
        return 2
    model = MoveModel(route, load_body(args.body), cfg)
    scored = replay(model, ref)
    beta = json.loads(Path(args.beta).read_text(encoding="utf-8")) if args.beta else None
    print(report(model, ref, scored, beta))
    return 0 if all(s.move is not None for s in scored) else 1


if __name__ == "__main__":
    sys.exit(main())
