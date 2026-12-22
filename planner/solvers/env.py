"""
The climbing problem as an environment for the stable-worldmodel planners.

State: what each limb is on (a hold, a smear spot or nothing, with the contact
kind) plus the optimized body pose, exactly as in A* (planner/moves.py State).
Start: any of A*'s start positions (planner/solvers/mpc.py lets the solver choose).
Goal: both hands on the top hold.

Action (continuous, gymnasium Box of 10 values in [-1, 1]):
    a[0:7]  scores for the choices LH, RH, LF, RF (move that limb), LF_off, RF_off
            (take that foot off the wall: A*'s foot_off) and cut_feet (both feet
            loose: A*'s cut_feet); the highest picks the choice
    a[7:9]  target point in the wall plane, relative to the moving limb's current
            point: target = current + box * (a[7], a[8]) (wall right, wall up);
            ignored by the three "off" choices
    a[9]    toe or heel: on a hold where A* allows a foot both, a[9] > 0 takes the
            heel hook and a[9] <= 0 the toe; ignored otherwise

Snapping turns the target into a move: the limb goes to the nearest hold A*'s
move generator allows for it (MoveModel.candidates: the same distance filters,
hold rules and branching limits; for a foot also the smear spots it offers).
A hand takes the nearest such hold wherever it aims; a foot only one within
EnvParams.snap_radius_m, and otherwise it smears at the target point if A*'s
smear rules allow it there. An action is invalid when there is no such move.
(Until 2026-12-22 hands also needed a hold within the snap radius. With the
target box widened to reach every target, the free hand's box on the test jug
ladder was +-1.18 m and the top 0.89 m away: in a traced CEM run no sample
landed on the top for three positions although a cheap match existed there,
and the solvers shuffled their feet for 10+ moves before matching.) A valid move is then scored by
the existing physics (MoveModel.evaluate: reach check, pose optimization,
feasibility, transition cost, and the dynamic fallbacks with the projectile
check). A hand move that is out of static reach may also become a double dyno to
a two-hand hold, as in A*. Moving back to a position already on the path is
invalid (A* never revisits a state on its path either). An "off" choice is valid
when A*'s move generator offers that foot_off or cut_feet move here.

Every move A*'s move generator offers from a position can be made by some action
(the user's rule, 2026-12-21: give the solvers every option A* has, and never
steer them toward a known beta):
  * the target box of a limb is as large as needed to reach every hold the
    generator offers that limb from the position (ClimbCore.target_box), and at
    least the default box (EnvParams.hand_target_frac / foot_target_frac);
  * a hold A* reaches only with a double dyno is a target of either hand;
  * a[9] chooses between toe and heel hook;
  * A*'s smear spots are snap targets of the feet like holds, so a foot can smear
    on a spot next to a foothold (A* offers spots from 0.12 m away from one).
Before 2026-12-21 the box was fixed, a double dyno was only offered as the
fallback of a one-hand move to the same hold, a foot always took the toe, and a
foot aimed within the snap radius of a hold always went to the hold: the solvers
could not make the first two moves of A*'s wall C blue beta. (A first version of
the smear fix was an extra action value that made a foot smear when positive: a
neutral-looking 50% prior that gave CEM 8 smears in 16 moves in its one blue run,
so it was replaced the same evening by the snap targets.)

The first version had only the 4 limb scores, so it could not take a foot off
without a new hold; A* does that in its wall C yellow and green betas. The two
foot-off choices and cut_feet were added on 2026-12-18 so every planner has A*'s
move set.

Static mode (ClimbCore.static_only, for the static check after a climb, see
planner/solvers/mpc.py prefer_static): no double dynos are offered and a move the
physics makes only as a jump (search.JUMPS) is not made, as in A*'s static-only
search; the target boxes then cover the static targets only. ClimbCore.extra_goals
adds positions where a climb also ends (the later positions of the beta being
checked).
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field

import gymnasium as gym
import numpy as np

from planner.body import FEET, HANDS, LIMBS
from planner.moves import Candidate, Move, MoveModel, State
from planner.search import JUMPS, _Evaluator, _worker_eval
from planner.solvers.config import EnvParams
from planner.statics import PoseResult

# What an action can do: move a limb to a target (the first 4), take one foot off the
# wall, or cut both feet loose (the moves A* calls foot_off and cut_feet). The action has
# one score per choice (the highest wins), then the (x, y) target offset, used only by
# the first 4 choices, then the toe-or-heel value (HEEL), used only by a foot.
CHOICES = ("LH", "RH", "LF", "RF", "LF_off", "RF_off", "cut_feet")
N_CHOICES = len(CHOICES)
HEEL = N_CHOICES + 2
ACTION_DIM = N_CHOICES + 3


def _fresh_worker_eval(state: State, pose_a: PoseResult, cand: Candidate, known_poses: dict, known_reach: dict,
                       smears: dict) -> tuple:
    """
    Evaluate one edge in a worker that starts from empty pose caches.

    A worker keeps the poses of earlier tasks, and which worker gets which task
    is up to the operating system, so reused poses would make results depend on
    scheduling. Clearing the caches first makes each result depend only on the
    task's inputs, so a fixed seed gives the same beta every run.

    Args:
        state (State): start state.
        pose_a (PoseResult): its pose.
        cand (Candidate): candidate.
        known_poses (dict): poses the parent already has for states this edge may need.
        known_reach (dict): in-between poses the parent already has.
        smears (dict): smear spots referenced by the state or candidate.

    Returns:
        tuple: (moves, new pose cache entries, new reach cache entries, stat counters).
    """
    from planner import search

    search._WORKER.pose_cache.clear()
    search._WORKER.reach_cache.clear()
    return _worker_eval(state, pose_a, cand, known_poses, known_reach, smears)


class EdgeEvaluator(_Evaluator):
    """Evaluates edges serially or in A*'s process pool, deterministically (see _fresh_worker_eval)."""

    def run(self, items: list[tuple[State, PoseResult, Candidate]]) -> list[list[Move]]:
        """
        Evaluate several edges; worker results are merged in submission order.

        Args:
            items (list[tuple[State, PoseResult, Candidate]]): (state, pose, candidate) triples.

        Returns:
            list[list[Move]]: feasible moves of each edge, in the same order.
        """
        m = self.model
        if self.pool is None or len(items) == 1:
            return [m.evaluate(s, p, c) for s, p, c in items]
        futs = [self.pool.submit(_fresh_worker_eval, s, p, c, *self._known(s, c)) for s, p, c in items]
        out = []
        for fut in futs:
            moves, new_p, new_r, stats = fut.result()
            for key, val in new_p.items():
                m.pose_cache.setdefault(key, val)
            for key, val in new_r.items():
                m.reach_cache.setdefault(key, val)
            m.stats.update(stats)
            out.append(moves)
        return out


@dataclass(frozen=True)
class Snapshot:
    """
    A position during planning.

    Attributes:
        state: what each limb is on.
        pose: its optimized pose.
        visited: positions already on the path (moving back to one is invalid).
    """

    state: State
    pose: PoseResult = field(compare=False)
    visited: frozenset = field(compare=False)


@dataclass
class StepOutcome:
    """
    Result of applying one action.

    Attributes:
        move: the move made (None if the action was invalid or infeasible).
        snapshot: position after the action (unchanged when move is None).
        reason: why there is no move ("" otherwise).
        snapped: an allowed hold or smear spot was found for the target (the physics then decided).
    """

    move: Move | None
    snapshot: Snapshot
    reason: str = ""
    snapped: bool = False


class ClimbCore:
    """Snapping, physics evaluation (with an edge cache) and batched rollouts, shared by the env and the cost model."""

    def __init__(self, model: MoveModel, params: EnvParams, evaluator: _Evaluator | None = None):
        """
        Set up the core for one climber on one route.

        Args:
            model (MoveModel): route + climber model (its pose caches are shared with every evaluation).
            params (EnvParams): snapping and scoring settings.
            evaluator (_Evaluator | None): edge evaluator (a process pool); None = serial.

        Returns:
            None
        """
        if params.terminal not in ("informed", "admissible"):
            raise ValueError(f"env.terminal must be 'informed' or 'admissible', got {params.terminal!r}")
        self.model, self.p = model, params
        self.evaluator = evaluator
        self.executed = 1  # planned moves executed per replan (run_mpc sets mpc.receding_horizon)
        self.R2 = model.wall.R_base[:, :2]  # world -> (u, v) wall-plane coordinates
        self.edge_cache: dict[tuple, list[Move]] = {}
        self.cand_cache: dict[State, list[Candidate]] = {}
        self.option_cache: dict[tuple[State, str], dict[str, list[Candidate]]] = {}
        self.box_cache: dict[tuple[State, str], np.ndarray] = {}
        self.foot_ideal_cache: dict[State, np.ndarray] = {}
        # (kind, limbs, target) of moves an executed action tried from a position and the physics rejected;
        # the surrogate planners leave them out of their next plan from that position.
        self.rejected: dict[State, set[tuple]] = {}
        self.stats: Counter = Counter()
        # Static mode (the static check after a climb): no jumps; option_cache and box_cache
        # are kept per mode. extra_goals: positions where a climb also ends (besides the top).
        self.static_only = False
        self.extra_goals: frozenset[State] = frozenset()

    # -- positions -------------------------------------------------------------

    def uv(self, p: np.ndarray) -> np.ndarray:
        """
        Wall-plane coordinates of a world point.

        Args:
            p (np.ndarray): (3,) world point.

        Returns:
            np.ndarray: (2,) (u, v): along wall right and up.
        """
        return np.asarray(p, float) @ self.R2

    def hold_uv(self, hid: str) -> np.ndarray:
        """
        Wall-plane coordinates of a hold or smear spot.

        Args:
            hid (str): hold id.

        Returns:
            np.ndarray: (2,) (u, v).
        """
        return self.uv(self.model.pos(hid))

    def foot_ideal(self, snap: Snapshot, limb: str) -> np.ndarray:
        """
        A* 's natural foot position below the pelvis for a free foot (world point).

        Args:
            snap (Snapshot): position.
            limb (str): "LF" or "RF".

        Returns:
            np.ndarray: (3,) point.
        """
        pelvis = self.foot_ideal_cache.get(snap.state)
        if pelvis is None:
            kin = self.model.sk.fk(snap.pose.q)
            pelvis = kin.P[self.model.sk.pidx("pelvis")]
            self.foot_ideal_cache[snap.state] = pelvis
        side = 1.0 if limb == "RF" else -1.0
        return pelvis - np.array([0, 0.6 * self.model.sk.seg.leg_reach, 0]) + side * 0.1 * self.model.wall.e_right

    def anchor_uv(self, snap: Snapshot, limb: str) -> np.ndarray:
        """
        Point an action's target is relative to: the limb's hold, or for a free hand the other
        hand's hold, or for a free foot its natural position below the pelvis.

        Args:
            snap (Snapshot): position.
            limb (str): moving limb.

        Returns:
            np.ndarray: (2,) (u, v).
        """
        hid = snap.state.hold(limb)
        if hid is not None:
            return self.hold_uv(hid)
        if limb in HANDS:
            other = "RH" if limb == "LH" else "LH"
            return self.hold_uv(snap.state.hold(other))
        return self.uv(self.foot_ideal(snap, limb))

    def target_scale(self, limb: str) -> float:
        """
        Default meters per action unit of a limb's target offset (the smallest target box).

        Args:
            limb (str): limb.

        Returns:
            float: scale.
        """
        m, p = self.model, self.p
        if limb in HANDS:
            return p.hand_target_scale_m if p.hand_target_scale_m is not None else p.hand_target_frac * m.hand_span
        return p.foot_target_scale_m if p.foot_target_scale_m is not None else p.foot_target_frac * m.sk.seg.leg_reach

    def target_box(self, snap: Snapshot, limb: str) -> np.ndarray:
        """
        Meters per action unit of a limb's target offset from a position, along wall right
        and wall up: the default box (target_scale), widened on each axis until it reaches
        every hold and smear spot A*'s move generator offers this limb here
        (target_options). An action can then aim exactly at any of them.

        Args:
            snap (Snapshot): position.
            limb (str): moving limb.

        Returns:
            np.ndarray: (2,) half-widths of the box (u, v).
        """
        key = (snap.state, limb, self.static_only)
        box = self.box_cache.get(key)
        if box is None:
            box = np.full(2, self.target_scale(limb))
            anchor = self.anchor_uv(snap, limb)
            for hid in self.target_options(snap, limb):
                box = np.maximum(box, np.abs(self.hold_uv(hid) - anchor))
            self.box_cache[key] = box
        return box

    # -- snapping --------------------------------------------------------------

    def candidates(self, snap: Snapshot) -> list[Candidate]:
        """
        A*'s candidate moves from a position (cached by state, as in A*).

        Args:
            snap (Snapshot): position.

        Returns:
            list[Candidate]: candidates.
        """
        cands = self.cand_cache.get(snap.state)
        if cands is None:
            cands = self.model.candidates(snap.state, snap.pose)
            self.cand_cache[snap.state] = cands
        return cands

    def allowed_holds(self, snap: Snapshot, limb: str) -> list[Candidate]:
        """
        Hold candidates of one limb (no smears), toe before heel on the same hold.

        Args:
            snap (Snapshot): position.
            limb (str): limb.

        Returns:
            list[Candidate]: "hand" or "foot" candidates of that limb.
        """
        return [c for c in self.candidates(snap)
                if c.limbs == (limb,) and c.kind in ("hand", "foot") and c.contact != "smear"]

    def target_options(self, snap: Snapshot, limb: str) -> dict[str, list[Candidate]]:
        """
        The holds a limb can be aimed at from a position, each with the candidate moves
        A*'s move generator offers to it:
          * a hand: the one-hand move, then the double dyno to the same hold if A* offers
            one (evaluated only when the one-hand move is not static, as in A*); a hold A*
            reaches only with a double dyno is a target of either hand, with only that move;
          * a foot: the toe and/or the heel hook (the action's a[9] picks, see snap_target),
            and each smear spot A* offers it here (a target like a hold).
        In static mode (static_only) there are no double dynos.

        Args:
            snap (Snapshot): position.
            limb (str): limb.

        Returns:
            dict[str, list[Candidate]]: hold id -> candidates, in generator order.
        """
        key = (snap.state, limb, self.static_only)
        out = self.option_cache.get(key)
        if out is None:
            out = {}
            for c in self.allowed_holds(snap, limb):
                out.setdefault(c.target, []).append(c)
            for c in self.candidates(snap):
                if limb in HANDS and c.kind == "double_dyno":
                    if not self.static_only:
                        out.setdefault(c.target, []).append(c)
                elif c.limbs == (limb,) and c.contact == "smear":
                    out.setdefault(c.target, []).append(c)
            self.option_cache[key] = out
        return out

    def _smear_candidate(self, snap: Snapshot, limb: str, target: np.ndarray) -> tuple[Candidate | None, str]:
        """
        A smear at the target point, if A*'s smear rules allow one there.

        Args:
            snap (Snapshot): position.
            limb (str): "LF" or "RF".
            target (np.ndarray): (2,) target (u, v).

        Returns:
            tuple[Candidate | None, str]: the candidate, or None and why not.
        """
        m = self.model
        if not m.cfg.rules.allow_smear:
            return None, "no allowed hold within the snap radius (smearing is off)"
        if not self.p.smear_anywhere:
            best = None
            for c in self.candidates(snap):
                if c.limbs == (limb,) and c.contact == "smear":
                    d = float(np.linalg.norm(self.hold_uv(c.target) - target))
                    if d <= self.p.snap_radius_m and (best is None or d < best[0]):
                        best = (d, c)
            if best is None:
                return None, "no allowed hold or smear spot within the snap radius"
            return best[1], ""
        state = snap.state
        P = m.targets_for(state)
        hands_on = [h for h in HANDS if state.get(h)]
        low_hand = min(P[h][1] for h in hands_on) if hands_on else math.inf
        cur = state.hold(limb)
        u, v = float(target[0]), float(target[1])
        if cur is not None and v < P[limb][1] - m.cfg.rules.max_downclimb_m:
            return None, "smear too far below the foot (rules.max_downclimb_m)"
        if v > low_hand - 0.3:
            return None, "smear not low enough below the hands"
        spot = m.wall.smear_hold(u, v, m.cfg.search.smear_grid_m)
        if spot.id == cur:
            return None, "smear on the spot the foot is already on"
        if any(np.linalg.norm(spot.position - m.pos(h)) < 0.12 for h in m.foot_ids):
            return None, "smear too close to a foothold"
        if any(np.linalg.norm(spot.position - P[h]) > m.body_reach for h in hands_on):
            return None, "smear out of reach of the hands"
        sid = m.smear_spot(u, v)
        return Candidate("foot", (limb,), sid, "smear"), ""

    def snap_action(self, snap: Snapshot, action: np.ndarray) -> tuple[str, list[Candidate], str]:
        """
        Turn a continuous action into the candidate move(s) to evaluate.

        Args:
            snap (Snapshot): position.
            action (np.ndarray): (ACTION_DIM,) action. The highest of the N_CHOICES scores picks
                the choice, after env.off_choice_offset is subtracted from the three off scores
                (the solvers may sample scores outside [-1, 1]; clipping them would create ties);
                the target offset (the next 2 values) is clipped to [-1, 1] and scaled by the
                limb's target box; the last value picks toe (<= 0, or missing) or heel (> 0).

        Returns:
            tuple[str, list[Candidate], str]: moving limb, candidates to try in order (empty if
                invalid), and why it is invalid ("" otherwise).
        """
        a = np.asarray(action, float)
        scores = a[:N_CHOICES].copy()
        scores[4:] -= self.p.off_choice_offset
        k = int(np.argmax(scores))
        if k >= 4:
            limb = "LF" if CHOICES[k] != "RF_off" else "RF"
            return limb, *self.off_candidates(snap, CHOICES[k])
        limb = LIMBS[k]
        offset = np.clip(a[N_CHOICES:N_CHOICES + 2], -1.0, 1.0)
        target = self.anchor_uv(snap, limb) + self.target_box(snap, limb) * offset
        heel = len(a) > HEEL and a[HEEL] > 0.0
        return limb, *self.snap_target(snap, limb, target, heel)

    def off_candidates(self, snap: Snapshot, choice: str) -> tuple[list[Candidate], str]:
        """
        The foot_off or cut_feet move of a choice, if A*'s move rules allow it here
        (a foot comes off only while both hands and the other foot are on; feet are cut
        only while both hands are on).

        Args:
            snap (Snapshot): position.
            choice (str): "LF_off", "RF_off" or "cut_feet".

        Returns:
            tuple[list[Candidate], str]: [the candidate] or [], and why there is none.
        """
        if choice == "cut_feet":
            opts = [c for c in self.candidates(snap) if c.kind == "cut_feet"]
            return (opts[:1], "") if opts else ([], "feet cannot be cut loose here (A*'s rule)")
        foot = choice[:2]
        opts = [c for c in self.candidates(snap) if c.kind == "foot_off" and c.limbs == (foot,)]
        return (opts[:1], "") if opts else ([], f"{foot} cannot come off here (A*'s rule)")

    def snap_target(self, snap: Snapshot, limb: str, target: np.ndarray,
                    heel: bool = False) -> tuple[list[Candidate], str]:
        """
        The allowed hold nearest the target: for a hand wherever the target is, for a foot
        only within the snap radius (else a smear at the target, if A*'s rules allow it).

        Args:
            snap (Snapshot): position.
            limb (str): moving limb.
            target (np.ndarray): (2,) target (u, v).
            heel (bool): for a foot, take the heel hook where A* allows both toe and heel.

        Returns:
            tuple[list[Candidate], str]: candidates to try in order, and why there are none.
        """
        best = None
        for i, hid in enumerate(self.target_options(snap, limb)):
            d = float(np.linalg.norm(self.hold_uv(hid) - target))
            if (limb in HANDS or d <= self.p.snap_radius_m) and (best is None or (d, i) < best[0]):
                best = ((d, i), hid)
        if best is not None:
            return self._pick(snap, limb, best[1], heel), ""
        if limb in FEET:
            cand, why = self._smear_candidate(snap, limb, target)
            return ([cand] if cand else []), why
        return [], "the move generator offers this hand no hold here"

    def _pick(self, snap: Snapshot, limb: str, hid: str, heel: bool) -> list[Candidate]:
        """
        The candidates to try for a limb aimed at an allowed hold: a hand's in generator
        order (one-hand move, then the double dyno); a foot's toe or heel hook as asked,
        or the one A* allows when it allows only one.

        Args:
            snap (Snapshot): position.
            limb (str): moving limb.
            hid (str): a hold from target_options.
            heel (bool): for a foot, prefer the heel hook.

        Returns:
            list[Candidate]: candidates to try in order.
        """
        opts = self.target_options(snap, limb)[hid]
        if limb in HANDS:
            return [c for c in opts if c.kind == "hand"] + [c for c in opts if c.kind == "double_dyno"]
        want = [c for c in opts if (c.contact == "heel") == heel]
        return want[:1] or opts[:1]

    def choice_candidates(self, snap: Snapshot, limb: str, hid: str) -> tuple[list[Candidate], str]:
        """
        Candidates for an explicit (limb, hold) choice (the discrete actions of pgd, which
        has no toe-or-heel choice: a foot takes the toe where both are allowed).

        Args:
            snap (Snapshot): position.
            limb (str): moving limb ("cut" for both feet).
            hid (str | None): target hold id; None takes the foot (or both feet) off.

        Returns:
            tuple[list[Candidate], str]: candidates to try in order, and why there are none.
        """
        if hid is None:  # a foot off the wall, or "cut" for both feet
            return self.off_candidates(snap, "cut_feet" if limb == "cut" else f"{limb}_off")
        if hid not in self.target_options(snap, limb):
            return [], "the move generator does not allow this limb on this hold here"
        return self._pick(snap, limb, hid, heel=False), ""

    # -- physics ---------------------------------------------------------------

    def ensure(self, items: list[tuple[Snapshot, Candidate]]) -> None:
        """
        Evaluate the edges that are not cached yet (in parallel if a pool is set).

        Args:
            items (list[tuple[Snapshot, Candidate]]): (position, candidate) pairs.

        Returns:
            None
        """
        todo, seen = [], set()
        for snap, cand in items:
            key = (snap.state, cand.key)
            if key in self.edge_cache or key in seen:
                self.stats["edge_cache_hits"] += 1
                continue
            seen.add(key)
            todo.append((snap.state, snap.pose, cand))
        if not todo:
            return
        self.stats["edges_new"] += len(todo)
        if self.evaluator is not None:
            results = self.evaluator.run(todo)
        else:
            results = [self.model.evaluate(s, p, c) for s, p, c in todo]
        for (s, _, c), moves in zip(todo, results):
            self.edge_cache[(s, c.key)] = moves

    def best_move(self, snap: Snapshot, cands: list[Candidate]) -> Move | None:
        """
        Cheapest feasible move among the (already evaluated) candidates; a double dyno is
        only considered when the hand move is not static. In static mode jumps (search.JUMPS)
        are left out, as in A*'s static-only search.

        Args:
            snap (Snapshot): position.
            cands (list[Candidate]): candidates in order.

        Returns:
            Move | None: the move, or None if none is feasible.
        """
        best = None
        for i, c in enumerate(cands):
            if i > 0 and best is not None and best.move_type in ("static", "match"):
                break
            for mv in self.edge_cache.get((snap.state, c.key), []):
                if self.static_only and mv.move_type in JUMPS:
                    continue
                if best is None or mv.cost < best.cost:
                    best = mv
        return best

    def needs_fallback(self, snap: Snapshot, cands: list[Candidate]) -> bool:
        """
        Whether the double dyno (second candidate) must be evaluated too.

        Args:
            snap (Snapshot): position.
            cands (list[Candidate]): candidates in order.

        Returns:
            bool: True if there is a second candidate and the first gave no static move.
        """
        if len(cands) < 2:
            return False
        first = self.edge_cache.get((snap.state, cands[0].key), [])
        return not any(mv.move_type in ("static", "match") for mv in first)

    def advance(self, snap: Snapshot, move: Move) -> Snapshot:
        """
        Position after a move.

        Args:
            snap (Snapshot): position before.
            move (Move): the move.

        Returns:
            Snapshot: position after.
        """
        return Snapshot(move.state_to, move.pose_end, snap.visited | {move.state_to})

    def apply(self, snap: Snapshot, cands: list[Candidate], why: str) -> StepOutcome:
        """
        Evaluate snapped candidates and return the outcome.

        Args:
            snap (Snapshot): position.
            cands (list[Candidate]): candidates in order (empty if the action was invalid).
            why (str): reason when cands is empty.

        Returns:
            StepOutcome: the outcome.
        """
        if not cands:
            return StepOutcome(None, snap, why, False)
        self.ensure([(snap, cands[0])])
        if self.needs_fallback(snap, cands):
            self.ensure([(snap, c) for c in cands[1:]])
        mv = self.best_move(snap, cands)
        if mv is None or mv.state_to in snap.visited:
            tried = cands if mv is None else cands[:1]  # with no move at all, every candidate failed
            self.rejected.setdefault(snap.state, set()).update((c.kind, c.limbs, c.target) for c in tried)
            why = ("the physics rejects the move (out of reach or cannot be held)" if mv is None
                   else "moves back to a position already on the path")
            return StepOutcome(None, snap, why, True)
        return StepOutcome(mv, self.advance(snap, mv), "", True)

    def step(self, snap: Snapshot, action: np.ndarray) -> StepOutcome:
        """
        Apply a continuous action.

        Args:
            snap (Snapshot): position.
            action (np.ndarray): (ACTION_DIM,) action.

        Returns:
            StepOutcome: the outcome.
        """
        _, cands, why = self.snap_action(snap, action)
        return self.apply(snap, cands, why)

    def step_choice(self, snap: Snapshot, limb: str, hid: str) -> StepOutcome:
        """
        Apply a discrete (limb, hold) action.

        Args:
            snap (Snapshot): position.
            limb (str): moving limb.
            hid (str): target hold.

        Returns:
            StepOutcome: the outcome.
        """
        cands, why = self.choice_candidates(snap, limb, hid)
        return self.apply(snap, cands, why)

    # -- costs -----------------------------------------------------------------

    def is_goal(self, snap: Snapshot) -> bool:
        """
        Both hands on the top hold, or one of extra_goals (the static check's later positions).

        Args:
            snap (Snapshot): position.

        Returns:
            bool: True at the goal.
        """
        return self.model.is_goal(snap.state) or snap.state in self.extra_goals

    def terminal(self, snap: Snapshot) -> float:
        """
        Remaining-cost estimate after the horizon (A*'s heuristic).

        Args:
            snap (Snapshot): position.

        Returns:
            float: weighted estimate.
        """
        m = self.model
        if self.p.terminal == "informed" and m.typical_move_cost is not None:
            h = m.informed_heuristic(snap.state, snap.pose.com)
        else:
            h = m.admissible_heuristic(snap.state)
        return self.p.terminal_weight * h

    def rollout_costs(self, snaps: list[Snapshot], actions: np.ndarray) -> np.ndarray:
        """
        Cost of each planned action sequence, rolled out with the physics.

        cost = sum of move costs + penalty * (moves not executed after an invalid or
        infeasible action; infeasible_penalty when it is one of the first `executed` moves,
        late_infeasible_penalty after them) + terminal estimate from the last position
        (0 once the goal is reached; the rollout stops there). All rollouts advance one
        move at a time, so the new edges of each depth are evaluated together (in
        parallel with a pool).

        Args:
            snaps (list[Snapshot]): start position of each sequence.
            actions (np.ndarray): (N, H, ACTION_DIM) action sequences.

        Returns:
            np.ndarray: (N,) costs.
        """
        n, horizon = actions.shape[:2]
        costs = np.zeros(n)
        cur = list(snaps)
        alive = np.ones(n, bool)
        done = np.zeros(n, bool)
        for t in range(horizon):
            idx = np.flatnonzero(alive)
            if not len(idx):
                break
            snapped = {}
            for i in idx:
                _, cands, _ = self.snap_action(cur[i], actions[i, t])
                snapped[i] = cands
            self.ensure([(cur[i], snapped[i][0]) for i in idx if snapped[i]])
            self.ensure([(cur[i], c) for i in idx if self.needs_fallback(cur[i], snapped[i]) for c in snapped[i][1:]])
            for i in idx:
                self.stats["rollout_steps"] += 1
                mv = self.best_move(cur[i], snapped[i]) if snapped[i] else None
                if mv is None or mv.state_to in cur[i].visited:
                    per = self.p.infeasible_penalty if t < self.executed else self.p.late_infeasible_penalty
                    costs[i] += per * (horizon - t)
                    alive[i] = False
                    continue
                costs[i] += mv.cost
                cur[i] = self.advance(cur[i], mv)
                if self.is_goal(cur[i]):
                    alive[i] = False
                    done[i] = True
        for i in range(n):
            if not done[i]:
                costs[i] += self.terminal(cur[i])
        return costs

    def start(self) -> Snapshot:
        """
        The cheapest of A*'s start positions.

        Returns:
            Snapshot: the start (raises if there is none).
        """
        return self.starts()[0]

    def starts(self) -> list[Snapshot]:
        """
        Every start position A* searches from (MoveModel.start_states), cheapest first.

        Returns:
            list[Snapshot]: the starts (raises if there is none).
        """
        starts = self.model.start_states()
        if not starts:
            raise RuntimeError("no feasible start position")
        return [Snapshot(st, pose, frozenset({st})) for st, pose in starts]


class ClimbEnv(gym.Env):
    """Gymnasium environment of one climber on one route (see the module docstring)."""

    metadata = {"render_modes": []}

    def __init__(self, core: ClimbCore):
        """
        Wrap a ClimbCore as a gymnasium environment.

        Args:
            core (ClimbCore): snapping and physics.

        Returns:
            None
        """
        super().__init__()
        self.core = core
        self.action_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(ACTION_DIM,), dtype=np.float32)
        # Observation: (u, v) of each limb's point (0 when free) and which limbs are on the wall.
        self.observation_space = gym.spaces.Box(low=-np.inf, high=np.inf, shape=(12,), dtype=np.float32)
        self.snap: Snapshot | None = None
        self.start_snap: Snapshot | None = None

    def observation(self) -> np.ndarray:
        """
        Observation of the current position.

        Returns:
            np.ndarray: (12,) limb (u, v) points then on-wall flags.
        """
        uv = np.zeros((4, 2))
        on = np.zeros(4)
        for i, limb in enumerate(LIMBS):
            hid = self.snap.state.hold(limb)
            if hid is not None:
                uv[i] = self.core.hold_uv(hid)
                on[i] = 1.0
        return np.concatenate([uv.ravel(), on]).astype(np.float32)

    def info(self) -> dict:
        """
        Info dict for the planner: the position object plus its geometry.

        Returns:
            dict: {"snapshot": object array (1,), "limb_uv": (4, 2) each limb's point (for a free
                limb the point its next target is relative to, see ClimbCore.anchor_uv),
                "on_wall": (4,), "target_box": (4, 2) each limb's target box (ClimbCore.target_box)}.
        """
        obs = self.observation()
        snap = np.empty(1, dtype=object)
        snap[0] = self.snap
        uv = np.array([self.core.anchor_uv(self.snap, limb) for limb in LIMBS])
        box = np.array([self.core.target_box(self.snap, limb) for limb in LIMBS])
        return {"snapshot": snap, "limb_uv": uv, "on_wall": obs[8:].astype(np.float64), "target_box": box}

    def reset(self, *, seed: int | None = None, options: dict | None = None) -> tuple[np.ndarray, dict]:
        """
        Go to the start position.

        Args:
            seed (int | None): unused (the start is deterministic).
            options (dict | None): unused.

        Returns:
            tuple[np.ndarray, dict]: observation and info.
        """
        super().reset(seed=seed)
        if self.start_snap is None:
            self.start_snap = self.core.start()
        self.snap = self.start_snap
        return self.observation(), self.info()

    def _result(self, out: StepOutcome) -> tuple[np.ndarray, float, bool, bool, dict]:
        """
        Gymnasium step tuple for an outcome.

        Args:
            out (StepOutcome): outcome.

        Returns:
            tuple[np.ndarray, float, bool, bool, dict]: obs, reward (-cost), terminated, truncated, info.
        """
        if out.move is None:
            reward = -self.core.p.infeasible_penalty
        else:
            self.snap = out.snapshot
            reward = -out.move.cost
        info = self.info()
        info.update(move=out.move, valid=out.move is not None, reason=out.reason, snapped=out.snapped)
        return self.observation(), reward, self.core.is_goal(self.snap), False, info

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict]:
        """
        Apply a continuous action.

        Args:
            action (np.ndarray): (ACTION_DIM,) action.

        Returns:
            tuple[np.ndarray, float, bool, bool, dict]: obs, reward (-cost), terminated, truncated, info.
        """
        return self._result(self.core.step(self.snap, action))

    def step_choice(self, limb: str, hid: str) -> tuple[np.ndarray, float, bool, bool, dict]:
        """
        Apply a discrete (limb, hold) action (used by pgd).

        Args:
            limb (str): moving limb.
            hid (str): target hold.

        Returns:
            tuple[np.ndarray, float, bool, bool, dict]: obs, reward (-cost), terminated, truncated, info.
        """
        return self._result(self.core.step_choice(self.snap, limb, hid))
