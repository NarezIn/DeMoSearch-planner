"""
Climbing states, neighbor generation and transition costs.

A State records what each limb (LH, RH, LF, RF) is on: None (free) or a
(hold id, contact kind) pair, where kind is "hand" for hands and "toe",
"heel" or "smear" for feet. Smear spots are pseudo-holds on the bare wall.

Neighbors move one limb (two for a double dyno or cutting feet). They are
generated with a cheap distance filter only; the inverse-kinematics reach
check and the physics run when the search actually needs the edge
(MoveModel.evaluate).

Transition cost (static moves):
    base_move_cost + w_mid * pose_cost(mid) + w_end * pose_cost(B)
                   + w_reach * stretch(moving limb in the mid pose)
                   + w_shift * |torso(B) - torso(A)|
                   + w_travel * (hand's hold-to-hold distance)^2   (every move; off by default)
where "mid" is the pose holding A's other contacts while the moving limb
touches its target without load. Dynamic moves multiply the static part by
dynamic_multiplier and add launch and catch terms; cutting feet adds a
penalty and a swing term. In the default "static" climbing style
(rules.style) every dynamic move also pays dynamic_penalty.
"""

from __future__ import annotations

import itertools
import math
import re
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import NamedTuple

import numpy as np

from planner.body import FEET, HANDS, LIMBS, BodyProfile, Skeleton
from planner.config import PlannerConfig
from planner.schema import Hold, Route
from planner.statics import PoseOptimizer, PoseResult, contact_point
from planner.wall import ContactSpec, WallModel, contact_spec

LimbEntry = tuple[str, str] | None


class State(NamedTuple):
    """What each limb is on: None or (hold id, kind)."""

    LH: LimbEntry
    RH: LimbEntry
    LF: LimbEntry
    RF: LimbEntry

    def get(self, limb: str) -> LimbEntry:
        """
        Entry of one limb.

        Args:
            limb (str): "LH", "RH", "LF" or "RF".

        Returns:
            LimbEntry: (hold id, kind) or None.
        """
        return getattr(self, limb)

    def with_limb(self, limb: str, entry: LimbEntry) -> "State":
        """
        Copy with one limb changed.

        Args:
            limb (str): limb name.
            entry (LimbEntry): new entry.

        Returns:
            State: new state.
        """
        return self._replace(**{limb: entry})

    def hold(self, limb: str) -> str | None:
        """
        Hold id of a limb.

        Args:
            limb (str): limb name.

        Returns:
            str | None: hold id or None if free.
        """
        e = getattr(self, limb)
        return e[0] if e else None


@dataclass
class Candidate:
    """
    A neighbor that passed the cheap distance filter (not yet evaluated).

    Attributes:
        kind: "hand", "foot", "foot_off", "cut_feet" or "double_dyno".
        limbs: limbs that move.
        target: target hold id (None for removing limbs).
        contact: contact kind on the target.
    """

    kind: str
    limbs: tuple[str, ...]
    target: str | None
    contact: str | None

    @property
    def key(self) -> tuple:
        """
        Hashable identity of the candidate.

        Returns:
            tuple: (kind, limbs, target, contact).
        """
        return (self.kind, self.limbs, self.target, self.contact)


@dataclass
class Move:
    """
    An evaluated, feasible transition between two states.

    Attributes:
        limbs: limbs that moved.
        from_holds: previous hold of each moving limb.
        to_hold: target hold (None when limbs come off).
        contact: contact kind on the target.
        move_type: static, match, foot, heel, smear, foot_off, cut_feet, deadpoint, dyno, dyno_cut,
            full_dyno, double_dyno (see MoveModel._eval_hand and _eval_double_dyno).
        state_from, state_to: the two states.
        cost: total transition cost.
        terms: each cost term separately (they sum to cost).
        pose_mid: in-between pose (None if not used).
        pose_end: optimized pose of state_to.
        max_load: most loaded contact {"limb", "ratio", "pose"}.
        dynamic: projectile details for dynamic moves.
    """

    limbs: tuple[str, ...]
    from_holds: tuple[str | None, ...]
    to_hold: str | None
    contact: str | None
    move_type: str
    state_from: State
    state_to: State
    cost: float
    terms: dict[str, float]
    pose_mid: PoseResult | None
    pose_end: PoseResult
    max_load: dict
    dynamic: dict | None = None
    notes: list[str] = field(default_factory=list)


def state_str(s: State, holds: dict[str, Hold] | None = None) -> str:
    """
    Short text form of a state.

    Args:
        s (State): state.
        holds (dict[str, Hold] | None): holds for short names.

    Returns:
        str: e.g. "LH 005 RH 005 LF 001 RF 002(heel)".
    """
    parts = []
    for limb in LIMBS:
        e = s.get(limb)
        if e is None:
            parts.append(f"{limb} -")
        else:
            name = holds[e[0]].short if holds and e[0] in holds else e[0]
            parts.append(f"{limb} {name}" + ("" if e[1] in ("hand", "toe") else f"({e[1]})"))
    return " ".join(parts)


class MoveModel:
    """Everything the search needs about one climber on one route."""

    def __init__(self, route: Route, profile: BodyProfile, cfg: PlannerConfig):
        """
        Build the wall model, skeleton, optimizer and caches.

        Args:
            route (Route): validated route.
            profile (BodyProfile): climber.
            cfg (PlannerConfig): config.

        Returns:
            None
        """
        self.route, self.cfg = route, cfg
        self.wall = WallModel(list(route.holds.values()), route.wall_bottom_y, params=cfg.wall)
        self.sk = Skeleton(profile, cfg)
        self.opt = PoseOptimizer(self.sk, self.wall, cfg)
        self.holds: dict[str, Hold] = dict(route.holds)
        self.hand_ids = [h.id for h in route.holds.values() if h.is_route]
        if cfg.rules.feet_on == "route":
            self.foot_ids = list(self.hand_ids)
        elif cfg.rules.feet_on == "any":
            self.foot_ids = list(route.holds)
        else:
            raise ValueError(f"rules.feet_on must be 'any' or 'route', got {cfg.rules.feet_on!r}")
        self.top = route.top_hold_id
        self.pose_cache: dict[State, PoseResult] = {}
        self.reach_cache: dict[tuple, PoseResult] = {}
        self.stats: Counter = Counter()
        s = self.sk.seg
        sl = cfg.search.reach_slack
        self.hand_span = (2 * s.arm_reach + s.shoulder_width) * sl
        self.body_reach = (s.leg_reach + s.pelvis + s.thorax + s.arm_reach) * sl
        self.dyn_extra = cfg.moves.max_dynamic_extra_reach_m if cfg.rules.allow_dynamic else 0.0
        self.top_y = float(self.holds[self.top].position[1])
        self.max_gain = self.hand_span + self.dyn_extra
        self.pose_lb = self._pose_cost_lower_bound()
        # Every move pays base_move_cost + w_end * pose_cost(end) (dynamic moves
        # multiply that by a multiplier >= 1 and may add penalties), so this never overestimates.
        self.min_move_cost = cfg.moves.base_move_cost + cfg.moves.w_end * self.pose_lb
        # A double dyno can put both hands on the top hold in one move.
        self.double_dyno_top = bool(cfg.rules.allow_dynamic and self.holds[self.top].two_hands)
        if cfg.search.heuristic not in ("admissible", "informed"):
            raise ValueError(f"search.heuristic must be 'admissible' or 'informed', got {cfg.search.heuristic!r}")
        if cfg.rules.style not in ("static", "dynamic"):
            raise ValueError(f"rules.style must be 'static' or 'dynamic', got {cfg.rules.style!r}")
        if min(cfg.moves.dynamic_multiplier, cfg.moves.dynamic_style_multiplier) < 1.0:
            raise ValueError("moves.dynamic_multiplier and moves.dynamic_style_multiplier must be >= 1")
        # Informed heuristic scale; set by start_states() from the cheapest start pose.
        self.typical_move_cost: float | None = None
        # Height of the higher hand above the center of mass in the cheapest start
        # pose; set by start_states(). The informed heuristic uses it to turn the
        # body's height into an estimate of how far the hands still have to go.
        self.hand_above_com: float | None = None

    def _pose_cost_lower_bound(self) -> float:
        """
        Lower bound on the pose cost of any state on this route.

        The contact forces must carry the body weight W, so sum_i |F_i| >= W.
        The finger and foot terms are sum_i a_i |F_i|^2 with
        a_i = w_i / capacity_i^2; their minimum under that constraint is
        W^2 / sum_i (1 / a_i) (Cauchy-Schwarz), taken with all four limbs on
        the strongest hold type available to them. Every other term is >= 0.

        Returns:
            float: lower bound (0 if a finger/foot weight is 0).
        """
        cc, cp, cap = self.cfg.costs, self.cfg.contact, self.sk.cap
        if cc.w_finger <= 0 or cc.w_foot <= 0:
            return 0.0
        dummy = np.zeros(3)
        hand_cap = max(contact_spec("LH", "hand", self.holds[h], dummy, cap, cp, self.wall).capacity
                       for h in self.hand_ids)
        foot_caps = [contact_spec("LF", "toe", self.holds[h], dummy, cap, cp, self.wall).capacity for h in self.foot_ids]
        foot_caps += [cap.foot_force * cp.heel_capacity_frac, cap.foot_force * cp.smear_capacity_frac]
        foot_cap = max(foot_caps)
        inv = 2 * hand_cap ** 2 / cc.w_finger + 2 * foot_cap ** 2 / cc.w_foot
        return self.sk.weight_n ** 2 / inv

    # -- geometry -------------------------------------------------------------

    def pos(self, hid: str) -> np.ndarray:
        """
        Position of a hold or smear spot.

        Args:
            hid (str): hold id.

        Returns:
            np.ndarray: (3,) position.
        """
        return self.holds[hid].position

    def targets_for(self, state: State) -> dict[str, np.ndarray]:
        """
        Contact point of every attached limb, spreading limbs that share a hold.

        Args:
            state (State): state.

        Returns:
            dict[str, np.ndarray]: limb -> target point.
        """
        groups: dict[str, list[str]] = defaultdict(list)
        for limb in ("LH", "LF", "RF", "RH"):  # left-to-right order on a shared hold
            h = state.hold(limb)
            if h is not None:
                groups[h].append(limb)
        off = self.cfg.contact.match_offset_m
        out = {}
        for hid, limbs in groups.items():
            n = len(limbs)
            for i, limb in enumerate(limbs):
                out[limb] = self.pos(hid) + (i - (n - 1) / 2.0) * 2 * off * self.wall.e_right
        return out

    def contacts_for(self, state: State, exclude: str | None = None,
                     targets: dict[str, np.ndarray] | None = None) -> list[ContactSpec]:
        """
        Contact specs of all attached limbs.

        Args:
            state (State): state.
            exclude (str | None): limb to leave out (the moving one).
            targets (dict[str, np.ndarray] | None): precomputed targets.

        Returns:
            list[ContactSpec]: contacts.
        """
        targets = targets or self.targets_for(state)
        out = []
        for limb in LIMBS:
            e = state.get(limb)
            if e is None or limb == exclude:
                continue
            out.append(contact_spec(limb, e[1], self.holds[e[0]], targets[limb], self.sk.cap, self.cfg.contact,
                                    self.wall))
        return out

    def smear_spot(self, u: float, v: float) -> str:
        """
        Get or create a smear spot on the grid near (u, v).

        Args:
            u (float): wall u coordinate.
            v (float): wall v coordinate (height).

        Returns:
            str: smear spot id.
        """
        h = self.wall.smear_hold(u, v, self.cfg.search.smear_grid_m)
        if h.id not in self.holds:
            self.holds[h.id] = h
        return h.id

    # -- poses ----------------------------------------------------------------

    def pose(self, state: State, q0: np.ndarray | None = None) -> PoseResult:
        """
        Optimized pose of a state (cached).

        Args:
            state (State): state.
            q0 (np.ndarray | None): warm start.

        Returns:
            PoseResult: pose.
        """
        res = self.pose_cache.get(state)
        if res is None:
            self.stats["pose_solves"] += 1
            res = self.opt.solve(self.contacts_for(state), q0=q0)
            self.pose_cache[state] = res
        return res

    def reach_pose(self, state_b: State, limb: str, q0: np.ndarray | None) -> PoseResult:
        """
        In-between pose: B's contacts without `limb`, which touches its target unloaded (cached).

        Args:
            state_b (State): end state.
            limb (str): moving limb.
            q0 (np.ndarray | None): warm start (pose of the start state).

        Returns:
            PoseResult: pose.
        """
        key = (state_b, limb)
        res = self.reach_cache.get(key)
        if res is None:
            self.stats["reach_solves"] += 1
            targets = self.targets_for(state_b)
            contacts = self.contacts_for(state_b, exclude=limb, targets=targets)
            kind = state_b.get(limb)[1]
            res = self.opt.solve(contacts, reach={limb: (targets[limb], kind)}, q0=q0)
            self.reach_cache[key] = res
        return res

    def stretch(self, pose: PoseResult, limb: str, kind: str) -> float:
        """
        Near-full-extension measure of a limb: ((ext - e0) / (1 - e0))^2 above e0.

        Args:
            pose (PoseResult): pose.
            limb (str): limb.
            kind (str): contact kind (heel uses the heel point).

        Returns:
            float: stretch term (0 when relaxed).
        """
        kin = self.sk.fk(pose.q)
        end = contact_point(self.sk, limb, kind)
        ext = float(np.linalg.norm(kin.P[end] - kin.P[self.sk.limb_root_point[limb]])) / self.sk.limb_length[limb]
        e0 = self.cfg.moves.reach_ext_start
        return (max(0.0, ext - e0) / (1.0 - e0)) ** 2

    # -- search interface ---------------------------------------------------

    def is_goal(self, state: State) -> bool:
        """
        Both hands on the top hold.

        Args:
            state (State): state.

        Returns:
            bool: True at the goal.
        """
        return state.hold("LH") == self.top and state.hold("RH") == self.top

    def heuristic(self, state: State, com: np.ndarray | None = None) -> float:
        """
        A*'s estimate of the remaining cost (search.heuristic picks which one). The
        informed estimate is scaled by search.informed_scale; the admissible one is not.

        Args:
            state (State): state.
            com (np.ndarray | None): center of mass of the state's pose (or the
                closest known pose), used by the informed heuristic; None = hands only.

        Returns:
            float: estimate (times heuristic_weight).
        """
        if self.cfg.search.heuristic == "informed" and self.typical_move_cost is not None:
            return self.cfg.search.informed_scale * self.informed_heuristic(state, com)
        return self.admissible_heuristic(state)

    def informed_heuristic(self, state: State, com: np.ndarray | None = None) -> float:
        """
        Fast, non-admissible estimate of the remaining cost.

        Progress is measured by a blend of the higher hand's height and the
        body's height: gap = (1 - c) * (top - higher hand) + c * (top - hand_above_com
        - COM height), with c = informed_com_weight. The body term rewards moves
        that bring the body up (high feet, a higher stance), not only the hands.
        The hands rise about informed_rise_frac * body height per hand move, with
        informed_feet_per_hand foot moves in between, and the second hand needs
        one more move to match; each move costs about
        typical_move_cost = base_move_cost + (w_mid + w_end) * pose_cost(best start).

        Args:
            state (State): state.
            com (np.ndarray | None): center of mass of the state's pose; None = hands only.

        Returns:
            float: estimate (times heuristic_weight).
        """
        sp = self.cfg.search
        on_top = sum(state.hold(h) == self.top for h in HANDS)
        if on_top == 2:
            return 0.0
        if on_top == 1:
            n = 1.0
        else:
            ys = [float(self.pos(state.hold(h))[1]) for h in HANDS if state.hold(h)]
            gap = self.top_y - (max(ys) if ys else 0.0)
            c = sp.informed_com_weight
            if com is not None and self.hand_above_com is not None and c > 0:
                body_gap = self.top_y - self.hand_above_com - float(com[1])
                gap = (1.0 - c) * gap + c * body_gap
            rise = sp.informed_rise_frac * self.sk.seg.height
            n = max(1.0, gap / rise) * (1.0 + sp.informed_feet_per_hand) + 1.0
        return sp.heuristic_weight * n * self.typical_move_cost

    def admissible_heuristic(self, state: State) -> float:
        """
        Admissible estimate of the remaining cost.

        (moves still needed) * min_move_cost. A hand move puts that hand at
        most max_gain (hand span plus dynamic extra reach) above the other
        hand, so the higher hand rises by at most max_gain per move: reaching
        the top takes at least max(1, gap / max_gain) moves (fractional, which
        keeps a gradient), and the second hand needs one more, unless a
        double dyno can bring both hands to a two-hand top hold at once.
        min_move_cost is base_move_cost plus w_end times a lower bound on any
        pose cost (see _pose_cost_lower_bound), so the estimate never
        overestimates.

        Args:
            state (State): state.

        Returns:
            float: lower bound on the remaining cost (times heuristic_weight).
        """
        on_top = sum(state.hold(h) == self.top for h in HANDS)
        if on_top == 2:
            return 0.0
        if on_top == 1:
            n = 1.0
        else:
            ys = [float(self.pos(state.hold(h))[1]) for h in HANDS if state.hold(h)]
            gap = self.top_y - (max(ys) if ys else 0.0)
            n = max(1.0, gap / self.max_gain) + (0.0 if self.double_dyno_top else 1.0)
        return self.cfg.search.heuristic_weight * n * self.min_move_cost

    def start_states(self) -> list[tuple[State, PoseResult]]:
        """
        Feasible start states: hands on the start hold(s), feet on reachable holds.

        Returns:
            list[tuple[State, PoseResult]]: (state, pose), cheapest first.
        """
        starts = self.route.start_hold_ids
        if len(starts) == 2:
            a, b = sorted(starts, key=lambda h: float(self.pos(h) @ self.wall.e_right))
        else:
            a = b = starts[0]
        hands = dict(LH=(a, "hand"), RH=(b, "hand"))
        base = State(hands["LH"], hands["RH"], None, None)
        hp = self.targets_for(base)
        hand_mid = 0.5 * (hp["LH"] + hp["RH"])
        H = self.sk.seg.height
        er = self.wall.e_right
        ideal = {f: hand_mid - np.array([0, 0.62 * H, 0]) + sx * 0.6 * self.sk.seg.hip_width * er
                 for f, sx in (("LF", -1), ("RF", 1))}
        foot_opts = []
        low_hand = min(hp["LH"][1], hp["RH"][1])
        for hid in self.foot_ids:
            p = self.pos(hid)
            if hid in (a, b) or p[1] > low_hand - 0.3:
                continue
            if max(np.linalg.norm(p - hp["LH"]), np.linalg.norm(p - hp["RH"])) > self.body_reach:
                continue
            foot_opts.append((hid, "toe"))
        if self.cfg.rules.allow_smear:
            for f in FEET:
                uvw = self.wall.to_wall(ideal[f])
                foot_opts.append((self.smear_spot(uvw[0], uvw[1]), "smear"))
        pairs = []
        for lf in foot_opts:
            for rf in foot_opts:
                if lf[0] == rf[0]:
                    continue
                ul, ur = float(self.pos(lf[0]) @ er), float(self.pos(rf[0]) @ er)
                if ul > ur + 0.15:
                    continue
                score = np.linalg.norm(self.pos(lf[0]) - ideal["LF"]) + np.linalg.norm(self.pos(rf[0]) - ideal["RF"])
                score += 0.3 * ((lf[1] == "smear") + (rf[1] == "smear"))
                pairs.append((score, lf, rf))
        pairs.sort(key=lambda t: t[0])
        out = []
        q0 = None
        for _, lf, rf in pairs[: 3 * self.cfg.search.max_start_states]:
            st = State(hands["LH"], hands["RH"], lf, rf)
            res = self.pose(st, q0=q0)
            if res.feasible:
                out.append((st, res))
                q0 = res.q
                if len(out) >= self.cfg.search.max_start_states:
                    break
        out.sort(key=lambda t: t[1].cost)
        if out:
            mv = self.cfg.moves
            best_state, best_pose = out[0]
            self.typical_move_cost = mv.base_move_cost + (mv.w_mid + mv.w_end) * best_pose.cost
            top_hand = max(float(self.pos(best_state.hold(h))[1]) for h in HANDS)
            self.hand_above_com = top_hand - float(best_pose.com[1])
        return out

    def finish_check(self, max_tries: int = 8) -> dict:
        """
        Can both hands hold the top hold at all? Tries the finish position with
        the feet off and on the footholds nearest a natural stance below it.

        This is a diagnostic, not a proof: only a few foot placements are tried.

        Args:
            max_tries (int): pose optimizations to spend at most.

        Returns:
            dict: {"ok": bool, "tried": int, "best": state text or None, "best_cost": float or None,
                   "reasons": list of failure reasons (most common first)}.
        """
        top = self.pos(self.top)
        er = self.wall.e_right
        H = self.sk.seg.height
        ideal = top - np.array([0.0, 0.62 * H, 0.0])
        near = []
        for hid in self.foot_ids:
            p = self.pos(hid)
            if hid == self.top or p[1] > top[1] - 0.4 or np.linalg.norm(p - top) > self.body_reach:
                continue
            near.append((float(np.linalg.norm(p - ideal)), hid))
        near = [hid for _, hid in sorted(near)[:4]]
        combos: list[tuple[str | None, str | None]] = [(None, None)]
        for a, b in itertools.combinations(near, 2):
            left, right = (a, b) if float(self.pos(a) @ er) <= float(self.pos(b) @ er) else (b, a)
            combos.append((left, right))
        combos += [(h, None) for h in near[:2]]
        hands = (self.top, "hand")
        reasons: Counter = Counter()
        best = None
        tried = 0
        for lf, rf in combos[:max_tries]:
            st = State(hands, hands, (lf, "toe") if lf else None, (rf, "toe") if rf else None)
            res = self.pose(st)
            tried += 1
            if res.feasible:
                if best is None or res.cost < best[1]:
                    best = (st, res.cost)
            else:
                for r in res.reason.split("; "):
                    r = r.split(" by ")[0].split(" at ")[0].split(" (")[0]
                    reasons[" ".join(re.sub(r"[\d.]+ ?(cm|%)?", "", r).split())] += 1
        return dict(ok=best is not None, tried=tried, best=state_str(best[0], self.holds) if best else None,
                    best_cost=round(best[1], 3) if best else None, reasons=[r for r, _ in reasons.most_common()])

    def may_share(self, hid: str) -> bool:
        """
        Whether a hand and a foot fit on a hold together (rules.hand_foot_share_min_m).

        Args:
            hid (str): hold id.

        Returns:
            bool: True if the hold's larger footprint side is big enough.
        """
        return max(self.holds[hid].footprint_m) >= self.cfg.rules.hand_foot_share_min_m

    def shared_small_hold(self, state: State) -> str | None:
        """
        A hold that a hand and a foot share although it is too small for both.

        Args:
            state (State): position.

        Returns:
            str | None: the hold's short id, or None.
        """
        hand_holds = {state.hold(h) for h in HANDS} - {None}
        for f in FEET:
            hid = state.hold(f)
            if hid in hand_holds and not self.may_share(hid):
                return self.holds[hid].short
        return None

    def candidates(self, state: State, pose: PoseResult) -> list[Candidate]:
        """
        Neighbors that pass the cheap distance filter.

        Args:
            state (State): current state.
            pose (PoseResult): its optimized pose (for hip position).

        Returns:
            list[Candidate]: candidates.
        """
        cfg, sp, rules = self.cfg, self.cfg.search, self.cfg.rules
        P = self.targets_for(state)
        out: list[Candidate] = []
        hands_on = [h for h in HANDS if state.get(h)]
        feet_on = [f for f in FEET if state.get(f)]
        down = rules.max_downclimb_m
        # A one-hand dyno that cuts the feet (dyno_cut, full_dyno) does not need the
        # feet to stay in reach of the target: the landing pose and the jump physics
        # decide (MoveModel._eval_hand).
        cut_dyno = bool(rules.allow_dynamic and rules.allow_cut_feet and feet_on)
        # hand moves (a hand that let go in a dyno grabs again from here)
        for h in HANDS:
            other = "RH" if h == "LH" else "LH"
            if state.get(other) is None:
                continue  # the only hand on the wall stays until the free hand has grabbed
            cur = state.hold(h)
            opts = []
            # Targets beyond the feet's reach, open only to dynos that cut the feet. Kept
            # apart so that they never take the place of a target within the feet's reach.
            far = []
            for hid in self.hand_ids:
                if hid == cur:
                    continue
                if hid == state.hold(other) and not self.holds[hid].two_hands:
                    continue
                if not self.may_share(hid) and any(state.hold(f) == hid for f in FEET):
                    continue
                t = self.pos(hid)
                if cur is not None and t[1] < P[h][1] - down:
                    continue
                if state.get(other) and np.linalg.norm(t - P[other]) > self.hand_span + self.dyn_extra:
                    continue
                beyond_feet = any(np.linalg.norm(t - P[f]) > self.body_reach + self.dyn_extra for f in feet_on)
                if beyond_feet and not cut_dyno:
                    continue
                ref = P[h] if cur is not None else P[other]  # a free hand starts near the other hand
                (far if beyond_feet else opts).append((-(t[1]), float(np.linalg.norm(t - ref)), hid))
            opts.sort()
            far.sort()
            for _, _, hid in opts[: sp.max_hand_targets] + far[: sp.max_hand_targets]:
                out.append(Candidate("hand", (h,), hid, "hand"))
        # foot moves
        kin = self.sk.fk(pose.q)
        pelvis = kin.P[self.sk.pidx("pelvis")]
        er = self.wall.e_right
        low_hand = min(P[h][1] for h in hands_on) if hands_on else math.inf
        for f in FEET:
            other = "RF" if f == "LF" else "LF"
            side = 1.0 if f == "RF" else -1.0
            hip = kin.P[self.sk.limb_root_point[f]]
            ideal = pelvis - np.array([0, 0.6 * self.sk.seg.leg_reach, 0]) + side * 0.1 * er
            cur = state.hold(f)
            on_heel = state.get(f) is not None and state.get(f)[1] == "heel"
            toe_opts, heel_opts = [], []
            for hid in self.foot_ids:
                if (hid == cur and not on_heel) or self.holds[hid].is_smear:
                    continue  # a heel hook may turn into a toe on the same hold (rock over onto it)
                if not self.may_share(hid) and any(state.hold(h) == hid for h in HANDS):
                    continue
                t = self.pos(hid)
                if cur is not None and t[1] < P[f][1] - down:
                    continue
                if any(np.linalg.norm(t - P[h]) > self.body_reach for h in hands_on):
                    continue
                if state.get(other) and np.linalg.norm(t - P[other]) > 1.9 * self.sk.seg.leg_reach:
                    continue
                if t[1] <= low_hand - 0.15:
                    toe_opts.append((float(np.linalg.norm(t - ideal)), hid))
                if (rules.allow_heel_hooks and hid != cur and t[1] >= hip[1] + sp.heel_min_above_hip_m
                        and np.linalg.norm(t - hip) <= self.sk.seg.leg_reach * sp.reach_slack):
                    heel_opts.append((float(np.linalg.norm(t - hip)), hid))
            toe_opts.sort()
            heel_opts.sort()
            for _, hid in toe_opts[: sp.max_foot_targets]:
                out.append(Candidate("foot", (f,), hid, "toe"))
            for _, hid in heel_opts[: sp.max_heel_targets]:
                out.append(Candidate("foot", (f,), hid, "heel"))
            if rules.allow_smear:
                uvw = self.wall.to_wall(ideal)
                g = sp.smear_grid_m
                spots = []
                for du in (0.0, -side * g, side * g):
                    for dv in (0.0, g, -g):
                        u, v = uvw[0] + du, uvw[1] + dv
                        if cur is not None and v < P[f][1] - down:
                            continue
                        if v > low_hand - 0.3:
                            continue
                        sid = self.smear_spot(u, v)
                        sp_pos = self.pos(sid)
                        if sid == cur or any(np.linalg.norm(sp_pos - self.pos(h)) < 0.12 for h in self.foot_ids):
                            continue
                        if any(np.linalg.norm(sp_pos - P[h]) > self.body_reach for h in hands_on):
                            continue
                        spots.append((float(np.linalg.norm(sp_pos - ideal)), sid))
                spots = sorted(set(spots))
                for _, sid in spots[: sp.max_smear_targets]:
                    out.append(Candidate("foot", (f,), sid, "smear"))
            if rules.allow_flag_moves and cur is not None and state.get(other) and len(hands_on) == 2:
                out.append(Candidate("foot_off", (f,), None, None))
        if rules.allow_cut_feet and feet_on and len(hands_on) == 2:
            out.append(Candidate("cut_feet", tuple(feet_on), None, None))
        if rules.allow_dynamic and len(hands_on) == 2:
            ymax = max(P[h][1] for h in HANDS)
            for hid in self.hand_ids:
                hold = self.holds[hid]
                if not hold.two_hands or hid in (state.hold("LH"), state.hold("RH")):
                    continue
                t = hold.position
                if t[1] < ymax + 0.3:
                    continue
                if all(np.linalg.norm(t - P[h]) <= self.hand_span + self.dyn_extra for h in HANDS):
                    out.append(Candidate("double_dyno", ("LH", "RH"), hid, "hand"))
        return out

    # -- evaluation -----------------------------------------------------------

    def _max_load(self, poses: list[tuple[str, PoseResult]]) -> dict:
        """
        Most loaded contact over several poses.

        Args:
            poses (list[tuple[str, PoseResult]]): (label, pose) pairs.

        Returns:
            dict: {"limb", "ratio", "pose"}.
        """
        best = dict(limb="", ratio=0.0, pose="")
        for label, p in poses:
            if p is None:
                continue
            for limb, r in p.contact_ratios.items():
                if r > best["ratio"]:
                    best = dict(limb=limb, ratio=round(float(r), 4), pose=label)
        return best

    def _shift(self, a: PoseResult, b: PoseResult) -> float:
        """
        Torso displacement between two poses.

        Args:
            a (PoseResult): start pose.
            b (PoseResult): end pose.

        Returns:
            float: distance in meters.
        """
        return float(np.linalg.norm(b.torso - a.torso))

    def evaluate(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Run the reach check and physics for a candidate; return feasible moves.

        Args:
            state (State): start state.
            pose_a (PoseResult): its pose.
            cand (Candidate): candidate.

        Returns:
            list[Move]: zero or more feasible moves (e.g. static, or dynamic fallbacks).
        """
        self.stats["edges_evaluated"] += 1
        if cand.kind == "hand":
            return self._eval_hand(state, pose_a, cand)
        if cand.kind == "foot":
            return self._eval_foot(state, pose_a, cand)
        if cand.kind == "foot_off":
            return self._eval_foot_off(state, pose_a, cand)
        if cand.kind == "cut_feet":
            return self._eval_cut_feet(state, pose_a, cand)
        if cand.kind == "double_dyno":
            return self._eval_double_dyno(state, pose_a, cand)
        raise ValueError(cand.kind)

    def score_move(self, state: State, b: State, limb: str, dynamic: bool = False,
                   q0: np.ndarray | None = None) -> tuple[Move | None, str]:
        """
        Cost a given move the way the search would; used to replay a beta written by a person.

        The move takes `limb` to its entry in b: a hold, or off the wall. A dynamic hand
        move may also let go of the other hand and cut the feet, as b says, and its type
        (deadpoint, dyno, dyno_cut, full_dyno) follows from that. Other moves change only
        `limb`, except cut_feet (both feet off).

        Args:
            state (State): position before the move.
            b (State): position after the move.
            limb (str): the limb that moves.
            dynamic (bool): the move is a jump (hand moves only).
            q0 (np.ndarray | None): warm start for the pose before the move.

        Returns:
            tuple[Move | None, str]: the move and a note ("" or a remark), or None and why
                the planner's model rejects the move.
        """
        pose_a = self.pose(state, q0=q0)
        if not pose_a.feasible:
            return None, f"the position before the move cannot be held: {pose_a.reason}"
        entry = b.get(limb)
        shared = self.shared_small_hold(b)
        if shared:
            return None, (f"a hand and a foot share hold {shared}, smaller than "
                          f"{self.cfg.rules.hand_foot_share_min_m * 100:.0f} cm (rules.hand_foot_share_min_m)")
        if limb in FEET:
            return self._score_foot(state, b, limb, entry, pose_a)
        if entry is None:
            return None, "a hand only lets go during a dyno; the planner has no move for it"
        other = "RH" if limb == "LH" else "LH"
        base = state.with_limb(limb, entry)
        mid = self.reach_pose(base, limb, q0=pose_a.q)
        pose_base = self.pose(base, q0=mid.q)
        static_ok = mid.feasible and pose_base.feasible
        cand = Candidate("hand", (limb,), entry[0], "hand")
        if not dynamic:
            if b != base:
                return None, "a static hand move changes only that hand"
            if static_ok:
                mtype = "match" if state.hold(other) == entry[0] else "static"
                return self._move(state, b, cand, mtype, self._static_terms(pose_a, mid, pose_base, limb, "hand"),
                                  mid, pose_base), ""
            if not mid.feasible:
                if mid.out_of_reach:
                    short = mid.residuals.get("ik_error_m", 0.0)
                    return None, f"out of static reach by {short * 100:.0f} cm"
                return None, f"the reaching position cannot be held: {mid.reason}"
            return None, f"the position after the move cannot be held: {pose_base.reason}"
        released = state.get(other) is not None and b.get(other) is None
        cut = any(state.get(f) is not None for f in FEET) and all(b.get(f) is None for f in FEET)
        expect = base.with_limb(other, None) if released else base
        if cut:
            expect = expect.with_limb("LF", None).with_limb("RF", None)
        if b != expect:
            return None, "a dynamic hand move may only also let go of the other hand and cut both feet"
        if not cut and mid.out_of_reach and mid.residuals.get("ik_error_m", 0.0) > self.dyn_extra:
            # as in _eval_hand: only a jump that cuts the feet may go past this
            return None, f"out of jumping reach by {mid.residuals['ik_error_m'] * 100:.0f} cm (jumps add up to {self.dyn_extra * 100:.0f} cm)"
        pose_b = pose_base if b == base else self.pose(b, q0=pose_base.q)
        if not pose_b.feasible:
            return None, f"the position after the catch cannot be held: {pose_b.reason}"
        dyn = self._dynamic(pose_a, pose_b, (limb,), feet_cut=cut)
        if not dyn["feasible"]:
            return None, (f"the jump needs {dyn['launch_ratio']:.0%} of the push strength (limit "
                          f"{self.cfg.moves.launch_limit:.0%}) and the catch {dyn['catch_ratio']:.0%} of the hold "
                          f"(limit {self.cfg.costs.safety_limit:.0%})")
        mtype = {(False, False): "deadpoint", (True, False): "dyno", (False, True): "dyno_cut",
                 (True, True): "full_dyno"}[(released, cut)]
        note = "a static reach works here, so the search would not jump" if static_ok else ""
        return self._dynamic_move(state, b, cand, mtype, pose_a, pose_b, dyn, limb), note

    def _score_foot(self, state: State, b: State, limb: str, entry: LimbEntry,
                    pose_a: PoseResult) -> tuple[Move | None, str]:
        """
        score_move for a foot: a foot move, a foot off, or both feet cut.

        Args:
            state (State): position before the move.
            b (State): position after the move.
            limb (str): the foot that moves.
            entry (LimbEntry): its entry in b.
            pose_a (PoseResult): pose before the move.

        Returns:
            tuple[Move | None, str]: as score_move.
        """
        if entry is not None:
            cand = Candidate("foot", (limb,), entry[0], entry[1])
            expect = state.with_limb(limb, entry)
        elif all(b.get(f) is None for f in FEET) and all(state.get(f) is not None for f in FEET):
            cand = Candidate("cut_feet", FEET, None, None)
            expect = b
        else:
            cand = Candidate("foot_off", (limb,), None, None)
            expect = state.with_limb(limb, None)
        if b != expect:
            return None, "a foot move changes only that foot (or cuts both feet)"
        found = next((m for m in self.evaluate(state, pose_a, cand) if m.state_to == b), None)
        if found is not None:
            return found, ""
        pose_b = self.pose(b, q0=pose_a.q)
        if cand.kind == "foot":
            mid = self.reach_pose(b, limb, q0=pose_a.q)
            if not mid.feasible:
                if mid.out_of_reach:
                    return None, f"the foot is out of reach by {mid.residuals.get('ik_error_m', 0.0) * 100:.0f} cm"
                return None, f"the other three limbs cannot hold while the foot moves: {mid.reason}"
        if not pose_b.feasible:
            return None, f"the position after the move cannot be held: {pose_b.reason}"
        if cand.kind == "cut_feet":
            return None, "the swing after cutting the feet overloads the hands"
        return None, "the planner's model rejects it"

    def _static_terms(self, pose_a: PoseResult, mid: PoseResult | None, pose_b: PoseResult, limb: str | None,
                      kind: str | None) -> dict[str, float]:
        """
        Cost terms shared by static moves.

        Args:
            pose_a (PoseResult): start pose.
            mid (PoseResult | None): in-between pose.
            pose_b (PoseResult): end pose.
            limb (str | None): moving limb (for the stretch term).
            kind (str | None): its contact kind.

        Returns:
            dict[str, float]: weighted terms.
        """
        mv = self.cfg.moves
        t = dict(base=mv.base_move_cost, mid=0.0, end=mv.w_end * pose_b.cost, reach=0.0,
                 shift=mv.w_shift * self._shift(pose_a, pose_b))
        if mid is not None:
            t["mid"] = mv.w_mid * mid.cost
            if limb is not None:
                t["reach"] = mv.w_reach * self.stretch(mid, limb, kind)
        return t

    def _move(self, state: State, b: State, cand: Candidate, mtype: str, terms: dict[str, float],
              mid: PoseResult | None, pose_b: PoseResult, dynamic: dict | None = None) -> Move:
        """
        Package a feasible move.

        Args:
            state (State): start state.
            b (State): end state.
            cand (Candidate): candidate.
            mtype (str): move type.
            terms (dict[str, float]): cost terms.
            mid (PoseResult | None): in-between pose.
            pose_b (PoseResult): end pose.
            dynamic (dict | None): projectile details.

        Returns:
            Move: the move.
        """
        terms = {k: float(v) for k, v in terms.items()}
        travel = self._hand_travel(state, cand)
        if travel:
            terms["travel"] = self.cfg.moves.w_travel * travel
        return Move(limbs=cand.limbs, from_holds=tuple(state.hold(l) for l in cand.limbs), to_hold=cand.target,
                    contact=cand.contact, move_type=mtype, state_from=state, state_to=b, cost=float(sum(terms.values())),
                    terms=terms, pose_mid=mid, pose_end=pose_b,
                    max_load=self._max_load([("mid", mid), ("end", pose_b)]), dynamic=dynamic)

    def _hand_travel(self, state: State, cand: Candidate) -> float:
        """
        Sum of squared hold-to-hold distances of the hands a move takes to its target.

        A hand that was off the wall (after a dyno) adds nothing. Returns 0 when
        moves.w_travel is 0.

        Args:
            state (State): start state.
            cand (Candidate): the move's limbs and target.

        Returns:
            float: sum of distance^2 in m^2.
        """
        if not self.cfg.moves.w_travel or cand.target is None:
            return 0.0
        total = 0.0
        for limb in cand.limbs:
            frm = state.hold(limb) if limb in HANDS else None  # feet may target smear spots
            if frm is not None and frm != cand.target:
                d = self.route.holds[cand.target].position - self.route.holds[frm].position
                total += float(d @ d)
        return total

    def _eval_hand(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Hand move: static if the in-between pose holds. Only if it does not
        (target out of static reach, or the 3-point position cannot be held)
        are dynamic moves tried, in this order, and the first that works is kept:

          deadpoint  the hand catches the target; every other limb stays on
          dyno       the hand catches; the other hand lets go (it grabs again
                     in a later move); the feet stay on
          dyno_cut   the hand catches; the other hand stays; the feet cut loose
          full_dyno  the hand catches alone: the other hand and the feet come off

        A hand that is already free (it let go in an earlier dyno) can only
        deadpoint or dyno_cut, since the other hand must keep holding.

        A jump with the feet on reaches at most moves.max_dynamic_extra_reach_m past
        static reach (measured with the feet holding). A target farther than that is
        left to the landings that cut the feet (dyno_cut, full_dyno): for those the
        landing pose and the jump physics decide.

        Args:
            state (State): start state.
            pose_a (PoseResult): start pose.
            cand (Candidate): hand candidate.

        Returns:
            list[Move]: feasible moves.
        """
        h = cand.limbs[0]
        other = "RH" if h == "LH" else "LH"
        b = state.with_limb(h, (cand.target, "hand"))
        mid = self.reach_pose(b, h, q0=pose_a.q)
        pose_b = self.pose(b, q0=mid.q)
        mtype = "match" if state.hold(other) == cand.target else "static"
        if mid.feasible and pose_b.feasible:
            return [self._move(state, b, cand, mtype, self._static_terms(pose_a, mid, pose_b, h, "hand"),
                               mid, pose_b)]
        if not self.cfg.rules.allow_dynamic or mid.feasible:
            return []  # end pose cannot be held: no dynamic move fixes that with the feet on
        short = mid.residuals.get("ik_error_m", 0.0) if mid.out_of_reach else 0.0
        feet_on = any(state.get(f) for f in FEET)
        cut_ok = self.cfg.rules.allow_cut_feet and feet_on
        feet_reach = short <= self.dyn_extra  # a jump with the feet on can reach the target
        if not feet_reach and not cut_ok:
            return []
        release = state.get(h) is not None and state.get(other) is not None and state.hold(other) != cand.target
        landings: list[tuple[str, State, bool]] = [("deadpoint", b, False)] if feet_reach else []
        if release and feet_on and feet_reach:
            landings.append(("dyno", b.with_limb(other, None), False))
        if cut_ok:
            landings.append(("dyno_cut", b.with_limb("LF", None).with_limb("RF", None), True))
        if release and cut_ok:
            landings.append(("full_dyno", b.with_limb(other, None).with_limb("LF", None).with_limb("RF", None), True))
        for name, land, cut in landings:
            pose_l = pose_b if land == b else self.pose(land, q0=pose_b.q)
            if not pose_l.feasible:
                continue
            dyn = self._dynamic(pose_a, pose_l, (h,), feet_cut=cut)
            if dyn["feasible"]:
                return [self._dynamic_move(state, land, cand, name, pose_a, pose_l, dyn, h)]
        return []

    def _eval_foot(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Foot move (toe, heel hook or smear); always static.

        Args:
            state (State): start state.
            pose_a (PoseResult): start pose.
            cand (Candidate): foot candidate.

        Returns:
            list[Move]: feasible moves.
        """
        f = cand.limbs[0]
        b = state.with_limb(f, (cand.target, cand.contact))
        mid = self.reach_pose(b, f, q0=pose_a.q)
        if not mid.feasible:
            return []
        pose_b = self.pose(b, q0=mid.q)
        if not pose_b.feasible:
            return []
        mtype = {"toe": "foot", "heel": "heel", "smear": "smear"}[cand.contact]
        return [self._move(state, b, cand, mtype, self._static_terms(pose_a, mid, pose_b, f, cand.contact),
                           mid, pose_b)]

    def _eval_foot_off(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Take one foot off (to flag or reset).

        Args:
            state (State): start state.
            pose_a (PoseResult): start pose.
            cand (Candidate): foot_off candidate.

        Returns:
            list[Move]: feasible moves.
        """
        b = state.with_limb(cand.limbs[0], None)
        pose_b = self.pose(b, q0=pose_a.q)
        if not pose_b.feasible:
            return []
        return [self._move(state, b, cand, "foot_off", self._static_terms(pose_a, None, pose_b, None, None),
                           None, pose_b)]

    def _swing(self, pose_a: PoseResult, pose_b: PoseResult) -> float:
        """
        Peak hand load ratio when the body swings after the feet come off.

        Pendulum from rest at angle theta0 between (COM - hands) and straight
        down: peak tension = m g (3 - 2 cos theta0), split between the hands in
        proportion to their static forces in pose_b.

        Args:
            pose_a (PoseResult): pose before cutting (feet on).
            pose_b (PoseResult): hanging pose (feet off).

        Returns:
            float: largest (hand load / capacity).
        """
        hands = [c for c in pose_b.contacts if c.limb in HANDS]
        if not hands:
            return math.inf
        mid = np.mean([c.target for c in hands], axis=0)
        r = pose_a.com - mid
        cos0 = float(-r[1] / max(np.linalg.norm(r), 1e-9))
        peak = self.sk.weight_n * (3.0 - 2.0 * cos0)
        mags = {c.limb: float(np.linalg.norm(pose_b.forces[c.limb])) for c in hands}
        tot = sum(mags.values()) or 1.0
        return max(mags[c.limb] / tot * peak / c.capacity for c in hands)

    def _eval_cut_feet(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Both feet come off; the grip must survive the swing.

        Args:
            state (State): start state.
            pose_a (PoseResult): start pose.
            cand (Candidate): cut_feet candidate.

        Returns:
            list[Move]: feasible moves.
        """
        b = state.with_limb("LF", None).with_limb("RF", None)
        pose_b = self.pose(b, q0=pose_a.q)
        if not pose_b.feasible:
            return []
        swing = self._swing(pose_a, pose_b)
        if swing > self.cfg.costs.safety_limit:
            return []
        mv = self.cfg.moves
        terms = self._static_terms(pose_a, None, pose_b, None, None)
        terms["cut_feet"] = mv.cut_feet_penalty
        terms["swing"] = mv.w_swing * swing * swing
        m = self._move(state, b, cand, "cut_feet", terms, None, pose_b)
        m.dynamic = dict(swing_ratio=swing)
        return [m]

    def _eval_double_dyno(self, state: State, pose_a: PoseResult, cand: Candidate) -> list[Move]:
        """
        Both hands jump to one two-hand hold; feet stay if the landing pose holds, else cut.

        The planner takes the least dynamic move that works, judged for each hold
        (the user's choice, 2026-12-21): a static move first, then a one-hand jump
        (deadpoint, dyno, dyno_cut, full_dyno; see _eval_hand), and a double dyno only
        to a hold that no one-hand move reaches. Climbers use both kinds of jump; this is
        the project's preference, not a rule of climbing. Between different holds the
        cost decides.

        Args:
            state (State): start state.
            pose_a (PoseResult): start pose.
            cand (Candidate): double_dyno candidate.

        Returns:
            list[Move]: feasible moves.
        """
        for h in HANDS:
            single = state.with_limb(h, (cand.target, "hand"))
            if self.reach_pose(single, h, q0=pose_a.q).feasible:
                return []  # a hand reaches the target statically
            if self._eval_hand(state, pose_a, Candidate("hand", (h,), cand.target, "hand")):
                return []  # a one-hand move (static or a jump) to the target works
        b = state.with_limb("LH", (cand.target, "hand")).with_limb("RH", (cand.target, "hand"))
        pose_b = self.pose(b, q0=pose_a.q)
        feet_cut = False
        if not pose_b.feasible:
            if not self.cfg.rules.allow_cut_feet:
                return []
            b = b.with_limb("LF", None).with_limb("RF", None)
            pose_b = self.pose(b, q0=pose_b.q)
            feet_cut = True
            if not pose_b.feasible:
                return []
        dyn = self._dynamic(pose_a, pose_b, ("LH", "RH"), feet_cut=feet_cut)
        if not dyn["feasible"]:
            return []
        return [self._dynamic_move(state, b, cand, "double_dyno", pose_a, pose_b, dyn, None)]

    def _dynamic(self, pose_a: PoseResult, pose_b: PoseResult, catching: tuple[str, ...], feet_cut: bool) -> dict:
        """
        Two-phase check on the center of mass (COM) for a dynamic move.

          push: the legs drive and the arms pull while the COM travels
            push_distance_m from pose A straight toward pose B (the whole move
            if it is shorter). Every limb on the wall in pose A helps: each foot
            up to its contact capacity, each hand up to min(pull_force_arm, grip
            capacity) — the catching hand pulls too, until it lets go;
          flight: the COM flies ballistically from the end of the push to where
            it is when the catching hand first touches the hold: pose B's COM,
            lowered by catch_drop (the catching arm is straight at the catch and
            bends afterwards). It rises apex_margin above that point if it is higher.
            Launch speed v comes from that arc, and
            F_push = m (v^2 / (2 push_distance) + g) must stay within
            launch_limit of the sum of the pushing and pulling limbs' forces;
          catch: residual speed at the catch is absorbed over catch_distance;
            catching-hand load = static load in pose B + share * m v_c^2 / (2 s_catch),
            checked against safety_limit of the target hold capacity.

        Args:
            pose_a (PoseResult): launch pose.
            pose_b (PoseResult): landing pose.
            catching (tuple[str, ...]): hands that catch.
            feet_cut (bool): feet are off after the catch.

        Returns:
            dict: speeds, ratios, arc points and "feasible".
        """
        mv, g, m = self.cfg.moves, self.cfg.strength.g, self.sk.mass
        drop = self._catch_drop(pose_b, catching)
        ca, cb = pose_a.com, pose_b.com - np.array([0.0, drop, 0.0])
        total = cb - ca
        dist = float(np.linalg.norm(total))
        s_push = min(mv.push_distance_m, dist)
        c0 = ca + (total * (s_push / dist) if dist > 1e-9 else np.zeros(3))  # COM when the push ends
        d = cb - c0
        dz = float(d[1])
        dh_vec = np.array([d[0], 0.0, d[2]])
        dh = float(np.linalg.norm(dh_vec))
        apex = max(dz, 0.0) + mv.apex_margin_m
        vy = math.sqrt(2 * g * apex)
        t_up = vy / g
        t_down = math.sqrt(2 * max(apex - dz, 0.0) / g)
        T = t_up + t_down
        vh = dh / T if T > 0 else 0.0
        v = math.hypot(vy, vh)
        f_push = m * (v * v / (2 * mv.push_distance_m) + g)
        avail = 0.0
        for c in pose_a.contacts:
            if c.limb in FEET:
                avail += c.capacity
            else:
                avail += min(self.sk.cap.pull_force_arm, c.capacity)
        launch_ratio = f_push / avail if avail > 0 else math.inf
        v_down = math.sqrt(2 * g * max(apex - dz, 0.0))
        v_catch = math.hypot(vh, v_down)
        impulse = m * v_catch * v_catch / (2 * mv.catch_distance_m)
        feet_on_b = any(c.limb in FEET for c in pose_b.contacts)
        share = mv.catch_share_feet_on if (feet_on_b and not feet_cut) else 1.0
        catch_ratio = 0.0
        for c in pose_b.contacts:
            if c.limb in catching:
                load = float(np.linalg.norm(pose_b.forces[c.limb])) + share * impulse / len(catching)
                catch_ratio = max(catch_ratio, load / c.capacity)
        dir_h = dh_vec / dh if dh > 1e-9 else np.zeros(3)
        arc = [ca + (c0 - ca) * f for f in np.linspace(0.0, 1.0, 4)[:-1]]  # push phase
        arc += [c0 + dir_h * vh * t + np.array([0.0, vy * t - 0.5 * g * t * t, 0.0])
                for t in np.linspace(0.0, T, 12)]  # flight
        lim = self.cfg.costs.safety_limit
        return dict(launch_speed=v, vertical_speed=vy, horizontal_speed=vh, flight_time=T,
                    push_distance=s_push, push_force=f_push, push_available=avail, catch_drop=drop,
                    launch_ratio=launch_ratio, catch_ratio=catch_ratio, catch_speed=v_catch,
                    arc=[a.tolist() for a in arc],
                    feasible=bool(launch_ratio <= mv.launch_limit and catch_ratio <= lim),
                    feet_cut=feet_cut)

    def _catch_drop(self, pose_b: PoseResult, catching: tuple[str, ...]) -> float:
        """
        How much lower the center of mass can be at the catch than in pose B.

        The hand first touches the hold with its arm nearly straight
        (catch_arm_extension of the arm length); pose B may have the arm bent.
        The body is then lower by the arm's slack times how steeply the arm
        points up. With two catching hands the smaller drop counts.

        Args:
            pose_b (PoseResult): landing pose.
            catching (tuple[str, ...]): hands that catch.

        Returns:
            float: drop in meters (>= 0).
        """
        kin = self.sk.fk(pose_b.q)
        drops = []
        for h in catching:
            vec = kin.P[contact_point(self.sk, h, "hand")] - kin.P[self.sk.limb_root_point[h]]
            length = float(np.linalg.norm(vec))
            slack = max(0.0, self.cfg.moves.catch_arm_extension * self.sk.limb_length[h] - length)
            drops.append(slack * max(0.0, float(vec[1]) / max(length, 1e-9)))
        return min(drops) if drops else 0.0

    def _dynamic_move(self, state: State, b: State, cand: Candidate, mtype: str, pose_a: PoseResult,
                      pose_b: PoseResult, dyn: dict, limb: str | None) -> Move:
        """
        Cost of a dynamic move.

        cost = multiplier * (base + w_mid*pose_cost(A) + w_end*pose_cost(B) + w_shift*shift
                             + w_reach*stretch)
               + w_launch * launch_ratio^2 + w_catch * catch_ratio^2 (+ cut_feet_penalty if feet cut)
               + style penalty
        multiplier and style penalty come from dynamic_cost_factors (rules.style).
        The launch pose A stands in for the in-between pose: the climber holds
        A's contacts while loading the jump.

        Args:
            state (State): start state.
            b (State): end state.
            cand (Candidate): candidate.
            mtype (str): "deadpoint", "dyno", "dyno_cut", "full_dyno" or "double_dyno".
            pose_a (PoseResult): launch pose.
            pose_b (PoseResult): landing pose.
            dyn (dict): projectile details.
            limb (str | None): catching hand for the stretch term (None for double dyno).

        Returns:
            Move: the move.
        """
        mv = self.cfg.moves
        terms = self._static_terms(pose_a, None, pose_b, None, None)
        terms["mid"] = mv.w_mid * pose_a.cost
        if limb is not None:
            terms["reach"] = mv.w_reach * self.stretch(pose_b, limb, "hand")
        inner = sum(terms.values())
        multiplier, penalty = self.dynamic_cost_factors()
        terms["dynamic_extra"] = (multiplier - 1.0) * inner
        terms["launch"] = mv.w_launch * dyn["launch_ratio"] ** 2
        terms["catch"] = mv.w_catch * dyn["catch_ratio"] ** 2
        if dyn["feet_cut"]:
            terms["cut_feet"] = mv.cut_feet_penalty
        if penalty:
            terms["style"] = penalty
        return self._move(state, b, cand, mtype, terms, None, pose_b, dynamic=dyn)

    def dynamic_cost_factors(self) -> tuple[float, float]:
        """
        Multiplier and flat penalty of dynamic moves for the climbing style (rules.style).

        "static" keeps moves.dynamic_multiplier and adds moves.dynamic_penalty;
        "dynamic" uses moves.dynamic_style_multiplier and no penalty.

        Returns:
            tuple[float, float]: (multiplier on the static part of the cost, penalty per dynamic move).
        """
        mv = self.cfg.moves
        if self.cfg.rules.style == "dynamic":
            return mv.dynamic_style_multiplier, 0.0
        return mv.dynamic_multiplier, mv.dynamic_penalty
