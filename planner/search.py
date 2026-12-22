"""
A* search over climbing states, generated on the fly.

Lazy evaluation: when a state is expanded, its neighbors pass only the cheap
distance filter and are pushed with an optimistic cost (min_move_cost).
The IK reach check and the physics run when such an edge reaches the top of
the queue; its true cost then re-enters the queue. Because min_move_cost
never exceeds a real move cost, this keeps A* optimal while skipping the
physics for most neighbors that are never needed.

k-best: each state may be expanded up to n_alternatives times (by different
paths, without revisiting states), so the first n_alternatives goal arrivals
are the cheapest beta and the next alternatives.

Static check (search.static_check): after the search, each jump in a beta is
compared with static sequences from the position before it (_prefer_static);
search.static_check_rule says which way is kept.
"""

from __future__ import annotations

import dataclasses
import heapq
import itertools
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from typing import Callable

from planner.moves import Candidate, Move, MoveModel, State
from planner.statics import PoseResult

_WORKER: MoveModel | None = None
JUMPS = ("deadpoint", "dyno", "dyno_cut", "full_dyno", "double_dyno")  # dynamic move types


def _init_worker(route, profile, cfg) -> None:
    """
    Build this worker process's own MoveModel (called once per process).

    Args:
        route (Route): validated route.
        profile (BodyProfile): climber.
        cfg (PlannerConfig): config.

    Returns:
        None
    """
    global _WORKER
    _WORKER = MoveModel(route, profile, cfg)


def _worker_eval(state: State, pose_a: PoseResult, cand: Candidate, known_poses: dict, known_reach: dict,
                 smears: dict) -> tuple:
    """
    Evaluate one edge in a worker and return what it learned.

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
    m = _WORKER
    m.holds.update(smears)
    for key, val in known_poses.items():
        m.pose_cache.setdefault(key, val)
    for key, val in known_reach.items():
        m.reach_cache.setdefault(key, val)
    before_p, before_r = set(m.pose_cache), set(m.reach_cache)
    st0 = Counter(m.stats)
    moves = m.evaluate(state, pose_a, cand)
    new_p = {key: m.pose_cache[key] for key in m.pose_cache.keys() - before_p}
    new_r = {key: m.reach_cache[key] for key in m.reach_cache.keys() - before_r}
    return moves, new_p, new_r, m.stats - st0


class _Evaluator:
    """Evaluates queued edges, serially or in a process pool."""

    def __init__(self, model: MoveModel, workers: int):
        """
        Start the worker pool if requested.

        Args:
            model (MoveModel): the main model (its caches receive all results).
            workers (int): number of processes; 0 or 1 = serial.

        Returns:
            None
        """
        self.model = model
        self.pool = None
        if workers > 1:
            self.pool = ProcessPoolExecutor(workers, initializer=_init_worker,
                                            initargs=(model.route, model.sk.profile, model.cfg))

    def close(self) -> None:
        """
        Shut down the worker pool.

        Returns:
            None
        """
        if self.pool is not None:
            self.pool.shutdown(cancel_futures=True)

    def _known(self, state: State, cand: Candidate) -> tuple[dict, dict, dict]:
        """
        Cached poses and smear spots an edge evaluation might use.

        Args:
            state (State): start state.
            cand (Candidate): candidate.

        Returns:
            tuple[dict, dict, dict]: known poses, known reach poses, smear holds.
        """
        m = self.model
        b = _candidate_state(state, cand)
        cut = b.with_limb("LF", None).with_limb("RF", None)
        keys = [b, cut]
        if cand.kind == "hand":  # landings where the other hand lets go
            other = "RH" if cand.limbs[0] == "LH" else "LH"
            keys += [b.with_limb(other, None), cut.with_limb(other, None)]
        rkeys = [(b, cand.limbs[0])] if cand.kind in ("hand", "foot") else []
        if cand.kind == "double_dyno":
            rkeys = [(state.with_limb(h, (cand.target, "hand")), h) for h in ("LH", "RH")]
            for h, other in (("LH", "RH"), ("RH", "LH")):  # one-hand landings it is checked against
                one = state.with_limb(h, (cand.target, "hand"))
                one_cut = one.with_limb("LF", None).with_limb("RF", None)
                keys += [one, one_cut, one.with_limb(other, None), one_cut.with_limb(other, None)]
        poses = {k: m.pose_cache[k] for k in keys if k in m.pose_cache}
        reach = {k: m.reach_cache[k] for k in rkeys if k in m.reach_cache}
        ids = {e[0] for e in state if e} | ({cand.target} if cand.target else set())
        smears = {i: m.holds[i] for i in ids if m.holds[i].is_smear}
        return poses, reach, smears

    def run(self, items: list[tuple[State, PoseResult, Candidate]]) -> list[list[Move]]:
        """
        Evaluate several edges.

        Args:
            items (list[tuple[State, PoseResult, Candidate]]): (state, pose, candidate) triples.

        Returns:
            list[list[Move]]: feasible moves of each edge, in the same order.
        """
        m = self.model
        if self.pool is None or len(items) == 1:
            return [m.evaluate(s, p, c) for s, p, c in items]
        futs = [self.pool.submit(_worker_eval, s, p, c, *self._known(s, c)) for s, p, c in items]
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


@dataclass
class Beta:
    """
    One complete solution.

    Attributes:
        rank: 1 = cheapest.
        cost: total cost (start pose cost + every move).
        start_state: where the climb starts.
        start_pose: optimized start pose.
        start_cost: w_end * pose_cost(start).
        moves: the moves in order.
    """

    rank: int
    cost: float
    start_state: State
    start_pose: PoseResult
    start_cost: float
    moves: list[Move]


@dataclass
class SearchResult:
    """
    Search outcome.

    Attributes:
        betas: found solutions, cheapest first.
        expanded: number of states expanded.
        budget_exhausted: stopped because max_states was reached.
        stats: solver counters and timing.
        best_partial: furthest-progress path when no beta was found.
        message: human-readable summary.
    """

    betas: list[Beta]
    expanded: int
    budget_exhausted: bool
    stats: dict = field(default_factory=dict)
    best_partial: Beta | None = None
    message: str = ""


@dataclass
class _Label:
    """A search node: a state reached by a specific path."""

    state: State
    g: float
    parent: int
    move: Move | None
    pose: PoseResult
    depth: int


def _path(labels: list[_Label], li: int) -> list[int]:
    """
    Label indices from the start to li.

    Args:
        labels (list[_Label]): all labels.
        li (int): last label.

    Returns:
        list[int]: indices, start first.
    """
    out = []
    while li >= 0:
        out.append(li)
        li = labels[li].parent
    return out[::-1]


def _to_beta(labels: list[_Label], li: int, rank: int, w_end: float) -> Beta:
    """
    Build a Beta from a goal label.

    Args:
        labels (list[_Label]): all labels.
        li (int): goal label.
        rank (int): rank to assign.
        w_end (float): weight of the start pose cost.

    Returns:
        Beta: the solution.
    """
    idx = _path(labels, li)
    start = labels[idx[0]]
    moves = [labels[i].move for i in idx[1:]]
    return Beta(rank=rank, cost=labels[li].g, start_state=start.state, start_pose=start.pose,
                start_cost=w_end * start.pose.cost, moves=moves)


def _candidate_state(state: State, cand: Candidate) -> State:
    """
    State a candidate would lead to (for the heuristic only).

    Args:
        state (State): current state.
        cand (Candidate): candidate.

    Returns:
        State: resulting state.
    """
    if cand.kind in ("hand", "double_dyno"):
        for limb in cand.limbs:
            state = state.with_limb(limb, (cand.target, "hand"))
        return state
    if cand.kind == "foot":
        return state.with_limb(cand.limbs[0], (cand.target, cand.contact))
    for limb in cand.limbs:
        state = state.with_limb(limb, None)
    return state


def search(model: MoveModel, max_states: int | None = None, n_alternatives: int | None = None,
           log=None, workers: int | None = None) -> SearchResult:
    """
    Find the cheapest beta and alternatives with lazy A*, then compare each beta's
    jumps with static sequences (search.static_check, see _prefer_static).

    Args:
        model (MoveModel): route + climber model.
        max_states (int | None): expansion budget (config default if None).
        n_alternatives (int | None): number of betas to return (config default if None).
        log (callable | None): optional progress printer, called with a string.
        workers (int | None): worker processes for edge evaluation (config default if None).

    Returns:
        SearchResult: betas and statistics.
    """
    ev = _Evaluator(model, model.cfg.search.workers if workers is None else workers)
    try:
        edge_cache: dict[tuple, list[Move]] = {}
        result = _search(model, max_states, n_alternatives, log, ev, edge_cache=edge_cache)
        if result.betas and model.cfg.search.static_check:
            _prefer_static(model, result, log, ev, edge_cache)
        return result
    finally:
        ev.close()


def _search(model: MoveModel, max_states: int | None, n_alternatives: int | None, log,
            ev: _Evaluator, edge_cache: dict | None = None,
            starts: list[tuple[State, PoseResult]] | None = None,
            is_goal: Callable[[State], bool] | None = None, static_only: bool = False,
            avoid: set[State] | None = None) -> SearchResult:
    """
    The A* loop (see search()).

    Args:
        model (MoveModel): route + climber model.
        max_states (int | None): expansion budget.
        n_alternatives (int | None): number of betas.
        log (callable | None): progress printer.
        ev (_Evaluator): edge evaluator.
        edge_cache (dict | None): evaluated edges, (state, candidate key) -> moves; shared
            with later searches on the same model so they reuse the work. None = a new one.
        starts (list[tuple[State, PoseResult]] | None): start positions; None = the
            route's start positions (model.start_states()).
        is_goal (Callable[[State], bool] | None): goal test; None = both hands on the top.
        static_only (bool): use static moves only (no jumps).
        avoid (set[State] | None): positions the search may not enter.

    Returns:
        SearchResult: betas and statistics.
    """
    cfg = model.cfg
    sp = cfg.search
    max_states = max_states or sp.max_states
    k = n_alternatives or sp.n_alternatives
    t0 = time.perf_counter()
    starts = model.start_states() if starts is None else starts
    is_goal = model.is_goal if is_goal is None else is_goal
    avoid = avoid or set()
    if not starts:
        return SearchResult([], 0, False, stats=dict(model.stats), message="no feasible start position")
    labels: list[_Label] = []
    heap: list = []
    seq = itertools.count()
    w_end = cfg.moves.w_end
    lb = model.min_move_cost  # optimistic cost of a lazy (not yet evaluated) edge
    bs = max(1, sp.batch_size if ev.pool is not None else 1)
    for st, pose in starts:
        labels.append(_Label(st, w_end * pose.cost, -1, None, pose, 0))
        heapq.heappush(heap, (labels[-1].g + model.heuristic(st, pose.com), next(seq), 0, len(labels) - 1))
    expansions: dict[State, int] = {}
    edge_cache = {} if edge_cache is None else edge_cache
    cand_cache: dict[State, list[Candidate]] = {}
    goals: list[int] = []
    expanded = 0
    exhausted = False
    best_progress: tuple[tuple, int] | None = None
    while heap:
        f, _, typ, payload = heapq.heappop(heap)
        if typ == 1:  # lazy edge: evaluate now, together with the next queued edges
            batch = [payload]
            held = []  # node entries popped while filling the batch; pushed back unchanged
            while heap and len(batch) < bs and len(held) < 4 * bs:
                entry = heapq.heappop(heap)
                if entry[2] == 1:
                    batch.append(entry[3])
                else:
                    held.append(entry)
            for entry in held:
                heapq.heappush(heap, entry)
            todo, seen = [], set()
            for li, cand in batch:
                key = (labels[li].state, cand.key)
                if key not in edge_cache and key not in seen:
                    seen.add(key)
                    todo.append((labels[li].state, labels[li].pose, cand))
            for (s_, _, c_), moves in zip(todo, ev.run(todo)):
                edge_cache[(s_, c_.key)] = moves
            for li, cand in batch:
                lab = labels[li]
                moves = edge_cache[(lab.state, cand.key)]
                if not moves:
                    continue
                on_path = {labels[i].state for i in _path(labels, li)}
                for mv in moves:
                    b = mv.state_to
                    if static_only and mv.move_type in JUMPS:
                        continue
                    if expansions.get(b, 0) >= k or b in on_path or b in avoid:
                        continue
                    labels.append(_Label(b, lab.g + mv.cost, li, mv, mv.pose_end, lab.depth + 1))
                    heapq.heappush(heap, (labels[-1].g + model.heuristic(b, mv.pose_end.com), next(seq), 0,
                                          len(labels) - 1))
            continue
        li = payload
        lab = labels[li]
        n = expansions.get(lab.state, 0)
        if n >= k:
            continue
        expansions[lab.state] = n + 1
        if is_goal(lab.state):
            goals.append(li)
            if log:
                log(f"  beta {len(goals)} found: cost {lab.g:.2f}, {lab.depth} moves, {expanded} states expanded")
            if len(goals) >= k:
                break
            continue
        top_hand = max(float(model.pos(lab.state.hold(h))[1]) for h in ("LH", "RH") if lab.state.hold(h))
        prog = (model.heuristic(lab.state, lab.pose.com), -top_hand, lab.g)
        if best_progress is None or prog < best_progress[0]:
            best_progress = (prog, li)
        expanded += 1
        if log and expanded % 50 == 0:
            log(f"  expanded {expanded} states, g={lab.g:.2f}, {model.stats['pose_solves'] + model.stats['reach_solves']}"
                f" pose solves, {time.perf_counter() - t0:.0f}s")
        if expanded >= max_states:
            exhausted = True
            break
        cands = cand_cache.get(lab.state)
        if cands is None:
            cands = model.candidates(lab.state, lab.pose)
            cand_cache[lab.state] = cands
        for cand in cands:
            if static_only and cand.kind == "double_dyno":
                continue
            b_est = _candidate_state(lab.state, cand)
            # The edge's end pose is unknown until it is evaluated; the current pose stands in.
            heapq.heappush(heap, (lab.g + lb + model.heuristic(b_est, lab.pose.com), next(seq), 1, (li, cand)))
    # With an admissible heuristic goals arrive cheapest first; with the
    # informed one they may not, so rank them by their true cost.
    goals.sort(key=lambda li: labels[li].g)
    betas = [_to_beta(labels, li, r + 1, w_end) for r, li in enumerate(goals)]
    stats = dict(model.stats)
    stats.update(expanded=expanded, labels=len(labels), seconds=round(time.perf_counter() - t0, 1),
                 start_states=len(starts))
    partial = None
    if not betas and best_progress is not None:
        partial = _to_beta(labels, best_progress[1], 0, w_end)
    if betas:
        msg = f"found {len(betas)} beta(s); best cost {betas[0].cost:.2f}"
    elif exhausted:
        msg = f"search budget of {max_states} states exhausted before reaching the top"
    else:
        msg = "no beta exists under the current rules and limits"
    return SearchResult(betas, expanded, exhausted, stats=stats, best_partial=partial, message=msg)


def _splice(moves: list[Move], i: int, way: list[Move]) -> list[Move]:
    """
    A beta's moves with moves[i:] replaced by another way from the same position.

    The way starts where moves[i] starts and ends either on the top or at a position the
    beta reaches later; in the second case the beta's moves after that position follow.

    Args:
        moves (list[Move]): the beta's moves.
        i (int): index of the first replaced move.
        way (list[Move]): the other way (not empty).

    Returns:
        list[Move]: the new moves.
    """
    end = way[-1].state_to
    later = [j for j in range(i, len(moves)) if moves[j].state_to == end]
    tail = moves[later[0] + 1:] if later else []
    return moves[:i] + list(way) + tail


def static_way_wins(rule: str, cost_static: float, cost_with_jump: float) -> bool:
    """
    Whether the static check replaces a jump with the static way it found
    (search.static_check_rule).

    Args:
        rule (str): "any" (a static way always wins) or "cheaper" (only if it costs less).
        cost_static (float): the static way plus the rest of the beta.
        cost_with_jump (float): the jump plus the rest of the beta.

    Returns:
        bool: True to replace the jump.
    """
    if rule == "any":
        return True
    if rule == "cheaper":
        return cost_static < cost_with_jump
    raise ValueError(f"search.static_check_rule must be 'any' or 'cheaper', got {rule!r}")


def _prefer_static(model: MoveModel, result: SearchResult, log, ev: _Evaluator, edge_cache: dict) -> None:
    """
    Replace a beta's jumps with static sequences (search.static_check; which way is kept:
    search.static_check_rule, static_way_wins).

    The search prefers static moves one hold at a time: a jump is tried only for a hold no
    static move reaches (MoveModel._eval_hand, _eval_double_dyno). It does not compare a
    jump with a static sequence through other holds, and with the informed heuristic it
    returns the first betas it completes. On wallC blue (2026-12-21) the beta ended with a
    double dyno to the top (cost 31.1) although a static finish through hold 8 cost 29.6.

    For each jump of each beta, first to last, a search with static moves only starts from
    the position before the jump (at most search.static_check_budget states, positions the
    beta passed earlier excluded) and stops at the top or at a later position of the beta.
    With static_check_rule "any" (default since 2026-12-22) that way replaces the jump and
    the rest it skips, at any cost; with "cheaper", only if it plus the rest of the beta
    costs less than the jump and the rest. The betas are then ranked by cost again and duplicates dropped. The
    result is changed in place; result.stats["static_check"] lists every check.

    Args:
        model (MoveModel): route + climber model.
        result (SearchResult): the search's result (with betas).
        log (callable | None): progress printer.
        ev (_Evaluator): edge evaluator (its worker pool is reused).
        edge_cache (dict): the search's evaluated edges (reused).

    Returns:
        None
    """
    sp = model.cfg.search
    t0 = time.perf_counter()
    checks: list[dict] = []
    betas: list[Beta] = []
    for beta in result.betas:
        moves = list(beta.moves)
        i = 0
        while i < len(moves):
            mv = moves[i]
            if mv.move_type not in JUMPS:
                i += 1
                continue
            before = moves[i - 1].pose_end if i > 0 else beta.start_pose
            later = {m.state_to for m in moves[i:]}
            earlier = ({beta.start_state} | {m.state_to for m in moves[:i]}) - {mv.state_from}
            sub = _search(model, sp.static_check_budget, 1, None, ev, edge_cache=edge_cache,
                          starts=[(mv.state_from, before)],
                          is_goal=lambda s, later=later: model.is_goal(s) or s in later,
                          static_only=True, avoid=earlier)
            old = sum(m.cost for m in moves[i:])
            rec = dict(beta=beta.rank, move=i + 1, move_type=mv.move_type, to_hold=mv.to_hold,
                       states_expanded=sub.expanded, cost_with_jump=round(old, 3),
                       static_moves=None, cost_static=None, replaced=False)
            if sub.betas:
                way = sub.betas[0].moves
                spliced = _splice(moves, i, way)
                new = sum(m.cost for m in spliced[i:])
                rec.update(static_moves=len(way), cost_static=round(new, 3),
                           replaced=static_way_wins(sp.static_check_rule, new, old))
            checks.append(rec)
            what = f"beta {beta.rank} move {i + 1} ({mv.move_type} to {(mv.to_hold or '-')[-6:]})"
            if rec["replaced"]:
                if log:
                    log(f"  static check: {what} replaced by {len(way)} static moves, cost {old:.2f} -> "
                        f"{new:.2f} ({sub.expanded} states)")
                moves = spliced
                i += len(way)
                continue
            if log:
                why = (f"the static way costs {rec['cost_static']:.2f} against {old:.2f}" if sub.betas
                       else f"no static way within {sp.static_check_budget} states" if sub.budget_exhausted
                       else "no static way")
                log(f"  static check: {what} kept: {why} ({sub.expanded} states)")
            i += 1
        betas.append(dataclasses.replace(beta, moves=moves, cost=beta.start_cost + sum(m.cost for m in moves)))
    ranked: list[Beta] = []
    seen = set()
    for beta in sorted(betas, key=lambda b: b.cost):
        key = (beta.start_state, tuple(m.state_to for m in beta.moves))
        if key not in seen:
            seen.add(key)
            ranked.append(dataclasses.replace(beta, rank=len(ranked) + 1))
    result.betas = ranked
    result.stats.update(model.stats)
    result.stats["static_check"] = checks
    result.stats["static_check_seconds"] = round(time.perf_counter() - t0, 1)
    n = sum(c["replaced"] for c in checks)
    if n:
        result.message = (f"found {len(ranked)} beta(s); best cost {ranked[0].cost:.2f} "
                          f"(static check replaced {n} jump{'s' if n > 1 else ''})")
