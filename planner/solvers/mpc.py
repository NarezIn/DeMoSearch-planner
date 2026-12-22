"""
Model-predictive control with the stable-worldmodel solvers.

At every replan the solver plans `horizon` moves from the current position,
the first `receding_horizon` of them are executed with the true physics, and
it plans again, until both hands are on the top hold (success), or `max_moves`
moves were made, or `max_failed_replans` executed actions in a row were
invalid or infeasible, or the time limit passed (failures).

Continuous-action solvers run through the library's WorldModelPolicy with
PlanConfig(horizon, receding_horizon). PGD needs a discrete action space, which
WorldModelPolicy cannot index in this version (it reads
single_action_space.shape[-1], and a Discrete space has no shape), so pgd runs
through DiscretePlanPolicy below, which repeats the same receding-horizon and
warm-start logic.

Start: A* searches from every start position MoveModel.start_states gives (up to
search.max_start_states foot placements). The solvers get the same choice
(choose_start, added 2026-12-21; before that they always took the cheapest):
the solver plans once from each start, with a fresh solver and the same seed,
the plan is scored with the true physics like any planned sequence, and the
climb starts from the start whose start cost + plan cost is lowest. These
first plans count as replans and their time counts toward the time limit. pgd
(discrete actions) still takes the cheapest start.

Static check (prefer_static, added 2026-12-21, the user's choice: "give each
planner its own static check"): A* checks its betas after the search
(search._prefer_static), and the solvers now do the same with their own
search. For each jump of the beta, first to last, the same solver (fresh, same
seed) climbs again from the position before the jump with jumps switched off
(ClimbCore.static_only), until it reaches the top or a later position of the
beta, never entering a position the beta passed earlier. Which way is kept
follows A*'s setting search.static_check_rule ("any", since 2026-12-22: a static
way found replaces the jump at any cost; "cheaper": only if it costs less). The
check is switched on and off with A*'s setting (search.static_check), so both
planners follow the same rule. Its limits are the climb's own (mpc.max_moves,
mpc.max_failed_replans, and the time limit, which covers the climb and its
checks together) where A*'s is search.static_check_budget states.
Before this, the sampling solvers jumped from the start straight to the top on
wall C yellow and green (comparison of 2026-12-21), where A*'s static betas are
cheaper; A*'s own search jumped too on green, and its check replaced the jump.

Terms: a move is one limb (or both hands, or both feet) changing what it is on.
A plan is a sequence of mpc.horizon (5) moves the solver tries out in the physics
from the current position; a replan is one solver call, which scores many
candidate plans (e.g. CEM: 64 sampled plans in each of 5 rounds) and returns the
best. Only the first mpc.receding_horizon (1) moves of the best plan are made;
then the solver plans again from the new position. The beta is the moves
actually made, from the start until the top (any number up to mpc.max_moves).

The executed moves become a Beta in A*'s format, so beta.json, the move list,
the labels and the stick figures are written by the same code as for A*.
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import time
from collections import deque
from typing import Any

import numpy as np
import torch

from planner.moves import MoveModel
from planner.search import JUMPS, Beta, SearchResult, _splice, static_way_wins
from planner.solvers.config import SolverConfig
from planner.solvers.env import N_CHOICES, ClimbCore, ClimbEnv, EdgeEvaluator, Snapshot
from planner.solvers.physics_model import BestSampleSolver, PhysicsWorldModel
from planner.solvers.surrogate import SurrogateWorldModel

SAMPLING = ("cem", "icem", "mppi", "ps")
GRADIENT = ("sgd", "adam", "pgd", "auglag")


class SingleEnvPool:
    """The vectorized-environment view WorldModelPolicy needs, for one environment."""

    def __init__(self, env: ClimbEnv):
        """
        Wrap one environment.

        Args:
            env (ClimbEnv): the environment.

        Returns:
            None
        """
        from gymnasium.vector.utils import batch_space

        self.env = env
        self.num_envs = 1
        self.single_action_space = env.action_space
        self.action_space = batch_space(env.action_space, 1)


def batched(info: dict) -> dict:
    """
    Give every info entry a leading environment dimension of 1.

    Args:
        info (dict): one environment's info (the "snapshot" entry already has length 1).

    Returns:
        dict: batched info, "snapshot" first (the solvers read the batch size from the first entry).
    """
    out = {"snapshot": info["snapshot"]}
    for k, v in info.items():
        if k == "snapshot" or not isinstance(v, np.ndarray):
            continue
        out[k] = v[None]
    return out


def build_solver(name: str, model: Any, params: dict, seed: int) -> Any:
    """
    Create a stable-worldmodel solver.

    Args:
        name (str): planner name (cem, icem, mppi, ps, sgd, adam, pgd, auglag).
        model (Any): the world model (PhysicsWorldModel or SurrogateWorldModel).
        params (dict): the solver's parameters (SolverConfig section).
        seed (int): random seed.

    Returns:
        Any: the solver.
    """
    from stable_worldmodel import solver as S

    p = dict(params)
    if name in ("cem", "icem", "mppi") and p["topk"] > p["num_samples"]:
        raise ValueError(f"{name}.topk ({p['topk']}) must not exceed num_samples ({p['num_samples']})")
    if name == "cem":
        return S.CEMSolver(model, num_samples=p["num_samples"], var_scale=p["var_scale"], n_steps=p["n_steps"],
                           topk=p["topk"], seed=seed)
    if name == "icem":
        return S.ICEMSolver(model, num_samples=p["num_samples"], var_scale=p["var_scale"], n_steps=p["n_steps"],
                            topk=p["topk"], noise_beta=p["noise_beta"], alpha=p["alpha"],
                            n_elite_keep=p["n_elite_keep"], return_mean=p["return_mean"], seed=seed)
    if name == "mppi":
        return S.MPPISolver(model, num_samples=p["num_samples"], var_scale=p["var_scale"], n_steps=p["n_steps"],
                            topk=p["topk"], temperature=p["temperature"], seed=seed)
    if name == "ps":
        return S.PredictiveSamplingSolver(model, num_samples=p["num_samples"], noise_scale=p["noise_scale"], seed=seed)
    if name in ("sgd", "adam"):
        opt = torch.optim.SGD if name == "sgd" else torch.optim.Adam
        return S.GradientSolver(model, n_steps=p["n_steps"], num_samples=p["num_samples"], var_scale=p["var_scale"],
                                action_noise=p["action_noise"], seed=seed, optimizer_cls=opt,
                                optimizer_kwargs={"lr": p["lr"]}, grad_clip=p["grad_clip"])
    if name == "pgd":
        return S.PGDSolver(model, n_steps=p["n_steps"], num_samples=p["num_samples"], var_scale=p["var_scale"],
                           action_noise=p["action_noise"], seed=seed)
    if name == "auglag":
        return S.LagrangianSolver(model, n_steps=p["n_steps"], n_outer_steps=p["n_outer_steps"],
                                  num_samples=p["num_samples"], var_scale=p["var_scale"],
                                  action_noise=p["action_noise"], rho_init=p["rho_init"], rho_max=p["rho_max"],
                                  rho_scale=p["rho_scale"], seed=seed, optimizer_cls=torch.optim.Adam,
                                  optimizer_kwargs={"lr": p["lr"]})
    raise ValueError(f"unknown solver {name!r}")


def count_calls(solver: Any, counter: dict) -> None:
    """
    Count the solver's solve() calls (one per replan) and silence the timing line it prints.

    Args:
        solver (Any): the solver (modified in place).
        counter (dict): counter["replans"] is incremented, counter["solve_s"] accumulates seconds.

    Returns:
        None
    """
    original = solver.solve

    def solve(*args: Any, **kwargs: Any) -> dict:
        """
        Call the original solve quietly and count it.

        Args:
            *args: positional arguments of solve.
            **kwargs: keyword arguments of solve.

        Returns:
            dict: the solver's output.
        """
        counter["replans"] += 1
        t0 = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            out = original(*args, **kwargs)
        counter["solve_s"] += time.perf_counter() - t0
        return out

    solver.solve = solve


class DiscretePlanPolicy:
    """Receding-horizon policy for PGD's discrete actions (same logic as WorldModelPolicy)."""

    def __init__(self, solver: Any, plan_config: Any, n_options: int):
        """
        Configure the solver for a Discrete action space.

        Args:
            solver (Any): a PGDSolver.
            plan_config (Any): stable_worldmodel PlanConfig.
            n_options (int): number of (limb, hold) choices.

        Returns:
            None
        """
        from gymnasium.spaces import Discrete

        self.solver, self.cfg = solver, plan_config
        self.solver.configure(action_space=Discrete(n_options), n_envs=1, config=plan_config)
        self.buffer: deque[int] = deque()
        self.next_init: torch.Tensor | None = None

    def get_action(self, info: dict, flush: bool = False) -> int:
        """
        Next (limb, hold) option to execute; replans when the buffer is empty.

        Args:
            info (dict): batched info (numpy arrays).
            flush (bool): drop the buffered plan (after a failed move).

        Returns:
            int: option index.
        """
        if flush:
            self.buffer.clear()
            self.next_init = None
        if not self.buffer:
            tens = {k: (v if v.dtype.kind in "USO" else torch.from_numpy(v)) for k, v in info.items()}
            out = self.solver(tens, init_action=self.next_init, from_scalar=True)
            acts = out["actions"]  # (1, H, 1) option indices
            k = self.cfg.receding_horizon
            rest = acts[:, k:]
            self.next_init = rest.long() if (self.cfg.warm_start and rest.shape[1] > 0) else None
            self.buffer.extend(int(x) for x in acts[0, :k, 0])
        return self.buffer.popleft()


def choose_start(env: ClimbEnv, wm: Any, make_solver: Any, plan_config: Any, planner: str,
                 log=None) -> tuple[Snapshot, list[dict]]:
    """
    Let the solver choose among A*'s start positions: plan once from each (a fresh solver
    with the same seed each time), score the plan with the true physics (ClimbCore.rollout_costs,
    terminal estimate included) and keep the start with the lowest start cost + plan cost.

    Args:
        env (ClimbEnv): the environment (its start is changed and it is reset).
        wm (Any): the world model the solvers use (PhysicsWorldModel or SurrogateWorldModel).
        make_solver (Any): callable that returns a fresh, configured-later solver.
        plan_config (Any): stable_worldmodel PlanConfig.
        planner (str): planner name (continuous actions only, not pgd).
        log (callable | None): progress printer.

    Returns:
        tuple[Snapshot, list[dict]]: the chosen start and one record per start (start number,
            state, start cost, plan cost, total).
    """
    from gymnasium.vector.utils import batch_space

    core = env.core
    w_end = core.model.cfg.moves.w_end
    records, best = [], None
    for i, snap in enumerate(core.starts()):
        env.start_snap = snap
        env.reset()
        binfo = batched(env.info())
        if isinstance(wm, SurrogateWorldModel):
            binfo["allowed"] = wm.allowed(snap)[None]
            binfo["allowed_off"] = wm.allowed_off(snap)[None]
        tens = {k: (v if v.dtype.kind in "USO" else torch.from_numpy(v)) for k, v in binfo.items()}
        solver = make_solver()
        solver.configure(action_space=batch_space(env.action_space, 1), n_envs=1, config=plan_config)
        acts = solver(tens, init_action=None)["actions"].detach().cpu().numpy().astype(np.float64)[0]
        if planner in GRADIENT:  # the surrogate squashes the target offset (see surrogate.py)
            acts = np.concatenate([acts[:, :N_CHOICES], np.tanh(acts[:, N_CHOICES:])], axis=1)
        start_cost = w_end * snap.pose.cost
        plan_cost = float(core.rollout_costs([snap], acts[None])[0])
        records.append(dict(start=i + 1, state=str(snap.state), start_cost=round(start_cost, 4),
                            plan_cost=round(plan_cost, 4), total=round(start_cost + plan_cost, 4)))
        if log:
            log(f"  start {i + 1}: start cost {start_cost:.2f} + plan {plan_cost:.2f} = {start_cost + plan_cost:.2f}")
        if best is None or start_cost + plan_cost < best[0]:
            best = (start_cost + plan_cost, snap)
    return best[1], records


def climb(env: ClimbEnv, wm: Any, planner: str, solver: Any, plan_config: Any, mp: Any, t0: float,
          deadline: float | None, log=None) -> tuple[list, str, int, int]:
    """
    Climb from the environment's current position with a receding-horizon policy, until
    the goal (ClimbCore.is_goal), mpc.max_moves moves, mpc.max_failed_replans rejected
    actions in a row, or the deadline.

    Args:
        env (ClimbEnv): the environment, at the position to climb from.
        wm (Any): the world model the solver uses.
        planner (str): planner name.
        solver (Any): a fresh solver (see run_mpc's make_solver).
        plan_config (Any): stable_worldmodel PlanConfig.
        mp (Any): MPCParams.
        t0 (float): time.perf_counter() at the start of the run (for the log).
        deadline (float | None): time.perf_counter() value at which to stop, or None.
        log (callable | None): progress printer.

    Returns:
        tuple[list, str, int, int]: the moves made, the stop reason ("goal", "max_moves",
            "dead_end" or "time_limit"), executed actions rejected, and how many of those
            were not snapped to any hold.
    """
    from stable_worldmodel.policy import WorldModelPolicy

    model = env.core.model
    if planner == "pgd":
        policy: Any = DiscretePlanPolicy(solver, plan_config, len(wm.options))
    else:
        policy = WorldModelPolicy(solver, plan_config)
        policy.set_env(SingleEnvPool(env))
    moves = []
    fails = infeasible = snap_fail = 0
    info = env.info()
    while True:
        if env.core.is_goal(env.snap):
            return moves, "goal", infeasible, snap_fail
        if len(moves) >= mp.max_moves:
            return moves, "max_moves", infeasible, snap_fail
        if deadline is not None and time.perf_counter() > deadline:
            return moves, "time_limit", infeasible, snap_fail
        binfo = batched(info)
        if isinstance(wm, SurrogateWorldModel):
            if planner == "pgd":
                binfo["allowed_options"] = wm.allowed_options(env.snap)[None]
            else:
                binfo["allowed"] = wm.allowed(env.snap)[None]
                binfo["allowed_off"] = wm.allowed_off(env.snap)[None]
        if planner == "pgd":
            k = policy.get_action(binfo, flush=fails > 0)
            limb, hid = wm.option(k)
            _, _, _, _, info = env.step_choice(limb, hid)
        else:
            if fails > 0:
                binfo["_needs_flush"] = np.array([True])
            action = policy.get_action(binfo)[0]
            if planner in GRADIENT:  # the surrogate squashes the target offset (see surrogate.py)
                action = np.concatenate([action[:N_CHOICES], np.tanh(np.asarray(action[N_CHOICES:], np.float64))])
            _, _, _, _, info = env.step(action)
        if info["valid"]:
            moves.append(info["move"])
            fails = 0
            if log:
                mv = info["move"]
                log(f"  move {len(moves)}: {'+'.join(mv.limbs)} -> {model.holds[mv.to_hold].short if mv.to_hold else 'off'}"
                    f" ({mv.move_type}, cost {mv.cost:.1f}), {time.perf_counter() - t0:.0f}s")
        else:
            fails += 1
            infeasible += 1
            snap_fail += 0 if info["snapped"] else 1
            if log:
                log(f"  executed action rejected: {info['reason']}")
            if fails >= mp.max_failed_replans:
                return moves, "dead_end", infeasible, snap_fail


def prefer_static(beta: Beta, climb_from: Any, log=None, rule: str = "any") -> tuple[Beta, list[dict]]:
    """
    The static check after a climb (see the module docstring), A*'s rule
    (search._prefer_static) with the solver's own search: for each jump of the beta,
    first to last, climb_from climbs from the position before it with jumps switched off,
    until the top or a later position of the beta, never entering a position the beta
    passed earlier. Which way is kept: search.static_check_rule (search.static_way_wins).

    Args:
        beta (Beta): the climb's beta.
        climb_from (Any): callable (start Snapshot, later positions frozenset[State]) ->
            (moves list, stop reason str, details dict) that climbs with jumps switched off.
        log (callable | None): progress printer.
        rule (str): "any" (a static way found always replaces the jump) or "cheaper".

    Returns:
        tuple[Beta, list[dict]]: the checked beta, and one record per jump (beta, move,
            move_type, to_hold, stop, cost_with_jump, static_moves, cost_static, replaced,
            seconds and the details climb_from returned), as A*'s stats["static_check"].
    """
    moves = list(beta.moves)
    checks: list[dict] = []
    i = 0
    while i < len(moves):
        mv = moves[i]
        if mv.move_type not in JUMPS:
            i += 1
            continue
        before = moves[i - 1].pose_end if i > 0 else beta.start_pose
        later = frozenset(m.state_to for m in moves[i:])
        earlier = ({beta.start_state} | {m.state_to for m in moves[:i]}) - {mv.state_from}
        t = time.perf_counter()
        way, stop, details = climb_from(Snapshot(mv.state_from, before, frozenset(earlier | {mv.state_from})), later)
        old = sum(m.cost for m in moves[i:])
        rec = dict(beta=beta.rank, move=i + 1, move_type=mv.move_type, to_hold=mv.to_hold, stop=stop,
                   cost_with_jump=round(old, 3), static_moves=None, cost_static=None, replaced=False,
                   seconds=round(time.perf_counter() - t, 1), **details)
        spliced = None
        if stop == "goal" and way:
            spliced = _splice(moves, i, way)
            new = sum(m.cost for m in spliced[i:])
            rec.update(static_moves=len(way), cost_static=round(new, 3), replaced=static_way_wins(rule, new, old))
        checks.append(rec)
        what = f"move {i + 1} ({mv.move_type} to {(mv.to_hold or '-')[-6:]})"
        if rec["replaced"]:
            if log:
                log(f"  static check: {what} replaced by {len(way)} static moves, cost {old:.2f} -> {new:.2f}")
            moves = spliced
            i += len(way)
            continue
        if log:
            why = (f"the static way costs {rec['cost_static']:.2f} against {old:.2f}" if spliced is not None
                   else f"no static way (the static climb stopped: {stop})")
            log(f"  static check: {what} kept: {why}")
        i += 1
    return dataclasses.replace(beta, moves=moves, cost=beta.start_cost + sum(m.cost for m in moves)), checks


def run_mpc(model: MoveModel, planner: str, scfg: SolverConfig, seed: int = 0, workers: int = 0,
            log=None) -> tuple[SearchResult, dict]:
    """
    Plan a beta with one of the stable-worldmodel solvers.

    Args:
        model (MoveModel): route + climber model.
        planner (str): one of SAMPLING or GRADIENT.
        scfg (SolverConfig): solver settings.
        seed (int): random seed of the solver (and torch).
        workers (int): processes for the physics (0 or 1 = serial).
        log (callable | None): progress printer.

    Returns:
        tuple[SearchResult, dict]: the result in A*'s format and planner metadata
            (replans, infeasible_steps, snap_failures, physics_failures, get_cost calls and
            seconds, stop reason). replans counts the static check's replans too; the
            infeasible and snap counts are the climb's (each check records its own).
            result.stats["static_check"] lists every check, as for A*.
    """
    from stable_worldmodel.policy import PlanConfig

    if planner not in SAMPLING + GRADIENT:
        raise ValueError(f"unknown planner {planner!r}")
    torch.manual_seed(seed)
    mp = scfg.mpc
    t0 = time.perf_counter()
    ev = EdgeEvaluator(model, workers)
    counter = {"replans": 0, "solve_s": 0.0}
    meta: dict[str, Any] = {}
    try:
        core = ClimbCore(model, scfg.env, ev)
        core.executed = mp.receding_horizon
        env = ClimbEnv(core)
        try:
            env.reset(seed=seed)
        except RuntimeError as exc:
            return SearchResult([], 0, False, stats=dict(model.stats), message=str(exc)), {"stop": "no_start"}
        if planner in SAMPLING:
            wm: Any = PhysicsWorldModel(core)
        else:
            wm = SurrogateWorldModel(core, scfg.surrogate, scfg.env, penalties=planner != "auglag",
                                     discrete=planner == "pgd")
        if mp.execute not in ("best", "mean"):
            raise ValueError(f"mpc.execute must be 'best' or 'mean', got {mp.execute!r}")

        def make_solver() -> Any:
            """
            A fresh solver with the run's seed, wrapped and counted as configured.

            Returns:
                Any: the solver.
            """
            s = build_solver(planner, wm, getattr(scfg, planner), seed)
            if planner in SAMPLING and mp.execute == "best":
                s = BestSampleSolver(s, wm)
            count_calls(s, counter)
            return s

        pc = PlanConfig(horizon=mp.horizon, receding_horizon=mp.receding_horizon, warm_start=mp.warm_start)
        n_starts = len(core.starts())
        if planner != "pgd" and n_starts > 1:
            if log:
                log(f"  choosing among {n_starts} start positions")
            chosen, meta["start_choice"] = choose_start(env, wm, make_solver, pc, planner, log)
            env.start_snap = chosen
            env.reset(seed=seed)
            torch.manual_seed(seed)  # the climb does not depend on how many starts were tried
        deadline = None if mp.time_limit_s is None else t0 + mp.time_limit_s
        start = env.snap
        moves, stop, infeasible, snap_fail = climb(env, wm, planner, make_solver(), pc, mp, t0, deadline, log)
        beta = Beta(rank=1, cost=model.cfg.moves.w_end * start.pose.cost + sum(m.cost for m in moves),
                    start_state=start.state, start_pose=start.pose,
                    start_cost=model.cfg.moves.w_end * start.pose.cost, moves=moves)
        ok = stop == "goal"
        checks: list[dict] = []
        t_check = time.perf_counter()
        if ok and model.cfg.search.static_check:

            def climb_from(snap: Snapshot, later: frozenset) -> tuple[list, str, dict]:
                """
                Climb from a position with jumps switched off until the top or a later position.

                Args:
                    snap (Snapshot): the position before the jump (visited: positions to avoid).
                    later (frozenset): the beta's positions from the jump on (where the climb also ends).

                Returns:
                    tuple[list, str, dict]: moves, stop reason, and the check's replans and rejected actions.
                """
                saved = core.rejected
                core.static_only, core.extra_goals, core.rejected = True, later, {}
                try:
                    env.start_snap = snap
                    env.reset(seed=seed)
                    torch.manual_seed(seed)
                    r0 = counter["replans"]
                    way, why, bad, _ = climb(env, wm, planner, make_solver(), pc, mp, t0, deadline, log)
                    return way, why, dict(replans=counter["replans"] - r0, infeasible_steps=bad)
                finally:
                    core.static_only, core.extra_goals, core.rejected = False, frozenset(), saved

            beta, checks = prefer_static(beta, climb_from, log, model.cfg.search.static_check_rule)
        n_replaced = sum(c["replaced"] for c in checks)
        msgs = {"goal": f"found 1 beta; cost {beta.cost:.2f}"
                        + (f" (static check replaced {n_replaced} jump{'s' if n_replaced > 1 else ''})" if n_replaced else ""),
                "max_moves": f"no beta: {mp.max_moves} moves made without reaching the top",
                "dead_end": f"no beta: {mp.max_failed_replans} planned moves in a row were invalid or infeasible",
                "time_limit": f"no beta: time limit of {mp.time_limit_s} s reached"}
        stats = dict(model.stats)
        stats.update(seconds=round(time.perf_counter() - t0, 1), start_states=len(meta.get("start_choice", [])) or 1,
                     static_check=checks, static_check_seconds=round(time.perf_counter() - t_check, 1))
        meta = dict(stop=stop, replans=counter["replans"], solve_seconds=round(counter["solve_s"], 1),
                    infeasible_steps=infeasible, snap_failures=snap_fail, physics_failures=infeasible - snap_fail,
                    executed_steps=len(moves) + infeasible, core=dict(core.stats), **meta)
        if isinstance(wm, PhysicsWorldModel):
            meta.update(get_cost_calls=wm.calls, get_cost_seconds=round(wm.seconds, 1),
                        get_cost_mean_s=round(wm.seconds / wm.calls, 3) if wm.calls else None,
                        sequences_scored=wm.sequences)
        result = SearchResult([beta] if ok else [], len(moves), stop == "max_moves", stats=stats,
                              best_partial=None if ok else beta, message=msgs[stop])
        return result, meta
    finally:
        ev.close()
