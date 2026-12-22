"""
One interface for every planner: A* (the default and the baseline) and the
stable-worldmodel solvers.

    out = plan(route, body, "cem", cfg, seed=0)
    out.result   # SearchResult in A*'s format (betas, best_partial, stats, message)
    out.meta     # planner, success, total_cost, n_moves, runtime_s, physics_evaluations, ...

Every planner uses the same MoveModel (physics, move rules, costs), so their
betas can be compared directly, and write_outputs (planner/cli.py) writes the
same beta.json, move list, labels and stick figures for all of them.
A* runs exactly as before: plan(..., "astar") calls planner.search.search.
"""

from __future__ import annotations

import time
from collections import Counter
from dataclasses import dataclass, field
from typing import Any

from planner.body import BodyProfile
from planner.config import PlannerConfig
from planner.moves import MoveModel
from planner.schema import Route
from planner.search import SearchResult, search

PLANNERS = ("astar", "cem", "icem", "mppi", "ps", "sgd", "adam", "pgd", "auglag")
# Gradient solvers on a hand-made differentiable surrogate of the physics (planner/solvers/surrogate.py).
EXPERIMENTAL = ("sgd", "adam", "pgd", "auglag")
DESCRIPTIONS = {
    "astar": "A* over contact states (default, baseline)",
    "cem": "Cross-Entropy Method (MPC, sampling)",
    "icem": "improved CEM: colored noise, elite reuse (MPC, sampling)",
    "mppi": "Model Predictive Path Integral (MPC, sampling)",
    "ps": "Predictive Sampling (MPC, sampling)",
    "sgd": "gradient descent with SGD on a surrogate cost (MPC, EXPERIMENTAL)",
    "adam": "gradient descent with Adam on a surrogate cost (MPC, EXPERIMENTAL)",
    "pgd": "projected gradient descent over (limb, hold) choices on a surrogate (MPC, EXPERIMENTAL)",
    "auglag": "augmented Lagrangian on a surrogate with constraints (MPC, EXPERIMENTAL)",
}


@dataclass
class PlanOutput:
    """
    A planner's outcome.

    Attributes:
        model: the route + climber model (with every pose computed).
        result: betas and statistics in A*'s format.
        meta: planner name, success, cost, runtime and effort counters (see plan()).
    """

    model: MoveModel
    result: SearchResult
    meta: dict[str, Any] = field(default_factory=dict)


def plan(route: Route, body: BodyProfile, planner: str = "astar", cfg: PlannerConfig | None = None,
         seed: int | None = None, solver_cfg: Any = None, workers: int | None = None, log=None,
         model: MoveModel | None = None) -> PlanOutput:
    """
    Plan a beta with the chosen planner.

    Args:
        route (Route): validated route.
        body (BodyProfile): climber.
        planner (str): one of PLANNERS.
        cfg (PlannerConfig | None): physics and search config (defaults if None).
        seed (int | None): random seed of the solver (ignored by A*, which is deterministic;
            0 if None for the others).
        solver_cfg (SolverConfig | None): settings of the stable-worldmodel planners (defaults if None).
        workers (int | None): processes for the physics (config default if None).
        log (callable | None): progress printer.
        model (MoveModel | None): reuse a model (its pose caches), e.g. after finish_check.

    Returns:
        PlanOutput: result and metadata. meta has: planner, experimental, success,
            total_cost (None without a beta), n_moves, runtime_s, pose_solves (pose + in-between
            pose optimizations), edges_evaluated (moves scored by the physics), replans (None for
            A*), infeasible_steps (executed actions the physics or snapping rejected; None for
            A*), seed (None for A*), message, and solver details.
    """
    if planner not in PLANNERS:
        raise ValueError(f"unknown planner {planner!r}; choose from {', '.join(PLANNERS)}")
    cfg = cfg or (model.cfg if model is not None else PlannerConfig())
    model = model or MoveModel(route, body, cfg)
    workers = cfg.search.workers if workers is None else workers
    t0 = time.perf_counter()
    before = Counter(model.stats)  # effort already spent (e.g. finish_check) is not counted
    extra: dict[str, Any] = {}
    if planner == "astar":
        result = search(model, log=log, workers=workers)
        used_seed = None
    else:
        from planner.solvers.config import SolverConfig
        from planner.solvers.mpc import run_mpc

        solver_cfg = solver_cfg or SolverConfig()
        used_seed = 0 if seed is None else int(seed)
        result, extra = run_mpc(model, planner, solver_cfg, seed=used_seed, workers=workers, log=log)
        extra["solver_params"] = getattr(solver_cfg, planner)
        extra["mpc"] = solver_cfg.to_dict()["mpc"]
        extra["env"] = solver_cfg.to_dict()["env"]
        if planner in EXPERIMENTAL:
            extra["surrogate"] = solver_cfg.to_dict()["surrogate"]
    best = result.betas[0] if result.betas else None
    stats = model.stats - before
    meta = dict(
        planner=planner, experimental=planner in EXPERIMENTAL, description=DESCRIPTIONS[planner],
        success=best is not None, total_cost=round(best.cost, 4) if best else None,
        n_moves=len(best.moves) if best else None, runtime_s=round(time.perf_counter() - t0, 2),
        pose_solves=int(stats["pose_solves"] + stats["reach_solves"]),
        edges_evaluated=int(stats["edges_evaluated"]),
        replans=extra.pop("replans", None), infeasible_steps=extra.pop("infeasible_steps", None),
        seed=used_seed, message=result.message,
    )
    meta.update(extra)
    return PlanOutput(model, result, meta)
