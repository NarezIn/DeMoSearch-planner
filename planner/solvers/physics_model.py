"""
The climbing physics as a stable-worldmodel "world model".

The library's sampling solvers call get_cost(info_dict, action_candidates) with
candidates of shape (B, N, H, D): B positions to plan from (always 1 here), N
sampled action sequences, H planned moves, D = 10 action values (env.ACTION_DIM). It must return a
(B, N) tensor of costs, lowest best. Each sequence is rolled out move by move
with the real physics (ClimbCore.rollout_costs): the sum of transition costs,
plus a penalty per planned move after an invalid or infeasible action (large when
the action is one that will be executed, see EnvParams), plus A*'s remaining-cost estimate from the last position (the terminal cost: the
horizon is only a few moves, so without it nothing pulls the plan toward the top).

Speed: move results are cached by (position, candidate) in ClimbCore, pose
optimizations by contact state in the MoveModel (the same caches A* uses), every
pose solve is warm-started from the neighboring position's pose, and the new
edges of each rollout depth are evaluated together in A*'s process pool.
"""

from __future__ import annotations

import time

import numpy as np
import torch

from planner.solvers.env import ClimbCore, Snapshot


def snapshots_from_info(info_dict: dict) -> list[Snapshot]:
    """
    One start position per planning batch row from an info dict.

    The solvers repeat numpy arrays per sample (shape (B, N)) and pass lists through
    unchanged (length B), so both forms are accepted.

    Args:
        info_dict (dict): the solver's info dict with a "snapshot" entry.

    Returns:
        list[Snapshot]: B positions.
    """
    snaps = info_dict["snapshot"]
    if isinstance(snaps, np.ndarray) and snaps.ndim == 2:
        return [snaps[b, 0] for b in range(snaps.shape[0])]
    return [snaps[b] for b in range(len(snaps))]


class PhysicsWorldModel:
    """get_cost for the sampling solvers (CEM, iCEM, MPPI, Predictive Sampling)."""

    def __init__(self, core: ClimbCore):
        """
        Wrap the rollout core.

        Args:
            core (ClimbCore): snapping and physics.

        Returns:
            None
        """
        self.core = core
        self.calls = 0
        self.seconds = 0.0
        self.sequences = 0
        self.best_cost: np.ndarray | None = None  # per batch row, since reset_best()
        self.best_actions: np.ndarray | None = None  # (B, H, ACTION_DIM)

    def reset_best(self) -> None:
        """
        Forget the best sequence seen (called before every solve).

        Returns:
            None
        """
        self.best_cost = None
        self.best_actions = None

    def _track_best(self, costs: np.ndarray, acts: np.ndarray) -> None:
        """
        Remember the lowest-cost sequence scored so far for each batch row.

        Args:
            costs (np.ndarray): (B, N) costs.
            acts (np.ndarray): (B, N, H, ACTION_DIM) the scored sequences.

        Returns:
            None
        """
        i = costs.argmin(axis=1)
        rows = np.arange(costs.shape[0])
        c, a = costs[rows, i], acts[rows, i]
        if self.best_cost is None:
            self.best_cost, self.best_actions = c.copy(), a.copy()
            return
        better = c < self.best_cost
        self.best_cost[better] = c[better]
        self.best_actions[better] = a[better]

    def get_cost(self, info_dict: dict, action_candidates: torch.Tensor) -> torch.Tensor:
        """
        Roll every candidate action sequence out with the physics and return its cost.

        Args:
            info_dict (dict): solver info dict with "snapshot" (see snapshots_from_info).
            action_candidates (torch.Tensor): (B, N, H, ACTION_DIM) action sequences.

        Returns:
            torch.Tensor: (B, N) costs, same dtype as the candidates.
        """
        t0 = time.perf_counter()
        acts = action_candidates.detach().cpu().numpy().astype(np.float64)
        B, N = acts.shape[:2]
        out = np.zeros((B, N))
        for b, snap in enumerate(snapshots_from_info(info_dict)):
            out[b] = self.core.rollout_costs([snap] * N, acts[b])
        self._track_best(out, acts)
        self.calls += 1
        self.sequences += B * N
        self.seconds += time.perf_counter() - t0
        return torch.as_tensor(out, dtype=action_candidates.dtype)

    def criterion(self, info_dict: dict, action_candidates: torch.Tensor) -> torch.Tensor:
        """
        Same as get_cost (the Costable protocol names both).

        Args:
            info_dict (dict): solver info dict.
            action_candidates (torch.Tensor): (B, N, H, ACTION_DIM) action sequences.

        Returns:
            torch.Tensor: (B, N) costs.
        """
        return self.get_cost(info_dict, action_candidates)


class BestSampleSolver:
    """
    Wraps a sampling solver so the plan it returns is the lowest-cost sequence the physics
    actually scored during the solve, instead of the solver's distribution mean.

    CEM, iCEM (by default) and MPPI return the mean (or weighted mean) of their samples.
    With snapping, the mean of two good sequences (say, a left-hand and a right-hand move)
    is usually neither of them, and its first move was never scored: it is often invalid.
    Predictive Sampling already returns its best sample. The distribution updates are the
    library's own; only the returned plan changes (MPCParams.execute).
    """

    def __init__(self, inner, model: PhysicsWorldModel):
        """
        Wrap a solver.

        Args:
            inner: a stable-worldmodel sampling solver.
            model (PhysicsWorldModel): the world model it calls (tracks the best sequence).

        Returns:
            None
        """
        self.inner, self.model = inner, model

    def configure(self, *, action_space, n_envs: int, config) -> None:
        """
        Forward to the inner solver.

        Args:
            action_space: batched action space.
            n_envs (int): environments.
            config: PlanConfig.

        Returns:
            None
        """
        self.inner.configure(action_space=action_space, n_envs=n_envs, config=config)

    @property
    def action_dim(self) -> int:
        """
        Flattened action dimension of the inner solver.

        Returns:
            int: dimension.
        """
        return self.inner.action_dim

    @property
    def n_envs(self) -> int:
        """
        Environments of the inner solver.

        Returns:
            int: count.
        """
        return self.inner.n_envs

    @property
    def horizon(self) -> int:
        """
        Planning horizon of the inner solver.

        Returns:
            int: moves.
        """
        return self.inner.horizon

    def __call__(self, *args, **kwargs) -> dict:
        """
        Same as solve().

        Args:
            *args: positional arguments of solve.
            **kwargs: keyword arguments of solve.

        Returns:
            dict: solver output.
        """
        return self.solve(*args, **kwargs)

    def solve(self, info_dict: dict, init_action: torch.Tensor | None = None) -> dict:
        """
        Run the inner solver, then return the best scored sequence as the plan.

        Args:
            info_dict (dict): solver info dict.
            init_action (torch.Tensor | None): warm start.

        Returns:
            dict: the inner output with "actions" replaced (the original is kept as "solver_actions").
        """
        self.model.reset_best()
        out = self.inner.solve(info_dict, init_action=init_action)
        if self.model.best_actions is not None:
            out["solver_actions"] = out["actions"]
            out["actions"] = torch.tensor(self.model.best_actions, dtype=torch.float32)
            out["best_cost"] = self.model.best_cost.tolist()
        return out
