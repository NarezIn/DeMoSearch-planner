"""
Settings of the stable-worldmodel planners (everything except A*).

The physics, move rules and cost weights stay in planner/config.py and are
shared with A*. This file only holds what the alternative planners add: the
model-predictive-control (MPC) loop, how a continuous action becomes a move
(snapping), the differentiable surrogate of the gradient solvers, and each
solver's own parameters. A YAML file (CLI --solver-config) can override any
subset of it:

    mpc:
      horizon: 3
    cem:
      num_samples: 128
      n_steps: 5

Unknown keys raise an error, as in planner/config.py.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from planner.config import _apply_overrides


@dataclass
class MPCParams:
    """The receding-horizon loop (stable_worldmodel PlanConfig plus stopping rules)."""

    horizon: int = 5  # moves planned ahead at every replan
    receding_horizon: int = 1  # moves executed before replanning
    warm_start: bool = True  # start each plan from the rest of the previous one
    max_moves: int = 40  # stop (failure) after this many executed moves
    # Stop (failure) when this many executed actions in a row were invalid or infeasible:
    # the planner keeps proposing moves the physics rejects (a dead end).
    # 3 at first; the gradient planners learn which moves the physics rejects only by trying
    # them (ClimbCore.rejected), and after the foot-off choices were added SGD and auglag
    # stopped on the gap ladder after 3 rejections (2026-12-18).
    max_failed_replans: int = 6
    time_limit_s: float | None = None  # stop (failure) after this much wall time
    # Sampling solvers only. "best": execute the lowest-cost sequence the physics scored
    # during the replan. "mean": execute what the solver returns (the elite mean for CEM
    # and iCEM, the weighted mean for MPPI); with snapping its first move was usually never
    # scored and is often invalid (2026-12-18, wall ladder: CEM stopped after 3 rejected
    # moves in a row). Predictive Sampling returns its best sample either way.
    execute: str = "best"


@dataclass
class EnvParams:
    """How an action becomes a move, and how a planned action sequence is scored."""

    # A foot goes to the nearest allowed hold or smear spot within this distance (m, in
    # the wall plane) of the action's target point. A hand goes to the nearest allowed
    # hold wherever it aims (since 2026-12-22; until then hands used this radius too).
    snap_radius_m: float = 0.25
    # The action's 2D target is the moving limb's current point plus box * (x, y),
    # with x, y in [-1, 1] (wall right, wall up). The values below set the SMALLEST box;
    # since 2026-12-21 it widens at each position until it reaches every hold A*'s move
    # generator offers the limb there (ClimbCore.target_box), so no allowed move is out of
    # the solvers' reach. None (default) = from the body:
    # hands 0.7 x hand span (1.10-1.34 m for the 160-190 cm profiles), feet 0.8 x leg
    # reach (0.70-0.83 m). A fixed 0.9 m (the first version) could not reach the top of a
    # 1.25 m gap that A* crosses with a dyno; a larger box made more random hand targets
    # miss every hold, until hands took the nearest hold (2026-12-22).
    hand_target_scale_m: float | None = None
    hand_target_frac: float = 0.7  # of the hand span, when hand_target_scale_m is None
    foot_target_scale_m: float | None = None
    foot_target_frac: float = 0.8  # of the leg reach, when foot_target_scale_m is None
    # Smearing: when no hold is within the snap radius of a foot's target, put a smear
    # at the target if it passes A*'s smear rules (below the hands, away from footholds,
    # within reach). False: only the one smear spot per foot A* considers is allowed.
    # Subtracted from the three "off" choice scores (LF_off, RF_off, cut_feet) before the highest
    # score picks the choice. With 0, random scores pick an off choice 43% of the time (3 of 7)
    # and the 5-move plans filled up with them: MPPI on the rung ladder cost 79.5 against A*'s
    # 13.4 (2026-12-18). 1.0 makes it about 12%; the off moves stay fully available.
    off_choice_offset: float = 1.0
    smear_anywhere: bool = True
    # An invalid or infeasible action stops the rollout. If it is one of the moves that
    # will be executed (the first mpc.receding_horizon), the sequence pays
    # infeasible_penalty per planned move left: large against a move (about 3-10), so a
    # sequence whose executed moves are valid always wins.
    infeasible_penalty: float = 100.0
    # A later invalid action only ends the plan early; the terminal cost from the last
    # valid position stands for the rest. Per planned move left. The first version used
    # infeasible_penalty here too: every sequence then had to fill all `horizon` moves
    # with valid ones, the cost does not care about their order, and the planners
    # executed filler moves first (2026-12-18, gap ladder, 160 cm: CEM made 6 smears in a
    # row, Predictive Sampling 20 and never reached the top; A* needs 5 moves).
    late_infeasible_penalty: float = 0.0
    # Terminal cost after the horizon: A*'s remaining-cost estimate from the last state.
    # "informed" (default): calibrated on the start pose; "admissible": the provable
    # lower bound, about 30x too small on real routes (see planner/moves.py).
    terminal: str = "informed"
    # 1.0 at first. With the foot-off choices (cheap moves that gain no height) and no
    # off_choice_offset, CEM on wallC yellow filled its 5-move horizon with them: 33 moves, cost
    # 165 (seed 0). Chosen on the two test ladders instead (not on a comparison route), CEM and
    # MPPI, seeds 0 and 1, off_choice_offset 1.0 (2026-12-19):
    #   weight 1: median cost 32 over the 8 runs, worst 112
    #   weight 2: median 22, worst 94
    #   weight 3: median 39, worst 109
    # (A* 13.4 on the rung ladder, 16.8 on the gap ladder.) Few runs; the spread is large.
    terminal_weight: float = 2.0


@dataclass
class SurrogateParams:
    """Differentiable stand-in for the physics, used only by sgd, adam, pgd and auglag."""

    limb_temperature: float = 0.3  # softmax over the 4 limb scores
    snap_temperature_m: float = 0.15  # softmin over target-to-hold distances
    w_hold: float = 2.0  # hold quality: (half body weight / hold capacity)^2
    w_angle: float = 2.0  # overhang at the target hold (0 vertical, 1 roof)
    w_snap: float = 20.0  # target off a hold (penalty form; a constraint in auglag)
    w_reach: float = 50.0  # reach limits (penalty form; constraints in auglag)
    w_stance: float = 1.0  # hands-to-feet height far from a natural stance
    w_noop: float = 20.0  # "moving" a limb onto the point it already holds
    w_feet_off: float = 2.0  # per foot off the wall after a move (hanging on fewer contacts)
    snap_tolerance_m: float = 0.05  # auglag: target on a hold means within this distance
    goal_sigma_m: float = 0.15  # a hand within about this distance of the top hold is on it


# Sampling budgets. The library's defaults (300 samples x 30 iterations = 9000 scored
# sequences per replan for CEM, iCEM and MPPI) took 228 s for ONE replan on wallC yellow
# with 14 workers (2026-12-18; 7.6 s per get_cost call of 300 sequences of 5 moves), so a
# climb would take about an hour and every API job would time out. The defaults below
# give every sampling solver about the same budget per replan as Predictive Sampling's
# library default (300 sequences in one round): 64 samples x 5 iterations = 320, keeping
# the library's elite fraction (topk / num_samples = 0.1, rounded up to 8 of 64).
# configs/solvers_library_defaults.yaml restores the library's values.


def _cem_defaults() -> dict[str, Any]:
    """
    CEM parameters (stable_worldmodel CEMSolver; library defaults 300, 30, 30, 1.0).

    Returns:
        dict[str, Any]: num_samples, n_steps, topk, var_scale.
    """
    return dict(num_samples=64, n_steps=5, topk=8, var_scale=1.0)


def _icem_defaults() -> dict[str, Any]:
    """
    iCEM parameters (stable_worldmodel ICEMSolver; library defaults 300, 30, 30 and the rest as here).

    Returns:
        dict[str, Any]: CEM parameters plus noise_beta, alpha, n_elite_keep, return_mean.
    """
    return dict(num_samples=64, n_steps=5, topk=8, var_scale=1.0, noise_beta=2.0, alpha=0.1, n_elite_keep=5,
                return_mean=True)


def _mppi_defaults() -> dict[str, Any]:
    """
    MPPI parameters (stable_worldmodel MPPISolver; library defaults 300, 30, 30, 1.0, 0.5).

    Returns:
        dict[str, Any]: num_samples, n_steps, topk, var_scale, temperature.
    """
    return dict(num_samples=64, n_steps=5, topk=8, var_scale=1.0, temperature=0.5)


def _ps_defaults() -> dict[str, Any]:
    """
    Predictive Sampling parameters (stable_worldmodel PredictiveSamplingSolver; the library defaults).

    Returns:
        dict[str, Any]: num_samples, noise_scale.
    """
    return dict(num_samples=300, noise_scale=1.0)


def _gd_defaults(lr: float) -> dict[str, Any]:
    """
    Gradient descent parameters (stable_worldmodel GradientSolver).

    Args:
        lr (float): learning rate.

    Returns:
        dict[str, Any]: n_steps, num_samples, var_scale, action_noise, lr, grad_clip.
    """
    return dict(n_steps=50, num_samples=16, var_scale=1.0, action_noise=0.0, lr=lr, grad_clip=None)


def _pgd_defaults() -> dict[str, Any]:
    """
    Projected gradient descent parameters (stable_worldmodel PGDSolver; SGD with lr 1.0 is fixed inside it).

    Returns:
        dict[str, Any]: n_steps, num_samples, var_scale, action_noise.
    """
    return dict(n_steps=50, num_samples=16, var_scale=1.0, action_noise=0.0)


def _auglag_defaults() -> dict[str, Any]:
    """
    Augmented Lagrangian parameters (stable_worldmodel LagrangianSolver, Adam inside).

    Returns:
        dict[str, Any]: n_steps, n_outer_steps, num_samples, var_scale, action_noise, rho_init,
            rho_max, rho_scale, lr.
    """
    return dict(n_steps=20, n_outer_steps=5, num_samples=16, var_scale=1.0, action_noise=0.0, rho_init=1.0,
                rho_max=1e4, rho_scale=2.0, lr=0.05)


@dataclass
class SolverConfig:
    """Root object of the alternative planners' settings."""

    mpc: MPCParams = field(default_factory=MPCParams)
    env: EnvParams = field(default_factory=EnvParams)
    surrogate: SurrogateParams = field(default_factory=SurrogateParams)
    cem: dict[str, Any] = field(default_factory=_cem_defaults)
    icem: dict[str, Any] = field(default_factory=_icem_defaults)
    mppi: dict[str, Any] = field(default_factory=_mppi_defaults)
    ps: dict[str, Any] = field(default_factory=_ps_defaults)
    sgd: dict[str, Any] = field(default_factory=lambda: _gd_defaults(lr=0.01))
    adam: dict[str, Any] = field(default_factory=lambda: _gd_defaults(lr=0.05))
    pgd: dict[str, Any] = field(default_factory=_pgd_defaults)
    auglag: dict[str, Any] = field(default_factory=_auglag_defaults)

    def to_dict(self) -> dict[str, Any]:
        """
        Convert to plain nested dicts (for beta.json).

        Returns:
            dict[str, Any]: every parameter.
        """
        return dataclasses.asdict(self)


def _apply_solver_overrides(cfg: SolverConfig, data: dict[str, Any]) -> None:
    """
    Copy YAML values onto the config; solver sections only accept their own keys.

    Args:
        cfg (SolverConfig): config to modify in place.
        data (dict[str, Any]): nested overrides.

    Returns:
        None
    """
    for key, value in data.items():
        current = getattr(cfg, key, None)
        if isinstance(current, dict):
            if not isinstance(value, dict):
                raise TypeError(f"Solver config key '{key}' must be a mapping")
            unknown = set(value) - set(current)
            if unknown:
                raise KeyError(f"Unknown solver config keys {sorted(unknown)} in '{key}'. Valid keys: {sorted(current)}")
            current.update(value)
        else:
            _apply_overrides(cfg, {key: value}, "")


def load_solver_config(path: str | Path | None = None, overrides: dict[str, Any] | None = None) -> SolverConfig:
    """
    Build the solver settings from defaults, an optional YAML file and optional overrides.

    Args:
        path (str | Path | None): YAML file with partial overrides, or None.
        overrides (dict[str, Any] | None): extra nested overrides applied last.

    Returns:
        SolverConfig: the settings.
    """
    cfg = SolverConfig()
    if path is not None:
        with open(path, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        _apply_solver_overrides(cfg, data)
    if overrides:
        _apply_solver_overrides(cfg, overrides)
    return cfg
