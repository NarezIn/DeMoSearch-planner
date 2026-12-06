"""
All planner weights, thresholds and defaults in one place.

Every number that changes the beta lives here, grouped by topic, with a short
comment. A YAML file can override any subset of it:

    search:
      max_states: 800
    costs:
      w_finger: 3.0

Load it with ``load_config("my.yaml")``; unknown keys raise an error so typos
do not silently fall back to defaults.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


@dataclass
class RouteRules:
    """Which holds and techniques the climber may use."""

    # "any": feet may use any hold in the file; "route": only holds of the route.
    # (Schema 0.1 files list only route holds, so both give the same result there.)
    feet_on: str = "any"
    allow_smear: bool = True  # feet may smear on the bare wall (friction only)
    allow_heel_hooks: bool = True
    allow_cut_feet: bool = True  # both feet may come off the wall
    allow_dynamic: bool = True  # deadpoints / dynos allowed
    allow_flag_moves: bool = True  # a foot may come off without a new hold (to flag)
    # A limb may move down at most this far (m). Keeps the search climbing upward.
    max_downclimb_m: float = 0.10


def _default_type_defaults() -> dict[str, dict[str, float]]:
    """
    Default grip features per hold_type label, used before the generic defaults.

    The labels are the ones hold_detection's classifier outputs. The numbers are
    rough estimates to tune on real routes; only the lip depth and incut angle
    depend on the type (the type says nothing about the grip's orientation).
    Hand capacity factor and cone half-angle that result (generic: 1.18, 31 deg):
    jug 1.86, 41 deg; volume 1.14, 26 deg; pocket 1.08, 36 deg; pinch 1.00, 31 deg;
    sloper 0.76, 23.5 deg; crimp 0.68, 31 deg.

    Returns:
        dict[str, dict[str, float]]: label -> {"edge_depth_m", "incut_angle_deg"}.
    """
    return {
        "jug": {"edge_depth_m": 0.050, "incut_angle_deg": 20.0},
        "crimp": {"edge_depth_m": 0.012, "incut_angle_deg": 0.0},
        "pinch": {"edge_depth_m": 0.020, "incut_angle_deg": 0.0},
        "pocket": {"edge_depth_m": 0.020, "incut_angle_deg": 10.0},
        "sloper": {"edge_depth_m": 0.020, "incut_angle_deg": -30.0},
        "volume": {"edge_depth_m": 0.030, "incut_angle_deg": -20.0},
    }


@dataclass
class HoldDefaults:
    """
    Values used when a hold feature is missing or flagged as unreliable.

    Order per feature: the measured value, else the hold type's default
    (type_defaults), else the generic default below.
    """

    facing: tuple[float, float, float] = (0.0, 1.0, 0.0)  # flat, upward-facing grip surface
    incut_angle_deg: float = 0.0  # neither incut nor sloping
    edge_depth_m: float = 0.025  # medium edge (25 mm)
    # When two_hands is missing: allow a match if the larger footprint side is >= this.
    two_hands_min_width_m: float = 0.12
    # Per hold_type label: edge_depth_m and incut_angle_deg used instead of the generic
    # values above. A YAML override replaces the whole table.
    type_defaults: dict[str, dict[str, float]] = field(default_factory=_default_type_defaults)
    # hold_type picks the defaults only with at least this classifier score
    # (hold_detection's own type_min_score). Human labels (hold_type_source "human") always count.
    type_min_confidence: float = 0.5
    # Flags that mean "grip geometry is not trustworthy, use the defaults above".
    unreliable_flags: tuple[str, ...] = ("no_grip_surface", "grip_surface_metrics_unavailable")
    # Flags that are only reported as warnings (measured values are still used).
    warning_flags: tuple[str, ...] = ("points_behind_wall",)
    # Grip features of holds higher than this (m above wall bottom) are treated as
    # unreliable (high holds are hard to scan). None disables the rule.
    unreliable_above_height_m: float | None = None


@dataclass
class ContactParams:
    """How hold features turn into force cones and force capacities."""

    # Hands: cone half-angle = atan(mu_hand) + incut_gain*incut (incut > 0)
    #                                      + sloper_gain*incut (incut < 0, narrows it)
    mu_hand: float = 0.6  # chalked skin on resin
    incut_gain: float = 0.5  # deg of extra half-angle per deg of incut
    sloper_gain: float = 0.25  # deg of half-angle lost per deg of slope (negative incut)
    cone_min_deg: float = 12.0
    cone_max_deg: float = 65.0
    # Hand capacity = F_hand_20mm * depth_factor * incut_factor, with
    # depth_factor = clip((edge_depth / depth_ref_m) ** depth_exponent, min, max)
    depth_ref_m: float = 0.020  # the 20 mm test edge
    depth_exponent: float = 0.75
    depth_factor_min: float = 0.25
    depth_factor_max: float = 1.6  # deep jugs: up to 1.6x the 20 mm force
    # incut_factor = 1 + incut_capacity_gain * clip(incut_deg, -60, 30)
    incut_capacity_gain: float = 0.008
    # Feet on holds (toe): half-angle = atan(mu_toe) + incut_gain*incut, capacity = F_foot
    mu_toe: float = 1.0  # climbing rubber on resin
    foot_depth_ref_m: float = 0.015
    foot_depth_factor_min: float = 0.5
    foot_depth_factor_max: float = 1.2
    # Heel hooks: cone axis tilted toward the wall, fixed half-angle, reduced capacity
    heel_axis_tilt_deg: float = 25.0
    heel_cone_deg: float = 45.0
    heel_capacity_frac: float = 0.6
    # Smears: cone around the local wall normal, friction only
    mu_smear: float = 0.8
    smear_capacity_frac: float = 0.5
    # Two limbs on the same hold sit this far apart (m) along the wall's horizontal.
    match_offset_m: float = 0.035


@dataclass
class StrengthParams:
    """
    Defaults for missing strength values and the factors that turn strength
    tests into joint torques. See body.derive_capacities for the formulas.
    """

    g: float = 9.81
    # Defaults when a strength value is missing (fractions of body weight).
    default_hang_added_frac: float = 0.20  # added kg on a 20 mm edge, two hands
    default_pullup_added_frac: float = 0.25  # added kg for one pull-up
    default_squat_frac: float = 1.0  # squat 1RM bar weight
    default_leg_raise_reps: int = 5
    leg_press_to_squat: float = 0.6  # squat-equivalent = leg press * this
    squat_body_frac: float = 0.85  # part of body weight carried in a squat
    # Torque = force from test * segment length * factor (per joint, main direction)
    k_shoulder: float = 0.75
    k_elbow: float = 0.8
    k_wrist: float = 0.3
    k_hip_ext: float = 0.8
    k_knee: float = 0.8
    k_ankle: float = 0.8
    k_hip_flex: float = 1.6  # leg raises are done well below max torque
    k_core: float = 1.2  # trunk flexion torque = k_core * hip flexion torque
    k_foot_force: float = 1.0  # max push of one foot = k * squat force per leg


@dataclass
class CostParams:
    """Weights of the static pose cost and its feasibility limits."""

    w_joint: float = 1.0  # sum over joint DOFs of (torque / max_torque)^2
    w_finger: float = 2.0  # sum over hands of (force / hold capacity)^2
    w_foot: float = 0.5  # same for feet (not in the original formula; see docs)
    w_slip: float = 0.5  # how close each contact force is to its cone edge
    w_awk: float = 0.2  # joint-limit proximity
    awk_zone_frac: float = 0.15  # last 15% of each joint range counts as awkward
    safety_limit: float = 0.8  # any ratio above this makes the pose infeasible
    ratio_tolerance: float = 0.02  # slack on safety_limit for optimizer noise
    overload_penalty: float = 300.0  # optimizer-only penalty on ratios above safety_limit
    w_regularize: float = 1e-2  # optimizer-only pull toward the warm-start pose (conditioning)


@dataclass
class MoveParams:
    """Transition cost weights, move-type penalties and dynamic-move physics."""

    base_move_cost: float = 1.0
    w_mid: float = 1.0  # pose cost while the moving limb is off the wall
    w_end: float = 1.0  # pose cost of the end state
    w_reach: float = 2.0  # penalty for the moving limb near full extension
    reach_ext_start: float = 0.85  # extension ratio where the reach penalty starts
    w_shift: float = 1.0  # per meter of torso displacement between poses
    cut_feet_penalty: float = 3.0
    w_swing: float = 2.0  # (peak swing load / capacity)^2 after cutting feet
    dynamic_multiplier: float = 2.5
    w_launch: float = 1.0  # (launch force / available push)^2
    w_catch: float = 1.0  # (catch force / hold capacity)^2
    push_distance_m: float = 0.25  # center-of-mass travel while pushing off
    catch_distance_m: float = 0.15  # distance over which a catch is absorbed
    apex_margin_m: float = 0.05  # deadpoint: rise this much above the target
    catch_share_feet_on: float = 0.6  # share of catch impulse on the catching hand
    max_dynamic_extra_reach_m: float = 0.6  # dynamic moves reach this much past static


@dataclass
class StaticsParams:
    """Pose optimizer and inverse-kinematics settings."""

    # SLSQP rarely converges tightly on reach poses (redundant DOFs); 80 iterations
    # land within ~10% of the cost found with 200 at less than half the time.
    max_iter: int = 80
    ftol: float = 1e-5
    contact_tol_m: float = 0.01  # hand/foot must be this close to its target
    equilibrium_tol: float = 0.01  # residual force/torque in body-weight units
    cone_tol: float = 0.01
    wall_tol_m: float = 0.01
    ik_iters: int = 60
    ik_tol_m: float = 0.01
    ik_damping: float = 0.08
    ik_reach_tol_m: float = 0.03  # IK residual above this = target out of reach
    retries: int = 1  # extra optimizer starts from a neutral pose if the first fails
    force_bound_bw: float = 3.0  # |contact force| <= this many body weights


@dataclass
class SearchParams:
    """A* search settings."""

    max_states: int = 600  # budget: states expanded before giving up
    n_alternatives: int = 3  # best beta + 2 alternatives
    # "admissible": remaining moves (from max reach) * a provable minimum move cost.
    #   A* then returns the cheapest beta, but the bound is weak (pose costs are
    #   not bounded well a priori), so the search behaves almost like Dijkstra.
    # "informed": remaining height / typical rise per move * typical move cost
    #   (calibrated on the start pose). Much faster, but may miss the cheapest beta.
    heuristic: str = "admissible"
    heuristic_weight: float = 1.0  # multiplies the heuristic; >1 trades optimality for speed
    informed_rise_frac: float = 0.25  # informed: rise of the higher hand per hand move, x body height
    informed_feet_per_hand: float = 1.0  # informed: foot moves expected per hand move
    # Branching limits (after the distance filter). Every extra neighbor costs
    # one or two pose optimizations when the search reaches it.
    max_hand_targets: int = 4  # per hand per state, highest holds first
    max_foot_targets: int = 3  # holds per foot per state, closest to a natural foot position
    max_smear_targets: int = 1  # smear spots per foot per state
    max_heel_targets: int = 1  # heel-hook holds per foot per state
    # Parallel evaluation of queued edges (0 or 1 = serial). Results are identical.
    workers: int = 0
    batch_size: int = 16  # edges evaluated per parallel batch
    smear_grid_m: float = 0.15  # smear spots snap to this grid on the wall
    max_start_states: int = 8  # foot placements tried for the start
    reach_slack: float = 1.03  # distance filter slack on straight-limb reach
    heel_min_above_hip_m: float = -0.15  # heel hooks only on holds above hip + this


@dataclass
class LabelParams:
    """Thresholds of the technique-label rules."""

    dyno_min_launch_speed: float = 1.6  # m/s; slower dynamic moves are deadpoints
    flag_min_lateral_m: float = 0.25  # free foot this far sideways from the pelvis
    drop_knee_min_hip_rot_deg: float = 25.0  # hip internal rotation
    drop_knee_min_knee_flex_deg: float = 80.0
    high_step_below_hip_m: float = 0.15  # foot target above (hip height - this)
    lockoff_min_elbow_deg: float = 85.0  # staying hand's elbow flexion during a reach
    lockoff_min_load_frac: float = 0.25  # staying hand load (body-weight fraction)


@dataclass
class VizParams:
    """Rendering settings."""

    frames_per_move: int = 10
    fps: int = 8
    dpi: int = 90
    elev: float = 12.0
    azim_offset: float = 35.0  # degrees around the wall normal
    animation_format: str = "gif"  # "gif" or "mp4"


@dataclass
class PlannerConfig:
    """Root config object holding every parameter group."""

    rules: RouteRules = field(default_factory=RouteRules)
    holds: HoldDefaults = field(default_factory=HoldDefaults)
    contact: ContactParams = field(default_factory=ContactParams)
    strength: StrengthParams = field(default_factory=StrengthParams)
    costs: CostParams = field(default_factory=CostParams)
    moves: MoveParams = field(default_factory=MoveParams)
    statics: StaticsParams = field(default_factory=StaticsParams)
    search: SearchParams = field(default_factory=SearchParams)
    labels: LabelParams = field(default_factory=LabelParams)
    viz: VizParams = field(default_factory=VizParams)

    def to_dict(self) -> dict[str, Any]:
        """
        Convert the config to plain nested dicts (for YAML/JSON output).

        Returns:
            dict[str, Any]: nested dictionary of every parameter.
        """
        return dataclasses.asdict(self)


def _apply_overrides(obj: Any, overrides: dict[str, Any], path: str) -> None:
    """
    Recursively copy override values onto a dataclass instance.

    Args:
        obj (Any): dataclass instance to modify in place.
        overrides (dict[str, Any]): values to set, possibly nested.
        path (str): dotted path of obj, used in error messages.

    Returns:
        None
    """
    valid = {f.name: f for f in dataclasses.fields(obj)}
    for key, value in overrides.items():
        if key not in valid:
            raise KeyError(f"Unknown config key '{path}{key}'. Valid keys: {sorted(valid)}")
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current):
            if not isinstance(value, dict):
                raise TypeError(f"Config key '{path}{key}' must be a mapping")
            _apply_overrides(current, value, f"{path}{key}.")
        else:
            if isinstance(current, tuple) and isinstance(value, list):
                value = tuple(value)
            setattr(obj, key, value)


def load_config(path: str | Path | None = None, overrides: dict[str, Any] | None = None) -> PlannerConfig:
    """
    Build a config from defaults, an optional YAML file and optional overrides.

    Args:
        path (str | Path | None): YAML file with partial overrides, or None.
        overrides (dict[str, Any] | None): extra nested overrides applied last.

    Returns:
        PlannerConfig: the resulting configuration.
    """
    cfg = PlannerConfig()
    if path is not None:
        with open(path, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        _apply_overrides(cfg, data, "")
    if overrides:
        _apply_overrides(cfg, overrides, "")
    return cfg
