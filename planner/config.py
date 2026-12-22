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
    # Climbing style. "static" (default): controlled climbing; every dynamic move
    # pays moves.dynamic_penalty, so dynos appear only where static climbing is
    # impossible or much costlier. "dynamic": dynamic moves cost like static ones
    # (moves.dynamic_style_multiplier, no penalty), so the beta dynos past holds
    # whenever it can; meant for showing dynos in a demo.
    style: str = "static"
    allow_flag_moves: bool = True  # a foot may come off without a new hold (to flag)
    # A hand and a foot may be on the same hold only if its larger footprint side is at
    # least this (a hand and a foot side by side need about 20 cm).
    hand_foot_share_min_m: float = 0.20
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
    # Lip depth from the hold's size (footprint_m from the route file), used when there is
    # neither a measured value nor a confident hold type, before the generic value above:
    # size_depth_frac * smaller footprint side, kept within [size_depth_min_m, size_depth_max_m].
    # A 7x6 cm chip gets 15 mm, a 13x12 cm jug 30 mm, holds of 20 cm and more 50 mm.
    # 0 turns it off (generic 25 mm everywhere).
    size_depth_frac: float = 0.25
    size_depth_min_m: float = 0.010
    size_depth_max_m: float = 0.050
    # When two_hands is missing or the grip geometry is unreliable: allow a match if the
    # larger footprint side is >= this.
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
    # Correction of hold_detection's metric scale, per bolt-grid type. hold_detection
    # scales a 3D scene from the wall's bolt-hole grid with an assumed spacing
    # (wall.reconstruction.scale_calibration.spacing_m). Where the real spacing differs,
    # the planner scales the scene by real / assumed and maps its output (poses, smear
    # spots, center-of-mass arcs) back to the scene's frame, so it still fits the GLB.
    # horizontal_rows (wall C, assumed 0.1524 m): matched hold by hold against the metric
    # LiDAR scan of wall C (blue and yellow, 22 holds, 3 cm mean residual), the scene is
    # 0.900 times the real size, so the spacing that fits is 0.1694 m. Replace it with a
    # tape measurement of the bolt spacing. An empty table turns the correction off.
    bolt_grid_spacing_m: dict[str, float] = field(default_factory=lambda: {"horizontal_rows": 0.1694})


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
    # Straight arms at rest: sum over hands on holds of (elbow bend / bent_arm_ref_deg)^2,
    # only in the poses a climber holds between moves (not while a limb reaches). Holding
    # on bent arms tires the arms fast; climbers bend them only to make a move.
    w_bent_arm: float = 1.0
    bent_arm_ref_deg: float = 90.0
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
    # Hand travel: w_travel * (hold-to-hold distance in m)^2 for each hand that moves from one
    # hold to another, in any move. Off (0) by default: an experiment, 2026-12-07. The physics
    # alone scores a 1.4 m reach like a 0.4 m one when both end poses hold, so the search
    # skips intermediate holds; the wallC reference betas move a hand 0.17-0.88 m at a time.
    w_travel: float = 0.0
    cut_feet_penalty: float = 3.0
    w_swing: float = 2.0  # (peak swing load / capacity)^2 after cutting feet
    dynamic_multiplier: float = 2.5
    # Added to every dynamic move in rules.style "static": a dyno must save this much
    # cost over the static way to be chosen (a static move costs about 5). 2026-12-08,
    # after grip depth from hold size made big holds easy to catch: with 5, wallC yellow
    # ended with a double dyno to the top; with 20 (the climber's choice) yellow and
    # green climb statically and blue opens with its double dyno to ring 2, which
    # climbers do there. Yellow then needs about 360 states (API budget 500).
    dynamic_penalty: float = 20.0
    # rules.style "dynamic": replaces dynamic_multiplier, and dynamic_penalty is 0.
    dynamic_style_multiplier: float = 1.0
    w_launch: float = 1.0  # (launch force / available push)^2
    w_catch: float = 1.0  # (catch force / hold capacity)^2
    # Center-of-mass travel while the legs drive and the arms pull, before the body
    # leaves the wall. From a low stance a climber extends ~0.4-0.5 m; with 0.25 m
    # and all the rise counted as flight, no dyno on wallC blue could launch.
    push_distance_m: float = 0.45
    # Largest launch force as a fraction of what the limbs can give. A launch is a
    # brief all-out effort, so it may go above costs.safety_limit (0.8), which held
    # positions and the catch (a grip that can slip) keep. Not 1.0: the strengths
    # are estimates. wallC blue's two launches use 0.66 and 0.78.
    launch_limit: float = 0.9
    catch_distance_m: float = 0.15  # distance over which a catch is absorbed
    apex_margin_m: float = 0.05  # deadpoint: rise this much above the target
    # The catching hand touches the hold with the arm this straight (fraction of the
    # arm's length); the body's height at the catch follows from it (see _catch_drop).
    catch_arm_extension: float = 0.95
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

    # Budget: states expanded before giving up. Same as the HTTP API's default and maximum
    # (planner/api.py); wallC yellow, the hardest route so far, needs about 360.
    max_states: int = 500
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
    # informed: weight of the body's height (center of mass) in the progress
    # estimate; the rest is the higher hand's height. With hands only, moves that
    # raise the body look like no progress. 2026-12-07, 300 states, 1 beta,
    # 0.5 vs 0: wallC yellow 54 vs 214 states (cost 28.1 vs 29.0), blue 187 vs 139
    # (58.1 vs 60.2), green 22 vs 27 (34.0 vs 27.9).
    informed_com_weight: float = 0.5
    # informed: A*'s estimate is this times informed_heuristic (on top of heuristic_weight;
    # the admissible estimate and the solvers' terminal estimate are not scaled). 2026-12-21:
    # the route files exported that day made start poses cheaper, so the typical move cost
    # behind the estimate fell (wallC green 4.74 -> 3.33), the estimate fell below the true
    # remaining cost and the search spread out: yellow and green found no beta in 500 states.
    # 1.4 brings it back to about its old size: yellow, green and blue then reach a beta in
    # 39, 91 and 3 states (blue's beta is the one found with 1.0). The user's choice, instead of
    # an estimate that calibrates itself or an anytime search (not built).
    informed_scale: float = 1.4
    # Branching limits (after the distance filter). Every extra neighbor costs
    # one or two pose optimizations when the search reaches it.
    # Per hand per state, highest holds first. 4 was too few on dense real routes:
    # on wallC green the 4 highest holds were all out of reach, so the reachable
    # ones were never tried. With 10, wallC yellow took 164 states instead of 174.
    max_hand_targets: int = 10
    max_foot_targets: int = 3  # holds per foot per state, closest to a natural foot position
    max_smear_targets: int = 1  # smear spots per foot per state
    max_heel_targets: int = 1  # heel-hook holds per foot per state
    # Parallel evaluation of queued edges (0 or 1 = serial). Results are identical.
    workers: int = 0
    batch_size: int = 16  # edges evaluated per parallel batch
    smear_grid_m: float = 0.15  # smear spots snap to this grid on the wall
    max_start_states: int = 8  # foot placements tried for the start
    reach_slack: float = 1.03  # distance filter slack on straight-limb reach
    # Heel hooks only on holds above hip + this, and every pose with a heel hook keeps
    # the heel at least this high relative to that leg's hip (a heel far below the hip
    # is a straight leg, not a hook).
    heel_min_above_hip_m: float = -0.15
    # Static check after the search (the user's choice, 2026-12-21): the search prefers
    # static moves one hold at a time, so a beta may still jump where a static sequence
    # through other holds is cheaper. For each jump, a static-only search from the
    # position before it (at most static_check_budget states) looks for the top or a
    # later position of the same beta; the cheaper way is kept (search._prefer_static).
    static_check: bool = True
    static_check_budget: int = 150
    # Which way the static check keeps (the user's choice, 2026-12-22): "any" replaces a
    # jump whenever a static way is found, at any cost (a jump stays only where no static
    # way was found within the budget); "cheaper" (the rule until then) replaces it only
    # if the static way costs less. Ideally a jump is made where it is the intended beta,
    # but the planner cannot know the setter's intention; this rule assumes it is static
    # wherever a static way exists (declared in the report). The solvers' check follows
    # the same setting (planner/solvers/mpc.py prefer_static).
    static_check_rule: str = "any"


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
class WallParams:
    """How the wall surface is fitted through the holds (the route file has no wall mesh)."""

    # Holds whose horizontal wall-normal directions are more than this far apart
    # (largest gaps between them, in degrees) are put on separate wall faces, e.g.
    # the two sides of an arete or a corner. Each face gets its own fitted surface.
    face_split_deg: float = 30.0
    # A face gets a curved (quadratic) surface only with at least this many holds;
    # smaller faces are planes, which extrapolate more safely past their holds.
    face_quadratic_min_holds: int = 6
    # Faces join with a smooth max (arete) or min (corner) over this distance (m).
    face_blend_m: float = 0.03
    # A face's surface is trusted within this distance (m, along the wall) of its
    # holds. Farther away it fades out by face_fade_per_m * (excess distance)^2, so a
    # face extended past its holds cannot cut in front of another face.
    face_territory_m: float = 0.3
    face_fade_per_m: float = 1.0


@dataclass
class PlannerConfig:
    """Root config object holding every parameter group."""

    rules: RouteRules = field(default_factory=RouteRules)
    wall: WallParams = field(default_factory=WallParams)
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
