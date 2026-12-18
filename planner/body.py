"""
Climber body model: profile file, segment lengths and masses, a 3D kinematic
stick figure, joint limits and strength-derived torque and force limits.

The skeleton is a tree of 1-DOF revolute joints (multi-DOF joints are chains
of them) on a free-floating root. That structure gives cheap analytic
Jacobians, generalized forces and their derivatives, which the pose optimizer
in statics.py relies on.

Body frame (all local frames start aligned with it): X = climber's right,
Y = up, Z = backward (away from the wall). In world coordinates the base
rotation maps these axes onto the wall frame (wall right, up, wall normal).

Sources:
  * Segment lengths: Winter, D.A. (2009). Biomechanics and Motor Control of
    Human Movement, 4th ed., Fig. 4.1 (segment lengths as fractions of height),
    rescaled so arm span and leg length match the measured values.
  * Segment masses and center-of-mass positions: de Leva, P. (1996).
    "Adjustments to Zatsiorsky-Seluyanov's segment inertia parameters."
    J. Biomechanics 29(9):1223-1230, Table 4.
  * Joint ranges: typical adult active ranges of motion (AAOS), widened a
    little where climbers routinely exceed them (hip flexion and abduction).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import BaseModel, Field

from planner.config import PlannerConfig, StrengthParams

# ---------------------------------------------------------------------------
# Body profile file
# ---------------------------------------------------------------------------


class StrengthProfile(BaseModel):
    """Optional strength test results. Missing values default from body weight."""

    max_hang_20mm_added_kg: float | None = Field(
        None, description="Max added weight (kg) for a two-hand hang on a 20 mm edge (negative = assisted)"
    )
    max_weighted_pullup_added_kg: float | None = Field(None, description="Max added weight (kg) for one pull-up")
    max_squat_kg: float | None = Field(None, description="Back squat 1RM, bar weight (kg)")
    max_leg_press_kg: float | None = Field(None, description="Leg press 1RM (kg); used if squat is missing")
    hanging_leg_raise_reps: int | None = Field(None, ge=0, description="Strict hanging leg raises to horizontal")


class BodyProfile(BaseModel):
    """A climber's measurements."""

    name: str = "climber"
    height_m: float = Field(ge=1.0, le=2.4)
    arm_span_m: float = Field(ge=0.9, le=2.7)
    leg_length_m: float = Field(ge=0.5, le=1.4, description="Floor to hip joint (greater trochanter), ~0.53 x height")
    weight_kg: float = Field(ge=25, le=200)
    sex: Literal["male", "female"] = "male"
    strength: StrengthProfile = Field(default_factory=StrengthProfile)


def load_body(path: str | Path) -> BodyProfile:
    """
    Load and validate a body profile JSON file.

    Args:
        path (str | Path): profile file.

    Returns:
        BodyProfile: the profile.
    """
    with open(path, encoding="utf-8") as fh:
        return BodyProfile.model_validate(json.load(fh))


# ---------------------------------------------------------------------------
# Segment lengths and masses
# ---------------------------------------------------------------------------

# de Leva (1996) Table 4: mass as % of body mass, COM as fraction of segment
# length from the proximal end.
DE_LEVA_MASS = {
    "male": {
        "head": 6.94, "upper_trunk": 15.96, "mid_trunk": 16.33, "lower_trunk": 11.17,
        "upper_arm": 2.71, "forearm": 1.62, "hand": 0.61,
        "thigh": 14.16, "shank": 4.33, "foot": 1.37,
    },
    "female": {
        "head": 6.68, "upper_trunk": 15.45, "mid_trunk": 14.65, "lower_trunk": 12.47,
        "upper_arm": 2.55, "forearm": 1.38, "hand": 0.56,
        "thigh": 14.78, "shank": 4.81, "foot": 1.29,
    },
}
DE_LEVA_COM = {"upper_arm": 0.5772, "forearm": 0.4574, "thigh": 0.4095, "shank": 0.4459, "foot": 0.4415, "head": 0.5002}
# de Leva gives the hand COM at 0.79 of wrist->3rd metacarpal; the metacarpal
# head sits at ~0.46 of wrist->fingertip, so 0.79*0.46 ~= 0.36 of our hand length.
HAND_COM_FRAC = 0.36
HAND_GRIP_FRAC = 0.75  # fingers wrap a hold ~3/4 of the way to the fingertip
TOE_FRAC = 0.75  # toe tip is 75% of foot length in front of the ankle
HEEL_FRAC = 0.25  # heel is 25% behind it


@dataclass
class Segments:
    """
    Segment lengths in meters.

    Attributes are named after the segment; trunk is split into a pelvis part
    (hip joints -> lumbar joint) and a thorax part (lumbar -> shoulder line).
    """

    height: float
    shoulder_width: float
    hip_width: float
    pelvis: float
    thorax: float
    head: float
    upper_arm: float
    forearm: float
    hand: float
    thigh: float
    shank: float
    ankle_height: float
    foot: float

    @property
    def arm_reach(self) -> float:
        """
        Shoulder joint to grip point with a straight arm.

        Returns:
            float: length in meters.
        """
        return self.upper_arm + self.forearm + HAND_GRIP_FRAC * self.hand

    @property
    def leg_reach(self) -> float:
        """
        Hip joint to toe tip with a straight leg and flat foot.

        Returns:
            float: length in meters.
        """
        return math.hypot(self.thigh + self.shank + self.ankle_height, TOE_FRAC * self.foot)


def segment_lengths(p: BodyProfile) -> Segments:
    """
    Scale Winter's segment proportions to the measured height, span and leg length.

    Formulas (H = height, A = arm span, L = leg length):
      shoulder joint spacing = 0.20 H
      arm (shoulder joint -> fingertip) = (A - 0.20 H) / 2, split 0.186 : 0.146 : 0.108
      thigh : shank : ankle height = 0.245 : 0.246 : 0.039, scaled to sum to L
      hip joint spacing = 0.105 H, foot length = 0.152 H
      trunk (hip joint -> shoulder joint) = 0.818 H - L, split 30% pelvis / 70% thorax
      head (shoulder line -> vertex) = 0.182 H

    Args:
        p (BodyProfile): measurements.

    Returns:
        Segments: lengths in meters.
    """
    H, A, L = p.height_m, p.arm_span_m, p.leg_length_m
    sw = 0.20 * H
    arm = max((A - sw) / 2.0, 0.30 * H)
    s_arm = arm / 0.44
    s_leg = L / 0.530
    trunk = max(0.818 * H - L, 0.20 * H)
    return Segments(
        height=H,
        shoulder_width=sw,
        hip_width=0.105 * H,
        pelvis=0.30 * trunk,
        thorax=0.70 * trunk,
        head=0.182 * H,
        upper_arm=0.186 * s_arm,
        forearm=0.146 * s_arm,
        hand=0.108 * s_arm,
        thigh=0.245 * s_leg,
        shank=0.246 * s_leg,
        ankle_height=0.039 * s_leg,
        foot=0.152 * H,
    )


# ---------------------------------------------------------------------------
# Strength -> torque and force limits
# ---------------------------------------------------------------------------


@dataclass
class Capacities:
    """
    Strength-derived limits.

    Attributes:
        hand_force_20mm: max force of one hand on a 20 mm edge (N).
        pull_force_arm: max pulling force of one arm (N).
        leg_force: max pushing force of one leg (N).
        foot_force: max force through one foot (N).
        torques: main max torques by name (N*m), before per-DOF factors.
        used_defaults: strength values that were missing and defaulted.
    """

    hand_force_20mm: float
    pull_force_arm: float
    leg_force: float
    foot_force: float
    torques: dict[str, float]
    used_defaults: list[str] = field(default_factory=list)


def derive_capacities(p: BodyProfile, seg: Segments, sp: StrengthParams) -> Capacities:
    """
    Turn strength tests into force and torque limits with simple formulas.

    BW = body mass (kg), g = 9.81. Missing tests default from BW (config).
      F_hand_20mm = (BW + hang_added) g / 2           per hand
      F_pull_arm  = (BW + pullup_added) g / 2         per arm
      F_leg       = (squat + 0.85 BW) g / 2           per leg (squat = leg press * 0.6 if only that is known)
      shoulder    = F_pull_arm * upper_arm * k_shoulder
      elbow       = F_pull_arm * forearm   * k_elbow
      wrist       = F_hand_20mm * hand     * k_wrist
      hip ext     = F_leg * thigh * k_hip_ext,  knee = F_leg * thigh * k_knee,  ankle = F_leg * foot * k_ankle
      hip flexion = (torque to hold both legs horizontal, per hip) * (1 + reps/30) * k_hip_flex
                    (Epley 1RM estimate from hanging leg-raise reps; 0 reps -> 0.7 instead of 1)
      core        = k_core * hip flexion
      F_foot      = k_foot_force * F_leg

    Args:
        p (BodyProfile): measurements and strength tests.
        seg (Segments): segment lengths.
        sp (StrengthParams): defaults and factors.

    Returns:
        Capacities: the limits.
    """
    bw, g = p.weight_kg, sp.g
    st = p.strength
    used = []
    hang = st.max_hang_20mm_added_kg
    if hang is None:
        hang = sp.default_hang_added_frac * bw
        used.append("max_hang_20mm_added_kg")
    pull = st.max_weighted_pullup_added_kg
    if pull is None:
        pull = sp.default_pullup_added_frac * bw
        used.append("max_weighted_pullup_added_kg")
    if st.max_squat_kg is not None:
        squat = st.max_squat_kg
    elif st.max_leg_press_kg is not None:
        squat = sp.leg_press_to_squat * st.max_leg_press_kg
    else:
        squat = sp.default_squat_frac * bw
        used.append("max_squat_kg")
    reps = st.hanging_leg_raise_reps
    if reps is None:
        reps = sp.default_leg_raise_reps
        used.append("hanging_leg_raise_reps")

    f_hand = max(bw + hang, 0.2 * bw) * g / 2.0
    f_pull = max(bw + pull, 0.3 * bw) * g / 2.0
    f_leg = (squat + sp.squat_body_frac * bw) * g / 2.0

    mass = DE_LEVA_MASS[p.sex]
    m_th, m_sh, m_ft = (mass[k] / 100.0 * bw for k in ("thigh", "shank", "foot"))
    leg_mass = m_th + m_sh + m_ft
    leg_com = (m_th * DE_LEVA_COM["thigh"] * seg.thigh + m_sh * (seg.thigh + DE_LEVA_COM["shank"] * seg.shank)
               + m_ft * (seg.thigh + seg.shank)) / leg_mass
    epley = (1.0 + reps / 30.0) if reps > 0 else 0.7
    hip_flex = leg_mass * g * leg_com * epley * sp.k_hip_flex

    torques = {
        "shoulder": f_pull * seg.upper_arm * sp.k_shoulder,
        "elbow": f_pull * seg.forearm * sp.k_elbow,
        "wrist": f_hand * seg.hand * sp.k_wrist,
        "hip_ext": f_leg * seg.thigh * sp.k_hip_ext,
        "knee": f_leg * seg.thigh * sp.k_knee,
        "ankle": f_leg * seg.foot * sp.k_ankle,
        "hip_flex": hip_flex,
        "core": sp.k_core * hip_flex,
    }
    return Capacities(
        hand_force_20mm=f_hand,
        pull_force_arm=f_pull,
        leg_force=f_leg,
        foot_force=sp.k_foot_force * f_leg,
        torques=torques,
        used_defaults=used,
    )


# ---------------------------------------------------------------------------
# Kinematic skeleton
# ---------------------------------------------------------------------------

LIMBS = ("LH", "RH", "LF", "RF")
HANDS = ("LH", "RH")
FEET = ("LF", "RF")


@dataclass
class Kin:
    """
    Forward-kinematics result for one configuration.

    Attributes:
        P: (n_points, 3) world positions of all named points.
        a: (n_rot, 3) world axis of each revolute DOF.
        c: (n_rot, 3) world pivot of each revolute DOF.
        R: (n_rot, 3, 3) world rotation of each DOF frame.
    """

    P: np.ndarray
    a: np.ndarray
    c: np.ndarray
    R: np.ndarray


def _skew(v: np.ndarray) -> np.ndarray:
    """
    Cross-product matrix of a 3-vector.

    Args:
        v (np.ndarray): (3,) vector.

    Returns:
        np.ndarray: (3, 3) skew-symmetric matrix.
    """
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], float)


class Skeleton:
    """
    3D stick figure with the climber's proportions, masses and limits.

    Configuration vector q (n_dof = 33): q[0:3] root (mid-hip) position in
    world coordinates, then one angle per revolute DOF in frame order
    (root yaw/pitch/roll, lumbar x3, each arm x6, each leg x6).
    """

    def __init__(self, profile: BodyProfile, cfg: PlannerConfig | None = None):
        """
        Build the skeleton for one climber.

        Args:
            profile (BodyProfile): measurements.
            cfg (PlannerConfig | None): config (defaults if None).

        Returns:
            None
        """
        self.cfg = cfg or PlannerConfig()
        self.profile = profile
        self.seg = segment_lengths(profile)
        self.cap = derive_capacities(profile, self.seg, self.cfg.strength)
        self.mass = profile.weight_kg
        self.weight_n = profile.weight_kg * self.cfg.strength.g
        self.R_base = np.eye(3)
        self._frames: list[dict] = []
        self._fidx: dict[str, int] = {}
        self._points: list[dict] = []
        self._pidx: dict[str, int] = {}
        self._build()
        self._finalize()

    # -- construction -------------------------------------------------------

    def _frame(self, name: str, parent: str | None, offset: tuple, axis: tuple, lo: float, hi: float,
               joint: str, tau: tuple[float, float] = (0.0, 0.0), awk: tuple[bool, bool] = (True, True)) -> None:
        """
        Add one revolute DOF frame.

        Args:
            name (str): DOF name.
            parent (str | None): parent DOF name, None for the root base.
            offset (tuple): translation from the parent frame origin, in the parent frame.
            axis (tuple): rotation axis in the local frame.
            lo (float): lower limit, degrees.
            hi (float): upper limit, degrees.
            joint (str): joint name for reporting (e.g. "R shoulder").
            tau (tuple[float, float]): max torque toward +angle and toward -angle (N*m); 0 = unactuated.
            awk (tuple[bool, bool]): whether nearing the lower / upper limit counts as awkward.

        Returns:
            None
        """
        self._fidx[name] = len(self._frames)
        self._frames.append(dict(name=name, parent=-1 if parent is None else self._fidx[parent],
                                 offset=np.asarray(offset, float), axis=np.asarray(axis, float),
                                 lo=math.radians(lo), hi=math.radians(hi), joint=joint,
                                 tau_pos=tau[0], tau_neg=tau[1], awk_lo=awk[0], awk_hi=awk[1]))

    def _point(self, name: str, frame: str, local: tuple, mass: float = 0.0, margin: float | None = None,
               limb: str | None = None) -> None:
        """
        Add a named body point attached to a frame.

        Args:
            name (str): point name.
            frame (str): DOF frame it is attached to.
            local (tuple): position in that frame.
            mass (float): segment mass carried at this point (kg), 0 for markers.
            margin (float | None): min distance in front of the wall (m), None = not checked.
            limb (str | None): limb the point belongs to (skipped in wall checks when that limb is in contact).

        Returns:
            None
        """
        self._pidx[name] = len(self._points)
        self._points.append(dict(name=name, frame=self._fidx[frame], local=np.asarray(local, float),
                                 mass=mass, margin=margin, limb=limb))

    def _build(self) -> None:
        """
        Define every DOF, its limits and max torques, and every body point.

        Returns:
            None
        """
        s, t = self.seg, self.cap.torques
        bw = self.mass
        m = {k: v / 100.0 * bw for k, v in DE_LEVA_MASS[self.profile.sex].items()}
        # Root: yaw (about up), pitch (about right: + leans back), roll (about back axis). Unactuated.
        self._frame("root_yaw", None, (0, 0, 0), (0, 1, 0), -70, 70, "root")
        self._frame("root_pitch", "root_yaw", (0, 0, 0), (1, 0, 0), -45, 85, "root")
        # Roll (tipping sideways) is capped at 30 degrees: at 60 the search used twisted, arm-crossing
        # poses no climber would hold (e.g. a high step on Blue V5 with the body tipped 60 degrees).
        self._frame("root_roll", "root_pitch", (0, 0, 0), (0, 0, 1), -30, 30, "root")
        # Lumbar: + flexion angle = extension (leaning back), - = bending toward the wall.
        core = t["core"]
        self._frame("lumbar_flex", "root_roll", (0, s.pelvis, 0), (1, 0, 0), -45, 30, "lumbar",
                    (1.2 * t["hip_ext"], core))
        self._frame("lumbar_lat", "lumbar_flex", (0, 0, 0), (0, 0, 1), -30, 30, "lumbar", (0.7 * core, 0.7 * core))
        self._frame("lumbar_twist", "lumbar_lat", (0, 0, 0), (0, 1, 0), -35, 35, "lumbar", (0.4 * core, 0.4 * core))
        for side, sx in (("R", 1.0), ("L", -1.0)):
            pre = side.lower()
            limb_h, limb_f = f"{side}H", f"{side}F"
            # Shoulder. Arm points forward (-Z) at zero. elev: -90 down, +90 overhead.
            sh, el, wr = t["shoulder"], t["elbow"], t["wrist"]
            self._frame(f"{pre}_sh_elev", "lumbar_twist", (sx * s.shoulder_width / 2, s.thorax, 0), (1, 0, 0),
                        -140, 100, f"{side} shoulder", (0.6 * sh, 1.0 * sh))
            self._frame(f"{pre}_sh_abd", f"{pre}_sh_elev", (0, 0, 0), (0, -sx, 0), -40, 85, f"{side} shoulder",
                        (0.6 * sh, 0.9 * sh))
            self._frame(f"{pre}_sh_rot", f"{pre}_sh_abd", (0, 0, 0), (0, 0, 1), -90, 90, f"{side} shoulder",
                        (0.45 * sh, 0.45 * sh))
            self._frame(f"{pre}_elbow", f"{pre}_sh_rot", (0, 0, -s.upper_arm), (1, 0, 0), 0, 150, f"{side} elbow",
                        (el, 0.7 * el), awk=(False, True))
            self._frame(f"{pre}_wr_flex", f"{pre}_elbow", (0, 0, -s.forearm), (1, 0, 0), -70, 70, f"{side} wrist",
                        (wr, wr))
            self._frame(f"{pre}_wr_dev", f"{pre}_wr_flex", (0, 0, 0), (0, 1, 0), -30, 30, f"{side} wrist",
                        (0.8 * wr, 0.8 * wr))
            # Hip. Leg points down (-Y) at zero. flex: + = knee forward/up.
            he, hf, kn, an = t["hip_ext"], t["hip_flex"], t["knee"], t["ankle"]
            self._frame(f"{pre}_hip_flex", "root_roll", (sx * s.hip_width / 2, 0, 0), (1, 0, 0), -25, 130,
                        f"{side} hip", (hf, he))
            self._frame(f"{pre}_hip_abd", f"{pre}_hip_flex", (0, 0, 0), (0, 0, sx), -25, 85, f"{side} hip",
                        (0.6 * he, 0.6 * he))
            self._frame(f"{pre}_hip_rot", f"{pre}_hip_abd", (0, 0, 0), (0, sx, 0), -45, 45, f"{side} hip",
                        (0.35 * he, 0.35 * he))
            self._frame(f"{pre}_knee", f"{pre}_hip_rot", (0, -s.thigh, 0), (-1, 0, 0), 0, 150, f"{side} knee",
                        (0.55 * kn, kn), awk=(False, True))
            self._frame(f"{pre}_ank_flex", f"{pre}_knee", (0, -s.shank, 0), (1, 0, 0), -55, 25, f"{side} ankle",
                        (0.3 * an, an))
            self._frame(f"{pre}_ank_yaw", f"{pre}_ank_flex", (0, 0, 0), (0, 1, 0), -30, 30, f"{side} ankle",
                        (0.3 * an, 0.3 * an))

        # Points: trunk and head
        self._point("pelvis", "root_roll", (0, 0, 0), margin=0.10)
        self._point("pelvis_com", "root_roll", (0, 0.45 * s.pelvis, 0), mass=m["lower_trunk"])
        self._point("lumbar", "lumbar_flex", (0, 0, 0), margin=0.10)
        self._point("abdomen_com", "lumbar_twist", (0, 0.3 * s.thorax, 0), mass=m["mid_trunk"])
        self._point("chest_com", "lumbar_twist", (0, 0.7 * s.thorax, 0), mass=m["upper_trunk"], margin=0.11)
        self._point("neck", "lumbar_twist", (0, s.thorax, 0), margin=0.09)
        self._point("head_com", "lumbar_twist", (0, s.thorax + DE_LEVA_COM["head"] * s.head, 0), mass=m["head"],
                    margin=0.10)
        self._point("head_top", "lumbar_twist", (0, s.thorax + s.head, 0), margin=0.08)
        for side in ("R", "L"):
            pre = side.lower()
            lh, lf = f"{side}H", f"{side}F"
            self._point(f"{pre}_shoulder", f"{pre}_sh_elev", (0, 0, 0), margin=0.07)
            self._point(f"{pre}_upperarm_com", f"{pre}_sh_rot", (0, 0, -DE_LEVA_COM["upper_arm"] * s.upper_arm),
                        mass=m["upper_arm"])
            self._point(f"{pre}_elbow", f"{pre}_elbow", (0, 0, 0), margin=0.04)
            self._point(f"{pre}_forearm_com", f"{pre}_elbow", (0, 0, -DE_LEVA_COM["forearm"] * s.forearm),
                        mass=m["forearm"])
            self._point(f"{pre}_wrist", f"{pre}_wr_flex", (0, 0, 0), margin=0.015)
            self._point(f"{pre}_hand_com", f"{pre}_wr_dev", (0, 0, -HAND_COM_FRAC * s.hand), mass=m["hand"])
            self._point(f"{pre}_grip", f"{pre}_wr_dev", (0, 0, -HAND_GRIP_FRAC * s.hand), margin=0.0, limb=lh)
            self._point(f"{pre}_fingertip", f"{pre}_wr_dev", (0, 0, -s.hand), margin=0.0, limb=lh)
            self._point(f"{pre}_hip", f"{pre}_hip_flex", (0, 0, 0), margin=0.08)
            self._point(f"{pre}_thigh_com", f"{pre}_hip_rot", (0, -DE_LEVA_COM["thigh"] * s.thigh, 0),
                        mass=m["thigh"])
            self._point(f"{pre}_knee", f"{pre}_knee", (0, 0, 0), margin=0.045)
            self._point(f"{pre}_shank_com", f"{pre}_knee", (0, -DE_LEVA_COM["shank"] * s.shank, 0), mass=m["shank"])
            self._point(f"{pre}_ankle", f"{pre}_ank_flex", (0, 0, 0), margin=0.03)
            self._point(f"{pre}_foot_com", f"{pre}_ank_yaw",
                        (0, -0.5 * s.ankle_height, -(DE_LEVA_COM["foot"] - HEEL_FRAC) * s.foot), mass=m["foot"])
            self._point(f"{pre}_toe", f"{pre}_ank_yaw", (0, -s.ankle_height, -TOE_FRAC * s.foot), margin=0.0, limb=lf)
            self._point(f"{pre}_heel", f"{pre}_ank_yaw", (0, -s.ankle_height, HEEL_FRAC * s.foot), margin=0.0, limb=lf)

    def _finalize(self) -> None:
        """
        Precompute arrays (axes, offsets, ancestor masks, limits) used by FK.

        Returns:
            None
        """
        fr, pts = self._frames, self._points
        self.n_rot = len(fr)
        self.n_dof = 3 + self.n_rot
        self.n_pts = len(pts)
        self.parent = [f["parent"] for f in fr]
        self.offset = np.array([f["offset"] for f in fr])
        self.axis = np.array([f["axis"] for f in fr])
        self.K = np.array([_skew(a) for a in self.axis])
        self.K2 = np.einsum("nij,njk->nik", self.K, self.K)
        self.dof_names = ["root_x", "root_y", "root_z"] + [f["name"] for f in fr]
        self.joint_of_dof = ["root"] * 3 + [f["joint"] for f in fr]
        inf = np.inf
        self.lo = np.array([-inf] * 3 + [f["lo"] for f in fr])
        self.hi = np.array([inf] * 3 + [f["hi"] for f in fr])
        self.tau_pos = np.array([0.0] * 3 + [f["tau_pos"] for f in fr])
        self.tau_neg = np.array([0.0] * 3 + [f["tau_neg"] for f in fr])
        self.actuated = self.tau_pos > 0
        self.act_idx = np.nonzero(self.actuated)[0]
        self.root_idx = np.array([0, 1, 2, 3, 4, 5])
        self.awk_lo = np.array([False] * 3 + [f["awk_lo"] for f in fr])
        self.awk_hi = np.array([False] * 3 + [f["awk_hi"] for f in fr])
        # ancestor-or-self chain of every frame
        chains = []
        for i in range(self.n_rot):
            chain, j = [], i
            while j >= 0:
                chain.append(j)
                j = self.parent[j]
            chains.append(set(chain))
        self.A_dof = np.zeros((self.n_rot, self.n_rot))  # [u, d] = 1 if u is d or an ancestor of d
        for d in range(self.n_rot):
            for u in chains[d]:
                self.A_dof[u, d] = 1.0
        self.point_frame = np.array([p["frame"] for p in pts])
        self.point_local = np.array([p["local"] for p in pts])
        self.point_mass = np.array([p["mass"] for p in pts])
        self.A_pt = np.zeros((self.n_pts, self.n_rot))  # [k, d] = 1 if DOF d moves point k
        for k, p in enumerate(pts):
            for u in chains[p["frame"]]:
                self.A_pt[k, u] = 1.0
        self.point_names = [p["name"] for p in pts]
        self.margin_idx = np.array([k for k, p in enumerate(pts) if p["margin"] is not None])
        self.margins = np.array([pts[k]["margin"] for k in self.margin_idx])
        self.point_limb = [p["limb"] for p in pts]
        self.com_idx = np.nonzero(self.point_mass > 0)[0]
        g = self.cfg.strength.g
        self.F_gravity = np.zeros((self.n_pts, 3))
        self.F_gravity[:, 1] = -self.point_mass * g
        # limb end points and chain DOFs
        self.limb_point = {"LH": self.pidx("l_grip"), "RH": self.pidx("r_grip"),
                           "LF": self.pidx("l_toe"), "RF": self.pidx("r_toe")}
        self.heel_point = {"LF": self.pidx("l_heel"), "RF": self.pidx("r_heel")}
        self.limb_root_point = {"LH": self.pidx("l_shoulder"), "RH": self.pidx("r_shoulder"),
                                "LF": self.pidx("l_hip"), "RF": self.pidx("r_hip")}
        self.limb_length = {"LH": self.seg.arm_reach, "RH": self.seg.arm_reach,
                            "LF": self.seg.leg_reach, "RF": self.seg.leg_reach}
        self.limb_dofs = {}
        for limb, first in (("LH", "l_sh_elev"), ("RH", "r_sh_elev"), ("LF", "l_hip_flex"), ("RF", "r_hip_flex")):
            i0 = self._fidx[first]
            self.limb_dofs[limb] = np.arange(3 + i0, 3 + i0 + 6)

    def pidx(self, name: str) -> int:
        """
        Index of a named point.

        Args:
            name (str): point name.

        Returns:
            int: index into Kin.P.
        """
        return self._pidx[name]

    def didx(self, name: str) -> int:
        """
        Index of a named DOF in q.

        Args:
            name (str): DOF name.

        Returns:
            int: index into q.
        """
        return 3 + self._fidx[name]

    # -- kinematics -----------------------------------------------------------

    def fk(self, q: np.ndarray) -> Kin:
        """
        Forward kinematics: positions of all points and world DOF axes.

        Args:
            q (np.ndarray): (n_dof,) configuration.

        Returns:
            Kin: positions, axes, pivots and frame rotations.
        """
        th = q[3:]
        sn, cs = np.sin(th), np.cos(th)
        Rloc = np.eye(3)[None] + sn[:, None, None] * self.K + (1.0 - cs)[:, None, None] * self.K2
        n = self.n_rot
        Rf = np.empty((n, 3, 3))
        Pf = np.empty((n, 3))
        root_p = q[:3]
        Rb = self.R_base
        for i in range(n):
            p = self.parent[i]
            if p < 0:
                Rp, Pp = Rb, root_p
            else:
                Rp, Pp = Rf[p], Pf[p]
            Pf[i] = Pp + Rp @ self.offset[i]
            Rf[i] = Rp @ Rloc[i]
        a = np.einsum("nij,nj->ni", Rf, self.axis)
        P = Pf[self.point_frame] + np.einsum("kij,kj->ki", Rf[self.point_frame], self.point_local)
        return Kin(P=P, a=a, c=Pf, R=Rf)

    def point_jacobian(self, kin: Kin, idx: np.ndarray | list[int]) -> np.ndarray:
        """
        Jacobians of selected points with respect to q.

        Args:
            kin (Kin): FK result.
            idx (np.ndarray | list[int]): point indices.

        Returns:
            np.ndarray: (m, 3, n_dof) Jacobians.
        """
        idx = np.asarray(idx, int)
        P = kin.P[idx]
        r = P[:, None, :] - kin.c[None, :, :]
        a = kin.a[None, :, :]
        A = self.A_pt[idx]
        J = np.zeros((len(idx), 3, self.n_dof))
        J[:, 0, 0] = J[:, 1, 1] = J[:, 2, 2] = 1.0
        J[:, 0, 3:] = (a[..., 1] * r[..., 2] - a[..., 2] * r[..., 1]) * A
        J[:, 1, 3:] = (a[..., 2] * r[..., 0] - a[..., 0] * r[..., 2]) * A
        J[:, 2, 3:] = (a[..., 0] * r[..., 1] - a[..., 1] * r[..., 0]) * A
        return J

    def generalized_forces(self, kin: Kin, F: np.ndarray) -> np.ndarray:
        """
        Generalized forces Q = sum_k J_k^T F_k of point forces (world frame).

        Q[0:3] is the net force and Q[3:6] the net moment on the root DOFs, so
        static equilibrium means Q[0:6] = 0. For actuated DOFs the joint
        must supply torque -Q[j].

        Args:
            kin (Kin): FK result.
            F (np.ndarray): (n_pts, 3) forces applied at each point.

        Returns:
            np.ndarray: (n_dof,) generalized forces.
        """
        S = self.A_pt.T @ F
        PxF = np.empty_like(F)
        P = kin.P
        PxF[:, 0] = P[:, 1] * F[:, 2] - P[:, 2] * F[:, 1]
        PxF[:, 1] = P[:, 2] * F[:, 0] - P[:, 0] * F[:, 2]
        PxF[:, 2] = P[:, 0] * F[:, 1] - P[:, 1] * F[:, 0]
        M = self.A_pt.T @ PxF
        c = kin.c
        cxS = np.empty_like(S)
        cxS[:, 0] = c[:, 1] * S[:, 2] - c[:, 2] * S[:, 1]
        cxS[:, 1] = c[:, 2] * S[:, 0] - c[:, 0] * S[:, 2]
        cxS[:, 2] = c[:, 0] * S[:, 1] - c[:, 1] * S[:, 0]
        Qrot = (kin.a * (M - cxS)).sum(axis=1)
        return np.concatenate([F.sum(axis=0), Qrot])

    def generalized_force_hessian(self, kin: Kin, F: np.ndarray) -> np.ndarray:
        """
        dQ/dq for fixed world forces F, i.e. the Hessian of sum_k F_k . p_k(q).

        For DOF u an ancestor of (or equal to) DOF d, with T_d = sum F_k p_k^T and
        S_d = sum F_k over points k moved by d, and c_d the pivot of d:
            H[u, d] = a_d^T T_d a_u - (a_u.c_d)(S_d.a_d) - (a_u.a_d)(tr T_d - S_d.c_d)
        The matrix is symmetric; unrelated DOF pairs and root translations give 0.

        Args:
            kin (Kin): FK result.
            F (np.ndarray): (n_pts, 3) point forces.

        Returns:
            np.ndarray: (n_dof, n_dof) symmetric matrix.
        """
        A = self.A_pt
        FP = (F[:, :, None] * kin.P[:, None, :]).reshape(self.n_pts, 9)
        T = (A.T @ FP).reshape(self.n_rot, 3, 3)
        S = A.T @ F
        a, c = kin.a, kin.c
        trT = T[:, 0, 0] + T[:, 1, 1] + T[:, 2, 2]
        aT = (a[:, :, None] * T).sum(axis=1)  # row d: a_d^T T_d
        t1 = (aT @ a.T).T  # [u, d] = a_d^T T_d a_u
        t2 = (a @ c.T) * (S * a).sum(axis=1)[None, :]
        t3 = (a @ a.T) * (trT - (S * c).sum(axis=1))[None, :]
        Mx = (t1 - t2 - t3) * self.A_dof
        Hr = Mx + Mx.T - np.diag(np.diag(Mx))
        H = np.zeros((self.n_dof, self.n_dof))
        H[3:, 3:] = Hr
        return H

    def com(self, kin: Kin) -> np.ndarray:
        """
        Whole-body center of mass.

        Args:
            kin (Kin): FK result.

        Returns:
            np.ndarray: (3,) position.
        """
        w = self.point_mass[self.com_idx]
        return (kin.P[self.com_idx] * w[:, None]).sum(axis=0) / w.sum()

    def torso_center(self, kin: Kin) -> np.ndarray:
        """
        Midpoint between pelvis and neck, used for torso displacement.

        Args:
            kin (Kin): FK result.

        Returns:
            np.ndarray: (3,) position.
        """
        return 0.5 * (kin.P[self.pidx("pelvis")] + kin.P[self.pidx("neck")])

    def neutral_q(self, root: np.ndarray) -> np.ndarray:
        """
        A relaxed climbing posture used to start optimizations.

        Args:
            root (np.ndarray): (3,) mid-hip position.

        Returns:
            np.ndarray: (n_dof,) configuration.
        """
        q = np.zeros(self.n_dof)
        q[:3] = root
        d = {
            "root_pitch": 5, "lumbar_flex": 0,
            "r_sh_elev": 70, "l_sh_elev": 70, "r_sh_abd": 20, "l_sh_abd": 20,
            "r_elbow": 25, "l_elbow": 25,
            "r_hip_flex": 45, "l_hip_flex": 45, "r_hip_abd": 30, "l_hip_abd": 30,
            "r_hip_rot": -20, "l_hip_rot": -20,
            "r_knee": 70, "l_knee": 70, "r_ank_flex": 0, "l_ank_flex": 0,
        }
        for k, v in d.items():
            q[self.didx(k)] = math.radians(v)
        return q

    def relax_limbs(self, q: np.ndarray, limbs: set[str] | list[str]) -> np.ndarray:
        """
        Put free limbs into a hanging pose (arms down at the side, legs down).

        Args:
            q (np.ndarray): configuration.
            limbs (set[str] | list[str]): limbs to relax ("LH", "RH", "LF", "RF").

        Returns:
            np.ndarray: modified copy.
        """
        q = q.copy()
        arm = {"sh_elev": -75, "sh_abd": 10, "sh_rot": 0, "elbow": 15, "wr_flex": 0, "wr_dev": 0}
        leg = {"hip_flex": 15, "hip_abd": 10, "hip_rot": 0, "knee": 20, "ank_flex": 0, "ank_yaw": 0}
        for limb in limbs:
            pre = limb[0].lower()
            for k, v in (arm if limb[1] == "H" else leg).items():
                q[self.didx(f"{pre}_{k}")] = math.radians(v)
        return q

    def clamp(self, q: np.ndarray) -> np.ndarray:
        """
        Clip angles to the joint limits.

        Args:
            q (np.ndarray): configuration.

        Returns:
            np.ndarray: clipped copy.
        """
        return np.clip(q, self.lo, self.hi)

    def joint_positions(self, q: np.ndarray) -> dict[str, np.ndarray]:
        """
        Named point positions for plotting and output.

        Args:
            q (np.ndarray): configuration.

        Returns:
            dict[str, np.ndarray]: point name -> (3,) position.
        """
        kin = self.fk(q)
        return {n: kin.P[i].copy() for i, n in enumerate(self.point_names)}

    def summary(self) -> dict:
        """
        Human-readable summary of lengths, masses and limits.

        Returns:
            dict: segment lengths (m), capacities (N, N*m) and defaults used.
        """
        return {
            "name": self.profile.name,
            "segments_m": {k: round(v, 4) for k, v in vars(self.seg).items()},
            "arm_reach_m": round(self.seg.arm_reach, 3),
            "leg_reach_m": round(self.seg.leg_reach, 3),
            "hand_force_20mm_N": round(self.cap.hand_force_20mm, 1),
            "pull_force_arm_N": round(self.cap.pull_force_arm, 1),
            "foot_force_N": round(self.cap.foot_force, 1),
            "torques_Nm": {k: round(v, 1) for k, v in self.cap.torques.items()},
            "strength_defaults_used": self.cap.used_defaults,
        }


# Skeleton construction is cheap but called often in tests; keep stick-figure
# drawing order here so viz does not need to know point names.
STICK_SEGMENTS: list[tuple[str, str]] = [
    ("pelvis", "lumbar"), ("lumbar", "neck"), ("neck", "head_top"),
    ("neck", "r_shoulder"), ("neck", "l_shoulder"),
    ("r_shoulder", "r_elbow"), ("r_elbow", "r_wrist"), ("r_wrist", "r_fingertip"),
    ("l_shoulder", "l_elbow"), ("l_elbow", "l_wrist"), ("l_wrist", "l_fingertip"),
    ("pelvis", "r_hip"), ("pelvis", "l_hip"),
    ("r_hip", "r_knee"), ("r_knee", "r_ankle"), ("r_ankle", "r_toe"), ("r_ankle", "r_heel"), ("r_heel", "r_toe"),
    ("l_hip", "l_knee"), ("l_knee", "l_ankle"), ("l_ankle", "l_toe"), ("l_ankle", "l_heel"), ("l_heel", "l_toe"),
]
