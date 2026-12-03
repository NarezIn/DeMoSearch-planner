"""
Wall geometry and contact models.

WallModel fits a smooth surface through the holds' wall points and normals
(the route file has no wall mesh), gives a signed distance used to keep the
body in front of the wall, and creates smear spots on the bare wall.

contact_spec turns a hold's features into the force cone and force capacity
of a hand, toe, heel or smear contact on it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from planner.body import Capacities
from planner.config import ContactParams
from planner.schema import Hold


class WallModel:
    """
    Smooth wall surface w = d(u, v) in a wall-aligned frame.

    Frame: e_out = horizontal part of the mean wall normal (toward the
    climber), e_up = +Y, e_right = e_up x e_out (the climber's right when
    facing the wall). u = p.e_right, v = p.e_up, w = p.e_out. The depth d is a
    quadratic in (u, v), fitted by least squares to each hold's wall point
    (position - 0.5 * protrusion * normal) and to the slope implied by its
    wall normal, so overhangs that steepen with height are captured.
    """

    def __init__(self, holds: list[Hold], floor_y: float, fit_quadratic: bool = True):
        """
        Fit the wall surface.

        Args:
            holds (list[Hold]): route holds (positions, normals, protrusions).
            floor_y (float): Y of the floor.
            fit_quadratic (bool): allow curvature; False fits a plane.

        Returns:
            None
        """
        normals = np.array([h.wall_normal for h in holds])
        mean = normals.mean(axis=0)
        horiz = np.array([mean[0], 0.0, mean[2]])
        if np.linalg.norm(horiz) < 1e-3:
            horiz = np.array([0.0, 0.0, 1.0])
        self.e_out = horiz / np.linalg.norm(horiz)
        self.e_up = np.array([0.0, 1.0, 0.0])
        self.e_right = np.cross(self.e_up, self.e_out)
        self.R_base = np.column_stack([self.e_right, self.e_up, self.e_out])
        self.floor_y = floor_y
        base = np.array([h.position - 0.5 * h.protrusion_m * h.wall_normal for h in holds])
        uvw = base @ self.R_base
        nl = normals @ self.R_base
        self.u0, self.v0 = float(uvw[:, 0].mean()), float(uvw[:, 1].mean())
        u, v, w = uvw[:, 0] - self.u0, uvw[:, 1] - self.v0, uvw[:, 2]
        nw = np.clip(nl[:, 2], 0.2, None)
        du, dv = -nl[:, 0] / nw, -nl[:, 1] / nw
        quad = fit_quadratic and len(holds) >= 4
        ncoef = 6 if quad else 3
        rows, rhs = [], []
        lam_g = 0.3  # weight of slope equations (m)
        for i in range(len(holds)):
            rows.append([1, u[i], v[i], u[i] ** 2, u[i] * v[i], v[i] ** 2][:ncoef])
            rhs.append(w[i])
            rows.append([0, lam_g, 0, 2 * lam_g * u[i], lam_g * v[i], 0][:ncoef])
            rhs.append(lam_g * du[i])
            rows.append([0, 0, lam_g, 0, lam_g * u[i], 2 * lam_g * v[i]][:ncoef])
            rhs.append(lam_g * dv[i])
        if quad:
            for j in (3, 4, 5):  # ridge on curvature keeps extrapolation tame
                r = [0.0] * ncoef
                r[j] = 0.3
                rows.append(r)
                rhs.append(0.0)
        coef, *_ = np.linalg.lstsq(np.array(rows, float), np.array(rhs, float), rcond=None)
        self.coef = np.zeros(6)
        self.coef[:ncoef] = coef
        self.fit_residual_m = float(np.abs(self._depth(u, v) - w).max())
        self.u_range = (float(uvw[:, 0].min()), float(uvw[:, 0].max()))
        self.v_range = (float(uvw[:, 1].min()), float(uvw[:, 1].max()))

    # -- surface --------------------------------------------------------------

    def _depth(self, u: np.ndarray, v: np.ndarray) -> np.ndarray:
        """
        Surface depth for centered coordinates.

        Args:
            u (np.ndarray): u - u0.
            v (np.ndarray): v - v0.

        Returns:
            np.ndarray: depth w of the wall surface.
        """
        c = self.coef
        return c[0] + c[1] * u + c[2] * v + c[3] * u * u + c[4] * u * v + c[5] * v * v

    def gap(self, P: np.ndarray) -> np.ndarray:
        """
        Approximate signed distance of points from the wall (+ = in front).

        Args:
            P (np.ndarray): (n, 3) world points.

        Returns:
            np.ndarray: (n,) distances in meters.
        """
        return self.gap_and_grad(P)[0]

    def gap_and_grad(self, P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Signed distance and its gradient for many points.

        gap = (w - d(u, v)) / sqrt(1 + d_u^2 + d_v^2)

        Args:
            P (np.ndarray): (n, 3) world points.

        Returns:
            tuple[np.ndarray, np.ndarray]: (n,) distances and (n, 3) gradients.
        """
        P = np.atleast_2d(P)
        uvw = P @ self.R_base
        u, v, w = uvw[:, 0] - self.u0, uvw[:, 1] - self.v0, uvw[:, 2]
        c = self.coef
        d = self._depth(u, v)
        du = c[1] + 2 * c[3] * u + c[4] * v
        dv = c[2] + c[4] * u + 2 * c[5] * v
        N = np.sqrt(1 + du * du + dv * dv)
        s = w - d
        gap = s / N
        # gradient in wall coords
        gs = np.stack([-du, -dv, np.ones_like(u)], axis=1)
        dN_du = (du * 2 * c[3] + dv * c[4]) / N
        dN_dv = (du * c[4] + dv * 2 * c[5]) / N
        gN = np.stack([dN_du, dN_dv, np.zeros_like(u)], axis=1)
        g_wall = gs / N[:, None] - (s / (N * N))[:, None] * gN
        return gap, g_wall @ self.R_base.T

    def normal_at(self, p: np.ndarray) -> np.ndarray:
        """
        Unit wall normal (toward the climber) near a point.

        Args:
            p (np.ndarray): (3,) world point.

        Returns:
            np.ndarray: (3,) unit normal.
        """
        uvw = p @ self.R_base
        u, v = uvw[0] - self.u0, uvw[1] - self.v0
        c = self.coef
        du = c[1] + 2 * c[3] * u + c[4] * v
        dv = c[2] + c[4] * u + 2 * c[5] * v
        n = np.array([-du, -dv, 1.0])
        n /= np.linalg.norm(n)
        return self.R_base @ n

    def surface_point(self, u: float, v: float) -> np.ndarray:
        """
        World point on the wall surface at wall coordinates (u, v).

        Args:
            u (float): coordinate along e_right.
            v (float): coordinate along e_up (equals world Y).

        Returns:
            np.ndarray: (3,) point.
        """
        w = float(self._depth(np.array(u - self.u0), np.array(v - self.v0)))
        return self.R_base @ np.array([u, v, w])

    def wall_angle_deg(self, p: np.ndarray) -> float:
        """
        Wall angle at a point with the file convention (negative = overhang).

        Args:
            p (np.ndarray): (3,) world point.

        Returns:
            float: degrees.
        """
        return math.degrees(math.asin(float(np.clip(self.normal_at(p)[1], -1, 1))))

    def to_wall(self, p: np.ndarray) -> np.ndarray:
        """
        World point to wall coordinates (u, v, w).

        Args:
            p (np.ndarray): (..., 3) points.

        Returns:
            np.ndarray: (..., 3) wall coordinates.
        """
        return p @ self.R_base

    def smear_hold(self, u: float, v: float, grid: float) -> Hold:
        """
        Create a smear spot (pseudo-hold on the bare wall) snapped to a grid.

        Args:
            u (float): wall u coordinate.
            v (float): wall v coordinate (height).
            grid (float): grid spacing in meters.

        Returns:
            Hold: the smear spot (is_smear=True).
        """
        u = round(u / grid) * grid
        v = round(v / grid) * grid
        p = self.surface_point(u, v)
        n = self.normal_at(p)
        hid = f"smear({u:+.2f},{v:.2f})"
        return Hold(
            id=hid, short=f"s{u:+.2f},{v - self.floor_y:.2f}", position=p + 0.005 * n, wall_normal=n, facing=n,
            incut_deg=0.0, edge_depth_m=0.0, two_hands=False, protrusion_m=0.0, footprint_m=(0.0, 0.0),
            wall_angle_deg=self.wall_angle_deg(p), height_m=float(p[1] - self.floor_y), color=(0.6, 0.6, 0.6),
            is_route=False, is_smear=True,
        )


# ---------------------------------------------------------------------------
# Contact models
# ---------------------------------------------------------------------------


@dataclass
class ContactSpec:
    """
    A loaded contact between a limb and a hold.

    Attributes:
        limb: "LH", "RH", "LF" or "RF".
        kind: "hand", "toe", "heel" or "smear".
        hold_id: hold id.
        target: (3,) world point the limb point must touch.
        axis: (3,) unit axis of the force cone (force on the climber).
        half_angle: cone half-angle (rad).
        capacity: max force magnitude (N) before the safety factor.
    """

    limb: str
    kind: str
    hold_id: str
    target: np.ndarray
    axis: np.ndarray
    half_angle: float
    capacity: float

    @property
    def cos_a(self) -> float:
        """
        Cosine of the cone half-angle.

        Returns:
            float: cos(half_angle).
        """
        return math.cos(self.half_angle)


def _rotate_toward(v: np.ndarray, toward: np.ndarray, deg: float) -> np.ndarray:
    """
    Rotate unit vector v toward another direction by an angle.

    Args:
        v (np.ndarray): unit vector.
        toward (np.ndarray): direction to rotate toward.
        deg (float): angle in degrees.

    Returns:
        np.ndarray: rotated unit vector.
    """
    t = toward - (toward @ v) * v
    if np.linalg.norm(t) < 1e-9:
        return v
    t /= np.linalg.norm(t)
    a = math.radians(deg)
    return math.cos(a) * v + math.sin(a) * t


def hand_cone(hold: Hold, cp: ContactParams) -> tuple[float, float]:
    """
    Cone half-angle and capacity factor of a hand on a hold.

    half_angle = atan(mu_hand) + incut_gain * max(incut, 0) - sloper_gain * max(-incut, 0)
    capacity factor = clip((edge_depth / depth_ref) ** depth_exponent, min, max)
                      * (1 + incut_capacity_gain * clip(incut, -60, 30))

    Args:
        hold (Hold): the hold.
        cp (ContactParams): contact parameters.

    Returns:
        tuple[float, float]: (half-angle in degrees, capacity factor vs. the 20 mm edge).
    """
    inc = hold.incut_deg
    ang = math.degrees(math.atan(cp.mu_hand)) + cp.incut_gain * max(inc, 0.0) - cp.sloper_gain * max(-inc, 0.0)
    ang = float(np.clip(ang, cp.cone_min_deg, cp.cone_max_deg))
    depth = float(np.clip((max(hold.edge_depth_m, 1e-4) / cp.depth_ref_m) ** cp.depth_exponent,
                          cp.depth_factor_min, cp.depth_factor_max))
    incut_f = 1.0 + cp.incut_capacity_gain * float(np.clip(inc, -60.0, 30.0))
    return ang, depth * incut_f


def contact_spec(limb: str, kind: str, hold: Hold, target: np.ndarray, cap: Capacities, cp: ContactParams,
                 wall: WallModel) -> ContactSpec:
    """
    Build the force cone and capacity of one contact.

    Args:
        limb (str): limb name.
        kind (str): "hand", "toe", "heel" or "smear".
        hold (Hold): the hold or smear spot.
        target (np.ndarray): (3,) contact point (hold position plus any match offset).
        cap (Capacities): climber strength limits.
        cp (ContactParams): contact parameters.
        wall (WallModel): wall surface (for smear normals and heel tilt).

    Returns:
        ContactSpec: the contact.
    """
    if kind == "hand":
        ang, factor = hand_cone(hold, cp)
        return ContactSpec(limb, kind, hold.id, target, hold.facing.copy(), math.radians(ang),
                           cap.hand_force_20mm * factor)
    if kind == "smear":
        n = wall.normal_at(target)
        return ContactSpec(limb, kind, hold.id, target, n, math.atan(cp.mu_smear),
                           cap.foot_force * cp.smear_capacity_frac)
    inc = hold.incut_deg
    if kind == "toe":
        ang = math.degrees(math.atan(cp.mu_toe)) + cp.incut_gain * max(inc, 0.0) - cp.sloper_gain * max(-inc, 0.0)
        ang = float(np.clip(ang, cp.cone_min_deg, cp.cone_max_deg))
        depth = float(np.clip(max(hold.edge_depth_m, 1e-4) / cp.foot_depth_ref_m,
                              cp.foot_depth_factor_min, cp.foot_depth_factor_max))
        return ContactSpec(limb, kind, hold.id, target, hold.facing.copy(), math.radians(ang),
                           cap.foot_force * depth)
    if kind == "heel":
        axis = _rotate_toward(hold.facing, -hold.wall_normal, cp.heel_axis_tilt_deg)
        return ContactSpec(limb, kind, hold.id, target, axis, math.radians(cp.heel_cone_deg),
                           cap.foot_force * cp.heel_capacity_frac)
    raise ValueError(f"unknown contact kind {kind}")
