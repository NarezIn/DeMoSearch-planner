"""
Wall geometry and contact models.

WallModel fits a smooth surface through the holds' wall points and normals
(the route file has no wall mesh), gives a signed distance used to keep the
body in front of the wall, and creates smear spots on the bare wall. When the
holds sit on clearly different wall faces (the two sides of an arete, or a
corner), each face gets its own surface and the faces are joined.

contact_spec turns a hold's features into the force cone and force capacity
of a hand, toe, heel or smear contact on it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from planner.body import Capacities
from planner.config import ContactParams, WallParams
from planner.schema import Hold


def _wall_frame(normals: np.ndarray) -> np.ndarray:
    """
    Wall-aligned frame from wall normals.

    e_out = horizontal part of the mean normal (toward the climber), e_up = +Y,
    e_right = e_up x e_out (the climber's right when facing the wall).

    Args:
        normals (np.ndarray): (n, 3) unit wall normals.

    Returns:
        np.ndarray: (3, 3) matrix with columns e_right, e_up, e_out.
    """
    mean = normals.mean(axis=0)
    horiz = np.array([mean[0], 0.0, mean[2]])
    if np.linalg.norm(horiz) < 1e-3:
        horiz = np.array([0.0, 0.0, 1.0])
    e_out = horiz / np.linalg.norm(horiz)
    e_up = np.array([0.0, 1.0, 0.0])
    return np.column_stack([np.cross(e_up, e_out), e_up, e_out])


def split_faces(holds: list[Hold], split_deg: float) -> list[list[Hold]]:
    """
    Group holds by wall face, from the compass direction of their wall normals.

    The horizontal directions are sorted around the circle; the largest gap is
    the side no hold faces, and every other gap wider than split_deg separates
    two faces. Holds on a roof (almost vertical normal) have no reliable
    direction and join the face whose mean normal is closest to theirs.

    Args:
        holds (list[Hold]): route holds.
        split_deg (float): smallest direction gap (degrees) that separates faces.

    Returns:
        list[list[Hold]]: one list per face (a single list when the wall has one face).
    """
    known, roof = [], []
    for h in holds:
        n = h.wall_normal
        if math.hypot(n[0], n[2]) > 0.2:
            known.append((math.degrees(math.atan2(n[0], n[2])) % 360.0, h))
        else:
            roof.append(h)
    if len(known) < 2:
        return [list(holds)]
    known.sort(key=lambda t: t[0])
    angles = [a for a, _ in known]
    gaps = [angles[i + 1] - angles[i] for i in range(len(angles) - 1)] + [angles[0] + 360.0 - angles[-1]]
    start = (int(np.argmax(gaps)) + 1) % len(known)  # first hold after the widest gap
    ordered = known[start:] + known[:start]
    groups: list[list[Hold]] = [[ordered[0][1]]]
    for (a0, _), (a1, h) in zip(ordered, ordered[1:]):
        if (a1 - a0) % 360.0 > split_deg:
            groups.append([])
        groups[-1].append(h)
    if len(groups) == 1:
        return [list(holds)]
    means = [np.mean([g.wall_normal for g in group], axis=0) for group in groups]
    for h in roof:
        groups[int(np.argmax([float(m @ h.wall_normal) for m in means]))].append(h)
    order = {h.id: i for i, h in enumerate(holds)}
    return [sorted(group, key=lambda h: order[h.id]) for group in groups]


class _Face:
    """
    One smooth wall face: depth w = d(u, v) in its own wall-aligned frame.

    Frame: see _wall_frame. u = p.e_right, v = p.e_up, w = p.e_out. The depth d
    is a quadratic in (u, v), fitted by least squares to each hold's wall point
    (position - 0.5 * protrusion * normal) and to the slope implied by its
    wall normal, so overhangs that steepen with height are captured.
    """

    def __init__(self, holds: list[Hold], fit_quadratic: bool = True):
        """
        Fit the face surface.

        Args:
            holds (list[Hold]): holds on this face (positions, normals, protrusions).
            fit_quadratic (bool): allow curvature (with at least 4 holds); False fits a plane.

        Returns:
            None
        """
        normals = np.array([h.wall_normal for h in holds])
        self.R_base = _wall_frame(normals)
        self.e_right, self.e_up, self.e_out = self.R_base[:, 0], self.R_base[:, 1], self.R_base[:, 2]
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


class WallModel:
    """
    The wall surface the planner climbs on: one face, or several joined faces.

    Holds whose wall normals point in clearly different horizontal directions
    (WallParams.face_split_deg) are split into faces (split_faces), and each
    face gets its own fitted surface (_Face). Faces that stick out toward the
    climber (an arete or prow) are joined by a smooth maximum of their signed
    distances: a point is in front of the wall if it is in front of any face.
    Faces that form an inside corner are joined by a smooth minimum.

    The global frame (e_right, e_up, e_out, R_base) comes from the mean normal
    of all holds; it orients the body and places smear spots. With one face
    everything equals the single fitted surface.
    """

    def __init__(self, holds: list[Hold], floor_y: float, fit_quadratic: bool = True,
                 params: WallParams | None = None):
        """
        Fit the wall surface.

        Args:
            holds (list[Hold]): route holds (positions, normals, protrusions).
            floor_y (float): Y of the floor.
            fit_quadratic (bool): allow curved faces; False fits planes.
            params (WallParams | None): face splitting settings (defaults if None).

        Returns:
            None
        """
        params = params or WallParams()
        self.floor_y = floor_y
        self.blend_m = params.face_blend_m
        self.territory_m = params.face_territory_m
        self.fade_per_m = params.face_fade_per_m
        groups = split_faces(holds, params.face_split_deg)
        if len(groups) == 1:
            self.faces = [_Face(holds, fit_quadratic)]
        else:
            self.faces = [_Face(g, fit_quadratic and len(g) >= params.face_quadratic_min_holds) for g in groups]
        self.face_hold_ids = [[h.id for h in g] for g in groups]
        self.R_base = _wall_frame(np.array([h.wall_normal for h in holds]))
        self.e_right, self.e_up, self.e_out = self.R_base[:, 0], self.R_base[:, 1], self.R_base[:, 2]
        # Each face's holds in global (u, v): the face is trusted near them.
        self.face_uv = [np.array([h.position - 0.5 * h.protrusion_m * h.wall_normal for h in g])
                        @ self.R_base[:, :2] for g in groups]
        self.convex = self._faces_stick_out(groups)
        base = np.array([h.position - 0.5 * h.protrusion_m * h.wall_normal for h in holds])
        uvw = base @ self.R_base
        if len(self.faces) == 1:
            self.fit_residual_m = self.faces[0].fit_residual_m
        else:
            self.fit_residual_m = float(np.abs(self.gap(base)).max())
        self.u_range = (float(uvw[:, 0].min()), float(uvw[:, 0].max()))
        self.v_range = (float(uvw[:, 1].min()), float(uvw[:, 1].max()))

    def _faces_stick_out(self, groups: list[list[Hold]]) -> bool:
        """
        Whether the faces meet like an arete (True) or an inside corner (False).

        On an arete each face's holds lie behind the other faces' surfaces
        (extended past their holds); in a corner they lie in front of them.

        Args:
            groups (list[list[Hold]]): holds of each face.

        Returns:
            bool: True for an arete or prow (also for a single face).
        """
        if len(self.faces) < 2:
            return True
        votes = []
        for i, group in enumerate(groups):
            base = np.array([h.position - 0.5 * h.protrusion_m * h.wall_normal for h in group])
            for j, face in enumerate(self.faces):
                if i != j:
                    votes.append(float(np.median(face.gap(base))) < 0.0)
        return sum(votes) * 2 >= len(votes)

    @property
    def n_faces(self) -> int:
        """
        Number of fitted wall faces.

        Returns:
            int: 1 for an ordinary wall.
        """
        return len(self.faces)

    # -- surface --------------------------------------------------------------

    def gap_and_grad(self, P: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Signed distance from the wall (+ = in front) and its gradient for many points.

        With several faces: t * log(sum exp(g_i / t)) over the faces' distances
        g_i for an arete (smooth maximum, t = face_blend_m), and minus that of
        -g_i for a corner (smooth minimum). Away from its holds a face fades out:
        g_i is lowered (arete) or raised (corner) by
        face_fade_per_m * max(0, d_i - face_territory_m)^2, where d_i is the
        distance along the wall to the face's nearest hold.

        Args:
            P (np.ndarray): (n, 3) world points.

        Returns:
            tuple[np.ndarray, np.ndarray]: (n,) distances in meters and (n, 3) gradients.
        """
        if len(self.faces) == 1:
            return self.faces[0].gap_and_grad(P)
        P = np.atleast_2d(P)
        sign = 1.0 if self.convex else -1.0
        uv = P @ self.R_base[:, :2]
        gs, grads = [], []
        for face, centers in zip(self.faces, self.face_uv):
            g_i, grad_i = face.gap_and_grad(P)
            diff = uv[:, None, :] - centers[None, :, :]  # (n, holds, 2)
            dist = np.linalg.norm(diff, axis=2)
            k = dist.argmin(axis=1)
            d = dist[np.arange(len(P)), k]
            excess = np.maximum(0.0, d - self.territory_m)
            d_uv = diff[np.arange(len(P)), k] / np.maximum(d, 1e-9)[:, None]
            d_world = d_uv @ self.R_base[:, :2].T
            gs.append(g_i - sign * self.fade_per_m * excess ** 2)
            grads.append(grad_i - sign * (2.0 * self.fade_per_m * excess)[:, None] * d_world)
        g = np.stack(gs)  # (faces, n)
        grads = np.stack(grads)  # (faces, n, 3)
        z = sign * g / self.blend_m
        zmax = z.max(axis=0)
        e = np.exp(z - zmax)
        total = e.sum(axis=0)
        gap = sign * self.blend_m * (zmax + np.log(total))
        weights = e / total
        return gap, np.einsum("fn,fnd->nd", weights, grads)

    def gap(self, P: np.ndarray) -> np.ndarray:
        """
        Signed distance of points from the wall (+ = in front).

        Args:
            P (np.ndarray): (n, 3) world points.

        Returns:
            np.ndarray: (n,) distances in meters.
        """
        return self.gap_and_grad(P)[0]

    def normal_at(self, p: np.ndarray) -> np.ndarray:
        """
        Unit wall normal (toward the climber) near a point.

        Args:
            p (np.ndarray): (3,) world point.

        Returns:
            np.ndarray: (3,) unit normal.
        """
        if len(self.faces) == 1:
            return self.faces[0].normal_at(p)
        g = self.gap_and_grad(np.asarray(p, float)[None])[1][0]
        return g / np.linalg.norm(g)

    def depth_at(self, u: np.ndarray, v: np.ndarray) -> np.ndarray:
        """
        Depth w of the wall surface at global wall coordinates (u, v).

        Args:
            u (np.ndarray): coordinates along e_right.
            v (np.ndarray): coordinates along e_up (world Y).

        Returns:
            np.ndarray: w (along e_out) of the surface, same shape as u.
        """
        u, v = np.broadcast_arrays(np.asarray(u, float), np.asarray(v, float))
        if len(self.faces) == 1:
            face = self.faces[0]
            return face._depth(u - face.u0, v - face.v0)
        uu, vv = u.ravel(), v.ravel()
        lo, hi = np.full(uu.shape, -10.0), np.full(uu.shape, 10.0)
        for _ in range(48):  # bisection on the signed distance along e_out
            mid = 0.5 * (lo + hi)
            pts = np.stack([uu, vv, mid], axis=1) @ self.R_base.T
            front = self.gap(pts) > 0.0
            hi = np.where(front, mid, hi)
            lo = np.where(front, lo, mid)
        return (0.5 * (lo + hi)).reshape(u.shape)

    def surface_point(self, u: float, v: float) -> np.ndarray:
        """
        World point on the wall surface at global wall coordinates (u, v).

        Args:
            u (float): coordinate along e_right.
            v (float): coordinate along e_up (equals world Y).

        Returns:
            np.ndarray: (3,) point.
        """
        if len(self.faces) == 1:
            return self.faces[0].surface_point(u, v)
        w = float(self.depth_at(np.array(u), np.array(v)))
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
        World point to global wall coordinates (u, v, w).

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
