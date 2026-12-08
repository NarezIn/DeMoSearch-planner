"""
Static pose optimization: find the least-effort body pose and contact forces
that hold a given set of contacts.

Decision variables are the 33 configuration values q and one 3D force per
loaded contact (in body-weight units). SLSQP minimizes

  pose_cost = w_joint  * sum_dof (torque / max_torque)^2
            + w_finger * sum_hands (force / hold capacity)^2
            + w_foot   * sum_feet  (force / capacity)^2
            + w_slip   * sum_contacts |f|/W * ((1 - cos(angle to cone axis)) / (1 - cos(half-angle)))^2
            + w_awk    * sum_dof (depth into the last awk_zone_frac of the joint range)^2
            + w_bent_arm * sum_hands on holds (elbow bend / bent_arm_ref_deg)^2   (rest poses only:
                                                                               no limb reaching)

subject to: limb points on their targets, static equilibrium of the whole
body (net force and moment zero, gravity on every segment COM), forces inside
their friction cones, body points in front of the wall, joint limits.
The optimizer also sees a steep penalty on ratios above the safety limit and
a tiny pull toward the warm start; neither is part of the reported cost.

A pose is infeasible if a constraint is violated after optimizing or any
torque or force ratio exceeds the safety limit.
"""

from __future__ import annotations

import math
import warnings
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import minimize

from planner.body import HANDS, Kin, Skeleton
from planner.config import PlannerConfig
from planner.wall import ContactSpec, WallModel

EPS_F = 1e-3  # smoothing of |f| (body-weight units)


@dataclass
class PoseResult:
    """
    Outcome of one pose optimization.

    Attributes:
        feasible: True if every constraint and ratio limit holds.
        reason: why it is infeasible ("" if feasible).
        q: (n_dof,) optimized configuration.
        contacts: loaded contacts.
        reach: limb -> target for unloaded reaching limbs.
        forces: limb -> (3,) contact force on the climber (N).
        cost: pose_cost as defined in the module docstring.
        terms: each cost term separately (already weighted).
        torque_ratios: (n_dof,) |torque| / max torque (0 for root DOFs).
        contact_ratios: limb -> |force| / capacity.
        max_joint: (DOF name, ratio) of the most loaded DOF.
        max_contact: (limb, ratio) of the most loaded contact.
        com: (3,) center of mass.
        torso: (3,) torso center.
        residuals: constraint residuals after optimizing.
        n_iter: optimizer iterations.
        out_of_reach: True if the IK reach check failed (no physics was run).
    """

    feasible: bool
    reason: str
    q: np.ndarray
    contacts: list[ContactSpec]
    reach: dict[str, np.ndarray]
    forces: dict[str, np.ndarray] = field(default_factory=dict)
    cost: float = math.inf
    terms: dict[str, float] = field(default_factory=dict)
    torque_ratios: np.ndarray | None = None
    contact_ratios: dict[str, float] = field(default_factory=dict)
    max_joint: tuple[str, float] = ("", 0.0)
    max_contact: tuple[str, float] = ("", 0.0)
    com: np.ndarray | None = None
    torso: np.ndarray | None = None
    residuals: dict[str, float] = field(default_factory=dict)
    n_iter: int = 0
    out_of_reach: bool = False


class _Problem:
    """Objective, constraints and their gradients for one contact set (with caching)."""

    def __init__(self, sk: Skeleton, wall: WallModel, cfg: PlannerConfig, contacts: list[ContactSpec],
                 reach: dict[str, tuple[np.ndarray, str]], q_ref: np.ndarray):
        """
        Set up index arrays and constants.

        Args:
            sk (Skeleton): body.
            wall (WallModel): wall surface.
            cfg (PlannerConfig): config.
            contacts (list[ContactSpec]): loaded contacts.
            reach (dict[str, tuple[np.ndarray, str]]): reaching limb -> (target, contact kind), no force.
            q_ref (np.ndarray): warm-start pose for the regularizer.

        Returns:
            None
        """
        self.sk, self.wall, self.cfg = sk, wall, cfg
        self.cc = cfg.costs
        self.contacts = contacts
        self.nc = len(contacts)
        self.W = sk.weight_n
        self.c_pt = np.array([contact_point(sk, c.limb, c.kind) for c in contacts], int)
        self.c_axis = np.array([c.axis for c in contacts]).reshape(-1, 3)
        self.c_cos = np.array([c.cos_a for c in contacts])
        self.c_cap = np.array([c.capacity for c in contacts])
        self.c_is_hand = np.array([c.limb in HANDS for c in contacts], bool)
        self.c_w = np.where(self.c_is_hand, self.cc.w_finger, self.cc.w_foot)
        self.c_target = np.array([c.target for c in contacts]).reshape(-1, 3)
        self.reach_limbs = list(reach)
        self.r_pt = np.array([contact_point(sk, l, reach[l][1]) for l in reach], int)
        self.r_target = np.array([reach[l][0] for l in reach]).reshape(-1, 3)
        busy = {c.limb for c in contacts} | set(reach)
        keep = [i for i, k in enumerate(sk.margin_idx) if sk.point_limb[k] not in busy]
        self.w_pt = sk.margin_idx[keep]
        self.w_margin = sk.margins[keep]
        self.pos_pt = np.concatenate([self.c_pt, self.r_pt]).astype(int)
        self.pos_target = np.concatenate([self.c_target, self.r_target])
        # Heel hooks: heel at least heel_min_above_hip_m above (negative: below) that leg's hip.
        heels = [c.limb for c in contacts if c.kind == "heel"] + [l for l in reach if reach[l][1] == "heel"]
        self.heel_pt = np.array([sk.heel_point[l] for l in heels], int)
        self.hip_pt = np.array([sk.limb_root_point[l] for l in heels], int)
        self.heel_min = cfg.search.heel_min_above_hip_m
        self.jac_pt = np.unique(np.concatenate([self.pos_pt, self.w_pt, self.hip_pt]).astype(int))
        self.jrow = {int(k): i for i, k in enumerate(self.jac_pt)}
        self.w_rows = np.array([self.jrow[int(k)] for k in self.w_pt], int)
        self.nq = sk.n_dof
        self.nx = self.nq + 3 * self.nc
        self.q_ref = q_ref.copy()
        span = sk.hi - sk.lo
        self.span = np.where(np.isfinite(span), span, 1.0)
        self.sl = self.cc.safety_limit - 0.01
        # Elbows of the gripping hands; their bend is penalized only when no limb reaches.
        rest = not reach
        self.elbow_idx = np.array([sk.didx(f"{c.limb[0].lower()}_elbow") for c in contacts
                                   if rest and c.limb in HANDS], int)
        self.bent_scale = 1.0 / math.radians(self.cc.bent_arm_ref_deg)
        self._x = None
        self._cache: dict = {}

    def split(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Split the variable vector into q and scaled forces.

        Args:
            x (np.ndarray): (nx,) variables.

        Returns:
            tuple[np.ndarray, np.ndarray]: q (n_dof,) and forces (nc, 3) in body weights.
        """
        return x[: self.nq], x[self.nq:].reshape(self.nc, 3)

    def evaluate(self, x: np.ndarray) -> dict:
        """
        Compute (and cache) everything needed for objective and constraints.

        Args:
            x (np.ndarray): (nx,) variables.

        Returns:
            dict: kinematics, forces, generalized forces, Jacobians and the Hessian.
        """
        if self._x is not None and np.array_equal(x, self._x):
            return self._cache
        sk = self.sk
        q, f = self.split(x)
        kin = sk.fk(q)
        F = sk.F_gravity.copy()
        if self.nc:
            np.add.at(F, self.c_pt, self.W * f)
        Q = sk.generalized_forces(kin, F)
        H = sk.generalized_force_hessian(kin, F)
        J = sk.point_jacobian(kin, self.jac_pt)
        self._x = x.copy()
        self._cache = dict(q=q, f=f, kin=kin, F=F, Q=Q, H=H, J=J)
        return self._cache

    def _jac_of(self, ev: dict, pt: int) -> np.ndarray:
        """
        Jacobian of one point from the cached batch.

        Args:
            ev (dict): cached evaluation.
            pt (int): point index.

        Returns:
            np.ndarray: (3, n_dof) Jacobian.
        """
        return ev["J"][self.jrow[int(pt)]]

    def terms(self, x: np.ndarray, with_grad: bool = True) -> tuple[dict[str, float], np.ndarray | None, dict]:
        """
        Cost terms and the gradient of the optimizer objective.

        Args:
            x (np.ndarray): variables.
            with_grad (bool): also compute the gradient.

        Returns:
            tuple[dict[str, float], np.ndarray | None, dict]: weighted terms, gradient
            of their sum plus optimizer-only penalties, and ratio details.
        """
        sk, cc = self.sk, self.cc
        ev = self.evaluate(x)
        q, f, Q, H = ev["q"], ev["f"], ev["Q"], ev["H"]
        grad = np.zeros(self.nx) if with_grad else None
        act = sk.act_idx
        tau = -Q[act]
        tmax = np.where(tau >= 0, sk.tau_pos[act], sk.tau_neg[act])
        r = np.abs(tau) / tmax
        joint = cc.w_joint * float((r * r).sum())
        over_t = np.maximum(r - self.sl, 0.0)
        pen = cc.overload_penalty * float((over_t * over_t).sum())
        # d/dtau of joint + overload penalty, then dtau/dQ = -1
        dtau = 2 * cc.w_joint * tau / (tmax * tmax) + 2 * cc.overload_penalty * over_t * np.sign(tau) / tmax
        gQ = np.zeros(self.nq)
        gQ[act] = -dtau
        finger = foot = slip = 0.0
        c_ratio = np.zeros(self.nc)
        gf = np.zeros((self.nc, 3))
        if self.nc:
            n = np.sqrt((f * f).sum(axis=1) + EPS_F * EPS_F)
            k = self.W / self.c_cap
            c_ratio = k * n
            term = self.c_w * c_ratio * c_ratio
            finger = float(term[self.c_is_hand].sum())
            foot = float(term[~self.c_is_hand].sum())
            dn = f / n[:, None]
            gf = (2 * self.c_w * c_ratio * k)[:, None] * dn
            ov = np.maximum(c_ratio - self.sl, 0.0)
            pen += cc.overload_penalty * float((ov * ov).sum())
            gf += (2 * cc.overload_penalty * ov * k)[:, None] * dn
            fd = (f * self.c_axis).sum(axis=1)
            denom = 1.0 - self.c_cos
            s = (1.0 - fd / n) / denom
            slip = cc.w_slip * float((n * s * s).sum())
            dcos = self.c_axis / n[:, None] - (fd / n**3)[:, None] * f
            gf += cc.w_slip * ((s * s)[:, None] * dn - (2 * n * s / denom)[:, None] * dcos)
        lo, hi = sk.lo[3:], sk.hi[3:]
        th = q[3:]
        z = cc.awk_zone_frac
        t = (th - lo) / (hi - lo)
        zl = np.where(sk.awk_lo[3:], np.maximum(z - t, 0.0) / z, 0.0)
        zu = np.where(sk.awk_hi[3:], np.maximum(t - (1 - z), 0.0) / z, 0.0)
        awk = cc.w_awk * float((zl * zl + zu * zu).sum())
        bend = q[self.elbow_idx] * self.bent_scale
        bent_arm = cc.w_bent_arm * float(bend @ bend)
        dq_rot = q[3:] - self.q_ref[3:]
        reg = cc.w_regularize * float(dq_rot @ dq_rot)
        if with_grad:
            # joint torque part: dC/dq = H gQ ; dC/df_c = W * J_c gQ
            grad[: self.nq] += H @ gQ
            for i in range(self.nc):
                Jc = self._jac_of(ev, self.c_pt[i])
                grad[self.nq + 3 * i: self.nq + 3 * i + 3] += self.W * (Jc @ gQ) + gf[i]
            g_awk = cc.w_awk * (2 * zu - 2 * zl) / (z * (hi - lo))
            grad[3: self.nq] += g_awk + 2 * cc.w_regularize * dq_rot
            grad[self.elbow_idx] += 2 * cc.w_bent_arm * bend * self.bent_scale
        terms = dict(joint=joint, finger=finger, foot=foot, slip=slip, awk=awk, bent_arm=bent_arm)
        extra = dict(penalty=pen, reg=reg, tau_ratio=r, contact_ratio=c_ratio)
        return terms, grad, extra

    def objective(self, x: np.ndarray) -> tuple[float, np.ndarray]:
        """
        Optimizer objective (pose cost + penalties) and gradient.

        Args:
            x (np.ndarray): variables.

        Returns:
            tuple[float, np.ndarray]: value and gradient.
        """
        terms, grad, extra = self.terms(x)
        return sum(terms.values()) + extra["penalty"] + extra["reg"], grad

    def eq(self, x: np.ndarray) -> np.ndarray:
        """
        Equality constraints: limb points on targets, equilibrium (in body weights).

        Args:
            x (np.ndarray): variables.

        Returns:
            np.ndarray: residuals.
        """
        ev = self.evaluate(x)
        pos = (ev["kin"].P[self.pos_pt] - self.pos_target).ravel()
        return np.concatenate([pos, ev["Q"][:6] / self.W])

    def eq_jac(self, x: np.ndarray) -> np.ndarray:
        """
        Jacobian of the equality constraints.

        Args:
            x (np.ndarray): variables.

        Returns:
            np.ndarray: (n_eq, nx) matrix.
        """
        ev = self.evaluate(x)
        npos = len(self.pos_pt)
        Jm = np.zeros((3 * npos + 6, self.nx))
        for i, pt in enumerate(self.pos_pt):
            Jm[3 * i: 3 * i + 3, : self.nq] = self._jac_of(ev, pt)
        Jm[3 * npos:, : self.nq] = ev["H"][:6] / self.W
        for i in range(self.nc):
            Jc = self._jac_of(ev, self.c_pt[i])
            Jm[3 * npos:, self.nq + 3 * i: self.nq + 3 * i + 3] = Jc[:, :6].T
        return Jm

    def ineq(self, x: np.ndarray) -> np.ndarray:
        """
        Inequality constraints (>= 0): friction cones, wall clearance, heel-hook height.

        Args:
            x (np.ndarray): variables.

        Returns:
            np.ndarray: values, in that order.
        """
        ev = self.evaluate(x)
        f = ev["f"]
        n = np.sqrt((f * f).sum(axis=1) + EPS_F * EPS_F)
        cone = (f * self.c_axis).sum(axis=1) - self.c_cos * n
        P = ev["kin"].P
        gap = self.wall.gap(P[self.w_pt]) - self.w_margin
        heel = P[self.heel_pt, 1] - P[self.hip_pt, 1] - self.heel_min
        return np.concatenate([cone, gap, heel])

    def ineq_jac(self, x: np.ndarray) -> np.ndarray:
        """
        Jacobian of the inequality constraints.

        Args:
            x (np.ndarray): variables.

        Returns:
            np.ndarray: (n_ineq, nx) matrix.
        """
        ev = self.evaluate(x)
        f = ev["f"]
        nw = len(self.w_pt)
        Jm = np.zeros((self.nc + nw + len(self.heel_pt), self.nx))
        for i in range(self.nc):
            n = math.sqrt(float(f[i] @ f[i]) + EPS_F * EPS_F)
            Jm[i, self.nq + 3 * i: self.nq + 3 * i + 3] = self.c_axis[i] - self.c_cos[i] * f[i] / n
        if nw:
            _, gg = self.wall.gap_and_grad(ev["kin"].P[self.w_pt])
            Jw = ev["J"][self.w_rows]
            Jm[self.nc: self.nc + nw, : self.nq] = np.einsum("ki,kid->kd", gg, Jw)
        for i, (heel, hip) in enumerate(zip(self.heel_pt, self.hip_pt)):
            Jm[self.nc + nw + i, : self.nq] = self._jac_of(ev, heel)[1] - self._jac_of(ev, hip)[1]
        return Jm


def contact_point(sk: Skeleton, limb: str, kind: str) -> int:
    """
    Body point used by a contact of a given kind.

    Args:
        sk (Skeleton): body.
        limb (str): limb name.
        kind (str): "hand", "toe", "smear" or "heel".

    Returns:
        int: point index.
    """
    if kind == "heel":
        return sk.heel_point[limb]
    return sk.limb_point[limb]


class PoseOptimizer:
    """Runs IK plus SLSQP pose optimizations for one climber on one wall."""

    def __init__(self, sk: Skeleton, wall: WallModel, cfg: PlannerConfig):
        """
        Store the body, wall and config; align the body base frame with the wall.

        Args:
            sk (Skeleton): body.
            wall (WallModel): wall surface.
            cfg (PlannerConfig): config.

        Returns:
            None
        """
        self.sk, self.wall, self.cfg = sk, wall, cfg
        sk.R_base = wall.R_base
        self.n_solves = 0

    # -- initial guesses ----------------------------------------------------

    def guess_root(self, targets: dict[str, np.ndarray]) -> np.ndarray:
        """
        Rough mid-hip position from the contact targets.

        Args:
            targets (dict[str, np.ndarray]): limb -> target point.

        Returns:
            np.ndarray: (3,) root position.
        """
        s = self.sk.seg
        hands = [targets[l] for l in HANDS if l in targets]
        feet = [targets[l] for l in ("LF", "RF") if l in targets]
        out = self.wall.e_out
        if hands and feet:
            hm, fm = np.mean(hands, axis=0), np.mean(feet, axis=0)
            root = 0.45 * hm + 0.55 * fm
        elif hands:
            root = np.mean(hands, axis=0) - np.array([0, s.pelvis + s.thorax + 0.85 * s.arm_reach, 0])
        else:
            root = np.mean(feet, axis=0) + np.array([0, 0.8 * s.leg_reach, 0])
        # put the hips a comfortable distance in front of the wall
        gap = float(self.wall.gap(root[None])[0])
        return root + (0.25 - gap) * out

    def neutral_for(self, targets: dict[str, np.ndarray]) -> np.ndarray:
        """
        Neutral pose placed near the targets, leaning with the wall.

        Args:
            targets (dict[str, np.ndarray]): limb -> target point.

        Returns:
            np.ndarray: configuration.
        """
        root = self.guess_root(targets)
        q = self.sk.neutral_q(root)
        ang = self.wall.wall_angle_deg(root)
        q[self.sk.didx("root_pitch")] = math.radians(float(np.clip(-0.8 * ang, -10.0, 60.0)))
        return q

    # -- inverse kinematics -----------------------------------------------

    def ik(self, q0: np.ndarray, targets: list[tuple[int, np.ndarray]], skip_limbs: set[str],
           iters: int | None = None) -> tuple[np.ndarray, float]:
        """
        Damped least-squares IK: put points on targets, keep the body off the wall.

        Args:
            q0 (np.ndarray): start configuration.
            targets (list[tuple[int, np.ndarray]]): (point index, target) pairs.
            skip_limbs (set[str]): limbs whose end points are exempt from wall checks.
            iters (int | None): max iterations (config default if None).

        Returns:
            tuple[np.ndarray, float]: configuration and largest remaining target error (m).
        """
        sk, sp = self.sk, self.cfg.statics
        iters = iters or sp.ik_iters
        q = sk.clamp(q0.copy())
        keep = [i for i, k in enumerate(sk.margin_idx) if sk.point_limb[k] not in skip_limbs]
        w_pt, w_m = sk.margin_idx[keep], sk.margins[keep]
        t_pt = np.array([t[0] for t in targets], int)
        t_x = np.array([t[1] for t in targets]).reshape(-1, 3)
        lam2 = sp.ik_damping ** 2
        err = math.inf
        for _ in range(iters):
            kin = sk.fk(q)
            r = (t_x - kin.P[t_pt]).ravel()
            err = float(np.abs(r).max()) if len(r) else 0.0
            gaps, ggrad = self.wall.gap_and_grad(kin.P[w_pt])
            viol = gaps < w_m
            if err < 0.5 * sp.ik_tol_m and not viol.any():
                break
            idx = np.concatenate([t_pt, w_pt[viol]])
            J = sk.point_jacobian(kin, idx)
            rows = [J[: len(t_pt)].reshape(-1, sk.n_dof)]
            res = [r]
            if viol.any():
                Jw = np.einsum("ki,kid->kd", ggrad[viol], J[len(t_pt):])
                rows.append(Jw)
                res.append(w_m[viol] - gaps[viol] + 0.005)
            Jm = np.vstack(rows)
            rv = np.concatenate(res)
            # free root translation helps a lot; weight angles and translation equally
            dq = Jm.T @ np.linalg.solve(Jm @ Jm.T + lam2 * np.eye(len(rv)), rv)
            step = max(np.abs(dq[3:]).max() / 0.3, np.abs(dq[:3]).max() / 0.1, 1.0)
            q = sk.clamp(q + dq / step)
        kin = sk.fk(q)
        if len(t_pt):
            err = float(np.linalg.norm(t_x - kin.P[t_pt], axis=1).max())
        return q, err

    # -- pose optimization -------------------------------------------------

    def solve(self, contacts: list[ContactSpec], reach: dict[str, tuple[np.ndarray, str]] | None = None,
              q0: np.ndarray | None = None) -> PoseResult:
        """
        Least-effort pose that holds the contacts (and touches reach targets).

        Args:
            contacts (list[ContactSpec]): loaded contacts.
            reach (dict[str, tuple[np.ndarray, str]] | None): limb -> (target, kind) touched without load.
            q0 (np.ndarray | None): warm start (e.g. the neighboring state's pose).

        Returns:
            PoseResult: the optimized pose (check .feasible).
        """
        reach = reach or {}
        sk = self.sk
        self.n_solves += 1
        targets = {c.limb: c.target for c in contacts}
        targets.update({l: t for l, (t, _) in reach.items()})
        ik_targets = [(contact_point(sk, c.limb, c.kind), c.target) for c in contacts]
        ik_targets += [(contact_point(sk, l, k), t) for l, (t, k) in reach.items()]
        busy = set(targets)
        free = {"LH", "RH", "LF", "RF"} - busy
        starts = []
        if q0 is not None:
            starts.append(sk.relax_limbs(q0, free))
        starts.append(sk.relax_limbs(self.neutral_for(targets), free))
        best: PoseResult | None = None
        best_ik: tuple[np.ndarray, float] | None = None
        tries = 0
        for start in starts:
            if tries > self.cfg.statics.retries:
                break
            q_ik, err = self.ik(start, ik_targets, busy)
            if best_ik is None or err < best_ik[1]:
                best_ik = (q_ik, err)
            if err > self.cfg.statics.ik_reach_tol_m:
                continue  # kinematically out of reach from this start
            tries += 1
            res = self._optimize(contacts, reach, q_ik)
            res.residuals["ik_error_m"] = err
            if best is None or (res.feasible and (not best.feasible or res.cost < best.cost)):
                best = res
            if res.feasible:
                break
        if best is None:
            # IK reach check failed from every start: skip the expensive physics.
            q_ik, err = best_ik
            best = PoseResult(feasible=False, reason=f"out of reach ({err * 100:.0f} cm short)", q=q_ik,
                              contacts=list(contacts), reach={l: t for l, (t, _) in reach.items()},
                              residuals=dict(ik_error_m=err))
            best.out_of_reach = True
        return best

    def _initial_forces(self, prob: _Problem, q: np.ndarray) -> np.ndarray:
        """
        Smallest contact forces that balance gravity in pose q (least squares).

        Args:
            prob (_Problem): problem.
            q (np.ndarray): configuration.

        Returns:
            np.ndarray: (nc, 3) forces in body weights.
        """
        if prob.nc == 0:
            return np.zeros((0, 3))
        sk = self.sk
        kin = sk.fk(q)
        Qg = sk.generalized_forces(kin, sk.F_gravity)
        J = sk.point_jacobian(kin, prob.c_pt)
        B = np.hstack([J[i][:, :6].T for i in range(prob.nc)])  # (6, 3nc)
        rhs = -Qg[:6] / prob.W
        f = B.T @ np.linalg.solve(B @ B.T + 1e-6 * np.eye(6), rhs)
        f = f.reshape(prob.nc, 3)
        # nudge each force toward its cone axis so the start is closer to feasible
        for i in range(prob.nc):
            mag = np.linalg.norm(f[i])
            f[i] = 0.5 * f[i] + 0.5 * mag * prob.c_axis[i]
        return f

    def _optimize(self, contacts: list[ContactSpec], reach: dict[str, tuple[np.ndarray, str]],
                  q_init: np.ndarray) -> PoseResult:
        """
        Run SLSQP from one starting pose and package the result.

        Args:
            contacts (list[ContactSpec]): loaded contacts.
            reach (dict[str, tuple[np.ndarray, str]]): reaching limbs -> (target, kind).
            q_init (np.ndarray): start configuration (after IK).

        Returns:
            PoseResult: the result.
        """
        sk, sp = self.sk, self.cfg.statics
        prob = _Problem(sk, self.wall, self.cfg, contacts, reach, q_init)
        f0 = self._initial_forces(prob, q_init)
        x0 = np.concatenate([q_init, f0.ravel()])
        fb = sp.force_bound_bw
        bounds = [(q_init[i] - 3.0, q_init[i] + 3.0) for i in range(3)]
        bounds += [(sk.lo[i], sk.hi[i]) for i in range(3, sk.n_dof)]
        bounds += [(-fb, fb)] * (3 * prob.nc)
        cons = [dict(type="eq", fun=prob.eq, jac=prob.eq_jac)]
        if prob.nc + len(prob.w_pt) + len(prob.heel_pt):
            cons.append(dict(type="ineq", fun=prob.ineq, jac=prob.ineq_jac))
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            out = minimize(prob.objective, x0, jac=True, method="SLSQP", bounds=bounds, constraints=cons,
                           options=dict(maxiter=sp.max_iter, ftol=sp.ftol))
        return self._package(prob, out.x, int(out.nit))

    def _package(self, prob: _Problem, x: np.ndarray, nit: int) -> PoseResult:
        """
        Evaluate the final pose, check feasibility and build a PoseResult.

        Args:
            prob (_Problem): problem.
            x (np.ndarray): final variables.
            nit (int): iterations used.

        Returns:
            PoseResult: result with costs, ratios and residuals.
        """
        sk, sp, cc = self.sk, self.cfg.statics, self.cfg.costs
        terms, _, extra = prob.terms(x, with_grad=False)
        q, f = prob.split(x)
        ev = prob.evaluate(x)
        kin: Kin = ev["kin"]
        pos_err = float(np.linalg.norm(kin.P[prob.pos_pt] - prob.pos_target, axis=1).max()) if len(prob.pos_pt) else 0.0
        Q = ev["Q"]
        eq_f = float(np.linalg.norm(Q[:3])) / prob.W
        eq_m = float(np.abs(Q[3:6]).max()) / prob.W
        ineq = prob.ineq(x)
        nw = len(prob.w_pt)
        cone_v = float(-ineq[: prob.nc].min()) if prob.nc else 0.0
        wall_v = float(-ineq[prob.nc: prob.nc + nw].min()) if nw else 0.0
        heel_v = float(-ineq[prob.nc + nw:].min()) if len(prob.heel_pt) else 0.0
        tr = np.zeros(sk.n_dof)
        tr[sk.act_idx] = extra["tau_ratio"]
        cr = {c.limb: float(extra["contact_ratio"][i]) for i, c in enumerate(prob.contacts)}
        jmax = int(np.argmax(tr))
        cmax = max(cr.items(), key=lambda kv: kv[1]) if cr else ("", 0.0)
        limit = cc.safety_limit + cc.ratio_tolerance
        reasons = []
        if pos_err > sp.contact_tol_m:
            reasons.append(f"limb off target by {pos_err * 100:.1f} cm")
        if eq_f > sp.equilibrium_tol or eq_m > sp.equilibrium_tol:
            reasons.append(f"no equilibrium (force {eq_f:.3f} BW, moment {eq_m:.3f} BW*m)")
        if cone_v > sp.cone_tol:
            reasons.append("contact force outside friction cone")
        if wall_v > sp.wall_tol_m:
            reasons.append(f"body {wall_v * 100:.1f} cm inside wall")
        if heel_v > sp.wall_tol_m:
            reasons.append(f"heel hook {heel_v * 100:.0f} cm too far below the hip")
        if tr[jmax] > limit:
            reasons.append(f"{sk.dof_names[jmax]} torque at {tr[jmax] * 100:.0f}% of max")
        if cmax[1] > limit:
            reasons.append(f"{cmax[0]} force at {cmax[1] * 100:.0f}% of hold capacity")
        forces = {c.limb: prob.W * f[i] for i, c in enumerate(prob.contacts)}
        return PoseResult(
            feasible=not reasons,
            reason="; ".join(reasons),
            q=q.copy(),
            contacts=list(prob.contacts),
            reach={l: prob.r_target[i] for i, l in enumerate(prob.reach_limbs)},
            forces=forces,
            cost=float(sum(terms.values())),
            terms=terms,
            torque_ratios=tr,
            contact_ratios=cr,
            max_joint=(sk.dof_names[jmax], float(tr[jmax])),
            max_contact=(cmax[0], float(cmax[1])),
            com=sk.com(kin),
            torso=sk.torso_center(kin),
            residuals=dict(pos_m=pos_err, eq_force=eq_f, eq_moment=eq_m, cone=cone_v, wall_m=wall_v,
                           heel_m=heel_v),
            n_iter=nit,
        )
