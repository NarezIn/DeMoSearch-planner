"""
A differentiable stand-in for the climbing physics, for the gradient solvers
(sgd, adam, auglag on continuous actions; pgd on discrete ones). EXPERIMENTAL.

Why: snapping a target point to a hold makes the true cost piecewise constant
in the action, so its gradient is zero almost everywhere. The surrogate keeps
the same action meaning but replaces every discrete step with a smooth one, and
the nested pose optimization with a few geometric terms. It is only used to
choose actions: every executed move is snapped and scored by the true physics
(ClimbCore), and the reported cost and feasibility come from there.

The gradient solvers optimize unbounded values a; the target offset used (in
the surrogate and when the move is executed) is tanh of the last two values,
which keeps it inside [-1, 1] smoothly (clamping would make the gradient zero
outside it). The choice scores need no bound: the highest one wins.

The surrogate tracks each limb's point P (wall plane) and how much each foot is
on the wall, on in [0, 1] (hands always 1).

What it includes, per planned move (continuous actions):
  * soft choice: w = softmax(scores / limb_temperature) over the 7 choices of the
    action (LH, RH, LF, RF to a target; LF_off, RF_off; cut_feet), with
    env.off_choice_offset subtracted from the three off scores as in ClimbCore.snap_action
  * soft snapping: for each limb l, its target x_l = current point + box_l * tanh(a7, a8),
    with box_l the limb's target box at the current position (ClimbCore.target_box, used
    for every planned move);
    q_lj = softmax_j(-|x_l - hold_j|^2 / snap_temperature^2) over the holds that limb may
    use (the exact allowed set of the current position for the first move, double-dyno
    holds included for the hands; every hand-usable / foot-usable hold after that); the
    limb moves to sum_j q_lj hold_j and a foot that moves is on the wall afterwards
  * hold quality: w_hold * (half body weight / hold capacity)^2, the same capacity the
    physics uses (hand cone for hands, toe for feet)
  * wall angle: w_angle * overhang of the target hold (0 vertical, 1 horizontal roof)
  * snapping distance (penalty; a constraint in auglag): w_snap * (max(0, d - r) / r)^2
    with d the expected distance to the soft hold and r the snap radius, plus
    w_snap * (probability mass on holds not allowed here). Since 2026-12-22 a hand in
    the real snapping takes the nearest allowed hold at any distance; the surrogate
    keeps the radius term for hands too (a stand-in: it still pulls the aim onto a hold)
  * an "off" choice not allowed here (first move: A*'s move generator; later moves: that
    foot already off): w_snap (penalty; a constraint in auglag)
  * reach limits (penalty; constraints in auglag), squared and smooth: hands at most
    A*'s hand span apart, each hand-foot pair at most A*'s body reach apart (only for a
    foot on the wall: taking a foot off is what lets a hand reach further), toes on the
    wall at least 0.15 m below the lower hand, a limb at most rules.max_downclimb_m lower
    than before
  * stance (instead of the pose optimization): w_stance * on_frac * ((mean hand height -
    mean height of the feet on the wall - 0.62 x body height) / (0.25 x body height))^2
  * hanging: w_feet_off per foot off the wall after the move
  * no-op: w_noop * exp(-|move|^2 / 0.1^2), for "moving" a limb onto its own point
  * base_move_cost, and every term above is weighted by the soft choice
  * the cost of each move is multiplied by the probability that the goal is not yet
    reached (both hands within goal_sigma of the top hold)
  * terminal: A*'s informed estimate made smooth: typical_move_cost * ((1 + feet per
    hand) * softplus(top height - higher hand) / rise per move + sum over hands of
    (1 - exp(-|hand - top|^2 / goal_sigma^2)))
Not included: forces, torques, friction cones, the body's joints, dynamic moves,
contact kinds (heel, smear) and the no-revisit rule.

pgd works on discrete actions instead: one choice among every (limb, hold) pair,
plus LF off, RF off and cut feet, per move, relaxed to a probability vector on the
simplex (the library's PGD projects onto it). The same terms are computed for each
option exactly (no soft snapping needed) and averaged with the probabilities.
"""

from __future__ import annotations

import numpy as np
import torch
import torch.nn.functional as F

from planner.body import LIMBS
from planner.solvers.config import EnvParams, SurrogateParams
from planner.solvers.env import N_CHOICES, ClimbCore, Snapshot
from planner.wall import contact_spec

OFF_CHOICES = ("LF_off", "RF_off", "cut_feet")
# Which foot each off choice takes off (columns LF, RF).
OFF_FEET = torch.tensor([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]])


class SurrogateWorldModel:
    """get_cost (and get_constraints for auglag) of the differentiable surrogate."""

    def __init__(self, core: ClimbCore, params: SurrogateParams, env_params: EnvParams, penalties: bool = True,
                 discrete: bool = False):
        """
        Precompute the route's hold geometry and quality as tensors.

        Args:
            core (ClimbCore): snapping and physics (for geometry and the allowed holds).
            params (SurrogateParams): surrogate weights and temperatures.
            env_params (EnvParams): snap radius and target scales (the action's meaning).
            penalties (bool): include snapping and reach as penalties (False for auglag, which
                gets them from get_constraints).
            discrete (bool): actions are choice probability vectors (pgd).

        Returns:
            None
        """
        m = core.model
        self.core, self.p, self.ep = core, params, env_params
        self.penalties, self.discrete = penalties, discrete
        self.hold_ids = [h for h in m.route.holds]
        self.index = {h: i for i, h in enumerate(self.hold_ids)}
        uv = np.array([core.hold_uv(h) for h in self.hold_ids])
        self.hold_uv = torch.tensor(uv, dtype=torch.float32)
        hand_ok = np.array([h in set(m.hand_ids) for h in self.hold_ids], float)
        foot_ok = np.array([h in set(m.foot_ids) for h in self.hold_ids], float)
        self.static_mask = torch.tensor(np.stack([hand_ok, hand_ok, foot_ok, foot_ok]), dtype=torch.float32)  # (4, J)
        half_w = 0.5 * m.sk.weight_n
        dummy = np.zeros(3)
        bad_hand, bad_foot, over = [], [], []
        for h in self.hold_ids:
            hold = m.holds[h]
            ch = contact_spec("LH", "hand", hold, dummy, m.sk.cap, m.cfg.contact, m.wall).capacity
            cf = contact_spec("LF", "toe", hold, dummy, m.sk.cap, m.cfg.contact, m.wall).capacity
            bad_hand.append((half_w / ch) ** 2)
            bad_foot.append((half_w / cf) ** 2)
            over.append(float(np.clip(-hold.wall_angle_deg, 0.0, 90.0)) / 90.0)
        self.bad = torch.tensor(np.stack([bad_hand, bad_hand, bad_foot, bad_foot]), dtype=torch.float32)  # (4, J)
        self.overhang = torch.tensor(over, dtype=torch.float32)
        self.top_uv = torch.tensor(core.hold_uv(m.top), dtype=torch.float32)
        self.hand_span = float(m.hand_span)
        self.body_reach = float(m.body_reach)
        self.max_down = float(m.cfg.rules.max_downclimb_m)
        self.height = float(m.sk.seg.height)
        self.base = float(m.cfg.moves.base_move_cost)
        sp = m.cfg.search
        self.rise = sp.informed_rise_frac * self.height
        self.feet_per_hand = sp.informed_feet_per_hand
        self.typical = float(m.typical_move_cost or (m.cfg.moves.base_move_cost + m.min_move_cost))
        # pgd options: every (limb, hold) pair the limb type may use, then LF off, RF off, cut feet.
        self.options: list[tuple[int, int | None]] = [(li, j) for li in range(4) for j in range(len(self.hold_ids))
                                                     if self.static_mask[li, j] > 0]
        self.n_hold_options = len(self.options)
        self.options += [(4, None), (5, None), (6, None)]
        self.opt_limb = torch.tensor([o[0] for o in self.options[: self.n_hold_options]], dtype=torch.long)
        self.opt_hold = torch.tensor([o[1] for o in self.options[: self.n_hold_options]], dtype=torch.long)

    # -- info for the solvers -------------------------------------------------

    def _rejected(self, snap: Snapshot) -> set:
        """
        Moves the physics already rejected from this position (ClimbCore.rejected).

        Args:
            snap (Snapshot): position.

        Returns:
            set: (kind, limbs, target) keys.
        """
        return self.core.rejected.get(snap.state, set())

    def allowed(self, snap: Snapshot) -> np.ndarray:
        """
        Holds each limb may move to from a position (A*'s move generator, double dynos
        included: ClimbCore.target_options; smear spots are not holds and stay out), without
        those where the physics already rejected every move to that hold from there.

        Args:
            snap (Snapshot): position.

        Returns:
            np.ndarray: (4, J) 0/1 mask.
        """
        mask = np.zeros((4, len(self.hold_ids)))
        rejected = self._rejected(snap)
        for li, limb in enumerate(LIMBS):
            for hid, cands in self.core.target_options(snap, limb).items():
                if hid in self.index and any((c.kind, c.limbs, c.target) not in rejected for c in cands):
                    mask[li, self.index[hid]] = 1.0
        return mask

    def allowed_off(self, snap: Snapshot) -> np.ndarray:
        """
        Whether LF off, RF off and cut feet are allowed from a position (A*'s move
        generator), without the ones the physics already rejected from there.

        Args:
            snap (Snapshot): position.

        Returns:
            np.ndarray: (3,) 0/1 flags.
        """
        rejected = self._rejected(snap)
        out = np.zeros(3)
        for i, choice in enumerate(OFF_CHOICES):
            cands, _ = self.core.off_candidates(snap, choice)
            out[i] = float(bool(cands) and (cands[0].kind, cands[0].limbs, cands[0].target) not in rejected)
        return out

    def allowed_options(self, snap: Snapshot) -> np.ndarray:
        """
        Which pgd options are allowed from a position.

        Args:
            snap (Snapshot): position.

        Returns:
            np.ndarray: (K,) 0/1 mask.
        """
        mask = self.allowed(snap)
        holds = [mask[li, j] for li, j in self.options[: self.n_hold_options]]
        return np.concatenate([np.array(holds), self.allowed_off(snap)])

    def option(self, k: int) -> tuple[str, str | None]:
        """
        The (limb, hold id) of a pgd option; hold None means "off" ("cut" for both feet).

        Args:
            k (int): option index.

        Returns:
            tuple[str, str | None]: limb and hold id.
        """
        li, j = self.options[k]
        if j is None:
            return {4: "LF", 5: "RF", 6: "cut"}[li], None
        return LIMBS[li], self.hold_ids[j]

    # -- shared terms ---------------------------------------------------------

    def _violations(self, P: torch.Tensor, on: torch.Tensor) -> torch.Tensor:
        """
        Reach-limit violations of positions (positive = violated, in meters).

        Args:
            P (torch.Tensor): (..., 4, 2) limb points (LH, RH, LF, RF).
            on (torch.Tensor): (..., 4) how much each limb is on the wall.

        Returns:
            torch.Tensor: (..., 3) [hand span, worst hand-foot reach, worst toe height] margins
                (<= 0 when satisfied; a foot off the wall counts as -1 m, clearly satisfied).
        """
        span = (P[..., 0, :] - P[..., 1, :]).norm(dim=-1) - self.hand_span
        hf = []
        for f in (2, 3):
            for h in (0, 1):
                margin = (P[..., h, :] - P[..., f, :]).norm(dim=-1) - self.body_reach
                hf.append(margin * on[..., f] + (on[..., f] - 1.0))
        hf = torch.stack(hf, dim=-1)
        low_hand = -torch.logsumexp(-P[..., 0:2, 1] / 0.05, dim=-1) * 0.05
        toe = (P[..., 2:4, 1] - (low_hand.unsqueeze(-1) - 0.15)) * on[..., 2:4] + (on[..., 2:4] - 1.0)
        smax = lambda x: torch.logsumexp(x / 0.05, dim=-1) * 0.05  # noqa: E731 (smooth max)
        return torch.stack([span, smax(hf), smax(toe)], dim=-1)

    def _stance(self, P: torch.Tensor, on: torch.Tensor) -> torch.Tensor:
        """
        Stance term: hands-to-feet height far from a natural stance, for the feet on the
        wall, scaled by how much the feet are on.

        Args:
            P (torch.Tensor): (..., 4, 2) limb points.
            on (torch.Tensor): (..., 4) how much each limb is on the wall.

        Returns:
            torch.Tensor: (...) squared normalized deviation.
        """
        feet_on = on[..., 2:4]
        n = feet_on.sum(-1)
        feet_y = (P[..., 2:4, 1] * feet_on).sum(-1) / n.clamp(min=1e-3)
        gap = P[..., 0:2, 1].mean(-1) - feet_y
        return 0.5 * n * ((gap - 0.62 * self.height) / (0.25 * self.height)) ** 2

    def _goal_prob(self, P: torch.Tensor) -> torch.Tensor:
        """
        Smooth "both hands on the top hold".

        Args:
            P (torch.Tensor): (..., 4, 2) limb points.

        Returns:
            torch.Tensor: (...) value in (0, 1].
        """
        d2 = ((P[..., 0:2, :] - self.top_uv) ** 2).sum(-1)
        return torch.exp(-d2 / self.p.goal_sigma_m ** 2).prod(-1)

    def _terminal(self, P: torch.Tensor) -> torch.Tensor:
        """
        Smooth version of A*'s informed remaining-cost estimate.

        Args:
            P (torch.Tensor): (..., 4, 2) limb points.

        Returns:
            torch.Tensor: (...) estimate.
        """
        high = torch.logsumexp(P[..., 0:2, 1] / 0.05, dim=-1) * 0.05
        gap = F.softplus((self.top_uv[1] - high) / 0.05) * 0.05
        d2 = ((P[..., 0:2, :] - self.top_uv) ** 2).sum(-1)
        n = (1.0 + self.feet_per_hand) * gap / self.rise + (1.0 - torch.exp(-d2 / self.p.goal_sigma_m ** 2)).sum(-1)
        return self.ep.terminal_weight * self.typical * n

    def _start(self, info_dict: dict, like: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """
        Limb points and on-the-wall amounts of the start position, shaped like the samples.

        Args:
            info_dict (dict): solver info dict with "limb_uv" and "on_wall".
            like (torch.Tensor): (B, S, ...) actions (for dtype and leading shape).

        Returns:
            tuple[torch.Tensor, torch.Tensor]: (B, S, 4, 2) points and (B, S, 4) on amounts.
        """
        P = torch.as_tensor(info_dict["limb_uv"]).to(like.dtype).reshape(*like.shape[:2], 4, 2)
        on = torch.as_tensor(info_dict["on_wall"]).to(like.dtype).reshape(*like.shape[:2], 4)
        on = torch.cat([torch.ones_like(on[..., :2]), on[..., 2:]], dim=-1)  # a free hand still counts as a hand
        return P, on

    def _off_states(self, P: torch.Tensor, on: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """
        Positions after each off choice (LF off, RF off, cut feet) and how invalid each is
        when the feet are not on (for moves after the first).

        Args:
            P (torch.Tensor): (B, S, 4, 2) points.
            on (torch.Tensor): (B, S, 4) on amounts.

        Returns:
            tuple[torch.Tensor, torch.Tensor, torch.Tensor]: (B, S, 3, 4, 2) points (unchanged),
                (B, S, 3, 4) on amounts and (B, S, 3) invalid amounts.
        """
        feet = OFF_FEET.to(on.dtype)  # (3, 2)
        hands = on[..., None, :2].expand(*on.shape[:-1], 3, 2)
        feet_on = on[..., None, 2:4] * (1.0 - feet)
        on_off = torch.cat([hands, feet_on], dim=-1)
        lf, rf = on[..., 2], on[..., 3]
        invalid = torch.stack([1.0 - lf, 1.0 - rf, 1.0 - (lf + rf).clamp(max=1.0)], dim=-1)
        return P[..., None, :, :].expand(*P.shape[:-2], 3, 4, 2), on_off, invalid

    # -- continuous actions -----------------------------------------------------

    def _rollout(self, info_dict: dict, actions: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """
        Soft rollout of continuous action sequences.

        Args:
            info_dict (dict): solver info dict ("limb_uv", "on_wall", "target_box", "allowed",
                "allowed_off").
            actions (torch.Tensor): (B, S, H, ACTION_DIM) actions (the toe-or-heel value is not
                modelled: the surrogate has no contact kinds).

        Returns:
            tuple[torch.Tensor, torch.Tensor]: (B, S) cost and (B, S, 4H) constraints (<= 0 satisfied).
        """
        p, dt = self.p, actions.dtype
        P, on = self._start(info_dict, actions)
        first_mask = torch.as_tensor(info_dict["allowed"]).to(dt).reshape(*actions.shape[:2], 4, -1)
        first_off = torch.as_tensor(info_dict["allowed_off"]).to(dt).reshape(*actions.shape[:2], 3)
        static = self.static_mask.to(dt)
        hold_uv, bad, over = self.hold_uv.to(dt), self.bad.to(dt), self.overhang.to(dt)
        scale = torch.as_tensor(info_dict["target_box"]).to(dt).reshape(*actions.shape[:2], 4, 2)
        r = self.ep.snap_radius_m
        offset_off = torch.zeros(N_CHOICES, dtype=dt)
        offset_off[4:] = self.ep.off_choice_offset  # the same prior as ClimbCore.snap_action
        scores = actions[..., :N_CHOICES] - offset_off
        offset = torch.tanh(actions[..., N_CHOICES:N_CHOICES + 2])  # executed the same way (run_mpc)
        cost = torch.zeros(actions.shape[:2], dtype=dt)
        alive = torch.ones(actions.shape[:2], dtype=dt)
        eye = torch.eye(4, dtype=dt)
        cons = []
        for t in range(actions.shape[2]):
            w = torch.softmax(scores[:, :, t] / p.limb_temperature, dim=-1)  # (B, S, 7)
            x = P + scale * offset[:, :, t, None, :]  # (B, S, 4, 2) target if limb l moves
            d2 = ((x[..., None, :] - hold_uv) ** 2).sum(-1)  # (B, S, 4, J)
            mask = first_mask if t == 0 else static
            q = torch.softmax(-d2 / p.snap_temperature_m ** 2 - 30.0 * (1.0 - mask), dim=-1)
            tgt = q @ hold_uv  # (B, S, 4, 2)
            dist = torch.sqrt((q * d2).sum(-1) + 1e-6)  # (B, S, 4)
            off_rules = (q * (1.0 - mask)).sum(-1)
            quality = p.w_hold * (q * bad).sum(-1) + p.w_angle * (q @ over)
            noop = p.w_noop * torch.exp(-((tgt - P) ** 2).sum(-1) / 0.1 ** 2)
            down = F.relu(P[..., 1] - self.max_down - tgt[..., 1])
            # positions after each of the 7 choices
            Pm = P[..., None, :, :] * (1 - eye[:, :, None]) + tgt[..., :, None, :] * eye[:, :, None]  # (B, S, 4, 4, 2)
            on_m = on[..., None, :] * (1 - eye) + eye  # a limb that moves is on the wall
            Po, on_o, off_bad = self._off_states(P, on)
            if t == 0:
                off_bad = 1.0 - first_off
            Pn = torch.cat([Pm, Po], dim=2)  # (B, S, 7, 4, 2)
            onn = torch.cat([on_m, on_o], dim=2)  # (B, S, 7, 4)
            viol = self._violations(Pn, onn)  # (B, S, 7, 3)
            down7 = torch.cat([down, torch.zeros_like(off_bad)], dim=-1)
            per = (self.base + p.w_stance * self._stance(Pn, onn) + p.w_feet_off * (2.0 - onn[..., 2:4].sum(-1)))
            per = per + torch.cat([quality + noop, torch.zeros_like(off_bad)], dim=-1)
            snap_bad = torch.cat([(F.relu(dist - r) / r) ** 2 + off_rules, off_bad], dim=-1)
            if self.penalties:
                per = per + p.w_snap * snap_bad + p.w_reach * ((F.relu(viol) ** 2).sum(-1) + down7 ** 2)
            cost = cost + alive * (w * per).sum(-1)
            snap_g = torch.cat([dist - p.snap_tolerance_m, 0.25 * off_bad - p.snap_tolerance_m], dim=-1)
            cons.append(torch.stack([(w * snap_g).sum(-1), (w * viol[..., 0]).sum(-1), (w * viol[..., 1]).sum(-1),
                                     (w * (viol[..., 2] + down7)).sum(-1)], dim=-1))
            P = (w[..., None, None] * Pn).sum(2)
            on = (w[..., None] * onn).sum(2)
            alive = alive * (1.0 - self._goal_prob(P))
        cost = cost + alive * self._terminal(P)
        return cost, torch.cat(cons, dim=-1)

    # -- discrete actions (pgd) -----------------------------------------------

    def _rollout_discrete(self, info_dict: dict, probs: torch.Tensor) -> torch.Tensor:
        """
        Expected cost of choice distributions: (limb, hold) pairs, LF off, RF off, cut feet.

        Args:
            info_dict (dict): solver info dict ("limb_uv", "on_wall", "allowed_options").
            probs (torch.Tensor): (B, S, H, K) choice weights (on the simplex after projection).

        Returns:
            torch.Tensor: (B, S) expected cost.
        """
        p, dt = self.p, probs.dtype
        P, on = self._start(info_dict, probs)
        K = len(self.options)
        first_ok = torch.as_tensor(info_dict["allowed_options"]).to(dt).reshape(*probs.shape[:2], -1)
        hold_uv, bad, over = self.hold_uv.to(dt), self.bad.to(dt), self.overhang.to(dt)
        sel = F.one_hot(self.opt_limb, 4).to(dt)  # (Kh, 4)
        tgt = hold_uv[self.opt_hold]  # (Kh, 2)
        q_bad = bad[self.opt_limb, self.opt_hold]
        q_over = over[self.opt_hold]
        cost = torch.zeros(probs.shape[:2], dtype=dt)
        alive = torch.ones(probs.shape[:2], dtype=dt)
        for t in range(probs.shape[2]):
            pk = probs[:, :, t, :K]  # (B, S, K)
            cur = P[..., self.opt_limb, :]  # (B, S, Kh, 2)
            Pm = P[..., None, :, :] * (1 - sel[:, :, None]) + tgt[:, None, :] * sel[:, :, None]  # (B, S, Kh, 4, 2)
            on_m = on[..., None, :] * (1 - sel) + sel
            Po, on_o, off_bad = self._off_states(P, on)
            Pn = torch.cat([Pm, Po], dim=2)  # (B, S, K, 4, 2)
            onn = torch.cat([on_m, on_o], dim=2)
            viol = self._violations(Pn, onn)
            down = torch.cat([F.relu(cur[..., 1] - self.max_down - tgt[:, 1]), torch.zeros_like(off_bad)], dim=-1)
            hold_terms = (p.w_hold * q_bad + p.w_angle * q_over
                          + p.w_noop * torch.exp(-((tgt - cur) ** 2).sum(-1) / 0.1 ** 2))
            c = (self.base + torch.cat([hold_terms, torch.zeros_like(off_bad)], dim=-1)
                 + p.w_stance * self._stance(Pn, onn) + p.w_feet_off * (2.0 - onn[..., 2:4].sum(-1))
                 + p.w_reach * ((F.relu(viol) ** 2).sum(-1) + down ** 2))
            if t == 0:
                c = c + p.w_snap * (1.0 - first_ok)
            else:
                c = c + p.w_snap * torch.cat([torch.zeros_like(hold_terms), off_bad], dim=-1)
            cost = cost + alive * (pk * c).sum(-1)
            mass = pk.sum(-1, keepdim=True)
            P = (pk[..., None, None] * Pn).sum(2) + (1.0 - mass)[..., None] * P
            on = (pk[..., None] * onn).sum(2) + (1.0 - mass) * on
            alive = alive * (1.0 - self._goal_prob(P))
        return cost + alive * self._terminal(P)

    # -- library interface -----------------------------------------------------

    def get_cost(self, info_dict: dict, action_candidates: torch.Tensor) -> torch.Tensor:
        """
        Differentiable surrogate cost of each candidate sequence.

        Args:
            info_dict (dict): solver info dict.
            action_candidates (torch.Tensor): (B, S, H, ACTION_DIM) actions, or (B, S, H, K)
                choice weights (pgd).

        Returns:
            torch.Tensor: (B, S) costs (with gradients).
        """
        if self.discrete:
            return self._rollout_discrete(info_dict, action_candidates)
        return self._rollout(info_dict, action_candidates)[0]

    def get_constraints(self, info_dict: dict, action_candidates: torch.Tensor) -> torch.Tensor:
        """
        Constraints for auglag, satisfied when <= 0, per planned move: target on a hold
        (distance <= snap_tolerance_m) or an allowed "off" choice, hand span, hand-foot reach,
        toe height and downclimb.

        Args:
            info_dict (dict): solver info dict.
            action_candidates (torch.Tensor): (B, S, H, ACTION_DIM) actions.

        Returns:
            torch.Tensor: (B, S, 4H) constraint values.
        """
        return self._rollout(info_dict, action_candidates)[1]

    def criterion(self, info_dict: dict, action_candidates: torch.Tensor) -> torch.Tensor:
        """
        Same as get_cost (the Costable protocol names both).

        Args:
            info_dict (dict): solver info dict.
            action_candidates (torch.Tensor): candidate actions.

        Returns:
            torch.Tensor: (B, S) costs.
        """
        return self.get_cost(info_dict, action_candidates)
