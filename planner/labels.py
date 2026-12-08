"""
Technique labels from simple geometric rules.

Each rule looks at a move's type, its contacts and the optimized poses, and
uses thresholds from LabelParams (config.labels):

  match       a hand moves onto the hold the other hand is on
  cut feet    both feet are off after the move
  dyno        dynamic move with launch speed >= dyno_min_launch_speed, or one
              where both hands move, the other hand lets go or the feet cut
              (move types dyno, dyno_cut, full_dyno, double_dyno); slower
              deadpoints (every other limb stays on) are labeled deadpoint
  heel hook   a foot is placed heel-first
  smear       a foot is placed on the bare wall
  flag        a free foot sits >= flag_min_lateral_m sideways from the pelvis
              while the other limbs hold the body (in-between or end pose)
  drop knee   a loaded toe with hip internal rotation >= drop_knee_min_hip_rot_deg,
              knee flexion >= drop_knee_min_knee_flex_deg and the knee below the hip
  high step   a toe placed higher than (hip height before the move - high_step_below_hip_m)
  lock-off    static hand move where the staying hand's elbow is flexed >=
              lockoff_min_elbow_deg and carries >= lockoff_min_load_frac of body weight
"""

from __future__ import annotations

import math

import numpy as np

from planner.body import FEET, HANDS
from planner.moves import Move, MoveModel
from planner.statics import PoseResult


def _loaded_limbs(pose: PoseResult) -> set[str]:
    """
    Limbs that carry load in a pose.

    Args:
        pose (PoseResult): pose.

    Returns:
        set[str]: limb names.
    """
    return {c.limb for c in pose.contacts}


def label_move(mv: Move, model: MoveModel, prev_pose: PoseResult) -> tuple[list[str], dict]:
    """
    Technique labels for one move.

    Args:
        mv (Move): the move.
        model (MoveModel): model (skeleton, wall, config).
        prev_pose (PoseResult): pose before the move.

    Returns:
        tuple[list[str], dict]: labels and the measured values behind them.
    """
    lp = model.cfg.labels
    sk = model.sk
    er = model.wall.e_right
    labels: list[str] = []
    info: dict = {}
    hand_move = any(l in HANDS for l in mv.limbs) and mv.to_hold is not None
    if mv.move_type == "match" or (hand_move and len(mv.limbs) == 1
                                   and mv.state_to.hold("LH") == mv.state_to.hold("RH")):
        labels.append("match")
    feet_after = [f for f in FEET if mv.state_to.get(f)]
    feet_before = [f for f in FEET if mv.state_from.get(f)]
    if feet_before and not feet_after:
        labels.append("cut feet")
    if mv.dynamic is not None and "launch_speed" in mv.dynamic:
        v = mv.dynamic["launch_speed"]
        info["launch_speed_m_s"] = round(v, 2)
        if mv.move_type != "deadpoint" or v >= lp.dyno_min_launch_speed:
            labels.append("dyno")
        else:
            labels.append("deadpoint")
    if mv.contact == "heel":
        labels.append("heel hook")
    if mv.contact == "smear":
        labels.append("smear")

    poses = [("mid", mv.pose_mid), ("end", mv.pose_end)]
    for name, pose in poses:
        if pose is None or pose.torque_ratios is None:
            continue
        kin = sk.fk(pose.q)
        pelvis = kin.P[sk.pidx("pelvis")]
        busy = _loaded_limbs(pose) | set(pose.reach)
        # flag: a free foot held out to the side as a counterweight
        if "flag" not in labels and len(busy) >= 2:
            for f in FEET:
                if f in busy:
                    continue
                ankle = kin.P[sk.pidx(f"{f[0].lower()}_ankle")]
                lat = abs(float((ankle - pelvis) @ er))
                if lat >= lp.flag_min_lateral_m:
                    labels.append("flag")
                    info["flag"] = dict(foot=f, lateral_m=round(lat, 3), pose=name)
                    break
        # drop knee: loaded toe, knee turned in and down
        if "drop knee" not in labels:
            for c in pose.contacts:
                if c.limb not in FEET or c.kind != "toe":
                    continue
                pre = c.limb[0].lower()
                rot = math.degrees(pose.q[sk.didx(f"{pre}_hip_rot")])
                knee = math.degrees(pose.q[sk.didx(f"{pre}_knee")])
                knee_y = kin.P[sk.pidx(f"{pre}_knee")][1]
                hip_y = kin.P[sk.pidx(f"{pre}_hip")][1]
                if rot >= lp.drop_knee_min_hip_rot_deg and knee >= lp.drop_knee_min_knee_flex_deg and knee_y < hip_y:
                    labels.append("drop knee")
                    info["drop_knee"] = dict(foot=c.limb, hip_rot_deg=round(rot, 1), knee_deg=round(knee, 1),
                                             pose=name)
                    break
    # high step: toe placed near or above hip height
    if mv.contact == "toe" and mv.to_hold is not None:
        kin0 = sk.fk(prev_pose.q)
        hip_y = float(kin0.P[sk.pidx("pelvis")][1])
        ty = float(model.pos(mv.to_hold)[1])
        info["foot_above_hip_m"] = round(ty - hip_y, 3)
        if ty >= hip_y - lp.high_step_below_hip_m:
            labels.append("high step")
    # lock-off: staying hand bent and loaded while the other hand reaches statically
    if hand_move and mv.pose_mid is not None and mv.move_type in ("static", "match") and len(mv.limbs) == 1:
        stay = "RH" if mv.limbs[0] == "LH" else "LH"
        if stay in mv.pose_mid.forces:
            elbow = math.degrees(mv.pose_mid.q[sk.didx(f"{stay[0].lower()}_elbow")])
            load = float(np.linalg.norm(mv.pose_mid.forces[stay])) / sk.weight_n
            info["lockoff"] = dict(hand=stay, elbow_deg=round(elbow, 1), load_bw=round(load, 3))
            if elbow >= lp.lockoff_min_elbow_deg and load >= lp.lockoff_min_load_frac:
                labels.append("lock-off")
    return labels, info
