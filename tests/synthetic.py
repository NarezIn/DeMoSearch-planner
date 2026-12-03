"""
Hand-made routes for tests, written in the same schema 0.1 format as real
route files so they go through the same validation.

The wall is a plane through the origin with a given angle (negative =
overhang). Holds are placed by (u, s): u is sideways (+X), s is the distance
up along the wall from its bottom edge.
"""

from __future__ import annotations

import math

import numpy as np

from planner.config import PlannerConfig
from planner.schema import Route, route_from_model, validate_route_dict

HOLD_TYPES = {
    # incut_deg, edge_depth_m, two_hands, protrusion_m
    "jug": (20.0, 0.050, True, 0.06),
    "rung": (15.0, 0.045, True, 0.05),
    "edge": (0.0, 0.020, False, 0.03),
    "sloper": (-30.0, 0.035, True, 0.05),
    "foot": (0.0, 0.025, False, 0.03),
}


def wall_frame(angle_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """
    Wall normal and in-plane up direction for a planar wall.

    Args:
        angle_deg (float): wall angle, negative = overhang, positive = slab.

    Returns:
        tuple[np.ndarray, np.ndarray]: (normal toward the climber, up along the wall).
    """
    a = math.radians(angle_deg)
    n = np.array([0.0, math.sin(a), -math.cos(a)])
    t = np.cross(np.array([1.0, 0.0, 0.0]), n)
    return n, t


def make_hold(hid: str, u: float, s: float, angle_deg: float, kind: str = "jug", **over) -> dict:
    """
    One hold dict in route-file format.

    Args:
        hid (str): hold id.
        u (float): sideways position (m).
        s (float): distance up the wall (m).
        angle_deg (float): wall angle.
        kind (str): key of HOLD_TYPES.
        **over: fields to override.

    Returns:
        dict: hold record.
    """
    incut, depth, two, prot = HOLD_TYPES[kind]
    n, t = wall_frame(angle_deg)
    p = np.array([u, 0.0, 0.0]) + s * t + 0.5 * prot * n
    nh = np.array([n[0], 0.0, n[2]])
    nh /= np.linalg.norm(nh)
    i = math.radians(incut)
    facing = math.cos(i) * np.array([0.0, 1.0, 0.0]) - math.sin(i) * nh
    facing /= np.linalg.norm(facing)
    rec = dict(
        id=hid, position=[float(x) for x in p], height_m=float(p[1]), facing=[float(x) for x in facing],
        wall_normal=[float(x) for x in n], wall_angle_deg=float(angle_deg),
        wall_kind="vertical" if abs(angle_deg) <= 5 else ("overhang" if angle_deg < 0 else "slab"),
        protrusion_m=prot, footprint_m=[0.16 if two else 0.08, 0.06], grip_area_m2=0.002,
        slope_deg=float(math.degrees(math.acos(facing[1]))), incut_angle_deg=float(incut), edge_depth_m=depth,
        two_hands=two, mean_color=[200, 60, 60], is_start=False, is_top=False, flags=[],
        n_faces=100, surface_area_m2=0.01, wall_like_area_frac=0.0, plane_inliers=100,
    )
    rec.update(over)
    return rec


def route_dict(holds: list[dict], start: list[str], top: str) -> dict:
    """
    Wrap holds into a full route-file dict.

    Args:
        holds (list[dict]): hold records.
        start (list[str]): start hold ids.
        top (str): top hold id.

    Returns:
        dict: route file content.
    """
    for h in holds:
        h["is_start"] = h["id"] in start
        h["is_top"] = h["id"] == top
    return dict(schema_version="0.1", units="meters", up_axis="y", source_file="synthetic", wall_object="plane",
                wall_bottom_height=0.0, wall_bottom_raw_min=0.0, params={}, holds=holds,
                start_hold_ids=start, top_hold_id=top)


def to_route(d: dict, name: str = "synthetic", cfg: PlannerConfig | None = None) -> Route:
    """
    Validate a route dict and resolve it.

    Args:
        d (dict): route file content.
        name (str): route name.
        cfg (PlannerConfig | None): config.

    Returns:
        Route: resolved route.
    """
    model, warns = validate_route_dict(d, name)
    return route_from_model(model, cfg or PlannerConfig(), name, warns)


def ladder(angle_deg: float = 0.0, spacing: float = 0.35, s0: float = 0.30, top_s: float = 2.75,
           gap_at: float | None = None, gap: float = 0.0, kind: str = "rung") -> dict:
    """
    A vertical ladder of two-hand rungs, centered at u = 0.

    Args:
        angle_deg (float): wall angle.
        spacing (float): rung spacing along the wall (m).
        s0 (float): first rung height (m).
        top_s (float): height of the top rung (m); rungs stop at or below it.
        gap_at (float | None): rungs between gap_at and gap_at + gap are removed.
        gap (float): size of the gap (m).
        kind (str): hold type for every rung.

    Returns:
        dict: route file content (start = rung at ~1.4-1.6 m, top = highest rung).
    """
    heights = []
    s = s0
    while s <= top_s + 1e-9:
        if gap_at is None or not (gap_at < s < gap_at + gap):
            heights.append(round(s, 4))
        s += spacing
    holds = [make_hold(f"r{i:02d}", 0.0, h, angle_deg, kind) for i, h in enumerate(heights)]
    start = min(holds, key=lambda h: abs(h["height_m"] - 1.5))["id"]
    return route_dict(holds, [start], holds[-1]["id"])
