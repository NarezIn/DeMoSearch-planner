"""Wall surface fitting: one face, and two faces joined at an arete or a corner."""

from __future__ import annotations

import math

import numpy as np

from planner.config import PlannerConfig
from planner.wall import WallModel, split_faces
from tests.synthetic import ladder, make_hold, route_dict, to_route


def two_face_route(convex: bool, half_angle_deg: float = 40.0) -> list:
    """
    Holds on two vertical faces that meet along the line x = 0, z = 0.

    The climber stands at -Z. Each face turns half_angle_deg away from facing -Z.

    Args:
        convex (bool): True for an arete (the edge sticks out toward the climber),
            False for an inside corner.
        half_angle_deg (float): how far each face turns.

    Returns:
        list[Hold]: the resolved holds.
    """
    a = math.radians(half_angle_deg)
    back = 1.0 if convex else -1.0  # moving away from the edge goes back (+Z) on an arete
    holds = []
    for side, name in ((-1.0, "L"), (1.0, "R")):
        n = np.array([side * math.sin(a), 0.0, -math.cos(a)]) if convex else \
            np.array([-side * math.sin(a), 0.0, -math.cos(a)])
        t = np.array([side * math.cos(a), 0.0, back * math.sin(a)])
        for i, (s, y) in enumerate([(0.3, 0.5), (0.6, 0.9), (0.4, 1.3), (0.7, 1.7), (0.35, 2.1)]):
            p = s * t + np.array([0.0, y, 0.0]) + 0.03 * n
            holds.append(make_hold(f"{name}{i}", 0.0, 0.0, 0.0, "jug", position=[float(x) for x in p],
                                   height_m=float(y), wall_normal=[float(x) for x in n],
                                   facing=[0.0, 1.0, 0.0], slope_deg=0.0, incut_angle_deg=0.0))
    route = to_route(route_dict(holds, start=["L0", "R0"], top="R4"), "two_faces")
    return list(route.holds.values())


def _grad_error(wall: WallModel, P: np.ndarray) -> float:
    """
    Largest difference between the analytic and the numerical gradient of wall.gap.

    Args:
        wall (WallModel): fitted wall.
        P (np.ndarray): (n, 3) points.

    Returns:
        float: max absolute difference.
    """
    _, grad = wall.gap_and_grad(P)
    num = np.zeros_like(grad)
    for k in range(3):
        d = np.zeros(3)
        d[k] = 1e-6
        num[:, k] = (wall.gap(P + d) - wall.gap(P - d)) / 2e-6
    return float(np.abs(num - grad).max())


def test_flat_wall_keeps_one_face() -> None:
    """
    A ladder on one plane gives one face, and the surface passes through the holds.

    Returns:
        None
    """
    route = to_route(ladder(angle_deg=-20.0))
    holds = list(route.holds.values())
    wall = WallModel(holds, route.wall_bottom_y, params=PlannerConfig().wall)
    assert wall.n_faces == 1
    assert len(split_faces(holds, 30.0)) == 1
    assert wall.fit_residual_m < 1e-6
    assert abs(wall.wall_angle_deg(holds[3].position) + 20.0) < 0.5
    u, v, _ = wall.to_wall(holds[2].position)
    assert abs(float(wall.gap(wall.surface_point(u, v)[None])[0])) < 1e-6


def test_arete_gets_two_faces() -> None:
    """
    Holds on both sides of an arete give two faces joined by a smooth maximum.

    Returns:
        None
    """
    holds = two_face_route(convex=True)
    wall = WallModel(holds, 0.0, params=PlannerConfig().wall)
    assert wall.n_faces == 2 and wall.convex
    assert sorted(len(ids) for ids in wall.face_hold_ids) == [5, 5]
    for h in holds:
        base = h.position - 0.5 * h.protrusion_m * h.wall_normal
        assert abs(float(wall.gap(base[None])[0])) < 0.02
        assert float(wall.normal_at(base) @ h.wall_normal) > math.cos(math.radians(5.0))
    # in front of the edge is free space; behind both faces is inside the wall
    assert wall.gap(np.array([[0.0, 1.2, -0.10]]))[0] > 0.05
    assert wall.gap(np.array([[0.0, 1.2, 0.20]]))[0] < -0.05
    P = np.array([h.position + 0.15 * h.wall_normal for h in holds] + [[0.0, 1.0, -0.05]])
    assert _grad_error(wall, P) < 1e-6


def test_corner_gets_two_faces() -> None:
    """
    Holds on both sides of an inside corner give two faces joined by a smooth minimum.

    Returns:
        None
    """
    holds = two_face_route(convex=False)
    wall = WallModel(holds, 0.0, params=PlannerConfig().wall)
    assert wall.n_faces == 2 and not wall.convex
    for h in holds:
        base = h.position - 0.5 * h.protrusion_m * h.wall_normal
        assert abs(float(wall.gap(base[None])[0])) < 0.02
    # the corner line itself is on the wall, a point beyond it is inside
    assert abs(float(wall.gap(np.array([[0.0, 1.2, 0.0]]))[0])) < 0.05
    assert wall.gap(np.array([[0.0, 1.2, 0.15]]))[0] < -0.05
    u, v, _ = wall.to_wall(holds[1].position)
    assert abs(float(wall.gap(wall.surface_point(u, v)[None])[0])) < 1e-4
