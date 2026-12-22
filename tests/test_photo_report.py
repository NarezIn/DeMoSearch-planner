"""
Tests for planner.photo_report: the camera fit that puts the planner's body on the route photo.
"""

import numpy as np

from planner.photo_report import crop_box, fit_dlt, limb_end, project, robust_fit, similarity


def _camera() -> np.ndarray:
    """
    A made-up pinhole camera 5 m in front of a wall, looking at it.

    Returns:
        np.ndarray: (3, 4) projection matrix.
    """
    K = np.array([[1400.0, 0, 600], [0, 1400.0, 800], [0, 0, 1]])
    a = np.radians(8)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    t = np.array([0.2, -1.5, 5.0])
    return K @ np.c_[R, t]


def test_dlt_recovers_the_camera() -> None:
    """
    Fitting on exact correspondences of a non-planar wall gives back the same projection,
    also for points that were not used in the fit.

    Returns:
        None
    """
    rng = np.random.default_rng(0)
    P = _camera()
    X = np.c_[rng.uniform(-1.5, 1.5, 40), rng.uniform(0, 4, 40), rng.uniform(-0.4, 0.4, 40)]
    P_fit = fit_dlt(X, project(P, X))
    Y = np.c_[rng.uniform(-1.5, 1.5, 10), rng.uniform(0, 4, 10), rng.uniform(-0.4, 0.4, 10)]
    assert np.abs(project(P_fit, Y) - project(P, Y)).max() < 1e-6


def test_robust_fit_drops_wrong_matches() -> None:
    """
    A few badly matched holds (100 px off) are dropped and do not bend the camera.

    Returns:
        None
    """
    rng = np.random.default_rng(1)
    P = _camera()
    X = np.c_[rng.uniform(-1.5, 1.5, 60), rng.uniform(0, 4, 60), rng.uniform(-0.4, 0.4, 60)]
    x = project(P, X) + rng.normal(0, 2.0, (60, 2))
    x[:5] += 100.0
    P_fit, keep = robust_fit(X, x)
    assert not keep[:5].any() and keep[5:].mean() > 0.9
    assert np.median(np.linalg.norm(project(P_fit, X[5:]) - project(P, X[5:]), axis=1)) < 2.0


def test_similarity_recovers_scale_rotation_and_shift() -> None:
    """
    The route-file-to-reconstruction transform is found exactly when it is a similarity.

    Returns:
        None
    """
    rng = np.random.default_rng(2)
    A = rng.normal(size=(12, 3))
    a = np.radians(30)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    B = 1.75 * A @ R.T + np.array([0.3, -2.0, 1.0])
    T, res = similarity(A, B)
    assert res < 1e-9 and abs(T[0, :3] @ T[0, :3] - 1.75 ** 2) < 1e-9


def test_limb_end_and_crop() -> None:
    """
    Hands end at the grip, heel hooks at the heel, other feet at the toe; the crop stays inside the photo.

    Returns:
        None
    """
    assert limb_end({}, "LH", {"kind": "hand"}) == "l_grip"
    assert limb_end({}, "RF", {"kind": "heel"}) == "r_heel"
    assert limb_end({}, "LF", None) == "l_toe"
    assert crop_box(np.array([[10.0, 20.0], [900.0, 1500.0]]), 1000, 1600) == (0, 0, 988, 1588)  # margin 6% of 1480 px = 88.8 px
