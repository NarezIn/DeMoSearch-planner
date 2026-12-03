"""Body model tests: proportions, masses, derivatives, strength scaling."""

from __future__ import annotations

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from planner.body import BodyProfile, Skeleton, StrengthProfile, segment_lengths


def _profile(**kw) -> BodyProfile:
    """
    A 170 cm test profile with overrides.

    Args:
        **kw: fields to override.

    Returns:
        BodyProfile: profile.
    """
    base = dict(name="t", height_m=1.70, arm_span_m=1.72, leg_length_m=0.90, weight_kg=65)
    base.update(kw)
    return BodyProfile(**base)


def test_segments_match_measurements() -> None:
    """
    Arm span, leg length and height are reproduced by the segment lengths.

    Returns:
        None
    """
    p = _profile()
    s = segment_lengths(p)
    assert s.shoulder_width + 2 * (s.upper_arm + s.forearm + s.hand) == pytest.approx(p.arm_span_m)
    assert s.thigh + s.shank + s.ankle_height == pytest.approx(p.leg_length_m)
    assert p.leg_length_m + s.pelvis + s.thorax + s.head == pytest.approx(p.height_m)


def test_masses_sum_to_body_weight() -> None:
    """
    de Leva segment masses add up to the body mass.

    Returns:
        None
    """
    for sex in ("male", "female"):
        sk = Skeleton(_profile(sex=sex))
        assert sk.point_mass.sum() == pytest.approx(65.0, rel=1e-3)


def test_standing_height_in_neutral_pose() -> None:
    """
    With all angles zero the figure stands about as tall as the climber.

    Returns:
        None
    """
    sk = Skeleton(_profile())
    q = np.zeros(sk.n_dof)
    q[1] = sk.seg.thigh + sk.seg.shank + sk.seg.ankle_height
    kin = sk.fk(q)
    assert kin.P[sk.pidx("head_top")][1] == pytest.approx(1.70, abs=0.01)
    assert kin.P[sk.pidx("r_heel")][1] == pytest.approx(0.0, abs=0.01)


def test_jacobian_and_force_hessian_match_finite_differences() -> None:
    """
    Analytic point Jacobians, generalized forces and their Hessian are exact.

    Returns:
        None
    """
    sk = Skeleton(_profile())
    sk.R_base = Rotation.from_rotvec([0.2, -0.4, 0.1]).as_matrix()
    rng = np.random.default_rng(3)
    q = sk.neutral_q(np.array([0.1, 1.0, 0.3]))
    q[3:] += rng.normal(0, 0.3, sk.n_rot)
    kin = sk.fk(q)
    idx = np.arange(sk.n_pts)
    J = sk.point_jacobian(kin, idx)
    F = rng.normal(0, 50, (sk.n_pts, 3))
    H = sk.generalized_force_hessian(kin, F)
    eps = 1e-6
    for j in range(sk.n_dof):
        dq = np.zeros(sk.n_dof)
        dq[j] = eps
        kp, km = sk.fk(q + dq), sk.fk(q - dq)
        np.testing.assert_allclose(J[:, :, j], (kp.P - km.P) / (2 * eps), atol=1e-6)
        dQ = (sk.generalized_forces(kp, F) - sk.generalized_forces(km, F)) / (2 * eps)
        np.testing.assert_allclose(H[:, j], dQ, atol=1e-4)
    np.testing.assert_allclose(sk.generalized_forces(kin, F), np.einsum("kid,ki->d", J, F), atol=1e-9)


def test_strength_scales_limits_and_defaults_are_recorded() -> None:
    """
    Stronger test results give larger limits; missing values are listed as defaults.

    Returns:
        None
    """
    weak = Skeleton(_profile(strength=StrengthProfile(max_hang_20mm_added_kg=-20, max_weighted_pullup_added_kg=-10,
                                                      max_squat_kg=30, hanging_leg_raise_reps=0)))
    default = Skeleton(_profile())
    strong = Skeleton(_profile(strength=StrengthProfile(max_hang_20mm_added_kg=40, max_weighted_pullup_added_kg=45,
                                                        max_squat_kg=120, hanging_leg_raise_reps=15)))
    for attr in ("hand_force_20mm", "pull_force_arm", "foot_force"):
        assert getattr(weak.cap, attr) < getattr(default.cap, attr) < getattr(strong.cap, attr)
    for k in ("shoulder", "elbow", "knee", "hip_flex"):
        assert weak.cap.torques[k] < default.cap.torques[k] < strong.cap.torques[k]
    assert set(default.cap.used_defaults) == {"max_hang_20mm_added_kg", "max_weighted_pullup_added_kg",
                                              "max_squat_kg", "hanging_leg_raise_reps"}
    assert strong.cap.used_defaults == []
