import numpy as np
import pytest

from handover_math import (
    HandoverZone, PullDetector, matrix_from_quat, matrix_from_rpy_deg,
    offset_along_tool_z, outward_orientation, quat_from_matrix, target_from_hand,
    tool0_from_tcp,
)


def test_quaternion_round_trip():
    for rpy in ((0, 0, 0), (180, 0, 0), (30, -50, 120), (-90, 89, 10), (179, 1, -179)):
        R = matrix_from_rpy_deg(*rpy)
        assert np.allclose(matrix_from_quat(quat_from_matrix(R)), R, atol=1e-9)


def test_outward_orientation_points_away_from_base():
    R = outward_orientation((-0.25, 0.35, 0.20))
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert np.isclose(np.linalg.det(R), 1.0)
    z = R[:, 2]
    expected = np.array([-0.25, 0.35, 0.0]) / np.hypot(0.25, 0.35)
    assert np.allclose(z, expected)
    assert np.isclose(R[2, 0], -1.0)  # tool X points down


def test_outward_tilt_points_down():
    R = outward_orientation((0.3, 0.0, 0.2), tilt_down_deg=30)
    assert R[2, 2] < 0
    assert np.isclose(np.degrees(np.arcsin(-R[2, 2])), 30)


def test_tool0_and_tcp_offset():
    R = outward_orientation((0.0, 0.4, 0.2))
    tool0 = tool0_from_tcp((0.0, 0.4, 0.2), R, 0.174)
    assert np.allclose(tool0, (0.0, 0.4 - 0.174, 0.2))
    assert np.allclose(offset_along_tool_z(tool0, R, 0.174), (0.0, 0.4, 0.2))


def test_zone_contains_and_clamp_with_yaw():
    zone = HandoverZone((-0.2, 0.4, 0.1), (0.3, 0.125, 0.08), yaw_deg=40)
    assert zone.contains((-0.2, 0.4, 0.1))
    far = (1.0, 1.0, 1.0)
    assert not zone.contains(far)
    clamped = zone.clamp(far, margin=0.02)
    assert zone.contains(clamped)
    assert not zone.contains(clamped, margin=0.021)


def test_target_from_hand_standoff_and_clamp():
    zone = HandoverZone((0.0, 0.4, 0.2), (0.1, 0.1, 0.1))
    target, clamped = target_from_hand((0.0, 0.5, 0.2), zone, standoff=0.08)
    assert np.allclose(target, (0.0, 0.42, 0.2)) and not clamped
    target, clamped = target_from_hand((0.0, 0.9, 0.2), zone, standoff=0.08, margin=0.02)
    assert clamped and np.isclose(target[1], 0.48)


def test_pull_detector_needs_sustained_force():
    det = PullDetector(threshold_n=8.0, hold_s=0.3)
    noise = np.random.default_rng(0).normal(0, 0.5, (50, 3)) + [0, 0, -5]
    det.set_baseline(noise)
    assert not det.update([0, 0, -5], 0.0)
    assert not det.update([0, 10, -5], 1.0)      # spike starts
    assert not det.update([0, 0, -5], 1.1)       # spike ends -> reset
    assert not det.update([0, 10, -5], 2.0)
    assert not det.update([0, 10, -5], 2.2)
    assert det.update([0, 10, -5], 2.31)


def test_pull_detector_requires_baseline():
    det = PullDetector()
    assert not det.update([100, 0, 0], 0.0)
    with pytest.raises(ValueError):
        det.set_baseline([[0, 0, 0]])
