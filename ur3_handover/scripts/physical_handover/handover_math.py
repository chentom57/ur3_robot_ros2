"""Pure geometry and trigger logic for the handover (no ROS imports, unit-tested).

Conventions
  * All positions are in ``base_link`` metres.
  * "TCP" is the object/fingertip point: ``tool0`` + ``tcp_offset`` along tool0 +Z.
  * Quaternions are ROS order (x, y, z, w).
"""
import math

import numpy as np


def quat_from_matrix(R):
    """Rotation matrix -> quaternion (x, y, z, w)."""
    R = np.asarray(R, dtype=float)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w, x = 0.25 / s, (R[2, 1] - R[1, 2]) * s
        y, z = (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
        y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
        y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
        y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def matrix_from_quat(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_from_rpy_deg(roll, pitch, yaw):
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def outward_orientation(tcp_xyz, tilt_down_deg=0.0):
    """Tool +Z points horizontally away from the robot base, through ``tcp_xyz``.

    The receiver stands on the far side of the handover zone, so the object is
    presented pointing at them. ``tilt_down_deg`` pitches +Z downwards.
    Tool +X points down (fingers open/close sideways for a horizontal hand-off).
    """
    direction = np.array([tcp_xyz[0], tcp_xyz[1], 0.0])
    norm = np.linalg.norm(direction)
    if norm < 1e-6:
        raise ValueError("Handover point is above the robot base; outward direction undefined")
    z = direction / norm
    tilt = math.radians(tilt_down_deg)
    z = np.array([z[0] * math.cos(tilt), z[1] * math.cos(tilt), -math.sin(tilt)])
    helper = np.array([0.0, 0.0, -1.0])
    x = helper - np.dot(helper, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack((x, y, z))


def tool0_from_tcp(tcp_xyz, R, tcp_offset):
    """tool0 origin that puts the TCP at ``tcp_xyz`` with orientation ``R``."""
    return np.asarray(tcp_xyz, dtype=float) - np.asarray(R) @ np.array([0.0, 0.0, tcp_offset])


def offset_along_tool_z(xyz, R, distance):
    """Move a point along the tool +Z axis (negative = back away from the receiver)."""
    return np.asarray(xyz, dtype=float) + np.asarray(R) @ np.array([0.0, 0.0, distance])


class HandoverZone:
    """Box in base_link: centre, half extents and a yaw about base Z."""

    def __init__(self, center, half_extents, yaw_deg=0.0):
        self.center = np.asarray(center, dtype=float)
        self.half = np.abs(np.asarray(half_extents, dtype=float))
        self.yaw = math.radians(yaw_deg)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def to_local(self, xyz):
        return self.R.T @ (np.asarray(xyz, dtype=float) - self.center)

    def contains(self, xyz, margin=0.0):
        local = self.to_local(xyz)
        return bool(np.all(np.abs(local) <= self.half - margin + 1e-9))

    def clamp(self, xyz, margin=0.0):
        limit = np.maximum(self.half - margin, 0.0)
        local = np.clip(self.to_local(xyz), -limit, limit)
        return self.center + self.R @ local


def target_from_hand(hand_xyz, zone, standoff, margin=0.02):
    """Place the object ``standoff`` metres in front of the palm (toward the robot),
    then clamp into the zone. Returns (tcp_xyz, was_clamped)."""
    hand = np.asarray(hand_xyz, dtype=float)
    toward_robot = -np.array([hand[0], hand[1], 0.0])
    norm = np.linalg.norm(toward_robot)
    if norm < 1e-6:
        raise ValueError("Hand is above the robot base")
    target = hand + toward_robot / norm * standoff
    clamped = zone.clamp(target, margin)
    return clamped, bool(np.linalg.norm(clamped - target) > 1e-6)


class PullDetector:
    """Detect a receiver pulling the object from the wrench signal.

    Call ``set_baseline`` with samples taken while the arm is still and holding
    the object, then ``update`` with each new force sample. Fires once the
    force deviates by more than ``threshold_n`` continuously for ``hold_s``.
    """

    def __init__(self, threshold_n=8.0, hold_s=0.3):
        self.threshold = float(threshold_n)
        self.hold = float(hold_s)
        self.baseline = None
        self.since = None

    def set_baseline(self, forces):
        forces = np.asarray(forces, dtype=float)
        if forces.ndim != 2 or len(forces) < 5:
            raise ValueError("Need at least 5 force samples for a baseline")
        self.baseline = forces.mean(axis=0)
        self.since = None
        return float(np.linalg.norm(forces - self.baseline, axis=1).max())

    def update(self, force, t):
        if self.baseline is None:
            return False
        deviation = float(np.linalg.norm(np.asarray(force, dtype=float) - self.baseline))
        if deviation < self.threshold:
            self.since = None
            return False
        if self.since is None:
            self.since = t
        return (t - self.since) >= self.hold
