"""Reads a world's paths.csv and interpolates poses as the TrajectoryMover does."""

import csv
import math
from collections import defaultdict

import numpy as np

ROBOT = 'go2_rig'


class Path:
    def __init__(self, rows):
        a = np.array(rows, dtype=float)
        a = a[np.argsort(a[:, 0], kind='stable')]
        self.t = a[:, 0]
        self.x, self.y, self.z = a[:, 1], a[:, 2], a[:, 3]
        # Angles unwrapped, so linear interpolation takes the shortest turn
        self.roll = np.unwrap(a[:, 4])
        self.pitch = np.unwrap(a[:, 5])
        self.yaw = np.unwrap(a[:, 6])

    def pose(self, t):
        """(x, y, z, roll, pitch, yaw) at time(s) t; held outside the path."""
        f = lambda v: np.interp(t, self.t, v)  # noqa: E731
        return f(self.x), f(self.y), f(self.z), f(self.roll), f(self.pitch), f(self.yaw)

    def xy(self, t):
        return np.interp(t, self.t, self.x), np.interp(t, self.t, self.y)

    def velocity(self, t, h=0.1):
        x0, y0 = self.xy(np.asarray(t) - h)
        x1, y1 = self.xy(np.asarray(t) + h)
        return (x1 - x0) / (2 * h), (y1 - y0) / (2 * h)


def load(path_csv):
    rows = defaultdict(list)
    with open(path_csv) as f:
        for r in csv.DictReader(f):
            rows[r['name']].append((r['t'], r['x'], r['y'], r['z'], r['roll'], r['pitch'], r['yaw']))
    return {name: Path(v) for name, v in rows.items()}


def rotation(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), as gz::math::Pose3d."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def quaternion(roll, pitch, yaw):
    """(x, y, z, w) of the same rotation."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def ou_process(rng, std, tau, dt, n):
    """Ornstein-Uhlenbeck samples: stationary std, correlation time tau."""
    if std <= 0:
        return np.zeros(n)
    a = math.exp(-dt / tau)
    out = np.empty(n)
    out[0] = rng.normal(0, std)
    noise = rng.normal(0, std * math.sqrt(1 - a * a), n)
    for i in range(1, n):
        out[i] = a * out[i - 1] + noise[i]
    return out
