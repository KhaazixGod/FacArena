"""Small rigid-transform helpers (numpy only, quaternions as w, x, y, z) -- testable without Isaac."""
from __future__ import annotations

import math

import numpy as np


def qmul(a, b) -> np.ndarray:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qconj(q) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qnorm(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    return q / n if n > 0 else np.array([1.0, 0.0, 0.0, 0.0])


def rotate(q, v) -> np.ndarray:
    """v rotated by unit quaternion q."""
    return qmul(qmul(q, np.array([0.0, *v])), qconj(q))[1:]


def yaw(q) -> float:
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quat_from_yaw(theta: float) -> np.ndarray:
    return np.array([math.cos(theta / 2), 0.0, 0.0, math.sin(theta / 2)])


def compose(p1, q1, p2, q2) -> tuple[np.ndarray, np.ndarray]:
    """T1 * T2."""
    return np.asarray(p1, float) + rotate(q1, p2), qnorm(qmul(q1, q2))


def inverse(p, q) -> tuple[np.ndarray, np.ndarray]:
    qi = qconj(qnorm(q))
    return -rotate(qi, p), qi


def relative(p_a, q_a, p_b, q_b) -> tuple[np.ndarray, np.ndarray]:
    """Pose of b expressed in frame a: inv(T_a) * T_b."""
    pi, qi = inverse(p_a, q_a)
    return compose(pi, qi, p_b, q_b)


def from_gf_matrix(m) -> tuple[np.ndarray, np.ndarray]:
    """(translation, wxyz) from a USD Gf.Matrix4d (row-vector convention: v' = v * M), no scale."""
    m = np.asarray(m, dtype=float)
    r = m[:3, :3].T  # column-vector rotation
    p = m[3, :3]
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        q = [(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s]
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        q = [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        q = [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s]
    return p, qnorm(q)


def kinematic_root_twist(q_root, p_rb, q_rb, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
    """World (vx, vy, wz) for the articulation root body so that the base link moves at the
    commanded (vx, vy) in its own frame and turns at wz about its own origin.

    q_root: root body orientation in the world; (p_rb, q_rb): base link pose in the root body
    frame. The root body sits at r = -R_root * p_rb from the base link, so it also gets w x r.
    """
    heading = yaw(qmul(q_root, q_rb))
    c, s = math.cos(heading), math.sin(heading)
    bx, by = c * vx - s * vy, s * vx + c * vy
    r = -rotate(q_root, p_rb)
    return bx - wz * r[1], by + wz * r[0], wz


# ------------------------------------------------------------------ batched: rows of (N, 4) / (N, 3)
# The runner calls these once per physics step or frame for all robots of a group, so the cost
# does not grow with a Python loop over robots (Phase 2 perf work).

def qmul_n(a, b) -> np.ndarray:
    """Row-wise qmul of (N, 4) quaternion arrays."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    w1, x1, y1, z1 = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    w2, x2, y2, z2 = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=-1)


def qconj_n(q) -> np.ndarray:
    q = np.array(q, dtype=float)
    q[..., 1:] *= -1.0
    return q


def qnorm_n(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return np.where(n > 0, q / np.where(n > 0, n, 1.0), np.array([1.0, 0.0, 0.0, 0.0]))


def rotate_n(q, v) -> np.ndarray:
    """Row-wise: (N, 3) vectors rotated by unit (N, 4) quaternions."""
    q, v = np.asarray(q, dtype=float), np.asarray(v, dtype=float)
    u, w = q[..., 1:], q[..., :1]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def yaw_n(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wxyz_from_xyzw(q) -> np.ndarray:
    """PhysX tensors give quaternions as x, y, z, w."""
    return np.asarray(q, dtype=float)[..., [3, 0, 1, 2]]


def kinematic_root_twist_n(q_root, p_rb, q_rb, cmd) -> np.ndarray:
    """Row-wise kinematic_root_twist: (N, 3) world (vx, vy, wz) for (N, 3) base-frame commands."""
    cmd = np.asarray(cmd, dtype=float)
    heading = yaw_n(qmul_n(q_root, q_rb))
    c, s = np.cos(heading), np.sin(heading)
    vx, vy, wz = cmd[:, 0], cmd[:, 1], cmd[:, 2]
    bx, by = c * vx - s * vy, s * vx + c * vy
    r = -rotate_n(q_root, p_rb)
    return np.stack([bx - wz * r[:, 1], by + wz * r[:, 0], wz], axis=1)
