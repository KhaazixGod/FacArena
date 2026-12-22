import math

import numpy as np
import pytest

from fac_arena_sim import transforms as tf


def _rand_quat(rng):
    return tf.qnorm(rng.normal(size=4))


def _close(a, b, tol=1e-9):
    return np.allclose(np.asarray(a, dtype=float), np.asarray(b, dtype=float), atol=tol)


def test_quaternion_algebra():
    rng = np.random.default_rng(0)
    for _ in range(50):
        q, v = _rand_quat(rng), rng.normal(size=3)
        assert _close(tf.qmul(q, tf.qconj(q)), [1, 0, 0, 0])
        assert math.isclose(np.linalg.norm(tf.rotate(q, v)), np.linalg.norm(v))
        assert _close(tf.rotate(tf.qconj(q), tf.rotate(q, v)), v)


def test_yaw_round_trip():
    for yaw in (-3.0, -1.2, 0.0, 0.4, 2.9):
        assert math.isclose(tf.yaw(tf.quat_from_yaw(yaw)), yaw, abs_tol=1e-12)
    # 90 deg about z turns x into y
    assert _close(tf.rotate(tf.quat_from_yaw(math.pi / 2), [1, 0, 0]), [0, 1, 0])


def test_compose_inverse_relative():
    rng = np.random.default_rng(1)
    a = (rng.normal(size=3), _rand_quat(rng))
    b = (rng.normal(size=3), _rand_quat(rng))
    ab = tf.compose(*a, *b)
    p, q = tf.compose(*ab, *tf.inverse(*b))
    assert _close(p, a[0]) and abs(abs(np.dot(q, a[1])) - 1) < 1e-9
    p, q = tf.relative(*a, *ab)  # pose of ab seen from a == b
    assert _close(p, b[0]) and abs(abs(np.dot(q, b[1])) - 1) < 1e-9


def test_from_gf_matrix_uses_usd_row_vector_convention():
    yaw = 0.7
    c, s = math.cos(yaw), math.sin(yaw)
    # Gf.Matrix4d for "rotate yaw about z, then translate (1, 2, 3)": v' = v * M
    m = [[c, s, 0, 0], [-s, c, 0, 0], [0, 0, 1, 0], [1, 2, 3, 1]]
    p, q = tf.from_gf_matrix(m)
    assert _close(p, [1, 2, 3]) and math.isclose(tf.yaw(q), yaw, abs_tol=1e-12)


@pytest.mark.parametrize("yaw", [0.0, 1.0, -2.5])
def test_kinematic_root_twist_moves_the_base_link_as_commanded(yaw):
    """The root body is the chassis, the base link sits 0.2 m ahead of it (like the ridgeback)."""
    p_rb, q_rb = np.array([0.2, -0.1, 0.05]), tf.quat_from_yaw(0.3)
    q_root = tf.quat_from_yaw(yaw)
    vx, vy, wz = 0.5, -0.2, 0.8
    rx, ry, w = tf.kinematic_root_twist(q_root, p_rb, q_rb, vx, vy, wz)
    assert w == wz
    # base link velocity = root velocity + w x (R_root p_rb)
    lever = tf.rotate(q_root, p_rb)
    v_base_world = np.array([rx - wz * lever[1], ry + wz * lever[0]])
    heading = yaw + 0.3
    expected = [vx * math.cos(heading) - vy * math.sin(heading), vx * math.sin(heading) + vy * math.cos(heading)]
    assert _close(v_base_world, expected)


def test_turning_in_place_keeps_the_base_link_still():
    p_rb, q_rb = np.array([0.25, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0])
    p_root, yaw, dt = np.array([3.0, 3.0, 0.0]), 0.0, 1e-4
    start = p_root + tf.rotate(tf.quat_from_yaw(yaw), p_rb)
    for _ in range(int(math.pi / 0.8 / dt)):  # half a turn at 0.8 rad/s
        rx, ry, wz = tf.kinematic_root_twist(tf.quat_from_yaw(yaw), p_rb, q_rb, 0.0, 0.0, 0.8)
        p_root = p_root + dt * np.array([rx, ry, 0.0])
        yaw += wz * dt
    end = p_root + tf.rotate(tf.quat_from_yaw(yaw), p_rb)
    assert np.linalg.norm(end - start) < 1e-3
