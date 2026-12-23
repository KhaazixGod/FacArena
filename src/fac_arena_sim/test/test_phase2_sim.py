"""Phase 2 runner parts that need no Isaac: the batched (vectorized) maths must match the scalar
versions, the gated-lidar schedule, the service request queue and the MDL dependency parser."""
import math
import queue
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from fac_arena_sim import transforms as tf
from fac_arena_sim.assets import mdl_dependencies
from fac_arena_sim.ros_io import Rate, RosIO
from fac_arena_sim.sensors import Imu

N = 16


@pytest.fixture
def rng():
    return np.random.default_rng(7)


def _quats(rng, n=N):
    return tf.qnorm_n(rng.normal(size=(n, 4)))


# ------------------------------------------------------------------ batched transforms == scalar

def test_batched_quaternion_ops_match_the_scalar_ones(rng):
    a, b, v = _quats(rng), _quats(rng), rng.normal(size=(N, 3))
    for k in range(N):
        assert np.allclose(tf.qmul_n(a, b)[k], tf.qmul(a[k], b[k]))
        assert np.allclose(tf.qconj_n(a)[k], tf.qconj(a[k]))
        assert np.allclose(tf.rotate_n(a, v)[k], tf.rotate(a[k], v[k]))
        assert math.isclose(tf.yaw_n(a)[k], tf.yaw(a[k]), abs_tol=1e-12)


def test_qnorm_n_normalises_rows_and_maps_zero_to_identity(rng):
    q = rng.normal(size=(3, 4)) * 5
    q[1] = 0.0
    out = tf.qnorm_n(q)
    assert np.allclose(np.linalg.norm(out, axis=1), 1.0)
    assert np.allclose(out[1], [1, 0, 0, 0]) and np.allclose(out[0], tf.qnorm(q[0]))


def test_qconj_n_does_not_modify_its_input(rng):
    q = _quats(rng, 2)
    before = q.copy()
    tf.qconj_n(q)
    assert np.array_equal(q, before)


def test_physx_quaternions_are_reordered_to_wxyz():
    assert np.array_equal(tf.wxyz_from_xyzw([[0.1, 0.2, 0.3, 0.9]]), [[0.9, 0.1, 0.2, 0.3]])


def test_batched_root_twist_matches_the_scalar_one(rng):
    q_root, q_rb = _quats(rng), _quats(rng)
    p_rb, cmd = rng.normal(size=(N, 3)) * 0.3, rng.normal(size=(N, 3))
    out = tf.kinematic_root_twist_n(q_root, p_rb, q_rb, cmd)
    for k in range(N):
        assert np.allclose(out[k], tf.kinematic_root_twist(q_root[k], p_rb[k], q_rb[k], *cmd[k]))


# ------------------------------------------------------------------ IMUs updated together

def _imu() -> Imu:
    imu = Imu.__new__(Imu)  # the maths only; the constructor looks the link up on the stage
    imu.reset()
    return imu


def test_imus_updated_together_read_what_they_read_one_by_one(rng):
    dt = 1 / 60
    together, alone = [_imu() for _ in range(4)], [_imu() for _ in range(4)]
    for _ in range(3):
        q, v, w = _quats(rng, 4), rng.normal(size=(4, 3)), rng.normal(size=(4, 3))
        Imu.update_all(together, q, v, w, dt)
        for k, imu in enumerate(alone):
            imu.update(q[k], v[k], w[k], dt)
        for a, b in zip(together, alone):
            assert all(np.allclose(x, y) for x, y in zip(a.read(), b.read()))


def test_first_update_and_paused_frames_read_no_acceleration():
    imu = _imu()
    imu.update([1, 0, 0, 0], [3.0, 0, 0], [0, 0, 0], 1 / 60)  # no previous velocity: no jump
    assert np.allclose(imu.read()[0], [0, 0, 9.81])
    imu.update([1, 0, 0, 0], [5.0, 0, 0], [0, 0, 0], 0.0)  # dt 0 (paused, or a repeated frame)
    assert np.allclose(imu.read()[0], [0, 0, 9.81])


# ------------------------------------------------------------------ gated lidar schedule

def test_ready_does_not_consume_and_advance_does():
    rate = Rate(10)
    assert rate.ready(0.0) and rate.ready(0.0)  # a gated lidar may need another frame for its rays
    rate.advance(0.0)
    assert not rate.ready(0.05) and rate.ready(0.1)


def test_a_late_scan_does_not_cause_a_burst():
    rate = Rate(10)
    rate.advance(0.0)
    rate.advance(0.35)  # published late (rays arrived a few frames after it was due)
    assert not rate.ready(0.36)  # the schedule does not try to catch up on the missed slots


def test_frames_to_arm_a_gated_lidar_ahead():
    """ros_io arms a gated sensor on the frame before its scan is due, so that frame casts the rays."""
    rate, frame = Rate(10), 1 / 60
    rate.advance(0.0)
    armed = [k for k in range(1, 12) if not rate.ready(k * frame) and rate.next - k * frame <= frame + 1e-6]
    assert armed == [5]  # due at frame 6 (0.1 s)


# ------------------------------------------------------------------ service requests from the executor

def _rosio() -> RosIO:
    io = RosIO.__new__(RosIO)  # the queue only; the constructor makes the rclpy node
    io._requests = queue.Queue()
    return io


def _request(io, timeout=5.0):
    out = {}
    thread = threading.Thread(target=lambda: out.update(r=io._on_request("export_layout", SimpleNamespace(),
                                                                          timeout)))
    thread.start()
    return thread, out


def _serve_until_answered(io, handlers, thread):
    while thread.is_alive():
        io.serve(handlers)
        thread.join(0.01)


def test_requests_are_answered_by_the_main_loop():
    io = _rosio()
    thread, out = _request(io)
    _serve_until_answered(io, {"export_layout": lambda: (True, "wrote 2 pose(s)")}, thread)
    assert (out["r"].success, out["r"].message) == (True, "wrote 2 pose(s)")


def test_a_failing_handler_answers_with_the_reason():
    io = _rosio()
    thread, out = _request(io)

    def broken():
        raise ValueError("no scenario file")
    _serve_until_answered(io, {"export_layout": broken}, thread)
    assert not out["r"].success and out["r"].message == "ValueError: no scenario file"


def test_an_unserved_request_times_out():
    io = _rosio()
    thread, out = _request(io, timeout=0.05)
    thread.join(2)
    assert not out["r"].success and "did not answer within 0.05 s" in out["r"].message


# ------------------------------------------------------------------ MDL closure

MDL_URL = "https://host/Assets/Isaac/6.0/NVIDIA/Materials/Base/Wood/Oak.mdl"


def test_mdl_relative_modules_and_textures_are_followed():
    text = """mdl 1.6;
import ::anno::*;
using ::base import *;
using .::OmniUe4Base import *;
import ..::Templates::Lib::*;
import ..::Templates::Other::helper;
export material Oak() = OmniUe4Base(
    albedo: texture_2d("./Textures/oak_albedo.png", ::tex::gamma_srgb),
    normal: texture_2d("Textures/oak_normal.png"),
    rough: texture_2d("/Materials/Shared/rough.png"));
"""
    base = "https://host/Assets/Isaac/6.0/NVIDIA/Materials/Base/"
    assert mdl_dependencies(MDL_URL, text) == {
        base + "Wood/OmniUe4Base.mdl",
        base + "Templates/Lib.mdl",
        base + "Templates/Other.mdl",
        base + "Wood/Textures/oak_albedo.png",
        base + "Wood/Textures/oak_normal.png",
    }  # ::anno / ::base come from the renderer, "/..." paths from its search paths


def test_mdl_without_relative_imports_has_no_dependencies():
    assert mdl_dependencies(MDL_URL, "mdl 1.4;\nimport ::df::*;\nexport material M() = material();\n") == set()
