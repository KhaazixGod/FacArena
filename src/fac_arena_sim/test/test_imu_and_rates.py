import math

import numpy as np

from fac_arena_sim import transforms as tf
from fac_arena_sim.ros_io import Rate
from fac_arena_sim.sensors import Imu


def _imu() -> Imu:
    imu = Imu.__new__(Imu)  # the maths only; the constructor looks the link up on the stage
    imu.reset()
    return imu


def test_imu_at_rest_reads_gravity_reaction():
    imu = _imu()
    level = np.array([1.0, 0.0, 0.0, 0.0])
    for _ in range(3):
        imu.update(level, np.zeros(3), np.zeros(3), 1 / 120)
    acc, gyro, orient = imu.read()
    assert np.allclose(acc, [0, 0, 9.81]) and np.allclose(gyro, 0) and np.allclose(orient, level)


def test_imu_tilted_sees_gravity_in_its_own_frame():
    imu = _imu()
    rolled = np.array([math.cos(math.pi / 4), math.sin(math.pi / 4), 0.0, 0.0])  # 90 deg about x
    imu.update(rolled, np.zeros(3), np.zeros(3), 1 / 120)
    acc, _, _ = imu.read()
    assert np.allclose(acc, [0, 9.81, 0], atol=1e-9)  # world up is the sensor's +y


def test_imu_acceleration_and_turn_rate_in_sensor_frame():
    imu = _imu()
    q = tf.quat_from_yaw(math.pi / 2)  # sensor x points along world y
    dt = 0.01
    imu.update(q, np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 0.5]), dt)
    imu.update(q, np.array([0.0, 1.02, 0.0]), np.array([0.0, 0.0, 0.5]), dt)  # 2 m/s^2 along world y
    acc, gyro, _ = imu.read()
    assert np.allclose(acc, [2.0, 0.0, 9.81], atol=1e-9)
    assert np.allclose(gyro, [0.0, 0.0, 0.5])


def test_rate_publishes_at_its_hz_in_sim_time():
    rate = Rate(10)
    frames = [k / 60 for k in range(600)]  # 10 sim seconds of 60 Hz frames
    assert sum(rate.due(t) for t in frames) == 100


def test_rate_restarts_when_the_clock_goes_back():
    rate = Rate(10)
    for k in range(120):
        rate.due(k / 60)
    assert rate.due(0.0)  # reset: the first frame after the jump publishes again
    assert not rate.due(1 / 60)
