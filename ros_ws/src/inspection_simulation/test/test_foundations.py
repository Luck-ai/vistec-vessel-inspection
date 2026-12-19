"""Geometry, drive and sensor checks for the manual simulator."""

from math import cos, hypot, pi, radians, sin
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from inspection_simulation.localization import Estimate
from inspection_simulation.motion import (
    AXLE_RADIUS,
    MAX_STEER_PER_M,
    Motion,
    RADIUS,
    STEER_RATE,
    WHEEL_RADIUS,
)
from inspection_simulation.optics import Camera, lidar, LIDAR_RADIUS, opening
import numpy as np
import pytest


def test_climb():
    m = Motion(steering=pi/2)
    for _ in range(5000):
        assert m.step(0, 0.05, 0.02)
        assert hypot(*m.position()[1:]) == pytest.approx(AXLE_RADIUS)
    assert m.angle == pytest.approx(5/RADIUS)


def test_rolling_and_slip():
    m = Motion()
    m.step(0, 0, 0.02)
    assert m.steering == m.spin == 0
    m.step(0.05, 0, 0.02, 0.1)
    assert m.depth == pytest.approx(1.3009)
    assert m.spin * WHEEL_RADIUS == pytest.approx(0.001)
    m.step(0, 0.05, 0.02)
    assert m.steering > 0 and m.spin * WHEEL_RADIUS == pytest.approx(0.002)


def test_speed_coupled_steering():
    m = Motion()
    m.step(0, 1e-5, 0.02)
    assert abs(m.steering) <= MAX_STEER_PER_M * 1e-5 * 0.02 + 1e-9
    m = Motion()
    m.step(0, 0.05, 0.02)
    assert m.steering == pytest.approx(STEER_RATE * 0.02)


def test_boundaries():
    for m, direction in [(Motion(0.27), -1), (Motion(5.73), 1), (Motion(1.420, pi/2), 1)]:
        assert not m.step(direction*0.05, 0, 0.02)
        assert m.spin == m.steering == 0
        assert m.step(-direction*0.05, 0, 0.02)


def test_lidar():
    m = Motion()
    x, y, z = lidar(m, np.random.default_rng(1), False).T
    x = x + m.depth
    z = z - LIDAR_RADIUS
    caps = np.isclose(x, 0, atol=1e-6) | np.isclose(x, 6)
    assert caps.any() and (~caps).any()
    assert not opening(x, y, z).any()
    assert np.allclose(np.hypot(y, z)[~caps], RADIUS)


def test_camera():
    share = Path(get_package_share_directory('inspection_description'))
    cam = Camera(share / 'meshes' / 'cracks.stl')
    rgb, depth = cam.render(Motion(0.77), np.random.default_rng(1), False)
    assert rgb.shape == (240, 320, 3)
    assert (rgb[:, :, 0] < 25).sum() > 50
    assert depth[120, 160] == pytest.approx(0.070, abs=0.0001)
    assert depth[120, 120] > 0.073


def test_scan_nonzero_yaw():
    m = Motion(depth=1.3)
    points = lidar(m, np.random.default_rng(7), False)
    yaw = radians(5.0)
    c, s = cos(yaw), sin(yaw)
    rot = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    rotated = points @ rot.T
    est = Estimate()
    est.gravity = 0.0
    est.scan(rotated, 0.0)
    assert est.ready
    assert abs(est.yaw - yaw) < radians(0.5)
    assert abs(est.x - m.depth) < 0.01


def test_imu_large_roll_recovery():
    est = Estimate()
    est.ready = True
    est.u = radians(10.0) * RADIUS
    est.imu(np.array([0.0, 0.0, 9.81]), np.zeros(3), 0.02)
    assert abs(est.u / RADIUS) < radians(10.0)
