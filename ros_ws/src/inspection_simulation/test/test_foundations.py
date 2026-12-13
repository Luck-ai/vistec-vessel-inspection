"""Geometry, drive and sensor checks for the manual simulator."""

from math import hypot, pi
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from inspection_simulation.motion import AXLE_RADIUS, Motion, RADIUS, WHEEL_RADIUS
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
