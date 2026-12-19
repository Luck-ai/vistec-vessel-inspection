"""Accelerated, deterministic closed-loop replay using the same sensor models."""

from copy import copy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np

from .localization import Estimate
from .motion import MAX_STEER_PER_M, Motion, WHEEL_RADIUS
from .navigation import Driver, LONG, RING
from .optics import Camera, lidar
from .samples import sample
from .survey import Survey


def drive(mode, goal=None, seed=42, slip=.03, survey=None, callback=None):
    cv2.setNumThreads(1)
    camera = Camera(Path(get_package_share_directory('inspection_description'))
                    / 'meshes/cracks.stl')
    m, e, driver = Motion(), Estimate(), Driver()
    survey = survey or Survey()
    vel, rng = np.zeros(3), np.random.default_rng(seed)
    command = (0., 0.)
    log = []
    dt = .02
    violations = 0
    for tick in range(22000):
        t = tick*dt
        prev = copy(m)
        m.step(*command, dt, slip)
        d_steer = abs(m.steering - prev.steering)
        d_roll = abs(m.spin - prev.spin) * WHEEL_RADIUS
        violations += int(d_steer > MAX_STEER_PER_M * d_roll + 1e-9)
        angles, rates, acc, gyro, vel = sample(m, prev, dt, vel, rng, True)
        e.encoders(angles[::2], rates[1::2], dt)
        e.imu(acc, gyro, dt)
        if tick % 5 == 0:
            e.scan(lidar(m, rng, True), t)
        if tick % 5 == 2:
            rgb, depth = camera.render(m, rng, True)
            survey.observe(rgb, depth, e.pos, t)
            if tick == 52:
                driver.start(e.pos, t, mode, goal)
            log.append([t, m.depth, m.angle, e.x, e.u, e.yaw, *e.wheel,
                        float(mode in survey.offsets), float(driver.status == 'Tracking')])
            if callback and (tick % 25 == 2):
                callback(e, survey, driver, t)
        if tick % 2 == 0:
            command = driver.update(e.pos, t, survey.offsets, t-e.last_fix < .7)
        if tick > 52 and not driver.mode:
            break
    print(mode, driver.status, round(t, 2), e.pos, driver.goal, len(survey.records), flush=True)
    return np.array(log), e, survey, driver, violations


if __name__ == '__main__':
    for kind in ('Point', LONG, RING):
        drive(kind, (3.2, 2.6))
