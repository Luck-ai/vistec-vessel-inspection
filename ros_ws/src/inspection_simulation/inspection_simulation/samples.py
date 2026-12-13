"""Shared inertial and encoder sampling for the ROS and accelerated runs."""

from math import cos, sin

import numpy as np

from .optics import LIDAR_RADIUS


def sample(m, previous, dt, last_velocity, rng, noise):
    rates = np.array([(m.steering-previous.steering)/dt, (m.spin-previous.spin)/dt]*4)
    angles = np.array([m.steering, m.spin]*4, dtype=float)
    if noise:
        angles += rng.normal(0, .001, 8)
        rates += rng.normal(0, .005, 8)
    roll = (m.angle-previous.angle)/dt
    velocity = np.array([(m.depth-previous.depth)/dt, LIDAR_RADIUS*roll, 0.])
    acc = (velocity-last_velocity)/dt
    acc[1] += 9.81*sin(m.angle)
    acc[2] += 9.81*cos(m.angle) + LIDAR_RADIUS*roll**2
    gyro = np.array([roll, 0., 0.])
    if noise:
        acc += rng.normal(0, .03, 3)
        gyro += rng.normal(0, .002, 3)
    return angles, rates, acc, gyro, velocity
