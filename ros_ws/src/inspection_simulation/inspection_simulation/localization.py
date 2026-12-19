"""Known-cylinder localization and incremental mapping without simulator poses."""

from math import atan2, cos, hypot, pi, remainder, sin

import numpy as np

from .motion import AXLE_RADIUS, RADIUS, WHEEL_RADIUS
from .optics import LIDAR_RADIUS

# Wheel centres in the chassis frame, ordered as the encoder message.
MODULE_X = np.array([.12, .12, -.12, -.12])
MODULE_Y = np.array([.112, -.112, .112, -.112])


def pose(x, u, yaw):
    """XYZ and quaternion xyzw. Apply local heading, then roll around tank X."""
    a = u/RADIUS
    c, s = cos(a/2), sin(a/2)
    h, k = cos(yaw/2), sin(yaw/2)
    return (x, AXLE_RADIUS*sin(a), -AXLE_RADIUS*cos(a)), (s*h, -s*k, c*k, c*h)


class Estimate:
    """Wheel baseline and complementary fusion share a sensor-derived start."""

    def __init__(self):
        self.x = self.u = self.yaw = 0.
        self.wheel = np.zeros(3)
        self.gravity = None
        self.ready = False
        self.last_fix = -1e9
        self.cloud = {}
        self.last_map = -1e9
        self.trace = []

    @property
    def pos(self):
        return self.x, self.u

    def encoders(self, steer, rates, dt):
        if not self.ready or not 0 < dt < 0.3:
            return
        dx = rates*WHEEL_RADIUS*np.cos(steer)
        dy = rates*WHEEL_RADIUS*np.sin(steer)
        # Least-squares twist for four symmetric modules.
        turn = (MODULE_X @ dy - MODULE_Y @ dx) / (
            MODULE_X @ MODULE_X + MODULE_Y @ MODULE_Y)
        a, b = dx.mean()*dt, dy.mean()*dt
        h = self.wheel[2]
        self.wheel += [a*cos(h)-b*sin(h), b*cos(h)+a*sin(h), turn*dt]
        self.x += a*cos(self.yaw)-b*sin(self.yaw)
        self.u += .25*(b*cos(self.yaw)+a*sin(self.yaw))
        self.yaw += .25*turn*dt

    def imu(self, acc, gyro, dt):
        if self.ready and 0 < dt < .3:
            self.u += .75*gyro[0]*dt*RADIUS
            self.yaw += .75*gyro[2]*dt
        if abs(hypot(acc[1], acc[2])-9.81) < .16:
            a = atan2(acc[1], acc[2])
            self.gravity = a
            if self.ready:
                residual = remainder(a-self.u/RADIUS, 2*pi)
                if abs(residual) < .35:
                    self.u += RADIUS*.055*max(-.07, min(.07, residual))

    def scan(self, points, now):
        if self.gravity is None:
            return
        # Only end caps can generate returns well inside the cylinder radius.
        x, y, z = points.T
        ends = np.hypot(y, z-LIDAR_RADIUS) < RADIUS-.09
        observed = np.where(x[ends] < 0, -x[ends], 6-x[ends])
        if len(observed) < 32:
            return
        fix = float(np.median(observed))
        y_ends = y[ends]
        # Wide coarse band keeps tilted end-cap returns up to ~12 deg yaw.
        coarse = np.abs(observed - fix) < .25
        if coarse.sum() < 30:
            return
        y_mean = y_ends[coarse].mean()
        lat0 = y_ends[coarse] - y_mean
        if lat0 @ lat0 < 1:
            return
        c0 = observed[coarse].mean()
        slope = float((lat0 @ (observed[coarse] - c0)) / (lat0 @ lat0))
        resid = observed - (c0 + slope * (y_ends - y_mean))
        keep = np.abs(resid) < .04
        if keep.sum() < 30:
            return
        # Estimate orientation and y=0 depth from the refined end-plane line.
        y_keep = y_ends[keep]
        obs_keep = observed[keep]
        lateral = y_keep - y_keep.mean()
        denom = lateral @ lateral
        if denom < 1:
            return
        slope = float((lateral @ obs_keep) / denom)
        fix = float(np.mean(obs_keep - slope * y_keep))
        if not 0 < fix < 6:
            return
        heading = atan2(-slope, 1.0)
        if not self.ready:
            self.x, self.u, self.yaw = fix, self.gravity*RADIUS, heading
            self.wheel[:] = (self.x, self.u, self.yaw)
            self.ready = True
        elif abs(self.x-fix) > .18:
            return
        else:
            self.x += .42*(fix-self.x)
            self.yaw += .2*(heading-self.yaw)
        self.last_fix = now
        if now-self.last_map < .39:
            return
        self.last_map = now
        self.trace.append(self.pos)
        a = self.u/RADIUS
        c, s = cos(a), sin(a)
        h, k = cos(self.yaw), sin(self.yaw)
        # Transform LiDAR returns into the tank frame, one sample per 5 cm voxel.
        yy = k*x+h*y
        zz = z-LIDAR_RADIUS
        cloud = np.column_stack((self.x+h*x-k*y, yy*c-zz*s, yy*s+zz*c))[::3]
        self.cloud.update(zip(map(tuple, np.rint(cloud/.05).astype(np.int16)), cloud))

    def points(self):
        return np.array(list(self.cloud.values()), dtype='<f4').reshape(-1, 3)
