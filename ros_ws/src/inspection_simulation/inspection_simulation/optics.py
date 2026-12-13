"""Simplified ray models of the Blender vessel. All distances are metres."""

from math import cos, sin

import cv2
import numpy as np

from .motion import AXLE_RADIUS, RADIUS

WIDTH, HEIGHT, FOCAL = 320, 240, 200.0
CX, CY = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
CAMERA_RADIUS = AXLE_RADIUS - 0.0219
LIDAR_RADIUS = AXLE_RADIUS - 0.13


def opening(x, y, z):
    return (y > 0) & ((x - 2.0)**2 + z**2 < 0.30**2)


def lidar(m, rng, noise, count=4096):
    """Intersect rays with the shell and both caps in the rotating lidar frame."""
    az = rng.uniform(-np.pi, np.pi, count)
    el = np.deg2rad(rng.uniform(-7, 52, count))
    dx = np.cos(el) * np.cos(az)
    dy = np.cos(el) * np.sin(az)
    dz = np.sin(el)
    r = LIDAR_RADIUS
    a = dy**2 + dz**2
    b = r * dz
    wall = (b + np.sqrt(b*b + a * (RADIUS**2 - r*r))) / np.maximum(a, 1e-12)
    cap = np.where(dx > 0, 6.0 - m.depth, -m.depth) / np.where(dx == 0, 1e-12, dx)
    distance = np.minimum(wall, cap)
    y, z = dy * distance, dz * distance - r
    c, s = cos(m.angle), sin(m.angle)
    hole = opening(m.depth + dx * distance, y*c - z*s, y*s + z*c)
    valid = (distance > 0.1) & ~hole
    if noise:
        distance += rng.normal(0, 0.01, count)
    return (np.stack([dx, dy, dz], axis=1) * distance[:, None])[valid].astype('<f4')


class Camera:
    """Downward pinhole camera. Project the crack meshes, never the evaluation JSON."""

    def __init__(self, mesh):
        stl = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
        self.cracks = np.fromfile(mesh, dtype=stl, offset=84)['vertices'].copy()
        rows, cols = np.indices((HEIGHT, WIDTH), dtype=np.float32)
        self.right, self.down = (cols-CX)/FOCAL, (rows-CY)/FOCAL
        self.light = np.exp(-1.1 * (self.right**2 + self.down**2))

    def render(self, m, rng, noise):
        c, s = cos(m.angle), sin(m.angle)
        x0 = m.depth + 0.21
        # Camera +Z points outward, image right is robot -Y, down is -X.
        r = CAMERA_RADIUS
        a = 1 + self.right**2
        depth = (RADIUS**2 - r*r) / (np.sqrt(r*r + a*(RADIUS**2-r*r)) + r)
        x = x0 - self.down * depth
        y = (r+depth)*s - self.right*depth*c
        z = -(r+depth)*c - self.right*depth*s
        # Two raised beads, radius 6 mm, centre 2 mm below the steel.
        along = np.where(z < 0, abs(y), 10.0)
        d = np.minimum(along, abs(x - 3.6))
        bead = np.maximum(0, np.sqrt(np.maximum(0, 0.006**2 - d*d)) - 0.002)
        depth -= bead
        gray = self.light * (148 + bead * 19500)
        # Perspective-project triangles within the small camera footprint.
        points = self.cracks
        u = -points[:, :, 1]*c - points[:, :, 2]*s
        v = x0 - points[:, :, 0]
        w = points[:, :, 1]*s - points[:, :, 2]*c - r
        keep = ((w > 0) & (abs(u) < 0.07) & (abs(v) < 0.06)).any(axis=1)
        if keep.any():
            uv = np.stack([CX + FOCAL*u[keep]/w[keep], CY + FOCAL*v[keep]/w[keep]], axis=2)
            for triangle in np.rint(uv).astype(np.int32):
                cv2.fillConvexPoly(gray, triangle, 17)
        if noise:
            gray += rng.normal(0, 3, gray.shape)
            depth += rng.normal(0, 0.00025, depth.shape)
        missing = opening(x, y, z)
        gray[missing] = 0
        depth[missing] = np.nan
        rgb = cv2.cvtColor(np.clip(gray, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2RGB)
        return rgb, depth.astype('<f4')
