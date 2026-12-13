"""Plan on the unrolled wall. Coordinates are depth and leftward arc in metres."""

import ctypes
from math import hypot, pi, remainder
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np

from .motion import MAX_SPEED, RADIUS

PERIOD = 2*pi*RADIUS
STEP = 0.025
MARGIN = 0.30
HOLE = 0.65
LONG = 'Length weld'
RING = 'Ring weld'


def near(u, reference):
    return reference + remainder(u - reference, PERIOD)


def distance(a, b):
    return hypot(a[0] - b[0], remainder(a[1] - b[1], PERIOD))


def plan(start, target):
    """Search two windings using Nav2. Preserve continuous arc across the seam."""
    x, u = start
    gx, gu = target
    if not (MARGIN <= gx <= 6-MARGIN and distance(target, (2, PERIOD/4)) > HOLE+0.025):
        raise ValueError('Goal too close to the opening or an end cap')
    if distance(start, target) < 0.018:
        return [target]
    lib = Path(get_package_prefix('inspection_navfn')) / 'lib/libinspection_navfn.so'
    route = ctypes.CDLL(str(lib)).route
    route.argtypes = ([np.ctypeslib.ndpointer(np.uint8, flags='C_CONTIGUOUS')] +
                      [ctypes.c_int]*6 + [np.ctypeslib.ndpointer(np.float32), ctypes.c_int])
    width, half = 241, 324
    xx = np.arange(width)*STEP
    uu = np.arange(-half, half+1)*STEP + u
    dy = (uu[:, None] + PERIOD/4) % PERIOD - PERIOD/2
    clearance = np.hypot(xx-2, dy) - HOLE
    grid = np.clip((0.14-clearance)*600, 0, 100).astype(np.uint8)
    grid[(clearance <= 0) | (xx < 0.295) | (xx > 5.705)] = 254
    output = np.empty((3000, 2), dtype=np.float32)
    delta = remainder(gu-u, PERIOD)
    candidates = []
    for arc in (delta, delta-PERIOD if delta >= 0 else delta+PERIOD):
        if candidates and abs(arc) >= candidates[0][0]:
            break
        n = route(grid, width, len(uu), round(x/STEP), half, round(gx/STEP),
                  half+round(arc/STEP), output, len(output))
        if n < 1:
            continue
        points = output[:n].astype(float)*STEP
        points[:, 1] += u-half*STEP
        points = np.vstack([start, points, [gx, u+arc]])
        length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
        candidates.append((length, points.tolist()))
    if not candidates:
        raise ValueError('No route. Move clear of the boundary or reset.')
    return min(candidates, key=lambda item: item[0])[1]


class Driver:
    """Stop on missing measurements or persistent lack of progress."""

    def __init__(self):
        self.path = []
        self.mode = ''
        self.status = 'Ready'
        self.goal = None

    def stop(self, reason):
        self.status = reason
        self.mode = ''
        self.path = []
        return (0., 0.)

    def start(self, pos, now, mode, goal=None):
        self.stop('Planning')
        x, u = pos
        if mode == LONG:
            goal = (0.32, near(0, u))
        if mode == RING:
            goal = (3.39, near(0, u))
        self.path = plan(pos, goal)
        self.mode, self.goal = mode, self.path[-1]
        self.status = 'Approach' if mode in (LONG, RING) else 'Driving'
        self.anchor, self.since = pos, now
        self.lost = None

    def update(self, pos, now, offsets, healthy=True):
        if not self.mode:
            return (0., 0.)
        if not healthy:
            return self.stop('Stopped • stale sensors or lost position')
        x, u = pos
        if distance(pos, self.anchor) > 0.012:
            self.anchor, self.since = pos, now
        elif now-self.since > 3:
            return self.stop('Stopped • no progress')
        if self.path:
            if distance(pos, self.goal) < 0.009:
                self.path = []
                if self.mode not in (LONG, RING):
                    return self.stop('Arrived')
                self.status = 'Tracking'
                self.align_until = now + 1.3
                self.goal = (5.68, self.goal[1]) if self.mode == LONG else (
                    3.39, self.goal[1]+PERIOD)
            else:
                while len(self.path) > 1 and distance(pos, self.path[0]) < 0.085:
                    self.path.pop(0)
                a, b = self.path[0]
                dx, du = a-x, near(b, u)-u
                speed = min(MAX_SPEED, distance(pos, self.goal)*2)
                scale = speed/max(1e-6, hypot(dx, du))
                return dx*scale, du*scale
        remaining = self.goal[0]-x if self.mode == LONG else self.goal[1]-u
        if remaining < 0.006:
            return self.stop('Weld complete')
        error = offsets.get(self.mode)
        if error is None:
            if self.lost is None:
                self.lost = now
            if now-self.lost > 0.6:
                return self.stop('Stopped • weld lost')
            return (0., 0.)
        self.lost = None
        # Slow down when steering onto a bead to keep the camera over it.
        along = min(0.045, 2*remaining)
        cross = float(np.clip(3*error, -0.027, 0.027))
        if now < self.align_until:
            along = .007
            cross = 0.
        if abs(error) > 0.009:
            along = min(along, 0.018)
        return (along, cross) if self.mode == LONG else (cross, along)
