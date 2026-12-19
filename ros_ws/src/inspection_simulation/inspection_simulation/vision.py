"""RGB crack traces and orthogonal weld tracking in registered depth."""

from math import atan2, cos, sin

import cv2
import numpy as np

from .motion import RADIUS
from .navigation import LONG, RING
from .optics import CAMERA_RADIUS, CX, CY, FOCAL
from .ridge import fit


def welds(depth):
    """Convert camera ridge centres into correction distances for the simulated mount."""
    offsets = {}
    for mode, axis, centre in [(LONG, 'vertical', CX), (RING, 'horizontal', CY)]:
        ridge = fit(depth, axis)
        if ridge is not None:
            offsets[mode] = (centre-ridge.centre)*.071/FOCAL
    return offsets


def old_welds(depth):
    # The steel bows away from the image centre. Remove its predicted curvature.
    cols = (np.arange(depth.shape[1])-CX)/FOCAL
    r = CAMERA_RADIUS
    expected = (RADIUS**2-r*r)/(np.sqrt(r*r+(1+cols**2)*(RADIUS**2-r*r))+r)
    raised = (expected-depth) > .0016
    offsets = {}
    for mode, axis, centre in [(LONG, 0, CX), (RING, 1, CY)]:
        hits = np.where(raised.mean(axis=axis) > .55)[0]
        if len(hits) >= 4:
            offsets[mode] = (centre-hits.mean())*.071/FOCAL
    return offsets


def traces(rgb):
    """Order narrow dark components along their main axis and smooth the centre."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    mask = cv2.inRange(gray, 1, 39)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    for label in range(1, n):
        x, y, w, h, size = stats[label]
        if size < 100 or max(w, h) < 28:
            continue
        pixels = np.argwhere(labels == label)[:, ::-1].astype(float)
        axis = np.linalg.eigh(np.cov(pixels.T))[1][:, -1]
        t = pixels @ axis
        span = np.ptp(t)
        if size/span > 12:
            continue
        idx = t.argsort()
        ts = t[idx]
        order = pixels[idx]
        bins = [p.mean(axis=0) for p in np.array_split(order, max(2, int(span/6)))]
        start = order[ts <= ts[0] + 1.5].mean(axis=0)
        end = order[ts >= ts[-1] - 1.5].mean(axis=0)
        line = np.array([start, *bins, end])
        yield line, min(x, y, gray.shape[1]-x-w, gray.shape[0]-y-h) > 2


def measure(line, depth, pos):
    """Convert image points into a metric polyline on the steel surface."""
    x, u = pos
    xyz = []
    for col, row in line:
        j, i = int(round(col)), int(round(row))
        patch = depth[max(0, i-2):i+3, max(0, j-2):j+3]
        z = float(np.nanmedian(patch))
        if not .04 < z < .12:
            raise ValueError('No valid depth at trace')
        a = u/RADIUS + atan2((CX-col)*z/FOCAL, CAMERA_RADIUS+z)
        xyz.append([x+.21+(CY-row)*z/FOCAL, RADIUS*sin(a), -RADIUS*cos(a)])
    points = np.asarray(xyz)
    length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
    centre = points.mean(axis=0)
    arc = atan2(centre[1], -centre[2])
    return {
        'x': float(centre[0]), 'u': arc*RADIUS,
        'xyz': [float(centre[0]), RADIUS*sin(arc), -RADIUS*cos(arc)],
        'length_mm': float(length*1000), 'pixels': np.asarray(line).tolist(),
    }
