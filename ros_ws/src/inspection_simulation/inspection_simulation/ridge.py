"""Fit a raised weld in native depth units, robust to tilt and missing returns."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Ridge:
    axis: str
    centre: float
    slope: float
    support: float
    scatter: float


def fit(depth, axis='vertical'):
    """Estimate the line at the image midpoint. No return means insufficient evidence."""
    if axis == 'horizontal':
        depth = depth.T
    height, width = depth.shape
    # Stay clear of the hose at the bottom and the outer image boundaries.
    rows = np.linspace(.12*height, .78*height, 21).astype(int)
    yy = rows-(height-1)/2
    z = depth[rows, ::2].astype(np.float32)
    good = np.isfinite(z) & (z > 0)
    if good.mean() < .27:
        return None
    median = np.median(z[good])
    good &= (z > median*.76) & (z < median*1.24)
    z = np.where(good, z/median, 0.)
    # Estimate a local baseline from the flanks of the weld. Reject gaps and
    # abrupt jumps much larger than a bead, such as the robot's cable.
    z = cv2.medianBlur(z, 3)
    shift = max(3, round(.085*width/2))
    left, right = np.roll(z, shift, 1), np.roll(z, -shift, 1)
    valid = good & (z > 0) & (left > 0) & (right > 0) & (abs(left-right) < .05)
    valid[:, :shift] = valid[:, -shift:] = False
    prominence = (left+right)/2-z
    strength = np.where(valid & (prominence > .009) & (prominence < .085),
                        np.minimum(prominence, .045), 0.).astype('f')
    score = cv2.blur(strength, (max(5, round(.045*width/2)), 1))
    centres = []
    for y, line in zip(yy, score):
        peak = line.argmax()
        if line[peak] < .008:
            continue
        bins = np.where((line > .45*line[peak]) &
                        (abs(np.arange(len(line))-peak) < .05*width))[0]
        centres.append((y, 2*np.average(bins, weights=line[bins])))
    if len(centres) < 9:
        return None
    y, x = np.asarray(centres).T
    # Deterministic consensus over all pairs of row centres.
    i, j = np.triu_indices(len(y), 1)
    slope = (x[i]-x[j])/(y[i]-y[j])
    intercept = x[i]-slope*y[i]
    residuals = abs(x-(slope[:, None]*y+intercept[:, None]))
    votes = (residuals < .018*width) & (abs(slope[:, None]) < .65)
    use = votes[np.argmax(votes.sum(axis=1))]
    if use.sum() < 9 or np.ptp(y[use]) < .32*height:
        return None
    slope, centre = np.polyfit(y[use], x[use], 1)
    scatter = np.sqrt(np.mean((x[use]-slope*y[use]-centre)**2))
    return Ridge(axis, float(centre), float(slope), float(use.mean()*len(use)/len(rows)),
                 float(scatter))


def detect(depth):
    candidates = [fit(depth, a) for a in ('vertical', 'horizontal')]
    return max((c for c in candidates if c), key=lambda c: c.support, default=None)


def marker(rgb):
    """Flag broad dark tape-like targets for review, never as structural cracks."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    h, w = gray.shape
    threshold = min(72, np.percentile(gray[::6, ::6], 60)*.66)
    mask = (cv2.blur(gray, (5, 5)) < threshold).astype('uint8')
    mask[int(.78*h):] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), 'u1'))
    candidates = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, width, height = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if not (.16*w < width < .67*w and .055*h < height < .32*h):
            continue
        if not (.04*w < x and x+width < .96*w and .015*h < y and y+height < .78*h):
            continue
        if width/height < 1.45 or area < .46*width*height:
            continue
        if area < .016*h*w or area < .72*cv2.contourArea(cv2.convexHull(contour)):
            continue
        candidates.append((area, (x, y, width, height)))
    return max(candidates)[1] if candidates else None


def repeated(previous, current):
    """Require spatial persistence over consecutive RGB frames to suppress shadows."""
    if previous is None or current is None:
        return False
    x, y, w, h = previous
    a, b, c, d = current
    horizontal = min(x+w, a+c)-max(x, a)
    vertical = min(y+h, b+d)-max(y, b)
    return horizontal > .50*min(w, c) and vertical > .20*min(h, d)
