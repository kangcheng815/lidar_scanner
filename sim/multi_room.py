"""A furnished synthetic room scanned from several places, with the real scanner's faults.

The LD14P reports its angle before the triangulation correction, sweeps a shallow cone,
leans in its bracket and has range noise; the turntable drifts; each station stands at
another x, y, height and heading and is not level. Everything the board corrects is
therefore present in the raw samples, and the true pose of every station is known.
"""
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gen_scan_table import one_way

ROLL, LATERAL, OFFSET = math.radians(0.61), 2.0, 0.0
LEAN, CONE = math.radians(-1.58), math.radians(-0.99)
FAR = 8000


@dataclass
class Station:
    x: float                  # mm, floor position in the room
    y: float
    height: float             # mm, sensor above the floor
    heading: float            # degrees, room direction of the start mark
    tilt: tuple = (0.0, 0.0)  # degrees, slope of the base along its own x and y
    drift: float = 0.0        # degrees, largest smooth turntable angle error
    clockwise: bool = True


# (x, y, z) lower and upper corner in mm. The first box is the room itself.
ROOM = [((-3600, -2700, 0), (4300, 3400, 3350)),
        ((-3600, 2300, 0), (-1500, 3400, 3350)),      # shaft: the room is not a rectangle
        ((3300, -2700, 0), (4300, -1500, 2300)),      # wardrobe
        ((-3600, -2700, 0), (-3150, -700, 2100)),     # bookcase
        ((900, 3000, 0), (2500, 3400, 1900)),         # shelf
        ((1600, -900, 0), (2900, 100, 740)),          # table
        ((-900, -2700, 0), (300, -2000, 850)),        # sideboard
        ((-2300, 700, 0), (-1800, 1200, 1100)),       # crate
        ((1450, 1500, 0), (1750, 1800, 3350)),        # column
        ((700, 1100, 2900), (1500, 2100, 3350))]      # air conditioner
STATIONS = [Station(0, 0, 1300, 0, (0.6, 1.2), 0.4),
            Station(-1300, -900, 950, 9, (-0.8, 0.5), 0.4),
            Station(2700, 1900, 1550, -14, (0.3, -1.0), 0.4),
            Station(700, -1500, 1150, 171, (-0.5, -0.4), 0.4)]


def shift(r):
    """Angle error of the raw LD14P samples, radians (SlTransform in LDROBOT's SDK)."""
    return np.arctan((0.11923*r - 18.975571) / (r + 5.9))


def upright(tilt):
    a, b = (math.sin(math.radians(v)) for v in tilt)
    n = math.sqrt(1 - a*a - b*b)
    return np.array(((1 - a*a/(1+n), -a*b/(1+n), a), (-a*b/(1+n), 1 - b*b/(1+n), b), (-a, -b, n)))


def turn(degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def cast(origin, ray, room=ROOM):
    """First hit along each ray: distance in units of the ray, and the box index."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inverse = 1 / np.where(np.abs(ray) < 1e-12, 1e-12, ray)
        best, face = np.full(len(ray), np.inf), np.zeros(len(ray), int)
        for i, (low, high) in enumerate(room):
            a, b = (np.array(low) - origin)*inverse, (np.array(high) - origin)*inverse
            near, far = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            t = far if i == 0 else np.where((near <= far) & (near > 0), near, np.inf)
            closer = t < best
            best[closer], face[closer] = t[closer], i
    return best, face


def sweep(station, rng, planes=401, count=667, room=ROOM, steps=None, theta=None):
    """Raw samples of one scan: theta (0.01 deg), range (mm), strength, station number."""
    if steps is None:
        steps = [math.tau*p/4096 for p, _, _ in one_way(4096, planes)]
    alpha = np.repeat(steps, count)
    k = np.repeat(np.arange(len(steps)), count)
    wave = station.drift * np.sin(math.pi * np.arange(len(steps)) / max(1, len(steps)-1) * 1.5 + 0.4)
    alpha = alpha + np.radians(wave - wave[0])[k]
    if theta is None:
        theta = np.floor((np.arange(len(alpha)) * 36000/count + rng.uniform(0, 36000)) % 36000).astype(int)
    sign = 1 if station.clockwise else -1
    s, c, zero = np.sin(alpha), np.cos(alpha), np.zeros(len(alpha))
    along = np.column_stack((sign*s, c, zero))           # in the laser plane, horizontal
    behind = np.column_stack((-c, sign*s, zero))         # out of the laser plane
    up = np.array((0, 0, 1.0))
    body = turn(station.heading) @ upright(station.tilt)
    origin = np.array((station.x, station.y, station.height)) + (OFFSET*along + LATERAL*behind) @ body.T
    r = np.full(len(alpha), 2000.0)
    for _ in range(4):                                   # the angle error depends on the range
        t = np.radians(theta/100) - shift(r) - ROLL
        ray = (np.sin(t)[:, None]*along + np.cos(t)[:, None]*(up + LEAN*behind) + CONE*behind) @ body.T
        r, face = cast(origin, ray, room)
        r = np.clip(r, 100, 12000)
    r = r + rng.normal(0, 3 + 0.002*r)
    r[rng.random(len(r)) < 0.01] = 0
    r = np.where((r > FAR) | (r < 150), 0, np.rint(r)).astype(int)
    strength = np.where(face == 0, 180, 110)
    return theta, r, strength, k


def true_pose(first, other):
    """Position (mm) and heading (deg) of another station in the first one's frame."""
    c, s = math.cos(math.radians(first.heading)), math.sin(math.radians(first.heading))
    dx, dy = other.x - first.x, other.y - first.y
    return c*dx + s*dy, -s*dx + c*dy, (other.heading - first.heading + 180) % 360 - 180
