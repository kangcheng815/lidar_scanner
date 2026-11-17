"""Generates a synthetic scanned living room as a stand-in for a real scan.

A 6 m x 5 m x 2.6 m furnished room. Every point gets a colour the way a
colour-calibrated scan would record it: surface colour and texture (wood
planks, rug pattern, books, pictures) times the light falling on it from two
ceiling lamps and the window, with shadows cast by the furniture and darker
corners (ambient occlusion). Output:
    data/room.mem   compact 44-bit point ROM (see tools/pointcloud.py),
                    also split into the banks room_0..3.mem
    data/room.ply   the same points for a PC viewer

The floor strip y = 1100..1700 for x < 2500 and the area near the east wall
around y = 1500..2800 are kept free: the simulation scenarios walk there.

Usage:  python tools/make_room.py [--points 32768] [--seed 1]
"""
import argparse
import math
import os

import numpy as np

from pointcloud import ROM_POINTS, ROM_UNIT, pack_rom, write_ply, write_rom

ROOM_X, ROOM_Y, ROOM_Z = 6000, 5000, 2600


def rgb(r, g, b):
    return np.array([r, g, b], dtype=float)


# ------------------------------------------------------------------ textures
def _noise2(a, b, scale, seed):
    """Smooth value noise in [-1, 1] over two coordinates."""
    rng = np.random.default_rng(seed)
    grid = rng.uniform(-1, 1, (64, 64))
    fa, fb = a / scale, b / scale
    ia, ib = np.floor(fa).astype(int), np.floor(fb).astype(int)
    ta, tb = fa - ia, fb - ib
    ta, tb = ta * ta * (3 - 2 * ta), tb * tb * (3 - 2 * tb)
    g = lambda i, j: grid[i % 64, j % 64]
    top = g(ia, ib) * (1 - ta) + g(ia + 1, ib) * ta
    bot = g(ia, ib + 1) * (1 - ta) + g(ia + 1, ib + 1) * ta
    return top * (1 - tb) + bot * tb


def _hash(*ints):
    h = np.zeros_like(ints[0], dtype=np.int64)
    for k, v in enumerate(ints):
        h = (h ^ (np.asarray(v, dtype=np.int64) * (0x9E3779B1 + 7919 * k))) * 0x85EBCA6B
        h &= 0xFFFFFFFF
    return (h % 10007) / 10007.0


def tex_floor(p):
    """Oak planks along X, 180 mm wide, 1.2 m long, staggered, with grain."""
    row = (p[:, 1] // 180).astype(int)
    shift = (row * 437) % 1200
    col = ((p[:, 0] + shift) // 1200).astype(int)
    tint = 0.85 + 0.3 * _hash(row, col)
    grain = 0.07 * np.sin(p[:, 1] * 0.25 + 3 * _noise2(p[:, 0], p[:, 1], 300, 1)) \
        + 0.05 * _noise2(p[:, 0], p[:, 1] * 4, 120, 2)
    seam = ((p[:, 1] % 180) < 8) | (((p[:, 0] + shift) % 1200) < 8)
    k = (tint + grain) * np.where(seam, 0.85, 1.0)
    return rgb(0.66, 0.46, 0.28) * k[:, None]


RUG = (2000, 4400, 2700, 4000)


def tex_rug(p):
    x0, x1, y0, y1 = RUG
    d_edge = np.minimum.reduce([p[:, 0] - x0, x1 - p[:, 0], p[:, 1] - y0, y1 - p[:, 1]])
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    diamond = (np.abs(p[:, 0] - cx) / 900 + np.abs(p[:, 1] - cy) / 420) < 1
    rings = ((np.abs(p[:, 0] - cx) / 900 + np.abs(p[:, 1] - cy) / 420) * 6).astype(int) % 2
    out = np.where((d_edge < 140)[:, None], rgb(0.86, 0.78, 0.6),
                   np.where((d_edge < 200)[:, None], rgb(0.15, 0.18, 0.35),
                            rgb(0.55, 0.12, 0.14)))
    inner = diamond & (rings == 0)
    out = np.where(inner[:, None], rgb(0.86, 0.66, 0.35), out)
    return out * (0.92 + 0.08 * _noise2(p[:, 0], p[:, 1], 40, 3))[:, None]


def _plaster(base, seed):
    def f(p):
        a = p[:, 0] + p[:, 1]
        n = 0.04 * _noise2(a, p[:, 2], 250, seed) + 0.02 * _noise2(a, p[:, 2], 60, seed + 1)
        out = np.tile(base, (len(p), 1)) * (1 + n)[:, None]
        skirting = p[:, 2] < 100
        return np.where(skirting[:, None], rgb(0.93, 0.92, 0.88), out)
    return f


DOOR = (500, 1400, 2100)        # west wall: y0, y1, height


def tex_west(p):
    out = _plaster(rgb(0.88, 0.84, 0.76), 10)(p)
    y, z = p[:, 1], p[:, 2]
    y0, y1, h = DOOR
    door = (y > y0) & (y < y1) & (z < h)
    frame = door & ((y < y0 + 60) | (y > y1 - 60) | (z > h - 60))
    panel = door & ~frame & (((z > 250) & (z < 900)) | ((z > 1100) & (z < 1900))) \
        & (y > y0 + 160) & (y < y1 - 160)
    wood = rgb(0.5, 0.31, 0.17) * (1 + 0.08 * np.sin(z * 0.08 + 2 * _noise2(y, z, 200, 4)))[:, None]
    out = np.where(door[:, None], wood, out)
    out = np.where(panel[:, None], wood * 0.82, out)
    out = np.where(frame[:, None], rgb(0.93, 0.92, 0.88), out)
    knob = door & ((y - (y1 - 140)) ** 2 + (z - 1000) ** 2 < 45 ** 2)
    return np.where(knob[:, None], rgb(0.85, 0.7, 0.3), out)


PICTURES = [  # north wall, x0, x1, z0, z1
    (2400, 3100, 1350, 1950),
    (3300, 4000, 1350, 1950),
    (800, 1700, 1300, 2000),
]


def tex_north(p):
    out = _plaster(rgb(0.56, 0.66, 0.52), 20)(p)
    x, z = p[:, 0], p[:, 2]
    for k, (x0, x1, z0, z1) in enumerate(PICTURES):
        inside = (x > x0) & (x < x1) & (z > z0) & (z < z1)
        frame = inside & ((x < x0 + 50) | (x > x1 - 50) | (z < z0 + 50) | (z > z1 - 50))
        u, v = (x - x0) / (x1 - x0), (z - z0) / (z1 - z0)
        if k == 0:    # sunset bands
            art = np.where(v[:, None] > 0.55, rgb(0.95, 0.6, 0.25), rgb(0.85, 0.3, 0.25))
            art = np.where(((u - 0.5) ** 2 + (v - 0.55) ** 2 < 0.03)[:, None], rgb(1, 0.9, 0.5), art)
            art = np.where((v < 0.3)[:, None], rgb(0.2, 0.15, 0.3), art)
        elif k == 1:  # blue circles
            art = np.where((((u - 0.4) ** 2 + (v - 0.5) ** 2) < 0.08)[:, None],
                           rgb(0.2, 0.4, 0.8), rgb(0.92, 0.9, 0.82))
            art = np.where((((u - 0.65) ** 2 + (v - 0.35) ** 2) < 0.03)[:, None],
                           rgb(0.95, 0.75, 0.2), art)
        else:         # green hills
            hill = v < 0.35 + 0.15 * np.sin(u * 7)
            art = np.where(hill[:, None], rgb(0.3, 0.55, 0.25), rgb(0.55, 0.75, 0.95))
        out = np.where(inside[:, None], art, out)
        out = np.where(frame[:, None], rgb(0.18, 0.12, 0.08), out)
    return out


WINDOW = (3700, 5200, 900, 2200)  # south wall x0, x1, z0, z1


def tex_south(p):
    out = _plaster(rgb(0.72, 0.77, 0.84), 30)(p)
    x, z = p[:, 0], p[:, 2]
    x0, x1, z0, z1 = WINDOW
    win = (x > x0) & (x < x1) & (z > z0) & (z < z1)
    frame = win & ((x < x0 + 70) | (x > x1 - 70) | (z < z0 + 70) | (z > z1 - 70)
                   | (np.abs(x - (x0 + x1) / 2) < 35) | (np.abs(z - 1650) < 30))
    out = np.where(win[:, None], rgb(0.93, 0.93, 0.9), out)
    return np.where(frame[:, None], rgb(0.95, 0.95, 0.93), out)


def emis_window(p):
    """Sky seen through the glass: brighter towards the horizon, a few clouds."""
    x, z = p[:, 0], p[:, 2]
    x0, x1, z0, z1 = WINDOW
    glass = (x > x0 + 70) & (x < x1 - 70) & (z > z0 + 70) & (z < z1 - 70) \
        & (np.abs(x - (x0 + x1) / 2) >= 35) & (np.abs(z - 1650) >= 30)
    t = (z - z0) / (z1 - z0)
    sky = rgb(0.75, 0.88, 1.0) * (1 - t)[:, None] + rgb(0.35, 0.6, 0.95) * t[:, None]
    cloud = np.clip(_noise2(x, z * 2.5, 300, 50) * 2 - 0.4, 0, 1)
    sky = sky * (1 - cloud)[:, None] + rgb(1, 1, 1) * cloud[:, None]
    return np.where(glass[:, None], sky, np.nan)


def tex_east(p):
    out = _plaster(rgb(0.86, 0.63, 0.5), 40)(p)
    y, z = p[:, 1], p[:, 2]
    wains = z < 950
    groove = ((y % 600) < 25) | ((z > 900) & (z < 950)) | ((z > 100) & (z < 130))
    out = np.where(wains[:, None], rgb(0.9, 0.9, 0.86), out)
    return np.where((wains & groove)[:, None], rgb(0.7, 0.7, 0.67), out)


def tex_ceiling(p):
    return np.tile(rgb(0.93, 0.92, 0.9), (len(p), 1))


def flat(c, noise=0.04, seed=0):
    c = rgb(*c)

    def f(p):
        n = noise * _noise2(p[:, 0] + p[:, 2], p[:, 1] + p[:, 2], 150, seed)
        return np.tile(c, (len(p), 1)) * (1 + n)[:, None]
    return f


def tex_books(x_face):
    """Front of the bookshelf: rows of coloured spines between white shelves."""
    palette = np.array([[0.7, 0.15, 0.15], [0.15, 0.3, 0.6], [0.9, 0.75, 0.3], [0.2, 0.5, 0.3],
                        [0.85, 0.85, 0.8], [0.4, 0.2, 0.4], [0.9, 0.45, 0.2], [0.25, 0.25, 0.28]])

    def f(p):
        y, z = p[:, 1], p[:, 2]
        shelf = (z % 400) < 30
        side = (y < 2640) | (y > 4360)
        spine = ((y + 40 * np.sin(y / 97)) // 80).astype(int)
        lvl = (z // 400).astype(int)
        col = palette[(_hash(spine, lvl) * len(palette)).astype(int)]
        height = 250 + 110 * _hash(spine, lvl + 99)
        empty = (z % 400) - 30 > height
        col = col * (0.85 + 0.15 * _hash(spine, lvl + 7))[:, None]
        out = np.where(empty[:, None], rgb(0.3, 0.3, 0.3), col)
        return np.where((shelf | side | (z > 1980))[:, None], rgb(0.9, 0.89, 0.86), out)
    return f


# ------------------------------------------------------------------ geometry
class Prim:
    """A sampled surface: area, sampler, normal, colour function, occluder id."""

    def __init__(self, area, sample, colour, owner=-1, weight=1.0, emissive=None):
        self.area, self.sample, self.colour = area, sample, colour
        self.owner, self.weight, self.emissive = owner, weight, emissive


def rect(o, u, v, normal, colour, owner=-1, weight=1.0, emissive=None):
    o, u, v, normal = (np.array(a, dtype=float) for a in (o, u, v, normal))
    lu, lv = np.linalg.norm(u), np.linalg.norm(v)

    def sample(n, rng):
        nu = max(1, int(np.ceil(np.sqrt(n * lu / lv))))
        nv = max(1, int(np.ceil(n / nu)))
        gu, gv = np.meshgrid(np.arange(nu), np.arange(nv), indexing='ij')
        su = (gu.ravel() + rng.random(nu * nv)) / nu      # jittered grid
        sv = (gv.ravel() + rng.random(nu * nv)) / nv
        keep = rng.permutation(nu * nv)[:n]
        p = o + np.outer(su[keep], u) + np.outer(sv[keep], v)
        return p, np.tile(normal, (len(p), 1))
    return Prim(lu * lv, sample, colour, owner, weight, emissive)


def ellipsoid(c, r, colour, owner, zmin=-1e9):
    c, r = np.array(c, float), np.array(r, float)
    a, b, cc = r
    area = 4 * math.pi * (((a * b) ** 1.6 + (a * cc) ** 1.6 + (b * cc) ** 1.6) / 3) ** (1 / 1.6)

    def sample(n, rng):
        d = rng.normal(size=(n * 2, 3))
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        p = c + d * r
        keep = p[:, 2] > zmin
        p, d = p[keep][:n], d[keep][:n]
        nrm = d / r
        return p, nrm / np.linalg.norm(nrm, axis=1, keepdims=True)
    return Prim(area, sample, colour, owner)


def cylinder(cx, cy, r0, r1, z0, z1, colour, owner):
    area = math.pi * (r0 + r1) * math.hypot(z1 - z0, r1 - r0)

    def sample(n, rng):
        t = rng.random(n)
        a = rng.random(n) * 2 * math.pi
        rr = r0 + (r1 - r0) * t
        p = np.stack([cx + rr * np.cos(a), cy + rr * np.sin(a), z0 + (z1 - z0) * t], axis=1)
        nrm = np.stack([np.cos(a), np.sin(a), np.full(n, -(r1 - r0) / (z1 - z0))], axis=1)
        return p, nrm / np.linalg.norm(nrm, axis=1, keepdims=True)
    return Prim(area, sample, colour, owner)


def disc(cx, cy, z, r, emissive):
    def sample(n, rng):
        rr = r * np.sqrt(rng.random(n))
        a = rng.random(n) * 2 * math.pi
        p = np.stack([cx + rr * np.cos(a), cy + rr * np.sin(a), np.full(n, z)], axis=1)
        return p, np.tile([0.0, 0.0, -1.0], (n, 1))
    return Prim(math.pi * r * r, sample, None, weight=3.0, emissive=emissive)


BOXES = []   # occluders: (x0, x1, y0, y1, z0, z1)


def box(x0, x1, y0, y1, z0, z1, colour, top=None, skip=()):
    """Visible faces of an axis-aligned box; faces against a wall or the floor are left out."""
    k = len(BOXES)
    BOXES.append((x0, x1, y0, y1, z0, z1))
    top = top or colour
    faces = {
        'top': ((x0, y0, z1), (x1 - x0, 0, 0), (0, y1 - y0, 0), (0, 0, 1), top),
        'bottom': ((x0, y0, z0), (x1 - x0, 0, 0), (0, y1 - y0, 0), (0, 0, -1), colour),
        '-y': ((x0, y0, z0), (x1 - x0, 0, 0), (0, 0, z1 - z0), (0, -1, 0), colour),
        '+y': ((x0, y1, z0), (x1 - x0, 0, 0), (0, 0, z1 - z0), (0, 1, 0), colour),
        '-x': ((x0, y0, z0), (0, y1 - y0, 0), (0, 0, z1 - z0), (-1, 0, 0), colour),
        '+x': ((x1, y0, z0), (0, y1 - y0, 0), (0, 0, z1 - z0), (1, 0, 0), colour),
    }
    auto = set(skip)
    if z0 <= 0:
        auto.add('bottom')
    if z0 > 0 and z0 < 150:
        auto.add('bottom')          # too close to the floor to be seen
    if x0 <= 0:
        auto.add('-x')
    if x1 >= ROOM_X:
        auto.add('+x')
    if y0 <= 0:
        auto.add('-y')
    if y1 >= ROOM_Y:
        auto.add('+y')
    return [rect(o, u, v, nrm, col, owner=k) for name, (o, u, v, nrm, col) in faces.items()
            if name not in auto]


def table(x0, x1, y0, y1, h, top_col, leg_col, leg=60, slab=40):
    prims = box(x0, x1, y0, y1, h - slab, h, flat(top_col, 0.08, 5))
    for lx, ly in ((x0 + 30, y0 + 30), (x1 - 30 - leg, y0 + 30),
                   (x0 + 30, y1 - 30 - leg), (x1 - 30 - leg, y1 - 30 - leg)):
        prims += box(lx, lx + leg, ly, ly + leg, 0, h - slab, flat(leg_col, 0.02))
    return prims


def build_scene():
    BOXES.clear()
    X, Y, Z = ROOM_X, ROOM_Y, ROOM_Z
    prims = [
        rect((0, 0, 0), (X, 0, 0), (0, Y, 0), (0, 0, 1), tex_floor),
        rect((0, 0, Z), (X, 0, 0), (0, Y, 0), (0, 0, -1), tex_ceiling, weight=0.6),
        rect((0, 0, 0), (X, 0, 0), (0, 0, Z), (0, 1, 0), tex_south, emissive=emis_window),
        rect((0, Y, 0), (X, 0, 0), (0, 0, Z), (0, -1, 0), tex_north),
        rect((0, 0, 0), (0, Y, 0), (0, 0, Z), (1, 0, 0), tex_west),
        rect((X, 0, 0), (0, Y, 0), (0, 0, Z), (-1, 0, 0), tex_east),
        rect((RUG[0], RUG[2], 16),(RUG[1] - RUG[0], 0, 0), (0, RUG[3] - RUG[2], 0),
             (0, 0, 1), tex_rug),
        disc(1800, 2600, 2150, 180, rgb(1.0, 0.97, 0.85)),
        disc(4300, 2600, 2150, 180, rgb(1.0, 0.97, 0.85)),
    ]
    # sofa against the north wall
    teal, cushion = flat((0.13, 0.42, 0.46), 0.05, 6), flat((0.17, 0.5, 0.52), 0.05, 7)
    prims += box(2200, 4200, 4150, 4850, 100, 430, teal, top=cushion)
    prims += box(2200, 4200, 4650, 5000, 100, 950, teal, skip=('-x', '+x'))
    prims += box(2050, 2200, 4150, 5000, 100, 650, teal)
    prims += box(4200, 4350, 4150, 5000, 100, 650, teal)
    prims += box(2050, 4350, 4150, 5000, 0, 100, flat((0.12, 0.1, 0.09), 0.02))
    # coffee table on the rug
    prims += table(2700, 3700, 3100, 3600, 430, (0.38, 0.23, 0.13), (0.1, 0.07, 0.05))
    # bookshelf on the west wall
    prims += box(0, 350, 2600, 4400, 0, 2000, flat((0.9, 0.89, 0.86), 0.02),
                 skip=('+x',))
    prims.append(rect((350, 2600, 0), (0, 1800, 0), (0, 0, 2000), (1, 0, 0), tex_books(350),
                      owner=len(BOXES) - 1))
    # desk under nothing in particular, on the south wall
    prims += table(600, 1800, 0, 700, 750, (0.78, 0.62, 0.44), (0.12, 0.12, 0.13))
    # sideboard under the window
    prims += box(3750, 5150, 0, 450, 0, 800, flat((0.26, 0.31, 0.4), 0.04, 8),
                 top=flat((0.62, 0.45, 0.3), 0.06, 9))
    # tall cabinet on the east wall
    prims += box(5550, 6000, 3600, 4500, 0, 1900, flat((0.62, 0.42, 0.26), 0.06, 11))
    # potted plant in the north-west corner
    k = len(BOXES)
    BOXES.append((450, 950, 4350, 4850, 0, 450))
    prims.append(cylinder(700, 4600, 180, 240, 0, 450, flat((0.72, 0.38, 0.22), 0.05, 12), k))
    leaf = lambda s: (lambda p: rgb(0.2, 0.45, 0.18) * (0.75 + 0.5 * _hash(
        (p[:, 0] // 60).astype(int), (p[:, 1] // 60).astype(int) + s, (p[:, 2] // 60).astype(int)))[:, None])
    for i, (cx, cy, cz, r) in enumerate([(700, 4600, 850, 380), (560, 4500, 1250, 280),
                                          (840, 4680, 1180, 260)]):
        BOXES.append((cx - r * 0.8, cx + r * 0.8, cy - r * 0.8, cy + r * 0.8, cz - r * 0.8, cz + r * 0.8))
        prims.append(ellipsoid((cx, cy, cz), (r, r, r * 0.9), leaf(i), len(BOXES) - 1, zmin=440))
    return prims


# ------------------------------------------------------------------ lighting
LIGHTS = [  # position, colour * intensity
    (np.array([1800, 2600, 2150.0]), rgb(1.0, 0.9, 0.75) * 0.95),
    (np.array([4300, 2600, 2150.0]), rgb(1.0, 0.9, 0.75) * 0.95),
    (np.array([4100, 120, 1600.0]), rgb(0.75, 0.85, 1.0) * 0.55),
    (np.array([4800, 120, 1600.0]), rgb(0.75, 0.85, 1.0) * 0.55),
]
AMBIENT = rgb(0.30, 0.30, 0.32)


def _segment_hits_box(p, q, b):
    """Does the segment p -> q (N,3) pass through box b? Slab test."""
    lo, hi = np.array(b[0::2], float), np.array(b[1::2], float)
    d = q - p
    with np.errstate(divide='ignore', invalid='ignore'):
        t0 = (lo - p) / d
        t1 = (hi - p) / d
    tmin = np.nanmax(np.minimum(t0, t1), axis=1)
    tmax = np.nanmin(np.maximum(t0, t1), axis=1)
    return (tmax > np.maximum(tmin, 0)) & (tmin < 1)


def _box_distance(p, b):
    lo, hi = np.array(b[0::2], float), np.array(b[1::2], float)
    c, h = (lo + hi) / 2, (hi - lo) / 2
    return np.linalg.norm(np.maximum(np.abs(p - c) - h, 0), axis=1)


def shade(p, nrm, owner):
    lift = p + nrm * 6
    e = np.tile(AMBIENT, (len(p), 1))
    for lp, lc in LIGHTS:
        d = lp - p
        dist = np.linalg.norm(d, axis=1)
        lam = np.clip((nrm * d).sum(axis=1) / dist, 0, 1)
        vis = np.ones(len(p), bool)
        for k, b in enumerate(BOXES):
            vis &= ~(_segment_hits_box(lift, np.tile(lp, (len(p), 1)), b) & (owner != k))
        e += (lam * vis / (1 + (dist / 2200) ** 2))[:, None] * lc
    # darker near other surfaces (corners, under and around furniture)
    planes = np.stack([p[:, 2], ROOM_Z - p[:, 2], p[:, 0], ROOM_X - p[:, 0],
                       p[:, 1], ROOM_Y - p[:, 1]], axis=1)
    planes[planes < 3] = np.inf                 # the surface the point lies on
    near = planes.min(axis=1)
    for k, b in enumerate(BOXES):
        dk = _box_distance(p, b)
        near = np.minimum(near, np.where((owner == k) | (dk < 3), np.inf, dk))
    ao = 1 - 0.45 * np.exp(-near / 220)
    return e * ao[:, None]


def make_room(n_points, seed):
    rng = np.random.default_rng(seed)
    prims = build_scene()
    areas = np.array([pr.area * pr.weight for pr in prims])
    counts = np.floor(n_points * areas / areas.sum()).astype(int)
    counts[0] += n_points - counts.sum()       # remainder goes to the floor
    xyz_all, col_all = [], []
    for pr, n in zip(prims, counts):
        if n == 0:
            continue
        p, nrm = pr.sample(n, rng)
        owner = np.full(len(p), pr.owner)
        if pr.colour is None:                  # lamp: emissive only
            c = np.tile(pr.emissive, (len(p), 1))
        else:
            c = pr.colour(p) * shade(p, nrm, owner)
            if pr.emissive is not None:
                em = pr.emissive(p)
                c = np.where(np.isnan(em), c, em)
        p = p + rng.normal(0, 3, p.shape)      # a few mm of range noise
        xyz_all.append(p)
        col_all.append(c)
    xyz = np.concatenate(xyz_all)
    col = np.clip(np.concatenate(col_all), 0, 1)
    # 4 bits per channel, lightly dithered so gradients do not band
    # (one dither value for all three channels, so it does not tint)
    q = np.clip(np.floor(col * 15 + 0.5 + 0.35 * (rng.random((len(col), 1)) - 0.5)), 0, 15).astype(np.int64)
    rgb444 = (q[:, 0] << 8) | (q[:, 1] << 4) | q[:, 2]
    lim = np.array([ROOM_X, ROOM_Y, ROOM_Z])
    xyz = np.clip(np.rint(xyz / ROM_UNIT) * ROM_UNIT, 0, lim).astype(np.int64)
    order = rng.permutation(len(xyz))          # fixed-interval decimation stays uniform
    return xyz[order], rgb444[order]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--points', type=int, default=ROM_POINTS)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'data'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    xyz, rgb444 = make_room(a.points, a.seed)
    write_rom(a.out, pack_rom(xyz, rgb444))
    write_ply(os.path.join(a.out, 'room.ply'), xyz, rgb444)
    print(f'{len(xyz)} points -> {os.path.normpath(a.out)}  (room.mem, room.ply)')
    for name, sel in (('ceiling', xyz[:, 2] >= ROOM_Z - 12), ('floor', xyz[:, 2] <= 8)):
        c = np.median(np.stack([rgb444[sel] >> 8 & 15, rgb444[sel] >> 4 & 15, rgb444[sel] & 15]), axis=1)
        print(f'  median {name} colour {int(c[0]):x}{int(c[1]):x}{int(c[2]):x}')


if __name__ == '__main__':
    main()
