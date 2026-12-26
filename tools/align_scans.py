"""Align two turntable scans of one room, correcting the turntable angle station by station.

merge_heights.py moves the second scan as one rigid body. That is not enough when
the motor slips or the cable drags the turntable: the angle is then wrong by a
different amount at every station. This tool also solves for that angle error.

What keeps the answer honest is the building: the ceiling is one horizontal
plane, long walls are flat, and walls meet at right angles. Without those
conditions both scans could bend together and still agree with each other.

  python tools/align_scans.py captures/bracket2.bin captures/high.bin --direction cw
  python tools/align_scans.py captures/heights.bin

Writes <out>.ply (first scan blue, second orange, things that moved between the
scans red) and <out>.png. Heights are relative to the first sensor at 1300 mm.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import merge_heights as mh

COMMON = ("roll", "lateral", "offset", "pitch", "cone")     # the same in every scan
# Where the search starts and how far it may plausibly go: rad, mm, mm, rad, rad. The roll
# comes from the ceiling. Beam and lean were measured from captures/heights.bin (2026-12-24)
# and confirmed by bracket2.bin and high.bin; the beam angle belongs to the LiDAR itself.
START = (0.0, 2.0, 0.0, math.radians(-1.6), math.radians(-0.97))
SIGMA = (None, 5.0, 10.0, math.radians(0.5), math.radians(0.1))
KNOT = 10                             # stations between two points of the angle curve
POSE = 6                              # tilt x, tilt y, yaw, x, y, z
JUMPS = 4                             # most sudden slips looked for in one scan
FAR = 9500                            # mm
CELL, PATCH = 70, 220                 # mm, one surface point per cell, fitted over this radius
SAME = 60                             # mm, surfaces closer than this are the same one


def centred(scan):
    """The scan with angles measured about the LiDAR's rotation centre.

    The LD14P triangulates: its laser does not leave from the centre, so the angle it
    sends is off by an amount that depends on range (6.8 deg far away, 4.6 deg at 0.5 m).
    Formula and constants: SlTransform in LDROBOT's ldlidar_sl_sdk."""
    theta = scan.theta - np.arctan((0.11923*scan.r - 18.975571) / (scan.r + 5.9))
    return mh.Scan(theta, scan.r, scan.plane, scan.planes, scan.clockwise)


class Model:
    def __init__(self, scans, angles=True, tilt=True):
        self.scans, self.knots = scans, (scans[0].planes - 1) // KNOT + 1
        self.common, self.size = len(COMMON), POSE + self.knots + JUMPS
        self.jumps = [np.empty(0, int) for _ in scans]      # stations where each scan slipped
        self.x = np.zeros(self.common + self.size * len(scans))
        self.x[:self.common] = START
        self.free = np.ones(len(self.x), bool)
        fits = [mh.ceiling(s) for s in scans]
        self.x[0] = np.mean([f["roll"] for f in fits])
        for i, fit in enumerate(fits):
            o = self.at(i)
            if tilt:
                self.x[o:o+2] = fit["normal"][:2]
            self.x[o+5] = -fit["distance"]             # the ceiling is z = 0 while solving
            self.free[o:o+2] = tilt
            self.free[o+POSE:o+POSE+self.knots] = angles
            self.free[o+POSE+self.knots:o+self.size] = False
        self.free[self.at(0)+2:self.at(0)+5] = False   # the first scan defines x, y and yaw

    def at(self, i):
        return self.common + i * self.size

    def part(self, i):
        """Where scan i keeps its angle curve and its jumps in x."""
        o = self.at(i) + POSE
        return slice(o, o+self.knots), slice(o+self.knots, o+self.knots+JUMPS)

    def curve(self, i):
        """Turntable angle error at every station, degrees."""
        smooth, jump = self.part(i)
        k = np.arange(self.scans[i].planes)
        out = np.interp(k, np.arange(self.knots)*KNOT, self.x[smooth])
        for station, size in zip(self.jumps[i], self.x[jump]):
            out += size * (k >= station)
        return np.degrees(out)

    def points(self, i, pick, jacobian=False):
        """World position of the picked samples, and its derivatives by parameter."""
        scan, o = self.scans[i], self.at(i)
        roll, lateral, offset, pitch, cone = self.x[:self.common]
        a, b, yaw = self.x[o:o+3]
        plane, r = scan.plane[pick], scan.r[pick]
        knot = np.minimum(plane // KNOT, self.knots - 2)
        part = (plane - knot*KNOT) / KNOT
        alpha = scan.alpha[pick] + np.radians(self.curve(i))[plane]
        t = scan.theta[pick] - roll
        u, v = r*np.sin(t) + offset, r*np.cos(t)
        # Distance behind the motor axis. The beam is not quite square to the LiDAR's own
        # axis, so it sweeps a shallow cone and w grows with range on both sides.
        w = lateral + pitch*v + cone*r
        s, c = np.sin(alpha), np.cos(alpha)
        sign = 1 if scan.clockwise else -1
        p = np.column_stack((sign*u*s - w*c, u*c + sign*w*s, v))
        n = math.sqrt(1 - a*a - b*b)
        upright = np.array(((1 - a*a/(1+n), -a*b/(1+n), -a), (-a*b/(1+n), 1 - b*b/(1+n), -b),
                            (a, b, n)))
        cy, sy = math.cos(yaw), math.sin(yaw)
        turn = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)))
        level = p @ (turn @ upright).T
        world = level + self.x[o+3:o+6]
        if not jacobian:
            return world
        zero = np.zeros(len(p))

        def spin(*columns):
            return np.column_stack(columns) @ (turn @ upright).T

        slopes = {0: spin(-sign*v*s - pitch*(u-offset)*c, -v*c + sign*pitch*(u-offset)*s, u-offset),
                  1: spin(-c, sign*s, zero), 2: spin(sign*s, c, zero),
                  3: spin(-v*c, sign*v*s, zero), 4: spin(-r*c, sign*r*s, zero),
                  o: np.column_stack((-p[:, 2], zero, p[:, 0])) @ turn.T,
                  o+1: np.column_stack((zero, -p[:, 2], p[:, 1])) @ turn.T,
                  o+2: np.column_stack((-level[:, 1], level[:, 0], zero))}
        for m in range(3):
            slopes[o+3+m] = np.tile(np.eye(3)[m], (len(p), 1))
        return world, slopes, (o+POSE+knot, part, spin(sign*u*c + w*s, -u*s + sign*w*c, zero))

    def along(self, i, pick, normals):
        """Derivative of each point's position along its normal, for every parameter."""
        _, slopes, (knot, part, turn) = self.points(i, pick, True)
        out, row = np.zeros((len(pick), len(self.x))), np.arange(len(pick))
        for column, slope in slopes.items():
            out[:, column] = np.einsum("ij,ij->i", slope, normals)
        turn = np.einsum("ij,ij->i", turn, normals)
        out[row, knot] += turn * (1-part)
        out[row, knot+1] += turn * part
        for n, station in enumerate(self.jumps[i]):
            out[:, self.part(i)[1].start+n] += turn * (self.scans[i].plane[pick] >= station)
        return out


class Surface:
    """Flat patches of one scan: sample index, centre, normal, station."""

    def __init__(self, model, i):
        scan = model.scans[i]
        use = np.flatnonzero((scan.r < FAR) & (scan.r > 300))
        points, plane = model.points(i, use), scan.plane[use]
        first, thin = one_per_cell(points, CELL), one_per_cell(points, 25)
        far, near = cKDTree(points[thin]).query(points[first], k=80, distance_upper_bound=PATCH, workers=4)
        good = np.isfinite(far)
        near[~good] = 0
        station = plane[thin][near]
        # The start and the end of the sweep see the same place; never fit them together.
        good &= np.abs(station - plane[first][:, None]) < scan.planes * 0.15
        count = good.sum(1)
        weight = good / np.maximum(count, 1)[:, None]
        around = points[thin][near]
        centre = np.einsum("nk,nki->ni", weight, around)
        spread = (around - centre[:, None]) * np.sqrt(weight)[..., None]
        size, axes = np.linalg.eigh(np.einsum("nki,nkj->nij", spread, spread))
        width = np.where(good, station, -1).max(1) - np.where(good, station, 1 << 20).min(1)
        flat = ((count >= 8) & (width >= 2) & (size[:, 0] < 0.02*size[:, 1])
                & (size[:, 1] > 0.04*size[:, 2]) & (size[:, 0] < 15**2))
        self.pick, self.centre, self.normal = use[first[flat]], centre[flat], axes[flat][:, :, 0]
        self.plane = plane[first[flat]]

    def part(self, mask):
        out = object.__new__(Surface)
        out.__dict__ = {k: v[mask] for k, v in self.__dict__.items()}
        return out


def one_per_cell(points, size):
    return np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)[1]


def pairs(surfaces, planes):
    """(scan, its surface, other scan, its surface). A scan also meets itself after 180 degrees."""
    for i, one in enumerate(surfaces):
        for j, other in enumerate(surfaces):
            if i != j:
                yield i, one, j, other
        yield i, one.part(one.plane < 0.15*planes), i, one.part(one.plane > 0.8*planes)


def flat_pairs(one, other, gate):
    """Patches of both surfaces that face the same way and lie close together."""
    if min(len(one.pick), len(other.pick)) < 20:
        return np.empty(0, int), np.empty(0, int), np.empty(0)
    far, index = cKDTree(other.centre).query(one.centre, distance_upper_bound=1.5*gate)
    ok = np.flatnonzero(np.isfinite(far))
    index = index[ok]
    gap = np.einsum("ij,ij->i", one.centre[ok] - other.centre[index], other.normal[index])
    facing = np.abs(np.einsum("ij,ij->i", one.normal[ok], other.normal[index])) > 0.94
    keep = facing & (np.abs(gap) < gate)
    return ok[keep], index[keep], gap[keep]


def long_walls(surfaces):
    """Walls at least 1.5 m long along the two main directions of the room: (normal, distance)."""
    centre = np.vstack([s.centre for s in surfaces])
    normal = np.vstack([s.normal for s in surfaces])
    upright = np.abs(normal[:, 2]) < 0.15
    centre, normal = centre[upright], normal[upright]
    facing = np.degrees(np.arctan2(normal[:, 1], normal[:, 0])) % 90
    count = np.histogram(facing, 90, (0, 90))[0]
    room = (count + np.roll(count, 1) + np.roll(count, -1)).argmax() + 0.5
    for _ in range(5):
        off = (facing - room + 45) % 90 - 45
        room += np.median(off[np.abs(off) < 4])
    walls = []
    for turn in (0, 90):
        a = math.radians(room + turn)
        n, side = np.array((math.cos(a), math.sin(a), 0)), np.array((-math.sin(a), math.cos(a), 0))
        same = np.abs(normal @ n) > math.cos(math.radians(7))
        d, t = centre[same] @ n, centre[same] @ side
        count = np.convolve(np.histogram(d, np.arange(-12000, 12001, 20))[0], (1, 1, 1), "same")
        for _ in range(12):
            peak = int(count.argmax())
            if count[peak] < 30 * len(surfaces) / 2:
                break
            inside = np.abs(d - (20*peak - 11990)) < 60
            count[max(0, peak-6):peak+7] = 0
            if len(np.unique(np.floor(t[inside] / 250))) >= 6:
                walls.append((n, float(np.median(d[inside]))))
    return walls


def solve(model, rounds, gate, building=True, angles=True):
    """Gauss-Newton over nearest flat patches, with a shrinking gate. Edits model.x."""
    size, count = len(model.x), len(model.scans)
    for step in range(rounds):
        reach = max(60, gate * 0.8**step)
        surfaces = [Surface(model, i) for i in range(count)]
        a, b = np.zeros((size, size)), np.zeros(size)

        def add(jac, gap, weight):
            a[:] += jac.T @ (jac * weight[:, None])
            b[:] += jac.T @ (weight * gap)

        for i, one, j, other in pairs(surfaces, model.scans[0].planes):
            left, right, gap = flat_pairs(one, other, reach)
            if len(gap) < 20:
                continue
            n = other.normal[right]
            weight = 1 / (1 + (gap / (8 * max(1, reach/60)))**2)
            weight[np.abs(n[:, 2]) > 0.8] *= 0.3       # floor and ceiling say nothing about turn
            add(model.along(i, one.pick[left], n) - model.along(j, other.pick[right], n),
                gap, weight)
        walls = long_walls(surfaces) if building else []
        for i, s in enumerate(surfaces):
            top = ((np.abs(s.normal[:, 2]) > 0.97) & (np.abs(s.centre[:, 2]) < max(25, reach/2))
                   & (np.hypot(s.centre[:, 0], s.centre[:, 1]) < 4000))
            for n, d, use in [(np.array((0, 0, 1.0)), 0.0, top)] + [
                    (n, d, (np.abs(s.normal @ n) > 0.98) & (np.abs(s.normal[:, 2]) < 0.15)
                     & (np.abs(s.centre @ n - d) < max(30, reach/3))) for n, d in walls]:
                if use.sum() >= 5:
                    gap = s.centre[use] @ n - d
                    add(model.along(i, s.pick[use], np.tile(n, (len(gap), 1))), gap,
                        1 / (1 + (gap/10)**2))
        for k in range(1, model.common):               # stay near a plausible bracket
            pull = 10 * (30/SIGMA[k])**2
            a[k, k] += pull
            b[k] += pull * (model.x[k] - START[k])
        change = np.diff(np.eye(model.knots), axis=0) * math.degrees(1)
        for i in range(count):                         # a smooth angle curve; a slip may still jump
            o, jump = model.part(i)
            now = change @ model.x[o]
            stiff = 4 * 150**2 / (1 + (now/0.5)**2)
            a[o, o] += change.T @ (change * stiff[:, None]) + np.eye(model.knots)*(3*math.degrees(1))**2
            b[o] += change.T @ (stiff * now) + (3*math.degrees(1))**2 * model.x[o]
            a[jump, jump] += np.eye(JUMPS) * (30*math.degrees(1))**2
            b[jump] += (30*math.degrees(1))**2 * model.x[jump]
        free = model.free.copy()
        if not angles:
            for i in range(count):
                free[model.at(i)+POSE:model.at(i)+model.size] = False
        f = np.flatnonzero(free)
        model.x[f] += np.linalg.solve(a[np.ix_(f, f)], -b[f])
    return model


def find_yaw(model, i):
    """Turn scan i onto the first scan, whatever direction its start mark had."""
    def cloud(k):
        p = model.points(k, np.flatnonzero(model.scans[k].r > 700))
        p = p[p[:, 2] < -150]
        return p[one_per_cell(p, 120)]
    tree, moving, best = cKDTree(cloud(0)), cloud(i), (0.0, 0.0)
    for deg in range(0, 360):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        turned = moving @ np.array(((c, s, 0), (-s, c, 0), (0, 0, 1)))
        far = tree.query(turned, distance_upper_bound=150)[0]
        best = max(best, (float(np.isfinite(far).mean()), float(deg)))
    model.x[model.at(i)+2] = math.radians(best[1])
    return best


def find_slips(model, i, reach=8.0, fine=0.25, sudden=1.5):
    """Turn each short run of stations of scan i onto the other scans and take the most
    likely sequence of angles. A slip is a jump; it is then pinned to one station."""
    def cloud(k):
        pick = np.flatnonzero((model.scans[k].r > 600) & (model.scans[k].r < FAR))
        p = model.points(k, pick)
        keep = np.flatnonzero(p[:, 2] < -150)
        return p[keep], model.scans[k].plane[pick[keep]]
    others = np.vstack([cloud(k)[0] for k in range(len(model.scans)) if k != i])
    tree = cKDTree(others[one_per_cell(others, 25)])
    points, plane = cloud(i)
    keep = one_per_cell(np.column_stack((points, plane*(40/3))), 40)     # three stations a slab
    points, plane = points[keep], plane[keep]
    centre = model.x[model.at(i)+3:model.at(i)+6]
    turns = np.arange(-reach, reach + fine/2, fine)

    def miss(deg):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        far = tree.query((points - centre) @ np.array(((c, s, 0), (-s, c, 0), (0, 0, 1))) + centre,
                         distance_upper_bound=80, workers=4)[0]
        return np.bincount(plane, np.minimum(far, 80) / 80, model.scans[i].planes)
    each = np.array([miss(deg) for deg in turns]).T                       # station x angle
    block = np.minimum((np.arange(len(each)) + KNOT//2) // KNOT, model.knots - 1)
    cost = np.array([each[block == k].sum(0) for k in range(model.knots)])
    step = np.minimum(np.abs(turns[:, None] - turns) * 8, 24)     # drifting is cheap, jumping is not
    total, back = cost[0], []
    for k in range(1, model.knots):
        options = total + step
        back.append(options.argmin(1))
        total = options.min(1) + cost[k]
    path = [int(total.argmin())]
    for b in reversed(back):
        path.append(int(b[path[-1]]))
    path = path[::-1]
    found = turns[path]
    big = sorted(np.flatnonzero(np.abs(np.diff(found)) >= sudden),
                 key=lambda k: -abs(found[k+1] - found[k]))[:JUMPS - len(model.jumps[i])]
    stations = []
    for k in sorted(big):
        window = np.arange(max(1, (k-1)*KNOT), min(len(each), (k+2)*KNOT))
        before, after = each[window, path[k]], each[window, path[k+1]]
        split = [before[:n].sum() + after[n:].sum() for n in range(len(window)+1)]
        stations.append(int(window[0]) + int(np.argmin(split)))
    sign = -1 if model.scans[i].clockwise else 1           # a clockwise turntable angle lowers yaw
    late = float(np.median(found))
    smooth, jump = model.part(i)
    sizes = [found[k+1] - found[k] for k in sorted(big)]
    rest = found - late
    for k, size in zip(sorted(big), sizes):
        rest[k+1:] -= size
    # Count jumps from the end of the scan, so that yaw describes its undisturbed part.
    model.x[smooth] += np.radians(sign * rest)
    old = len(model.jumps[i])                              # slips found earlier stay
    model.jumps[i] = np.append(model.jumps[i], np.array(stations, int))
    model.x[jump.start+old:jump.start+old+len(sizes)] = np.radians(sign * np.array(sizes))
    model.free[jump] = np.arange(JUMPS) < old + len(sizes)
    if i:
        model.x[model.at(i)+2] += math.radians(late)
    else:
        model.x[smooth] += math.radians(sign * late)
    return dict(zip(stations, sizes))


def compare(model, i, j):
    """Class of every sample of scan i against scan j: 0 same place, 1 not visible to j,
    2 moved (j looked straight through it), and the distance to j's nearest sample."""
    scan, other, o = model.scans[i], model.scans[j], model.at(j)
    mine = model.points(i, np.arange(len(scan.r)))
    theirs = model.points(j, np.arange(len(other.r)))
    far = cKDTree(theirs).query(mine)[0]
    eye = model.x[o+3:o+6]
    a, b = mine - eye, theirs - eye
    ra, rb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
    off, ray = cKDTree(b / rb[:, None]).query(a / ra[:, None], k=4)
    # All rays around it go on at least 100 mm behind it.
    through = (off < math.radians(0.6)).all(1) & (rb[ray].min(1) > ra + np.maximum(100, 0.03*ra))
    kind = np.where(far <= np.maximum(SAME, 0.015*ra), 0, np.where(through & (ra > 300), 2, 1))
    return mine, kind, far


def quality(model):
    """Gap between flat patches of the two scans, mm: matched share, median, P90 (walls only)."""
    one, other = (Surface(model, i) for i in (1, 0))
    left, right, gap = flat_pairs(one, other, 300)
    wall = np.abs(other.normal[right][:, 2]) < 0.3
    gap = np.abs(gap[wall])
    return dict(count=len(gap), median=float(np.median(gap)), p90=float(np.percentile(gap, 90)),
                within=float((gap < 30).mean()))


def write_ply(path, clouds, kinds):
    colors = np.array(((90, 150, 255), (255, 150, 60)), np.uint8)
    rgb = np.vstack([np.where((k == 2)[:, None], np.uint8((230, 30, 30)), colors[i])
                     for i, k in enumerate(kinds)])
    data = np.empty(len(rgb), [("xyz", "<f4", 3), ("rgb", "u1", 3)])
    data["xyz"], data["rgb"] = np.vstack(clouds) / 1000, rgb
    names = "".join(f"property float {n}\n" for n in "xyz")
    names += "".join(f"property uchar {n}\n" for n in ("red", "green", "blue"))
    with open(path, "wb") as out:
        out.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(data)}\n"
                  f"{names}end_header\n".encode())
        out.write(data.tobytes())


def write_png(path, clouds, kinds, ceiling):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(24, 9.5))
    middle, half = [], []
    for k in (0, 1):
        low, high = np.percentile(np.vstack(clouds)[:, k] / 1000, (0.2, 99.8))
        middle.append((low + high) / 2)
        half.append((high - low) / 2 + 0.5)
    room, close = (*middle, max(half)), (0, 0, 2.5)
    views = (("walls and tall furniture, z > 1.5 m", 1500, ceiling-150, room),
             ("furniture, z < 1.5 m", -500, 1500, room),
             ("close-up, all heights", -500, ceiling-150, close))
    for ax, (title, low, high, (x, y, size)) in zip(axes, views):
        for cloud, kind, color, name in zip(clouds, kinds, ("tab:blue", "tab:orange"),
                                            ("first", "second")):
            use = (cloud[:, 2] > low) & (cloud[:, 2] < high)
            for mask, paint in ((use & (kind != 2), color), (use & (kind == 2), "red")):
                ax.plot(cloud[mask, 0]/1000, cloud[mask, 1]/1000, ".", ms=1.2, mew=0, color=paint)
            ax.plot([], [], "s", color=color, label=name)
        ax.plot([], [], "s", color="red", label="moved between the scans")
        ax.set(title=title, xlabel="x (m)", ylabel="y (m)", aspect="equal",
               xlim=(x-size, x+size), ylim=(y-size, y+size))
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def align(scans, rigid=False, log=lambda *a: None):
    """Model of all scans in the frame of the first, or of the scans as rigid bodies."""
    model = Model([centred(s) for s in scans], angles=not rigid)
    others = range(1, len(scans))
    for i in others:
        share, deg = find_yaw(model, i)
        log(f"scan {i} started {(deg+180) % 360 - 180:+.0f} deg from scan 0 "
            f"({100*share:.0f} % of it lands on scan 0)")
    solve(model, 5, building=False, angles=False, gate=300)
    if rigid:
        return solve(model, 10, gate=150)
    for gate in (150, 100):
        # With three or more scans the others can also tell when the first one slipped.
        for i in [*others, *([0] if len(scans) > 2 else [])]:
            find_slips(model, i)
        solve(model, 5, gate=gate)
    return solve(model, 5, gate=60)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", type=Path, nargs="+", help="one recording with both scans, or two")
    parser.add_argument("--with", type=Path, nargs="+", default=[], dest="extra",
                        help="other recordings of the same room: they help to find the angle "
                             "errors but are not written to the output")
    parser.add_argument("--direction", choices=("cw", "ccw"),
                        help="how the turntable really turned, seen from above (default: SW2)")
    parser.add_argument("--rigid", action="store_true", help="do not correct the turntable angle")
    parser.add_argument("--out", type=Path, help="output name (default: first file + _aligned)")
    cfg = parser.parse_args()
    if len(cfg.files) > 2:
        parser.error("pass one or two recordings")
    scans = mh.load(cfg.files, None)
    if len(scans) != 2:
        raise mh.Problem("two scans are needed")
    for path in cfg.extra:
        scans += mh.load([path], None)
    if cfg.direction:
        for scan in scans:
            scan.clockwise = cfg.direction == "cw"
    model = align(scans, cfg.rigid, print)
    roll, lateral, offset, pitch, cone = model.x[:model.common]
    print(f"bracket: roll {math.degrees(roll):.2f} deg, laser plane leans {math.degrees(pitch):.2f} deg, "
          f"beam {math.degrees(cone):.2f} deg off square, "
          f"{lateral:.0f} mm behind and {offset:.0f} mm beside the motor axis")
    print(f"  as in rtl/scan/top_scan.sv: .ROLL({100*math.degrees(roll):.0f}), .RADIAL({offset:.0f}), "
          f".LATERAL({lateral:.0f}), .LEAN({65536*pitch:.0f}), .CONE({65536*cone:.0f})")
    for i in range(len(scans)):
        a, b, yaw, x, y, z = model.x[model.at(i):model.at(i)+POSE]
        curve = model.curve(i)
        print(f"scan {i}: tilt {math.degrees(math.hypot(a, b)):.2f} deg, yaw {math.degrees(yaw):.2f} deg, "
              f"x {x:.0f}, y {y:.0f}, sensor {-z:.0f} mm below the ceiling")
        print(f"  turntable angle error every {2*KNOT} stations (deg):",
              " ".join(f"{v:+.1f}" for v in curve[::2*KNOT] - np.median(curve)))
        sizes = np.degrees(model.x[model.part(i)[1]])
        for station, size in zip(model.jumps[i], sizes):
            if abs(size) >= 1.5:
                print(f"  slipped {size:+.1f} deg at station {station}")
    q = quality(model)
    print(f"walls and furniture: {q['count']} flat patches seen twice, gap median {q['median']:.1f} mm, "
          f"P90 {q['p90']:.0f} mm, {100*q['within']:.0f} % within 30 mm")
    ceiling, clouds, kinds = -model.x[model.at(0)+5], [], []
    for i in (0, 1):
        cloud, kind, _ = compare(model, i, 1-i)
        clouds.append(cloud + (0, 0, mh.HEIGHT + ceiling))
        kinds.append(kind)
        print(f"scan {i}: {100*(kind == 0).mean():.1f} % same place, {100*(kind == 1).mean():.1f} % "
              f"not visible from the other height, {100*(kind == 2).mean():.1f} % moved")
    out = cfg.out or cfg.files[0].with_name(cfg.files[0].stem + "_aligned")
    out.parent.mkdir(parents=True, exist_ok=True)
    write_ply(out.with_suffix(".ply"), clouds, kinds)
    write_png(out.with_suffix(".png"), clouds, kinds, mh.HEIGHT + ceiling)
    print(f"wrote {out.with_suffix('.ply')} and {out.with_suffix('.png')}")


if __name__ == "__main__":
    try:
        main()
    except (mh.Problem, OSError) as error:
        sys.exit(f"error: {error}")
