"""Merge two turntable scans taken at the same spot but at different heights.

The ceiling levels each scan (roll of the LiDAR in its scan plane, tilt of the
turntable axis) and gives the height difference. Walls then give the small
shift and turn left over from moving the scanner by hand; that correction is
applied only when the walls really agree.

  python tools/merge_heights.py captures/heights.bin              # both scans in one recording
  python tools/merge_heights.py captures/low.bin captures/high.bin
  python tools/merge_heights.py captures/one.bin                  # one scan: level it
  python tools/merge_heights.py captures/room1.bin --lateral -15   # bracket before 2026-12-24

The roll found here is an average that contains the LD14P's range-dependent angle error.
It is not the ROLL of top_scan.sv; tools/align_scans.py prints that. What the board itself
makes of a recording: tools/board_model.py.

Writes <out>.ply (first scan blue, second orange) and <out>.png. Heights are
relative to the first scan with its sensor at 1300 mm, as on the board.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from gen_scan_table import one_way
from range_model import process_plane
from scan_log import read_log, turns

HEIGHT = 1300                # mm, sensor height assumed by the board build
LATERAL = 2                  # mm, laser plane behind the motor axis (top_scan.sv); --lateral
STEPS = 4096
REVS = {401: 1, 801: 3}      # stations in the table: LiDAR turns per station

MIN_CEILING_PLANES = 0.6     # share of stations that must see the ceiling
MAX_CEILING_STD = 30         # mm
MAX_SHIFT, MAX_TURN = 200, 6 # mm, deg: a larger wall correction is not believed
MIN_SHARE = 0.5              # matched share of wall cells, in both directions
MAX_MEDIAN, MAX_P90 = 30, 80 # mm, wall residual after the correction


class Problem(Exception):
    """The recording cannot be used; the message says why."""


class Scan:
    """Samples of one scan in the scan plane: theta (rad, 0 = up), range, turntable angle."""

    def __init__(self, theta, r, plane, planes, clockwise):
        angles = np.array([math.tau * t / STEPS for t, _, _ in one_way(STEPS, planes)])
        self.theta, self.r = np.asarray(theta, float), np.asarray(r, float)
        self.plane, self.planes = np.asarray(plane, int), planes
        self.alpha = angles[self.plane]
        self.clockwise = clockwise

    def without(self, stations):
        """The same scan minus the given stations."""
        keep = ~np.isin(self.plane, stations)
        return Scan(self.theta[keep], self.r[keep], self.plane[keep], self.planes, self.clockwise)

    def in_plane(self, roll):
        """Horizontal (along the plane) and vertical coordinates, mm."""
        t = self.theta - roll
        return self.r * np.sin(t), self.r * np.cos(t)

    def xyz(self, roll):
        """Same axes as live_mount + polar_xyz, origin at the sensor height."""
        u, v = self.in_plane(roll)
        s, c = np.sin(self.alpha), np.cos(self.alpha)
        turn = 1 if self.clockwise else -1
        return np.column_stack((turn*u*s - LATERAL*c, u*c + turn*LATERAL*s, v))


def from_stations(stations, clockwise, revs=None, first_turn=0):
    """Filter the recorded stations as the FPGA does. first_turn skips whole turns."""
    planes = max(stations, default=-1) + 1
    if planes not in REVS:
        raise Problem(f"last station is {planes-1}, expected 400 or 800: incomplete recording")
    missing = planes - len(stations)
    if missing > planes // 50:
        raise Problem(f"{missing} of {planes} stations are missing")
    revs = revs or REVS[planes]
    theta, r, plane, previous, short = [], [], [], {}, 0
    for k in sorted(stations):
        samples = stations[k]
        for _ in range(first_turn):
            samples = samples[len(turns(samples, 1)[0]):]
        samples, whole = turns(samples, revs)
        short += not whole
        kept, previous = process_plane([s for s in samples if s[1] >= 200], previous)
        theta += [s[0] for s in kept]
        r += [s[1] for s in kept]
        plane += [k] * len(kept)
    if short > planes // 50:
        raise Problem(f"{short} of {planes} stations hold less than {revs} LiDAR turn(s); "
                      f"check --revs")
    if missing or short:
        print(f"note: {missing} stations missing, {short} short")
    return Scan(np.radians(np.array(theta) / 100), r, plane, planes, clockwise)


def ceiling(scan):
    """Robust fit of n . p = distance over (roll, axis tilt x, axis tilt y, distance)."""
    best = (0,)
    for deg in range(-20, 21):
        t = np.angle(np.exp(1j * (scan.theta - math.radians(deg))))
        v = scan.r[np.abs(t) < math.radians(25)] * np.cos(t[np.abs(t) < math.radians(25)])
        hist = np.bincount((v[v > 300] // 20).astype(int), minlength=3)
        peaks = np.convolve(hist, (1, 1, 1), "same")
        best = max(best, (int(peaks.max()), math.radians(deg), 20*int(peaks.argmax()) + 10))
    if best[0] < 1000:
        raise Problem("no ceiling found above the sensor")
    roll, distance = best[1:]
    tilt = np.zeros(2)
    usable = np.ones(scan.planes, bool)
    for step in range(40):
        gate = max(40, 200 * 0.8**step)
        p = scan.xyz(roll)
        u, v = scan.in_plane(roll)
        # Constant extent: a plane is measured by the same patch whatever the station.
        patch = (np.abs(u) < 0.6*distance) & (v > 0) & usable[scan.plane]
        e = p[:, 0]*tilt[0] + p[:, 1]*tilt[1] + v - distance
        use = patch & (np.abs(e) < gate)
        if use.sum() < 1000:
            raise Problem("the ceiling is not a plane above the sensor")
        jac = np.column_stack((u[use], p[use, 0], p[use, 1], -np.ones(use.sum())))
        delta = np.linalg.lstsq(jac, -e[use], rcond=None)[0]
        roll, tilt, distance = roll + delta[0], tilt + delta[1:3], distance + delta[3]
        if step == 25:
            # Drop whole stations that disagree (somebody next to the scanner, a slipped step).
            count = np.bincount(scan.plane[patch], minlength=scan.planes)
            good = np.bincount(scan.plane[use], minlength=scan.planes)
            usable = good > 0.3 * np.maximum(count, 1)
    normal = np.array((tilt[0], tilt[1], 1.0))
    size = np.linalg.norm(normal)
    fit = dict(roll=roll, normal=normal/size, distance=distance/size, std=float(e[use].std()),
               dropped=np.flatnonzero(~usable), planes=float(usable.mean()))
    if fit["planes"] < MIN_CEILING_PLANES or fit["std"] > MAX_CEILING_STD:
        raise Problem(f"poor ceiling fit: {100*fit['planes']:.0f} % of stations, "
                      f"residual {fit['std']:.0f} mm")
    return fit


def level(scan, fit):
    """Points with the ceiling horizontal, origin at the sensor, no turn about Z."""
    a, b, c = fit["normal"]
    # Shortest rotation that takes the ceiling normal to +Z.
    rot = np.array(((1 - a*a/(1+c), -a*b/(1+c), -a),
                    (-a*b/(1+c), 1 - b*b/(1+c), -b),
                    (a, b, c)))
    return scan.xyz(fit["roll"]) @ rot.T


def overlap_error(scan, roll):
    """Median gap between stations at a and a+180 deg, which see the same vertical plane."""
    u, v = scan.in_plane(roll)
    half = round((scan.planes - 1) * 0.9)          # 180 of 200 degrees
    near, gaps = scan.r < 6000, []
    step = max(1, (scan.planes - 1) // 200)
    for k in range(5*step, scan.planes - half, step):
        a, b = near & (scan.plane == k), near & (scan.plane == k + half)
        if a.sum() and b.sum():
            gaps.append(np.median(cKDTree(np.column_stack((-u[b], v[b]))).query(
                np.column_stack((u[a], v[a])))[0]))
    return float(np.mean(gaps)) if gaps else math.nan


def wall_cells(scan, fit, points):
    """Averaged near-vertical surface points (x, y, z) and their horizontal normals."""
    u, v = scan.in_plane(fit["roll"])
    lag = 6
    same = np.zeros(len(u), bool)
    same[lag:-lag] = scan.plane[2*lag:] == scan.plane[:-2*lag]
    du, dv = np.zeros(len(u)), np.zeros(len(u))
    du[lag:-lag], dv[lag:-lag] = np.abs(u[2*lag:] - u[:-2*lag]), np.abs(v[2*lag:] - v[:-2*lag])
    wall = points[same & (dv > 3*du) & (dv > 60) & (dv < 1000) & (scan.r < 8000)]
    # Keep the ceiling and whatever hangs from it out of the outline.
    wall = wall[wall[:, 2] < fit["distance"] - 100]
    if not len(wall):
        return np.empty((0, 3)), np.empty((0, 2)), np.empty(0, bool)
    key = np.floor(wall / (60, 60, 200)).astype(int)
    _, inverse, count = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    cells = np.column_stack([np.bincount(inverse, wall[:, i]) / count for i in range(3)])
    cells = cells[count >= 3]
    return (cells, *normals(cells))


def scaled(cells):
    return cells * (1, 1, 0.5)      # cells one layer apart still match, less readily


def normals(cells):
    tree = cKDTree(scaled(cells))
    out, ok = np.zeros((len(cells), 2)), np.zeros(len(cells), bool)
    for i, around in enumerate(tree.query_ball_point(scaled(cells), 250)):
        if len(around) < 6:
            continue
        xy = cells[around, :2] - cells[around, :2].mean(0)
        values, vectors = np.linalg.eigh(xy.T @ xy)
        ok[i] = values[0] < 0.08 * values[1]
        out[i] = vectors[:, 0]
    return out, ok


def turn_xy(p, a):
    c, s = math.cos(a), math.sin(a)
    return p @ np.array(((c, s), (-s, c)))


def match(src, ref, radius):
    """Nearest reference wall cell facing the same way: mask, index, distance to its line."""
    dist, index = cKDTree(scaled(ref[0])).query(scaled(src[0]))
    facing = np.abs(np.einsum("ij,ij->i", src[1], ref[1][index])) > 0.9
    gap = np.einsum("ij,ij->i", src[0][:, :2] - ref[0][index][:, :2], ref[1][index])
    return (dist < radius) & facing, index, gap


def quality(src, ref, radius=150):
    forward, _, gap = match(src, ref, radius)
    back, _, _ = match(ref, src, radius)
    if not forward.any():
        return dict(share=(0.0, 0.0), median=math.inf, p90=math.inf)
    gap = np.abs(gap[forward])
    return dict(share=(float(forward.mean()), float(back.mean())),
                median=float(np.median(gap)), p90=float(np.percentile(gap, 90)))


def align_walls(ref_cells, src_cells):
    """Point-to-line fit of the second scan about its own axis. Heights must already agree."""
    ref = tuple(a[ref_cells[2]] for a in ref_cells[:2])
    src = tuple(a[src_cells[2]] for a in src_cells[:2])
    if min(len(ref[0]), len(src[0])) < 100:
        return dict(dx=0.0, dy=0.0, turn=0.0, before=None, after=None,
                    problems=["too few wall points"])
    shift, angle, arc, problems, size = np.zeros(2), 0.0, 2000.0, [], math.inf

    def moved():
        cells = src[0].copy()
        cells[:, :2] = turn_xy(cells[:, :2], angle) + shift
        return cells, turn_xy(src[1], angle)

    for step in range(60):
        cells, facing = moved()
        found, index, gap = match((cells, facing), ref, max(150, 600 * 0.85**step))
        if found.sum() < 50:
            problems.append("too few matching walls")
            break
        n, e, rel = ref[1][index[found]], gap[found], cells[found, :2] - shift
        jac = np.column_stack((n, (n[:, 1]*rel[:, 0] - n[:, 0]*rel[:, 1]) / arc))
        weight = 1 / np.maximum(1, np.abs(e) / 25)
        normal = jac.T @ (jac * weight[:, None])
        values = np.linalg.eigvalsh(normal)
        if values[0] < 0.02 * values[-1]:
            problems.append("walls in one direction only")
            break
        delta = np.linalg.solve(normal, -jac.T @ (e * weight))
        shift, angle = shift + delta[:2], angle + delta[2] / arc
        size = float(np.abs(delta).max())
        if step > 12 and size < 0.05:
            break
    before, after = quality(src, ref), quality(moved(), ref)
    if not problems and size > 1:
        problems.append("did not settle")
    if np.hypot(*shift) > MAX_SHIFT or abs(math.degrees(angle)) > MAX_TURN:
        problems.append(f"correction beyond {MAX_SHIFT} mm / {MAX_TURN} deg")
    if min(after["share"]) < MIN_SHARE:
        problems.append(f"less than {100*MIN_SHARE:.0f} % of the walls match")
    if after["median"] > MAX_MEDIAN or after["p90"] > MAX_P90:
        problems.append("walls still apart")
    return dict(dx=float(shift[0]), dy=float(shift[1]), turn=math.degrees(angle),
                before=before, after=after, problems=problems)


def merge(first, second):
    """Points of both scans in the first scan's levelled frame, and the numbers found."""
    fits = [ceiling(s) for s in (first, second)]
    first, second = (s.without(f["dropped"]) for s, f in zip((first, second), fits))
    clouds = [level(s, f) for s, f in zip((first, second), fits)]
    lift = fits[0]["distance"] - fits[1]["distance"]
    clouds[1][:, 2] += lift
    raised = dict(fits[1], distance=fits[0]["distance"])      # ceiling in the common frame
    walls = align_walls(wall_cells(first, fits[0], clouds[0]),
                        wall_cells(second, raised, clouds[1]))
    if not walls["problems"]:
        clouds[1][:, :2] = turn_xy(clouds[1][:, :2], math.radians(walls["turn"])) + (
            walls["dx"], walls["dy"])
    return clouds, fits, lift, walls


def write_ply(path, clouds):
    colors = ((90, 150, 255), (255, 150, 60))
    kind = np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3)])
    data = np.empty(sum(map(len, clouds)), kind)
    data["xyz"] = np.vstack(clouds) / 1000
    data["rgb"] = np.repeat(colors[:len(clouds)], [len(c) for c in clouds], axis=0)
    names = "".join(f"property float {n}\n" for n in "xyz")
    names += "".join(f"property uchar {n}\n" for n in ("red", "green", "blue"))
    with open(path, "wb") as out:
        out.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(data)}\n"
                  f"{names}end_header\n".encode())
        out.write(data.tobytes())


def write_png(path, clouds, ceiling_z):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    everything = np.vstack(clouds)
    low, high = np.percentile(everything, (1, 99), axis=0) + np.array(((-300,), (300,)))
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.5))
    views = (("top, ceiling removed", 0, 1, lambda p: p[:, 2] < ceiling_z - 150),
             ("side, slice |y| < 100 mm", 0, 2, lambda p: np.abs(p[:, 1]) < 100),
             ("front, slice |x| < 100 mm", 1, 2, lambda p: np.abs(p[:, 0]) < 100))
    for ax, (title, i, j, pick) in zip(axes, views):
        for cloud, color, name in zip(clouds, ("tab:blue", "tab:orange"), ("first", "second")):
            p = cloud[pick(cloud)]
            p = p[::max(1, len(p) // 60000)]
            ax.plot(p[:, i] / 1000, p[:, j] / 1000, ",", color=color, alpha=0.6)
            ax.plot([], [], "s", color=color, label=name)
        ax.set(title=title, xlabel="xyz"[i] + " (m)", ylabel="xyz"[j] + " (m)", aspect="equal",
               xlim=(low[i]/1000, high[i]/1000), ylim=(low[j]/1000, high[j]/1000))
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def load(files, revs):
    """One Scan per height, from one recording with both or from one recording each."""
    logs = []
    for path in files:
        raw = path.read_bytes()
        stations, info = read_log(raw)
        found = [(f"{path.name} scan 0", stations, info)] if stations else []
        for n in info["scans"]:
            if n:
                found.append((f"{path.name} scan {n}", *read_log(raw, n)))
        if not found:
            raise Problem(f"{path}: no scan markers. Record J6 with a live or fine build")
        if len(files) == 2 and len(found) != 1:
            raise Problem(f"{path} already holds {len(found)} scans; pass it alone")
        logs += found
    scans = []
    for name, stations, info in logs:
        planes = max(stations) + 1
        print(f"{name}: {len(stations)} stations, {info['retries']} retries, "
              f"SW2={int(info['clockwise'])}"
              + ("" if info["finished"] else ", no end-of-scan marker"))
        if revs and REVS.get(planes, revs) != revs:
            raise Problem(f"--revs {revs} does not fit {planes} stations "
                          f"({REVS[planes]} turns each)")
        scans.append(from_stations(stations, info["clockwise"]))
    if len(scans) == 2 and scans[0].clockwise != scans[1].clockwise:
        raise Problem("SW2 differs between the two scans")
    return scans


def report_ceiling(name, scan, fit):
    a, b, c = fit["normal"]
    print(f"{name}: sensor to ceiling {fit['distance']:.0f} mm (square to it), "
          f"residual {fit['std']:.1f} mm")
    print(f"  LiDAR roll {math.degrees(fit['roll']):.2f} deg, axis tilt "
          f"{math.degrees(math.acos(min(1, c))):.2f} deg, stations left out {fit['dropped'].tolist()}")
    print(f"  0-20 deg overlap error: {overlap_error(scan, 0):.0f} mm uncorrected, "
          f"{overlap_error(scan, fit['roll']):.0f} mm with this roll")


def main():
    global LATERAL
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", type=Path, nargs="+", help="one recording, or one per height")
    parser.add_argument("--revs", type=int, choices=(1, 3),
                        help="LiDAR turns per station (default: from the number of stations)")
    parser.add_argument("--lateral", type=float, default=LATERAL,
                        help="laser plane behind the motor axis when recorded, mm (negative: in front)")
    parser.add_argument("--out", type=Path, help="output name (default: first file + _merged)")
    cfg = parser.parse_args()
    if len(cfg.files) > 2:
        parser.error("pass one or two recordings")
    LATERAL = cfg.lateral
    scans = load(cfg.files, cfg.revs)
    if len(scans) == 2:
        clouds, fits, lift, walls = merge(*scans)
    else:
        fits = [ceiling(scans[0])]
        clouds = [level(scans[0].without(fits[0]["dropped"]), fits[0])]
    for name, scan, fit in zip(("first", "second"), scans, fits):
        report_ceiling(name, scan, fit)
    if len(scans) == 2:
        print(f"second scan is {lift:+.0f} mm higher")
        print(f"walls: dx {walls['dx']:+.0f} mm, dy {walls['dy']:+.0f} mm, "
              f"turn {walls['turn']:+.2f} deg")
        for name in ("before", "after"):
            q = walls[name]
            if q:
                print(f"  {name}: {100*q['share'][0]:.0f} % / {100*q['share'][1]:.0f} % of wall "
                      f"cells matched, residual median {q['median']:.0f} mm, P90 {q['p90']:.0f} mm")
        print("  applied" if not walls["problems"] else
              "  NOT applied, height only: " + "; ".join(walls["problems"]))
    for cloud in clouds:
        cloud[:, 2] += HEIGHT
    out = cfg.out or cfg.files[0].with_name(cfg.files[0].stem + "_merged")
    out.parent.mkdir(parents=True, exist_ok=True)
    write_ply(out.with_suffix(".ply"), clouds)
    write_png(out.with_suffix(".png"), clouds, HEIGHT + fits[0]["distance"])
    print(f"wrote {out.with_suffix('.ply')} ({sum(map(len, clouds))} points) "
          f"and {out.with_suffix('.png')}")


if __name__ == "__main__":
    try:
        main()
    except (Problem, OSError) as error:
        sys.exit(f"error: {error}")
