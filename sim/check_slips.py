"""Check tools/align_scans.py: a synthetic room with a known answer, then the real recordings.

The synthetic turntable drifts and slips in the second scan, the LiDAR sends angles that
are not centred, and its beam sweeps a cone, as measured on the real one. Every sample must
come back to where it really was. Real recordings (captures/, not in git) are used if present.
Run one part with: python sim/check_slips.py synthetic | pair | heights
"""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "sim")]
import align_scans as al
import merge_heights as mh
from check_heights import cast, rotation

SLIP_AT, SLIP, NOISE = 137, 4.0, 8            # station, deg, mm
LATERAL, OFFSET, ROLL, LEAN, BEAM = 2, 3, 0.6, -1.6, -0.97


def scan_room(rng, origin, yaw, tilt, error):
    """One scan as recorded, and where each sample really is. error: deg at each station."""
    stations = np.arange(401)
    plane = np.repeat(stations, 660)
    t = rng.uniform(0, math.tau, len(plane))
    blank = mh.Scan(t, t, plane, 401, True)
    a = blank.alpha + np.radians(error)[plane]
    s, c = np.sin(a), np.cos(a)
    pose = rotation((0, 0, 1), yaw) @ rotation(*tilt)

    def world(u, v, w):                         # clockwise turntable, as in Model.points
        return np.column_stack((u*s - w*c, u*c + w*s, v)) @ pose.T
    start = world(np.full(len(t), OFFSET), 0*t, np.full(len(t), LATERAL)) + origin
    ray = world(np.sin(t), np.cos(t), math.radians(LEAN)*np.cos(t) + math.radians(BEAM))
    r = cast(start, ray)
    true = start + ray * r[:, None]
    seen = np.rint(r + rng.normal(0, NOISE, len(r)))
    sent = t + math.radians(ROLL) + np.arctan((0.11923*seen - 18.975571) / (seen + 5.9))
    return mh.Scan(sent, seen, plane, 401, True), true


def misplaced(model, truths):
    """Distance of every sample from its true position, after one common rigid move."""
    mine = np.vstack([model.points(i, np.arange(len(t))) for i, t in enumerate(truths)])
    true = np.vstack(truths)
    a, b = mine - mine.mean(0), true - true.mean(0)
    u, _, v = np.linalg.svd(a.T @ b)
    turn = u @ np.diag((1, 1, np.sign(np.linalg.det(u @ v)))) @ v
    return np.linalg.norm(a @ turn - b, axis=1)


def report(name, good, text):
    print(f"{'PASS' if good else 'FAIL'} {name}: {text}")
    assert good, name


def synthetic():
    rng = np.random.default_rng(815)
    k = np.arange(401)
    drift = 0.8 * np.sin(k / 90)
    slipped = drift[::-1] + SLIP * (k < SLIP_AT)
    first, a = scan_room(rng, np.array((0, 0, 0.0)), 0, ((1, 0, 0), 0.7), drift)
    second, b = scan_room(rng, np.array((25, -15, 80.0)), 160, ((0.6, 0.8, 0), 1.2), slipped)
    model = al.align([first, second])
    off = misplaced(model, (a, b))
    sizes = np.degrees(model.x[model.part(1)[1]])
    main = int(np.abs(sizes).argmax())
    report("slip found", abs(model.jumps[1][main] - SLIP_AT) <= 3 and abs(sizes[main] + SLIP) < 1,
           f"{sizes[main]:+.1f} deg at station {model.jumps[1][main]}, true {-SLIP:+.1f} at {SLIP_AT}")
    lift = model.x[model.at(1)+5] - model.x[model.at(0)+5]
    report("height difference", abs(lift - 80) < 5, f"{lift:.1f} mm, true 80")
    report("samples back in place", np.median(off) < 15 and np.percentile(off, 95) < 50,
           f"median {np.median(off):.0f} mm, P95 {np.percentile(off, 95):.0f} mm")
    rigid = misplaced(al.align([first, second], rigid=True), (a, b))
    report("needed", np.percentile(rigid, 95) > 2*np.percentile(off, 95),
           f"moved as rigid bodies P95 is {np.percentile(rigid, 95):.0f} mm")


def real(files, limits):
    paths = [ROOT / "captures" / f for f in files]
    if not all(p.exists() for p in paths):
        print(f"SKIP {files}: not found")
        return
    scans = mh.load(paths, None)
    for s in scans:
        s.clockwise = True
    q = al.quality(al.align(scans))
    report(" + ".join(files), q["median"] < limits[0] and q["p90"] < limits[1] and q["within"] > limits[2],
           f"median {q['median']:.1f} mm, P90 {q['p90']:.0f} mm, {100*q['within']:.0f} % within 30 mm")


if __name__ == "__main__":
    parts = dict(synthetic=synthetic,
                 pair=lambda: real(("bracket2.bin", "high.bin"), (4, 20, 0.95)),
                 heights=lambda: real(("heights.bin",), (4, 20, 0.95)))
    for name in sys.argv[1:] or parts:
        parts[name]()
