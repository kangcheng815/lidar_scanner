"""Check tools/merge_heights.py against a synthetic room and a real recording.

Two scans of a known room, the second 300 mm higher and moved by hand, go
through the recording format, the range filter and the merge. The real
recording (captures/room1.bin, not in git) is used when present: it must level,
and one of its LiDAR turns against another must give no height difference.
"""
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import merge_heights as mh
from gen_scan_table import one_way
from ld14p_model import build_packet, point_angles
from scan_log import read_log

ROLL, NOISE = 8.57, 12                # deg, mm
# A new bracket may sit at any roll; this value only has to be recovered.
LIFT, DX, DY, YAW = 300, 30, -20, 1.5 # mm, deg: pose of the second scan
CEILING = 2200                        # mm above the first sensor
LIMITS = dict(lift=5, roll=0.1, xy=8, yaw=0.2)
WALLS = ((-2600, 3100), (-2200, 2700), (-1200, CEILING))
BOXES = (((1500, 2100), (-900, -100), (-1200, 700)),       # cupboard
         ((-1800, -900), (1200, 1900), (-1200, -400)),     # table
         ((-2600, -2200), (-2200, -1200), (-1200, 1000)))


def rotation(axis, deg):
    a, (x, y, z) = math.radians(deg), axis
    k = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
    return np.eye(3) + math.sin(a)*k + (1-math.cos(a))*k@k


def cast(origin, d):
    """Distance along unit rays to the room shell or the nearest box."""
    with np.errstate(divide="ignore", invalid="ignore"):
        lo, hi = np.array(WALLS, float).T
        out = np.where(d > 0, (hi-origin)/d, (lo-origin)/d)
        r = np.min(np.where(d == 0, np.inf, out), axis=1)
        for box in BOXES:
            lo, hi = np.array(box, float).T
            a, b = (lo-origin)/d, (hi-origin)/d
            near, far = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            r = np.where((near < far) & (near > 0), np.minimum(r, near), r)
    return r


def record(rng, scan, origin, yaw, tilt, clockwise=False):
    """Bytes the PC would receive for one 401-station scan."""
    pose = rotation((0, 0, 1), yaw) @ rotation(*tilt)
    out = bytearray()

    def marker(state, plane):
        fields = (clockwise << 6 | state, scan << 6 | plane >> 7, plane & 127)
        out.extend((0xA5, *(0x80 | f for f in fields), 0x80 | fields[0] ^ fields[1] ^ fields[2]))

    for k, (target, _, _) in enumerate(one_way()):
        first = int(rng.integers(36000))
        starts = [(first + 648*p) % 36000 for p in range(57)]
        angles = np.array([point_angles(s, (s+594) % 36000) for s in starts])
        t = np.radians(angles.ravel()/100 - ROLL)
        a = math.tau*target/4096
        side = np.array((math.sin(a) if clockwise else -math.sin(a), math.cos(a), 0))
        ahead = np.array((math.cos(a), math.sin(a)*(-1 if clockwise else 1), 0))
        d = (np.outer(np.sin(t), side) + np.outer(np.cos(t), (0, 0, 1))) @ pose.T
        r = cast(np.array(origin) - mh.LATERAL * (pose @ ahead), d)
        r = np.rint(r + rng.normal(0, NOISE, len(r))).astype(int)
        if k == 0:
            r[:] = rng.integers(400, 900, len(r))        # somebody pressing the button
        r[rng.random(len(r)) < 0.05] = 0
        marker(32, k)
        for start, ranges in zip(starts, r.reshape(57, 12)):
            out.extend(build_packet(2160, start, [(int(v), 180) for v in ranges],
                                    (start+594) % 36000, 0))
        marker(0, k)
    marker(16, 400)
    return bytes(out)


def scans_of(raw, name="heights.bin"):
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / name
        path.write_bytes(raw)
        return mh.load([path], None)


def check(name, value, limit):
    print(f"{'PASS' if abs(value) <= limit else 'FAIL'} {name}: off by {value:+.2f}, limit {limit}")
    assert abs(value) <= limit, name


def synthetic(clockwise):
    rng = np.random.default_rng(7670)
    tilts = (((1, 0, 0), 1.9), ((0.6, 0.8, 0), 0.8))
    low = record(rng, 0, (0, 0, 0), 0, tilts[0], clockwise)
    high = record(rng, 1, (DX, DY, LIFT), YAW, tilts[1], clockwise)
    _, info = read_log(low + high)
    assert info["scans"] == [0, 1]
    first, second = scans_of(low + high)
    _, fits, lift, walls = mh.merge(first, second)
    assert not walls["problems"], walls
    print("walls:", walls["after"])
    check("height difference (mm)", lift - LIFT, LIMITS["lift"])
    for n, fit in enumerate(fits):
        check(f"roll of scan {n} (deg)", math.degrees(fit["roll"]) - ROLL, LIMITS["roll"])
        assert 0 in fit["dropped"] and len(fit["dropped"]) < 5, fit["dropped"]
    check("dx (mm)", walls["dx"] - DX, LIMITS["xy"])
    check("dy (mm)", walls["dy"] - DY, LIMITS["xy"])
    check("turn (deg)", walls["turn"] - YAW, LIMITS["yaw"])
    return low, first


def rejected(low, first):
    rng = np.random.default_rng(1)
    far = scans_of(record(rng, 1, (500, 0, LIFT), 0, ((1, 0, 0), 0)))[0]
    _, _, lift, walls = mh.merge(first, far)
    assert walls["problems"], "a 500 mm shift must not be applied"
    check("height with rejected walls (mm)", lift - LIFT, LIMITS["lift"])
    print("PASS rejected:", walls["problems"])
    for stations, why in (({k: [] for k in range(150)}, "incomplete"),
                          ({k: [] for k in range(401)}, "empty stations")):
        try:
            mh.from_stations(stations, False)
        except mh.Problem as error:
            print(f"PASS {why}: {error}")
        else:
            raise AssertionError(why)


def real(path):
    if not path.exists():
        print(f"SKIP real recording: {path} not found")
        return
    mh.LATERAL = -15      # recorded with the bracket used before 2026-12-24
    stations, info = read_log(path.read_bytes())
    whole = mh.from_stations(stations, info["clockwise"])
    fit = mh.ceiling(whole)
    check("room1 roll (deg)", math.degrees(fit["roll"]) - ROLL, 0.15)
    before, after = mh.overlap_error(whole, 0), mh.overlap_error(whole, fit["roll"])
    print(f"room1 overlap error {before:.0f} -> {after:.0f} mm")
    assert before > 200 and after < 40
    one, two = (mh.from_stations(stations, info["clockwise"], 1, n) for n in (0, 1))
    _, _, lift, walls = mh.merge(one, two)
    assert not walls["problems"], walls
    check("room1 turn 1 against turn 2, height (mm)", lift, 3)
    check("room1 turn 1 against turn 2, shift (mm)", math.hypot(walls["dx"], walls["dy"]), 5)
    check("room1 turn 1 against turn 2, turn (deg)", walls["turn"], 0.1)


if __name__ == "__main__":
    synthetic(True)
    rejected(*synthetic(False))
    real(ROOT / "captures/room1.bin")
    print("PASS heights")
