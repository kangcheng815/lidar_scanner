"""Rehearsal of several scanner positions with the board's exact arithmetic.

  python sim/check_stations.py room       four places in the synthetic room, x, y, height,
                                          heading and base tilt all different
  python sim/check_stations.py recorded   the four real scans of 2026-12-24 (captures/), taken
                                          at one spot with two heights and four headings
  python sim/check_stations.py moved      the real room of those recordings, seen again from places
                                          up to 3.5 m away: other recordings than the first
                                          scan, thinned to what is visible and in range there
  python sim/check_stations.py wrong      a scan of another room, or one too far away, must
                                          be refused; the scans before it must survive
No argument: all. Pictures and point clouds go to captures/rehearsal_*.
"""
import math
import sys
from pathlib import Path

import numpy as np

import multi_room as room

ROOT = Path(__file__).resolve().parents[1]
import board_model
import merge_heights
from range_model import process_plane


def recorded_as(station, rng, boxes=room.ROOM):
    """One synthetic scan, filtered as on the board."""
    theta, r, strength, k = room.sweep(station, rng, room=boxes)
    out, previous = [], {}
    order = np.split(np.arange(len(k)), np.flatnonzero(np.diff(k)) + 1)
    for part in order:
        samples = [v for v in zip(theta[part].tolist(), r[part].tolist(), strength[part].tolist()) if v[1] >= 200]
        kept, previous = process_plane(samples, previous)
        out.append(np.column_stack((np.array(kept)[:, :2], np.full(len(kept), k[part[0]]))))
    t, d, p = np.vstack(out).T
    return merge_heights.Scan(np.radians(t/100), d, p, 401, station.clockwise)


def save(name, board, title):
    out = ROOT / "captures" / f"rehearsal_{name}"
    out.parent.mkdir(exist_ok=True)
    places = [(e["pose"][1], e["pose"][2], 1300 + board.ceilings[0] - e["ceiling"])
              for e in board.log if not e["fault"]]
    board_model.write_ply(out.with_suffix(".ply"), board.clouds)
    board_model.write_png(out.with_suffix(".png"), board.clouds, places, 1300 + board.ceilings[0], title)
    print(f"  wrote {out}.ply and .png")


def wall_gap(board, scans):
    q = board_model.agreement(scans, board.clouds)
    return q["median"], q["p90"]


def check_room():
    rng = np.random.default_rng(1225)
    stations = room.STATIONS
    scans = [recorded_as(s, rng) for s in stations]
    board, _ = board_model.replay(scans, names=[f"place {i}" for i in range(4)])
    first = stations[0]
    for station, entry in zip(stations, board.log):
        assert entry["fault"] == 0, "a good scan was refused"
        x, y, heading = room.true_pose(first, station)
        h, dx, dy = entry["pose"]
        turn = (board_model.pose_model.degrees(h) - heading + 180) % 360 - 180
        lift = board.ceilings[0] - entry["ceiling"] - (station.height - first.height)
        print(f"  true x {x:.0f}, y {y:.0f}, z {station.height-first.height:+.0f}, turned {heading:+.1f}: "
              f"off by {math.hypot(dx-x, dy-y):.0f} mm, {abs(lift):.0f} mm in height, {abs(turn):.2f} deg")
        assert math.hypot(dx-x, dy-y) < 25 and abs(lift) < 10 and abs(turn) < 0.5, "misplaced"
    for n in (2, 3, 4):
        part = board_model.Board()
        part.clouds = board.clouds[:n]
        median, p90 = wall_gap(part, scans[:n])
        assert median < 15 and p90 < 40, (median, p90)
    save("room", board, "synthetic room, four places, as the board stores them")
    print("PASS room: four places")


def check_recorded():
    files = [ROOT / "captures" / n for n in ("heights.bin", "bracket2.bin", "high.bin")]
    if not all(f.exists() for f in files):
        print("SKIP recorded: no recordings")
        return
    scans = [s for f in files for s in merge_heights.load([f], None)]
    for scan in scans:
        scan.clockwise = True                  # SW2 was wrong in two of them
    board, kept = board_model.replay(scans, names=("heights 1", "heights 2", "bracket2", "high"))
    assert [e["fault"] for e in board.log] == [0]*4
    for entry in board.log:
        assert math.hypot(*entry["pose"][1:]) < 60, "all were taken at one spot"
    three = board_model.Board()
    three.clouds = board.clouds[:3]            # high.bin has a slipped turntable
    median, p90 = wall_gap(three, kept[:3])
    assert median < 15 and p90 < 45, (median, p90)
    save("recorded", board, "four recordings of 2026-12-24, as the board stores them")
    print("PASS recorded: four real scans")


def seen_from(cloud, place, heading, tilt, rng):
    """Points of a cloud that a scanner at place sees, in its own tilted frame."""
    p = (cloud - place) @ room.turn(heading) @ room.upright(tilt)
    r = np.linalg.norm(p, axis=1)
    across = np.floor(np.degrees(np.arctan2(p[:, 1], p[:, 0]))).astype(int) + 180
    up = np.floor(np.degrees(np.arcsin(np.clip(p[:, 2] / np.maximum(r, 1), -1, 1)))).astype(int) + 90
    cell = across*200 + up
    nearest = np.full(cell.max()+1, np.inf)
    np.minimum.at(nearest, cell, r)
    p = p[(r < nearest[cell]*1.05 + 80) & (r > 250) & (r < 8000)]
    r = np.linalg.norm(p, axis=1)[:, None]
    return np.rint(p * (1 + rng.normal(0, 4, r.shape)/r) + (0, 0, 1300)).astype(int)


def check_moved():
    files = [ROOT / "captures" / n for n in ("heights.bin", "bracket2.bin")]
    if not all(f.exists() for f in files):
        print("SKIP moved: no recordings")
        return
    rng = np.random.default_rng(25)
    scans = [s for f in files for s in merge_heights.load([f], None)]
    for scan in scans:
        scan.clockwise = True
    source, _ = board_model.replay(scans, log=lambda *a: None)
    worst = np.zeros(3)
    places = [((900, -2600, 250), 8), ((-1500, 1900, -300), -17), ((300, 3400, 100), 12), ((-900, -3400, -200), 170)]
    # The borrowed ceiling is thin away from its scanner; a real scan has 8000 points overhead.
    few = 80
    pictures = board_model.Board(min_points=few)
    assert pictures.add(board_model.scan_points(scans[0], board_model.calibration())) == 0
    for n, ((x, y, z), heading) in enumerate(places):
        # The first scan is not part of what the other places see.
        cloud = np.vstack(source.clouds[1:])
        points = seen_from(cloud, np.array((x, y, 1300+z)), heading, rng.uniform(-1.2, 1.2, 2), rng)
        board = board_model.Board(min_points=few)
        board.add(board_model.scan_points(scans[0], board_model.calibration()))
        code = board.add(points)
        entry = board.log[-1]
        h, dx, dy = entry["pose"]
        turn = (board_model.pose_model.degrees(h) - heading + 180) % 360 - 180
        lift = board.ceilings[0] - entry["ceiling"] - z
        print(f"  x {x:+d}, y {y:+d}, z {z:+d}, turned {heading:+d}: code {code}, {100*entry['share']:.0f} % found, "
              f"next {100*entry['runner']:.0f} %, off by {math.hypot(dx-x, dy-y):.0f} mm, {lift:+d} mm in height, "
              f"{turn:+.2f} deg")
        assert code == 0, "refused"
        worst = np.maximum(worst, (math.hypot(dx-x, dy-y), abs(lift), abs(turn)))
        if n < 3:
            pictures.add(points)
    assert worst[0] < 60 and worst[1] < 25 and worst[2] < 0.6, worst
    save("moved", pictures, "the real room, first scan real, the others seen again from other places")
    print("PASS moved: four other places in the real room")


def check_wrong():
    rng = np.random.default_rng(7)
    other = [((0, 0, 0), (3000, 2600, 3000)), ((0, 1800, 0), (900, 2600, 3000))]
    # Two rooms joined by a door, 10 m apart.
    hall = [((0, 0, 0), (14000, 5000, 3000)), ((6400, 0, 0), (6600, 3600, 3000)), ((8000, 3200, 0), (14000, 5000, 3000)),
            ((11000, 0, 0), (12000, 900, 3000)), ((2500, 0, 0), (3300, 900, 2300))]
    good = recorded_as(room.STATIONS[0], rng)
    near, far = room.Station(2000, 2500, 1300, 0), room.Station(12800, 2000, 1200, 3)
    for name, pair in (("another room", (good, recorded_as(room.Station(1700, 1200, 1300, 4), rng, other))),
                       ("too far away", (recorded_as(near, rng, hall), recorded_as(far, rng, hall)))):
        board, _ = board_model.replay(pair)
        assert board.log[1]["fault"] == 6 and len(board.clouds) == 1, name
        print(f"PASS wrong: {name} refused")


if __name__ == "__main__":
    parts = dict(room=check_room, recorded=check_recorded, moved=check_moved, wrong=check_wrong)
    for name in sys.argv[1:] or parts:
        parts[name]()
