"""Vectors and checks for the board's alignment of several scans.

tb_mount   live_mount and polar_xyz against board_model.project
tb_height  height_align against height_model
tb_pose    pose_search against pose_model, on outlines of the synthetic room
tb_align   everything from serial packets to the picture: scans from other places,
           one without a ceiling, one of another room, one done again
           With -d REDO, in the folders redo_first and redo_full: SW3 after kept and
           after dropped scans, clockwise, up to the board's four scans
"""
import math
import sys
from pathlib import Path

import numpy as np

import multi_room as room
from board_model import Board, calibration, project
from check_live import process_plane, render, rgb444_to_rgb8, shaded_cloud, write_png
from gen_scan_table import write_table
from height_model import MAX_OFFSET, align
from ld14p_model import build_packet
from multi_room import Station
from pointcloud import read_mem, unpack_points
from pose_model import Level, degrees, move, search

POSES, TURN, PACKETS = range(0, 37, 4), 72, 61
UNIT_MIN, SCAN_MIN, SCAN_CELLS, SCAN_SHARE, SCANS = 40, 60, 10, 6, 3
SMALL = Level(7, 7, 32, 32, 3, 128)              # coarse level of tb_align
# Twice the other way round, so that every parameter takes part with both signs.
CALIBRATIONS = (calibration(), dict(ROLL=-857, RADIAL=40, LATERAL=-15, LEAN=1500, CONE=900))


def word(xyz, low=0):
    x, y, z = (int(v) & 65535 for v in xyz)
    return x << 48 | y << 32 | z << 16 | low


def words(xyz, low):
    return "".join(f"{word(p, int(m)):016x}\n" for p, m in zip(xyz, low))


def mount_cases():
    rng = np.random.default_rng(1225)
    n = 3000
    theta = np.r_[rng.integers(0, 36000, n-8), 0, 35999, 9000, 9001, 18000, 26999, 27000, 27001]
    r = np.r_[rng.integers(200, 12000, n-12), 200, 2047, 2048, 2049, 4095, 32767, 32768, 65535, 200, 300, 400, 8000]
    a = rng.uniform(0, math.tau, n)
    c, s = np.rint(65536*np.cos(a)).astype(int), np.rint(65536*np.sin(a)).astype(int)
    lines = []
    for which, cal in enumerate(CALIBRATIONS):
        for clockwise in (0, 1):
            xyz = project(theta, r, c, s, clockwise, cal)
            clip = (np.abs(2*xyz + 1) > 65535).any(1)
            lines += [f"{which} {clockwise} {t} {d} {i} {j} {int(k)} {word(p) >> 16:012x}"
                      for t, d, i, j, k, p in zip(theta, r, c, s, clip, xyz)]
    Path("mount.svh").write_text("".join(f"localparam integer {k}_{n}={v};\n"
                                         for n, cal in zip("AB", CALIBRATIONS) for k, v in cal.items()))
    Path("mount_cases.txt").write_text("\n".join(lines) + "\n")
    print(f"Projection cases: {len(lines)}")


def height_cases():
    rng = np.random.default_rng(1224)

    def ceiling(height, slope=(0, 0), squares=range(9), n=80, spread=8):
        points = []
        for k in squares:
            xy = rng.integers(-256, 257, (n, 2)) + ((k % 3 - 1)*1024, (k//3 - 1)*1024)
            points.append(np.c_[xy, 1300 + height + np.rint(xy @ slope).astype(int)
                                + rng.integers(-spread, spread+1, n)])
        room = np.c_[rng.integers(-3000, 3001, (100, 2)), rng.integers(-200, 1400, 100)]
        points = np.vstack(points + [room])
        return points[rng.permutation(len(points))]

    # Just inside and just outside every limit; a wrong comparison moves the median.
    edge = [(x, y, 1300+r) for x, y in ((256, -256), (-256, 256), (257, 0), (0, -257), (-257, 5), (3, 257))
            for r in (299, 300, 8191, 8192)]
    exact = lambda height, n: np.array([(0, 0, 1300+height)]*n)
    halves = lambda inner, outer: np.vstack([exact(1000, inner//2), exact(1050, inner-inner//2),
                                             exact(1051, outer)])
    far = lambda z: np.array([(5000, 1, z), (32767, -32768, z), (-32768, 32767, -z)])
    groups = [
        (np.vstack([ceiling(1500), edge]),
         [np.vstack([ceiling(1200), edge]), ceiling(1801), exact(1200, UNIT_MIN-1), exact(1200, UNIT_MIN),
          exact(1200, UNIT_MIN+1), ceiling(1300, spread=400), np.array([(900, 0, 10)])]),
        (np.vstack([ceiling(2000, (0.02, -0.03)), far(32767)]),
         [np.vstack([ceiling(1400, (-0.015, 0.04)), far(-32767)]),
          ceiling(1700, (0.03, 0.02), (1, 3, 4, 6, 8)),            # one side of a row missing
          ceiling(1700, (0.03, -0.02), (0, 1, 3, 4)),              # stands in a corner
          ceiling(1700, (0.03, 0.02), (4,)), ceiling(1700, (0.09, -0.099)), ceiling(1700, (0.2, -0.12)),
          ceiling(1700, (0.03, 0.02), (0, 1, 2, 3, 5, 6, 7, 8)),   # nothing straight above
          ceiling(2500, n=20), ceiling(2500, (0.01, 0.01), n=UNIT_MIN)]),
        (exact(2000, 60), [exact(500, 60), exact(499, 60), exact(3500, 60), exact(3501, 60)]),
        (exact(2500, 60), [np.vstack([exact(1100, 60), far(31368)])]),
        (exact(1100, 60), [np.vstack([exact(2500, 60), far(-31368)])]),
        (halves(60, 60), [halves(80, 20)]),
        (np.array([(0, 0, 1300+v) for v in range(300, 8000, 60)]), [exact(1200, 60)]),
        (exact(8191, 60), [exact(8100, 60), exact(6691, 60)]),
        (exact(300, 60), [exact(330, 60), exact(1800, 60)]),
    ]
    lines, refused, good = [], 0, 0
    for first, others in groups:
        a = None
        for later, points in [(0, first)] + [(1, p) for p in others]:
            points = np.asarray(points)
            moved, own, _ = align(a if later else None, points, UNIT_MIN)
            if not later:
                a = own
            bad = moved is None
            refused += bad
            good += not bad
            start = len(first) if later else 0
            lines.append(f"{later} {start} {start+len(points)} {a} {own} {int(bad)}")
            low = rng.integers(0, 65536, len(points))
            lines += [f"{word(p, int(m)):016x} {word(q, int(m)):016x}"
                      for p, q, m in zip(points, points if bad else moved, low)]
    assert refused >= 8 and good >= 15 and MAX_OFFSET == 1500
    Path("height_cases.txt").write_text("\n".join(lines) + "\n")
    print(f"Height cases: {good} aligned, {refused} refused")


def outline(boxes, count, rng, low=1000, high=3000):
    """Points on the vertical faces of boxes, as seen by no scanner in particular."""
    faces = [(i, axis, side) for i in range(len(boxes)) for axis in (0, 1) for side in (0, 1)]
    points = []
    for i, axis, side in faces:
        a, b = np.array(boxes[i][0], float), np.array(boxes[i][1], float)
        n = max(2, int(count * (b[1-axis]-a[1-axis]) / 40000))
        p = np.empty((n, 3))
        p[:, axis] = (a, b)[side][axis]
        p[:, 1-axis] = np.linspace(a[1-axis], b[1-axis], n)
        p[:, 2] = rng.uniform(low, high, n)
        points.append(p)
    p = np.vstack(points)
    return p + rng.normal(0, 4, p.shape)


def pose_cases():
    """The first case runs with the board's own coarse level, the others with small ones."""
    rng = np.random.default_rng(12)
    lines, seen = [], []

    def case(coarse, cells, ref, place, boxes=None, count=500, expect=None, extra=()):
        x, y, heading = place
        new = outline(boxes, count, rng) if boxes is not None else outline(ref, count, rng)
        new = (new - (x, y, 0)) @ room.turn(heading)              # world to the scanner's frame
        first = np.rint(np.vstack([outline(ref, 4*count, rng), *extra])).astype(int)
        second = np.rint(new[rng.permutation(len(new))]).astype(int)
        # Also points that must be ignored: too high, too low, too far away.
        second = np.vstack([second, [(0, 0, 3151), (10, 0, 1999), (8192, 0, 2500), (0, -8193, 2500)]])
        pose, info = search(first, second, 2000, coarse=coarse, min_cells=cells)
        print(f"  cells {info['cells']}, {100*info['share']:.0f} % hit, runner {100*info['runner']:.0f} %, ",
              "refused" if pose is None else f"{degrees(pose[0]):.2f} deg {pose[1:]}", f"true {place}")
        assert (pose is None) == (expect is False), "unexpected verdict"
        if pose is not None and expect is not None:
            miss = (degrees(pose[0]) - heading + 180) % 360 - 180
            assert abs(miss) < 0.4 and max(abs(pose[1]-x), abs(pose[2]-y)) < 25, "wrong pose"
        after = second if pose is None else move(second, pose)
        low = rng.integers(0, 65536, len(second))
        head = [coarse.turns, coarse.turn, coarse.half, cells, len(first), len(first)+len(second),
                *(pose or (0, 0, 0)), int(pose is None)]
        lines.append((coarse, " ".join(map(str, head)) + "\n" + words(first, rng.integers(0, 65536, len(first)))
                      + "".join(f"{word(p, int(m)):016x} {word(q, int(m)):016x}\n"
                                for p, q, m in zip(second, after, low))))
        seen.append(pose is None)

    full, small = Level(7, 7, 256, 32, 32, 128), Level(7, 7, 256, 32, 4, 128)
    house = [b for b in room.ROOM if b[1][2] > 2000]
    case(full, 10, house, (2700, -1900, 131), count=22, expect=True)
    case(small, 40, house, (-300, 420, 9), expect=True)
    case(small, 40, house, (350, -100, -151), expect=True)
    plain = [((-3000, -2000, 0), (3000, 2000, 3000))]
    case(small, 40, plain, (100, 60, 12), expect=True)            # looks alike after half a turn
    case(small, 40, plain, (0, 0, 90), expect=False)              # 90 and -90 fit alike
    case(small, 20, house, (0, 0, 5), boxes=[((-900, -700, 0), (1000, 800, 3000))], expect=False)
    clutter = [((-1700, -1300, 0), (2100, -700, 3000)), ((-2300, -300, 0), (-1900, 1500, 3000))]
    case(small, 40, plain, (0, 0, 6), boxes=plain + clutter, expect=False)      # half unknown, and alike
    case(small, 40, house, (0, 0, 0), count=20, expect=False)     # too few walls
    for name, pick in (("pose_full.txt", [c for c in lines if c[0] is full]),
                       ("pose_cases.txt", [c for c in lines if c[0] is small])):
        Path(name).write_text("".join(text for _, text in pick))
    print(f"Pose cases: {len(seen)-sum(seen)} placed, {sum(seen)} refused")


# Stations of tb_align. The turntable stops every 20 degrees, so headings that differ by
# 20 degrees put the few planes onto the same walls.
RUNS = [  # station, room, ceiling visible, redo
    (Station(0, 0, 1300, 0, (0.4, 0.8), clockwise=False), room.ROOM, True, False),
    (Station(80, -60, 1500, 20, clockwise=False), room.ROOM, False, False),
    (Station(80, -60, 1500, 20, (-0.5, 0.3), clockwise=False), room.ROOM, True, False),
    (Station(0, 0, 1100, 0, clockwise=False),
     [((-1500, -1200, 0), (1300, 1700, 3350))], True, False),
    (Station(-70, 90, 1000, -20, (0.2, -0.6), clockwise=False), room.ROOM, True, False),
    (Station(60, 40, 1200, 0, (0.0, 0.5), clockwise=False), room.ROOM, True, True)]
SPOIL = 4                                                          # station repeated in run 2
OTHER = [((-1500, -1200, 0), (1300, 1700, 3350))]
HOME, NEAR, WEST, EAST = (Station(*place) for place in (
    (0, 0, 1300, 0, (0.4, 0.8)), (80, -60, 1500, 20, (-0.5, 0.3)),
    (-70, 90, 1000, -20, (0.2, -0.6)), (60, 40, 1200, 0, (0.0, 0.5))))
REDOS = {
    "redo_first": ((5, 0, 0, 6, 0, 5, 0), (0, 0, 1, 1, 1, 2, 2), [
        (HOME, room.ROOM, False, False), (HOME, room.ROOM, True, True),      # first scan again
        (NEAR, room.ROOM, True, False), (HOME, OTHER, True, True),           # replacement dropped
        (WEST, room.ROOM, True, True),                                       # SW3 still up: scan 0 must stay
        (EAST, room.ROOM, False, False), (EAST, room.ROOM, True, True)]),    # after a dropped extra scan
    "redo_full": ((0, 0, 0, 0, 6, 0), (0, 1, 2, 3, 3, 3), [
        (HOME, room.ROOM, True, False), (NEAR, room.ROOM, True, False),
        (WEST, room.ROOM, True, False), (EAST, room.ROOM, True, False),      # memory full
        (HOME, OTHER, True, True), (EAST, room.ROOM, True, True)])}


def scans(folder=Path("."), runs=RUNS, codes=(0, 5, 0, 6, 0, 0),
          numbers=(0, 1, 1, 2, 2, 2), limit=SCANS):
    folder.mkdir(exist_ok=True)
    clockwise = runs[0][0].clockwise
    rng = np.random.default_rng(857)
    schedule = [(p, round(65536*math.cos(math.tau*p/TURN)), round(65536*math.sin(math.tau*p/TURN)))
                for p in POSES]
    write_table(folder / "align_poses.mem", schedule)
    count = 12*PACKETS
    theta = np.tile((100 + 50*np.arange(count)) % 36000, len(schedule))
    board = Board(limit, SCAN_MIN, SMALL, min_cells=SCAN_CELLS, min_share=SCAN_SHARE)
    stream, rows, lows = bytearray(), [], []
    for number, (station, boxes, visible, redo) in enumerate(runs):
        _, r, strength, _ = room.sweep(station, rng, count=count, room=boxes, theta=theta,
                                       steps=[math.tau*p/TURN for p in POSES])
        if not visible:
            up = (theta < 6000) | (theta > 31000)
            r[up] = 0
        points, low, previous = [], [], {}
        for k, (p, c, s) in enumerate(schedule):
            part = slice(k*count, (k+1)*count)
            plane = list(zip(theta[part].tolist(), r[part].tolist(), strength[part].tolist()))
            for j in range(PACKETS):
                block = plane[12*j:12*j+12]
                stream += build_packet(2160, block[0][0], [b[1:] for b in block], block[-1][0], 3*j)
            kept, previous = process_plane([v for v in plane[:720] if v[1] >= 200], previous)
            t, d, i = np.array(kept).T
            points.append(project(t, d, c, s, clockwise, calibration()))
            low.append((d & 0xfff0) | i >> 4)
        before = len(board.clouds) - (redo and not board.dropped)
        code = board.add(np.vstack(points), redo)
        entry = board.log[-1]
        print(f"  run {number}: ceiling {entry['ceiling']}, code {code}, {100*entry['share']:.0f} % hit, "
              f"{degrees(entry['pose'][0]):.1f} deg {entry['pose'][1:]}")
        lows = lows[:before] + ([np.concatenate(low)] if code == 0 or before == 0 else [])
        if before == 0:
            origin = station
        elif code == 0:
            x, y, heading = room.true_pose(origin, station)
            h, dx, dy = entry["pose"]
            # Ten planes leave only spots of each wall: enough to test the flow, not to pin the place.
            assert abs(degrees(h) - heading) < 2.5 and abs(dx-x) < 130 and abs(dy-y) < 130, (entry, x, y, heading)
        total = sum(map(len, board.clouds))
        (folder / f"align_expected_{number}.hex").write_text(words(np.vstack(board.clouds), np.concatenate(lows)))
        later = entry["ceiling"] if before else 0
        rows.append((int(redo), total, later, code, before, board.ceilings[0]))
    # Written down by hand, so that a mistake shared by the model and the RTL shows.
    assert tuple(row[3] for row in rows) == codes and tuple(row[4] for row in rows) == numbers, rows
    (folder / "align_bytes.hex").write_text("".join(f"{v:02x}\n" for v in stream))
    names = ("REDO", "TOTAL", "CEIL_B", "CODE", "NUMBER", "CEIL_A")
    cal = calibration()
    (folder / "align.svh").write_text(
        f"localparam int RUNS={len(rows)}, PACKETS={PACKETS}, MIN_POINTS={SCAN_MIN}, MIN_CELLS={SCAN_CELLS}, MIN_SHARE={SCAN_SHARE}, "
        f"MAX_SCANS={limit}, CLOCKWISE={int(clockwise)}, TURNS={SMALL.turns}, TURN_STEP={SMALL.turn}, HALF={SMALL.half}, SPOIL={SPOIL}, "
        f"MOST={max(r[1] for r in rows)};\n"
        + "".join(f"localparam int {n} [0:{len(rows)-1}] = '{{{','.join(str(r[i]) for r in rows)}}};\n"
                  for i, n in enumerate(names))
        + "localparam int " + ", ".join(f"{k}={v}" for k, v in cal.items()) + ";\n")


def check():
    for number, code in enumerate((0, 5, 0, 6, 0, 0)):
        if code:
            continue
        points = read_mem(f"align_expected_{number}.hex")
        xyz, _, _ = unpack_points(points)
        ref, *_ = render(shaded_cloud(xyz, points), [], (0, 0, 1300), (0, 16384, 0, 16384), world_points=True,
                         angular_splats=True, splat_trim=0, ceil_bg=0x234, floor_bg=0x234)
        frame = read_mem(f"align_{number}.hex")
        np.testing.assert_array_equal(frame, ref)
        write_png(f"align_{number}.png", rgb444_to_rgb8(frame.reshape(240, 320)))
        print(f"PASS picture after run {number}: {len(frame)} pixels")
    from scan_log import read_log
    raw = bytes(int(v, 16) for v in Path("align_usb.hex").read_text().split())
    stations = set(range(len(POSES)))
    # Scan 2 was recorded twice: run 4 and its replacement. The log keeps the later one.
    _, info = read_log(raw)
    assert info["scans"] == [0, 1, 2], info
    # tb_align spoils one packet of station SPOIL in run 2, which becomes scan 1.
    for number, retries in ((0, 0), (1, 1), (2, 0)):
        found, info = read_log(raw, number)
        assert set(found) == stations and info["retries"] == retries and info["finished"], (number, info)
    print("PASS markers: three scan numbers, every station, the last attempt counts")


if __name__ == "__main__":
    if "--check" in sys.argv:
        check()
    else:
        mount_cases()
        height_cases()
        pose_cases()
        scans()
        for name, (codes, numbers, runs) in REDOS.items():
            print(name)
            scans(Path(name), runs, codes, numbers, 4)
