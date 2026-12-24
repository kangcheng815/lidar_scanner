"""Bit-exact replay of one recorded LD14P revolution at ten simulated poses."""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from gen_scan_table import one_way, write_table
from ld14p_model import parse_stream
from scene_model import project
from pointcloud import pack_points, read_mem, rgb444_to_rgb8, write_png, unpack_points
from game_model import render
from range_model import process_plane


def vectors():
    table = list(one_way())
    # Check the signed Q16 orientation too, including the overlap past 180°.
    words = [int(line, 16) for line in (ROOT / "data/live.mem").read_text().splitlines()]
    assert words == [(p << 36) | ((c & 0x3ffff) << 18) | (s & 0x3ffff)
                     for p, c, s in table]
    assert len(table) == 401 and table[0][0] == 0 and table[-1][0] == 2275
    assert all(b[0]-a[0] in (5, 6) for a, b in zip(table, table[1:]))
    # Reduce step count to accelerate UART-level simulation. Use clockwise
    # turntable motion. The physical capture has no external pose metadata.
    poses = range(0, 37, 4)
    schedule = [(p, round(65536 * math.cos(math.tau*p/72)),
                 round(65536 * math.sin(math.tau*p/72))) for p in poses]
    write_table(Path("poses.mem"), schedule)
    raw = (ROOT / "sim/data/ld14p_real.bin").read_bytes()
    first = raw.index(b"\x54\x2c")
    raw = raw[first:first + 60*47]
    samples, stats = parse_stream(raw)
    assert stats["good"] == 60
    Path("capture.hex").write_text("".join(f"{b:02x}\n" for b in raw))
    words, previous = [], {}
    for _, c, s in schedule:
        plane = []
        prev, swept = samples[0][0], 0
        for theta, distance, intensity, _ in samples:
            swept += (theta - prev) % 36000
            prev = theta
            if swept >= 36000:
                break
            if distance < 200:
                continue
            plane.append((theta, distance, intensity))
        filtered, previous = process_plane(plane, previous)
        for theta, distance, intensity in filtered:
            x, y, z = project((27000 + theta) % 36000, distance, s, c)
            if all(-32768 <= v <= 32767 for v in (x, y, z)):
                words.append(((x & 65535) << 48) | ((y & 65535) << 32) |
                             ((z & 65535) << 16) | (distance & 0xfff0) | (intensity >> 4))
        assert swept >= 36000
    Path("expected.hex").write_text("".join(f"{w:016x}\n" for w in words))
    Path("count.svh").write_text(f"localparam int N={len(words)};\n")
    print("Reference points:", len(words))


def shaded_cloud(xyz, points):
    # Compare consecutive samples along each vertical sweep.
    dx, dy, dz = np.abs(np.diff(xyz.astype(int), axis=0, prepend=xyz[:1])).T
    flat = (dx < 512) & (dy < 512) & (np.maximum(dx, dy) > 2*dz)
    tone = 9 + ((points >> 2) & 3)
    offset = np.where(flat, np.where(xyz[:, 2] < 1300, -0x234, 0x221), -0xff)
    rgb = tone.astype(int)*0x111 + offset
    return pack_points(xyz, rgb.astype(np.uint16))


def check():
    points = read_mem("expected.hex")
    xyz, _, _ = unpack_points(points)
    w = shaded_cloud(xyz, points)
    for name, step, tilt in (("front", 0, 0), ("turn", 1, 0),
                             ("rear", 32, 0), ("down", 32, -1)):
        angle = math.tau * step / 64
        pitch = math.tau * tilt / 64
        trig = (round(16384*math.sin(angle)), round(16384*math.cos(angle)),
                round(16384*math.sin(pitch)), round(16384*math.cos(pitch)))
        ref, *_ = render(w, [], (0, 0, 1300), trig, world_points=True,
                         angular_splats=True, ceil_bg=0x234, floor_bg=0x234)
        frame = read_mem(name+".hex")
        np.testing.assert_array_equal(frame, ref)
        assert np.any(frame != 0x234), f"empty {name} view"
        write_png(name+".png", rgb444_to_rgb8(frame.reshape(240, 320)))
        print(f"PASS {name}: {len(frame)} pixels")


if __name__ == "__main__":
    if "--check" in sys.argv:
        check()
    else:
        vectors()
