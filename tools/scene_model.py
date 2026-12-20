"""Independent room ray caster and bit-accurate scan reference for xsim."""
import argparse
import math
from pathlib import Path

from gen_scan_table import generate, positions
from ld14p_model import build_packet

ATAN = [round(math.degrees(math.atan(2**-i)) * 409600) for i in range(18)]


def cast(theta, alpha):
    """Ray from (0,0,1300) to room walls or the near face of a low box."""
    t = math.radians(theta / 100)
    dx = math.cos(t) * math.cos(alpha)
    dy = math.cos(t) * math.sin(alpha)
    dz = -math.sin(t)
    distance = min(bound / abs(v) for bound, v in
                   zip((2000, 2000, 1300), (dx, dy, dz)) if abs(v) > 1e-9)
    # Ray-box slab intersection, bounds relative to the sensor.
    near, far = 0, distance
    for v, lo, hi in [(dx, 1000, 1400), (dy, -300, 300), (dz, -1300, -500)]:
        if abs(v) < 1e-9:
            if not lo <= 0 <= hi:
                return round(distance), 180
        else:
            near = max(near, min(lo / v, hi / v))
            far = min(far, max(lo / v, hi / v))
    return (round(near), 90) if near <= far else (round(distance), 180)


def project(theta, r, c, s):
    x, y = r * 39797, 0
    if 9000 < theta < 27000:
        x = -x
        theta -= 18000
    elif theta >= 27000:
        theta -= 36000
    residual = theta << 12
    for i, angle in enumerate(ATAN):
        sign = 1 if residual >= 0 else -1
        x, y = x - sign * (y >> i), y + sign * (x >> i)
        residual -= sign * angle

    def mm(v):
        return (v + (1 << 31) - (v < 0)) >> 32

    return mm(x * c), mm(x * s), mm((1300 << 32) - (y << 16))


def generate_room(out, full=False):
    planes, steps, limit = (120, 4096, 32768) if full else (4, 66, 127)
    generate(out / "test_scan.mem", steps, planes)
    if full:
        board = Path(__file__).resolve().parents[1] / "data" / "scan.mem"
        if board.read_text() != (out / "test_scan.mem").read_text():
            raise ValueError("Default board table differs from full simulation schedule")
    (out / "room_config.svh").write_text(
        f"localparam integer PLANES={planes}, SPR={steps}, K={limit};\n",
        encoding="ascii")
    grid = [0] * 16384
    words, packets = [], bytearray()
    assert cast(0, 0) == (2000, 180)
    assert cast(3000, 0) == (1155, 90)
    for target, c, s in positions(steps, planes):
        alpha = math.tau * target / steps
        for packet in range(61):  # 720 points plus the terminating sample
            start = (35900 + 600 * packet) % 36000
            samples = []
            for j in range(12):
                theta = (start + j * 50) % 36000
                r, intensity = cast(theta, alpha)
                if packet == 1 and j == 3:
                    r = 0
                samples.append((r, intensity))
                if not r or packet == 60:
                    continue
                x, y, z = project(theta, r, c, s)
                t = math.radians(theta / 100)
                expected = (r * math.cos(t) * math.cos(alpha),
                            r * math.cos(t) * math.sin(alpha), 1300 - r * math.sin(t))
                assert max(abs(a - b) for a, b in zip((x, y, z), expected)) < 1
                if 200 < z < 1500:
                    grid[(64 + y // 100) * 128 + 64 + x // 100] = 1
                words.append(((x & 65535) << 48) | ((y & 65535) << 32) |
                             ((z & 65535) << 16) | ((intensity >> 4) * 0x1110))
            packets.extend(build_packet(2160, start, samples, (start + 550) % 36000,
                                        3 * packet))
    assert grid[64 * 128 + 74] and not grid[64 * 128 + 64]
    display = [w for i, w in enumerate(words) if
               (i + 1) * limit // len(words) > i * limit // len(words)]
    for name, seq in [("packets", packets), ("archive", words),
                      ("display", display), ("grid", grid)]:
        (out / f"{name}.hex").write_text("".join(f"{v:x}\n" for v in seq),
                                         encoding="ascii")
    print(f"Reference: {len(words)} points, {sum(grid)} occupied cells, {len(display)} displayed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true")
    generate_room(Path.cwd(), parser.parse_args().full)
