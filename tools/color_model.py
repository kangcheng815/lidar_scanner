"""Float reference for rtl/scan/point_color.sv, and its test data (sim/tb_color.sv).

    python color_model.py gen  [--clockwise] [--rotate-ccw] [--yaw DEG] [--seed N]
        writes color_points.mem, color_shots.mem, color_cfg.mem in the current folder
    python color_model.py check
        reads color_log.txt from the bench and compares it with the float projection

Geometry (see point_color.sv): the camera is on the turntable axis, CAM_UP mm above
the laser centre, looking out horizontally; at turntable position p it faces
yaw0 + s * p * 360 / SPR degrees (s = +1 counter-clockwise, -1 clockwise). The photo
stands upright (240 wide, 320 tall) after a quarter turn of the sensor image.
"""
import argparse
import math
import random
import sys

HEIGHT, CAM_UP = 1300, 70
SPR, SHOTS, PHOTOS = 4096, 26, 16
FOV_DEG = 25.0                     # along the 320-pixel side
FOCAL = 160 / math.tan(math.radians(FOV_DEG / 2))
PHOTO_BASE, FRAME_WORDS = 3887104, 19200
MAX_DELTA = 30.0
MIN_DEPTH = 50


def photo_word(addr):
    """What the bench's memory returns for a photo word (any fixed function will do)."""
    a = addr & 0xFFFF
    return (a << 48) | ((a ^ 0x5A5A) << 32) | ((~a & 0xFFFF) << 16) | ((a * 7 + 3) & 0xFFFF)


def to444(rgb565):
    return (((rgb565 >> 12) & 0xF) << 8) | (((rgb565 >> 7) & 0xF) << 4) | ((rgb565 >> 1) & 0xF)


def project(x, y, z, heading_deg, margin=0.0):
    """Where the camera facing heading_deg sees the point in the upright photo (column,
    row as floats, 240 x 320), or None if it is behind or off the photo."""
    h = math.radians(heading_deg)
    depth = x * math.cos(h) + y * math.sin(h)
    left = -x * math.sin(h) + y * math.cos(h)
    up = z - (HEIGHT + CAM_UP)
    if depth <= MIN_DEPTH:
        return None
    col = 120 - FOCAL * left / depth          # upright photo, 240 x 320
    row = 160 - FOCAL * up / depth
    if not (-margin <= col < 240 + margin and -margin <= row < 320 + margin):
        return None
    return col, row


def upright(sx, sy, rotate_ccw):
    """Sensor pixel to upright-photo pixel."""
    return (sy, 319 - sx) if rotate_ccw else (239 - sy, sx)


def expected(pt, cfg, shots):
    """The photo and pixel the float model picks: [(k, sx, sy), ...] in the order tried."""
    x, y, z = pt
    s = -1 if cfg["clockwise"] else 1
    az = math.degrees(math.atan2(y, x))
    rel = (s * (az - cfg["yaw"])) % 360
    slots = rel * SHOTS / 360
    first = int(math.floor(slots + 0.5)) % SHOTS
    late = slots - math.floor(slots) < 0.5
    second = (first + 1) % SHOTS if late else (first - 1) % SHOTS
    tried = []
    for k in (first, second):
        if k >= PHOTOS or not shots[k][0]:
            tried.append((k, None))
            continue
        heading = cfg["yaw"] + s * shots[k][1] * 360 / SPR
        delta = (az - heading + 180) % 360 - 180
        if abs(delta) > MAX_DELTA:
            tried.append((k, None))
            continue
        tried.append((k, project(x, y, z, heading)))
    return tried


def gen(args):
    rnd = random.Random(args.seed)
    cfg = dict(yaw=args.yaw, clockwise=args.clockwise, rotate_ccw=args.rotate_ccw)
    # Photos 0..14 near their nominal places, like stations at about 2.84 half-steps;
    # photo 5 is missing (it failed), 15 was never reached.
    shots = []
    for k in range(PHOTOS):
        nominal = round(k * SPR / SHOTS)
        shots.append((k < 15 and k != 5, nominal + rnd.randint(0, 3)))
    # A box room around the scanner, plus clutter and a few points near the axis.
    pts = []
    for _ in range(args.points):
        a = rnd.uniform(-math.pi, math.pi)
        e = math.radians(rnd.uniform(-60, 60))
        dx, dy = math.cos(a) * math.cos(e), math.sin(a) * math.cos(e)
        dz = math.sin(e)
        t = min(t for t in (
            (3200 / abs(dx)) if dx else 1e9, (4100 / abs(dy)) if dy else 1e9,
            ((2600 - HEIGHT) / dz) if dz > 0 else 1e9, ((0 - HEIGHT) / dz) if dz < 0 else 1e9))
        if rnd.random() < 0.15:
            t *= rnd.uniform(0.05, 0.9)
        x, y, z = (round(t * dx), round(t * dy), round(HEIGHT + t * dz))
        pts.append((x, y, z, rnd.getrandbits(16)))
    with open("color_points.mem", "w") as f:
        for x, y, z, m in pts:
            f.write(f"{x & 0xFFFF:04x}{y & 0xFFFF:04x}{z & 0xFFFF:04x}{m:04x}\n")
    with open("color_shots.mem", "w") as f:
        for ok, pos in shots:
            f.write(f"{int(ok):x}{pos:04x}\n")
    yaw16 = round(cfg["yaw"] * 65536 / 360) % 65536
    with open("color_cfg.mem", "w") as f:
        f.write(f"{len(pts):06x}\n{yaw16:04x}\n{int(cfg['clockwise'])}\n{int(cfg['rotate_ccw'])}\n")
    print(f"{len(pts)} points, yaw {cfg['yaw']} deg, "
          f"{'clockwise' if cfg['clockwise'] else 'counter-clockwise'}, "
          f"image turned {'counter-clockwise' if cfg['rotate_ccw'] else 'clockwise'}")


def check(_args):
    pts = [int(l, 16) for l in open("color_points.mem")]
    shots = [(bool(int(l[0], 16)), int(l[1:], 16)) for l in open("color_shots.mem")]
    n, yaw16, cw, ccw = [int(l, 16) for l in open("color_cfg.mem")]
    cfg = dict(yaw=yaw16 * 360 / 65536, clockwise=bool(cw), rotate_ccw=bool(ccw))
    log = {}
    for line in open("color_log.txt"):
        i, addr, lane, word = line.split()
        log[int(i)] = (int(addr), int(lane), int(word, 16))
    if len(log) != n:
        sys.exit(f"FAIL color: {len(log)} of {n} points written")
    bad = coloured = edge = 0
    worst = 0.0

    def signed(v):
        return v - 65536 if v & 0x8000 else v
    for i, w in enumerate(pts):
        x, y, z = signed(w >> 48), signed((w >> 32) & 0xFFFF), signed((w >> 16) & 0xFFFF)
        addr, lane, out = log[i]
        if out >> 16 != w >> 16 or (out >> 1) & 7 != (w >> 1) & 7:
            bad += 1
            print(f"point {i}: position or reflectivity changed: {w:016x} -> {out:016x}")
            continue
        tried = expected((x, y, z), cfg, shots)
        want = next(((k, p) for k, p in tried if p is not None), None)
        if addr < 0:                          # RTL: not coloured
            if out & 0xFFFF != w & 0xE:
                bad += 1
                print(f"point {i}: uncoloured but low bits {out & 0xFFFF:04x}")
            elif want is not None:
                # Allowed only within a pixel of an edge (fixed point vs float).
                k, (fc, fr) = want
                if min(fc, 240 - fc, fr, 320 - fr) > 1 and not near_reach((x, y), cfg, shots, k):
                    bad += 1
                    print(f"point {i} ({x},{y},{z}): float sees it in photo {k} at "
                          f"({fc:.1f},{fr:.1f}), RTL left it out")
                else:
                    edge += 1
            continue
        coloured += 1
        k = (addr - PHOTO_BASE) // FRAME_WORDS
        idx = ((addr - PHOTO_BASE) % FRAME_WORDS) * 4 + lane
        sx, sy = idx % 320, idx // 320
        rgb = to444((photo_word(addr) >> (16 * lane)) & 0xFFFF)
        if out & 0xFFFF != (rgb << 4) | (w & 0xE) | 1:
            bad += 1
            print(f"point {i}: wrote {out & 0xFFFF:04x}, pixel gives {(rgb << 4) | (w & 0xE) | 1:04x}")
            continue
        match = [p for kk, p in tried if kk == k and p is not None]
        if not match and k in [kk for kk, _ in tried] and shots[k][0]:
            # Off the float photo by a hair: the RTL rounds at the border.
            s_ = -1 if cfg["clockwise"] else 1
            p = project(x, y, z, cfg["yaw"] + s_ * shots[k][1] * 360 / SPR, margin=0.5)
            if p is not None:
                match = [p]
                edge += 1
        if not match:
            if want is None and near_reach((x, y), cfg, shots, k):
                edge += 1
                continue
            bad += 1
            print(f"point {i} ({x},{y},{z}): RTL used photo {k}, float tried {tried}")
            continue
        fc, fr = match[0]
        col, row = upright(sx, sy, cfg["rotate_ccw"])
        # How far the float position lies outside the pixel the RTL chose.
        err = max(max(col - fc, fc - col - 1, 0), max(row - fr, fr - row - 1, 0))
        worst = max(worst, err)
        if err > 0.5:
            bad += 1
            print(f"point {i} ({x},{y},{z}): photo {k} pixel col {col} row {row}, "
                  f"float ({fc:.2f},{fr:.2f})")
        elif want is not None and want[0] != k:
            edge += 1                         # float chose the other photo at an edge
    if bad:
        sys.exit(f"FAIL color: {bad} of {n} points wrong")
    print(f"PASS color: {n} points, {coloured} coloured, {edge} at photo edges, "
          f"worst {worst:.3f} px outside the chosen pixel")


def near_reach(xy, cfg, shots, k):
    """The point is within a hair of photo k's +-MAX_DELTA limit."""
    s = -1 if cfg["clockwise"] else 1
    az = math.degrees(math.atan2(xy[1], xy[0]))
    heading = cfg["yaw"] + s * shots[k][1] * 360 / SPR
    delta = (az - heading + 180) % 360 - 180
    return abs(abs(delta) - MAX_DELTA) < 0.05


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=("gen", "check"))
    p.add_argument("--clockwise", action="store_true")
    p.add_argument("--rotate-ccw", action="store_true")
    p.add_argument("--yaw", type=float, default=90.0)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--points", type=int, default=3000)
    a = p.parse_args()
    (gen if a.mode == "gen" else check)(a)
