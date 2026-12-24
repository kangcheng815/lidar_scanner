"""OV7670 coverage estimates for the live viewer, not measured lens data.

Assume a co-located pinhole camera and turntable, level optical axis at
zero pitch, no occlusions. Sphere fractions use equal-solid-angle samples.
Ray fractions use the real motor table and nominal LD14P sampling instead.
"""
import argparse
import math
from pathlib import Path

import numpy as np

TABLE = Path(__file__).resolve().parents[1] / "data/live.mem"


def live_angles():
    rows = np.array([int(v, 16) for v in TABLE.read_text().split()], dtype=np.int64)
    # Q16 coefficients are stored as signed 18-bit fields.
    def signed(v):
        return ((v & 0x3ffff) ^ 0x20000) - 0x20000

    return np.degrees(np.unwrap(np.arctan2(signed(rows), signed(rows >> 18))))


def directions():
    az = np.deg2rad(np.arange(360) + 0.5)
    z = (np.arange(180) + 0.5) / 90 - 1
    r = np.sqrt(1 - z*z)[:, None]
    return (r*np.cos(az), r*np.sin(az), z[:, None])


def lidar(angles):
    a = np.deg2rad(angles)[:, None]
    t = np.arange(667)*math.tau/667
    return -np.sin(a)*np.sin(t), np.cos(a)*np.sin(t), np.cos(t)


def visible(rays, yaw, pitch, tx, ty):
    x, y, z = rays
    a, b = np.deg2rad([yaw, pitch])
    forward = x*math.cos(a) + y*math.sin(a)
    right = x*math.sin(a) - y*math.cos(a)
    depth = forward*math.cos(b) + z*math.sin(b)
    up = z*math.cos(b) - forward*math.sin(b)
    return (depth > 0) & (abs(right) <= depth*tx) & (abs(up) <= depth*ty)


def coverage(rays, poses, tx, ty):
    seen = np.zeros(np.broadcast(*rays).shape, dtype=bool)
    for yaw, pitch in poses:
        seen |= visible(rays, yaw, pitch, tx, ty)
    return seen.mean()


def plot_coverage(path, plans, tx, ty):
    """Plot visibility by direction, not a photo or a physical room."""
    from PIL import Image, ImageDraw, ImageFont

    az = np.deg2rad(np.arange(-179.5, 180))
    el = np.deg2rad(np.arange(89.5, -90, -1))[:, None]
    rays = (np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el))
    colors = np.array([[228, 235, 240], [52, 178, 161], [9, 99, 105]], dtype=np.uint8)
    image = Image.new("RGB", (1120, 720), "white")
    draw = ImageDraw.Draw(image)

    def label(x, y, caption, size=19, anchor="lm"):
        font = ImageFont.load_default(size=size)
        draw.text((x, y), caption, font=font, fill="#152f43", anchor=anchor)

    label(30, 36, "Camera coverage", 28)
    for i, title in enumerate(["Unseen", "One view", "Overlap"]):
        x = 560 + i*175
        draw.rectangle((x, 26, x+27, 46), fill=tuple(colors[i]))
        label(x+39, 36, title)
    for i, (name, poses) in enumerate(plans):
        hits = sum(visible(rays, a, b, tx, ty).astype(int) for a, b in poses)
        block = Image.fromarray(colors[np.minimum(hits, 2)])
        y = 80 + 148*i
        image.paste(block.resize((828, 121), Image.Resampling.NEAREST), (246, y))
        label(30, y+43, name.capitalize(), 21)
        label(30, y+77, f"{len(poses)} views" if len(poses)>1 else "1 view")
        for j, angle in enumerate(["+60", "0", "-60"]):
            label(235, y+20+40*j, angle, 16, "rm")
        for x in (453, 660, 867):
            draw.line((x, y, x, y+120), fill="white", width=2)
    for i, title in enumerate(["Back", "Right", "Front", "Left", "Back"]):
        label(246+207*i, 681, title, anchor="mm")
    image.save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--hfov", type=float, default=60, help="horizontal FOV, degrees")
    ap.add_argument("--vfov", type=float, help="vertical FOV, degrees; default square pixels 4:3")
    ap.add_argument("--step", type=float, default=30, help="max yaw spacing, degrees")
    ap.add_argument("--plot", type=Path, help="optional coverage chart (.png, requires Pillow >= 10.1)")
    args = ap.parse_args()
    if not 0 < args.hfov < 180 or (args.vfov is not None and not 0 < args.vfov < 180):
        ap.error("FOV must be between 0 and 180 degrees")
    if not 1 <= args.step <= 180:
        ap.error("step must be between 1 and 180 degrees")
    tx = math.tan(math.radians(args.hfov / 2))
    ty = 0.75*tx if args.vfov is None else math.tan(math.radians(args.vfov / 2))
    print(f"HFOV {args.hfov:.2f}, VFOV {math.degrees(2*math.atan(ty)):.2f}, "
          f"fx {160/tx:.2f}, fy {120/ty:.2f} px at QVGA")
    motor = live_angles()
    targets = np.linspace(0, 180, math.ceil(180/args.step)+1)
    stops = [int(np.argmin(abs(motor-a))) for a in targets]
    half = motor[stops]
    ring = np.linspace(0, 360, math.ceil(360/args.step), endpoint=False)
    print("Half-turn plane indices:", stops)
    sphere, cloud = directions(), lidar(motor)
    t = np.deg2rad(np.arange(3600)/10)
    horizon = (np.cos(t), np.sin(t), 0.)
    print("plan                  frames  horizon_deg  sphere_pct  lidar_ray_pct")
    plans = [
            ("front", [(0, 0)]),
            ("half turn", [(a-90, 0) for a in half]),
            ("indexed circle", [(a, 0) for a in ring]),
            ("circle + tilt", [(a, b) for a in ring for b in (-36, 0, 36)])]
    if args.plot:
        plot_coverage(args.plot, plans, tx, ty)
    for name, poses in plans:
        scores = [coverage(r, poses, tx, ty) for r in (horizon, sphere, cloud)]
        print(f"{name:22} {len(poses):4} {360*scores[0]:12.1f} "
              f"{100*scores[1]:11.1f} {100*scores[2]:14.1f}")


if __name__ == "__main__":
    main()
