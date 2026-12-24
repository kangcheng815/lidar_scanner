"""Compare two live builds on the same synthetic room using game_model."""
import math
from pathlib import Path

import numpy as np

from check_live import ROOT, one_way, project, render, rgb444_to_rgb8, shaded_cloud, write_png
from scene_model import cast


def cast_detail(theta, axis):
    distance, intensity = cast(theta, axis)
    # Two vertical strips on top of the box, 60 mm clear gap at 1 m.
    # Intersect the x=1000 mm plane before the original wall return.
    a = math.radians(theta/100)
    dx = math.cos(a)*math.cos(axis)
    if dx > 0 and 1000 < distance*dx:
        hit = 1000/dx
        y = hit*math.cos(a)*math.sin(axis)
        z = 1300 - hit*math.sin(a)
        if 30 <= abs(y) <= 110 and 800 <= z <= 1580:
            distance, intensity = round(hit), 40
    return distance, intensity


def room(fine):
    table = list(one_way())
    points = []
    for target, c, s in table[::1 if fine else 2]:
        axis = math.tau * target / 4096 + math.pi/2
        for j in range(667):  # nominal 4000 returns/s at 6 Hz
            theta = (round(36000*j/667) + (27000 if fine else 9000)) % 36000
            distance, intensity = cast_detail(theta, axis)
            points.append((*project(theta, distance, -s, c), intensity >> 4))
    limit = len(points) if fine else 32768
    indices = (np.arange(1, limit+1)*len(points)+limit-1)//limit - 1
    selected = np.array(points)[indices]
    if fine:
        # The display path only consumes XYZ and reflectivity. Populate the
        # unused range bits as well, using the distance to the optical centre.
        xyz = selected[:, :3]
        distance = np.rint(np.linalg.norm(xyz - [0, 0, 1300], axis=1)).astype(int)
        words = ((xyz[:, 0] & 65535) << 48) | ((xyz[:, 1] & 65535) << 32)
        words |= ((xyz[:, 2] & 65535) << 16) | (distance & 0xfff0) | selected[:, 3]
        path = ROOT / "sim/out/preview/points.hex"
        path.write_text("".join(f"{w:016x}\n" for w in words.astype(np.uint64)))
    return shaded_cloud(selected[:, :3], selected[:, 3])


def q14(step):
    return round(16384*math.sin(math.tau*step/64))


def preview():
    out = ROOT / "sim/out/preview"
    out.mkdir(parents=True, exist_ok=True)
    for fine in (False, True):
        cloud = room(fine)
        for yaw in (0, 5):
            name = ("fine" if fine else "old") + str(yaw)
            trig = (q14(yaw), q14(yaw+16), q14(-3), q14(13))
            fb, *_ = render(cloud, [], (0, 0, 1300), trig, world_points=True,
                            angular_splats=fine, ceil_bg=0x234, floor_bg=0x234)
            if fine and yaw == 0:
                (out / "reference.hex").write_text("".join(f"{v:03x}\n" for v in fb))
            write_png(out / (name + ".png"), rgb444_to_rgb8(fb.reshape(240, 320)))
            print(name, "background pixels", np.count_nonzero(fb == 0x234))


if __name__ == "__main__":
    preview()
