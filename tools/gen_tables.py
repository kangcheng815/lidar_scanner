"""Generates the lookup tables the game RTL loads with $readmemh.

    data/sin1024.mem  1024 x 16-bit signed, round(sin(2*pi*i/1024) * 16384)
    data/body.mem     2048 x 40-bit hider body points, relative to the feet:
                      [39:36] brightness  [35:24] ox  [23:12] oy  [11:0] oz  (signed mm)
    data/splat_span.mem  round splat shape, see game_model.span_table
"""
import math
import os

import numpy as np

from pointcloud import write_mem

N_BODY = 2048


def sin_table():
    return [round(math.sin(2 * math.pi * i / 1024) * 16384) & 0xFFFF for i in range(1024)]


def _fib_sphere(n):
    i = np.arange(n) + 0.5
    z = 1 - 2 * i / n
    r = np.sqrt(1 - z * z)
    phi = i * math.pi * (3 - math.sqrt(5))
    return np.stack([r * np.cos(phi), r * np.sin(phi), z], axis=1)


LIGHT = np.array([0.35, -0.45, 0.82]) / np.linalg.norm([0.35, -0.45, 0.82])


def body_points():
    """A round head on an egg-shaped body, 0.30 m tall (a small figure that
    has to hide among the furniture), lit from above. Points are about 6 mm
    apart, which is what BODY_K in rtl/game_render.v is tuned for.

    [39:36] brightness b: the painted colour is drawn at (b + 1) / 16.
    """
    parts = [  # (count, centre, radii)
        (560, (0, 0, 258), (42, 42, 42)),
        (N_BODY - 560, (0, 0, 115), (52, 52, 112)),
    ]
    words = []
    for n, c, rad in parts:
        d = _fib_sphere(n)
        for dx, dy, dz in d:
            ox, oy, oz = (round(c[k] + v * rad[k]) for k, v in enumerate((dx, dy, dz)))
            nrm = np.array([dx, dy, dz]) / np.array(rad, dtype=float)
            nrm /= np.linalg.norm(nrm)
            lit = 0.75 + 0.25 * max(0.0, float(nrm @ LIGHT))
            b = int(round(16 * lit)) - 1
            words.append((b << 36) | ((ox & 0xFFF) << 24) | ((oy & 0xFFF) << 12) | (oz & 0xFFF))
    return words


def main():
    from game_model import SPAN, SPAN_ROWS, SPLAT_MAX
    out = os.path.join(os.path.dirname(__file__), '..', 'data')
    os.makedirs(out, exist_ok=True)
    write_mem(os.path.join(out, 'sin1024.mem'), sin_table(), width_hex=4)
    write_mem(os.path.join(out, 'body.mem'), body_points(), width_hex=10)
    # round splat rows: entry (size - 1) * SPAN_ROWS + row
    write_mem(os.path.join(out, 'splat_span.mem'),
              [SPAN[s][j] for s in range(1, SPLAT_MAX + 1) for j in range(SPAN_ROWS)], width_hex=1)
    print(f'sin1024.mem, body.mem, splat_span.mem -> {os.path.normpath(out)}')


if __name__ == '__main__':
    main()
