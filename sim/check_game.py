"""Compares the frames dumped by tb_game_core with tools/game_model.py.

Every pixel and the hit/pick flags must match exactly, and the figure colours
the RTL keeps must follow tools/game_model.paint_body frame by frame. Also writes PNGs of
each frame and of the captured VGA output to sim/out/.
Prints one PASS/FAIL line; exit code 1 on any mismatch.
"""
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from game_model import H, W, paint_body, render  # noqa: E402
from pointcloud import read_mem, rgb444_to_rgb8, write_png  # noqa: E402

DATA = os.path.join(HERE, '..', 'data')
OUT = os.path.join(HERE, 'out')


def main():
    points = read_mem(os.path.join(DATA, 'room.mem'))
    body_words = read_mem(os.path.join(DATA, 'body.mem'))
    files = sorted(glob.glob(os.path.join(OUT, 'game_s*_f*.txt')))
    if not files:
        print('FAIL: no frame dumps found')
        return 1
    bad = 0
    scen, cols = None, None
    for path in files:
        name = os.path.basename(path)[:-4]
        if name.split('_')[1] != scen:          # each scenario starts from reset: all white
            scen, cols = name.split('_')[1], np.full(len(body_words), 0xFFF, dtype=np.int64)
        with open(path) as f:
            hdr = [int(t) for t in f.readline().split()]
            words = np.array([int(t, 16) for t in f.read().split()], dtype=np.int64)
        got, got_cols = words[:H * W], words[H * W:]
        (cx, cy, cz, sy, cyw, sp, cp, ben, bx, by, bz, paint,
         ax, ay, cbx, cby, zlo, zhi, hit_a, hit_b, pick,
         clr, brush_en, bro_x, bro_y, bro_z, pk_x, pk_y, pk_z) = hdr
        cols = paint_body(cols, body_words, clear=bool(clr),
                          brush=((bro_x, bro_y, bro_z), paint) if brush_en else None)
        body = (bx, by, bz, cols) if ben else None
        fb, m_a, m_b, m_pick, m_off = render(points, body_words, (cx, cy, cz), (sy, cyw, sp, cp),
                                             body, (ax, ay, cbx, cby, zlo, zhi))
        write_png(os.path.join(OUT, name + '.png'), rgb444_to_rgb8(got.reshape(H, W)))
        diff = int((fb != got).sum()) if len(got) == H * W else H * W
        cdiff = int((cols != got_cols).sum()) if len(got_cols) == len(cols) else len(cols)
        flags_ok = (m_a, m_b, m_pick) == (bool(hit_a), bool(hit_b), bool(pick))
        if pick and m_off != (pk_x, pk_y, pk_z):
            flags_ok = False
        if diff or cdiff or not flags_ok:
            bad += 1
            print(f'  {name}: {diff} pixel(s), {cdiff} figure colour(s) differ, flags '
                  f'model={(m_a, m_b, m_pick, m_off)} rtl={(hit_a, hit_b, pick, (pk_x, pk_y, pk_z))}')
            write_png(os.path.join(OUT, name + '_model.png'), rgb444_to_rgb8(fb.reshape(H, W)))

    for path in glob.glob(os.path.join(OUT, 'vga_*.txt')):
        with open(path) as f:
            px = np.array([int(t, 16) for t in f.read().split()], dtype=np.int64)
        if len(px) == 640 * 480:
            write_png(path[:-4] + '.png', rgb444_to_rgb8(px.reshape(480, 640)))

    if bad:
        print(f'FAIL: {bad} of {len(files)} frames differ from the model')
        return 1
    print(f'PASS: {len(files)} frames match the model pixel for pixel')
    return 0


if __name__ == '__main__':
    sys.exit(main())
