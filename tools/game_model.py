"""Bit-exact Python model of rtl/game_render.v, plus a preview renderer.

Every integer operation here mirrors the RTL (same shifts, same rounding,
same point order), so sim/check_game.py can compare frames pixel for pixel.

A frame is drawn in three passes:
  1. clear: Z-buffer to "empty", colour to a ceiling tone above the horizon
     and a floor tone below it, so gaps between points do not show as holes
  2. points: every scene point, then the hider's body, as a round splat
     through a 12-bit Z-buffer (depth in 4 mm steps)
  3. post pass over the 4 neighbours of every pixel: colours are smoothed
     between pixels at a similar depth, one-pixel gaps are filled, and a pixel
     whose neighbours are clearly nearer is darkened (a simple form of
     eye-dome lighting), which outlines objects

Preview a view without running a simulation:
    python tools/game_model.py --x 900 --y 1400 --yaw 0 --pitch 0 --out view.png
    python tools/game_model.py --x 900 --y 1400 --body 2400 1400 8bd --out view.png
yaw and pitch are in 1/1024 of a turn (256 = 90 degrees), yaw counter-clockwise
seen from above with 0 = +X.
"""
import argparse
import os

import numpy as np

from pointcloud import read_mem, rgb444_to_rgb8, unpack_points, unpack_rom, write_png

W, H = 320, 240
FOCAL = 160          # pixels; 90 degree horizontal field of view
SPLAT_MAX = 24
SPAN_ROWS = 32       # rows per size in the span table
CENTER = (H // 2) * W + W // 2
Z_EMPTY = 0xFFF
Z_MAX = 0xFFE

# renderer parameters; rtl/game_render.v has the same defaults
DEFAULTS = dict(splat_k=20000, angular_splats=False, splat_trim=0, body_k=2000, brush_r=35, near=64, r_hit=300,
                ceil_bg=0x998, floor_bg=0x753,
                blur_t=3, edl_t=4, edl_shift=1, edl_max=10)


def _s16(v):
    v = np.asarray(v, dtype=np.int64) & 0xFFFF
    return np.where(v >= 0x8000, v - 0x10000, v)


def _s12(v):
    v = np.asarray(v, dtype=np.int64) & 0xFFF
    return np.where(v >= 0x800, v - 0x1000, v)


def load_sin(path):
    return [int(_s16(int(w))) for w in read_mem(path)]


def trig(sin_tab, yaw, pitch):
    """(sin_y, cos_y, sin_p, cos_p) exactly as game_core looks them up."""
    return (sin_tab[yaw & 1023], sin_tab[(yaw + 256) & 1023],
            sin_tab[pitch & 1023], sin_tab[(pitch + 256) & 1023])


def span_table():
    """[size][row] -> pixels trimmed from each end of that row of a round splat.

    Pixel (i, j) of an s x s splat is drawn if
    (2i+1-s)^2 + (2j+1-s)^2 <= s^2 + s, a disc slightly fuller than inscribed.
    """
    t = np.zeros((SPLAT_MAX + 1, SPAN_ROWS), dtype=np.int64)
    for s in range(1, SPLAT_MAX + 1):
        for j in range(s):
            a = 0
            while a < (s - 1) // 2 and (2 * a + 1 - s) ** 2 + (2 * j + 1 - s) ** 2 > s * s + s:
                a += 1
            t[s][j] = a
    return t


SPAN = span_table()


def scale_rgb(c, k):
    """Each 4-bit channel times k/16, rounded down (k = 0..16)."""
    c = np.asarray(c, dtype=np.int64)
    return (((c >> 8 & 15) * k >> 4) << 8) | (((c >> 4 & 15) * k >> 4) << 4) | ((c & 15) * k >> 4)


def log_units(z):
    """log2(z) in 1/16 octave steps: 16 * msb + the 4 bits after the leading one."""
    z = np.asarray(z, dtype=np.int64)
    msb = np.zeros_like(z)
    for b in range(1, 12):
        msb = np.where(z >> b > 0, b, msb)
    return msb * 16 + (((z << 4) >> msb) & 15)


def _channels(c):
    return [(c >> sh) & 15 for sh in (8, 4, 0)]


def post_pass(fb, zb, blur_t, edl_t, edl_shift, edl_max):
    """Smooths, fills holes and shades edges, from the 4 neighbours of each pixel.

    Off-screen neighbours count as copies of the pixel itself. For a drawn pixel:
      colour = (4 * own + sum of neighbours) / 8, where a neighbour whose depth
               differs by more than blur_t log units counts as the own colour
      then darkened by k/16, k = 16 - min(sum(max(0, own - nbr - edl_t)) >> edl_shift, edl_max)
    For an empty pixel with at least two drawn neighbours (a gap in a surface):
      colour = mean of the 4 neighbours, empty ones replaced by the first drawn
               one in the order left, right, up, down
    Other empty pixels keep the background.
    """
    z = zb.reshape(H, W)
    c = fb.reshape(H, W)
    lz = log_units(z)
    pz, pc, pl = (np.pad(a, 1, mode='edge') for a in (z, c, lz))
    nbr = [(pz[1 + dy:1 + dy + H, 1 + dx:1 + dx + W], pc[1 + dy:1 + dy + H, 1 + dx:1 + dx + W],
            pl[1 + dy:1 + dy + H, 1 + dx:1 + dx + W])
           for dy, dx in ((0, -1), (0, 1), (-1, 0), (1, 0))]       # left, right, up, down
    empty = z == Z_EMPTY

    # drawn pixels: depth-aware smoothing, then edge shading
    acc = [4 * ch for ch in _channels(c)]
    s = np.zeros((H, W), dtype=np.int64)
    for nz, nc, nl in nbr:
        same = np.abs(lz - nl) <= blur_t
        use = np.where(same, nc, c)
        acc = [a + ch for a, ch in zip(acc, _channels(use))]
        s += np.maximum(lz - nl - edl_t, 0)
    smooth = (acc[0] >> 3 << 8) | (acc[1] >> 3 << 4) | (acc[2] >> 3)
    k = 16 - np.minimum(s >> edl_shift, edl_max)
    drawn = scale_rgb(smooth, k)

    # empty pixels: fill small gaps
    n_drawn = sum((nz != Z_EMPTY).astype(np.int64) for nz, _, _ in nbr)
    first = c.copy()
    for nz, nc, _ in reversed(nbr):
        first = np.where(nz != Z_EMPTY, nc, first)
    acc = [np.zeros((H, W), dtype=np.int64) for _ in range(3)]
    for nz, nc, _ in nbr:
        acc = [a + ch for a, ch in zip(acc, _channels(np.where(nz != Z_EMPTY, nc, first)))]
    fill = (acc[0] >> 2 << 8) | (acc[1] >> 2 << 4) | (acc[2] >> 2)

    out = np.where(~empty, drawn, np.where(n_drawn >= 2, fill, c))
    return out.ravel()


def background(sin_p, cos_p, ceil_bg, floor_bg):
    """Row v shows the ceiling tone if a ray through it rises: 160 sin_p + (120 - v) cos_p > 0."""
    v = np.arange(H)
    rows = np.where(FOCAL * sin_p + (H // 2 - v) * cos_p > 0, ceil_bg, floor_bg)
    return np.repeat(rows, W).astype(np.int64)


def body_offsets(body_words):
    """(N, 3) offsets of the body points from the feet, mm."""
    bw = np.asarray(body_words, dtype=np.uint64).astype(np.int64)
    return np.stack([_s12(bw >> 24), _s12(bw >> 12), _s12(bw)], axis=1)


def paint_body(colours, body_words, clear=False, brush=None, brush_r=DEFAULTS['brush_r']):
    """The body-colour update the renderer applies before drawing the body.

    clear: every point back to white. brush: None or ((ox, oy, oz), rgb444):
    points within brush_r mm of that offset take the colour.
    """
    c = np.array(colours, dtype=np.int64)
    if clear:
        return np.full(len(c), 0xFFF, dtype=np.int64)
    if brush is not None:
        d = body_offsets(body_words) - np.asarray(brush[0], dtype=np.int64)
        c[(d * d).sum(axis=1) <= brush_r * brush_r] = brush[1]
    return c


def render(points, body_words, cam, tr, body=None, col=None, world_points=False, **kw):
    """Returns (fb int array (H*W,), hit_a, hit_b, pick_body, pick_offset).

    points: ROM words, or signed 64-bit records with world_points=True.
    body_words: 40-bit body records.
    cam: (x, y, z) mm. tr: (sin_y, cos_y, sin_p, cos_p) Q1.14.
    body: None or (x, y, z, colours) with colours one rgb444 per body point
    (already painted, see paint_body) or a single rgb444 for all of them.
    col: None or (ax, ay, bx, by, zlo, zhi).
    pick_offset: body offset of the last body point that won the centre pixel.
    """
    p = dict(DEFAULTS, **kw)
    xyz, rgb = unpack_points(points)[:2] if world_points else unpack_rom(points)
    px, py, pz = xyz[:, 0], xyz[:, 1], xyz[:, 2]

    hit_a = hit_b = False
    if col is not None:
        ax, ay, cbx, cby, zlo, zhi = col
        zin = (pz > zlo) & (pz < zhi)
        hit_a = bool((zin & (np.abs(px - ax) + np.abs(py - ay) < p['r_hit'])).any())
        hit_b = bool((zin & (np.abs(px - cbx) + np.abs(py - cby) < p['r_hit'])).any())

    is_body = np.zeros(len(px), dtype=bool)
    if body is not None:
        bx, by, bz, bcol = body
        bw = np.asarray(body_words, dtype=np.uint64).astype(np.int64)
        off = body_offsets(bw)
        bcol = np.broadcast_to(np.asarray(bcol, dtype=np.int64), (len(bw),))
        px = np.concatenate([px, _s16(bx + off[:, 0])])
        py = np.concatenate([py, _s16(by + off[:, 1])])
        pz = np.concatenate([pz, _s16(bz + off[:, 2])])
        rgb = np.concatenate([rgb, scale_rgb(bcol, ((bw >> 36) & 15) + 1)])
        is_body = np.concatenate([is_body, np.ones(len(bw), dtype=bool)])

    sin_y, cos_y, sin_p, cos_p = tr
    dx, dy, dz = px - cam[0], py - cam[1], pz - cam[2]
    fwd = (dx * cos_y + dy * sin_y) >> 14
    rgt = (dx * sin_y - dy * cos_y) >> 14
    depth = (fwd * cos_p + dz * sin_p) >> 14
    upc = (dz * cos_p - fwd * sin_p) >> 14
    vis = ~((depth < p['near']) | (np.abs(rgt) > depth) | (4 * np.abs(upc) > 3 * depth))
    d = np.where(vis, depth, 1)
    qu = (np.abs(rgt) * FOCAL) // d
    qv = (np.abs(upc) * FOCAL) // d
    u = W // 2 + np.where(rgt < 0, -qu, qu)
    v = H // 2 - np.where(upc < 0, -qv, qv)
    size = np.clip(np.where(is_body, p['body_k'], p['splat_k']) // d, 1, SPLAT_MAX)
    if p['angular_splats']:
        diameter = np.select([(qu >= 128) | (qv >= 112), (qu >= 80) | (qv >= 80)],
                             [6, 5], default=4) - p['splat_trim']
        size = np.where(is_body, size, diameter)
    z12 = np.minimum(d >> 2, Z_MAX)

    fb = background(sin_p, cos_p, p['ceil_bg'], p['floor_bg'])
    zb = np.full(H * W, Z_EMPTY, dtype=np.int64)
    pick, pick_i = False, None
    for i in np.flatnonzero(vis):
        s, z, c = int(size[i]), int(z12[i]), int(rgb[i])
        x0, y0 = int(u[i]) - s // 2, int(v[i]) - s // 2
        if max(x0, 0) > min(x0 + s - 1, W - 1):
            continue
        for y in range(max(y0, 0), min(y0 + s - 1, H - 1) + 1):
            a = int(SPAN[s][y - y0])
            xa, xb = max(x0 + a, 0), min(x0 + s - 1 - a, W - 1)
            if xa > xb:
                continue
            sl = slice(y * W + xa, y * W + xb + 1)
            win = z < zb[sl]
            if win.any():
                zb[sl][win] = z
                fb[sl][win] = c
                if sl.start <= CENTER < sl.stop and win[CENTER - sl.start]:
                    pick = bool(is_body[i])
                    if pick:
                        pick_i = i - (len(px) - len(body_words))
    fb = post_pass(fb, zb, p['blur_t'], p['edl_t'], p['edl_shift'], p['edl_max'])
    pick_off = None if pick_i is None else tuple(int(v) for v in body_offsets(body_words)[pick_i])
    return fb, hit_a, hit_b, pick, pick_off


def main():
    here = os.path.dirname(__file__)
    data = os.path.join(here, '..', 'data')
    ap = argparse.ArgumentParser()
    ap.add_argument('--x', type=int, default=900)
    ap.add_argument('--y', type=int, default=1400)
    ap.add_argument('--eye', type=int, default=1300, help='eye height above the floor, mm')
    ap.add_argument('--yaw', type=int, default=0)
    ap.add_argument('--pitch', type=int, default=0)
    ap.add_argument('--body', nargs=3, metavar=('X', 'Y', 'RGB'), help='place the hider, RGB as hex 444')
    ap.add_argument('--points', default=os.path.join(data, 'room.mem'))
    ap.add_argument('--set', nargs=2, action='append', default=[], metavar=('NAME', 'VALUE'),
                    help='override a renderer parameter, e.g. --set splat_k 20000')
    ap.add_argument('--out', default='view.png')
    a = ap.parse_args()

    sin_tab = load_sin(os.path.join(data, 'sin1024.mem'))
    body = (int(a.body[0]), int(a.body[1]), 0, int(a.body[2], 16)) if a.body else None
    kw = {k: int(val, 0) for k, val in a.set}
    fb, _, _, pick, _ = render(read_mem(a.points), read_mem(os.path.join(data, 'body.mem')),
                            (a.x, a.y, a.eye), trig(sin_tab, a.yaw, a.pitch), body, **kw)
    img = rgb444_to_rgb8(fb.reshape(H, W))
    write_png(a.out, np.repeat(np.repeat(img, 2, axis=0), 2, axis=1))
    print(f'{a.out}: crosshair is on {"the hider" if pick else "the scene"}')


if __name__ == '__main__':
    main()
