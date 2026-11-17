"""Converts any PLY point cloud into the point ROM image used by the game.

    python tools/ply_to_mem.py scan.ply                  # units = metres
    python tools/ply_to_mem.py scan.ply --unit mm --up y

The cloud is moved so its lowest corner sits at the origin (floor at z = 0),
randomly decimated to the 32,768 points of the ROM, and written as
data/room.mem + room_0..3.mem (plus a PLY copy of what was actually kept).
Points without colour become grey. A smaller cloud is padded with copies.
The ROM stores coordinates in 4 mm steps and holds at most 8.19 x 8.19 x 4.09 m.
"""
import argparse
import os

import numpy as np

from pointcloud import ROM_MAX, ROM_POINTS, pack_rom, read_ply, write_ply, write_rom

UNIT_MM = {'m': 1000.0, 'cm': 10.0, 'mm': 1.0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('ply')
    ap.add_argument('--unit', choices=UNIT_MM, default='m')
    ap.add_argument('--up', choices='xyz', default='z', help='axis that points up in the file')
    ap.add_argument('--floor-percentile', type=float, default=1.0,
                    help='height percentile treated as the floor (rejects stray low points)')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'data'))
    a = ap.parse_args()

    xyz, rgb = read_ply(a.ply)
    ok = np.isfinite(xyz).all(axis=1)
    xyz = xyz[ok]
    if rgb is not None:
        rgb = rgb[ok]
    xyz = xyz * UNIT_MM[a.unit]
    if a.up == 'y':    # (x, y, z) -> (x, -z, y) keeps the cloud right-handed
        xyz = np.stack([xyz[:, 0], -xyz[:, 2], xyz[:, 1]], axis=1)
    elif a.up == 'x':  # (x, y, z) -> (y, z, x)
        xyz = np.stack([xyz[:, 1], xyz[:, 2], xyz[:, 0]], axis=1)

    xyz[:, 0] -= xyz[:, 0].min()
    xyz[:, 1] -= xyz[:, 1].min()
    xyz[:, 2] -= np.percentile(xyz[:, 2], a.floor_percentile)
    keep = xyz[:, 2] >= 0                      # stray points below the floor
    xyz = xyz[keep]
    if rgb is not None:
        rgb = rgb[keep]
    ext = xyz.max(axis=0)
    if (ext > ROM_MAX).any():
        raise SystemExit(f'cloud is {ext / 1000} m; the ROM holds {ROM_MAX / 1000} m. '
                         'Wrong --unit, or crop the scan first.')

    rng = np.random.default_rng(a.seed)
    n = len(xyz)
    idx = rng.permutation(n)[:ROM_POINTS] if n >= ROM_POINTS \
        else np.concatenate([rng.permutation(n), rng.integers(0, n, ROM_POINTS - n)])
    xyz = np.rint(xyz[idx]).astype(np.int64)
    rgb444 = np.full(ROM_POINTS, 0x999) if rgb is None else \
        ((rgb[idx, 0].astype(np.int64) >> 4) << 8) | ((rgb[idx, 1].astype(np.int64) >> 4) << 4) \
        | (rgb[idx, 2].astype(np.int64) >> 4)

    os.makedirs(a.out, exist_ok=True)
    write_rom(a.out, pack_rom(xyz, rgb444))
    write_ply(os.path.join(a.out, 'room.ply'), xyz, rgb444)
    area = 2 * (ext[0] * ext[1] + ext[1] * ext[2] + ext[0] * ext[2]) / 1e6
    spacing = 1000 * np.sqrt(area / ROM_POINTS)
    print(f'{n} points in, {ROM_POINTS} written; extent {ext[0] / 1000:.2f} x {ext[1] / 1000:.2f}'
          f' x {ext[2] / 1000:.2f} m')
    print(f'rough point spacing {spacing:.0f} mm -> suggested SPLAT_K about {int(330 * spacing)}'
          ' (SPLAT_K in rtl/top_game.v and DEFAULTS in tools/game_model.py)')
    print('remember to set SPAWN_X / SPAWN_Y in rtl/top_game.v to a free spot in this cloud')


if __name__ == '__main__':
    main()
