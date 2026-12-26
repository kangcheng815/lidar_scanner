"""Integer reference for pose_search.sv: where a levelled scan stands in the first one's frame.

Seen from above, walls and tall furniture are lines. The points of the new scan, one per
grid cell, are turned and shifted over a map of the cells the earlier scans have filled;
the pose with the most hits wins. The first level tries every heading and shifts up to 4 m,
the later ones refine the winner. Lengths in mm, headings in 1/8192 turn.
"""
import math
from dataclasses import dataclass

import numpy as np

from gen_sine_table import TABLE

TURN, SIDE = 8192, 512                     # headings per turn, cells per side (wraps around)
LOW, HIGH = 1300, 150                      # used heights: from LOW to HIGH below the ceiling
LIST, MIN_CELLS = 4096, 40
MIN_SHARE = 6                              # sixteenths of the outline that must be found
NEAR = 21                                  # coarse headings around 0 that are preferred


@dataclass(frozen=True)
class Level:
    seen: int                              # log2 cell size: one point of the new scan per cell
    cell: int                              # log2 cell size of the map
    turns: int                             # headings tried
    turn: int                              # step between them
    half: int                              # shifts tried on either side
    step: int


COARSE = Level(7, 7, 256, 32, 32, 128)
FINE = (Level(6, 6, 9, 8, 4, 32), Level(5, 5, 9, 2, 4, 8), Level(5, 4, 7, 1, 4, 4),
        Level(5, 3, 5, 1, 4, 2), Level(5, 3, 3, 1, 1, 1))


def sincos(k):
    k %= TURN
    def quarter(i):
        return 65536 if i == 2048 else TABLE[i]
    q, i = divmod(k, 2048)
    s, c = quarter(i), quarter(2048 - i)
    return ((s, c), (c, -s), (-s, -c), (-c, s))[q]


def rotate(x, y, k):
    s, c = sincos(k)
    return (x*c - y*s + 32768) >> 16, (x*s + y*c + 32768) >> 16


def window(xyz, ceiling, square):
    top = 1300 + ceiling
    use = (xyz[:, 2] >= top - LOW) & (xyz[:, 2] <= top - HIGH)
    if square:
        use &= (np.abs(2*xyz[:, :2] + 1) < 16384).all(1)
    return xyz[use, :2]


def one_per_cell(xy, bits):
    key = ((xy[:, 1] >> bits) % SIDE)*SIDE + (xy[:, 0] >> bits) % SIDE
    return xy[np.sort(np.unique(key, return_index=True)[1])][:LIST]


def filled(xy, bits):
    grid = np.zeros((SIDE, SIDE), bool)
    grid[(xy[:, 1] >> bits) % SIDE, (xy[:, 0] >> bits) % SIDE] = True
    return grid


def score(grid, xy, level, centre):
    """Hits for every heading, x shift and y shift of one level."""
    heading, cx, cy = centre
    first = heading - (level.turns//2)*level.turn
    steps = np.arange(-level.half, level.half+1) * level.step
    out = np.zeros((level.turns, len(steps), len(steps)), int)
    whole = level.step == 1 << level.cell
    if whole:                              # shifts of whole cells: slide a window over the map
        reach = level.half
        wide = np.pad(grid, reach, mode="wrap").astype(np.int32)
    for t in range(level.turns):
        x, y = rotate(xy[:, 0], xy[:, 1], first + t*level.turn)
        if whole:
            row, col = ((y+cy) >> level.cell) % SIDE, ((x+cx) >> level.cell) % SIDE
            hits = np.zeros((len(steps),)*2, np.int32)
            for a, b in zip(row, col):
                hits += wide[a:a+2*reach+1, b:b+2*reach+1]
            out[t] = hits.T
        else:
            col = ((x + cx + steps[:, None]) >> level.cell) % SIDE
            row = ((y + cy + steps[:, None]) >> level.cell) % SIDE
            for i, c in enumerate(col):
                out[t, i] = grid[row, c].sum(1)
    return out


def winner(hits, level, centre, t=None):
    """(hits, heading, x, y) of the first best pose, of one heading if t is given."""
    part = hits if t is None else hits[t:t+1]
    a, i, j = np.unravel_index(part.argmax(), part.shape)
    a += t or 0
    return (int(hits[a, i, j]), (centre[0] + (int(a) - level.turns//2)*level.turn) % TURN,
            centre[1] + (int(i) - level.half)*level.step, centre[2] + (int(j) - level.half)*level.step)


def search(reference, points, ceiling, coarse=COARSE, fine=FINE, min_cells=MIN_CELLS,
           min_share=MIN_SHARE):
    """((heading, x, y) or None, info). reference: all earlier scans; points: the new one."""
    ref, new = window(reference, ceiling, False), window(points, ceiling, True)
    xy = one_per_cell(new, coarse.seen)
    info = dict(cells=len(xy), share=0.0, runner=0.0)
    if len(xy) < min_cells:
        return None, info
    hits = score(filled(ref, coarse.cell), xy, coarse, (0, 0, 0))
    each = hits.max((1, 2))                                # best of every heading
    offset = np.abs(np.arange(coarse.turns) - coarse.turns//2)
    best = int(each.argmax())
    near = int(np.where(offset <= NEAR, each, -1).argmax())
    # Marks point the same way at every stop. A rectangular room looks alike after half a
    # turn, so a heading near 0 wins unless another one is clearly better.
    keep_near = 5*each[near] >= 4*each[best]
    chosen = near if keep_near else best
    away = np.abs(np.arange(coarse.turns) - chosen)
    runner = int(np.where(np.minimum(away, coarse.turns - away) >= 8, each, 0).max())
    info.update(share=each[chosen]/len(xy), runner=runner/len(xy))
    # Few hits are enough if no other heading comes close.
    clear, alike = 10*runner < 7*each[chosen], 10*runner >= 9*each[chosen]
    need = min_share if clear else 10 if alike else min_share+3
    if 16*each[chosen] < need*len(xy) or (alike and not keep_near):
        return None, info
    pose = winner(hits, coarse, (0, 0, 0), chosen)[1:]
    for level in fine:
        xy = one_per_cell(new, level.seen)
        pose = winner(score(filled(ref, level.cell), xy, level, pose), level, pose)[1:]
    return pose, info


def move(xyz, pose):
    x, y = rotate(xyz[:, 0], xyz[:, 1], pose[0])
    return np.column_stack((np.clip(x + pose[1], -32768, 32767),
                            np.clip(y + pose[2], -32768, 32767), xyz[:, 2]))


def degrees(heading):
    return ((heading + TURN//2) % TURN - TURN//2) * 360 / TURN
