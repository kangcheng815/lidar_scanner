"""Ideal line-of-sight coverage of a static demo room, in metres.

Edit ROOM, BOX and STATIONS to compare layouts. Equal-area surface samples,
no beam spacing, reflectivity, range limits or scanner self-occlusion.
"""
from itertools import combinations

import numpy as np


ROOM = np.array([[-2., -3., 0.], [4., 3., 3.]])
BOX = np.array([[0.5, -0.5, 0.], [1.5, 0.5, 2.]])
STATIONS = {"A": (0, 0, 1.3), "B": (0, 1.5, 1.3),
            "C": (2.5, 1.5, 1.3), "D": (2.5, -1.5, 1.3)}
PITCH = 0.05


def surfaces(bounds):
    """Sample cell centres on the six faces of an axis-aligned cuboid."""
    for axis in range(3):
        for side in range(2):
            coords = [np.arange(lo + PITCH/2, hi, PITCH) for lo, hi in bounds.T]
            coords[axis] = [bounds[side, axis]]
            yield np.stack(np.meshgrid(*coords, indexing="ij"), axis=-1).reshape(-1, 3)


def visible(origin, points):
    """A segment is blocked only if it enters the box before its endpoint."""
    origin = np.asarray(origin)
    assert np.all((ROOM[0] < origin) & (origin < ROOM[1]))
    assert not np.all((BOX[0] <= origin) & (origin <= BOX[1]))
    direction = points - origin
    parallel = direction == 0
    t0, t1 = (BOX[:, None, :] - origin) / np.where(parallel, 1, direction)
    outside = (origin < BOX[0]) | (origin > BOX[1])
    enter = np.where(parallel, -np.inf, np.minimum(t0, t1)).max(axis=1)
    leave = np.where(parallel, np.inf, np.maximum(t0, t1)).min(axis=1)
    miss = (parallel & outside).any(axis=1)
    return miss | (leave <= np.maximum(0, enter)) | (enter >= 1 - 1e-9)


def main():
    # Omit the box base and the floor beneath the box.
    room = np.concatenate(list(surfaces(ROOM)))
    under = (room[:, 2] == 0) & np.all(
        (room[:, :2] > BOX[0, :2]) & (room[:, :2] < BOX[1, :2]), axis=1)
    box = np.concatenate(list(surfaces(BOX)))
    box = box[box[:, 2] > 0]
    points = np.concatenate([box, room[~under]])
    views = {name: visible(pos, points) for name, pos in STATIONS.items()}
    print("Stations   all surfaces   box only   extra vs A (m^2)")
    for n in range(len(views)):
        for extra in combinations([k for k in views if k != "A"], n):
            names = ("A",) + extra
            seen = np.logical_or.reduce([views[k] for k in names])
            gain = np.count_nonzero(seen & ~views["A"]) * PITCH**2
            print(f"{''.join(names):8} {seen.mean():12.1%} {seen[:len(box)].mean():11.1%} {gain:13.2f}")


if __name__ == "__main__":
    main()
