"""Integer reference for height_align.sv: level a scan by its ceiling and match its height.

Points are integer rows (x, y, z) in mm as stored on the board, where the sensor itself is
at z = 1300 in every scan, whatever its real height.
"""
import numpy as np

SENSOR_Z, RADIUS, PITCH, NEAREST, FARTHEST, SPREAD = 1300, 256, 1024, 300, 8191, 50
MIN_POINTS, MAX_OFFSET, MAX_RISE = 500, 1500, 200
SCALE = (0, 2048, 1024, 683)          # 65536*64 / (2*PITCH) / number of differences


def patch(xyz, cx, cy, min_points):
    """Median height of the ceiling over one square, 0 if it cannot be trusted."""
    rise = xyz[:, 2] - SENSOR_Z
    inside = (np.abs(xyz[:, 0] - cx) <= RADIUS) & (np.abs(xyz[:, 1] - cy) <= RADIUS)
    rise = np.sort(rise[inside & (rise >= NEAREST) & (rise <= FARTHEST)])
    if len(rise) < max(min_points, 1):
        return 0
    middle = rise[(len(rise)-1)//2]
    return int(middle) if 2*np.count_nonzero(np.abs(rise - middle) <= SPREAD) >= len(rise) else 0


def slope(rows):
    """Rise of the ceiling along one axis, Q16, from three rows of (before, middle, after)."""
    found = []
    for l, c, r in rows:
        d = r-l if l and r else 2*(c-l) if l and c else 2*(r-c) if c and r else None
        if d is not None and abs(d) <= MAX_RISE:
            found.append(d)
    return (sum(found)*SCALE[len(found)] + 32) >> 6


def measure(xyz, min_points=MIN_POINTS):
    """(distance to the ceiling in mm or 0, slope along x, slope along y)."""
    xyz = np.asarray(xyz, dtype=int).reshape(-1, 3)
    m = [patch(xyz, (k % 3 - 1)*PITCH, (k//3 - 1)*PITCH, min_points if k == 4 else min_points//2)
         for k in range(9)]
    return m[4], slope([m[0:3], m[3:6], m[6:9]]), slope([m[0::3], m[1::3], m[2::3]])


def align(first_ceiling, xyz, min_points=MIN_POINTS):
    """The scan levelled and, unless it is the first (first_ceiling None), moved to the
    first one's height, or None. Also its own ceiling and slopes."""
    xyz = np.array(xyz, dtype=int).reshape(-1, 3)
    own, gx, gy = measure(xyz, min_points)
    offset = 0 if first_ceiling is None else first_ceiling - own
    if not own or first_ceiling == 0 or abs(offset) > MAX_OFFSET:
        return None, own, (gx, gy)
    x, y, z = xyz.T
    h = z - SENSOR_Z
    out = np.column_stack((x + ((gx*h + 32768) >> 16), y + ((gy*h + 32768) >> 16),
                           z - ((gx*x + gy*y + 32768) >> 16) + offset))
    return np.clip(out, -32768, 32767), own, (gx, gy)
