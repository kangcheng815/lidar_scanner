"""Replay recordings through a bit-exact model of the live board: what will the VGA show?

Every scan is filtered, corrected, levelled and, from the second one on, placed in the
first one's frame exactly as the FPGA does it, with the calibration in rtl/scan/top_scan.sv.

  python tools/board_model.py captures/heights.bin                    # all scans in one file
  python tools/board_model.py captures/a.bin captures/b.bin --direction cw

Prints what the display and LED11-8 would say, the pose of every scan and how well the
walls agree, and writes <out>.ply (one colour per scan) and <out>.png.
"""
import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np

import height_model
import pose_model
from gen_scan_table import one_way
from gen_shift_table import TABLE as SHIFT
from scene_model import ATAN

TOP = Path(__file__).resolve().parents[1] / "rtl" / "scan" / "top_scan.sv"
COLORS = ((90, 150, 255), (255, 150, 60), (90, 210, 110), (220, 110, 230))
SHIFTS = np.array(SHIFT)


def calibration():
    """The values given to the live scan_core, so that model and bitstream cannot differ."""
    text = re.sub(r"//.*", "", TOP.read_text(encoding="utf-8"))
    return {name: int(re.search(rf"\.{name}\((-?\d+)\)", text).group(1))
            for name in ("ROLL", "RADIAL", "LATERAL", "LEAN", "CONE")}


def project(theta, r, c, s, clockwise, cal):
    """live_mount and polar_xyz: samples (0.01 deg, mm) at turntable cosine/sine (Q16) to mm."""
    theta, r, c, s = (np.asarray(v, dtype=np.int64) for v in (theta, r, c, s))
    shift = SHIFTS[np.where(r < 2048, r, 2048 + (np.minimum(r, 32767) >> 4))]
    beam = (theta + 27000 - cal["ROLL"] - shift) % 36000
    pc, ps = (s if clockwise else -s), c
    back = (beam > 9000) & (beam < 27000)
    x = np.where(back, -r, r) * 39797
    y = np.zeros_like(x)
    rest = (beam - np.where(beam <= 9000, 0, np.where(beam < 27000, 18000, 36000))) << 12
    for i, angle in enumerate(ATAN):
        sign = np.where(rest >= 0, 1, -1)
        x, y = x - sign*(y >> i), y + sign*(x >> i)
        rest = rest - sign*angle
    along, up = x + (cal["RADIAL"] << 16), -y
    behind = (cal["LATERAL"] << 16) + ((cal["LEAN"] * (up >> 8)) >> 8) + cal["CONE"]*r

    def mm(v):
        return (v + (1 << 31) - (v < 0)) >> 32
    return np.column_stack((mm(along*pc - behind*ps), mm(along*ps + behind*pc),
                            mm((1300 << 32) + (up << 16))))


class Board:
    """The scans in memory. add() is one press of BTNC."""

    def __init__(self, scans=4, min_points=height_model.MIN_POINTS, coarse=pose_model.COARSE,
                 fine=pose_model.FINE, min_cells=pose_model.MIN_CELLS, min_share=pose_model.MIN_SHARE):
        self.limit, self.min_points = scans, min_points
        self.search = dict(coarse=coarse, fine=fine, min_cells=min_cells, min_share=min_share)
        self.clouds, self.ceilings, self.log = [], [], []
        self.dropped = False                       # the latest scan was not kept

    def add(self, xyz, redo=False):
        """Returns the fault code: 0, 5 (no usable ceiling) or 6 (does not fit).
        redo is SW3: the new scan replaces the latest one, unless that was dropped."""
        if redo and self.clouds and not self.dropped:
            self.clouds.pop()
            self.ceilings.pop()
        if len(self.clouds) == self.limit:
            raise ValueError("no room for another scan")
        if self.clouds and not self.ceilings[0]:
            raise ValueError("the first scan has no usable ceiling: the board only starts with SW3 up")
        self.dropped = bool(self.clouds)           # until it turns out to fit
        first = self.ceilings[0] if self.clouds else None
        moved, own, slopes = height_model.align(first, xyz, self.min_points)
        entry = dict(ceiling=own, slopes=slopes, fault=0, pose=(0, 0, 0), cells=0, share=1.0, runner=0.0)
        self.log.append(entry)
        if moved is None:
            entry["fault"] = 5
            if self.clouds:
                return 5
            moved = np.array(xyz)                  # the first scan is shown as it is
        elif self.clouds:
            pose, info = pose_model.search(np.vstack(self.clouds), moved, first, **self.search)
            entry.update(info)
            if pose is None:
                entry["fault"] = 6
                return 6
            entry["pose"] = pose
            moved = pose_model.move(moved, pose)
        self.clouds.append(moved)
        self.ceilings.append(own)
        self.dropped = False
        return entry["fault"]


def scan_points(scan, cal):
    """Points of a merge_heights.Scan as the board stores them before levelling."""
    table = np.array([(c, s) for _, c, s in one_way(4096, scan.planes)])
    theta = np.rint(np.degrees(scan.theta)*100).astype(int)
    c, s = table[scan.plane].T
    return project(theta, scan.r.astype(int), c, s, scan.clockwise, cal)


class Placed:
    """Finished clouds in the shape align_scans.Surface expects."""

    def __init__(self, scans, clouds):
        self.scans, self.clouds = scans, clouds

    def points(self, i, use):
        return self.clouds[i][use].astype(float)


def agreement(scans, clouds):
    """Gap between the vertical surfaces of the last scan and all earlier ones, mm."""
    import align_scans as joint
    model = Placed(scans, clouds)
    surfaces = [joint.Surface(model, i) for i in range(len(scans))]
    gaps = []
    for other in surfaces[:-1]:
        _, right, gap = joint.flat_pairs(surfaces[-1], other, 300)
        gaps.append(np.abs(gap[np.abs(other.normal[right][:, 2]) < 0.3]))
    gap = np.concatenate(gaps)
    return dict(count=len(gap), median=float(np.median(gap)), p90=float(np.percentile(gap, 90)),
                within=float((gap < 30).mean()))


def write_ply(path, clouds):
    kind = np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3)])
    data = np.empty(sum(map(len, clouds)), kind)
    data["xyz"] = np.vstack(clouds) / 1000
    data["rgb"] = np.repeat(COLORS[:len(clouds)], [len(c) for c in clouds], axis=0)
    names = "".join(f"property float {n}\n" for n in "xyz")
    names += "".join(f"property uchar {n}\n" for n in ("red", "green", "blue"))
    with open(path, "wb") as out:
        out.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(data)}\n"
                  f"{names}end_header\n".encode())
        out.write(data.tobytes())


def write_png(path, clouds, places, top, title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    everything = np.vstack(clouds)
    low, high = np.percentile(everything, (0.5, 99.5), axis=0)/1000 + np.array(((-0.4,), (0.4,)))
    fig, axes = plt.subplots(1, 3, figsize=(22, 8))
    slab = lambda k: lambda p: np.abs(p[:, k]) < 100
    views = (("walls from above", 0, 1, lambda p: (p[:, 2] > top-1300) & (p[:, 2] < top-150)),
             ("side, |y| < 0.1 m", 0, 2, slab(1)), ("front, |x| < 0.1 m", 1, 2, slab(0)))
    for ax, (name, i, j, pick) in zip(axes, views):
        for n, (cloud, place) in enumerate(zip(clouds, places)):
            p, color = cloud[pick(cloud)] / 1000, np.array(COLORS[n]) / 300
            ax.plot(p[:, i], p[:, j], ".", ms=1.2, mew=0, color=color)
            ax.plot(place[i]/1000, place[j]/1000, "^", ms=11, color=color, mec="black", label=f"scan {n}")
        ax.set(title=name, xlabel="xyz"[i] + " (m)", ylabel="xyz"[j] + " (m)", aspect="equal",
               xlim=(low[i], high[i]), ylim=(low[j], high[j]))
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=80)
    plt.close(fig)


def replay(scans, cal=None, names=None, log=print):
    """Push the scans through a board. Returns it and the scans it kept."""
    cal, board, kept = cal or calibration(), Board(), []
    for i, scan in enumerate(scans):
        code = board.add(scan_points(scan, cal))
        entry = board.log[-1]
        name = names[i] if names else f"scan {i}"
        gx, gy = (math.degrees(g/65536) for g in entry["slopes"])
        log(f"{name}: display {board.ceilings[0] if board.ceilings else 0:04d} {entry['ceiling']:04d}, "
            f"LED11-8 {code:04b}, base tilted {math.hypot(gx, gy):.2f} deg")
        if code != 6 and (code == 0 or not kept):
            kept.append(scan)
        if entry["cells"]:
            yaw, x, y = entry["pose"]
            log(f"  turned {pose_model.degrees(yaw):+.2f} deg, x {x:+d}, y {y:+d}, "
                f"z {board.ceilings[0]-entry['ceiling']:+d} mm; {100*entry['share']:.0f} % of its outline "
                f"found, next best heading {100*entry['runner']:.0f} %" + (" -> dropped" if code else ""))
            if not code:
                q = agreement(kept, board.clouds)
                log(f"  walls against the earlier scans: median {q['median']:.1f} mm, P90 {q['p90']:.0f} mm, "
                    f"{100*q['within']:.0f} % within 30 mm ({q['count']} patches)")
    return board, kept


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", type=Path, nargs="+")
    parser.add_argument("--direction", choices=("cw", "ccw"),
                        help="how the turntable really turned, seen from above (default: SW2)")
    parser.add_argument("--out", type=Path, help="output name (default: first file + _board)")
    cfg = parser.parse_args()
    import merge_heights
    scans = [s for path in cfg.files for s in merge_heights.load([path], None)]
    if cfg.direction:
        for scan in scans:
            scan.clockwise = cfg.direction == "cw"
    board, _ = replay(scans)
    out = cfg.out or cfg.files[0].with_name(cfg.files[0].stem + "_board")
    used = [e for e in board.log if not e["fault"]] or board.log[:1]
    places = [(e["pose"][1], e["pose"][2], 1300 + board.ceilings[0] - e["ceiling"]) for e in used]
    write_ply(out.with_suffix(".ply"), board.clouds)
    write_png(out.with_suffix(".png"), board.clouds, places, 1300 + board.ceilings[0])
    print(f"wrote {out.with_suffix('.ply')} and {out.with_suffix('.png')}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(f"error: {error}")
