"""2D multi-station merge: check ground-marker registration with a flat LD14P.

Before the scan geometry (SPEC section 4) and the board exist, the LD14P can
lie flat (top cover up, scan plane horizontal) at several taped floor
stations. Each capture is put into world coordinates with SPEC algorithm C
(z dropped) and all stations are drawn on one map. If the marks were taped
and measured correctly, a wall seen from two stations lands on itself.

The tool also measures how well the stations line up. Each station is
compared with a reference station (the first one, or --ref):
  overlap    share of the station's outline points within --match mm of a
             reference point
  residual   distance from the points near a reference wall to that wall,
             median / 90 %
  ICP        the pose correction (dX, dY, dH) that fits the two scans best,
             from point-to-line ICP started at the taped pose: an estimate of
             the placement error. The right-hand plot shows the merge with
             these corrections; the taped merge on the left is what the FPGA
             does. ICP matches within 3x --match at first and shrinks to
             --match. A correction is not trusted (and not applied) when the
             ICP does not settle, needs more than --match mm or 20 deg, leaves
             the walls apart or under half of the points overlapping, when
             both scans have walls that should have pinned a direction but did
             not match, or when the scans fit just as well with the heading
             turned 90 / 180 / 270 deg (a room that looks alike that way).
             Walls only match walls facing the same way, so the two sides of a
             thin wall or a pillar are never paired. When the overlap is only
             straight parallel walls (one wall or a corridor) the position
             along them is not measured and stays as taped.
  mirror     the taped merge is repeated with the angle direction flipped; the
             correct direction should fit clearly better. This cannot show when
             every station sits on the reference station's 0 deg line.

Station pose: X, Y in mm and heading H in degrees, counter-clockwise from the
world +X axis seen from above. (X, Y) is the centre of the spinning head; H is
the direction the 0 deg end (the motor end, two mounting ears) points. With the
SPEC grid: X = i*G, Y = j*G, H = k*90. The FPGA only accepts multiples of
90 deg; this tool accepts any heading.

Each capture is first reduced to one clean outline: points are grouped into
0.5 deg angle bins and each bin keeps its median distance over the
revolutions (the first --revs after --skip). Bins with returns in few
revolutions or a wide spread (an edge, a person walking by) are dropped.

Workflow:
  1. tape a mark and a heading line per station; measure X, Y with a tape
  2. at each station, step out of the scan and record a few seconds:
       python ld14p_capture.py --seconds 6 --out captures/st1.bin
  3. merge:
       python merge_2d.py --station captures/st1.bin 0 0 0 --station captures/st2.bin 1000 0 90
     or write one "--station FILE X Y H" per line in a text file and run
       python merge_2d.py @stations.txt
     (UTF-8 or UTF-16; a word starting with # begins a comment, so put a
     space before it; quote paths with spaces; paths are relative to the
     folder you run the command from)

Plot window: mouse wheel zooms both panels around the cursor, r resets, the
toolbar pan / zoom-box tools also work.
"""

import argparse
import math
import os
import re
import sys

import numpy as np

from ld14p_capture import Session, load_pyplot

BIN_DEG = 0.5          # outline angle bin
MIN_HIT = 0.3          # a bin needs returns in at least this share of revolutions
SPREAD_MM = 40.0       # drop a bin whose distance IQR exceeds max(this, SPREAD_REL * r)
SPREAD_REL = 0.03
UNSTEADY = 0.15        # warn when more than this share of bins is dropped (still: ~2 %)
CHUNK = 47 * 16        # bytes fed at a time; less than one revolution
NB_K = 7               # neighbours used for the local wall direction
NB_SPAN = 300.0        # mm: the farthest of those neighbours may be this far
LINE_RATIO = 0.1       # variance across the wall / along it must be below this
HUBER = 20.0           # mm, robust weighting in ICP
ARC = 1000.0           # heading is weighed against shifts as mm of arc at 1 m
WEAK = 0.02            # eigenvalue ratio below which a direction counts as unmeasured
ICP_ITER = 80
SETTLED_MM = 0.5       # ICP has settled when the last 5 steps move less than this in all
COARSE, COARSE_DECAY = 3.0, 0.8  # ICP matches within 3x --match at first, shrinking to 1x
MAX_TURN = 20.0        # deg: a larger ICP heading correction is not trusted
MIN_OVERLAP = 0.5      # less overlap after ICP is not trusted
SAME_SIDE = 0.87       # matched walls must face the same way (normals within 30 deg)
ALT_TURNS = (90, 180, 270)      # headings tried to catch a room that looks alike turned
BAD_MED, BAD_P90 = 15.0, 60.0   # mm: after-ICP wall residuals above these are not trusted
MIRROR_LINE = (5.0, 100.0)      # deg, mm: "on the reference station's 0 deg line"
TOKEN = re.compile(r'"([^"]*)"|\'([^\']*)\'|(\S+)')


class Station:
    def __init__(self, n, path, x, y, h):
        self.n = n
        self.path = path
        self.name = os.path.basename(path)
        self.pose = (x, y, h)
        self.angle = self.dist = np.empty(0)
        self.nrevs = self.crc_err = self.dropped = self.raw = 0

    def why_empty(self, args):
        if not self.nrevs:
            return f"no full revolution after --skip {args.skip:g} s"
        if not self.raw:
            return (f"no point between --min-range {args.min_range:g} and "
                    f"--max-range {args.max_range:g} mm")
        return f"every angle bin was too sparse or unsteady over {self.nrevs} revolutions"


def read_revs(path, skip_s, max_revs):
    """Full revolutions that close after skip_s seconds (at most max_revs, 0 = all)."""
    sess = Session()
    revs, seen = [], 0
    with open(path, "rb") as f:
        while True:
            data = f.read(CHUNK)
            if not data:
                break
            sess.feed(data)
            if len(sess.rev_lens) != seen:      # at most one closes per chunk
                seen = len(sess.rev_lens)
                if sess.rev_marks[-1] >= skip_s * 1000.0:
                    revs.append(sess.last_rev)
                    if max_revs and len(revs) >= max_revs:
                        break
    return revs, sess.scanner.stats["crc_err"]


def outline(revs, min_range, max_range):
    """Median outline of revolutions (lists of (angle 0.01 deg, dist mm, intensity)).

    Returns (angle, dist) arrays, the number of points within the range and
    the number of bins dropped as unsteady.
    """
    a = np.array([(p[0], p[1], k) for k, r in enumerate(revs) for p in r],
                 dtype=float).reshape(-1, 3)
    a = a[(a[:, 1] >= min_range) & (a[:, 1] <= max_range)]
    if not len(a):
        return np.empty(0), np.empty(0), 0, 0
    b = (a[:, 0] // (BIN_DEG * 100)).astype(int)
    order = np.argsort(b, kind="stable")
    a, b = a[order], b[order]
    need = max(1, math.ceil(MIN_HIT * len(revs)))
    ang, dist, dropped = [], [], 0
    for g in np.split(a, np.flatnonzero(np.diff(b)) + 1):
        if len(np.unique(g[:, 2])) < need:
            continue
        q1, med, q3 = np.percentile(g[:, 1], [25, 50, 75])
        if q3 - q1 > max(SPREAD_MM, SPREAD_REL * med):
            dropped += 1
            continue
        ang.append(np.median(g[:, 0]))
        dist.append(med)
    return np.array(ang), np.array(dist), len(a), dropped


def load_outline(st, args):
    """Fill st.angle (0.01 deg) and st.dist (mm): median outline of the capture."""
    revs, st.crc_err = read_revs(st.path, args.skip, args.revs)
    st.nrevs = len(revs)
    if not revs:
        return
    st.angle, st.dist, st.raw, st.dropped = outline(revs, args.min_range, args.max_range)


def to_world(st, sign, pose=None):
    """SPEC section 4 (x_L = r cos t, y_L = -r sin t) then algorithm C, in mm."""
    x0, y0, h = pose or st.pose
    t = np.radians(st.angle / 100.0)
    xl = st.dist * np.cos(t)
    yl = sign * st.dist * np.sin(t)
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    return np.column_stack((x0 + c * xl - s * yl, y0 + s * xl + c * yl))


def nearest(p, q):
    d2 = ((p[:, None, :] - q[None, :, :]) ** 2).sum(-1)
    i = d2.argmin(1)
    return i, np.sqrt(d2[np.arange(len(p)), i])


def wall_normals(q, origin):
    """Unit normal of the local wall at each point, turned toward the sensor at
    origin, so the two faces of a thin wall or a pillar point different ways;
    ok = False at corners and clutter."""
    nrm = np.zeros_like(q)
    ok = np.zeros(len(q), dtype=bool)
    if len(q) < NB_K:
        return nrm, ok
    d2 = ((q[:, None, :] - q[None, :, :]) ** 2).sum(-1)
    idx = np.argsort(d2, axis=1)[:, :NB_K]
    for i in range(len(q)):
        if d2[i, idx[i, -1]] > NB_SPAN ** 2:
            continue
        c = q[idx[i]] - q[idx[i]].mean(0)
        w, v = np.linalg.eigh(c.T @ c)
        if w[0] <= LINE_RATIO * w[1]:
            nrm[i] = v[:, 0]
            ok[i] = True
    away = np.einsum("ij,ij->i", nrm, origin - q) < 0
    nrm[away] *= -1
    return nrm, ok


def rotate(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.column_stack((c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1]))


class Scan:
    """One station's outline in world mm, with wall normals facing its sensor."""

    def __init__(self, pts, origin):
        self.pts = pts
        self.origin = np.array(origin[:2], dtype=float)
        self.nrm, self.ok = wall_normals(pts, self.origin)

    def pairs(self, p, pn, pok, match):
        """Nearest point here for each p; m = near, both on a wall, facing the same way."""
        i, d = nearest(p, self.pts)
        m = ((d < match) & self.ok[i] & pok
             & (np.einsum("ij,ij->i", pn, self.nrm[i]) > SAME_SIDE))
        return m, i, d

    def fit(self, p, pn, pok, match):
        """(overlap share, wall residual median mm, 90 % mm); residuals None if no wall."""
        if not len(p):
            return 0.0, None, None
        m, i, d = self.pairs(p, pn, pok, match)
        share = float((d < match).mean())
        if not m.any():
            return share, None, None
        r = np.abs(np.einsum("ij,ij->i", self.nrm[i[m]], p[m] - self.pts[i[m]]))
        return share, float(np.median(r)), float(np.percentile(r, 90))


def weak_text(v):
    """Name an unmeasured direction (heading, dX, dY in eigenvector form)."""
    if abs(v[0]) > 0.7:
        return "heading"
    ang = math.degrees(math.atan2(v[2], v[1])) % 180
    if ang < 10 or ang > 170:
        return "X position"
    if 80 < ang < 100:
        return "Y position"
    return f"position along the world {ang:.0f} deg direction"


def icp(src, ref, match):
    """Point-to-line ICP of scan src against ref, rotating about the src sensor.

    Each step solves only the directions the overlap measures (truncated
    pseudo-inverse), so a shift along a lone wall stays at the taped value.
    Returns a dict (pts, nrm, centre, turn deg, weak [vectors], converged), or
    None when too few points match.
    """
    cur, curn, pok = src.pts.copy(), src.nrm.copy(), src.ok
    cc = src.origin.copy()
    turn = 0.0
    converged = False
    steps = []
    for it in range(ICP_ITER):
        coarse = COARSE * COARSE_DECAY ** it     # wide matching first, then --match
        m, i, _ = ref.pairs(cur, curn, pok, match * max(1.0, coarse))
        if m.sum() < 20:
            return None
        p, q, n = cur[m], ref.pts[i[m]], ref.nrm[i[m]]
        rel = p - cc
        res = np.einsum("ij,ij->i", n, p - q)
        w = np.sqrt(np.minimum(1.0, HUBER / np.maximum(np.abs(res), 1e-9)))
        js = np.column_stack(((n[:, 1] * rel[:, 0] - n[:, 0] * rel[:, 1]) / ARC,
                              n[:, 0], n[:, 1])) * w[:, None]
        ev, vec = np.linalg.eigh(js.T @ js)
        keep = ev >= WEAK * ev[-1]
        g = js.T @ (-res * w)
        step = vec[:, keep] @ ((vec[:, keep].T @ g) / ev[keep])
        dd, tx, ty = step[0] / ARC, step[1], step[2]
        cur = cc + rotate(cur - cc, dd) + (tx, ty)
        curn = rotate(curn, dd)
        cc = cc + (tx, ty)
        turn += dd
        if coarse > 1.0:
            continue
        steps.append(math.hypot(tx, ty) + ARC * abs(dd))      # mm, heading as arc at 1 m
        # settled: no movement, or only a jitter while a few pairs switch back and forth
        if steps[-1] < 0.005 or (len(steps) >= 10 and sum(steps[-5:]) < SETTLED_MM):
            converged = True
            break
    return dict(pts=cur, nrm=curn, centre=cc, turn=math.degrees(turn),
                weak=list(vec[:, ~keep].T), converged=converged)


def faces(nrm, ok, u):
    """True when a scan has a real wall facing direction u (a unit 2D vector)."""
    return int((ok & (np.abs(nrm @ u) > 0.7)).sum()) >= 20


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def solve(src, pose, ref, match):
    """ICP from a taped pose plus the checks that decide whether to trust it."""
    out = icp(src, ref, match)
    if out is None:
        return None
    x, y, h = pose
    dx, dy = out["centre"][0] - x, out["centre"][1] - y
    dh = wrap180(out["turn"])
    before = ref.fit(src.pts, src.nrm, src.ok, match)
    after = ref.fit(out["pts"], out["nrm"], src.ok, match)
    bad = []
    if not out["converged"]:
        bad.append("did not settle")
    if abs(dh) > MAX_TURN or math.hypot(dx, dy) > match:
        bad.append(f"correction beyond {match:.0f} mm / {MAX_TURN:.0f} deg")
    if after[1] is None or after[1] > BAD_MED or after[2] > BAD_P90:
        bad.append("walls still apart")
    if after[0] < max(MIN_OVERLAP, before[0] - 0.1):
        bad.append(f"only {100 * after[0]:.0f} % overlap after ICP")
    for v in out["weak"]:
        if abs(v[0]) > 0.7:
            continue
        u = v[1:] / np.linalg.norm(v[1:])
        if faces(ref.nrm, ref.ok, u) and faces(out["nrm"], src.ok, u):
            bad.append(f"both scans have walls that would fix the {weak_text(v)}, "
                       f"but they did not match")
    return dict(after=after, corr=(dx, dy, dh), weak=[weak_text(v) for v in out["weak"]],
                problems=bad, pts=out["pts"], pose=(out["centre"][0], out["centre"][1], h + dh))


def compare(stations, ref_k, sign, match, run_icp=True):
    """Per station: taped fit, ICP fit and correction, and what is shown on the right."""
    scans = [Scan(to_world(st, sign), st.pose) for st in stations]
    ref = scans[ref_k]
    rows = []
    for k, st in enumerate(stations):
        src = scans[k]
        row = dict(before=None, after=None, corr=None, weak=[], problems=[],
                   world=src.pts, pose=st.pose)
        rows.append(row)
        if k == ref_k or not len(src.pts):
            continue
        row["before"] = ref.fit(src.pts, src.nrm, src.ok, match)
        if not run_icp:
            continue
        sol = solve(src, st.pose, ref, match)
        if sol is None:
            row["problems"].append("fewer than 20 points near a reference wall")
            continue
        row.update(after=sol["after"], corr=sol["corr"], weak=sol["weak"],
                   problems=sol["problems"])
        if row["problems"]:
            continue
        # a room that looks alike turned 90 / 180 / 270 deg can fit a wrong heading
        share, med, _ = sol["after"]
        x, y, h = st.pose
        for turn in ALT_TURNS:
            alt_pose = (x, y, h + turn)
            alt = solve(Scan(to_world(st, sign, alt_pose), alt_pose), alt_pose, ref, match)
            if alt is None or alt["problems"]:
                continue
            a_share, a_med, _ = alt["after"]
            if a_share >= share - 0.05 and a_med <= max(1.5 * med, med + 3.0):
                ax, ay, ah = alt["pose"]
                row["problems"].append(
                    f"fits as well with the heading turned {turn} deg, at {num(ax)} {num(ay)} "
                    f"{num(ah % 360.0, 1)}: the room looks alike that way, check the heading")
        if not row["problems"]:
            row["world"] = sol["pts"]
            row["pose"] = sol["pose"]
    return rows


def num(v, nd=0):
    s = f"{v:.{nd}f}"
    return s[1:] if s.startswith("-") and float(s) == 0 else s


def fit_text(f):
    share, med, p90 = f
    if med is None:
        return f"{100 * share:3.0f} %     no wall nearby"
    return f"{100 * share:3.0f} %  {med:5.1f} / {p90:5.1f} mm"


def station_line(path, pose, note=""):
    x, y, h = pose
    return (f'--station "{path}" {num(x)} {num(y)} {num(h, 2)}'
            + (f"   # {note}" if note else ""))


def report(stations, ref_k, rows, args, mirrored=False):
    wid = max(4, max(len(st.name) for st in stations))
    print(f"{'#':>2}  {'file':{wid}s} {'X mm':>7s} {'Y mm':>7s} {'H deg':>7s}  revs  outline")
    for st in stations:
        x, y, h = st.pose
        extra = f"  ({st.dropped} bins dropped as edges/moving)" if st.dropped else ""
        if st.crc_err:
            extra += f"  CRC errors {st.crc_err}"
        print(f"{st.n:2d}  {st.name:{wid}s} {num(x):>7s} {num(y):>7s} {num(h, 1):>7s}  "
              f"{st.nrevs:4d}  {len(st.dist):5d} pts{extra}")
        if not len(st.dist):
            print(f"{'':4s}!! no usable points ({st.why_empty(args)}); "
                  f"this station is left out")
        elif st.dropped > UNSTEADY * (st.dropped + len(st.dist)):
            print(f"{'':4s}!! {100 * st.dropped / (st.dropped + len(st.dist)):.0f} % of the "
                  f"angle bins changed during this capture: the LiDAR or something big moved. "
                  f"Re-record standing still, or pick a still part with --skip / --revs")
    if not any(len(st.dist) for k, st in enumerate(stations) if k != ref_k):
        print("\nno other station with points: nothing to compare")
        return
    ref = stations[ref_k]
    print(f"\ncompared with station {ref.n} ({ref.name}). overlap: points within "
          f"{args.match:.0f} mm of a reference point; residual: distance to the reference wall")
    print(f"{'#':>2}  {'':10s} {'overlap':>7s}  residual med / 90%   ICP pose correction")
    lines = [station_line(ref.path, ref.pose, "reference")]
    for k, (st, row) in enumerate(zip(stations, rows)):
        if k == ref_k or not len(st.dist):
            continue
        print(f"{st.n:2d}  {'taped':10s} {fit_text(row['before'])}")
        if row["after"] is None:
            print(f"{'':4s}{'after ICP':10s}   not fitted: {'; '.join(row['problems'])}")
            lines.append(station_line(st.path, st.pose, "ICP not fitted: taped pose"))
        else:
            dx, dy, dh = row["corr"]
            print(f"{'':4s}{'after ICP':10s} {fit_text(row['after'])}   "
                  f"dX {num(dx):>5s} mm  dY {num(dy):>5s} mm  dH {num(dh, 2):>6s} deg "
                  f"({abs(math.radians(dh)) * 5000:.0f} mm at 5 m)")
            for wk in row["weak"]:
                print(f"{'':15s}!! the overlap is only straight parallel walls (one wall or "
                      f"a corridor): the {wk} is not measured and stays as taped")
            if row["problems"]:
                print(f"{'':15s}!! ICP result not trusted ({'; '.join(row['problems'])}). "
                      f"Check this station's X / Y / H and rerun; the right-hand plot keeps "
                      f"it at the taped pose")
                lines.append(station_line(st.path, st.pose, "ICP not trusted: taped pose"))
            else:
                lines.append(station_line(st.path, row["pose"], ", ".join(
                    f"{wk} not measured" for wk in row["weak"])))
        if row["before"][0] < 0.2:
            print(f"{'':15s}!! little overlap at the taped pose: check X / Y / H "
                  f"(90 vs 270?), or compare with another station (--ref)")
    if mirrored:
        print("\n!! the mirror check below says the scans look mirrored: the ICP corrections "
              "above are not meaningful. Fix --angles (or the heading direction) first.")
        return
    print("\nposes after ICP (paste into a stations file and run with @file):")
    print("\n".join(lines))


def mirror_check(stations, ref_k, sign, rows, args):
    """Repeat the taped merge with the angle direction flipped.

    Returns (report lines, True when the flipped direction fits clearly better).
    """
    out = []
    used = [k for k, st in enumerate(stations) if k != ref_k and len(st.dist)]
    if not used:
        return out, False
    xr, yr, hr = stations[ref_k].pose
    hr = math.radians(hr)

    def on_ref_line(st):
        x, y, h = st.pose
        turn = abs((h - math.degrees(hr) + 90.0) % 180.0 - 90.0)
        side = abs(-(x - xr) * math.sin(hr) + (y - yr) * math.cos(hr))
        return turn < MIRROR_LINE[0] and side < MIRROR_LINE[1]

    if all(on_ref_line(stations[k]) for k in used):
        out.append("\nmirror check: not possible with these stations. Every station's 0 deg line "
              "lies on the reference station's line (headings 0 or 180 deg apart, under "
              f"{MIRROR_LINE[1]:.0f} mm sideways), and a mirrored scan merges just as well "
              "there. Add a station turned about 90 deg or moved well sideways to check it.")
        return out, False
    flipped = compare(stations, ref_k, -sign, args.match, run_icp=False)

    def summary(rs):
        share = float(np.mean([rs[k]["before"][0] for k in used]))
        meds = [rs[k]["before"][1] for k in used if rs[k]["before"][1] is not None]
        return share, (float(np.median(meds)) if meds else None)

    def txt(s, m):
        return f"overlap {100 * s:.0f} %, residual {m:.1f} mm" if m is not None \
            else f"overlap {100 * s:.0f} %, no wall nearby"

    def clearly_better(sa, ma, sb, mb):
        if ma is None:
            return False
        return mb is None or sa - sb > 0.15 or (mb > 2 * ma + 10 and sa >= sb - 0.05)

    s0, m0 = summary(rows)
    s1, m1 = summary(flipped)
    name = "ccw" if args.angles == "cw" else "cw"
    out.append(f"\nmirror check at the taped poses: --angles {args.angles}: {txt(s0, m0)};  "
          f"flipped ({name}): {txt(s1, m1)}")
    if clearly_better(s0, m0, s1, m1):
        out.append(f"  -> --angles {args.angles} fits clearly better, as expected")
    elif clearly_better(s1, m1, s0, m0):
        out.append("  !! the flipped direction fits better: the scans look mirrored. Is the "
              "LiDAR upside down, or are the headings entered clockwise?")
    else:
        out.append("  (no clear difference at the taped poses; fix large placement errors first)")
    return out, clearly_better(s1, m1, s0, m0)


def plot(stations, panels, args):
    plt = load_pyplot(args.no_plot)
    fig, axes = plt.subplots(1, len(panels), figsize=(6.5 * len(panels) + 0.5, 7.5),
                             sharex=True, sharey=True, squeeze=False)
    axes = list(axes[0])
    cmap = plt.get_cmap("tab10")
    shown = [k for k, st in enumerate(stations) if len(st.dist)]    # empty ones are left out
    allp = np.concatenate([panels[0][1][k] for k in shown] +
                          [np.array([stations[k].pose[:2] for k in shown])]) / 1000.0
    lo, hi = allp.min(0), allp.max(0)
    if args.range:
        mid = (lo + hi) / 2
        lo, hi = mid - args.range, mid + args.range
    pad = 0.05 * (hi - lo).max() + 0.1
    home = ((lo[0] - pad, hi[0] + pad), (lo[1] - pad, hi[1] + pad))
    arrow = 0.08 * (hi - lo).max() + 0.1
    for ax, (title, worlds, poses, marks) in zip(axes, panels):
        for k in shown:
            st = stations[k]
            col = cmap(k % 10)
            w = worlds[k] / 1000.0
            ax.scatter(w[:, 0], w[:, 1], s=4, color=col, label=f"{st.n}: {st.name}")
            x, y, h = poses[k]
            x, y = x / 1000.0, y / 1000.0
            hr = math.radians(h)
            ax.annotate("", xy=(x + arrow * math.cos(hr), y + arrow * math.sin(hr)),
                        xytext=(x, y), arrowprops=dict(arrowstyle="->", color=col, lw=2))
            ax.plot([x], [y], "o", color=col, mec="k", ms=7)
            ax.annotate(f"{st.n}{marks[k]}", (x, y), xytext=(5, -12),
                        textcoords="offset points", fontsize=9, weight="bold")
        ax.set_title(title, fontsize=10)
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("world X, m")
        ax.format_coord = lambda x, y: f"world x {x:.3f} m   y {y:.3f} m"
    axes[0].set_ylabel("world Y, m")
    axes[0].set_xlim(*home[0])
    axes[0].set_ylim(*home[1])
    handles, labels = axes[0].get_legend_handles_labels()
    ncol = min(4, len(labels))
    nrow = math.ceil(len(labels) / ncol)
    fig.legend(handles, labels, loc="lower center", ncol=ncol, fontsize=8, markerscale=3,
               frameon=False, bbox_to_anchor=(0.5, 0.03))
    note = "wheel: zoom at cursor (both panels)   r: reset   arrow = 0 deg direction of the LiDAR"
    if len(panels) > 1:
        note += "   n? = ICP not trusted, kept at the taped pose"
    fig.text(0.01, 0.005, note, fontsize=8, color="0.35")
    fig.tight_layout(rect=(0, 0.04 + 0.03 * nrow, 1, 1))

    def on_scroll(ev):
        if ev.inaxes is None or ev.xdata is None:
            return
        f = 1.25 ** -ev.step
        ax = ev.inaxes
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        ax.set_xlim(ev.xdata + (x0 - ev.xdata) * f, ev.xdata + (x1 - ev.xdata) * f)
        ax.set_ylim(ev.ydata + (y0 - ev.ydata) * f, ev.ydata + (y1 - ev.ydata) * f)
        fig.canvas.draw_idle()

    def on_key(ev):
        if ev.key in ("r", "h", "home"):
            axes[0].set_xlim(*home[0])
            axes[0].set_ylim(*home[1])
            fig.canvas.draw_idle()

    fig.canvas.mpl_connect("scroll_event", on_scroll)
    fig.canvas.mpl_connect("key_press_event", on_key)
    if args.png:
        os.makedirs(os.path.dirname(os.path.abspath(args.png)), exist_ok=True)
        fig.savefig(args.png, dpi=120)
        print(f"wrote {args.png}")
    if not args.no_plot:
        plt.show()


# --- @stations file --------------------------------------------------------
def read_text(path):
    with open(path, "rb") as f:
        raw = f.read()
    if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
        text = raw.decode("utf-16")              # PowerShell 5 '>' / Out-File
    else:
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError:
            text = raw.decode("mbcs" if os.name == "nt" else "latin-1", errors="replace")
    if "\x00" in text:
        sys.exit(f"{path} mixes text encodings (for example UTF-16 lines added with "
                 f"PowerShell '>>' to a UTF-8 file); save it again as UTF-8")
    return text.replace("﻿", "")            # BOMs, also from appended pieces


def split_line(line, where):
    """Words of one stations-file line. A word that starts with " or ' runs to the
    matching quote; backslashes are kept; # starts a comment only at a word start."""
    out = []
    for m in TOKEN.finditer(line):
        dq, sq, bare = m.groups()
        if bare is None:
            out.append(dq if dq is not None else sq)
            continue
        if bare.startswith("#"):
            break
        if bare[0] in "\"'":
            sys.exit(f"{where}: no closing quote")
        out.append(bare)
    return out


def expand_at_files(argv):
    out = []
    for a in argv:
        if a.startswith("@") and len(a) > 1:
            try:
                text = read_text(a[1:])
            except OSError as e:
                sys.exit(f"cannot read {a[1:]}: {e}")
            for no, line in enumerate(text.splitlines(), 1):
                out += split_line(line, f"{a[1:]} line {no}")
        else:
            out.append(a)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--station", nargs=4, action="append", required=True,
                    metavar=("FILE", "X", "Y", "H"),
                    help="capture file and its pose: X, Y mm, heading deg (repeat per station)")
    ap.add_argument("--ref", type=int, default=1, help="reference station number (default 1)")
    ap.add_argument("--angles", choices=["cw", "ccw"], default="cw",
                    help="cw = LD14P top cover up (default), ccw = mounted upside down")
    ap.add_argument("--skip", type=float, default=1.0,
                    help="ignore the first N s of each capture (default 1)")
    ap.add_argument("--revs", type=int, default=60,
                    help="use N revolutions per station after --skip (default 60 = 10 s; 0 = all)")
    ap.add_argument("--min-range", type=float, default=100.0, help="mm (default 100)")
    ap.add_argument("--max-range", type=float, default=12000.0, help="mm (default 12000)")
    ap.add_argument("--match", type=float, default=200.0,
                    help="a point overlaps when a reference point is this close, mm (default 200)")
    ap.add_argument("--no-plot", action="store_true", help="no window; report only")
    ap.add_argument("--png", help="save the plot to this PNG")
    ap.add_argument("--range", type=float, help="plot half-width in m (default: fit everything)")
    args = ap.parse_args(expand_at_files(sys.argv[1:]))
    if args.revs < 0 or args.skip < 0 or args.match <= 0:
        ap.error("--revs and --skip must be >= 0 and --match > 0")
    if args.range is not None and not args.range > 0:
        ap.error("--range must be > 0")
    if not 0 <= args.min_range < args.max_range:
        ap.error("need 0 <= --min-range < --max-range")

    stations = []
    for n, (path, *nums) in enumerate(args.station, 1):
        try:
            x, y, h = (float(v) for v in nums)
            if not all(map(math.isfinite, (x, y, h))):
                raise ValueError
        except ValueError:
            ap.error(f"--station {path}: X Y H must be numbers, got {' '.join(nums)}")
        if not os.path.isfile(path):
            ap.error(f"--station {path}: file not found (paths are relative to "
                     f"{os.getcwd()})")
        stations.append(Station(n, path, x, y, h))
    if not 1 <= args.ref <= len(stations):
        ap.error(f"--ref {args.ref}: there are {len(stations)} stations")
    ref_k = args.ref - 1

    for st in stations:
        load_outline(st, args)
    if not any(st.nrevs for st in stations):
        sys.exit(f"no capture has a full revolution after --skip {args.skip:g} s "
                 f"(shorter captures, or a smaller --skip)")
    if not len(stations[ref_k].dist):
        ref = stations[ref_k]
        sys.exit(f"the reference station {args.ref} ({ref.name}) has no usable points "
                 f"({ref.why_empty(args)})"
                 + ("; choose another with --ref" if ref.raw else ""))

    sign = -1 if args.angles == "cw" else 1
    rows = compare(stations, ref_k, sign, args.match)
    mirror, mirrored = mirror_check(stations, ref_k, sign, rows, args)
    report(stations, ref_k, rows, args, mirrored)
    if mirror:
        print("\n".join(mirror))

    if args.no_plot and not args.png:
        return
    panels = [("taped poses (SPEC algorithm C, what the FPGA does)",
               [to_world(st, sign) for st in stations], [st.pose for st in stations],
               [""] * len(stations))]
    if len(stations) > 1:
        marks = ["?" if r["problems"] else "" for r in rows]
        panels.append((f"after ICP against station {args.ref} (placement-error estimate)",
                       [r["world"] for r in rows], [r["pose"] for r in rows], marks))
    plot(stations, panels, args)


if __name__ == "__main__":
    main()
