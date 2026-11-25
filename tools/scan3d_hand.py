"""Hand-turned 3D scan with the LD14P on its side (SPEC section 4, scheme B).

Before the stepper motor and the board exist, the scheme B kinematics can be
checked by turning the LiDAR by hand. The LD14P lies on its side, so its scan
plane is vertical, with the 0 deg end (the motor end, two mounting ears)
pointing horizontally. It sits on something that turns about a fixed vertical
axis: an office chair seat or a lazy susan. At each turn angle alpha the tool
records a few revolutions of the vertical plane; all the planes together are a
3D point cloud.

  record  record from the serial port while you turn by hand between steps
  build   turn a recorded session into a 3D point cloud: PLY, pictures, checks
  fake    write a simulated session of a box room, to try the tool without
          hardware (or to see what a good result looks like)

Geometry of your rig (the symbols of SPEC section 4, scheme B):
  --cover right|left  stand behind the LiDAR, looking toward its 0 deg end:
                      the side its top cover faces
  --height  h: height of the spinning head's centre above the floor, mm
  --forward d: distance from the turning axis to the head centre along the
               0 deg direction, mm (head in front of the axis = positive)
  --side    e: sideways distance from the axis to the scan plane, mm
               (left = positive)
  --turn ccw|cw  which way you turn as alpha grows, seen from above (default
                 ccw, counter-clockwise, like the headings of merge_2d.py)
record stores these in the session file; build can override any of them.

Result: the station frame of SPEC section 4 with +X = the 0 deg direction at
alpha = 0, +Y = its left, +Z = up, origin on the floor below the axis:
  a = r cos(theta)        in-plane horizontal (theta grows clockwise seen
  b = -s r sin(theta)     from the top cover); s = +1 cover right, -1 left
  x = (a + d) cos(alpha) - e sin(alpha)
  y = (a + d) sin(alpha) + e cos(alpha)
  z = b + h

Checks printed by build:
  floor       the horizontal surfaces seen more than 0.8 m from the axis,
              with how many steps see each. The lowest one seen all around
              should be the floor, at z = 0 within 30 mm; otherwise --height is
              off. A floor at about z = 2h means the top cover faces the other
              way. When what the LiDAR stands on hides the floor (lying right on
              a chair seat), neither can be checked: raise the LiDAR on a narrow
              box so it sees the floor around the chair, or look at the
              vertical section (the floor and the furniture must be at the
              bottom).
  front/back  after a full turn every direction is seen twice: by the front
              half of the plane at alpha and by the back half at alpha + 180.
              Each back half is compared in 3D with the front halves of the
              two steps around that direction; they should lie on the same
              walls. The tool fits the --forward and --side that line them up
              best (d within 300 mm of the given one), with an uncertainty from
              refitting with groups of steps left out, and says when they
              differ from yours by more than 15 mm (or 3 times that
              uncertainty). If the halves stay apart even then, the turn angles
              are off or the rig moved. Points within 0.8 m of
              the axis are left out: what turns with the rig (a chair back, you)
              is seen by one half only. With --side not 0 the halves never
              coincide, so the 90 % figure is higher.
A mirror image (turned the other way than --turn) shows only when --side is
not 0: the fit then puts e on the other side (as would a wrong sign of e).
Either way, look at the top view: +Y must be on the left of +X, as in the
room. The vertical section
shows the plane at alpha 0 and, mirrored, the one at 180; they should
coincide.

Recording:
  python scan3d_hand.py record --out captures/hand1 --height 450 --cover right
For each step: turn to the angle shown, let go, press Enter. Type a number to
give the actual angle instead, r to redo the last step, q to finish. Default
steps: 0, 10, ..., 350 deg (--step, --end). Stay still and away from the
LiDAR while it records; let the USB cable hang loose (a full turn winds it
once). Files: captures/hand1.bin (every byte, as ld14p_capture.py saves it)
and captures/hand1.json (the steps: alpha and the byte range recorded there).
The point cloud is built at the end.

  python scan3d_hand.py build captures/hand1.json            again, or with
  python scan3d_hand.py build captures/hand1.json --forward 35   other values
  python scan3d_hand.py fake --out captures/fake3d           simulated session

The PLY is in metres with z up and coloured by height: open it in CloudCompare
or MeshLab, or turn it into the game's point ROM with ply_to_mem.py.
"""

import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np

import merge_2d as M
from ld14p_capture import REPO, Scanner, Session, load_pyplot, pick_port
from ld14p_model import build_packet
from pointcloud import write_ply

FORMAT = "scan3d_hand 1"
SETTLE_S = 0.3        # wait after Enter before recording (the rig stops wobbling)
PAIR_TOL = 0.5        # deg: the section plot mirrors a step this close to 180 deg away
MATCH = 150.0         # mm: front/back residuals above this do not count as a match
FLAT = 0.95           # |normal z| above this = a horizontal surface
FAR = 800.0           # mm: the floor is looked for this far from the axis and beyond
FLOOR_TOL = 30.0      # mm
H_PLAUSIBLE = (50.0, 1500.0)  # mm: head heights a hand-turned rig can have
ALL_ROUND = 0.5       # the floor is seen by at least this share of the steps
FIT_MIN = 50          # wall points needed to estimate --forward
D_SEARCH, D_STEP = 300.0, 20.0  # mm: --forward search around the given value
E_GRID = (-80.0, -40.0, 40.0, 80.0)  # mm: --side changes tried in that search
MED_BAD = 8.0         # mm: front/back residual median above this even after the fit
MAX_REACH = 30.0      # deg: steps farther apart than this are not compared
TRIM_MM = 10.0        # mm: the (d, e) fit uses residuals below max(this, 3 x median)
OFF_MM = 15.0         # mm: fitted d or e this far from the given one (or 3 sigma) is reported
CAP = 50.0            # mm: residual cap in that search; unmatched points cost this
BAND = (200.0, 1800.0)  # mm above the floor: the slice drawn in the top view
GEOM_KEYS = ("cover", "height", "forward", "side", "turn")


# --- geometry --------------------------------------------------------------
def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def plane_ab(st, g):
    """In-plane (a horizontal, b vertical) of one step's outline, mm."""
    s = 1.0 if g["cover"] == "right" else -1.0
    a = st["r"] * np.cos(st["theta"])
    b = -s * st["r"] * np.sin(st["theta"])
    return a, b


def to_3d(st, g):
    """SPEC section 4, scheme B: one step's outline at turn angle alpha -> (N, 3) mm."""
    a, b = plane_ab(st, g)
    al = math.radians(st["alpha"] if g["turn"] == "ccw" else -st["alpha"])
    c, s = math.cos(al), math.sin(al)
    return np.column_stack(((a + g["forward"]) * c - g["side"] * s,
                            (a + g["forward"]) * s + g["side"] * c,
                            b + g["height"]))


def half_profile(st, g, half):
    """Front (half = +1) or back (-1) half of a step's plane as (rho, z) mm,
    rho measured along the half's own direction from the axis; plus the
    sensor position in the same coordinates."""
    a, b = plane_ab(st, g)
    m = a * half > 0
    pts = np.column_stack((half * (a[m] + g["forward"]), b[m] + g["height"]))
    return pts, np.array([half * g["forward"], g["height"]])


# --- session files ---------------------------------------------------------
def session_paths(base):
    return base + ".bin", base + ".json"


def save_doc(path, doc):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)
    os.replace(tmp, path)


def load_session(path):
    if not os.path.exists(path):
        sys.exit(f"{path} not found")
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("format") != FORMAT:
        sys.exit(f"{path}: not a {FORMAT} session file")
    binp = os.path.join(os.path.dirname(os.path.abspath(path)), doc["capture"])
    if not os.path.exists(binp):
        sys.exit(f"{binp} not found: the .bin must stay next to the .json")
    with open(binp, "rb") as f:
        data = f.read()
    return doc, data


def window_revs(chunk):
    """Complete revolutions in a byte window, as lists of (angle, dist, intensity).

    Packets are split where the start angle wraps. The last group is
    unfinished. The first group counts only when it begins with the wrap packet
    (start angle below one packet's step): a Session would drop it, because it
    cannot see a wrap without the packet before it.
    """
    groups, prev = [], None
    for ev in Scanner().feed(chunk):
        if ev[0] != "meas":
            continue
        p = ev[1]
        if prev is None or p["start"] + 18000 < prev:
            groups.append((p, []))
        groups[-1][1].extend(p["pts"])
        prev = p["start"]
    done = groups[:-1]
    if done:
        first = done[0][0]
        if first["start"] >= ((first["end"] - first["start"]) % 36000) * 12 / 11:
            done = done[1:]
    return [pts for _, pts in done]


def load_steps(doc, data, min_range, max_range):
    steps = []
    for k, s in enumerate(doc["steps"]):
        revs = window_revs(data[s["start"]:s["end"]])
        ang, dist, _, dropped = M.outline(revs, min_range, max_range)
        alpha = float(s["alpha"])
        if not math.isfinite(alpha):            # only a hand-edited file can have this
            ang = dist = np.empty(0)
        steps.append(dict(n=k + 1, alpha=alpha if math.isfinite(alpha) else 0.0,
                          theta=np.radians(ang / 100.0), r=dist, nrevs=len(revs),
                          dropped=dropped, bad_alpha=not math.isfinite(alpha),
                          short=s["end"] > len(data), gone=s["start"] >= len(data)))
    return steps


def geometry(doc, args):
    g = dict(doc.get("geometry", {}))
    for k in GEOM_KEYS:
        v = getattr(args, k, None)
        if v is not None:
            g[k] = v
    missing = [k for k in GEOM_KEYS if g.get(k) is None]
    if missing:
        sys.exit("give " + ", ".join("--" + k for k in missing)
                 + " (not stored in the session file)")
    return g


# --- checks ----------------------------------------------------------------
def mm(v):
    return f"{int(round(v))}"


def floor_check(steps, g):
    """Horizontal surfaces seen far around the rig, and what they say about
    --height and --cover. Returns report lines."""
    zs, ks = [], []
    for k, st in enumerate(steps):
        for half in (1, -1):
            pts, origin = half_profile(st, g, half)
            nrm, ok = M.wall_normals(pts, origin)
            z = pts[ok & (np.abs(nrm[:, 1]) > FLAT) & (pts[:, 0] > FAR), 1]
            zs.append(z)
            ks.append(np.full(len(z), k))
    z = np.concatenate(zs) if zs else np.empty(0)
    k = np.concatenate(ks) if ks else np.empty(0, int)
    h = g["height"]
    other = "left" if g["cover"] == "right" else "right"
    unchecked = ("  !! no floor seen all around: --cover and --height not checked. In the "
                 "vertical section the floor, and what stands on it, must be at the bottom")
    if len(z) < 30:
        return ["floor check: no horizontal surface seen farther than "
                f"{FAR / 1000:g} m from the axis", unchecked]
    edges = np.arange(z.min() - 20, z.max() + 40, 20.0)
    cnt, _ = np.histogram(z, edges)
    peaks, c = [], cnt.astype(float)
    while len(peaks) < 4 and c.max() >= max(10, 0.03 * len(z)):
        i = int(c.argmax())
        lo, hi = max(0, i - 3), i + 4
        sel = (z >= edges[lo]) & (z < edges[min(hi, len(edges) - 1)])
        peaks.append((float(np.median(z[sel])), int(sel.sum()), len(np.unique(k[sel]))))
        c[lo:hi] = 0
    peaks.sort()
    out = [f"floor check: horizontal surfaces farther than {FAR / 1000:g} m from the axis at "
           + ", ".join(f"z = {mm(p)} mm ({n} pts, {s} steps)" for p, n, s in peaks)]
    # the floor is the lowest surface below the head seen all around; a table or
    # bed top is seen in fewer steps, and what the rig stands on is not that far
    round_ = [p for p, _, s in peaks if s >= ALL_ROUND * len(steps)]
    below = [p for p in round_ if p < h - 100]
    floor = below[0] if below else None
    at2h = any(abs(p - 2 * h) <= 3 * FLOOR_TOL for p in round_)
    if floor is not None and abs(floor) <= FLOOR_TOL:
        if at2h:
            out.append(f"  -> floor at z = {mm(floor)} mm, but the ceiling is at about twice the "
                       f"height, so an upside-down cloud would look the same: check in the "
                       f"vertical section that what stands on the floor is at the bottom")
        else:
            out.append(f"  -> floor at z = {mm(floor)} mm: --cover {g['cover']} and --height "
                       f"{h:g} look right")
    elif at2h:
        out.append(f"  !! a surface all around at z = 2 x height and no floor at 0: the cloud "
                   f"looks upside down. Is the top cover facing {other}? Try --cover {other}")
    elif floor is not None and H_PLAUSIBLE[0] <= h - floor <= H_PLAUSIBLE[1]:
        out.append(f"  !! the floor seems to be at z = {mm(floor)} mm instead of 0: is "
                   f"--height {h:g} right? (it would be about {mm(h - floor)} mm; if it is, "
                   f"the top cover may face {other} and the floor be hidden)")
    elif floor is not None:
        out.append(f"  !! the lowest surface seen all around is at z = {mm(floor)} mm, far from "
                   f"0: the top cover may face {other} (try --cover {other}), or the floor is "
                   f"hidden and this is something else")
    else:
        out.append(unchecked)
    return out


def slice_lines(p):
    """Points of one half plane (N, 3) with the direction of the line through
    each point and its neighbours in that plane, and whether that is a line."""
    from scipy.spatial import cKDTree
    if len(p) < M.NB_K:
        return None
    tree = cKDTree(p)
    dist, idx = tree.query(p, k=M.NB_K)
    c = p[idx] - p[idx].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", c, c))     # ascending eigenvalues
    ok = (dist[:, -1] <= M.NB_SPAN) & (w[:, 1] <= M.LINE_RATIO * w[:, 2])
    return dict(p=p, t=v[:, :, 2], ok=ok, tree=tree)


def unit(deg):
    return np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.0])


def front_back(steps, g):
    """Each step's back half against the front halves of the two steps whose
    directions bracket it, in 3D. The wall there is the plane through the
    nearest point of the first of them, spanned by its line in that half plane
    and the step to the nearest point of the second. Being in 3D, this works
    with any --side and with steps that are not exactly 180 deg apart, and it
    can fit both d and e: a wrong d shifts the halves along their direction, a
    wrong e sideways."""
    if not steps:
        return ["front/back check: no steps"]
    sg = 1.0 if g["turn"] == "ccw" else -1.0
    wa = np.array([sg * s["alpha"] for s in steps])
    fronts, backs = [], []
    for s in steps:
        xyz = to_3d(s, g)
        a, _ = plane_ab(s, g)
        fronts.append(slice_lines(xyz[a > 0]))
        backs.append(slice_lines(xyz[a < 0]))
    order = np.sort(wa % 360.0)
    gaps = np.diff(np.concatenate([order, [order[0] + 360.0]]))
    # a bracketing step may be this far: slices far apart do not span one wall
    reach = min(1.5 * max(float(np.median(gaps)), 1.0), MAX_REACH)
    fok = np.array([f is not None for f in fronts])

    def bracket(j, e_pos):
        """The two front halves around the back half of step j. A back point at
        range rho sits about 2 atan(e / rho) clockwise of the opposite front half
        when e > 0 (counter-clockwise when e < 0); the pair is chosen so that the
        comparison interpolates between the two instead of extrapolating."""
        diff = np.array([wrap180(x - wa[j] - 180.0) for x in wa])
        idx = np.flatnonzero(fok & (np.abs(diff) <= reach))
        lo = [i for i in idx if (diff[i] < 0 if e_pos else diff[i] <= 0)]
        hi = [i for i in idx if (diff[i] >= 0 if e_pos else diff[i] > 0)]
        if not lo or not hi:
            return None
        i1 = max(lo, key=lambda i: diff[i])
        i2 = min(hi, key=lambda i: diff[i])
        return dict(i1=i1, i2=i2, u1=unit(wa[i1]), u2=unit(wa[i2]),
                    v1=unit(wa[i1] + 90), v2=unit(wa[i2] + 90),
                    ang=math.radians(max(abs(diff[i1]), abs(diff[i2]))))

    cases = []
    for j, bj in enumerate(backs):
        if bj is None:
            continue
        neg, pos = bracket(j, False), bracket(j, True)
        if neg is None and pos is None:
            continue
        # what turns with the rig (its stand, a chair back, you) is seen by one half
        # only: compare points farther than FAR from the axis
        far = np.hypot(bj["p"][:, 0], bj["p"][:, 1]) > FAR
        wall = far & bj["ok"] & (np.abs(bj["t"][:, 2]) > 0.85)    # vertical lines: walls
        cases.append(dict(j=j, b=bj, far=far, wall=wall, uj=unit(wa[j]), vj=unit(wa[j] + 90),
                          br={False: neg or pos, True: pos or neg}))
    if not cases:
        return ["front/back check: needs a full turn (every direction seen by both halves)"]
    every = range(len(cases))

    def pair(c, sd, se):
        """Signed residual, its derivatives in d and e, and validity of each back
        point with d changed by sd and e by se (each half plane moves along its
        own direction u and sideways along its own v)."""
        b = c["br"][g["side"] + se > 0]
        f1, f2 = fronts[b["i1"]], fronts[b["i2"]]
        p = c["b"]["p"] + sd * c["uj"] + se * c["vj"]
        o1 = sd * b["u1"] + se * b["v1"]
        o2 = sd * b["u2"] + se * b["v2"]
        d1, k1 = f1["tree"].query(p - o1)
        _, k2 = f2["tree"].query(p - o2)
        q1 = f1["p"][k1] + o1
        span = f2["p"][k2] + o2 - q1
        n = np.cross(f1["t"][k1], span)
        size = np.linalg.norm(n, axis=1)
        near = (MATCH + np.hypot(p[:, 0], p[:, 1]) * math.sin(b["ang"])
                + 2 * abs(g["side"] + se))
        valid = f1["ok"][k1] & (size > 1e-3 * np.linalg.norm(span, axis=1).clip(1)) & (d1 < near)
        n = n / size.clip(1e-9)[:, None]
        return (np.einsum("ij,ij->i", n, p - q1), n @ (c["uj"] - b["u1"]),
                n @ (c["vj"] - b["v1"]), valid)

    def joined(sd, se, sel=every):
        """Matched far points of the cases in sel: residuals, d and e derivatives."""
        out = [[], [], []]
        for k in sel:
            c = cases[k]
            r, gd, ge, v = pair(c, sd, se)
            m = c["far"] & v & (np.abs(r) < MATCH)
            for lst, x in zip(out, (r, gd, ge)):
                lst.append(x[m])
        return [np.concatenate(x) for x in out]

    r_all = joined(0.0, 0.0)[0]
    n_all = sum(int(c["far"].sum()) for c in cases)
    share = len(r_all) / max(1, n_all)
    lines = [f"front/back check ({len(cases)} of {len(steps)} back halves against the front "
             f"halves around them): overlap {100 * share:.0f} %, residual "
             + (f"median {np.median(np.abs(r_all)):.1f} mm, 90 % "
                f"{np.percentile(np.abs(r_all), 90):.1f} mm" if len(r_all) else "-")]
    far = n_all / max(1, sum(len(c["far"]) for c in cases))
    if far < 0.3:
        lines.append(f"  !! the back halves mostly see things within {FAR / 1000:g} m of the "
                     f"axis: is something close behind the LiDAR (a chair back, you)?")
    if sum(int(c["wall"].sum()) for c in cases) < FIT_MIN:
        return lines + [f"  (too few walls farther than {FAR / 1000:g} m to check --forward "
                        f"and --side)"]

    def cost(sd, se):
        tot = n = 0
        for c in cases:
            r, _, _, v = pair(c, sd, se)
            w = c["wall"] & (np.arange(len(r)) % 3 == 0)     # a third is plenty here
            tot += np.where(v[w], np.minimum(np.abs(r[w]), CAP), CAP).sum()
            n += int(w.sum())
        return tot / max(1, n)

    def fit(sd, se, sel=every):
        """Trimmed least squares, point-to-plane, of (d, e) from a start."""
        fit_e = True
        for _ in range(40):
            r, gd, ge = joined(sd, se, sel)
            if len(r) < FIT_MIN:
                break
            # corners and furniture edges give large residuals that do not move
            # with d or e: keep the points near the typical residual only
            w = (np.abs(r) < max(TRIM_MM, 3 * np.median(np.abs(r)))).astype(float)
            jac = np.column_stack((gd, ge)) if fit_e else gd[:, None]
            a = jac.T @ (w[:, None] * jac)
            ev = np.linalg.eigvalsh(a)
            if fit_e and ev[0] < M.WEAK * ev[-1]:
                fit_e, se = False, 0.0      # the walls here do not pin e: d alone
                continue
            if ev[-1] < 1e-9:
                break
            step = np.clip(-np.linalg.solve(a, jac.T @ (w * r)), -50.0, 50.0)
            sd += step[0]
            if fit_e:
                se += step[1]
            if np.abs(step).max() < 0.2:
                break
        return sd, se, fit_e

    # coarse search, alternating: e among a few values (no change, e = 0, the
    # mirror image -e, wider guesses), d along the grid, and both once more;
    # then the fit
    grid = np.arange(-D_SEARCH, D_SEARCH + 1e-9, D_STEP)
    e0 = g["side"]
    e_try = sorted({0.0, -e0, -2 * e0} | set(E_GRID))
    cd = 0.0
    for _ in range(2):
        ce = min(e_try, key=lambda y: cost(cd, y))
        cd = min(grid, key=lambda x: cost(x, ce))
    if cost(cd, ce) > 0.6 * CAP:
        return lines + [f"  !! the walls seen by the two halves do not line up for any --forward "
                        f"within {D_SEARCH:g} mm of {g['forward']:g} (and a range of --side): did "
                        f"the rig move, or are the turn angles off?"]
    sd, se, fit_e = fit(cd, ce)
    # keep what was given unless something else is clearly better
    cands = [(cost(0.0, 0.0) - 0.2, 0.0, 0.0, True), (cost(cd, ce), cd, ce, True),
             (cost(sd, se), sd, se, fit_e)]
    _, sd, se, fit_e = min(cands, key=lambda x: x[0])
    r = joined(sd, se)[0]
    if not len(r):
        return lines + ["  !! no walls in common between the two halves"]
    med = float(np.median(np.abs(r)))
    # how well the walls pin d and e: refit with blocks of steps left out
    k = min(6, len(cases))
    sig_d = sig_e = 0.0
    if k >= 3:
        est = np.array([fit(sd, se, [i for i in every if i not in set(blk)])[:2]
                        for blk in np.array_split(np.arange(len(cases)), k)])
        sig_d, sig_e = np.sqrt((k - 1) / k * ((est - est.mean(0)) ** 2).sum(0))
    tol_d, tol_e = max(OFF_MM, 3 * sig_d), max(OFF_MM, 3 * sig_e)
    d_best, e_best = g["forward"] + sd, e0 + se
    lines.append(f"  that fit best: --forward {mm(d_best)} +-{sig_d:.0f} mm (given "
                 f"{g['forward']:g}), --side "
                 + (f"{mm(e_best)} +-{sig_e:.0f} mm (given {e0:g})" if fit_e else
                    f"not measurable here (given {e0:g})")
                 + f"; residual median with them {med:.1f} mm")
    other = "cw" if g["turn"] == "ccw" else "ccw"
    if med > MED_BAD:
        lines.append(f"  !! even then the halves are {med:.0f} mm apart (median; a good rig gives "
                     f"1-5 mm): turn angles off, the rig moved, or the room changed?")
    elif fit_e and abs(e_best) >= 15 and abs(e0) >= 15 and (e_best > 0) != (e0 > 0) \
            and abs(se) > tol_e:
        lines.append(f"  !! the fit puts the scan plane on the other side (--side {mm(e_best)}, "
                     f"you gave {e0:g}): either you turned the other way (try --turn {other}) "
                     f"or --side has the wrong sign (left of the 0 deg direction is positive). "
                     f"The top view tells which: +Y must be on the left of +X, as in the room")
    elif abs(sd) > tol_d or (fit_e and abs(se) > tol_e):
        lines.append(f"  !! off by more than {mm(max(tol_d, tol_e))} mm: measure d and e again, "
                     f"or rebuild with --forward {mm(d_best)}"
                     + (f" --side {mm(e_best)}" if fit_e else ""))
        if fit_e and abs(e_best) >= 15 and abs(e0) < 15:
            lines.append(f"     (or, if the scan plane is really {mm(abs(e_best))} mm to the "
                         f"{'right' if e_best > 0 else 'left'} of the axis, you turned the other "
                         f"way: --turn {other})")
    return lines


# --- build -----------------------------------------------------------------
def height_colours(z):
    import matplotlib
    lo, hi = np.percentile(z, [1, 99]) if len(z) else (0.0, 1.0)
    rgb = matplotlib.colormaps["turbo"](np.clip((z - lo) / max(hi - lo, 1.0), 0, 1))[:, :3]
    q = np.rint(rgb * 15).astype(int)
    return (q[:, 0] << 8) | (q[:, 1] << 4) | q[:, 2], rgb, (lo, hi)


def plot(steps, g, xyz, rgb, zr, title, args):
    plt = load_pyplot(args.no_plot)
    fig = plt.figure(figsize=(17, 6.2))
    # top view: a horizontal slice, so floor and ceiling do not cover the walls
    ax = fig.add_subplot(1, 3, 1)
    band = (xyz[:, 2] >= args.band[0]) & (xyz[:, 2] <= args.band[1])
    ax.scatter(xyz[band, 0] / 1000, xyz[band, 1] / 1000, s=2, c=rgb[band])
    ar = 0.12 * max(1.0, np.ptp(xyz[band, :2] / 1000, axis=0).max() if band.any() else 1.0)
    ax.annotate("", xy=(ar, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=2, color="r"))
    ax.annotate("", xy=(0, ar), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=2, color="g"))
    ax.text(ar, 0, " +X (alpha 0)", color="r", fontsize=8, va="center")
    ax.text(0, ar, " +Y (left of +X)", color="g", fontsize=8)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("X, m")
    ax.set_ylabel("Y, m")
    ax.set_title(f"top view, z {args.band[0]:g}..{args.band[1]:g} mm", fontsize=10)
    # vertical section through the axis: the step nearest alpha 0 and, if there
    # is one, the step 180 deg from it, mirrored
    ax = fig.add_subplot(1, 3, 2)
    i = min(range(len(steps)), key=lambda k: abs(wrap180(steps[k]["alpha"])))
    j = [k for k in range(len(steps))
         if abs(wrap180(steps[k]["alpha"] - steps[i]["alpha"] - 180)) <= PAIR_TOL]
    show = ([(j[0], -1, "C3", 9)] if j else []) + [(i, 1, "C0", 2)]   # both stay visible
    for k, sign, col, size in show:
        a, b = plane_ab(steps[k], g)
        ax.scatter(sign * (a + g["forward"]) / 1000, (b + g["height"]) / 1000, s=size, color=col,
                   label=f"step {steps[k]['n']}, alpha {steps[k]['alpha']:g}"
                   + (" (mirrored)" if sign < 0 else ""))
    ax.axhline(0, color="k", lw=0.8)
    ax.plot([0], [g["height"] / 1000], "k^", ms=8)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("along +X, m")
    ax.set_ylabel("Z (height), m")
    ax.set_title("vertical section: floor at the black line", fontsize=10)
    ax.legend(fontsize=8, loc="upper right")
    # 3D
    ax = fig.add_subplot(1, 3, 3, projection="3d")
    sel = np.random.default_rng(0).permutation(len(xyz))[:args.plot_points]
    p = xyz[sel] / 1000
    ax.scatter(p[:, 0], p[:, 1], p[:, 2], s=1, c=rgb[sel])
    ax.set_box_aspect(np.maximum(np.ptp(p, axis=0), 0.1))
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    ax.set_title(f"3D (colour = height {zr[0]:.0f}..{zr[1]:.0f} mm)", fontsize=10)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    if args.png:
        fig.savefig(args.png, dpi=110)
        print(f"wrote {args.png}")
    if not args.no_plot:
        plt.show()


def run_build(args):
    doc, data = load_session(args.session)
    g = geometry(doc, args)
    steps = load_steps(doc, data, args.min_range, args.max_range)
    if not steps:
        sys.exit("the session has no steps")
    al = [s["alpha"] for s in steps]
    print(f"{args.session}: {len(steps)} steps, alpha {min(al):g}..{max(al):g} deg; "
          f"cover {g['cover']}, height {g['height']:g} mm, forward {g['forward']:g} mm, "
          f"side {g['side']:g} mm, turned {'counter-' if g['turn'] == 'ccw' else ''}clockwise")
    for s in steps:
        bad = []
        if s["bad_alpha"]:
            bad.append("alpha is not a number")
        elif s["gone"]:
            bad.append("the capture ends before this step")
        elif s["short"]:
            bad.append("the capture ends inside this step")
        if s["nrevs"] < 3:
            bad.append(f"only {s['nrevs']} full revolutions")
        if len(s["r"]) and s["dropped"] > M.UNSTEADY * (len(s["r"]) + s["dropped"]):
            bad.append(f"{s['dropped']} angle bins changed during the step (rig or someone moved)")
        if not len(s["r"]):
            bad.append("no points")
        if bad:
            print(f"   !! step {s['n']} (alpha {s['alpha']:g}): " + "; ".join(bad))
    seen = {}
    for s in steps:
        if s["bad_alpha"]:
            continue
        key = round(s["alpha"] % 360.0, 1)
        if key in seen:
            print(f"   !! steps {seen[key]} and {s['n']} are both at alpha {s['alpha']:g}")
        seen.setdefault(key, s["n"])
    steps = [s for s in steps if len(s["r"])]
    if not steps:
        sys.exit("no points in any step")
    xyz = np.concatenate([to_3d(s, g) for s in steps])
    print(f"points: {len(xyz)}")
    for line in floor_check(steps, g) + front_back(steps, g):
        print(line)
    print("mirror: the front/back fit sees it only when --side is not 0; always check that "
          "in the top view +Y (green) is on the left of +X (red), as in the room")
    rgb444, rgb, zr = height_colours(xyz[:, 2])
    base = os.path.splitext(args.session)[0]
    ply = args.ply or base + ".ply"
    write_ply(ply, np.rint(xyz).astype(int), rgb444)
    print(f"wrote {ply} ({len(xyz)} points)")
    if args.png is None:
        args.png = base + ".png"
    plot(steps, g, xyz, rgb, zr, f"{os.path.basename(args.session)}: {len(steps)} steps", args)


# --- record ----------------------------------------------------------------
class Reader(threading.Thread):
    """Reads the port, saves every byte and notes where revolutions close."""

    def __init__(self, ser, out):
        super().__init__(daemon=True)
        self.ser, self.out = ser, out
        self.sess = Session()
        self.lock = threading.Lock()
        self.data = bytearray()     # everything so far, to count each step's revolutions
        self.closes = []            # byte count when each revolution had closed
        self.halt = threading.Event()
        self.error = None

    @property
    def nbytes(self):
        return len(self.data)

    def run(self):
        try:
            while not self.halt.is_set():
                data = self.ser.read(max(1, self.ser.in_waiting))
                if not data:
                    continue
                self.out.write(data)
                before = len(self.sess.rev_lens)
                self.sess.feed(data)
                with self.lock:
                    self.data += data
                    self.closes += [self.nbytes] * (len(self.sess.rev_lens) - before)
        except Exception as e:      # reported by the main thread
            self.error = e


def wait_window(rd, revs, timeout):
    """Byte range holding at least `revs` full revolutions (window_revs counts
    revs or revs + 1), starting now; None on timeout."""
    with rd.lock:
        start, k0 = rd.nbytes, len(rd.closes)
    # The first close after start ends a partial revolution, and its wrap packet
    # may have begun before start, so the window cannot see that wrap: wait for
    # revs + 2 closes.
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        with rd.lock:
            if len(rd.closes) >= k0 + revs + 2:
                return start, rd.closes[k0 + revs + 1]
        if rd.error or not rd.is_alive():
            return None
        time.sleep(0.02)
    return None


def run_record(args):
    import serial  # pyserial
    if args.height is None:
        sys.exit("give --height: the head centre's height above the floor, mm")
    base = args.out or os.path.join(REPO, "captures", time.strftime("scan3d_%Y%m%d_%H%M%S"))
    binp, jsp = session_paths(base)
    for p in (binp, jsp):
        if os.path.exists(p) and not args.force:
            sys.exit(f"{p} exists: pick another --out or add --force")
    port = args.port or pick_port()
    try:
        ser = serial.Serial(port, 230400, timeout=0.02)
    except serial.SerialException as e:
        sys.exit(f"cannot open {port}: {e}")
    try:
        ser.set_buffer_size(rx_size=1 << 16)
    except Exception:
        pass
    os.makedirs(os.path.dirname(os.path.abspath(binp)), exist_ok=True)
    out = open(binp, "wb")
    rd = Reader(ser, out)
    rd.start()
    doc = dict(format=FORMAT, capture=os.path.basename(binp),
               geometry={k: getattr(args, k) for k in GEOM_KEYS}, revs=args.revs, steps=[])
    save_doc(jsp, doc)
    print(f"recording to {binp}\nsteps go to {jsp}")
    print("Each step: turn to the angle shown, let go, press Enter. A number = the actual "
          "angle, r = redo the last step, q = finish.\nStay still and away from the LiDAR "
          "while it records; let the USB cable hang loose (a full turn winds it once).")
    timeout = (args.revs + 2) / 6.0 * 2 + 3
    nxt = 0.0
    try:
        while True:
            if rd.error or not rd.is_alive():
                print(f"!! reading the port failed: {rd.error}")
                break
            if nxt <= args.end + 1e-9:
                prompt = f"step {len(doc['steps']) + 1}: turn to {nxt:g} deg, Enter: "
            else:
                prompt = "all steps done: Enter (or q) to finish, a number for one more: "
            try:
                s = input(prompt).strip().lower()
            except EOFError:
                s = "q"
            if s == "q" or (s == "" and nxt > args.end + 1e-9):
                break
            if s == "r":
                if doc["steps"]:
                    last = doc["steps"].pop()
                    nxt = last["alpha"]
                    save_doc(jsp, doc)
                    print(f"   dropped the step at {last['alpha']:g} deg; turn back to it")
                else:
                    print("   nothing to redo yet")
                continue
            try:
                alpha = float(s) if s else nxt
            except ValueError:
                alpha = math.nan
            if not math.isfinite(alpha):
                print("   ? Enter, a number, r or q")
                continue
            time.sleep(SETTLE_S)
            win = wait_window(rd, args.revs, timeout)
            with rd.lock:
                chunk = bytes(rd.data[win[0]:win[1]]) if win else b""
            n = len(window_revs(chunk))
            if not n:
                print("   !! no full revolutions arrived: is the LiDAR spinning and plugged "
                      "in? Step not recorded; try again")
                continue
            doc["steps"].append(dict(alpha=alpha, start=win[0], end=win[1]))
            out.flush()
            save_doc(jsp, doc)
            print(f"   recorded {n} revolutions at {alpha:g} deg")
            nxt = alpha + args.step
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        rd.halt.set()
        rd.join(1.0)
        ser.close()
        out.close()
    save_doc(jsp, doc)
    print(f"{len(doc['steps'])} steps saved in {jsp}")
    if doc["steps"]:
        args.session = jsp
        run_build(args)


# --- fake ------------------------------------------------------------------
ROOM = (np.array([-1700.0, -4000.0, 0.0]), np.array([2500.0, 900.0, 2600.0]))
BOXES = [  # furniture: (low corner, high corner), mm
    (np.array([600.0, -3400.0, 0.0]), np.array([1800.0, -2800.0, 750.0])),     # table
    (np.array([-1700.0, -2000.0, 0.0]), np.array([-1300.0, -800.0, 1800.0])),  # cabinet
]


def raycast(o, v, boxes):
    """Distance from o along unit rows of v to the first surface of the fake room, mm."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / v
        t1, t2 = (ROOM[0] - o) * inv, (ROOM[1] - o) * inv
        t = np.nanmin(np.where(np.isfinite(np.maximum(t1, t2)), np.maximum(t1, t2), np.inf), 1)
        for lo, hi in boxes:
            b1, b2 = (lo - o) * inv, (hi - o) * inv
            near = np.nanmax(np.minimum(b1, b2), 1)
            far = np.nanmin(np.maximum(b1, b2), 1)
            hit = (near <= far) & (near > 0)
            t = np.where(hit & (near < t), near, t)
    return t


def run_fake(args):
    g = {k: getattr(args, k) for k in GEOM_KEYS}
    if g["height"] is None:
        g["height"] = args.height = 500.0
    stand = (np.array([-150.0, -150.0, 0.0]), np.array([150.0, 150.0, g["height"] - 100.0]))
    boxes = BOXES + [stand]                 # what the LiDAR sits on
    rng = np.random.default_rng(args.seed)
    s = 1.0 if g["cover"] == "right" else -1.0
    sgn = 1.0 if g["turn"] == "ccw" else -1.0
    hz, rate, n_pts = 6.0, 4000.0, 12
    dps = 360.0 * hz / rate                 # head degrees per sample
    buf = bytearray()
    state = dict(head=0.0, n=0, prev=None, wraps=0)

    def packet(alpha_deg):
        al = math.radians(sgn * alpha_deg)
        u = np.array([math.cos(al), math.sin(al), 0.0])
        lv = np.array([-math.sin(al), math.cos(al), 0.0])
        xl, zl = u, -s * lv                 # cover right: top cover faces -left
        yl = np.cross(zl, xl)
        o = g["forward"] * u + g["side"] * lv + np.array([0.0, 0.0, g["height"]])
        th = np.radians(state["head"] + dps * np.arange(n_pts))
        v = np.cos(th)[:, None] * xl - np.sin(th)[:, None] * yl
        t = raycast(o, v, boxes) + rng.normal(0.0, args.noise, n_pts)
        d = np.where(t > 12000, 0, np.clip(np.rint(t), 1, 65535)).astype(int)
        d[rng.random(n_pts) < args.dropout] = 0
        start = int(round(state["head"] * 100)) % 36000
        end = int(round((state["head"] + dps * (n_pts - 1)) * 100)) % 36000
        if state["prev"] is not None and start + 18000 < state["prev"]:
            state["wraps"] += 1
        state["prev"] = start
        ts = int(state["n"] * n_pts / rate * 1000) % 30000
        buf.extend(build_packet(int(360 * hz), start, [(int(x), 150) for x in d], end, ts))
        state["head"] = (state["head"] + dps * n_pts) % 360.0
        state["n"] += 1

    per_s = rate / n_pts
    steps, prev = [], 0.0
    alphas = np.arange(0.0, args.end + 1e-9, args.step)
    for alpha in alphas:
        true = alpha + rng.normal(0.0, args.angle_noise)
        for k in range(int(0.6 * per_s)):           # turning by hand
            packet(prev + (true - prev) * k / (0.6 * per_s))
        for _ in range(int(SETTLE_S * per_s)):
            packet(true)
        start, w0 = len(buf), state["wraps"]
        while state["wraps"] < w0 + args.revs + 1:
            packet(true)
        steps.append(dict(alpha=float(alpha), start=start, end=len(buf)))
        for _ in range(int(0.2 * per_s)):
            packet(true)
        prev = true
    binp, jsp = session_paths(args.out)
    os.makedirs(os.path.dirname(os.path.abspath(binp)), exist_ok=True)
    with open(binp, "wb") as f:
        f.write(buf)
    save_doc(jsp, dict(format=FORMAT, capture=os.path.basename(binp), geometry=g,
                       revs=args.revs, steps=steps))
    print(f"wrote {binp} ({len(buf)} bytes) and {jsp} ({len(steps)} steps)")
    print(f"room x {ROOM[0][0]:g}..{ROOM[1][0]:g}, y {ROOM[0][1]:g}..{ROOM[1][1]:g}, "
          f"z 0..{ROOM[1][2]:g} mm, a table and a cabinet")


# --- command line ----------------------------------------------------------
def add_geometry(p, defaults):
    p.add_argument("--cover", choices=["right", "left"], default="right" if defaults else None,
                   help="side the top cover faces, seen from behind the LiDAR (default right)")
    p.add_argument("--height", type=float, help="h: head centre above the floor, mm")
    p.add_argument("--forward", type=float, default=0.0 if defaults else None,
                   help="d: axis to head centre along the 0 deg direction, mm (default 0)")
    p.add_argument("--side", type=float, default=0.0 if defaults else None,
                   help="e: axis to scan plane, sideways, left = positive, mm (default 0)")
    p.add_argument("--turn", choices=["ccw", "cw"], default="ccw" if defaults else None,
                   help="turn direction as alpha grows, seen from above (default ccw)")


def add_output(p):
    p.add_argument("--min-range", type=float, default=120.0, help="mm (default 120)")
    p.add_argument("--max-range", type=float, default=12000.0, help="mm (default 12000)")
    p.add_argument("--ply", help="point cloud file (default: next to the session file)")
    p.add_argument("--png", help="picture file (default: next to the session file)")
    p.add_argument("--no-plot", action="store_true", help="no window")
    p.add_argument("--band", type=float, nargs=2, default=list(BAND), metavar=("LO", "HI"),
                   help="heights drawn in the top view, mm (default 200 1800)")
    p.add_argument("--plot-points", type=int, default=20000,
                   help="points drawn in the 3D view (default 20000)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("record", help="record while turning by hand")
    p.add_argument("--port", help="serial port (default: the only USB serial port)")
    p.add_argument("--out", help="session name without extension "
                                 "(default captures/scan3d_<time>)")
    p.add_argument("--force", action="store_true", help="overwrite an existing session")
    p.add_argument("--step", type=float, default=10.0, help="deg between steps (default 10)")
    p.add_argument("--end", type=float, default=350.0, help="last default angle (default 350)")
    p.add_argument("--revs", type=int, default=8, help="revolutions per step (default 8)")
    add_geometry(p, True)
    add_output(p)
    p = sub.add_parser("build", help="point cloud from a recorded session")
    p.add_argument("session", help="the .json session file")
    add_geometry(p, False)
    add_output(p)
    p = sub.add_parser("fake", help="simulated session of a box room")
    p.add_argument("--out", default=os.path.join(REPO, "captures", "fake3d"))
    p.add_argument("--step", type=float, default=10.0)
    p.add_argument("--end", type=float, default=350.0)
    p.add_argument("--revs", type=int, default=8)
    p.add_argument("--noise", type=float, default=3.0, help="range noise sigma, mm")
    p.add_argument("--dropout", type=float, default=0.05)
    p.add_argument("--angle-noise", type=float, default=0.0,
                   help="hand turning error sigma, deg (default 0)")
    p.add_argument("--seed", type=int, default=1)
    add_geometry(p, True)
    args = ap.parse_args()
    if args.cmd in ("record", "fake"):
        if args.step <= 0 or args.revs < 1 or args.end < 0:
            ap.error("--step > 0, --revs >= 1 and --end >= 0")
    if args.cmd != "fake" and not 0 <= args.min_range < args.max_range:
        ap.error("need 0 <= --min-range < --max-range")
    {"record": run_record, "build": run_build, "fake": run_fake}[args.cmd](args)


if __name__ == "__main__":
    main()
