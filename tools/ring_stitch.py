"""Stitch an OV7670 photo ring (ring_capture.py output) into a 360 deg panorama.

The camera sits on the turntable axis looking out horizontally, so every
photo is the same pinhole camera turned by its yaw: no parallax, and the
panorama is a pure re-projection. Each output pixel (azimuth, elevation) is
looked up in every photo that sees it, and the photos are blended with
weights that fall to 0 at their edges (feathering).

Output, equirectangular, in the ring folder (or --out):
  panorama.png        colour; areas no photo sees are black
  panorama_mask.png   255 where at least one photo sees the scene
  panorama.json       projection: azimuth 0 at the left edge, growing to the
                      right (turning right seen from above), elevation from
                      elev_max at the top row to elev_min at the bottom;
                      plus the camera model used (fov, direction, yaw0, pitch)

Camera model: the --fov angle (default 25 deg) spans the long side of the
photo (320 px). --direction says which way the camera turns as the turntable
position grows: cw or ccw seen from above. "auto" (default) tries both and
keeps the one whose photo overlaps agree best. --fit-fov also searches the fov
around --fov the same way, useful until the lens is calibrated.

Examples:
  python ring_stitch.py captures/ring_20261226_153000
  python ring_stitch.py captures/ring_20261226_153000 --fit-fov --scale 2
"""
import argparse
import json
import math
import os

import numpy as np
from PIL import Image


def load_ring(folder):
    with open(os.path.join(folder, "ring.json")) as f:
        meta = json.load(f)
    shots = sorted(meta["shots"], key=lambda s: s["k"])
    imgs = [np.asarray(Image.open(os.path.join(folder, s["file"])).convert("RGB"),
                       dtype=np.float32) / 255.0 for s in shots]
    return meta, shots, imgs


def focal(fov_deg, long_side):
    return (long_side / 2.0) / math.tan(math.radians(fov_deg) / 2.0)


def sample(img, u, v):
    """Bilinear lookup; returns colour and a validity mask (inside the image)."""
    h, w = img.shape[:2]
    ok = (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
    uc = np.clip(u, 0, w - 1.001)
    vc = np.clip(v, 0, h - 1.001)
    x0 = uc.astype(np.int32)
    y0 = vc.astype(np.int32)
    fx = (uc - x0)[..., None]
    fy = (vc - y0)[..., None]
    c = (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy) +
         img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)
    return c, ok


def project(az, el, yaw, f, w, h, pitch):
    """Panorama directions -> pixel coordinates in a photo taken at yaw (radians)."""
    a = az - yaw
    x = np.cos(el) * np.sin(a)          # camera: x right, y down, z forward
    y = -np.sin(el)
    z = np.cos(el) * np.cos(a)
    if pitch:                            # camera tilted up by pitch
        cp, sp = math.cos(pitch), math.sin(pitch)
        y, z = y * cp + z * sp, -y * sp + z * cp
    front = z > 1e-6
    zs = np.where(front, z, 1.0)
    u = (w - 1) / 2.0 + f * x / zs
    v = (h - 1) / 2.0 + f * y / zs
    return u, v, front


def feather(u, v, w, h, margin):
    d = np.minimum(np.minimum(u, w - 1 - u), np.minimum(v, h - 1 - v))
    return np.clip(d / margin, 0.0, 1.0) ** 2


class Params:
    def __init__(self, fov, sign, yaw0, pitch):
        self.fov, self.sign, self.yaw0, self.pitch = fov, sign, yaw0, pitch

    def yaw(self, shot):
        return math.radians(self.yaw0 + self.sign * shot["yaw_deg"])


def grid(width, el_min, el_max):
    deg = 360.0 / width
    height = max(2, int(round((el_max - el_min) / deg)))
    az = np.radians((np.arange(width) + 0.5) * deg)
    el = np.radians(el_max - (np.arange(height) + 0.5) * (el_max - el_min) / height)
    return np.meshgrid(az, el)


def overlap_error(shots, imgs, p, width, el_span):
    """Mean colour difference where neighbouring photos overlap (lower = better)."""
    az, el = grid(width, -el_span, el_span)
    h, w = imgs[0].shape[:2]
    f = focal(p.fov, max(w, h))
    pitch = math.radians(p.pitch)
    samples = []
    for s, img in zip(shots, imgs):
        u, v, front = project(az, el, p.yaw(s), f, w, h, pitch)
        c, ok = sample(img, u, v)
        samples.append((c, ok & front))
    err, n = 0.0, 0
    for i in range(len(samples)):
        c0, m0 = samples[i]
        c1, m1 = samples[(i + 1) % len(samples)]
        both = m0 & m1
        k = int(both.sum())
        if k:
            err += float(np.abs(c0[both] - c1[both]).sum())
            n += k * 3
    return err / n if n else float("inf"), n


def render(shots, imgs, p, width, el_min, el_max, margin):
    az, el = grid(width, el_min, el_max)
    h, w = imgs[0].shape[:2]
    f = focal(p.fov, max(w, h))
    pitch = math.radians(p.pitch)
    acc = np.zeros(az.shape + (3,), np.float32)
    wsum = np.zeros(az.shape, np.float32)
    for s, img in zip(shots, imgs):
        u, v, front = project(az, el, p.yaw(s), f, w, h, pitch)
        c, ok = sample(img, u, v)
        wt = np.where(ok & front, feather(u, v, w, h, margin), 0.0).astype(np.float32)
        wt = np.maximum(wt, (ok & front) * 1e-4)   # photo edge still counts if nothing else
        acc += c * wt[..., None]
        wsum += wt
    seen = wsum > 0
    out = np.where(seen[..., None], acc / np.maximum(wsum, 1e-9)[..., None], 0.0)
    return (np.clip(out, 0, 1) * 255 + 0.5).astype(np.uint8), seen


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ring", help="folder with ring.json and shot_NN.png")
    ap.add_argument("--out", help="output folder (default: the ring folder)")
    ap.add_argument("--fov", type=float, default=25.0, help="fov across the long side, deg")
    ap.add_argument("--fit-fov", action="store_true", help="search fov +-4 deg around --fov")
    ap.add_argument("--direction", choices=("auto", "cw", "ccw"), default="auto",
                    help="camera turn direction as position grows, seen from above")
    ap.add_argument("--yaw0", type=float, default=0.0, help="azimuth of photo 0, deg")
    ap.add_argument("--pitch", type=float, default=0.0, help="camera tilt up, deg")
    ap.add_argument("--scale", type=float, default=1.0,
                    help="output resolution relative to the photos' own (default 1)")
    ap.add_argument("--margin", type=float, default=30.0, help="feather width, px")
    a = ap.parse_args()

    meta, shots, imgs = load_ring(a.ring)
    if not shots:
        raise SystemExit("ring.json lists no photos")
    h, w = imgs[0].shape[:2]
    print(f"{len(shots)} photos of {w} x {h} (N = {meta['n']}, SPR = {meta['spr']})")
    if len(shots) < meta["n"]:
        print(f"  warning: {meta['n'] - len(shots)} photo(s) missing, the panorama has gaps")

    # fitting runs at about 0.25 deg per pixel
    fit_w = 1440
    el_span = min(a.fov, 30.0) * 0.45
    signs = {"cw": [1.0], "ccw": [-1.0], "auto": [1.0, -1.0]}[a.direction]
    fovs = [a.fov] if not a.fit_fov else list(np.arange(a.fov - 4, a.fov + 4.01, 0.5))
    best = None
    for sign in signs:
        for fov in fovs:
            p = Params(fov, sign, a.yaw0, a.pitch)
            e, n = overlap_error(shots, imgs, p, fit_w, el_span)
            if len(signs) > 1 or len(fovs) > 1:
                print(f"  {'cw ' if sign > 0 else 'ccw'} fov {fov:5.2f}: overlap error {e:.4f} ({n // 3} px)")
            if best is None or e < best[0]:
                best = (e, p)
    e, p = best
    if a.fit_fov and fovs[-1] != fovs[0] and p.fov in (fovs[0], fovs[-1]):
        print("  warning: best fov is at the edge of the search range")
    print(f"using direction {'cw' if p.sign > 0 else 'ccw'}, fov {p.fov:.2f} deg, "
          f"overlap error {e:.4f}")

    f = focal(p.fov, max(w, h))
    width = int(round(a.scale * 360.0 / math.degrees(math.atan(1.0 / f))))
    half_v = math.degrees(math.atan((h - 1) / 2.0 / f))
    half_h = math.degrees(math.atan((w - 1) / 2.0 / f))
    el_max = half_v + a.pitch + 0.5
    el_min = -half_v + a.pitch - 0.5
    img, seen = render(shots, imgs, p, width, el_min, el_max, a.margin)
    out = a.out or a.ring
    os.makedirs(out, exist_ok=True)
    Image.fromarray(img).save(os.path.join(out, "panorama.png"))
    Image.fromarray((seen * 255).astype(np.uint8)).save(os.path.join(out, "panorama_mask.png"))
    info = {
        "width": img.shape[1], "height": img.shape[0],
        "azimuth_left_deg": 0.0, "deg_per_px": 360.0 / img.shape[1],
        "elev_max_deg": el_max, "elev_min_deg": el_min,
        "fov_long_deg": p.fov, "focal_px": f, "direction": "cw" if p.sign > 0 else "ccw",
        "yaw0_deg": p.yaw0, "pitch_deg": p.pitch, "photo_size": [w, h],
        "photo_fov_deg": [2 * half_h, 2 * half_v],
        "coverage_azimuth": float(seen.any(axis=0).mean()),
        "overlap_error": e,
    }
    with open(os.path.join(out, "panorama.json"), "w") as fh:
        json.dump(info, fh, indent=1)
    print(f"panorama {img.shape[1]} x {img.shape[0]}, elevation {el_min:+.1f}..{el_max:+.1f} deg, "
          f"azimuth coverage {100 * info['coverage_azimuth']:.1f}% -> {out}")


if __name__ == "__main__":
    main()
