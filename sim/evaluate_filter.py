"""Reproducible range-filter benchmark. Synthetic errors are assumptions."""
import math
from collections import defaultdict

import numpy as np

from check_live import ROOT, one_way, parse_stream, render, rgb444_to_rgb8, shaded_cloud, write_png
from preview_live import cast_detail, q14
from range_model import process_plane
from scene_model import project


def draw(name, cloud):
    limit = 131071
    keep = (np.arange(1, limit+1)*len(cloud)+limit-1)//limit - 1
    pts = np.array(cloud)[keep]
    w = shaded_cloud(pts[:, :3], pts[:, 3])
    fb, *_ = render(w, [], (0, 0, 1300), (0, 16384, q14(-3), q14(13)),
                    world_points=True, angular_splats=True, ceil_bg=0x234, floor_bg=0x234)
    out = ROOT / "sim/out/filter"
    out.mkdir(parents=True, exist_ok=True)
    write_png(out / (name+".png"), rgb444_to_rgb8(fb.reshape(240, 320)))


def synthetic():
    rng = np.random.default_rng(7670)
    out = ROOT / "sim/out/filter"
    out.mkdir(parents=True, exist_ok=True)
    stream = []
    before, after, errors = [], [], []
    dropped, spikes, hits, strips, lost = 0, 0, 0, 0, 0
    history = {}
    for target, c, s in one_way():
        axis = math.tau*target/4096 + math.pi/2
        jitter = math.radians(rng.normal(0, .1))
        phase = rng.integers(0, 36000)
        plane, truth = [], {}
        for j in range(667):
            angle = int((round(36000*j/667) + phase) % 36000)
            beam = (angle+27000) % 36000
            r, intensity = cast_detail(beam, axis+jitter)
            noisy = r + round(rng.normal(0, 12))
            spike = rng.random() < .005
            if spike:
                noisy += int(rng.choice([-450, 450]))
                intensity = 70
            plane.append((angle, noisy, intensity))
            truth[angle] = (r, spike)
            before.append((*project(beam, noisy, -s, c), intensity >> 4))
        output, history = process_plane(plane, history)
        radii = {a: v for a, v, _ in output}
        for angle, measured, strength in plane:
            # (angle, input range, intensity, expected range or zero for a drop)
            stream.append(f"{angle:04x}{measured:04x}{strength:02x}{radii.get(angle,0):04x}")
            r, spike = truth[angle]
            spikes += spike
            # The 40-intensity strips are a deliberate thin-feature stress case.
            strips += strength == 40
            if angle not in radii:
                dropped += 1
                hits += spike
                lost += strength == 40
                continue
            value = radii[angle]
            if not spike:
                errors.append((measured-r, value-r))
            beam = (angle+27000) % 36000
            after.append((*project(beam, value, -s, c), strength >> 4))
    (out / "filter.hex").write_text("\n".join(stream)+"\n", encoding="ascii")
    rms = np.sqrt(np.mean(np.square(errors), axis=0))
    print("Synthetic returns:", len(before), "->", len(after))
    print("Non-spike paired range RMSE (mm):", rms)
    print("Dropped / injected:", hits, "/", spikes, "other drops:", dropped-hits)
    print("Thin-strip non-spike drops:", lost, "/", strips)
    assert rms[1] < rms[0] and hits > spikes//2 and lost < strips*.01
    draw("before", before)
    draw("after", after)


def recording():
    # Static single-position recording, no ground truth or motor data.
    samples, stats = parse_stream((ROOT/"sim/data/ld14p_real.bin").read_bytes())
    assert stats["crc_err"] == stats["range_err"] == 0
    scans, plane = [], []
    prev = None
    for a, r, strength, _ in samples:
        if prev is not None and a < prev:
            scans.append(plane)
            plane = []
        prev = a
        if r >= 200:
            plane.append((a, r, strength))
    history, by_bin = {}, defaultdict(list)
    count = dropped = 0
    for plane in scans[1:]:  # omit incomplete first and last revolutions
        clean, history = process_plane(plane, history)
        count += len(plane)
        dropped += len(plane)-len(clean)
        orig = {a:r for a,r,_ in plane}
        for a, r, _ in clean:
            by_bin[a//50].append((orig[a],r))
    spreads = [np.std(v, axis=0) for v in by_bin.values() if len(v) >= 20]
    print("Recorded planes, returns, drops, paired bins:", len(scans)-1, count, dropped, len(spreads))
    print("Median within-bin standard deviation (mm):", np.median(spreads, axis=0))


if __name__ == "__main__":
    recording()
    synthetic()
