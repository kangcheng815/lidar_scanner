"""Generate simulation vectors for the milestone-1 testbenches.

  python gen_vectors.py                       synthetic stream (edge cases)
  python gen_vectors.py --capture FILE        a real LD14P capture, e.g.
                                              data/ld14p_real.bin

Writes into sim/vectors/:
  stream.hex      one byte per line (for $readmemh), the full test stream
  stream_len.txt  number of bytes in stream.hex
  expected.hex    one line per expected output point: AAAA DDDD II L
                  (angle, dist, intensity, last flag), all hex
  expected_len.txt number of expected points
  summary.txt     expected good / crc-error / range-error packet counts
  uart_prefix.txt bytes sent by the UART testbench and points they yield
  top_m1.txt      for tb_top_m1: "bytes readings good crc-errors range-errors"
                  on the first line, then every 0 deg reading in mm, in order

data/ld14p_real.bin is bytes 4208393..4368392 of a recording made on
2026-11-22 (captures/ld14p_20261122_195535.bin; LD14P -> CH9102 USB-UART ->
tools/ld14p_capture.py, 230400 baud, 6 Hz). It starts in the middle of a
packet, holds 3402 measurement packets (about 61 revolutions, 40824 points)
and 10 health packets (0x54 0x1F, which the parser must skip). In its first
14000 bytes the first point near 0 deg has distance 0 (no return) in every
revolution, and in one revolution every point near 0 deg does.
"""

import argparse
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from ld14p_model import build_packet, parse_stream  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "vectors")
MAXB = 1 << 18             # stream size limit of the testbenches
MAXP = 1 << 17             # expected-point limit of the testbenches
MAXF = 4096                # 0 deg reading limit of tb_top_m1


def rand_points(rng):
    return [(rng.randrange(0, 65536), rng.randrange(0, 256)) for _ in range(12)]


def synthetic():
    rng = random.Random(1234)
    s = bytearray()

    # 1. leading garbage, including stray header bytes
    s += bytes([0x00, 0xFF, 0x54, 0x00, 0x2C, 0x13])

    # 2. normal packets, no wrap
    s += build_packet(2160, 1000, rand_points(rng), 1800, 100)
    s += build_packet(2160, 1800, rand_points(rng), 2600, 105)

    # 3. packet whose angle range wraps past 360 deg
    s += build_packet(2160, 35500, rand_points(rng), 300, 110)

    # 4. bad CRC: must be dropped
    s += build_packet(2160, 5000, rand_points(rng), 5800, 115, corrupt_crc=True)

    # 5. "0x54 0x54 0x2C" resync: the second 0x54 starts the real packet
    s += bytes([0x54])
    s += build_packet(2160, 6000, rand_points(rng), 6800, 120)

    # 6. truncated packet followed by a valid one (truncated one gets a CRC error
    #    or is swallowed; the model decides which, the RTL must agree)
    s += build_packet(2160, 7000, rand_points(rng), 7800, 125)[:20]
    s += build_packet(2160, 8000, rand_points(rng), 8800, 130)

    # 7. edge values: start == end, end just below start (near-full-circle diff),
    #    max distances / intensities, angle 0 and 35999
    s += build_packet(0, 0, [(0xFFFF, 0xFF)] * 12, 0, 0xFFFF)
    s += build_packet(65535, 35999, [(0, 0)] * 12, 35998, 0)
    s += build_packet(2160, 0, rand_points(rng), 35999, 1)

    # 7b. good CRC but angle out of range: must be dropped as a range error
    s += build_packet(2160, 36500, rand_points(rng), 900, 2)
    s += build_packet(2160, 900, rand_points(rng), 40000, 3)

    # 8. a long run of random valid packets with random gaps of garbage
    ang = 9000
    for k in range(60):
        step = rng.randrange(700, 900)
        s += build_packet(2160, ang, rand_points(rng), ang + step, 200 + k)
        ang = (ang + step + rng.randrange(0, 80)) % 36000
        if rng.random() < 0.3:
            s += bytes(rng.randrange(0, 256) for _ in range(rng.randrange(1, 10)))

    # 9. edges of the top_m1 0 deg window (99 / 35900 in, 100 / 35899 out) and
    #    of its re-arm band (9000..26999). Each packet puts all 12 points on
    #    one angle. Readings expected: 2222, 4444, 6666, 8888, 1234.
    def at(angle, dist):
        return build_packet(2160, angle, [(dist, 100)] * 12, angle, 400)
    s += at(18000, 1000)    # re-arm
    s += at(35899, 1111)    # just outside the window: no reading
    s += at(35900, 2222)    # first angle inside: reading
    s += at(18000, 1000)    # re-arm
    s += at(100, 3333)      # just outside: no reading
    s += at(99, 4444)       # last angle inside: reading
    s += at(8999, 1000)     # just below the re-arm band
    s += at(35950, 5555)    # not re-armed: no reading
    s += at(9000, 1000)     # first angle of the band: re-arm
    s += at(35950, 6666)    # reading
    s += at(27000, 1000)    # just above the band
    s += at(50, 7777)       # not re-armed: no reading
    s += at(26999, 1000)    # last angle of the band: re-arm
    s += at(50, 8888)       # reading
    s += at(18000, 1000)    # re-arm
    s += at(0, 0)           # no return near 0 deg: no reading
    s += build_packet(2160, 10, [(0, 0)] * 6 + [(1234, 100)] * 6, 10, 401)  # 0s, then 1234
    return bytes(s)


def top_m1_front(points):
    """Model of the 0 deg reading in rtl/top_m1.v.

    The first point with a non-zero distance (0 = no return) within +-1 deg of
    0 deg is captured once per revolution; the capture is re-armed by any
    point between 90 and 270 deg. Returns the captured distances in order.
    """
    out, captured = [], False
    for angle, dist, _, _ in points:
        if angle < 100 or angle >= 35900:
            if not captured and dist != 0:
                out.append(dist)
                captured = True
        elif 9000 <= angle < 27000:
            captured = False
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--capture", help="raw LD14P byte stream instead of the synthetic one")
    ap.add_argument("--uart-prefix", type=int, default=400,
                    help="bytes sent bit by bit in tb_uart_parser (default 400)")
    ap.add_argument("--top-prefix", type=int, default=0,
                    help="bytes sent bit by bit in tb_top_m1 (default: the whole stream)")
    args = ap.parse_args()

    if args.capture:
        with open(args.capture, "rb") as f:
            s = f.read()
        label = os.path.basename(args.capture)
    else:
        s = synthetic()
        label = "synthetic"
    top_prefix = args.top_prefix or len(s)
    for name, n in (("--uart-prefix", args.uart_prefix), ("--top-prefix", top_prefix)):
        if not 0 < n <= len(s):
            sys.exit(f"{name} {n}: the stream has {len(s)} bytes")

    pts, stats = parse_stream(s)
    if len(s) > MAXB or len(pts) > MAXP:
        sys.exit(f"{label}: {len(s)} bytes / {len(pts)} points exceed the testbench "
                 f"limits ({MAXB} / {MAXP}); use a shorter stream")
    prefix_pts, _ = parse_stream(s[:args.uart_prefix])
    top_pts, top_stats = parse_stream(s[:top_prefix])
    front = top_m1_front(top_pts)
    if not prefix_pts or not front or len(front) > MAXF:
        sys.exit(f"{label}: the UART prefix gives {len(prefix_pts)} points and the top_m1 "
                 f"prefix {len(front)} readings; need at least 1 (top_m1: at most {MAXF})")

    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "uart_prefix.txt"), "w") as f:
        f.write(f"{args.uart_prefix} {len(prefix_pts)}\n")
    with open(os.path.join(OUT, "stream.hex"), "w") as f:
        for b in s:
            f.write(f"{b:02X}\n")
    with open(os.path.join(OUT, "stream_len.txt"), "w") as f:
        f.write(f"{len(s)}\n")
    with open(os.path.join(OUT, "expected.hex"), "w") as f:
        for a, d, it, last in pts:
            f.write(f"{a:04X} {d:04X} {it:02X} {int(last)}\n")
    with open(os.path.join(OUT, "expected_len.txt"), "w") as f:
        f.write(f"{len(pts)}\n")
    with open(os.path.join(OUT, "summary.txt"), "w") as f:
        f.write(f"{stats['good']} {stats['crc_err']} {stats['range_err']}\n")
    with open(os.path.join(OUT, "top_m1.txt"), "w") as f:
        f.write(f"{top_prefix} {len(front)} {top_stats['good']} "
                f"{top_stats['crc_err']} {top_stats['range_err']}\n")
        for d in front:
            f.write(f"{d}\n")
    print(f"{label}: {len(s)} bytes, {len(pts)} points, "
          f"{stats['good']} good packets, {stats['crc_err']} crc errors, "
          f"{stats['range_err']} range errors; uart prefix {args.uart_prefix} bytes "
          f"-> {len(prefix_pts)} points; top_m1 prefix {top_prefix} bytes -> "
          f"{len(front)} front readings")


if __name__ == "__main__":
    main()
