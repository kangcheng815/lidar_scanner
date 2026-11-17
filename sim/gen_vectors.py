"""Generate simulation vectors for the LD14P parser testbenches.

Writes into sim/vectors/:
  stream.hex    one byte per line (for $readmemh), the full test stream
  stream_len.txt number of bytes in stream.hex
  expected.hex  one line per expected output point: AAAA DDDD II L
                (angle, dist, intensity, last flag), all hex
  expected_len.txt number of expected points
  summary.txt   expected good / crc-error / range-error packet counts
  uart_prefix.txt bytes sent by the UART testbench and points they yield
"""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from ld14p_model import build_packet, parse_stream  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "vectors")
UART_PREFIX = 400  # bytes sent bit-by-bit in tb_uart_parser


def rand_points(rng):
    return [(rng.randrange(0, 65536), rng.randrange(0, 256)) for _ in range(12)]


def main():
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

    pts, stats = parse_stream(s)
    # prefix used by the slower bit-level UART testbench
    prefix_pts, _ = parse_stream(s[:UART_PREFIX])

    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "uart_prefix.txt"), "w") as f:
        f.write(f"{UART_PREFIX} {len(prefix_pts)}\n")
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
    print(f"{len(s)} bytes, {len(pts)} points, "
          f"{stats['good']} good packets, {stats['crc_err']} crc errors, "
          f"{stats['range_err']} range errors; uart prefix {UART_PREFIX} bytes "
          f"-> {len(prefix_pts)} points")


if __name__ == "__main__":
    main()
