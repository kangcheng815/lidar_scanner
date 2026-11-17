"""LD14P protocol reference model (bit-exact with rtl/ld14p_parser.v).

Packet layout (47 bytes, little-endian multi-byte fields):
  0      header      0x54
  1      ver_len     0x2C  (12 points)
  2..3   speed       deg/s
  4..5   start_angle 0.01 deg
  6..41  12 x { dist_lo, dist_hi (mm), intensity }
  42..43 end_angle   0.01 deg
  44..45 timestamp   ms
  46     crc8 over bytes 0..45 (poly 0x4D, init 0, MSB first, no reflection)

Per-point angle (integer, matches the RTL exactly):
  diff    = (end - start) mod 36000
  angle_i = (start + floor(diff * i / 11)) mod 36000,  i = 0..11

A packet with a good CRC but start or end angle >= 36000 is dropped and
counted as a range error (the device should never send one).

Usage as a library: build_packet(), parse_stream(), crc8().
Usage as a script:  python ld14p_model.py <capture.bin>   (dumps parsed points)
"""

import struct
import sys

HEADER = 0x54
VER_LEN = 0x2C
PKT_LEN = 47
N_POINTS = 12
POLY = 0x4D


def _make_table():
    table = []
    for b in range(256):
        c = b
        for _ in range(8):
            c = ((c << 1) ^ POLY) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


CRC_TABLE = _make_table()


def crc8(data):
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xFF]
    return c


def build_packet(speed, start_angle, points, end_angle, timestamp, corrupt_crc=False):
    """points: list of 12 (dist_mm, intensity). Angles in 0.01 deg."""
    assert len(points) == N_POINTS
    body = bytearray([HEADER, VER_LEN])
    body += struct.pack("<HH", speed & 0xFFFF, start_angle & 0xFFFF)
    for dist, inten in points:
        body += struct.pack("<HB", dist & 0xFFFF, inten & 0xFF)
    body += struct.pack("<HH", end_angle & 0xFFFF, timestamp & 0xFFFF)
    c = crc8(body)
    if corrupt_crc:
        c ^= 0x01
    body.append(c)
    assert len(body) == PKT_LEN
    return bytes(body)


def point_angles(start, end):
    diff = (end - start) % 36000
    return [(start + (diff * i) // 11) % 36000 for i in range(N_POINTS)]


def parse_stream(data):
    """Byte-stream parser with the same resync rules as the RTL.

    Returns (points, stats) where points is a list of
    (angle, dist, intensity, last_in_packet) and stats counts good/bad packets.
    """
    points = []
    stats = {"good": 0, "crc_err": 0, "range_err": 0}
    state = "HDR"
    buf = bytearray()
    for b in data:
        if state == "HDR":
            if b == HEADER:
                buf = bytearray([b])
                state = "VER"
        elif state == "VER":
            if b == VER_LEN:
                buf.append(b)
                state = "BODY"
            elif b == HEADER:
                buf = bytearray([b])  # 0x54 0x54: second one may be the real header
            else:
                state = "HDR"
        else:  # BODY
            buf.append(b)
            if len(buf) == PKT_LEN:
                state = "HDR"
                if crc8(buf[:46]) != buf[46]:
                    stats["crc_err"] += 1
                    continue
                start, = struct.unpack_from("<H", buf, 4)
                end, = struct.unpack_from("<H", buf, 42)
                if start >= 36000 or end >= 36000:
                    stats["range_err"] += 1
                    continue
                stats["good"] += 1
                angles = point_angles(start, end)
                for i in range(N_POINTS):
                    dist, inten = struct.unpack_from("<HB", buf, 6 + 3 * i)
                    points.append((angles[i], dist, inten, i == N_POINTS - 1))
    return points, stats


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    with open(sys.argv[1], "rb") as f:
        pts, st = parse_stream(f.read())
    for a, d, it, _ in pts:
        print(f"{a / 100:7.2f} deg  {d:5d} mm  int {it:3d}")
    print(f"good packets: {st['good']}  crc errors: {st['crc_err']}  "
          f"range errors: {st['range_err']}", file=sys.stderr)
