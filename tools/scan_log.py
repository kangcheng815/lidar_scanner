"""Split a USB recording of the live build into turntable stations.

The FPGA repeats every LiDAR byte and inserts a marker when a capture starts or
ends (rtl/scan/usb_tap.sv). A station that was retried appears more than once;
the last attempt counts, as on the board.

  python tools/scan_log.py captures/room1.bin --revs 3
"""
import argparse
from pathlib import Path

from ld14p_model import HEADER, PKT_LEN, VER_LEN, crc8, parse_stream


def read_log(raw):
    """Return ({plane: [(angle, mm, intensity)]}, info) with whole captured packets."""
    stations, current = {}, None
    info = {"packets": 0, "crc_err": 0, "markers": 0, "retries": 0,
            "clockwise": None, "finished": False, "fault": 0}
    i = 0
    while i < len(raw):
        m = raw[i:i+5]
        if (m[0] == 0xA5 and len(m) == 5 and min(m[1:]) >= 0x80
                and (m[1] ^ m[2] ^ m[3]) & 0x7f == m[4] & 0x7f):
            state, plane = m[1] & 0x7f, (m[2] & 0x7f) << 7 | m[3] & 0x7f
            info["markers"] += 1
            info["fault"] = state & 15
            info["finished"] |= bool(state & 16)
            current = None
            if state & 32:
                info["retries"] += plane in stations
                info["clockwise"] = bool(state & 64)
                current = stations[plane] = []
            i += 5
        elif m[0] == HEADER and len(m) > 1 and m[1] == VER_LEN and i+PKT_LEN <= len(raw):
            packet = raw[i:i+PKT_LEN]
            if crc8(packet[:-1]) != packet[-1]:
                info["crc_err"] += 1
                i += 1
                continue
            info["packets"] += 1
            if current is not None:
                current += [s[:3] for s in parse_stream(packet)[0]]
            i += PKT_LEN
        else:
            i += 1
    return stations, info


def turns(samples, revs):
    """Samples in [first angle, first angle + revs turns), and whether that was reached."""
    swept = 0
    for i, s in enumerate(samples):
        swept += (s[0] - samples[i-1][0]) % 36000 if i else 0
        if swept >= 36000*revs:
            return samples[:i], True
    return samples, False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file", type=Path)
    parser.add_argument("--revs", type=int, default=3)
    cfg = parser.parse_args()
    found, summary = read_log(cfg.file.read_bytes())
    print(summary)
    short = [p for p, s in found.items() if not turns(s, cfg.revs)[1]]
    missing = sorted(set(range(max(found, default=-1)+1)) - set(found))
    print(f"stations {len(found)}, missing {missing}, short of {cfg.revs} turns {short}")
