"""Read a top_scan USB serial dump or simulated 64-bit point words."""
import argparse
from pathlib import Path

import numpy as np

from pointcloud import read_mem, unpack_points, write_ply


def capture(port, timeout):
    import serial

    with serial.Serial(port, 230400, timeout=timeout) as device:
        device.reset_input_buffer()
        print("Waiting for scan. Press BTNC after calibration.", flush=True)
        first = device.read(1)
        if not first:
            raise TimeoutError("No point data received")
        device.timeout = 1
        raw = bytearray(first)
        while len(raw) < 32768 * 8:
            chunk = device.read(min(4096, 32768 * 8 - len(raw)))
            if not chunk:
                break
            raw.extend(chunk)
    if len(raw) % 8:
        raise ValueError("Incomplete 64-bit record")
    return np.frombuffer(raw, dtype="<u8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="board USB serial port, e.g. COM5")
    source.add_argument("--hex", type=Path, help="one 64-bit hexadecimal word per line")
    parser.add_argument("--timeout", type=float, default=180, help="seconds to first byte")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    words = capture(args.port, args.timeout) if args.port else read_mem(args.hex)
    xyz, colors, stations = unpack_points(words)
    if not len(words) or np.any(stations != 0):
        raise ValueError("Expected a nonempty station 0 scan, check stream alignment")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    write_ply(args.out, xyz, colors)
    print(f"Wrote {len(words)} points to {args.out}")


if __name__ == "__main__":
    main()
