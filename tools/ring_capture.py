"""Receive OV7670 photo rings from the FPGA (rtl/camera/top_ring.sv).

The Nexys A7 sends each photo over its USB-UART (the PROG/UART micro-USB port,
921600 baud 8N1) as one packet: a 24-byte "CRNG" header, 320 x 240 RGB565
pixels in sensor order (high byte first) and a CRC-32. This script finds the
packets, checks the CRC, and writes for every ring

    <out>/ring_<time>/shot_00.png ... shot_NN.png   (rotated to portrait)
    <out>/ring_<time>/ring.json                     (header fields + yaw per photo)

ring.json is what ring_stitch.py reads. yaw_deg = pos * 360 / SPR is the
turntable angle, growing in the motor's forward direction.

--rotate turns the sensor image into the mounted orientation: the camera is
mounted in portrait, so either cw or ccw is right (whichever puts the sky
up); check it on the first ring. --raw also keeps every received byte, so a
session can be replayed with --file.

Examples:
  python ring_capture.py --list
  python ring_capture.py                         auto-pick the port, wait for rings
  python ring_capture.py --port COM5 --rotate ccw
  python ring_capture.py --file captures/ring.bin  replay a --raw dump
"""
import argparse
import datetime
import json
import os
import struct
import sys
import time
import zlib

import numpy as np
from PIL import Image

MAGIC = b"CRNG"
HDR = struct.Struct("<4sBBBBHHHHHBBBHB")      # 24 bytes, see top_ring.sv
assert HDR.size == 24
FIELDS = ("magic", "version", "k", "n", "flags", "pos", "target", "spr", "width",
          "height", "bad_frames", "timeouts", "ring", "settle_ms", "reserved")


def rgb565_to_rgb(raw, width, height):
    """Big-endian RGB565 bytes -> height x width x 3 uint8."""
    p = np.frombuffer(raw, dtype=">u2").reshape(height, width).astype(np.uint32)
    r = (p >> 11) & 0x1F
    g = (p >> 5) & 0x3F
    b = p & 0x1F
    # replicate the top bits into the bottom so full scale maps to 255
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)],
                    axis=-1).astype(np.uint8)


def orient(img, rotate):
    if rotate == "cw":
        return np.rot90(img, k=-1)
    if rotate == "ccw":
        return np.rot90(img, k=1)
    if rotate == "180":
        return np.rot90(img, k=2)
    return img


class PacketReader:
    """Pulls CRNG packets out of a byte stream; resyncs on the magic word."""

    def __init__(self):
        self.buf = bytearray()
        self.skipped = 0
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                keep = len(MAGIC) - 1        # the magic may be split across reads
                self.skipped += max(0, len(self.buf) - keep)
                del self.buf[:max(0, len(self.buf) - keep)]
                return out
            if i:
                self.skipped += i
                del self.buf[:i]
            if len(self.buf) < HDR.size:
                return out
            h = dict(zip(FIELDS, HDR.unpack_from(self.buf)))
            if h["version"] != 1 or not (0 < h["width"] <= 640 and 0 < h["height"] <= 480):
                self.skipped += 1                # "CRNG" inside pixel data, not a header
                del self.buf[:1]
                continue
            total = HDR.size + 2 * h["width"] * h["height"] + 4
            if len(self.buf) < total:
                return out
            pkt = bytes(self.buf[:total])
            crc = struct.unpack_from("<I", pkt, total - 4)[0]
            if zlib.crc32(pkt[:total - 4]) != crc:
                self.crc_errors += 1
                print(f"  photo {h['k']}: CRC error, dropped")
                del self.buf[:1]                 # look for the next header inside it
                continue
            h["pixels"] = pkt[HDR.size:total - 4]
            out.append(h)
            del self.buf[:total]


class RingWriter:
    def __init__(self, out_dir, rotate):
        self.out_dir = out_dir
        self.rotate = rotate
        self.dir = None
        self.meta = None
        self.key = None

    def add(self, h):
        key = (h["ring"], h["n"])
        if self.dir is None or key != self.key or h["k"] == 0:
            self.finish()
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.dir = os.path.join(self.out_dir, f"ring_{stamp}")
            os.makedirs(self.dir, exist_ok=True)
            self.key = key
            self.meta = {
                "n": h["n"], "spr": h["spr"], "sensor_width": h["width"],
                "sensor_height": h["height"], "rotate": self.rotate,
                "settle_ms": h["settle_ms"], "exposure_locked": bool(h["flags"] & 1),
                "motor_on": bool(h["flags"] & 2), "colour_bars": bool(h["flags"] & 4),
                "shots": [],
            }
            print(f"ring {h['ring']}: {h['n']} photos -> {self.dir}")
        img = orient(rgb565_to_rgb(h["pixels"], h["width"], h["height"]), self.rotate)
        name = f"shot_{h['k']:02d}.png"
        Image.fromarray(np.ascontiguousarray(img)).save(os.path.join(self.dir, name))
        shot = {k: h[k] for k in ("k", "pos", "target", "bad_frames", "timeouts")}
        shot["file"] = name
        shot["yaw_deg"] = h["pos"] * 360.0 / h["spr"]
        self.meta["shots"] = [s for s in self.meta["shots"] if s["k"] != h["k"]] + [shot]
        self.write_meta()
        note = ""
        if h["bad_frames"] or h["timeouts"]:
            note = f"  ({h['bad_frames']} bad frame(s), {h['timeouts']} timeout(s))"
        print(f"  photo {h['k'] + 1:2d}/{h['n']}  yaw {shot['yaw_deg']:6.2f} deg{note}")
        if h["k"] == h["n"] - 1:
            missing = sorted(set(range(h["n"])) - {s["k"] for s in self.meta["shots"]})
            print(f"ring complete" + (f", missing photos {missing}" if missing else ""))
            self.finish()
            return True
        return False

    def write_meta(self):
        with open(os.path.join(self.dir, "ring.json"), "w") as f:
            json.dump(self.meta, f, indent=1)

    def finish(self):
        self.dir = None


def list_ports():
    from serial.tools import list_ports as lp
    return list(lp.comports())


def pick_port():
    ports = list_ports()
    usb = [p for p in ports if p.vid is not None]
    if len(usb) == 1:
        print(f"using {usb[0].device} ({usb[0].description})")
        return usb[0].device
    print("could not pick a port automatically; give --port. Ports found:")
    for p in ports:
        print(f"  {p.device:8s} {p.description}")
    if not ports:
        print("  (none: is the board plugged in on the PROG/UART port and switched on?)")
    sys.exit(2)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5 (default: the only USB serial port)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--file", help="replay a --raw dump instead of reading a port")
    ap.add_argument("--out", default="captures", help="output folder (default captures/)")
    ap.add_argument("--rotate", choices=("cw", "ccw", "180", "none"), default="cw",
                    help="sensor image -> mounted orientation (default cw)")
    ap.add_argument("--rings", type=int, default=0, help="stop after this many rings (0 = never)")
    ap.add_argument("--raw", action="store_true", help="also save every received byte")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    a = ap.parse_args()

    if a.list:
        for p in list_ports():
            print(f"{p.device:8s} {p.description}")
        return

    reader = PacketReader()
    writer = RingWriter(a.out, a.rotate)
    rings = 0

    def handle(data):
        nonlocal rings
        for h in reader.feed(data):
            if writer.add(h):
                rings += 1
        return a.rings and rings >= a.rings

    if a.file:
        with open(a.file, "rb") as f:
            while True:
                data = f.read(1 << 16)
                if not data or handle(data):
                    break
    else:
        import serial
        port = a.port or pick_port()
        raw = None
        if a.raw:
            os.makedirs(a.out, exist_ok=True)
            name = os.path.join(a.out, datetime.datetime.now().strftime("ring_%Y%m%d_%H%M%S.bin"))
            raw = open(name, "wb")
            print(f"raw bytes -> {name}")
        with serial.Serial(port, a.baud, timeout=0.2) as s:
            print("waiting for photos: press BTNU on the board to start a ring (Ctrl+C to stop)")
            last = time.time()
            try:
                while True:
                    data = s.read(1 << 16)
                    if data:
                        if raw:
                            raw.write(data)
                        last = time.time()
                        if handle(data):
                            break
                    elif reader.buf and time.time() - last > 3:
                        print(f"  incomplete packet dropped ({len(reader.buf)} bytes)")
                        reader.buf.clear()
            except KeyboardInterrupt:
                pass
        if raw:
            raw.close()
    if reader.crc_errors or reader.skipped:
        print(f"{reader.crc_errors} CRC error(s), {reader.skipped} byte(s) outside packets")


if __name__ == "__main__":
    main()
