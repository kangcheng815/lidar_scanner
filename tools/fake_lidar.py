"""Fake LD14P: streams simulated LiDAR packets over a serial port.

Lets the FPGA parser be tested on the Nexys A7 before the real sensor arrives.
The board's USB-UART bridge shows up as a COM port; this script writes to it at
230400 baud and the FPGA receives on UART_TXD_IN.

Simulated scene: a rectangular room with one round pillar, described in world
coordinates (mm) with x = front, y = left of the default station at (0, 0).
With --wobble the front wall slowly moves between 800 and 1200 mm so the
7-segment reading visibly changes.

Angles grow clockwise seen from the top cover, like the real LD14P (manual
section 3, confirmed on the sensor 2026-11-22): 0 deg = front (+x), 90 deg =
the sensor's right (-y).

--pose X Y H puts the sensor at world (X, Y) mm with its 0 deg direction at
heading H deg (counter-clockwise from +x, SPEC algorithm C), so several dumps
of the same room can be merged with merge_2d.py. --noise adds Gaussian range
noise (mm); --dropout makes that fraction of points return distance 0.

Examples:
  python fake_lidar.py --port COM5
  python fake_lidar.py --port COM5 --wobble
  python fake_lidar.py --dump fake.bin --seconds 2     (no port: write to file)
  python ld14p_model.py fake.bin                        (check the dump)
  python fake_lidar.py --dump st2.bin --seconds 3 --pose -1000 300 90 --noise 10
"""

import argparse
import math
import random
import time

from ld14p_model import build_packet

SCAN_HZ = 6.0
SAMPLE_HZ = 4000.0
PTS = 12


def room_distance(theta_deg, front_mm, args):
    """Ray-cast from the sensor at args.pose; returns (dist_mm, intensity)."""
    sx, sy, heading = args.pose
    t = math.radians(theta_deg - heading)
    dx, dy = math.cos(t), -math.sin(t)   # clockwise sensor angle -> world direction
    best = 1e9
    # walls: x = front, x = -back, y = left, y = -right (world, mm)
    if dx > 1e-9:
        best = min(best, (front_mm - sx) / dx)
    if dx < -1e-9:
        best = min(best, (-args.back - sx) / dx)
    if dy > 1e-9:
        best = min(best, (args.left - sy) / dy)
    if dy < -1e-9:
        best = min(best, (-args.right - sy) / dy)
    inten = 180
    # pillar (circle) at (px, py) radius pr, relative to the sensor
    px, py, pr = args.pillar_x - sx, args.pillar_y - sy, args.pillar_r
    b = dx * px + dy * py
    c = px * px + py * py - pr * pr
    disc = b * b - c
    if disc >= 0:
        hit = b - math.sqrt(disc)
        if 0 < hit < best:
            best, inten = hit, 90
    return int(min(best, 12000)), inten


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5")
    ap.add_argument("--baud", type=int, default=230400)
    ap.add_argument("--dump", help="also write the byte stream to this file")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N s (0 = forever)")
    ap.add_argument("--front", type=float, default=1000, help="front wall distance, mm")
    ap.add_argument("--back", type=float, default=2500)
    ap.add_argument("--left", type=float, default=1800)
    ap.add_argument("--right", type=float, default=1500)
    ap.add_argument("--pillar-x", type=float, default=800)
    ap.add_argument("--pillar-y", type=float, default=900)
    ap.add_argument("--pillar-r", type=float, default=200)
    ap.add_argument("--wobble", action="store_true", help="move the front wall 800..1200 mm")
    ap.add_argument("--bad-crc-every", type=int, default=0,
                    help="corrupt the CRC of every Nth packet (0 = never)")
    ap.add_argument("--pose", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    metavar=("X", "Y", "H"),
                    help="sensor position (mm) and heading (deg, counter-clockwise from +x)")
    ap.add_argument("--noise", type=float, default=0.0, help="range noise sigma, mm")
    ap.add_argument("--dropout", type=float, default=0.0,
                    help="fraction of points returned as distance 0 (no return)")
    ap.add_argument("--seed", type=int, default=1, help="random seed for --noise/--dropout")
    args = ap.parse_args()
    if not args.port and not args.dump:
        ap.error("give --port and/or --dump")
    sx, sy, _ = args.pose
    front_min = 800 if args.wobble else args.front     # --wobble moves it to 800..1200
    if not (-args.back < sx < front_min and -args.right < sy < args.left):
        ap.error("--pose must be inside the room")
    if math.hypot(sx - args.pillar_x, sy - args.pillar_y) <= args.pillar_r:
        ap.error("--pose is inside the pillar")
    rnd = random.Random(args.seed)

    def measure(theta, front):
        d, inten = room_distance(theta, front, args)
        if args.dropout and rnd.random() < args.dropout:
            return 0, 0
        if args.noise:
            d = int(round(d + rnd.gauss(0.0, args.noise)))
        return max(1, min(d, 65535)), inten

    ser = None
    if args.port:
        import serial  # pyserial
        ser = serial.Serial(args.port, args.baud)
    dump = open(args.dump, "wb") if args.dump else None

    deg_per_sample = 360.0 * SCAN_HZ / SAMPLE_HZ
    pkt_period = PTS / SAMPLE_HZ
    angle = 0.0
    n = 0
    t0 = time.perf_counter()
    try:
        while True:
            now = n * pkt_period
            if args.seconds and now >= args.seconds:
                break
            front = args.front
            if args.wobble:
                front = 1000 + 200 * math.sin(2 * math.pi * now / 10.0)
            pts = [measure(angle + i * deg_per_sample, front) for i in range(PTS)]
            start = int(round(angle * 100)) % 36000
            end = int(round((angle + (PTS - 1) * deg_per_sample) * 100)) % 36000
            bad = args.bad_crc_every and n % args.bad_crc_every == args.bad_crc_every - 1
            pkt = build_packet(int(360 * SCAN_HZ), start, pts, end,
                               int(now * 1000) % 30000, corrupt_crc=bad)
            if dump:
                dump.write(pkt)
            if ser:
                # pace to real time
                lag = t0 + now - time.perf_counter()
                if lag > 0:
                    time.sleep(lag)
                ser.write(pkt)
            angle = (angle + PTS * deg_per_sample) % 360.0
            n += 1
            if ser and n % 2000 == 0:
                print(f"{n} packets sent, front wall {front:.0f} mm")
    except KeyboardInterrupt:
        pass
    finally:
        if ser:
            ser.close()
        if dump:
            dump.close()
    print(f"done: {n} packets")


if __name__ == "__main__":
    main()
