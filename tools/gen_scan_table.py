"""Generate absolute turntable positions and signed Q16 coefficients."""
import argparse
import math
from pathlib import Path


def positions(steps, planes, direction=1, offset=0):
    if not 1 <= planes <= min(65535, steps // 2) or steps > 65535:
        raise ValueError("Need distinct targets and a 16-bit step counter")
    for k in range(planes):
        target = (steps * k + planes) // (2 * planes)
        angle = direction * math.tau * target / steps + math.radians(offset)
        yield target, round(65536 * math.cos(angle)), round(65536 * math.sin(angle))


def one_way(steps=4096, planes=401):
    """Include both endpoints of a forward 200-degree sweep. 401 planes are 0.5 degrees apart."""
    if not (planes-1)*360 <= steps*200 or steps > 65535:
        raise ValueError("Need distinct targets and a 16-bit step counter")
    span = 360 * (planes - 1)
    for k in range(planes):
        target = min(steps * 200 // 360, (200 * k * steps + span // 2) // span)
        a = math.tau * target / steps
        yield target, round(65536 * math.cos(a)), round(65536 * math.sin(a))


def write_table(path, records):
    with path.open("w", encoding="ascii") as out:
        for target, c, s in records:
            word = target << 36 | (c & 0x3ffff) << 18 | (s & 0x3ffff)
            print(f"{word:013x}", file=out)


def generate(path, *args):
    write_table(path, positions(*args))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="write the bounded live scan table")
    parser.add_argument("--fine", action="store_true", help="with --live: 0.25 degree stations, data/live_fine.mem")
    parser.add_argument("--steps", type=int, default=4096)
    parser.add_argument("--planes", type=int, default=120)
    parser.add_argument("--clockwise", action="store_true")
    parser.add_argument("--offset", type=float, default=0)
    parser.add_argument("--out", type=Path, default=Path("data/scan.mem"))
    cfg = parser.parse_args()
    if cfg.live:
        if cfg.fine:
            write_table(Path("data/live_fine.mem"), one_way(cfg.steps, 801))
        else:
            write_table(Path("data/live.mem"), one_way(cfg.steps))
    else:
        generate(cfg.out, cfg.steps, cfg.planes, -1 if cfg.clockwise else 1, cfg.offset)
