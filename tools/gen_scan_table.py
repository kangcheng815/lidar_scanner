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


def generate(path, *args):
    with path.open("w", encoding="ascii") as out:
        for target, c, s in positions(*args):
            word = target << 36 | (c & 0x3ffff) << 18 | (s & 0x3ffff)
            print(f"{word:013x}", file=out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=4096)
    parser.add_argument("--planes", type=int, default=120)
    parser.add_argument("--clockwise", action="store_true")
    parser.add_argument("--offset", type=float, default=0)
    parser.add_argument("--out", type=Path, default=Path("data/scan.mem"))
    cfg = parser.parse_args()
    generate(cfg.out, cfg.steps, cfg.planes, -1 if cfg.clockwise else 1, cfg.offset)
