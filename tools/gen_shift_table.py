"""Angle correction of the LD14P by range, for live_mount.sv (data/ld14p_shift.mem).

The LD14P triangulates, so its laser does not leave from the rotation centre and the angle
it sends is too large by atan((0.11923 r - 18.975571) / (r + 5.9)), r in mm (SlTransform in
LDROBOT's ldlidar_sl_sdk). Entry 0..2047: r in mm. Entry 2048..4095: r/16, up to 32767 mm.
Values in 0.01 degree; negative ones (r < 160 mm, never used) become 0.
"""
import math
from pathlib import Path

PATH = Path(__file__).resolve().parents[1] / "data" / "ld14p_shift.mem"


def shift_entry(i):
    r = i if i < 2048 else (i - 2048)*16 + 8
    return max(0, round(100 * math.degrees(math.atan((0.11923*r - 18.975571) / (r + 5.9)))))


TABLE = [shift_entry(i) for i in range(4096)]

if __name__ == "__main__":
    PATH.write_text("".join(f"{v:03x}\n" for v in TABLE), encoding="ascii")
    print("wrote", PATH)
