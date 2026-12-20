"""Compare the VGA pins against the software projection of the known display list."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from game_model import render
from pointcloud import pack_points, read_mem, rgb444_to_rgb8, unpack_points, write_png

xyz, intensity, _ = unpack_points(read_mem("display.hex"))
x, y, z = xyz.T
wall = np.where(abs(x) >= abs(y), 0x467, 0x689)
floor = np.where(((x ^ y) & 256) != 0, 0x344, 0x455)
box = np.where(z >= 768, 0xfd7, np.where(abs(y) >= 288, 0xb53, 0xe83))
colors = np.select([intensity < 0x800, z < 128, z >= 2560, z >= 2048],
                   [box, floor, 0xabc, wall + 0x222], default=wall)
frame, *_ = render(pack_points(xyz, colors), [], (0, 0, 1300),
                   (4240, 15826, -6270, 15137), world_points=True)
expected = np.repeat(np.repeat(frame.reshape(240, 320), 2, 0), 2, 1)
actual = read_mem("vga.hex").reshape(480, 640)
write_png("mock_vga.png", rgb444_to_rgb8(actual))
diff = np.count_nonzero(expected != actual)
if diff:
    raise SystemExit(f"{diff} VGA pixels disagree with the software model")
print(f"PASS VGA: {actual.size} pixels, see mock_vga.png")
