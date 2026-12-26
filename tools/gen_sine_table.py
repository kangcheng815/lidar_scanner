"""First quarter of a Q16 sine, 8192 steps per turn, for pose_search.sv (data/sin8192.mem)."""
import math
from pathlib import Path

PATH = Path(__file__).resolve().parents[1] / "data" / "sin8192.mem"
TABLE = [round(65536 * math.sin(math.tau * i / 8192)) for i in range(2048)]

if __name__ == "__main__":
    PATH.write_text("".join(f"{v:05x}\n" for v in TABLE), encoding="ascii")
    print("wrote", PATH)
