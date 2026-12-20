"""Pack the full scan test vectors into a lossless two-level packet ROM."""
from pathlib import Path

from scene_model import generate_room


def build(out):
    generate_room(out, full=True)
    raw = bytes(int(v, 16) for v in (out / "packets.hex").read_text().split())
    if len(raw) != 120 * 61 * 47:
        raise ValueError("Expected 61 LD14P packets per plane")
    unique = {}
    ids = []
    for start in range(0, len(raw), 47):
        packet = raw[start:start + 47]
        ids.append(unique.setdefault(packet, len(unique)))
    if len(unique) > 1024:
        raise ValueError("Packet ROM exceeds the 10-bit index")
    (out / "mock_index.mem").write_text(
        "".join(f"{i:03x}\n" for i in ids), encoding="ascii")
    # 64-byte stride permits addressing by concatenation.
    data = b"".join(packet.ljust(64, b"\0") for packet in unique)
    (out / "mock_bytes.mem").write_text(
        "".join(f"{b:02x}\n" for b in data.ljust(65536, b"\0")), encoding="ascii")
    print(f"{len(ids)} packets, {len(unique)} distinct records")


if __name__ == "__main__":
    build(Path.cwd())
