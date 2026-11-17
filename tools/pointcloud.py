"""Point record packing shared by the game tools.

One point is 64 bits, the format of SPEC.md section 3.4:
    [63:48] X_W  signed mm
    [47:32] Y_W  signed mm
    [31:16] Z_W  signed mm
    [15:4]  RGB444
    [3:0]   station id
"""
import os
import struct
import zlib

import numpy as np


def pack_points(xyz_mm, rgb444, station=None):
    """xyz_mm: (N,3) ints, rgb444: (N,) ints 0..4095 -> (N,) uint64."""
    xyz = np.asarray(xyz_mm, dtype=np.int64)
    if xyz.min() < -32768 or xyz.max() > 32767:
        raise ValueError('coordinate outside the signed 16-bit mm range')
    rgb = np.asarray(rgb444, dtype=np.uint64) & 0xFFF
    st = np.zeros(len(xyz), dtype=np.uint64) if station is None \
        else np.asarray(station, dtype=np.uint64) & 0xF
    u = (xyz & 0xFFFF).astype(np.uint64)
    return (u[:, 0] << 48) | (u[:, 1] << 32) | (u[:, 2] << 16) | (rgb << 4) | st


def unpack_points(words):
    """(N,) uint64 -> (xyz int64 (N,3), rgb444 (N,), station (N,))."""
    w = np.asarray(words, dtype=np.uint64)
    def s16(v):
        v = v.astype(np.int64) & 0xFFFF
        return np.where(v >= 0x8000, v - 0x10000, v)
    xyz = np.stack([s16(w >> 48), s16(w >> 32), s16(w >> 16)], axis=1)
    return xyz, ((w >> 4) & 0xFFF).astype(np.int64), (w & 0xF).astype(np.int64)


# ---- compact point ROM of the game (BRAM stand-in for the DDR2 point store) ----
# 44 bits per point, coordinates unsigned in ROM_UNIT mm steps:
#     [43:33] X  [32:22] Y  [21:12] Z  [11:0] RGB444
# so the scene must fit in 8.19 x 8.19 x 4.09 m with its corner at the origin.
ROM_UNIT = 4
ROM_MAX = np.array([2047, 2047, 1023]) * ROM_UNIT
ROM_HEX = 11


def pack_rom(xyz_mm, rgb444):
    q = np.rint(np.asarray(xyz_mm, dtype=np.float64) / ROM_UNIT).astype(np.int64)
    if (q < 0).any() or (q * ROM_UNIT > ROM_MAX).any():
        raise ValueError(f'scene must fit in 0..{ROM_MAX.tolist()} mm')
    rgb = np.asarray(rgb444, dtype=np.int64) & 0xFFF
    w = (q[:, 0] << 33) | (q[:, 1] << 22) | (q[:, 2] << 12) | rgb
    return w.astype(np.uint64)


ROM_POINTS = 32768
ROM_BANKS = (0, 16384, 24576, 28672, 32768)   # split of rtl/pt_rom.v


def write_rom(out_dir, words):
    """room.mem (all points, for the tools) and room_0..3.mem (the ROM banks)."""
    if len(words) != ROM_POINTS:
        raise ValueError(f'the point ROM holds exactly {ROM_POINTS} points')
    write_mem(os.path.join(out_dir, 'room.mem'), words, width_hex=ROM_HEX)
    for k in range(4):
        write_mem(os.path.join(out_dir, f'room_{k}.mem'),
                  words[ROM_BANKS[k]:ROM_BANKS[k + 1]], width_hex=ROM_HEX)


def unpack_rom(words):
    """(N,) ROM words -> (xyz int64 (N,3) in mm, rgb444 (N,))."""
    w = np.asarray(words, dtype=np.uint64).astype(np.int64)
    xyz = np.stack([(w >> 33) & 2047, (w >> 22) & 2047, (w >> 12) & 1023], axis=1) * ROM_UNIT
    return xyz, w & 0xFFF


def write_mem(path, words, width_hex=16):
    with open(path, 'w', newline='\n') as f:
        for w in words:
            f.write(f'{int(w):0{width_hex}x}\n')


def read_mem(path):
    with open(path) as f:
        return np.array([int(s, 16) for s in f.read().split()], dtype=np.uint64)


def write_ply(path, xyz_mm, rgb444):
    """ASCII PLY in metres with 8-bit colour, for viewing in MeshLab/CloudCompare."""
    rgb = np.asarray(rgb444)
    with open(path, 'w', newline='\n') as f:
        f.write('ply\nformat ascii 1.0\n')
        f.write(f'element vertex {len(xyz_mm)}\n')
        f.write('property float x\nproperty float y\nproperty float z\n')
        f.write('property uchar red\nproperty uchar green\nproperty uchar blue\n')
        f.write('end_header\n')
        for (x, y, z), c in zip(xyz_mm, rgb):
            r, g, b = (c >> 8) & 15, (c >> 4) & 15, c & 15
            f.write(f'{x / 1000:.3f} {y / 1000:.3f} {z / 1000:.3f} {r * 17} {g * 17} {b * 17}\n')


_PLY_TYPES = {
    'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1',
    'short': 'i2', 'int16': 'i2', 'ushort': 'u2', 'uint16': 'u2',
    'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8',
}


def read_ply(path):
    """Reads the vertex element of an ASCII or binary PLY.

    Returns (xyz float64 (N,3) in file units, rgb uint8 (N,3) or None).
    """
    with open(path, 'rb') as f:
        if f.readline().strip() != b'ply':
            raise ValueError('not a PLY file')
        fmt, props, n_vert, in_vertex, seen_vertex = None, [], 0, False, False
        while True:
            line = f.readline()
            if not line:
                raise ValueError('PLY header has no end_header')
            tok = line.decode('ascii', 'replace').split()
            if not tok:
                continue
            if tok[0] == 'format':
                fmt = tok[1]
            elif tok[0] == 'element':
                in_vertex = tok[1] == 'vertex'
                if in_vertex:
                    n_vert, seen_vertex = int(tok[2]), True
                elif not seen_vertex:
                    raise ValueError('elements before "vertex" are not supported')
            elif tok[0] == 'property' and in_vertex:
                if tok[1] == 'list':
                    raise ValueError('list property in the vertex element')
                props.append((tok[2], _PLY_TYPES[tok[1]]))
            elif tok[0] == 'end_header':
                break
        names = [p[0] for p in props]
        if fmt == 'ascii':
            data = np.loadtxt(f, max_rows=n_vert, ndmin=2)
            col = lambda n: data[:, names.index(n)]
        else:
            end = '<' if fmt == 'binary_little_endian' else '>'
            dt = np.dtype([(n, end + t) for n, t in props])
            data = np.frombuffer(f.read(dt.itemsize * n_vert), dtype=dt)
            col = lambda n: data[n]
        xyz = np.stack([col('x'), col('y'), col('z')], axis=1).astype(np.float64)
        rgb = None
        if all(n in names for n in ('red', 'green', 'blue')):
            rgb = np.stack([col('red'), col('green'), col('blue')], axis=1)
            if rgb.dtype.kind == 'f' and rgb.max() <= 1.0:
                rgb = rgb * 255
            rgb = np.clip(rgb, 0, 255).astype(np.uint8)
        return xyz, rgb


def write_png(path, rgb8):
    """rgb8: (H,W,3) uint8. Minimal PNG writer so the tools need only numpy."""
    h, w, _ = rgb8.shape
    raw = b''.join(b'\x00' + rgb8[y].tobytes() for y in range(h))
    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + \
            struct.pack('>I', zlib.crc32(tag + body) & 0xFFFFFFFF)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n')
        f.write(chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)))
        f.write(chunk(b'IDAT', zlib.compress(raw, 6)))
        f.write(chunk(b'IEND', b''))


def rgb444_to_rgb8(img444):
    a = np.asarray(img444, dtype=np.int64)
    return np.stack([(a >> 8) & 15, (a >> 4) & 15, a & 15], axis=-1).astype(np.uint8) * 17
