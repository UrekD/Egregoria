#!/usr/bin/env python3
"""Generate the two tiling water normal maps checked in as assets/sprites/water_normal_[ab].png.

PI-WATERVIS-1: reproducible, reviewable-in-a-diff asset generation (no Blender round-trip).
Each map is a 256x256 tangent-space normal derived from a sum of anisotropic, tileable
sine octaves: every octave uses an integer number of cycles per texture edge, so the
height field (and therefore the normals) wrap seamlessly. Normals come from central
differences of the height field, encoded as RGB = n * 0.5 + 0.5.

Usage: python3 scripts/gen_water_normals.py [--size 256]
"""

import argparse
import math
import struct
import zlib

# (amplitude, freq_x, freq_y, phase) — integer freqs keep the field tileable.
OCTAVES_A = [
    (1.00, 3, 1, 0.00),
    (0.75, -2, 4, 1.30),
    (0.55, 5, -3, 2.10),
    (0.40, -7, 6, 0.70),
    (0.30, 9, 11, 4.00),
    (0.22, -13, 5, 2.60),
    (0.16, 17, -19, 5.10),
    (0.11, 23, 29, 1.90),
]
# A second, more stretched set so the two scrolled layers never align.
OCTAVES_B = [
    (1.00, 2, 5, 0.90),
    (0.70, -5, -2, 2.40),
    (0.50, 8, 4, 5.30),
    (0.36, -4, 12, 1.10),
    (0.26, 15, -8, 3.70),
    (0.19, -21, 13, 0.40),
    (0.13, 26, 31, 2.20),
    (0.09, -33, 7, 4.60),
]


def height(x: float, y: float, size: int, octaves) -> float:
    h = 0.0
    for amp, fx, fy, phase in octaves:
        h += amp * math.sin(
            2.0 * math.pi * (fx * x / size + fy * y / size) + phase
        )
    return h


def normal_map(size: int, octaves, strength: float) -> bytes:
    # Height field with a one-texel margin for central differences (wraps at the edge).
    field = [
        [height(x, y, size, octaves) for x in range(size)] for y in range(size)
    ]
    rgb = bytearray()
    for y in range(size):
        rgb.append(0)  # PNG filter: none
        ym, yp = (y - 1) % size, (y + 1) % size
        for x in range(size):
            xm, xp = (x - 1) % size, (x + 1) % size
            dhx = (field[y][xp] - field[y][xm]) * strength
            dhy = (field[yp][x] - field[ym][x]) * strength
            length = math.sqrt(dhx * dhx + dhy * dhy + 1.0)
            nx, ny, nz = -dhx / length, -dhy / length, 1.0 / length
            rgb += bytes(
                (
                    int((nx * 0.5 + 0.5) * 255.0 + 0.5),
                    int((ny * 0.5 + 0.5) * 255.0 + 0.5),
                    int((nz * 0.5 + 0.5) * 255.0 + 0.5),
                )
            )
    return bytes(rgb)


def chunk(tag: bytes, data: bytes) -> bytes:
    return (
        struct.pack(">I", len(data))
        + tag
        + data
        + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    )


def write_png(path: str, size: int, rgb: bytes) -> None:
    ihdr = struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0)  # 8-bit truecolor RGB
    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"IDAT", zlib.compress(rgb, 9))
        + chunk(b"IEND", b"")
    )
    with open(path, "wb") as f:
        f.write(png)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", type=int, default=256)
    args = ap.parse_args()
    for name, octaves, strength in (
        ("water_normal_a", OCTAVES_A, 2.2),
        ("water_normal_b", OCTAVES_B, 3.0),
    ):
        path = f"assets/sprites/{name}.png"
        write_png(path, args.size, normal_map(args.size, octaves, strength))
        print(f"wrote {path} ({args.size}x{args.size})")


if __name__ == "__main__":
    main()