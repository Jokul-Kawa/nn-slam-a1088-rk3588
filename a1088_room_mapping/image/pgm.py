from __future__ import annotations

from pathlib import Path

import numpy as np


def write_pgm(path: Path, image: np.ndarray) -> None:
    if image.dtype != np.uint8:
        raise ValueError("PGM image must be uint8")
    if image.ndim != 2:
        raise ValueError("PGM image must be a 2D grayscale array")
    path.parent.mkdir(parents=True, exist_ok=True)
    height, width = image.shape
    header = f"P5\n{width} {height}\n255\n".encode("ascii")
    path.write_bytes(header + image.tobytes(order="C"))


def read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    magic, rest = data.split(b"\n", 1)
    if magic != b"P5":
        raise ValueError("PGM file must use P5 binary format")
    size_line, rest = rest.split(b"\n", 1)
    width_text, height_text = size_line.split()
    max_value, payload = rest.split(b"\n", 1)
    if max_value != b"255":
        raise ValueError("PGM max value must be 255")
    width = int(width_text)
    height = int(height_text)
    expected_bytes = width * height
    if len(payload) != expected_bytes:
        raise ValueError(f"PGM pixel payload has {len(payload)} bytes, expected {expected_bytes}")
    return np.frombuffer(payload, dtype=np.uint8).reshape((height, width)).copy()
