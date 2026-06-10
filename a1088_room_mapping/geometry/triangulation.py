from __future__ import annotations

from typing import List, Tuple

import numpy as np


def triangulate_point(projections: List[np.ndarray], pixels: List[Tuple[float, float]]) -> np.ndarray:
    if len(projections) != len(pixels) or len(projections) < 2:
        raise ValueError("triangulation needs at least two matched observations")
    rows = []
    for projection, pixel in zip(projections, pixels):
        u, v = pixel
        rows.append(u * projection[2, :] - projection[0, :])
        rows.append(v * projection[2, :] - projection[1, :])
    a = np.asarray(rows, dtype=np.float64)
    _, _, vh = np.linalg.svd(a)
    homogeneous = vh[-1, :]
    if abs(homogeneous[3]) < 1e-12:
        raise ValueError("triangulated point has near-zero homogeneous scale")
    return homogeneous[:3] / homogeneous[3]
