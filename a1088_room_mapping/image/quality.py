from __future__ import annotations

import numpy as np


def focus_score(image: np.ndarray) -> float:
    if image.ndim != 2:
        raise ValueError("focus_score expects a grayscale image")
    return float(np.var(image.astype(np.float32)))
