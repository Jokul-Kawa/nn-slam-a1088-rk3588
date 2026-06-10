from __future__ import annotations

import json
from pathlib import Path
from typing import List


def write_scale_report(
    path: Path,
    scale: float,
    used_edge_count: int,
    tag_outer_black_edge_m: float,
    residuals: List[float],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(
            {
                "tag_family": "tag36h11",
                "tag_outer_black_edge_m": tag_outer_black_edge_m,
                "scale": scale,
                "used_edge_count": used_edge_count,
                "residuals_m": residuals,
            },
            indent=2,
            sort_keys=True,
        )
    )
