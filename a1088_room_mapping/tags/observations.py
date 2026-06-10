from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class TagCornerObservation:
    image_name: str
    tag_id: int
    corner_index: int
    x: float
    y: float
