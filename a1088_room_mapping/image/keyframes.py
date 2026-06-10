from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import List

from a1088_room_mapping.image.pgm import read_pgm
from a1088_room_mapping.image.quality import focus_score


@dataclass(frozen=True)
class SelectedFrame:
    frame_id: int
    sdk_timestamp: float
    relative_path: str
    focus_score: float


def select_keyframes(capture_dir: Path, min_interval_seconds: float, min_focus_score: float) -> List[SelectedFrame]:
    selected: List[SelectedFrame] = []
    last_timestamp = -1.0e30
    with (capture_dir / "metadata/frames.csv").open(newline="") as handle:
        for row in csv.DictReader(handle):
            if row["stream"] != "left":
                continue
            timestamp = float(row["sdk_timestamp"])
            if timestamp - last_timestamp < min_interval_seconds:
                continue
            image = read_pgm(capture_dir / row["relative_path"])
            score = focus_score(image)
            if score < min_focus_score:
                continue
            selected.append(
                SelectedFrame(
                    frame_id=int(row["frame_id"]),
                    sdk_timestamp=timestamp,
                    relative_path=row["relative_path"],
                    focus_score=score,
                )
            )
            last_timestamp = timestamp
    return selected
