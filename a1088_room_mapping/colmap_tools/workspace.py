from __future__ import annotations

import json
import shutil
from pathlib import Path
from typing import List

from PIL import Image

from a1088_room_mapping.image.keyframes import SelectedFrame


def create_colmap_workspace(capture_dir: Path, workspace_dir: Path, selected_frames: List[SelectedFrame]) -> None:
    images_dir = workspace_dir / "images"
    images_dir.mkdir(parents=True, exist_ok=True)
    (workspace_dir / "scale").mkdir(parents=True, exist_ok=True)
    records = []
    for frame in selected_frames:
        source = capture_dir / frame.relative_path
        target_name = f"{frame.frame_id:06d}_{frame.sdk_timestamp:.6f}.png"
        target = images_dir / target_name
        Image.open(source).convert("L").save(target)
        records.append(
            {
                "frame_id": frame.frame_id,
                "sdk_timestamp": frame.sdk_timestamp,
                "source_relative_path": frame.relative_path,
                "colmap_image_name": target_name,
                "focus_score": frame.focus_score,
            }
        )
    if (capture_dir / "manifest.yaml").exists():
        shutil.copy2(capture_dir / "manifest.yaml", workspace_dir / "capture_manifest.yaml")
    (workspace_dir / "selected_keyframes.json").write_text(json.dumps(records, indent=2, sort_keys=True))
