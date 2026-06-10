from __future__ import annotations

from pathlib import Path
from typing import List


def build_colmap_commands(workspace_dir: Path, use_gpu: bool) -> List[List[str]]:
    database = workspace_dir / "database.db"
    images = workspace_dir / "images"
    sparse = workspace_dir / "sparse"
    dense = workspace_dir / "dense"
    gpu = "1" if use_gpu else "0"
    return [
        [
            "colmap",
            "feature_extractor",
            "--database_path",
            str(database),
            "--image_path",
            str(images),
            "--ImageReader.single_camera",
            "1",
            "--SiftExtraction.use_gpu",
            gpu,
        ],
        [
            "colmap",
            "sequential_matcher",
            "--database_path",
            str(database),
            "--SiftMatching.use_gpu",
            gpu,
        ],
        [
            "colmap",
            "mapper",
            "--database_path",
            str(database),
            "--image_path",
            str(images),
            "--output_path",
            str(sparse),
        ],
        [
            "colmap",
            "image_undistorter",
            "--image_path",
            str(images),
            "--input_path",
            str(sparse / "0"),
            "--output_path",
            str(dense),
            "--output_type",
            "COLMAP",
        ],
        [
            "colmap",
            "patch_match_stereo",
            "--workspace_path",
            str(dense),
            "--workspace_format",
            "COLMAP",
            "--PatchMatchStereo.gpu_index",
            "0" if use_gpu else "-1",
        ],
        [
            "colmap",
            "stereo_fusion",
            "--workspace_path",
            str(dense),
            "--workspace_format",
            "COLMAP",
            "--input_type",
            "geometric",
            "--output_path",
            str(dense / "fused.ply"),
        ],
    ]
