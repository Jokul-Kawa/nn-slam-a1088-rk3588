from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np


@dataclass(frozen=True)
class ColmapCamera:
    camera_id: int
    model: str
    width: int
    height: int
    params: Tuple[float, ...]

    def camera_matrix(self) -> np.ndarray:
        if self.model == "PINHOLE":
            fx, fy, cx, cy = self.params[:4]
        elif self.model == "SIMPLE_PINHOLE":
            f, cx, cy = self.params[:3]
            fx = fy = f
        elif self.model == "OPENCV":
            fx, fy, cx, cy = self.params[:4]
        elif self.model == "SIMPLE_RADIAL":
            f, cx, cy = self.params[:3]
            fx = fy = f
        else:
            raise ValueError(f"Unsupported camera model for pinhole matrix: {self.model}")
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


@dataclass(frozen=True)
class ColmapImage:
    image_id: int
    qvec: Tuple[float, float, float, float]
    tvec: Tuple[float, float, float]
    camera_id: int
    name: str
    points2d_line: str


@dataclass(frozen=True)
class ColmapPoint3D:
    point3d_id: int
    xyz: Tuple[float, float, float]
    rgb: Tuple[int, int, int]
    error: float
    track_tokens: List[str]


def read_cameras_txt(path: Path) -> Dict[int, ColmapCamera]:
    cameras: Dict[int, ColmapCamera] = {}
    for line in path.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        tokens = line.split()
        camera_id = int(tokens[0])
        cameras[camera_id] = ColmapCamera(
            camera_id=camera_id,
            model=tokens[1],
            width=int(tokens[2]),
            height=int(tokens[3]),
            params=tuple(float(value) for value in tokens[4:]),
        )
    return cameras


def read_images_txt(path: Path) -> Dict[int, ColmapImage]:
    raw_lines = path.read_text().splitlines()
    images: Dict[int, ColmapImage] = {}
    index = 0
    while index < len(raw_lines):
        line = raw_lines[index]
        if not line.strip() or line.startswith("#"):
            index += 1
            continue
        tokens = line.split()
        image_id = int(tokens[0])
        qvec = tuple(float(value) for value in tokens[1:5])
        tvec = tuple(float(value) for value in tokens[5:8])
        camera_id = int(tokens[8])
        name = tokens[9]
        points2d_line = raw_lines[index + 1] if index + 1 < len(raw_lines) else ""
        images[image_id] = ColmapImage(image_id, qvec, tvec, camera_id, name, points2d_line)
        index += 2
    return images


def read_points3d_txt(path: Path) -> Dict[int, ColmapPoint3D]:
    points: Dict[int, ColmapPoint3D] = {}
    for line in path.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        tokens = line.split()
        point_id = int(tokens[0])
        points[point_id] = ColmapPoint3D(
            point3d_id=point_id,
            xyz=tuple(float(value) for value in tokens[1:4]),
            rgb=tuple(int(value) for value in tokens[4:7]),
            error=float(tokens[7]),
            track_tokens=tokens[8:],
        )
    return points
