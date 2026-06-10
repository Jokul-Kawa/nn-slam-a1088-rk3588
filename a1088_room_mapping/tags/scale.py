from __future__ import annotations

from dataclasses import dataclass
from statistics import median
from typing import Dict, List, Tuple

import numpy as np

from a1088_room_mapping.colmap_tools.model import ColmapCamera, ColmapImage
from a1088_room_mapping.geometry.triangulation import triangulate_point
from a1088_room_mapping.tags.observations import TagCornerObservation


@dataclass(frozen=True)
class ScaleEstimate:
    scale: float
    used_edge_count: int
    edge_lengths_colmap_units: List[float]
    residuals: List[float]


def qvec_to_rotmat(qvec: Tuple[float, float, float, float]) -> np.ndarray:
    qw, qx, qy, qz = qvec
    return np.array(
        [
            [1.0 - 2.0 * qy * qy - 2.0 * qz * qz, 2.0 * qx * qy - 2.0 * qz * qw, 2.0 * qx * qz + 2.0 * qy * qw],
            [2.0 * qx * qy + 2.0 * qz * qw, 1.0 - 2.0 * qx * qx - 2.0 * qz * qz, 2.0 * qy * qz - 2.0 * qx * qw],
            [2.0 * qx * qz - 2.0 * qy * qw, 2.0 * qy * qz + 2.0 * qx * qw, 1.0 - 2.0 * qx * qx - 2.0 * qy * qy],
        ],
        dtype=np.float64,
    )


def projection_matrix(image: ColmapImage, camera: ColmapCamera) -> np.ndarray:
    rotation = qvec_to_rotmat(image.qvec)
    translation = np.asarray(image.tvec, dtype=np.float64).reshape(3, 1)
    return camera.camera_matrix() @ np.hstack([rotation, translation])


def estimate_scale_from_tag_observations(
    observations: List[TagCornerObservation],
    images: Dict[int, ColmapImage],
    cameras: Dict[int, ColmapCamera],
    tag_outer_black_edge_m: float,
) -> ScaleEstimate:
    images_by_name = {image.name: image for image in images.values()}
    grouped: Dict[Tuple[int, int], List[TagCornerObservation]] = {}
    for observation in observations:
        if observation.image_name in images_by_name:
            grouped.setdefault((observation.tag_id, observation.corner_index), []).append(observation)

    triangulated: Dict[Tuple[int, int], np.ndarray] = {}
    for key, group in grouped.items():
        projections: List[np.ndarray] = []
        pixels: List[Tuple[float, float]] = []
        for observation in group:
            image = images_by_name[observation.image_name]
            projections.append(projection_matrix(image, cameras[image.camera_id]))
            pixels.append((observation.x, observation.y))
        if len(projections) >= 2:
            triangulated[key] = triangulate_point(projections, pixels)

    edge_lengths: List[float] = []
    for tag_id in sorted({key[0] for key in triangulated}):
        for a, b in [(0, 1), (1, 2), (2, 3), (3, 0)]:
            key_a = (tag_id, a)
            key_b = (tag_id, b)
            if key_a in triangulated and key_b in triangulated:
                edge_lengths.append(float(np.linalg.norm(triangulated[key_a] - triangulated[key_b])))
    if not edge_lengths:
        raise ValueError("no AprilTag edges could be triangulated")

    ratios = [tag_outer_black_edge_m / edge_length for edge_length in edge_lengths]
    scale = float(median(ratios))
    residuals = [edge_length * scale - tag_outer_black_edge_m for edge_length in edge_lengths]
    return ScaleEstimate(
        scale=scale,
        used_edge_count=len(edge_lengths),
        edge_lengths_colmap_units=edge_lengths,
        residuals=residuals,
    )
