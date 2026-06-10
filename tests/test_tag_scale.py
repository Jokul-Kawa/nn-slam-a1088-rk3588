from pathlib import Path

import json
import numpy as np

from a1088_room_mapping.colmap_tools.model import ColmapCamera, ColmapImage
from a1088_room_mapping.tags.observations import TagCornerObservation
from a1088_room_mapping.tags.report import write_scale_report
from a1088_room_mapping.tags.scale import estimate_scale_from_tag_observations


def project(point, camera_center_x):
    x, y, z = point
    return (100.0 * (x - camera_center_x) / z + 320.0, 100.0 * y / z + 240.0)


def test_estimate_scale_from_synthetic_tag_edges():
    tag = [
        np.array([-1.0, -1.0, 5.0]),
        np.array([1.0, -1.0, 5.0]),
        np.array([1.0, 1.0, 5.0]),
        np.array([-1.0, 1.0, 5.0]),
    ]
    cameras = {1: ColmapCamera(1, "PINHOLE", 640, 480, (100.0, 100.0, 320.0, 240.0))}
    images = {
        1: ColmapImage(1, (1.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 1, "left.png", ""),
        2: ColmapImage(2, (1.0, 0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), 1, "right.png", ""),
    }
    observations = []
    for name, center_x in [("left.png", -1.0), ("right.png", 1.0)]:
        for corner_index, point in enumerate(tag):
            x, y = project(point, center_x)
            observations.append(TagCornerObservation(name, 17, corner_index, x, y))
    estimate = estimate_scale_from_tag_observations(observations, images, cameras, 0.45)
    assert abs(estimate.scale - 0.225) < 1e-6
    assert estimate.used_edge_count == 4


def test_write_scale_report(tmp_path: Path):
    path = tmp_path / "apriltag_scale_report.json"
    write_scale_report(path, scale=0.225, used_edge_count=4, tag_outer_black_edge_m=0.45, residuals=[0.0])
    data = json.loads(path.read_text())
    assert data["tag_family"] == "tag36h11"
    assert data["scale"] == 0.225
