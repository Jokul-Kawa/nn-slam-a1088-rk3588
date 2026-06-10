from __future__ import annotations

import importlib.util
import sys
import unittest
from pathlib import Path

import numpy as np


def load_apriltag_module():
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root))
    path = root / "scripts" / "a1088_build_apriltag_map.py"
    spec = importlib.util.spec_from_file_location("a1088_build_apriltag_map_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class A1088BuildAprilTagMapTests(unittest.TestCase):
    def test_triangulate_point_recovers_projected_world_point(self) -> None:
        tagmap = load_apriltag_module()
        camera_matrix = np.asarray(
            [[220.0, 0.0, 320.0], [0.0, 220.0, 240.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        left = np.eye(4, dtype=np.float64)
        right = np.eye(4, dtype=np.float64)
        right[0, 3] = -0.4
        point = np.asarray([0.2, -0.1, 4.0], dtype=np.float64)
        observations = [
            tagmap.CornerObservation(
                image_name="left.png",
                stream="left",
                timestamp=1.0,
                camera_matrix=camera_matrix,
                cam_from_world=left,
                xy=tagmap.project_world_point(point, left, camera_matrix),
            ),
            tagmap.CornerObservation(
                image_name="right.png",
                stream="right",
                timestamp=1.0,
                camera_matrix=camera_matrix,
                cam_from_world=right,
                xy=tagmap.project_world_point(point, right, camera_matrix),
            ),
        ]

        triangulated = tagmap.triangulate_corner(observations, max_reproj_px=1.0, min_observations=2)

        self.assertIsNotNone(triangulated)
        assert triangulated is not None
        np.testing.assert_allclose(triangulated.point, point, atol=1e-9)
        self.assertLess(triangulated.rmse_px, 1e-9)
        self.assertEqual(triangulated.observations_used, 2)

    def test_triangulate_point_rejects_single_bad_observation(self) -> None:
        tagmap = load_apriltag_module()
        camera_matrix = np.asarray(
            [[220.0, 0.0, 320.0], [0.0, 220.0, 240.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        point = np.asarray([0.2, -0.1, 4.0], dtype=np.float64)
        observations = []
        for idx, offset in enumerate([0.0, -0.2, -0.4, -0.6]):
            cam_from_world = np.eye(4, dtype=np.float64)
            cam_from_world[0, 3] = offset
            xy = tagmap.project_world_point(point, cam_from_world, camera_matrix)
            if idx == 3:
                xy = xy + np.asarray([60.0, -40.0], dtype=np.float64)
            observations.append(
                tagmap.CornerObservation(
                    image_name=f"view_{idx}.png",
                    stream="left",
                    timestamp=float(idx),
                    camera_matrix=camera_matrix,
                    cam_from_world=cam_from_world,
                    xy=xy,
                )
            )

        triangulated = tagmap.triangulate_corner(observations, max_reproj_px=2.0, min_observations=3)

        self.assertIsNotNone(triangulated)
        assert triangulated is not None
        np.testing.assert_allclose(triangulated.point, point, atol=1e-9)
        self.assertLess(triangulated.rmse_px, 1e-9)
        self.assertEqual(triangulated.observations_used, 3)


if __name__ == "__main__":
    unittest.main()
