from __future__ import annotations

import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np


def load_stage3_viewer_module():
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root))
    path = root / "a1088_live_stage3_viewer.py"
    spec = importlib.util.spec_from_file_location("a1088_live_stage3_viewer_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class A1088LiveStage3ViewerTests(unittest.TestCase):
    def test_default_relocalize_interval_is_once_per_second(self) -> None:
        viewer = load_stage3_viewer_module()

        with patch.object(sys, "argv", ["a1088_live_stage3_viewer.py"]):
            args = viewer.parse_args()

        self.assertEqual(args.relocalize_interval_s, 1.0)

    def test_default_dense_ply_uses_glass_reprojected_map(self) -> None:
        viewer = load_stage3_viewer_module()

        with patch.object(sys, "argv", ["a1088_live_stage3_viewer.py"]):
            args = viewer.parse_args()

        self.assertEqual(
            args.dense_ply.name,
            "room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply",
        )

    def test_rotation_matrix_between_vectors_aligns_z_axis_to_direction(self) -> None:
        viewer = load_stage3_viewer_module()

        rotation = viewer.rotation_matrix_between_vectors(
            np.asarray([0.0, 0.0, 1.0]),
            np.asarray([1.0, 0.0, 0.0]),
        )

        np.testing.assert_allclose(rotation @ np.asarray([0.0, 0.0, 1.0]), [1.0, 0.0, 0.0], atol=1e-9)

    def test_sample_trajectory_points_keeps_last_point_and_caps_segments(self) -> None:
        viewer = load_stage3_viewer_module()
        points = np.asarray([[float(idx), 0.0, 0.0] for idx in range(11)], dtype=np.float64)

        sampled = viewer.sample_trajectory_points(points, max_segments=3)

        self.assertLessEqual(len(sampled) - 1, 3)
        np.testing.assert_allclose(sampled[-1], points[-1])

    def test_trajectory_line_geometry_adds_same_color_arrow_lines(self) -> None:
        viewer = load_stage3_viewer_module()
        points = np.asarray([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=np.float64)

        render_points, lines, colors = viewer.build_trajectory_line_geometry(points, np.asarray([0.0, 1.0, 0.0]))

        self.assertEqual(render_points.shape, (5, 3))
        self.assertEqual(lines.shape, (4, 2))
        np.testing.assert_array_equal(lines[0], [0, 1])
        np.testing.assert_allclose(colors, np.tile(viewer.TRAJECTORY_COLOR.reshape(1, 3), (4, 1)))

    def test_heading_arrow_is_bright_yellow_and_thicker_than_path(self) -> None:
        viewer = load_stage3_viewer_module()

        np.testing.assert_allclose(viewer.HEADING_ARROW_COLOR, [1.0, 0.88, 0.02], atol=1e-9)
        np.testing.assert_allclose(viewer.HEADING_ARROW_HIGHLIGHT_COLOR, [1.0, 1.0, 0.35], atol=1e-9)
        self.assertGreater(np.linalg.norm(viewer.HEADING_ARROW_COLOR - viewer.TRAJECTORY_COLOR), 0.9)
        self.assertGreater(viewer.HEADING_ARROW_SHAFT_RADIUS, viewer.TRAJECTORY_TUBE_RADIUS)
        self.assertGreater(viewer.HEADING_ARROW_TIP_RADIUS, viewer.HEADING_ARROW_SHAFT_RADIUS * 2.0)

    def test_map_pose_forward_direction_uses_camera_z_axis(self) -> None:
        viewer = load_stage3_viewer_module()
        pose = np.eye(4, dtype=np.float64)
        pose[:3, :3] = viewer.rotation_matrix_between_vectors(
            np.asarray([0.0, 0.0, 1.0]),
            np.asarray([0.0, 1.0, 0.0]),
        )

        direction = viewer.map_pose_forward_direction(pose, viewer.viewer_forward_axis("camera-z"))
        flipped = viewer.map_pose_forward_direction(pose, viewer.viewer_forward_axis("camera-minus-z"))

        np.testing.assert_allclose(direction, [0.0, 1.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(flipped, [0.0, -1.0, 0.0], atol=1e-9)

    def test_viewer_heading_deadband_keeps_small_stationary_jitter_stable(self) -> None:
        viewer = load_stage3_viewer_module()
        instance = object.__new__(viewer.Open3DViewer)
        instance._last_heading_direction = None

        first = instance._stable_heading_direction(np.asarray([1.0, 0.0, 0.0]))
        small_jitter = instance._stable_heading_direction(np.asarray([1.0, 0.01, 0.0]))
        real_turn = instance._stable_heading_direction(np.asarray([0.0, 1.0, 0.0]))

        np.testing.assert_allclose(first, [1.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(small_jitter, [1.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(real_turn, [0.0, 1.0, 0.0], atol=1e-9)

    def test_stereo_map_lock_requires_joint_refined_pose(self) -> None:
        viewer = load_stage3_viewer_module()
        result = SimpleNamespace(
            left_inliers=40,
            left_rmse_px=2.0,
            right_checked_points=20,
            right_rmse_px=3.0,
            stereo_joint_refined=False,
        )
        stage3_map = SimpleNamespace(
            left_index=object(),
            right_index=object(),
            left_camera_matrix=np.eye(3),
            right_camera_matrix=np.eye(3),
            right_from_left=np.eye(4),
        )

        with (
            patch.object(viewer.replay, "sift_keypoints_and_descriptors", return_value=(np.zeros((0, 2)), np.zeros((0, 128)))),
            patch.object(
                viewer.replay,
                "solve_left_pnp",
                return_value=(result, np.zeros((40, 3)), np.zeros((40, 2)), np.arange(40)),
            ),
            patch.object(viewer.replay, "verify_right_reprojection", return_value=result),
        ):
            _result, quality = viewer.localize_stereo_pair(
                stage3_map,
                timestamp=1.0,
                left_undistorted=np.zeros((10, 10), dtype=np.uint8),
                right_undistorted=np.zeros((10, 10), dtype=np.uint8),
                min_inliers=30,
                max_left_rmse_px=3.0,
                min_right_points=8,
                max_right_rmse_px=12.0,
                max_right_match_distance_px=12.0,
                ratio=0.78,
            )

        self.assertFalse(quality.stereo_ok)
        self.assertEqual(quality.label, "LEFT_PNP_ONLY")


if __name__ == "__main__":
    unittest.main()
