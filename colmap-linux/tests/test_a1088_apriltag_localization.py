from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

import a1088_apriltag_localization as tagloc
import a1088_stereo_vio_replay as replay


class A1088AprilTagLocalizationTests(unittest.TestCase):
    def test_load_apriltag_map_reads_scale_and_corners(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "apriltag_map_poses.yaml"
            path.write_text(
                """
map_units_per_meter: 4.5
tags:
- tag_id: 7
  corners_colmap:
    0: [0.0, 0.0, 4.0]
    1: [1.0, 0.0, 4.0]
    2: [1.0, 1.0, 4.0]
    3: [0.0, 1.0, 4.0]
""",
                encoding="utf-8",
            )

            tag_map = tagloc.load_apriltag_map(path)

        self.assertEqual(tag_map.map_units_per_meter, 4.5)
        self.assertIn(7, tag_map.tags)
        np.testing.assert_allclose(tag_map.tags[7].corners[2], [1.0, 1.0, 4.0])

    def test_localize_from_detected_tags_uses_left_and_right_corners(self) -> None:
        camera_matrix = np.asarray(
            [[240.0, 0.0, 320.0], [0.0, 240.0, 240.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        right_from_left = np.eye(4, dtype=np.float64)
        right_from_left[0, 3] = -0.35
        true_left_cam_from_map = np.eye(4, dtype=np.float64)
        true_left_cam_from_map[:3, 3] = [0.12, -0.04, 0.2]
        tag_map = tagloc.AprilTagMap(
            tags={
                1: tagloc.AprilTagLandmark(
                    tag_id=1,
                    corners={
                        0: np.asarray([-0.5, -0.5, 4.0], dtype=np.float64),
                        1: np.asarray([0.5, -0.5, 4.0], dtype=np.float64),
                        2: np.asarray([0.5, 0.5, 4.0], dtype=np.float64),
                        3: np.asarray([-0.5, 0.5, 4.0], dtype=np.float64),
                    },
                ),
                2: tagloc.AprilTagLandmark(
                    tag_id=2,
                    corners={
                        0: np.asarray([-0.4, 1.1, 4.8], dtype=np.float64),
                        1: np.asarray([0.6, 1.1, 4.8], dtype=np.float64),
                        2: np.asarray([0.6, 2.1, 5.2], dtype=np.float64),
                        3: np.asarray([-0.4, 2.1, 5.2], dtype=np.float64),
                    },
                ),
            },
            map_units_per_meter=4.0,
            dictionary="36h11",
        )

        left_detections = []
        right_detections = []
        for tag_id, landmark in tag_map.tags.items():
            points = np.asarray([landmark.corners[idx] for idx in range(4)], dtype=np.float64)
            left_detections.append(
                tagloc.DetectedTag(
                    tag_id=tag_id,
                    corners=replay.project_points(points, true_left_cam_from_map, camera_matrix),
                )
            )
            right_detections.append(
                tagloc.DetectedTag(
                    tag_id=tag_id,
                    corners=replay.project_points(points, right_from_left @ true_left_cam_from_map, camera_matrix),
                )
            )

        result, quality = tagloc.localize_from_detected_tags(
            tag_map,
            timestamp=1.0,
            left_detections=left_detections,
            right_detections=right_detections,
            left_camera_matrix=camera_matrix,
            right_camera_matrix=camera_matrix,
            right_from_left=right_from_left,
            min_left_corners=6,
            min_right_corners=4,
            max_left_rmse_px=1.0,
            max_right_rmse_px=1.0,
            ransac_reproj_px=2.0,
        )

        self.assertTrue(quality.stereo_ok)
        self.assertEqual(quality.label, "TAG_STEREO_LOCK")
        self.assertEqual(quality.tag_ids, (1, 2))
        self.assertIsNotNone(result)
        assert result is not None
        np.testing.assert_allclose(result.left_cam_from_world, true_left_cam_from_map, atol=1e-6)
        self.assertLess(result.left_rmse_px, 1e-6)
        self.assertLess(result.right_rmse_px, 1e-6)

    def test_stage2_first_stereo_pair_localizes_from_real_tags(self) -> None:
        import cv2

        root = Path(__file__).resolve().parents[1]
        stage2 = root / "data/room_full_180s_20260603_165000_stage2_stereo"
        tag_map_path = stage2 / "tags/apriltag_map_poses.yaml"
        if not tag_map_path.exists():
            self.skipTest("offline AprilTag map has not been generated")
        tag_map = tagloc.load_apriltag_map(tag_map_path)
        calibration_text = (stage2 / "calibration/undistorted_pinhole.yaml").read_text(encoding="utf-8")
        calibration = yaml.safe_load("\n".join(line for line in calibration_text.splitlines() if not line.startswith("%YAML")))

        def camera_matrix(camera_key: str) -> np.ndarray:
            fx, fy, cx, cy = [float(value) for value in calibration[camera_key]["intrinsics"]]
            return np.asarray([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)

        right_from_left = replay.parse_stereo_transform_yaml(calibration_text)
        right_from_left[:3, 3] *= tag_map.map_units_per_meter
        localizer = tagloc.StereoAprilTagLocalizer(
            tag_map,
            camera_matrix("cam0"),
            camera_matrix("cam1"),
            right_from_left,
        )
        left_path = stage2 / "images_undistorted/left/left_000001_172885.981900.png"
        right_path = stage2 / "images_undistorted/right/right_000002_172885.981900.png"
        if not left_path.exists() or not right_path.exists():
            self.skipTest("offline undistorted stereo sample images are not available")
        left = cv2.imread(str(left_path), cv2.IMREAD_GRAYSCALE)
        right = cv2.imread(str(right_path), cv2.IMREAD_GRAYSCALE)
        if left is None or right is None:
            self.skipTest("offline undistorted stereo sample images could not be read")

        result, quality = localizer.localize(
            172885.9819,
            left,
            right,
            min_left_corners=8,
            min_right_corners=4,
            max_left_rmse_px=5.0,
            max_right_rmse_px=8.0,
            ransac_reproj_px=6.0,
        )

        self.assertEqual(quality.label, "TAG_STEREO_LOCK")
        self.assertEqual(quality.tag_ids, (21, 32, 56))
        self.assertIsNotNone(result)
        assert result is not None
        self.assertLess(result.left_rmse_px, 1.0)
        self.assertLess(result.right_rmse_px, 1.0)


if __name__ == "__main__":
    unittest.main()
