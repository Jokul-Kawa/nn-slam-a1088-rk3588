from __future__ import annotations

import unittest

import numpy as np

import a1088_stereo_vio_replay as replay


class StereoVioReplayTests(unittest.TestCase):
    def test_parse_stereo_extrinsic_from_yaml_text(self) -> None:
        yaml_text = """
stereo_extrinsics:
  convention: x_cam1 = R_cam1_cam0 * x_cam0 + t_cam1_cam0
  T_cam1_cam0:
  - - 1.0
    - 0.0
    - 0.0
    - -0.084
  - - 0.0
    - 1.0
    - 0.0
    - 0.001
  - - 0.0
    - 0.0
    - 1.0
    - 0.002
  - - 0.0
    - 0.0
    - 0.0
    - 1.0
"""
        transform = replay.parse_stereo_transform_yaml(yaml_text)

        np.testing.assert_allclose(transform[:3, :3], np.eye(3))
        np.testing.assert_allclose(transform[:3, 3], [-0.084, 0.001, 0.002])

    def test_select_relocalization_timestamps_uses_minimum_spacing(self) -> None:
        timestamps = np.asarray([0.0, 1.0, 2.9, 3.0, 5.9, 6.1, 9.2])

        selected = replay.select_relocalization_timestamps(timestamps, interval_s=3.0)

        np.testing.assert_allclose(selected, [0.0, 3.0, 6.1, 9.2])

    def test_undistort_fov_image_matches_stage2_prepare_remap(self) -> None:
        import cv2

        image = np.arange(48, dtype=np.uint8).reshape(6, 8)
        camera = replay.FovCameraCalibration(
            fx=5.2,
            fy=5.1,
            cx=3.6,
            cy=2.4,
            omega=0.89,
            width=8,
            height=6,
        )
        yy, xx = np.indices(image.shape, dtype=np.float32)
        xu = (xx - camera.cx) / camera.fx
        yu = (yy - camera.cy) / camera.fy
        ru = np.sqrt(xu * xu + yu * yu)
        scale = np.ones_like(ru, dtype=np.float32)
        mask = ru > 1e-8
        scale[mask] = (
            np.arctan(2.0 * ru[mask] * np.tan(camera.omega / 2.0))
            / (camera.omega * ru[mask])
        ).astype(np.float32)
        map_x = (camera.fx * xu * scale + camera.cx).astype(np.float32)
        map_y = (camera.fy * yu * scale + camera.cy).astype(np.float32)
        expected = cv2.remap(
            image,
            map_x,
            map_y,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=0,
        )

        actual = replay.undistort_fov_image(image, camera)

        np.testing.assert_array_equal(actual, expected)

    def test_right_camera_reprojection_verifies_left_camera_pose(self) -> None:
        object_points = np.asarray(
            [
                [0.0, 0.0, 4.0],
                [0.2, 0.1, 4.5],
                [-0.3, 0.1, 5.0],
                [0.1, -0.2, 3.8],
            ],
            dtype=np.float64,
        )
        left_cam_from_world = np.eye(4, dtype=np.float64)
        right_from_left = np.eye(4, dtype=np.float64)
        right_from_left[0, 3] = -0.1
        camera_matrix = np.asarray(
            [[200.0, 0.0, 320.0], [0.0, 200.0, 240.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        right_points = replay.project_points(
            object_points,
            right_from_left @ left_cam_from_world,
            camera_matrix,
        )

        rmse = replay.compute_reprojection_rmse(
            object_points,
            right_points,
            right_from_left @ left_cam_from_world,
            camera_matrix,
        )

        self.assertLess(rmse, 1e-9)

    def test_joint_stereo_refinement_uses_right_camera_observations(self) -> None:
        object_points = np.asarray(
            [
                [-0.8, -0.5, 4.0],
                [-0.2, -0.4, 4.4],
                [0.3, -0.3, 4.8],
                [0.9, -0.2, 5.2],
                [-0.7, 0.2, 4.2],
                [-0.1, 0.1, 4.7],
                [0.4, 0.2, 5.1],
                [0.8, 0.3, 5.5],
                [-0.5, 0.6, 4.6],
                [0.2, 0.7, 5.3],
            ],
            dtype=np.float64,
        )
        camera_matrix = np.asarray(
            [[240.0, 0.0, 320.0], [0.0, 240.0, 240.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        right_from_left = np.eye(4, dtype=np.float64)
        right_from_left[0, 3] = -0.12
        true_left_cam_from_world = np.eye(4, dtype=np.float64)
        initial_left_cam_from_world = np.eye(4, dtype=np.float64)
        initial_left_cam_from_world[:3, 3] = [0.05, -0.03, 0.08]

        left_points = replay.project_points(object_points, true_left_cam_from_world, camera_matrix)
        right_points = replay.project_points(
            object_points,
            right_from_left @ true_left_cam_from_world,
            camera_matrix,
        )
        initial_result = replay.StereoLocalizationResult(
            timestamp=1.0,
            left_cam_from_world=initial_left_cam_from_world,
            map_from_left_cam=np.linalg.inv(initial_left_cam_from_world),
            center=np.linalg.inv(initial_left_cam_from_world)[:3, 3],
            correspondences=len(object_points),
            left_inliers=len(object_points),
            left_rmse_px=replay.compute_reprojection_rmse(
                object_points,
                left_points,
                initial_left_cam_from_world,
                camera_matrix,
            ),
            right_rmse_px=None,
            right_checked_points=0,
        )
        before = replay.compute_stereo_reprojection_rmse(
            initial_left_cam_from_world,
            object_points,
            left_points,
            object_points,
            right_points,
            right_from_left,
            camera_matrix,
            camera_matrix,
        )

        refined = replay.refine_stereo_pose_joint(
            initial_result,
            object_points,
            left_points,
            object_points,
            right_points,
            right_from_left,
            camera_matrix,
            camera_matrix,
        )
        after = replay.compute_stereo_reprojection_rmse(
            refined.left_cam_from_world,
            object_points,
            left_points,
            object_points,
            right_points,
            right_from_left,
            camera_matrix,
            camera_matrix,
        )

        self.assertLess(after, before * 0.1)
        self.assertLess(refined.left_rmse_px, initial_result.left_rmse_px)
        self.assertLess(refined.right_rmse_px, before)
        np.testing.assert_allclose(refined.left_cam_from_world, true_left_cam_from_world, atol=1e-6)

    def test_scale_pose_translation_converts_vio_meters_to_map_units(self) -> None:
        pose = replay.PoseSample(timestamp=1.0, transform=np.eye(4, dtype=np.float64))
        pose.transform[:3, 3] = [2.0, -0.5, 1.0]

        scaled = replay.scale_pose_translation(pose, translation_scale=4.0)

        self.assertEqual(scaled.timestamp, pose.timestamp)
        np.testing.assert_allclose(scaled.transform[:3, :3], pose.transform[:3, :3])
        np.testing.assert_allclose(scaled.transform[:3, 3], [8.0, -2.0, 4.0])

    def test_map_from_vio_transform_scales_vio_translation_before_alignment(self) -> None:
        localization = replay.StereoLocalizationResult(
            timestamp=1.0,
            left_cam_from_world=np.eye(4, dtype=np.float64),
            map_from_left_cam=np.eye(4, dtype=np.float64),
            center=np.zeros(3, dtype=np.float64),
            correspondences=8,
            left_inliers=8,
            left_rmse_px=1.0,
            right_rmse_px=1.0,
            right_checked_points=8,
        )
        vio_pose = replay.PoseSample(timestamp=1.0, transform=np.eye(4, dtype=np.float64))
        vio_pose.transform[:3, 3] = [2.0, 0.0, 0.0]

        map_from_vio = replay.map_from_vio_transform(localization, vio_pose, vio_translation_scale=4.0)

        np.testing.assert_allclose(map_from_vio[:3, 3], [-8.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
