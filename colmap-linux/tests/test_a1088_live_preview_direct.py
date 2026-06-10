from __future__ import annotations

import importlib.util
import argparse
import socket
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np


def load_live_preview_module():
    path = Path(__file__).resolve().parents[1] / "scripts" / "a1088_live_preview.py"
    spec = importlib.util.spec_from_file_location("a1088_live_preview_direct", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class A1088LivePreviewDirectTests(unittest.TestCase):
    def test_pose_payload_to_sample_uses_sdk_column_major_transform(self) -> None:
        live = load_live_preview_module()
        payload = np.arange(32, dtype=np.float32)

        sample = live.pose_payload_to_sample(payload, timestamp=12.5)

        np.testing.assert_allclose(sample.transform, payload[:16].reshape((4, 4), order="F"))
        self.assertEqual(sample.timestamp, 12.5)

    def test_map_alignment_transforms_latest_vio_pose_to_map_frame(self) -> None:
        live = load_live_preview_module()
        alignment = live.LiveMapAlignment()
        map_from_vio = np.eye(4, dtype=np.float64)
        map_from_vio[:3, 3] = [1.0, 2.0, 3.0]
        vio_pose = np.eye(4, dtype=np.float64)
        vio_pose[:3, 3] = [0.5, -1.0, 2.0]

        alignment.update(map_from_vio)
        point = alignment.transform(vio_pose)

        np.testing.assert_allclose(point, [1.5, 1.0, 5.0])

    def test_map_alignment_returns_full_map_pose_for_viewer_heading(self) -> None:
        live = load_live_preview_module()
        alignment = live.LiveMapAlignment(vio_translation_scale=2.0)
        map_from_vio = np.eye(4, dtype=np.float64)
        map_from_vio[:3, 3] = [1.0, 2.0, 3.0]
        vio_pose = np.eye(4, dtype=np.float64)
        vio_pose[:3, :3] = np.asarray(
            [
                [0.0, -1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        vio_pose[:3, 3] = [0.5, -1.0, 2.0]

        alignment.update(map_from_vio)
        pose = alignment.transform_pose(vio_pose)

        self.assertIsNotNone(pose)
        assert pose is not None
        np.testing.assert_allclose(pose[:3, 3], [2.0, 0.0, 7.0])
        np.testing.assert_allclose(pose[:3, :3], vio_pose[:3, :3])

    def test_map_alignment_scales_vio_translation_to_map_units(self) -> None:
        live = load_live_preview_module()
        alignment = live.LiveMapAlignment(vio_translation_scale=4.0)
        map_from_vio = np.eye(4, dtype=np.float64)
        vio_pose = np.eye(4, dtype=np.float64)
        vio_pose[:3, 3] = [2.0, -0.5, 1.0]

        alignment.update(map_from_vio)
        point = alignment.transform(vio_pose)

        np.testing.assert_allclose(point, [8.0, -2.0, 4.0])

    def test_alignment_diagnostics_report_absolute_and_delta_motion(self) -> None:
        live = load_live_preview_module()
        previous = np.eye(4, dtype=np.float64)
        previous[:3, 3] = [1.0, 2.0, 3.0]
        current = np.eye(4, dtype=np.float64)
        current[:3, :3] = np.asarray(
            [
                [0.0, -1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        current[:3, 3] = [4.0, 6.0, 3.0]

        diagnostics = live.alignment_diagnostics(current, previous)

        self.assertAlmostEqual(diagnostics.translation[0], 4.0)
        self.assertAlmostEqual(diagnostics.translation[1], 6.0)
        self.assertAlmostEqual(diagnostics.translation[2], 3.0)
        self.assertAlmostEqual(diagnostics.rotation_deg, 90.0)
        self.assertAlmostEqual(diagnostics.delta_translation_m, 5.0)
        self.assertAlmostEqual(diagnostics.delta_rotation_deg, 90.0)

    def test_alignment_diagnostics_leave_delta_empty_without_previous_lock(self) -> None:
        live = load_live_preview_module()
        current = np.eye(4, dtype=np.float64)

        diagnostics = live.alignment_diagnostics(current, None)

        self.assertTrue(np.isnan(diagnostics.delta_translation_m))
        self.assertTrue(np.isnan(diagnostics.delta_rotation_deg))

    def test_default_output_paths_do_not_write_images(self) -> None:
        live = load_live_preview_module()
        output_dir = Path("/tmp/a1088-live-test")

        paths = live.default_output_paths(output_dir)

        self.assertEqual(paths.trajectory_csv, output_dir / "trajectory_map.csv")
        self.assertEqual(paths.corrections_csv, output_dir / "corrections.csv")
        self.assertEqual(paths.summary_txt, output_dir / "summary.txt")
        serialized = "\n".join(str(path) for path in paths)
        self.assertNotIn("images", serialized)
        self.assertFalse(any(serialized.endswith(ext) for ext in [".png", ".jpg", ".jpeg", ".pgm"]))

    def test_default_relocalize_interval_is_once_per_second(self) -> None:
        live = load_live_preview_module()

        with patch.object(sys, "argv", ["a1088_live_preview.py"]):
            args = live.parse_args()

        self.assertEqual(args.relocalize_interval_s, 1.0)

    def test_default_dense_ply_uses_glass_reprojected_map(self) -> None:
        live = load_live_preview_module()

        with patch.object(sys, "argv", ["a1088_live_preview.py"]):
            args = live.parse_args()

        self.assertEqual(
            args.dense_ply.name,
            "room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply",
        )

    def test_default_localizer_uses_apriltag_map(self) -> None:
        live = load_live_preview_module()

        with patch.object(sys, "argv", ["a1088_live_preview.py"]):
            args = live.parse_args()

        self.assertEqual(args.localizer, "apriltag")
        self.assertEqual(args.apriltag_map.name, "apriltag_map_poses.yaml")

    def test_default_usb_device_check_is_disabled_because_a1088_ids_vary(self) -> None:
        live = load_live_preview_module()

        with patch.object(sys, "argv", ["a1088_live_preview.py"]):
            args = live.parse_args()

        self.assertEqual(args.require_usb_device, "")

    def test_usb_device_check_reports_missing_a1088(self) -> None:
        live = load_live_preview_module()

        error = live.check_required_usb_device(
            "0906:5678",
            lsusb_output="Bus 003 Device 002: ID 30c9:0044 HP HD Camera\n",
        )

        self.assertIn("0906:5678", error)
        self.assertIn("lsusb", error)

    def test_usb_device_check_accepts_present_device_and_empty_requirement(self) -> None:
        live = load_live_preview_module()

        self.assertIsNone(
            live.check_required_usb_device(
                "0906:5678",
                lsusb_output="Bus 001 Device 004: ID 0906:5678 A1088\n",
            )
        )
        self.assertIsNone(live.check_required_usb_device("", lsusb_output=""))

    def test_bridge_reader_records_sdk_producer_error_and_stops_state(self) -> None:
        live = load_live_preview_module()
        state = live.LiveState()
        parent, child = socket.socketpair()
        reader = threading.Thread(target=live.bridge_reader, args=(child, state))
        reader.start()

        live.send_bridge_message(parent, ("producer_error", "carina_a1088_init failed: -1"))
        reader.join(timeout=2.0)
        parent.close()
        child.close()

        self.assertFalse(state.is_running())
        self.assertEqual(state.sdk_error, "carina_a1088_init failed: -1")

    def test_run_live_exits_before_map_and_viewer_when_sdk_init_fails(self) -> None:
        live = load_live_preview_module()
        live.STATE = live.LiveState()
        parent, child = socket.socketpair()
        process = Mock()
        process.poll.return_value = 1
        process.wait.return_value = 1

        def send_error() -> None:
            live.send_bridge_message(parent, ("producer_started",))
            live.send_bridge_message(parent, ("producer_error", "carina_a1088_init failed: -1"))
            parent.close()

        with tempfile.TemporaryDirectory() as tmp:
            output_dir = Path(tmp) / "run"
            args = argparse.Namespace(
                output_dir=output_dir,
                require_usb_device="",
                localizer="apriltag",
                apriltag_map=Path("unused_tag_map.yaml"),
                dense_ply=Path("unused_dense.ply"),
                opencv_threads=1,
                sdk_startup_timeout_s=1.0,
            )
            sender = threading.Thread(target=send_error)
            sender.start()
            try:
                with patch.object(live, "ensure_sdk_library_path"), patch.object(
                    live, "configure_opencv_threads"
                ), patch.object(live, "start_sdk_producer", return_value=(process, child)), patch.object(
                    live, "build_runtime_localization", side_effect=AssertionError("must not load map")
                ), patch.object(
                    live.stage3, "Open3DViewer", side_effect=AssertionError("must not open viewer")
                ):
                    result = live.run_live(args)
            finally:
                sender.join(timeout=2.0)
                child.close()

            self.assertEqual(result, 2)
            self.assertIn("sdk_error: carina_a1088_init failed: -1", (output_dir / "summary.txt").read_text())

    def test_apriltag_runtime_does_not_load_colmap_descriptor_map(self) -> None:
        live = load_live_preview_module()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            tag_map = root / "apriltag_map_poses.yaml"
            raw_calibration = root / "a1088_cam_param_raw.yaml"
            tag_map.write_text(
                """
map_units_per_meter: 4.0
dictionary: 36h11
tags:
- tag_id: 1
  corners_colmap:
    0: [0.0, 0.0, 4.0]
    1: [1.0, 0.0, 4.0]
    2: [1.0, 1.0, 4.0]
    3: [0.0, 1.0, 4.0]
""",
                encoding="utf-8",
            )
            raw_calibration.write_text(
                """
%YAML:1.0
cam0:
  T_cam_imu: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
  intrinsics: [200, 200, 320, 240]
  distortion_coeffs: [0.8]
  resolution: [640, 480]
  camera_model: pinhole
  distortion_model: fov
cam1:
  T_cn_cnm1: [1, 0, 0, -0.084, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
  intrinsics: [200, 200, 320, 240]
  distortion_coeffs: [0.8]
  resolution: [640, 480]
  camera_model: pinhole
  distortion_model: fov
""",
                encoding="utf-8",
            )

            args = type(
                "Args",
                (),
                {
                    "localizer": "apriltag",
                    "apriltag_map": tag_map,
                    "raw_calibration": raw_calibration,
                    "stage2_dir": root,
                },
            )()
            with patch.object(live.stage3, "load_stage3_map", side_effect=AssertionError("must not load COLMAP map")):
                runtime = live.build_runtime_localization(args)

        self.assertEqual(runtime.name, "apriltag")
        self.assertEqual(runtime.map_units_per_meter, 4.0)


if __name__ == "__main__":
    unittest.main()
