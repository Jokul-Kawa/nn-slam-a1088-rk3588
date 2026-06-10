from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from a1088_room_mapping.dataset.schema import CaptureManifest
from a1088_room_mapping.dataset.writer import CaptureDatasetWriter
from a1088_room_mapping.image.undistort import (
    FovCameraCalibration,
    export_undistorted_capture,
    parse_a1088_calibration,
    undistort_fov_image,
)


def calibration_text(width: int = 5, height: int = 5) -> str:
    return f"""%YAML:1.0
cam0:
  intrinsics: [4.0, 4.0, 2.0, 2.0]
  distortion_coeffs: [0.5]
  resolution: [{width}, {height}]
  camera_model: pinhole
  distortion_model: fov
cam1:
  intrinsics: [4.0, 4.0, 2.0, 2.0]
  distortion_coeffs: [0.5]
  resolution: [{width}, {height}]
  camera_model: pinhole
  distortion_model: fov
"""


def test_parse_a1088_fov_calibration():
    cameras = parse_a1088_calibration(calibration_text())

    assert cameras["left"].fx == 4.0
    assert cameras["left"].omega == 0.5
    assert cameras["right"].width == 5
    assert cameras["right"].height == 5


def test_undistort_fov_image_preserves_center_pixel():
    image = np.arange(25, dtype=np.uint8).reshape((5, 5))
    camera = FovCameraCalibration(4.0, 4.0, 2.0, 2.0, 0.5, 5, 5)

    undistorted = undistort_fov_image(image, camera, focal_scale=2.0)

    assert undistorted.shape == image.shape
    assert undistorted[2, 2] == image[2, 2]


def test_export_undistorted_capture_writes_one_frame_per_second(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False),
    )
    writer.write_calibration(calibration_text(), "sdk=2.5.13\n")
    for timestamp in [1.0, 1.4, 2.1]:
        writer.write_frame("left", timestamp, timestamp, timestamp, np.full((5, 5), 80, dtype=np.uint8))
        writer.write_frame("right", timestamp, timestamp, timestamp, np.full((5, 5), 120, dtype=np.uint8))
    writer.write_pose(1.0, [0.0] * 32)
    writer.write_imu(1.0, [0.0] * 6)
    writer.write_vsync(1.0)
    writer.write_event(7, 1.0)
    writer.write_health({"queue_depth": 0, "dropped_items": 0, "write_failures": 0})
    writer.close(complete=True)

    result = export_undistorted_capture(tmp_path, fps=1.0)

    assert result.written_count == 4
    assert result.output_root == tmp_path / "undistorted_1fps"
    assert len(list((result.output_root / "images_left").glob("*.png"))) == 2
    assert len(list((result.output_root / "images_right").glob("*.png"))) == 2
    assert Image.open(next((result.output_root / "images_left").glob("*.png"))).mode == "L"
    assert (result.output_root / "metadata/undistorted_frames.csv").exists()
    calibration = yaml.safe_load((result.output_root / "calibration/undistorted_camera_params.yaml").read_text())
    assert calibration["camera_model"] == "PINHOLE"
    assert calibration["focal_scale"] == 1.0
    assert calibration["left"]["params"] == [4.0, 4.0, 2.0, 2.0]
