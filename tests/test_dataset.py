from pathlib import Path

import numpy as np

from a1088_room_mapping.dataset.health import CaptureHealth
from a1088_room_mapping.dataset.schema import CaptureManifest
from a1088_room_mapping.dataset.validator import validate_dataset
from a1088_room_mapping.dataset.writer import CaptureDatasetWriter
from a1088_room_mapping.image.pgm import read_pgm, write_pgm


def test_pgm_round_trip(tmp_path: Path):
    image = np.array([[0, 1], [254, 255]], dtype=np.uint8)
    path = tmp_path / "frame.pgm"
    write_pgm(path, image)
    assert path.read_bytes().startswith(b"P5\n2 2\n255\n")
    assert read_pgm(path).tolist() == image.tolist()


def test_writer_records_all_first_phase_streams_and_validator_passes(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest(
            dataset_id="capture_test",
            sdk_path="carina_SDK_2.5.13/Ubuntu20.04/x86_64",
            tag_family="tag36h11",
            tag_outer_black_edge_m=0.45,
            primary_left_stream="img0",
            complete=False,
        ),
    )
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    writer.write_frame("left", 1.0, 2.0, 3.0, np.zeros((2, 2), dtype=np.uint8))
    writer.write_frame("right", 1.0, 2.0, 3.0, np.ones((2, 2), dtype=np.uint8))
    writer.write_pose(1.0, [0.0] * 32)
    writer.write_imu(1.0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    writer.write_vsync(1.0)
    writer.write_event(7, 1.0)
    writer.write_feature_observation(
        {
            "sdk_timestamp": 1.0,
            "camera_index": 0,
            "feature_type": "ORB",
            "x": 10.0,
            "y": 20.0,
            "id": 99,
            "descriptor_hex": "00" * 32,
        }
    )
    writer.write_health({"queue_depth": 0, "dropped_items": 0, "write_failures": 0})
    writer.close(complete=True)
    result = validate_dataset(tmp_path)
    assert result.ok, result.errors
    assert (tmp_path / "metadata/imu.csv").exists()
    assert (tmp_path / "metadata/vsync.csv").exists()
    assert (tmp_path / "features/orb_lk.jsonl").read_text().strip()


def test_validator_fails_when_referenced_image_missing(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False),
    )
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    writer.write_frame("left", 1.0, 1.0, 1.0, np.zeros((2, 2), dtype=np.uint8))
    writer.close(complete=True)
    (tmp_path / "images_left_raw/000001_1.000000.pgm").unlink()
    result = validate_dataset(tmp_path)
    assert not result.ok
    assert "missing referenced image" in result.errors[0]


def test_validator_rejects_complete_capture_without_both_stereo_streams(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False),
    )
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    writer.write_frame("left", 1.0, 1.0, 1.0, np.zeros((2, 2), dtype=np.uint8))
    writer.write_pose(1.0, [0.0] * 32)
    writer.write_imu(1.0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    writer.write_vsync(1.0)
    writer.write_event(7, 1.0)
    writer.write_health({"queue_depth": 0, "dropped_items": 0, "write_failures": 0})
    writer.close(complete=True)

    result = validate_dataset(tmp_path)

    assert not result.ok
    assert "complete capture must contain at least one right frame" in result.errors


def test_validator_rejects_frame_dimension_mismatch(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False),
    )
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    left = writer.write_frame("left", 1.0, 1.0, 1.0, np.zeros((2, 2), dtype=np.uint8))
    writer.write_frame("right", 1.0, 1.0, 1.0, np.ones((2, 2), dtype=np.uint8))
    writer.write_pose(1.0, [0.0] * 32)
    writer.write_imu(1.0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    writer.write_vsync(1.0)
    writer.write_event(7, 1.0)
    writer.write_health({"queue_depth": 0, "dropped_items": 0, "write_failures": 0})
    writer.close(complete=True)
    write_pgm(tmp_path / left.relative_path, np.zeros((1, 3), dtype=np.uint8))

    result = validate_dataset(tmp_path)

    assert not result.ok
    assert f"frame {left.frame_id} dimension mismatch: frames.csv=2x2 pgm=3x1" in result.errors


def test_validator_rejects_bad_sensor_rows_and_write_health_failures(tmp_path: Path):
    writer = CaptureDatasetWriter(
        tmp_path,
        CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False),
    )
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    writer.write_frame("left", 1.0, 1.0, 1.0, np.zeros((2, 2), dtype=np.uint8))
    writer.write_frame("right", 1.0, 1.0, 1.0, np.ones((2, 2), dtype=np.uint8))
    writer.write_pose(1.0, [0.0] * 32)
    writer.write_imu(1.0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    writer.write_vsync(1.0)
    writer.write_event(7, 1.0)
    writer.write_health({"queue_depth": 0, "dropped_items": 2, "write_failures": 1})
    writer.close(complete=True)
    (tmp_path / "metadata/poses.csv").write_text("sdk_timestamp,pose_0\n1.000000,0\n")
    (tmp_path / "metadata/imu.csv").write_text("sdk_timestamp,accel_x\n1.000000,0\n")

    result = validate_dataset(tmp_path)

    assert not result.ok
    assert "metadata/poses.csv row 2 must contain 33 columns, got 2" in result.errors
    assert "metadata/imu.csv row 2 must contain 7 columns, got 2" in result.errors
    assert "metadata/write_health.csv row 2 reports dropped_items=2" in result.errors
    assert "metadata/write_health.csv row 2 reports write_failures=1" in result.errors


def test_health_marks_abort_for_queue_or_disk_failure():
    health = CaptureHealth(max_queue_depth=2, min_disk_free_bytes=1024)
    health.record_frame("left", 1.0, queue_depth=3, disk_free_bytes=2048)
    health.record_write_failure("disk write failed")
    snapshot = health.snapshot()
    assert snapshot["queue_overflows"] == 1
    assert snapshot["write_failures"] == 1
    assert snapshot["should_abort"] is True
