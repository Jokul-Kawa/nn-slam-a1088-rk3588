from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Dict, Iterable

import numpy as np
import yaml

from a1088_room_mapping.dataset.schema import CaptureManifest, FrameRecord
from a1088_room_mapping.image.pgm import write_pgm


class CaptureDatasetWriter:
    def __init__(self, root: Path, manifest: CaptureManifest) -> None:
        self.root = Path(root)
        self.manifest = manifest
        self.frame_id = 0
        self.root.mkdir(parents=True, exist_ok=True)
        for relative in [
            "calibration",
            "images_left_raw",
            "images_right_raw",
            "metadata",
            "features",
            "tags",
            "logs",
        ]:
            (self.root / relative).mkdir(parents=True, exist_ok=True)

        self._frames_file = (self.root / "metadata/frames.csv").open("w", newline="")
        self._frames_writer = csv.DictWriter(
            self._frames_file,
            fieldnames=[
                "frame_id",
                "stream",
                "sdk_timestamp",
                "host_receive_time",
                "host_write_time",
                "width",
                "height",
                "relative_path",
                "status",
            ],
        )
        self._frames_writer.writeheader()

        self._poses_file = (self.root / "metadata/poses.csv").open("w", newline="")
        self._poses_writer = csv.writer(self._poses_file)
        self._poses_writer.writerow(["sdk_timestamp"] + [f"pose_{index}" for index in range(32)])

        self._imu_file = (self.root / "metadata/imu.csv").open("w", newline="")
        self._imu_writer = csv.writer(self._imu_file)
        self._imu_writer.writerow(["sdk_timestamp", "accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"])

        self._vsync_file = (self.root / "metadata/vsync.csv").open("w", newline="")
        self._vsync_writer = csv.writer(self._vsync_file)
        self._vsync_writer.writerow(["sdk_timestamp"])

        self._events_file = (self.root / "metadata/events.csv").open("w", newline="")
        self._events_writer = csv.writer(self._events_file)
        self._events_writer.writerow(["sdk_timestamp", "event"])

        self._health_file = (self.root / "metadata/write_health.csv").open("w", newline="")
        self._health_writer = csv.DictWriter(self._health_file, fieldnames=["queue_depth", "dropped_items", "write_failures"])
        self._health_writer.writeheader()

        self._features_file = (self.root / "features/orb_lk.jsonl").open("w")
        self._write_manifest(complete=manifest.complete)

    def write_calibration(self, raw_cam_param: str, sdk_versions: str) -> None:
        (self.root / "calibration/a1088_cam_param_raw.yaml").write_text(raw_cam_param)
        (self.root / "calibration/sdk_versions.txt").write_text(sdk_versions)

    def write_frame(
        self,
        stream: str,
        sdk_timestamp: float,
        host_receive_time: float,
        host_write_time: float,
        image: np.ndarray,
    ) -> FrameRecord:
        if stream not in {"left", "right"}:
            raise ValueError(f"Unsupported stream: {stream}")
        self.frame_id += 1
        folder = "images_left_raw" if stream == "left" else "images_right_raw"
        filename = f"{self.frame_id:06d}_{sdk_timestamp:.6f}.pgm"
        relative_path = f"{folder}/{filename}"
        write_pgm(self.root / relative_path, image)
        height, width = image.shape
        record = FrameRecord(
            frame_id=self.frame_id,
            stream=stream,
            sdk_timestamp=sdk_timestamp,
            host_receive_time=host_receive_time,
            host_write_time=host_write_time,
            width=width,
            height=height,
            relative_path=relative_path,
            status="written",
        )
        self._frames_writer.writerow(record.to_csv_row())
        self._frames_file.flush()
        return record

    def write_pose(self, sdk_timestamp: float, pose32: Iterable[float]) -> None:
        values = [float(value) for value in pose32]
        if len(values) != 32:
            raise ValueError("A1088 pose payload must contain 32 floats")
        self._poses_writer.writerow([f"{sdk_timestamp:.6f}"] + [f"{value:.9g}" for value in values])
        self._poses_file.flush()

    def write_imu(self, sdk_timestamp: float, imu6: Iterable[float]) -> None:
        values = [float(value) for value in imu6]
        if len(values) != 6:
            raise ValueError("A1088 IMU payload must contain 6 floats")
        self._imu_writer.writerow([f"{sdk_timestamp:.6f}"] + [f"{value:.9g}" for value in values])
        self._imu_file.flush()

    def write_vsync(self, sdk_timestamp: float) -> None:
        self._vsync_writer.writerow([f"{sdk_timestamp:.6f}"])
        self._vsync_file.flush()

    def write_event(self, event: int, sdk_timestamp: float) -> None:
        self._events_writer.writerow([f"{sdk_timestamp:.6f}", str(int(event))])
        self._events_file.flush()

    def write_feature_observation(self, record: Dict[str, object]) -> None:
        self._features_file.write(json.dumps(record, sort_keys=True) + "\n")
        self._features_file.flush()

    def write_health(self, snapshot: Dict[str, object]) -> None:
        self._health_writer.writerow(
            {
                "queue_depth": str(snapshot.get("queue_depth", 0)),
                "dropped_items": str(snapshot.get("dropped_items", 0)),
                "write_failures": str(snapshot.get("write_failures", 0)),
            }
        )
        self._health_file.flush()

    def close(self, complete: bool) -> None:
        for handle in [
            self._frames_file,
            self._poses_file,
            self._imu_file,
            self._vsync_file,
            self._events_file,
            self._health_file,
            self._features_file,
        ]:
            handle.close()
        self._write_manifest(complete=complete)

    def _write_manifest(self, complete: bool) -> None:
        data = self.manifest.to_dict()
        data["complete"] = complete
        (self.root / "manifest.yaml").write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=True))
