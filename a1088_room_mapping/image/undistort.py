from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List

import numpy as np
import yaml
from PIL import Image

from a1088_room_mapping.image.pgm import read_pgm


@dataclass(frozen=True)
class FovCameraCalibration:
    fx: float
    fy: float
    cx: float
    cy: float
    omega: float
    width: int
    height: int


@dataclass(frozen=True)
class UndistortExportResult:
    output_root: Path
    written_count: int


def parse_a1088_calibration(text: str) -> Dict[str, FovCameraCalibration]:
    cleaned = "\n".join(line for line in text.splitlines() if not line.startswith("%YAML"))
    data = yaml.safe_load(cleaned) or {}
    return {
        "left": _parse_camera(data["cam0"]),
        "right": _parse_camera(data["cam1"]),
    }


def read_a1088_calibration(path: Path) -> Dict[str, FovCameraCalibration]:
    return parse_a1088_calibration(Path(path).read_text())


def undistort_fov_image(image: np.ndarray, camera: FovCameraCalibration, focal_scale: float = 1.0) -> np.ndarray:
    if image.ndim != 2:
        raise ValueError("undistort_fov_image expects a 2D grayscale image")
    if focal_scale <= 0.0:
        raise ValueError("focal_scale must be positive")

    height, width = image.shape
    yy, xx = np.indices((height, width), dtype=np.float64)
    output_fx = camera.fx * focal_scale
    output_fy = camera.fy * focal_scale
    x_u = (xx - camera.cx) / output_fx
    y_u = (yy - camera.cy) / output_fy
    r_u = np.sqrt(x_u * x_u + y_u * y_u)

    scale = np.ones_like(r_u)
    mask = r_u > 1e-12
    if abs(camera.omega) > 1e-12:
        tan_half_omega = np.tan(camera.omega / 2.0)
        scale[mask] = np.arctan(r_u[mask] * tan_half_omega) * 2.0 / (camera.omega * r_u[mask])

    x_d = x_u * scale
    y_d = y_u * scale
    src_x = x_d * camera.fx + camera.cx
    src_y = y_d * camera.fy + camera.cy
    return _bilinear_sample(image, src_x, src_y)


def export_undistorted_capture(
    capture_dir: Path,
    fps: float = 1.0,
    output_root: Path = None,
    focal_scale: float = 1.0,
) -> UndistortExportResult:
    capture_dir = Path(capture_dir)
    output_root = Path(output_root) if output_root is not None else capture_dir / _default_output_dir(fps)
    cameras = read_a1088_calibration(capture_dir / "calibration/a1088_cam_param_raw.yaml")
    rows = _selected_frame_rows(capture_dir / "metadata/frames.csv", fps)

    (output_root / "images_left").mkdir(parents=True, exist_ok=True)
    (output_root / "images_right").mkdir(parents=True, exist_ok=True)
    (output_root / "metadata").mkdir(parents=True, exist_ok=True)
    (output_root / "calibration").mkdir(parents=True, exist_ok=True)
    _write_undistorted_calibration(output_root, cameras, focal_scale)

    metadata_path = output_root / "metadata/undistorted_frames.csv"
    written = 0
    with metadata_path.open("w", newline="") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=[
                "source_frame_id",
                "stream",
                "sdk_timestamp",
                "source_relative_path",
                "relative_path",
                "width",
                "height",
            ],
        )
        writer.writeheader()
        for row in rows:
            stream = row["stream"]
            camera = cameras[stream]
            image = read_pgm(capture_dir / row["relative_path"])
            undistorted = undistort_fov_image(image, camera, focal_scale=focal_scale)
            folder = "images_left" if stream == "left" else "images_right"
            filename = f"{int(row['frame_id']):06d}_{float(row['sdk_timestamp']):.6f}.png"
            relative_path = f"{folder}/{filename}"
            Image.fromarray(undistorted, mode="L").save(output_root / relative_path)
            writer.writerow(
                {
                    "source_frame_id": row["frame_id"],
                    "stream": stream,
                    "sdk_timestamp": row["sdk_timestamp"],
                    "source_relative_path": row["relative_path"],
                    "relative_path": relative_path,
                    "width": str(undistorted.shape[1]),
                    "height": str(undistorted.shape[0]),
                }
            )
            written += 1
    return UndistortExportResult(output_root=output_root, written_count=written)


def _parse_camera(data: dict) -> FovCameraCalibration:
    intrinsics = data["intrinsics"]
    distortion_coeffs = data.get("distortion_coeffs", [0.0])
    resolution = data["resolution"]
    if data.get("distortion_model") != "fov":
        raise ValueError(f"Unsupported A1088 distortion_model: {data.get('distortion_model')}")
    return FovCameraCalibration(
        fx=float(intrinsics[0]),
        fy=float(intrinsics[1]),
        cx=float(intrinsics[2]),
        cy=float(intrinsics[3]),
        omega=float(distortion_coeffs[0]),
        width=int(resolution[0]),
        height=int(resolution[1]),
    )


def _write_undistorted_calibration(output_root: Path, cameras: Dict[str, FovCameraCalibration], focal_scale: float) -> None:
    data = {
        "camera_model": "PINHOLE",
        "focal_scale": float(focal_scale),
        "note": "Use these virtual intrinsics for images exported by undistort-images.",
    }
    for stream, camera in cameras.items():
        data[stream] = {
            "width": camera.width,
            "height": camera.height,
            "params": [
                float(camera.fx * focal_scale),
                float(camera.fy * focal_scale),
                float(camera.cx),
                float(camera.cy),
            ],
            "source_distortion_model": "fov",
            "source_omega": float(camera.omega),
        }
    (output_root / "calibration/undistorted_camera_params.yaml").write_text(
        yaml.safe_dump(data, allow_unicode=True, sort_keys=True)
    )


def _bilinear_sample(image: np.ndarray, src_x: np.ndarray, src_y: np.ndarray) -> np.ndarray:
    height, width = image.shape
    x0 = np.floor(src_x).astype(np.int64)
    y0 = np.floor(src_y).astype(np.int64)
    x1 = x0 + 1
    y1 = y0 + 1

    valid = (x0 >= 0) & (y0 >= 0) & (x1 < width) & (y1 < height)
    output = np.zeros_like(image, dtype=np.float64)
    if not np.any(valid):
        return output.astype(np.uint8)

    wx = src_x - x0
    wy = src_y - y0
    output[valid] = (
        image[y0[valid], x0[valid]] * (1.0 - wx[valid]) * (1.0 - wy[valid])
        + image[y0[valid], x1[valid]] * wx[valid] * (1.0 - wy[valid])
        + image[y1[valid], x0[valid]] * (1.0 - wx[valid]) * wy[valid]
        + image[y1[valid], x1[valid]] * wx[valid] * wy[valid]
    )
    return np.clip(output, 0, 255).astype(np.uint8)


def _selected_frame_rows(frames_path: Path, fps: float) -> List[dict]:
    rows = list(_read_frame_rows(frames_path))
    if fps <= 0.0:
        return rows
    interval = 1.0 / fps
    selected = []
    last_by_stream: Dict[str, float] = {}
    for row in rows:
        stream = row["stream"]
        timestamp = float(row["sdk_timestamp"])
        last = last_by_stream.get(stream)
        if last is None or timestamp - last >= interval:
            selected.append(row)
            last_by_stream[stream] = timestamp
    return selected


def _read_frame_rows(frames_path: Path) -> Iterable[dict]:
    with Path(frames_path).open(newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("stream") in {"left", "right"} and row.get("status") == "written":
                yield row


def _default_output_dir(fps: float) -> str:
    if float(fps).is_integer():
        fps_text = str(int(fps))
    else:
        fps_text = str(fps).replace(".", "p")
    return f"undistorted_{fps_text}fps"
