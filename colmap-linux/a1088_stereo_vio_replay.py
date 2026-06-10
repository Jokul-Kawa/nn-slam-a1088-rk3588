from __future__ import annotations

import csv
import math
import re
import sqlite3
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
import yaml


@dataclass(frozen=True)
class FovCameraCalibration:
    fx: float
    fy: float
    cx: float
    cy: float
    omega: float
    width: int
    height: int

    @property
    def camera_matrix(self) -> np.ndarray:
        return np.asarray(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )


@dataclass(frozen=True)
class PinholeCamera:
    camera_id: int
    width: int
    height: int
    matrix: np.ndarray


@dataclass(frozen=True)
class ImageObservation:
    image_id: int
    timestamp: float
    name: str
    camera_id: int
    image_points: np.ndarray
    point3d_ids: np.ndarray


@dataclass(frozen=True)
class ImagePose:
    image_id: int
    timestamp: float
    name: str
    camera_id: int
    cam_from_world: np.ndarray
    center: np.ndarray


@dataclass(frozen=True)
class MapDescriptorIndex:
    descriptors: np.ndarray
    object_points: np.ndarray
    point3d_ids: np.ndarray


@dataclass(frozen=True)
class LiveStereoPair:
    timestamp: float
    left_path: Path
    right_path: Path


@dataclass(frozen=True)
class PoseSample:
    timestamp: float
    transform: np.ndarray

    @property
    def position(self) -> np.ndarray:
        return self.transform[:3, 3].copy()


@dataclass(frozen=True)
class StereoLocalizationResult:
    timestamp: float
    left_cam_from_world: np.ndarray
    map_from_left_cam: np.ndarray
    center: np.ndarray
    correspondences: int
    left_inliers: int
    left_rmse_px: float
    right_rmse_px: float | None
    right_checked_points: int
    stereo_joint_refined: bool = False

    @property
    def accepted(self) -> bool:
        return self.left_inliers > 0 and (self.right_rmse_px is None or math.isfinite(self.right_rmse_px))


def parse_stereo_transform_yaml(yaml_text: str, key: str = "T_cam1_cam0") -> np.ndarray:
    return parse_transform_yaml(yaml_text, key=key, fallback_key="T_rect_cam1_rect_cam0" if key == "T_cam1_cam0" else None)


def parse_transform_yaml(yaml_text: str, key: str, fallback_key: str | None = None) -> np.ndarray:
    cleaned = "\n".join(line for line in yaml_text.splitlines() if not line.startswith("%YAML"))
    data = yaml.safe_load(cleaned) or {}
    transform = _find_matrix_by_key(data, key)
    if transform is None and fallback_key is not None:
        transform = _find_matrix_by_key(data, fallback_key)
    if transform is None:
        raise ValueError(f"Stereo transform {key!r} not found")
    matrix = np.asarray(transform, dtype=np.float64)
    if matrix.shape == (16,):
        matrix = matrix.reshape((4, 4))
    if matrix.shape != (4, 4):
        raise ValueError(f"Stereo transform must be 4x4, got {matrix.shape}")
    return matrix


def parse_camera_transform_yaml(yaml_text: str, camera_key: str, transform_key: str) -> np.ndarray:
    cleaned = "\n".join(line for line in yaml_text.splitlines() if not line.startswith("%YAML"))
    data = yaml.safe_load(cleaned) or {}
    try:
        transform = data[camera_key][transform_key]
    except KeyError as exc:
        raise ValueError(f"Transform {camera_key}/{transform_key} not found") from exc
    matrix = np.asarray(transform, dtype=np.float64)
    if matrix.shape == (16,):
        matrix = matrix.reshape((4, 4))
    if matrix.shape != (4, 4):
        raise ValueError(f"Transform {camera_key}/{transform_key} must be 4x4, got {matrix.shape}")
    return matrix


def _find_matrix_by_key(node: object, key: str) -> object | None:
    if isinstance(node, dict):
        if key in node:
            return node[key]
        for value in node.values():
            found = _find_matrix_by_key(value, key)
            if found is not None:
                return found
    elif isinstance(node, list):
        for value in node:
            found = _find_matrix_by_key(value, key)
            if found is not None:
                return found
    return None


def select_relocalization_timestamps(timestamps: np.ndarray, interval_s: float) -> np.ndarray:
    if interval_s <= 0.0:
        raise ValueError("interval_s must be positive")
    selected: list[float] = []
    last = -math.inf
    for timestamp in np.asarray(timestamps, dtype=np.float64):
        value = float(timestamp)
        if value - last >= interval_s:
            selected.append(value)
            last = value
    return np.asarray(selected, dtype=np.float64)


def project_points(object_points: np.ndarray, cam_from_world: np.ndarray, camera_matrix: np.ndarray) -> np.ndarray:
    points = np.asarray(object_points, dtype=np.float64).reshape(-1, 3)
    transform = np.asarray(cam_from_world, dtype=np.float64)
    if transform.shape != (4, 4):
        raise ValueError("cam_from_world must be 4x4")
    points_cam = (transform[:3, :3] @ points.T).T + transform[:3, 3]
    z = points_cam[:, 2]
    projected = np.full((len(points_cam), 2), np.nan, dtype=np.float64)
    valid = np.abs(z) > 1e-12
    normalized = points_cam[valid, :2] / z[valid, None]
    projected[valid, 0] = camera_matrix[0, 0] * normalized[:, 0] + camera_matrix[0, 2]
    projected[valid, 1] = camera_matrix[1, 1] * normalized[:, 1] + camera_matrix[1, 2]
    return projected


def compute_reprojection_rmse(
    object_points: np.ndarray,
    image_points: np.ndarray,
    cam_from_world: np.ndarray,
    camera_matrix: np.ndarray,
) -> float:
    projected = project_points(object_points, cam_from_world, camera_matrix)
    observed = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)
    if len(projected) != len(observed):
        raise ValueError("object_points and image_points must have the same length")
    residual = projected - observed
    valid = np.isfinite(residual).all(axis=1)
    if not np.any(valid):
        return math.inf
    return float(np.sqrt(np.mean(np.sum(residual[valid] * residual[valid], axis=1))))


def stereo_reprojection_residuals(
    left_cam_from_world: np.ndarray,
    left_object_points: np.ndarray,
    left_image_points: np.ndarray,
    right_object_points: np.ndarray,
    right_image_points: np.ndarray,
    right_from_left: np.ndarray,
    left_camera_matrix: np.ndarray,
    right_camera_matrix: np.ndarray,
) -> np.ndarray:
    left_projected = project_points(left_object_points, left_cam_from_world, left_camera_matrix)
    right_projected = project_points(
        right_object_points,
        right_from_left @ left_cam_from_world,
        right_camera_matrix,
    )
    residuals = [
        (left_projected - np.asarray(left_image_points, dtype=np.float64).reshape(-1, 2)).reshape(-1),
        (right_projected - np.asarray(right_image_points, dtype=np.float64).reshape(-1, 2)).reshape(-1),
    ]
    combined = np.concatenate(residuals)
    return combined[np.isfinite(combined)]


def compute_stereo_reprojection_rmse(
    left_cam_from_world: np.ndarray,
    left_object_points: np.ndarray,
    left_image_points: np.ndarray,
    right_object_points: np.ndarray,
    right_image_points: np.ndarray,
    right_from_left: np.ndarray,
    left_camera_matrix: np.ndarray,
    right_camera_matrix: np.ndarray,
) -> float:
    residuals = stereo_reprojection_residuals(
        left_cam_from_world,
        left_object_points,
        left_image_points,
        right_object_points,
        right_image_points,
        right_from_left,
        left_camera_matrix,
        right_camera_matrix,
    )
    if len(residuals) == 0:
        return math.inf
    return float(np.sqrt(np.mean(residuals * residuals)))


def refine_stereo_pose_joint(
    result: StereoLocalizationResult,
    left_object_points: np.ndarray,
    left_image_points: np.ndarray,
    right_object_points: np.ndarray,
    right_image_points: np.ndarray,
    right_from_left: np.ndarray,
    left_camera_matrix: np.ndarray,
    right_camera_matrix: np.ndarray,
    max_nfev: int = 60,
) -> StereoLocalizationResult:
    import cv2
    from scipy.optimize import least_squares

    left_objects = np.asarray(left_object_points, dtype=np.float64).reshape(-1, 3)
    left_images = np.asarray(left_image_points, dtype=np.float64).reshape(-1, 2)
    right_objects = np.asarray(right_object_points, dtype=np.float64).reshape(-1, 3)
    right_images = np.asarray(right_image_points, dtype=np.float64).reshape(-1, 2)
    if len(left_objects) != len(left_images):
        raise ValueError("left object/image observations must have matching lengths")
    if len(right_objects) != len(right_images):
        raise ValueError("right object/image observations must have matching lengths")
    if len(left_objects) < 4 or len(right_objects) < 4:
        return result

    initial_rvec, _ = cv2.Rodrigues(result.left_cam_from_world[:3, :3])
    initial_params = np.concatenate([initial_rvec.reshape(3), result.left_cam_from_world[:3, 3]])

    def unpack(params: np.ndarray) -> np.ndarray:
        rot, _ = cv2.Rodrigues(params[:3].reshape(3, 1))
        transform = np.eye(4, dtype=np.float64)
        transform[:3, :3] = rot
        transform[:3, 3] = params[3:6]
        return transform

    def residual_fn(params: np.ndarray) -> np.ndarray:
        return stereo_reprojection_residuals(
            unpack(params),
            left_objects,
            left_images,
            right_objects,
            right_images,
            right_from_left,
            left_camera_matrix,
            right_camera_matrix,
        )

    optimized = least_squares(
        residual_fn,
        initial_params,
        loss="huber",
        f_scale=3.0,
        max_nfev=max_nfev,
    )
    if not optimized.success and len(optimized.fun) == 0:
        return result

    refined_left_cam_from_world = unpack(optimized.x)
    refined_map_from_left = np.linalg.inv(refined_left_cam_from_world)
    left_rmse = compute_reprojection_rmse(
        left_objects,
        left_images,
        refined_left_cam_from_world,
        left_camera_matrix,
    )
    right_rmse = compute_reprojection_rmse(
        right_objects,
        right_images,
        right_from_left @ refined_left_cam_from_world,
        right_camera_matrix,
    )
    return StereoLocalizationResult(
        timestamp=result.timestamp,
        left_cam_from_world=refined_left_cam_from_world,
        map_from_left_cam=refined_map_from_left,
        center=refined_map_from_left[:3, 3].copy(),
        correspondences=result.correspondences,
        left_inliers=len(left_objects),
        left_rmse_px=left_rmse,
        right_rmse_px=right_rmse,
        right_checked_points=len(right_objects),
        stereo_joint_refined=True,
    )


def read_pgm(path: Path) -> np.ndarray:
    data = Path(path).read_bytes()
    magic, rest = data.split(b"\n", 1)
    if magic != b"P5":
        raise ValueError(f"PGM must use P5 binary format: {path}")
    while rest.startswith(b"#"):
        _comment, rest = rest.split(b"\n", 1)
    size_line, rest = rest.split(b"\n", 1)
    width_text, height_text = size_line.split()
    max_value, payload = rest.split(b"\n", 1)
    if max_value != b"255":
        raise ValueError(f"PGM max value must be 255: {path}")
    width = int(width_text)
    height = int(height_text)
    expected = width * height
    if len(payload) != expected:
        raise ValueError(f"PGM payload has {len(payload)} bytes, expected {expected}: {path}")
    return np.frombuffer(payload, dtype=np.uint8).reshape(height, width).copy()


def parse_a1088_fov_calibration(text: str) -> dict[str, FovCameraCalibration]:
    cleaned = "\n".join(line for line in text.splitlines() if not line.startswith("%YAML"))
    data = yaml.safe_load(cleaned) or {}
    return {
        "left": _parse_fov_camera(data["cam0"]),
        "right": _parse_fov_camera(data["cam1"]),
    }


def _parse_fov_camera(data: dict) -> FovCameraCalibration:
    if data.get("distortion_model") != "fov":
        raise ValueError(f"Unsupported distortion model: {data.get('distortion_model')}")
    fx, fy, cx, cy = [float(value) for value in data["intrinsics"]]
    width, height = [int(value) for value in data["resolution"]]
    distortion = data.get("distortion_coeffs", [0.0])
    return FovCameraCalibration(
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        omega=float(distortion[0]) if distortion else 0.0,
        width=width,
        height=height,
    )


def build_fov_undistort_map(
    camera: FovCameraCalibration,
    image_shape: tuple[int, int] | None = None,
    focal_scale: float = 1.0,
) -> tuple[np.ndarray, np.ndarray]:
    if focal_scale <= 0.0:
        raise ValueError("focal_scale must be positive")
    if image_shape is None:
        height = camera.height
        width = camera.width
    else:
        height, width = image_shape
    output_fx = camera.fx * focal_scale
    output_fy = camera.fy * focal_scale
    xs, ys = np.meshgrid(
        np.arange(width, dtype=np.float32),
        np.arange(height, dtype=np.float32),
    )
    x_u = (xs - camera.cx) / output_fx
    y_u = (ys - camera.cy) / output_fy
    r_u = np.sqrt(x_u * x_u + y_u * y_u)

    scale = np.ones_like(r_u, dtype=np.float32)
    mask = r_u > 1e-8
    if abs(camera.omega) > 1e-12:
        tan_half_omega = np.tan(camera.omega / 2.0)
        scale[mask] = (
            np.arctan(2.0 * r_u[mask] * tan_half_omega) / (camera.omega * r_u[mask])
        ).astype(np.float32)

    map_x = (x_u * scale * camera.fx + camera.cx).astype(np.float32)
    map_y = (y_u * scale * camera.fy + camera.cy).astype(np.float32)
    return map_x, map_y


def remap_fov_image(image: np.ndarray, maps: tuple[np.ndarray, np.ndarray]) -> np.ndarray:
    import cv2

    if image.ndim != 2:
        raise ValueError("remap_fov_image expects a grayscale image")
    map_x, map_y = maps
    return cv2.remap(
        image,
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )


def undistort_fov_image(image: np.ndarray, camera: FovCameraCalibration, focal_scale: float = 1.0) -> np.ndarray:
    if image.ndim != 2:
        raise ValueError("undistort_fov_image expects a grayscale image")
    maps = build_fov_undistort_map(camera, image.shape, focal_scale=focal_scale)
    return remap_fov_image(image, maps)


def bilinear_sample(image: np.ndarray, src_x: np.ndarray, src_y: np.ndarray) -> np.ndarray:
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


def parse_pinhole_cameras(path: Path) -> dict[int, PinholeCamera]:
    cameras: dict[int, PinholeCamera] = {}
    with Path(path).open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            camera_id = int(parts[0])
            model = parts[1]
            if model != "PINHOLE":
                raise ValueError(f"Only PINHOLE cameras are supported, got {model}")
            width = int(parts[2])
            height = int(parts[3])
            fx, fy, cx, cy = [float(value) for value in parts[4:8]]
            cameras[camera_id] = PinholeCamera(
                camera_id=camera_id,
                width=width,
                height=height,
                matrix=np.asarray([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64),
            )
    return cameras


def parse_points3d(path: Path) -> dict[int, np.ndarray]:
    points: dict[int, np.ndarray] = {}
    with Path(path).open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            points[int(parts[0])] = np.asarray([float(parts[1]), float(parts[2]), float(parts[3])], dtype=np.float64)
    return points


def parse_images(path: Path, stream: str | None = None) -> list[ImageObservation]:
    data_lines = [line.strip() for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip() and not line.startswith("#")]
    images: list[ImageObservation] = []
    for index in range(0, len(data_lines), 2):
        header = data_lines[index].split()
        name = header[9]
        if stream == "left" and not name.startswith("left/"):
            continue
        if stream == "right" and not name.startswith("right/"):
            continue
        match = re.search(r"_(\d+\.\d+)\.(?:png|pgm|jpg|jpeg)$", name, re.IGNORECASE)
        if match is None:
            continue
        values = np.asarray([float(value) for value in data_lines[index + 1].split()], dtype=np.float64).reshape(-1, 3)
        images.append(
            ImageObservation(
                image_id=int(header[0]),
                timestamp=float(match.group(1)),
                name=name,
                camera_id=int(header[8]),
                image_points=values[:, :2],
                point3d_ids=values[:, 2].astype(np.int64),
            )
        )
    images.sort(key=lambda item: item.timestamp)
    return images


def qvec_to_rotation_matrix(qvec: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = np.asarray(qvec, dtype=np.float64).reshape(4)
    return np.asarray(
        [
            [1.0 - 2.0 * qy * qy - 2.0 * qz * qz, 2.0 * qx * qy - 2.0 * qz * qw, 2.0 * qx * qz + 2.0 * qy * qw],
            [2.0 * qx * qy + 2.0 * qz * qw, 1.0 - 2.0 * qx * qx - 2.0 * qz * qz, 2.0 * qy * qz - 2.0 * qx * qw],
            [2.0 * qx * qz - 2.0 * qy * qw, 2.0 * qy * qz + 2.0 * qx * qw, 1.0 - 2.0 * qx * qx - 2.0 * qy * qy],
        ],
        dtype=np.float64,
    )


def parse_image_poses(path: Path) -> list[ImagePose]:
    data_lines = [line.strip() for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip() and not line.startswith("#")]
    poses: list[ImagePose] = []
    for index in range(0, len(data_lines), 2):
        header = data_lines[index].split()
        name = header[9]
        match = re.search(r"_(\d+\.\d+)\.(?:png|pgm|jpg|jpeg)$", name, re.IGNORECASE)
        if match is None:
            continue
        rotation = qvec_to_rotation_matrix(np.asarray([float(value) for value in header[1:5]], dtype=np.float64))
        translation = np.asarray([float(value) for value in header[5:8]], dtype=np.float64)
        cam_from_world = np.eye(4, dtype=np.float64)
        cam_from_world[:3, :3] = rotation
        cam_from_world[:3, 3] = translation
        center = -rotation.T @ translation
        poses.append(
            ImagePose(
                image_id=int(header[0]),
                timestamp=float(match.group(1)),
                name=name,
                camera_id=int(header[8]),
                cam_from_world=cam_from_world,
                center=center,
            )
        )
    poses.sort(key=lambda item: item.timestamp)
    return poses


def estimate_map_units_per_meter(image_poses: Iterable[ImagePose], calibrated_baseline_m: float) -> float:
    if calibrated_baseline_m <= 0.0:
        raise ValueError("calibrated_baseline_m must be positive")
    by_time: dict[float, dict[str, ImagePose]] = {}
    for pose in image_poses:
        if pose.name.startswith("left/"):
            by_time.setdefault(pose.timestamp, {})["left"] = pose
        elif pose.name.startswith("right/"):
            by_time.setdefault(pose.timestamp, {})["right"] = pose
    distances = [
        float(np.linalg.norm(pair["right"].center - pair["left"].center))
        for pair in by_time.values()
        if "left" in pair and "right" in pair
    ]
    if not distances:
        return 1.0
    return float(np.median(np.asarray(distances, dtype=np.float64))) / calibrated_baseline_m


def read_database_features(database_path: Path) -> dict[int, tuple[np.ndarray, np.ndarray]]:
    connection = sqlite3.connect(str(database_path))
    try:
        cursor = connection.cursor()
        keypoints: dict[int, np.ndarray] = {}
        for image_id, rows, cols, data in cursor.execute("SELECT image_id, rows, cols, data FROM keypoints"):
            array = np.frombuffer(data, dtype=np.float32).reshape(int(rows), int(cols))
            keypoints[int(image_id)] = array[:, :2].copy()

        features: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        for image_id, rows, cols, data in cursor.execute("SELECT image_id, rows, cols, data FROM descriptors"):
            image_id = int(image_id)
            descriptors = np.frombuffer(data, dtype=np.uint8).reshape(int(rows), int(cols)).copy()
            features[image_id] = (keypoints[image_id], descriptors)
        return features
    finally:
        connection.close()


def build_map_descriptor_index(
    images: Iterable[ImageObservation],
    points3d: dict[int, np.ndarray],
    database_features: dict[int, tuple[np.ndarray, np.ndarray]],
    stream_prefix: str | None = None,
) -> MapDescriptorIndex:
    descriptors: list[np.ndarray] = []
    object_points: list[np.ndarray] = []
    point_ids: list[int] = []
    used_points: set[int] = set()
    for image in images:
        if stream_prefix is not None and not image.name.startswith(stream_prefix):
            continue
        feature_set = database_features.get(image.image_id)
        if feature_set is None:
            continue
        _keypoints, image_descriptors = feature_set
        count = min(len(image_descriptors), len(image.point3d_ids))
        for idx in range(count):
            point_id = int(image.point3d_ids[idx])
            if point_id < 0 or point_id in used_points:
                continue
            point = points3d.get(point_id)
            if point is None:
                continue
            descriptors.append(image_descriptors[idx])
            object_points.append(point)
            point_ids.append(point_id)
            used_points.add(point_id)
    if not descriptors:
        raise RuntimeError("No map descriptors were built")
    return MapDescriptorIndex(
        descriptors=np.asarray(descriptors, dtype=np.float32),
        object_points=np.asarray(object_points, dtype=np.float64),
        point3d_ids=np.asarray(point_ids, dtype=np.int64),
    )


def sift_keypoints_and_descriptors(image: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    import cv2

    if hasattr(cv2, "SIFT_create"):
        detector = cv2.SIFT_create(nfeatures=2500)
    else:
        raise RuntimeError("OpenCV SIFT is not available in this Python environment")
    keypoints, descriptors = detector.detectAndCompute(image, None)
    if descriptors is None or not keypoints:
        return np.zeros((0, 2), dtype=np.float64), np.zeros((0, 128), dtype=np.float32)
    points = np.asarray([kp.pt for kp in keypoints], dtype=np.float64)
    return points, descriptors.astype(np.float32, copy=False)


def solve_left_pnp(
    keypoints: np.ndarray,
    descriptors: np.ndarray,
    map_index: MapDescriptorIndex,
    camera_matrix: np.ndarray,
    timestamp: float,
    reprojection_error_px: float = 4.0,
    min_inliers: int = 30,
    ratio: float = 0.78,
) -> tuple[StereoLocalizationResult | None, np.ndarray, np.ndarray, np.ndarray]:
    import cv2

    if len(descriptors) < 6:
        return None, np.zeros((0, 3)), np.zeros((0, 2)), np.zeros((0,), dtype=np.int64)
    matcher = cv2.FlannBasedMatcher(dict(algorithm=1, trees=4), dict(checks=64))
    raw_matches = matcher.knnMatch(descriptors.astype(np.float32, copy=False), map_index.descriptors, k=2)
    best_by_train: dict[int, object] = {}
    for pair in raw_matches:
        if len(pair) < 2:
            continue
        first, second = pair
        if first.distance >= ratio * second.distance:
            continue
        existing = best_by_train.get(first.trainIdx)
        if existing is None or first.distance < existing.distance:
            best_by_train[first.trainIdx] = first
    matches = list(best_by_train.values())
    if len(matches) < 6:
        return None, np.zeros((0, 3)), np.zeros((0, 2)), np.zeros((0,), dtype=np.int64)

    object_points = np.asarray([map_index.object_points[match.trainIdx] for match in matches], dtype=np.float64)
    image_points = np.asarray([keypoints[match.queryIdx] for match in matches], dtype=np.float64)
    object_array = object_points.reshape(-1, 1, 3)
    image_array = image_points.reshape(-1, 1, 2)
    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        object_array,
        image_array,
        camera_matrix,
        None,
        iterationsCount=2000,
        reprojectionError=reprojection_error_px,
        confidence=0.999,
        flags=cv2.SOLVEPNP_EPNP,
    )
    if not success or inliers is None or len(inliers) < min_inliers:
        return None, object_points, image_points, np.zeros((0,), dtype=np.int64)

    inlier_idx = inliers[:, 0].astype(np.int64)
    inlier_objects = object_array[inlier_idx]
    inlier_images = image_array[inlier_idx]
    cv2.solvePnP(
        inlier_objects,
        inlier_images,
        camera_matrix,
        None,
        rvec,
        tvec,
        useExtrinsicGuess=True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    rot, _ = cv2.Rodrigues(rvec)
    left_cam_from_world = np.eye(4, dtype=np.float64)
    left_cam_from_world[:3, :3] = rot
    left_cam_from_world[:3, 3] = tvec.reshape(3)
    map_from_left_cam = np.linalg.inv(left_cam_from_world)
    left_rmse = compute_reprojection_rmse(inlier_objects.reshape(-1, 3), inlier_images.reshape(-1, 2), left_cam_from_world, camera_matrix)
    result = StereoLocalizationResult(
        timestamp=timestamp,
        left_cam_from_world=left_cam_from_world,
        map_from_left_cam=map_from_left_cam,
        center=map_from_left_cam[:3, 3].copy(),
        correspondences=len(matches),
        left_inliers=len(inlier_idx),
        left_rmse_px=left_rmse,
        right_rmse_px=None,
        right_checked_points=0,
    )
    return result, object_points[inlier_idx], image_points[inlier_idx], inlier_idx


def verify_right_reprojection(
    result: StereoLocalizationResult,
    object_points: np.ndarray,
    image_points: np.ndarray,
    right_keypoints: np.ndarray,
    right_descriptors: np.ndarray,
    map_index: MapDescriptorIndex,
    right_from_left: np.ndarray,
    left_camera_matrix: np.ndarray,
    right_camera_matrix: np.ndarray,
    ratio: float = 0.80,
    max_match_distance_px: float = 6.0,
) -> StereoLocalizationResult:
    import cv2

    if len(right_descriptors) < 6:
        return result
    matcher = cv2.FlannBasedMatcher(dict(algorithm=1, trees=4), dict(checks=64))
    raw_matches = matcher.knnMatch(right_descriptors.astype(np.float32, copy=False), map_index.descriptors, k=2)
    observed: list[np.ndarray] = []
    object_for_rmse: list[np.ndarray] = []
    for pair in raw_matches:
        if len(pair) < 2:
            continue
        first, second = pair
        if first.distance >= ratio * second.distance:
            continue
        point = map_index.object_points[first.trainIdx]
        projected = project_points(point.reshape(1, 3), right_from_left @ result.left_cam_from_world, right_camera_matrix)[0]
        if not np.isfinite(projected).all():
            continue
        keypoint = right_keypoints[first.queryIdx]
        if np.linalg.norm(keypoint - projected) > max_match_distance_px:
            continue
        observed.append(keypoint)
        object_for_rmse.append(point)
    if not observed:
        return result
    right_objects = np.asarray(object_for_rmse, dtype=np.float64)
    right_images = np.asarray(observed, dtype=np.float64)
    if len(right_objects) >= 4:
        return refine_stereo_pose_joint(
            result,
            object_points,
            image_points,
            right_objects,
            right_images,
            right_from_left,
            left_camera_matrix,
            right_camera_matrix,
        )
    rmse = compute_reprojection_rmse(
        right_objects,
        right_images,
        right_from_left @ result.left_cam_from_world,
        right_camera_matrix,
    )
    return StereoLocalizationResult(
        timestamp=result.timestamp,
        left_cam_from_world=result.left_cam_from_world,
        map_from_left_cam=result.map_from_left_cam,
        center=result.center,
        correspondences=result.correspondences,
        left_inliers=result.left_inliers,
        left_rmse_px=result.left_rmse_px,
        right_rmse_px=rmse,
        right_checked_points=len(observed),
    )


def pose_sample_from_csv_row(row: dict[str, str]) -> PoseSample:
    values = [float(row[f"pose_{index}"]) for index in range(32)]
    matrix = np.asarray(values[:16], dtype=np.float64).reshape((4, 4), order="F")
    return PoseSample(timestamp=float(row["sdk_timestamp"]), transform=matrix)


def read_pose_samples(poses_csv: Path) -> list[PoseSample]:
    with Path(poses_csv).open("r", newline="") as handle:
        samples: list[PoseSample] = []
        for row in csv.DictReader(handle):
            if not row.get("sdk_timestamp"):
                continue
            if any(row.get(f"pose_{index}") in {None, ""} for index in range(32)):
                continue
            try:
                samples.append(pose_sample_from_csv_row(row))
            except ValueError:
                continue
        return samples


def nearest_pose_sample(samples: list[PoseSample], timestamp: float) -> PoseSample | None:
    if not samples:
        return None
    timestamps = np.asarray([sample.timestamp for sample in samples], dtype=np.float64)
    index = int(np.searchsorted(timestamps, timestamp))
    candidates = []
    if index > 0:
        candidates.append(index - 1)
    if index < len(samples):
        candidates.append(index)
    if not candidates:
        return None
    return samples[min(candidates, key=lambda idx: abs(samples[idx].timestamp - timestamp))]


def read_live_stereo_pairs(frames_csv: Path, capture_dir: Path) -> list[LiveStereoPair]:
    rows: dict[float, dict[str, Path]] = {}
    path = Path(frames_csv)
    if not path.exists():
        return []
    with path.open("r", newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("status") != "written" or row.get("stream") not in {"left", "right"}:
                continue
            timestamp = round(float(row["sdk_timestamp"]), 6)
            rows.setdefault(timestamp, {})[row["stream"]] = Path(capture_dir) / row["relative_path"]
    pairs = [
        LiveStereoPair(timestamp=timestamp, left_path=streams["left"], right_path=streams["right"])
        for timestamp, streams in rows.items()
        if "left" in streams and "right" in streams
    ]
    pairs.sort(key=lambda item: item.timestamp)
    return pairs


def scale_pose_translation(pose: PoseSample, translation_scale: float) -> PoseSample:
    transform = np.asarray(pose.transform, dtype=np.float64).copy()
    transform[:3, 3] *= float(translation_scale)
    return PoseSample(timestamp=pose.timestamp, transform=transform)


def map_from_vio_transform(
    localization: StereoLocalizationResult,
    vio_pose: PoseSample,
    vio_translation_scale: float = 1.0,
) -> np.ndarray:
    scaled_vio_pose = scale_pose_translation(vio_pose, vio_translation_scale)
    return localization.map_from_left_cam @ np.linalg.inv(scaled_vio_pose.transform)


def transform_vio_position_to_map(map_from_vio: np.ndarray, vio_pose: PoseSample, vio_translation_scale: float = 1.0) -> np.ndarray:
    scaled_vio_pose = scale_pose_translation(vio_pose, vio_translation_scale)
    transform = map_from_vio @ scaled_vio_pose.transform
    return transform[:3, 3].copy()
