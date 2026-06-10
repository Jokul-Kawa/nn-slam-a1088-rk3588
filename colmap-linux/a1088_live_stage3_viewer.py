from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

import a1088_stereo_vio_replay as replay


ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = ROOT.parent

STAGE2 = ROOT / "data" / "room_full_180s_20260603_165000_stage2_stereo"
SOURCE_CAPTURE = ROOT / "data" / "room_full_180s_20260603_165000"
DENSE_PLY = ROOT / "output/output/room_full_180s_20260603_165000_stage2_dense/room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply"

SPARSE_TEXT = STAGE2 / "colmap/sparse_text"
DATABASE = STAGE2 / "colmap/database.db"
UNDISTORTED_PINHOLE = STAGE2 / "calibration/undistorted_pinhole.yaml"
SOURCE_RAW_CALIBRATION = SOURCE_CAPTURE / "calibration/a1088_cam_param_raw.yaml"

A1088_CAPTURE_BIN = PROJECT_ROOT / "build/a1088_capture/a1088_capture/a1088_capture"
SDK_DIR = PROJECT_ROOT / "carina_SDK_2.5.13/Ubuntu20.04/x86_64"
SDK_CONFIG = SDK_DIR / "custom_config.yaml"
SDK_DATABASE = SDK_DIR / "database.bin"
USBRESET_DEVICE = "0906:5678"
TRAJECTORY_COLOR = np.asarray([0.12, 1.0, 1.0], dtype=np.float64)
TRAJECTORY_HIGHLIGHT_COLOR = np.asarray([0.85, 1.0, 1.0], dtype=np.float64)
TRAJECTORY_TUBE_RADIUS = 0.055
HEADING_ARROW_COLOR = np.asarray([1.0, 0.88, 0.02], dtype=np.float64)
HEADING_ARROW_HIGHLIGHT_COLOR = np.asarray([1.0, 1.0, 0.35], dtype=np.float64)
HEADING_ARROW_LENGTH = 0.72
HEADING_ARROW_SHAFT_RADIUS = 0.08
HEADING_ARROW_TIP_RADIUS = 0.19
TRAJECTORY_TUBE_RESOLUTION = 24
HEADING_ARROW_RESOLUTION = 48
DEFAULT_VIEWER_FORWARD_AXIS = "camera-z"
VIEWER_FORWARD_AXES = {
    "camera-z": np.asarray([0.0, 0.0, 1.0], dtype=np.float64),
    "camera-minus-z": np.asarray([0.0, 0.0, -1.0], dtype=np.float64),
    "camera-x": np.asarray([1.0, 0.0, 0.0], dtype=np.float64),
    "camera-minus-x": np.asarray([-1.0, 0.0, 0.0], dtype=np.float64),
    "camera-y": np.asarray([0.0, 1.0, 0.0], dtype=np.float64),
    "camera-minus-y": np.asarray([0.0, -1.0, 0.0], dtype=np.float64),
}


@dataclass
class Stage3Map:
    left_camera_matrix: np.ndarray
    right_camera_matrix: np.ndarray
    right_from_left: np.ndarray
    map_units_per_meter: float
    left_index: replay.MapDescriptorIndex
    right_index: replay.MapDescriptorIndex


@dataclass
class LocalizationQuality:
    stereo_ok: bool
    left_ok: bool
    label: str


@dataclass(frozen=True)
class AlignmentDiagnostics:
    translation: np.ndarray
    rotation_deg: float
    delta_translation_m: float
    delta_rotation_deg: float


def rotation_angle_deg(rotation: np.ndarray) -> float:
    matrix = np.asarray(rotation, dtype=np.float64)
    cos_theta = (float(np.trace(matrix)) - 1.0) * 0.5
    return math.degrees(math.acos(max(-1.0, min(1.0, cos_theta))))


def alignment_diagnostics(map_from_vio: np.ndarray, previous_map_from_vio: np.ndarray | None) -> AlignmentDiagnostics:
    current = np.asarray(map_from_vio, dtype=np.float64)
    if current.shape != (4, 4):
        raise ValueError("map_from_vio must be 4x4")
    translation = current[:3, 3].copy()
    rotation_deg = rotation_angle_deg(current[:3, :3])
    if previous_map_from_vio is None:
        return AlignmentDiagnostics(
            translation=translation,
            rotation_deg=rotation_deg,
            delta_translation_m=math.nan,
            delta_rotation_deg=math.nan,
        )
    previous = np.asarray(previous_map_from_vio, dtype=np.float64)
    if previous.shape != (4, 4):
        raise ValueError("previous_map_from_vio must be 4x4")
    relative = current @ np.linalg.inv(previous)
    return AlignmentDiagnostics(
        translation=translation,
        rotation_deg=rotation_deg,
        delta_translation_m=float(np.linalg.norm(current[:3, 3] - previous[:3, 3])),
        delta_rotation_deg=rotation_angle_deg(relative[:3, :3]),
    )


def format_float_or_empty(value: float, decimals: int = 6) -> str:
    return "" if math.isnan(value) else f"{value:.{decimals}f}"


def normalized_vector(vector: np.ndarray) -> np.ndarray:
    values = np.asarray(vector, dtype=np.float64).reshape(3)
    norm = float(np.linalg.norm(values))
    if norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    return values / norm


def rotation_matrix_between_vectors(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    start = normalized_vector(source)
    end = normalized_vector(target)
    if np.linalg.norm(start) < 1e-12 or np.linalg.norm(end) < 1e-12:
        return np.eye(3, dtype=np.float64)
    cross = np.cross(start, end)
    dot = float(np.dot(start, end))
    cross_norm = float(np.linalg.norm(cross))
    if cross_norm < 1e-12:
        if dot > 0.0:
            return np.eye(3, dtype=np.float64)
        axis = np.cross(start, np.asarray([1.0, 0.0, 0.0], dtype=np.float64))
        if np.linalg.norm(axis) < 1e-12:
            axis = np.cross(start, np.asarray([0.0, 1.0, 0.0], dtype=np.float64))
        axis = normalized_vector(axis)
        skew = np.asarray(
            [
                [0.0, -axis[2], axis[1]],
                [axis[2], 0.0, -axis[0]],
                [-axis[1], axis[0], 0.0],
            ],
            dtype=np.float64,
        )
        return np.eye(3, dtype=np.float64) + 2.0 * (skew @ skew)
    skew = np.asarray(
        [
            [0.0, -cross[2], cross[1]],
            [cross[2], 0.0, -cross[0]],
            [-cross[1], cross[0], 0.0],
        ],
        dtype=np.float64,
    )
    return np.eye(3, dtype=np.float64) + skew + (skew @ skew) * ((1.0 - dot) / (cross_norm * cross_norm))


def sample_trajectory_points(points: np.ndarray, max_segments: int) -> np.ndarray:
    values = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(values) <= max_segments + 1:
        return values.copy()
    step = int(math.ceil((len(values) - 1) / max(1, max_segments)))
    sampled = values[::step]
    if not np.allclose(sampled[-1], values[-1]):
        sampled = np.vstack([sampled, values[-1:]])
    if len(sampled) > max_segments + 1:
        sampled = np.vstack([sampled[:max_segments], values[-1:]])
    return sampled


def viewer_forward_axis(name: str) -> np.ndarray:
    try:
        return VIEWER_FORWARD_AXES[name].copy()
    except KeyError as exc:
        valid = ", ".join(sorted(VIEWER_FORWARD_AXES))
        raise ValueError(f"unknown viewer forward axis {name!r}; valid values: {valid}") from exc


def map_pose_forward_direction(map_pose: np.ndarray | None, forward_axis: np.ndarray) -> np.ndarray:
    if map_pose is None:
        return np.zeros(3, dtype=np.float64)
    matrix = np.asarray(map_pose, dtype=np.float64)
    if matrix.shape != (4, 4):
        return np.zeros(3, dtype=np.float64)
    return normalized_vector(matrix[:3, :3] @ normalized_vector(forward_axis))


def trajectory_motion_direction(points: np.ndarray, min_distance: float = 1e-4) -> np.ndarray:
    values = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(values) < 2:
        return np.zeros(3, dtype=np.float64)
    end = values[-1]
    for candidate in reversed(values[:-1]):
        delta = end - candidate
        if np.linalg.norm(delta) >= min_distance:
            return normalized_vector(delta)
    return np.zeros(3, dtype=np.float64)


def arrow_side_direction(direction: np.ndarray) -> np.ndarray:
    forward = normalized_vector(direction)
    if np.linalg.norm(forward) < 1e-12:
        return np.zeros(3, dtype=np.float64)
    preferred_up = np.asarray([0.0, 0.0, 1.0], dtype=np.float64)
    side = np.cross(forward, preferred_up)
    if np.linalg.norm(side) < 1e-12:
        side = np.cross(forward, np.asarray([1.0, 0.0, 0.0], dtype=np.float64))
    return normalized_vector(side)


def build_trajectory_line_geometry(
    points: np.ndarray,
    heading_direction: np.ndarray | None,
    arrow_length: float = 0.45,
    arrow_width: float = 0.18,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    trajectory_points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(trajectory_points) == 0:
        return trajectory_points, np.zeros((0, 2), dtype=np.int32), np.zeros((0, 3), dtype=np.float64)

    render_points = [point.copy() for point in trajectory_points]
    lines: list[list[int]] = [[idx, idx + 1] for idx in range(len(trajectory_points) - 1)]

    direction = normalized_vector(np.zeros(3) if heading_direction is None else heading_direction)
    side = arrow_side_direction(direction)
    if np.linalg.norm(direction) >= 1e-12 and np.linalg.norm(side) >= 1e-12:
        end = trajectory_points[-1]
        shaft_start = end - direction * float(arrow_length)
        left = shaft_start + side * float(arrow_width)
        right = shaft_start - side * float(arrow_width)
        shaft_idx = len(render_points)
        left_idx = shaft_idx + 1
        right_idx = shaft_idx + 2
        render_points.extend([shaft_start, left, right])
        tip_idx = len(trajectory_points) - 1
        lines.extend([[shaft_idx, tip_idx], [left_idx, tip_idx], [right_idx, tip_idx]])

    line_array = np.asarray(lines, dtype=np.int32)
    colors = np.tile(TRAJECTORY_COLOR.reshape(1, 3), (len(line_array), 1))
    return np.asarray(render_points, dtype=np.float64), line_array, colors


def load_stage3_map(stage2_dir: Path) -> Stage3Map:
    cameras = replay.parse_pinhole_cameras(stage2_dir / "colmap/sparse_text/cameras.txt")
    points3d = replay.parse_points3d(stage2_dir / "colmap/sparse_text/points3D.txt")
    images = replay.parse_images(stage2_dir / "colmap/sparse_text/images.txt")
    image_poses = replay.parse_image_poses(stage2_dir / "colmap/sparse_text/images.txt")
    features = replay.read_database_features(stage2_dir / "colmap/database.db")
    left_index = replay.build_map_descriptor_index(images, points3d, features, stream_prefix="left/")
    right_index = replay.build_map_descriptor_index(images, points3d, features, stream_prefix="right/")
    calibration_text = (stage2_dir / "calibration/undistorted_pinhole.yaml").read_text()
    raw_right_from_left = replay.parse_stereo_transform_yaml(calibration_text)
    map_units_per_meter = replay.estimate_map_units_per_meter(image_poses, np.linalg.norm(raw_right_from_left[:3, 3]))
    right_from_left = raw_right_from_left.copy()
    right_from_left[:3, 3] *= map_units_per_meter
    print(f"stage3 map scale: {map_units_per_meter:.6f} map_units_per_meter")
    return Stage3Map(
        left_camera_matrix=cameras[1].matrix,
        right_camera_matrix=cameras[2].matrix,
        right_from_left=right_from_left,
        map_units_per_meter=map_units_per_meter,
        left_index=left_index,
        right_index=right_index,
    )


def localize_stereo_pair(
    stage3_map: Stage3Map,
    timestamp: float,
    left_undistorted: np.ndarray,
    right_undistorted: np.ndarray,
    min_inliers: int,
    max_left_rmse_px: float,
    min_right_points: int,
    max_right_rmse_px: float,
    max_right_match_distance_px: float,
    ratio: float,
) -> tuple[replay.StereoLocalizationResult | None, LocalizationQuality]:
    left_points, left_desc = replay.sift_keypoints_and_descriptors(left_undistorted)
    result, inlier_objects, inlier_image_points, _inliers = replay.solve_left_pnp(
        left_points,
        left_desc,
        stage3_map.left_index,
        stage3_map.left_camera_matrix,
        timestamp=timestamp,
        min_inliers=min_inliers,
        ratio=ratio,
    )
    if result is None:
        return None, LocalizationQuality(stereo_ok=False, left_ok=False, label="NO_LEFT_PNP")

    right_points, right_desc = replay.sift_keypoints_and_descriptors(right_undistorted)
    checked = replay.verify_right_reprojection(
        result,
        inlier_objects,
        inlier_image_points,
        right_points,
        right_desc,
        stage3_map.right_index,
        stage3_map.right_from_left,
        stage3_map.left_camera_matrix,
        stage3_map.right_camera_matrix,
        ratio=ratio,
        max_match_distance_px=max_right_match_distance_px,
    )
    left_ok = checked.left_inliers >= min_inliers and checked.left_rmse_px <= max_left_rmse_px
    stereo_ok = (
        left_ok
        and checked.stereo_joint_refined
        and checked.right_rmse_px is not None
        and checked.right_checked_points >= min_right_points
        and checked.right_rmse_px <= max_right_rmse_px
    )
    if stereo_ok:
        label = "STEREO_MAP_LOCK"
    elif left_ok:
        label = "LEFT_PNP_ONLY"
    else:
        label = "BAD_LEFT_PNP"
    return checked, LocalizationQuality(stereo_ok=stereo_ok, left_ok=left_ok, label=label)


def load_gray_image(path: Path) -> np.ndarray:
    if path.suffix.lower() == ".pgm":
        return replay.read_pgm(path)
    import cv2

    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"could not read image: {path}")
    return image


def read_live_calibration(capture_dir: Path) -> dict[str, replay.FovCameraCalibration]:
    calibration_path = capture_dir / "calibration/a1088_cam_param_raw.yaml"
    if calibration_path.exists():
        return replay.parse_a1088_fov_calibration(calibration_path.read_text())
    return replay.parse_a1088_fov_calibration(SOURCE_RAW_CALIBRATION.read_text())


def pose_to_left_camera(sample: replay.PoseSample, cam_from_imu: np.ndarray) -> replay.PoseSample:
    world_from_left_cam = sample.transform @ np.linalg.inv(cam_from_imu)
    return replay.PoseSample(timestamp=sample.timestamp, transform=world_from_left_cam)


def maybe_reset_usb(device_spec: str, wait_s: float) -> None:
    if not device_spec.strip():
        return
    try:
        result = subprocess.run(
            ["usbreset", device_spec],
            check=False,
            capture_output=True,
            text=True,
            timeout=10,
        )
    except FileNotFoundError:
        print("usbreset not found, continuing without USB reset", file=sys.stderr)
        return
    except subprocess.TimeoutExpired:
        print(f"usbreset timed out for {device_spec}, continuing", file=sys.stderr)
        return
    message = (result.stdout or result.stderr).strip()
    prefix = "usbreset"
    if result.returncode == 0:
        print(f"{prefix} ok: {message}")
        if wait_s > 0.0:
            time.sleep(wait_s)
    else:
        print(f"{prefix} failed for {device_spec}: {message}", file=sys.stderr)


def start_capture_process(args: argparse.Namespace, capture_dir: Path) -> subprocess.Popen:
    maybe_reset_usb(args.usbreset_device, args.usbreset_wait_s)
    command = [
        str(args.capture_bin),
        "--output",
        str(capture_dir),
        "--duration-seconds",
        str(args.duration_seconds),
        "--image-fps",
        str(args.image_fps),
        "--config",
        str(args.sdk_config),
        "--database",
        str(args.sdk_database),
    ]
    if not args.no_sdk_camera_preview:
        command += ["--show-preview", "--preview-fps", str(args.sdk_preview_fps)]
    env = os.environ.copy()
    sdk_lib = str(SDK_DIR / "lib")
    extra_libs = [
        sdk_lib,
        "/home/linux-2004/ORB-SLAM2/deps/pangolin-compat",
        "/home/linux-2004/ORB-SLAM2/deps/Pangolin-build",
    ]
    env["LD_LIBRARY_PATH"] = ":".join(extra_libs + ([env["LD_LIBRARY_PATH"]] if env.get("LD_LIBRARY_PATH") else []))
    return subprocess.Popen(command, cwd=str(PROJECT_ROOT), env=env)


class Open3DViewer:
    def __init__(self, dense_ply: Path, headless: bool, downsample_voxel: float, forward_axis: str = DEFAULT_VIEWER_FORWARD_AXIS) -> None:
        self.enabled = False
        self.o3d = None
        self.visualizer = None
        self.line_set = None
        self.trajectory_mesh = None
        self.heading_arrow = None
        self.current_cloud = None
        self.forward_axis = viewer_forward_axis(forward_axis)
        self._last_heading_direction: np.ndarray | None = None
        self._last_mesh_point_count = -1
        if headless:
            return
        try:
            import open3d as o3d
        except Exception as exc:
            print(f"Open3D unavailable, continuing headless: {exc}", file=sys.stderr)
            return
        if not dense_ply.exists():
            print(f"dense PLY not found, continuing headless: {dense_ply}", file=sys.stderr)
            return
        self.o3d = o3d
        dense = o3d.io.read_point_cloud(str(dense_ply))
        if downsample_voxel > 0.0:
            dense = dense.voxel_down_sample(downsample_voxel)
        self.trajectory_mesh = o3d.geometry.TriangleMesh()
        self.heading_arrow = o3d.geometry.TriangleMesh()
        self.current_cloud = o3d.geometry.PointCloud()
        self.visualizer = o3d.visualization.Visualizer()
        if not self.visualizer.create_window("A1088 Stage3 live map + VIO trajectory", width=1500, height=900):
            print("Open3D window could not be created, continuing headless", file=sys.stderr)
            return
        self.visualizer.add_geometry(dense)
        self.visualizer.add_geometry(self.trajectory_mesh)
        self.visualizer.add_geometry(self.heading_arrow)
        self.visualizer.add_geometry(self.current_cloud)
        render_options = self.visualizer.get_render_option()
        render_options.background_color = np.asarray([0.02, 0.02, 0.02])
        render_options.point_size = 4.0
        points = np.asarray(dense.points)
        if len(points):
            view = self.visualizer.get_view_control()
            view.set_lookat(points.mean(axis=0))
            view.set_front([0.0, -1.0, -0.45])
            view.set_up([0.0, 0.0, 1.0])
            view.set_zoom(0.65)
        self.enabled = True

    def update(self, trajectory: list[np.ndarray], current_map_pose: np.ndarray | None = None) -> bool:
        if not self.enabled or self.visualizer is None or self.o3d is None:
            return True
        if not trajectory:
            self.visualizer.poll_events()
            self.visualizer.update_renderer()
            return True
        points = np.asarray(trajectory, dtype=np.float64).reshape(-1, 3)
        heading = map_pose_forward_direction(current_map_pose, self.forward_axis)
        if np.linalg.norm(heading) < 1e-12:
            heading = trajectory_motion_direction(points)
        heading = self._stable_heading_direction(heading)
        self._update_trajectory_mesh(points)
        self._update_heading_arrow(points, heading)
        self.current_cloud.points = self.o3d.utility.Vector3dVector(points[-1:].copy())
        self.current_cloud.colors = self.o3d.utility.Vector3dVector(TRAJECTORY_HIGHLIGHT_COLOR.reshape(1, 3))
        self.visualizer.update_geometry(self.trajectory_mesh)
        self.visualizer.update_geometry(self.heading_arrow)
        self.visualizer.update_geometry(self.current_cloud)
        alive = self.visualizer.poll_events()
        self.visualizer.update_renderer()
        return bool(alive)

    def _stable_heading_direction(self, heading: np.ndarray) -> np.ndarray:
        direction = normalized_vector(heading)
        if np.linalg.norm(direction) < 1e-12:
            return direction
        if self._last_heading_direction is None:
            self._last_heading_direction = direction
            return direction
        dot = float(np.clip(np.dot(self._last_heading_direction, direction), -1.0, 1.0))
        if math.acos(dot) < math.radians(2.0):
            return self._last_heading_direction.copy()
        self._last_heading_direction = direction
        return direction

    def _replace_mesh(self, target, source) -> None:
        target.vertices = source.vertices
        target.triangles = source.triangles
        target.vertex_colors = source.vertex_colors
        target.triangle_normals = source.triangle_normals
        target.vertex_normals = source.vertex_normals

    def _empty_mesh(self):
        return self.o3d.geometry.TriangleMesh()

    def _update_trajectory_mesh(self, points: np.ndarray) -> None:
        if self.trajectory_mesh is None:
            return
        if len(points) == self._last_mesh_point_count:
            return
        self._last_mesh_point_count = len(points)
        sampled = sample_trajectory_points(points, max_segments=420)
        self._replace_mesh(self.trajectory_mesh, self._make_trajectory_tube(sampled))

    def _make_trajectory_tube(self, points: np.ndarray):
        if len(points) < 2:
            return self._empty_mesh()
        mesh = self.o3d.geometry.TriangleMesh()
        for start, end in zip(points[:-1], points[1:]):
            segment = np.asarray(end, dtype=np.float64) - np.asarray(start, dtype=np.float64)
            length = float(np.linalg.norm(segment))
            if length < 1e-9:
                continue
            cylinder = self.o3d.geometry.TriangleMesh.create_cylinder(
                radius=TRAJECTORY_TUBE_RADIUS,
                height=length,
                resolution=TRAJECTORY_TUBE_RESOLUTION,
                split=1,
            )
            vertices = np.asarray(cylinder.vertices)
            z_center = (float(vertices[:, 2].min()) + float(vertices[:, 2].max())) * 0.5
            cylinder.translate(np.asarray([0.0, 0.0, -z_center], dtype=np.float64))
            cylinder.rotate(
                rotation_matrix_between_vectors(np.asarray([0.0, 0.0, 1.0]), segment),
                center=(0.0, 0.0, 0.0),
            )
            cylinder.translate((np.asarray(start, dtype=np.float64) + np.asarray(end, dtype=np.float64)) * 0.5)
            mesh += cylinder
        if len(mesh.vertices) == 0:
            return self._empty_mesh()
        mesh.paint_uniform_color(TRAJECTORY_COLOR.tolist())
        mesh.compute_vertex_normals()
        return mesh

    def _update_heading_arrow(self, points: np.ndarray, heading: np.ndarray) -> None:
        if self.heading_arrow is None:
            return
        self._replace_mesh(self.heading_arrow, self._make_heading_arrow(points[-1], heading))

    def _make_heading_arrow(self, endpoint: np.ndarray, heading: np.ndarray):
        direction = normalized_vector(heading)
        if np.linalg.norm(direction) < 1e-12:
            return self._empty_mesh()
        cylinder_height = HEADING_ARROW_LENGTH * 0.58
        cone_height = HEADING_ARROW_LENGTH - cylinder_height
        mesh = self.o3d.geometry.TriangleMesh.create_arrow(
            cylinder_radius=HEADING_ARROW_SHAFT_RADIUS,
            cone_radius=HEADING_ARROW_TIP_RADIUS,
            cylinder_height=cylinder_height,
            cone_height=cone_height,
            resolution=HEADING_ARROW_RESOLUTION,
        )
        vertices = np.asarray(mesh.vertices)
        z_min = float(vertices[:, 2].min())
        z_max = float(vertices[:, 2].max())
        actual_length = max(1e-9, z_max - z_min)
        self._paint_heading_arrow_gradient(mesh, z_min, z_max)
        mesh.translate(np.asarray([0.0, 0.0, -z_min], dtype=np.float64))
        mesh.scale(HEADING_ARROW_LENGTH / actual_length, center=(0.0, 0.0, 0.0))
        mesh.rotate(
            rotation_matrix_between_vectors(np.asarray([0.0, 0.0, 1.0]), direction),
            center=(0.0, 0.0, 0.0),
        )
        mesh.translate(np.asarray(endpoint, dtype=np.float64))
        mesh.compute_vertex_normals()
        return mesh

    def _paint_heading_arrow_gradient(self, mesh, z_min: float, z_max: float) -> None:
        vertices = np.asarray(mesh.vertices)
        span = max(1e-9, z_max - z_min)
        weights = ((vertices[:, 2] - z_min) / span).reshape(-1, 1)
        colors = HEADING_ARROW_COLOR.reshape(1, 3) * (1.0 - weights) + HEADING_ARROW_HIGHLIGHT_COLOR.reshape(1, 3) * weights
        mesh.vertex_colors = self.o3d.utility.Vector3dVector(colors)

    def close(self) -> None:
        if self.visualizer is not None:
            self.visualizer.destroy_window()


class CameraPreview:
    def __init__(self, enabled: bool) -> None:
        self.enabled = enabled
        self.cv2 = None
        if not enabled:
            return
        try:
            import cv2
        except Exception as exc:
            print(f"OpenCV preview unavailable, continuing without camera windows: {exc}", file=sys.stderr)
            self.enabled = False
            return
        self.cv2 = cv2
        cv2.namedWindow("A1088 left", cv2.WINDOW_NORMAL)
        cv2.namedWindow("A1088 right", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("A1088 left", 640, 480)
        cv2.resizeWindow("A1088 right", 640, 480)

    def update(self, left: np.ndarray, right: np.ndarray, timestamp: float, status: str) -> bool:
        if not self.enabled or self.cv2 is None:
            return True
        left_view = self._make_view(left, f"left  {timestamp:.3f}  {status}")
        right_view = self._make_view(right, f"right {timestamp:.3f}  {status}")
        self.cv2.imshow("A1088 left", left_view)
        self.cv2.imshow("A1088 right", right_view)
        key = self.cv2.waitKey(1) & 0xFF
        return key not in {ord("q"), 27}

    def show_message(self, status: str) -> bool:
        if not self.enabled or self.cv2 is None:
            return True
        blank = np.zeros((480, 640), dtype=np.uint8)
        return self.update(blank, blank, 0.0, status)

    def poll(self) -> bool:
        if not self.enabled or self.cv2 is None:
            return True
        key = self.cv2.waitKey(1) & 0xFF
        return key not in {ord("q"), 27}

    def close(self) -> None:
        if self.enabled and self.cv2 is not None:
            self.cv2.destroyWindow("A1088 left")
            self.cv2.destroyWindow("A1088 right")

    def _make_view(self, image: np.ndarray, label: str) -> np.ndarray:
        view = image
        if view.ndim == 2:
            view = self.cv2.cvtColor(view, self.cv2.COLOR_GRAY2BGR)
        else:
            view = view.copy()
        self.cv2.putText(view, label, (12, 28), self.cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, self.cv2.LINE_AA)
        return view


def write_csv_header(path: Path, fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()


def append_csv_row(path: Path, fieldnames: list[str], row: dict[str, object]) -> None:
    with path.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writerow(row)


def format_left_status(result: replay.StereoLocalizationResult | None) -> str:
    if result is None:
        return "/"
    return f"{result.left_inliers}/{result.left_rmse_px:.2f}"


def format_right_status(result: replay.StereoLocalizationResult | None) -> str:
    if result is None:
        return "/"
    rmse = "" if result.right_rmse_px is None else f"{result.right_rmse_px:.2f}"
    joint = "J" if result.stereo_joint_refined else "-"
    return f"{result.right_checked_points}/{rmse}/{joint}"


def run_offline_check(args: argparse.Namespace) -> int:
    stage3_map = load_stage3_map(args.stage2_dir)
    images = replay.parse_images(args.stage2_dir / "colmap/sparse_text/images.txt")
    left_images = [image for image in images if image.name.startswith("left/")]
    right_by_time = {image.timestamp: image for image in images if image.name.startswith("right/")}
    selected_timestamps = replay.select_relocalization_timestamps(
        np.asarray([image.timestamp for image in left_images], dtype=np.float64),
        interval_s=args.relocalize_interval_s,
    )[: args.offline_limit]
    output_dir = args.output_dir or ROOT / "output" / f"stage3_offline_check_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "stereo_localization_check.csv"
    fields = [
        "timestamp",
        "status",
        "left_inliers",
        "left_rmse_px",
        "right_checked_points",
        "right_rmse_px",
        "stereo_joint_refined",
        "map_units_per_meter",
        "map_from_vio_x",
        "map_from_vio_y",
        "map_from_vio_z",
        "map_from_vio_rot_deg",
        "map_from_vio_delta_m",
        "map_from_vio_delta_rot_deg",
        "x",
        "y",
        "z",
    ]
    write_csv_header(csv_path, fields)
    solved = 0
    stereo_ok = 0
    for timestamp in selected_timestamps:
        left = next(image for image in left_images if abs(image.timestamp - timestamp) < 1e-6)
        right = right_by_time.get(float(timestamp))
        if right is None:
            continue
        left_image = load_gray_image(args.stage2_dir / "images_undistorted" / left.name)
        right_image = load_gray_image(args.stage2_dir / "images_undistorted" / right.name)
        result, quality = localize_stereo_pair(
            stage3_map,
            float(timestamp),
            left_image,
            right_image,
            min_inliers=args.min_inliers,
            max_left_rmse_px=args.max_left_rmse_px,
            min_right_points=args.min_right_points,
            max_right_rmse_px=args.max_right_rmse_px,
            max_right_match_distance_px=args.max_right_match_distance_px,
            ratio=args.ratio,
        )
        if result is not None:
            solved += 1
        if quality.stereo_ok:
            stereo_ok += 1
        append_csv_row(
            csv_path,
            fields,
            {
                "timestamp": f"{timestamp:.6f}",
                "status": quality.label,
                "left_inliers": "" if result is None else result.left_inliers,
                "left_rmse_px": "" if result is None else f"{result.left_rmse_px:.6f}",
                "right_checked_points": "" if result is None else result.right_checked_points,
                "right_rmse_px": "" if result is None or result.right_rmse_px is None else f"{result.right_rmse_px:.6f}",
                "stereo_joint_refined": "" if result is None else int(result.stereo_joint_refined),
                "map_units_per_meter": f"{stage3_map.map_units_per_meter:.9f}",
                "map_from_vio_x": "",
                "map_from_vio_y": "",
                "map_from_vio_z": "",
                "map_from_vio_rot_deg": "",
                "map_from_vio_delta_m": "",
                "map_from_vio_delta_rot_deg": "",
                "x": "" if result is None else f"{result.center[0]:.9f}",
                "y": "" if result is None else f"{result.center[1]:.9f}",
                "z": "" if result is None else f"{result.center[2]:.9f}",
            },
        )
        print(
            f"{timestamp:.3f} {quality.label} "
            f"left={'' if result is None else result.left_inliers} "
            f"right={'' if result is None else result.right_checked_points}"
        )
    summary = "\n".join(
        [
            "A1088 Stage3 offline stereo localization check",
            f"frames_checked: {len(selected_timestamps)}",
            f"left_pnp_solved: {solved}",
            f"stereo_ok: {stereo_ok}",
            f"csv: {csv_path}",
            "",
        ]
    )
    (output_dir / "summary.txt").write_text(summary, encoding="utf-8")
    print(summary)
    return 0 if solved > 0 else 2


def run_live(args: argparse.Namespace) -> int:
    stage3_map = load_stage3_map(args.stage2_dir)
    output_dir = args.output_dir or ROOT / "output" / f"stage3_live_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    capture_dir = args.capture_dir or output_dir / "capture"
    output_dir.mkdir(parents=True, exist_ok=True)
    capture_dir.mkdir(parents=True, exist_ok=True)

    correction_fields = [
        "timestamp",
        "status",
        "left_inliers",
        "left_rmse_px",
        "right_checked_points",
        "right_rmse_px",
        "stereo_joint_refined",
        "map_units_per_meter",
        "map_from_vio_x",
        "map_from_vio_y",
        "map_from_vio_z",
        "map_from_vio_rot_deg",
        "map_from_vio_delta_m",
        "map_from_vio_delta_rot_deg",
        "x",
        "y",
        "z",
    ]
    trajectory_fields = ["timestamp", "x", "y", "z"]
    correction_csv = output_dir / "corrections.csv"
    trajectory_csv = output_dir / "trajectory_map.csv"
    write_csv_header(correction_csv, correction_fields)
    write_csv_header(trajectory_csv, trajectory_fields)

    process = None
    if not args.no_start_capture:
        process = start_capture_process(args, capture_dir)
        print(f"started capture pid={process.pid} capture_dir={capture_dir}")
    else:
        print(f"reading existing capture_dir={capture_dir}")

    headless = args.headless or not os.environ.get("DISPLAY")
    viewer = Open3DViewer(
        args.dense_ply,
        headless=headless,
        downsample_voxel=args.downsample_voxel,
        forward_axis=args.viewer_forward_axis,
    )
    preview = CameraPreview(enabled=(not headless and args.disk_camera_preview))

    map_from_vio: np.ndarray | None = None
    current_map_pose: np.ndarray | None = None
    last_pose_timestamp = -1.0
    last_draw_timestamp = -1.0
    last_relocalize_attempt = -1.0
    last_pair_timestamp = -1.0
    last_preview_timestamp = -1.0
    latest_status = "WAITING_FOR_IMAGE"
    trajectory: list[np.ndarray] = []
    correction_count = 0
    failed_count = 0
    cam_from_imu: np.ndarray | None = None

    stop_requested = False

    def handle_stop(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)
    start_time = time.monotonic()
    try:
        while not stop_requested:
            if process is not None and process.poll() is not None:
                print(f"capture process exited code={process.returncode}")
                if args.stop_when_capture_exits:
                    break
            if time.monotonic() - start_time >= args.duration_seconds + 2 and args.stop_when_capture_exits:
                break

            calibration_path = capture_dir / "calibration/a1088_cam_param_raw.yaml"
            if cam_from_imu is None and calibration_path.exists():
                cam_from_imu = replay.parse_camera_transform_yaml(calibration_path.read_text(), "cam0", "T_cam_imu")
            elif cam_from_imu is None and SOURCE_RAW_CALIBRATION.exists():
                cam_from_imu = replay.parse_camera_transform_yaml(SOURCE_RAW_CALIBRATION.read_text(), "cam0", "T_cam_imu")

            pose_samples = replay.read_pose_samples(capture_dir / "metadata/poses.csv") if (capture_dir / "metadata/poses.csv").exists() else []
            if map_from_vio is not None and cam_from_imu is not None:
                for sample in pose_samples:
                    if sample.timestamp <= last_pose_timestamp:
                        continue
                    left_cam_sample = pose_to_left_camera(sample, cam_from_imu)
                    if left_cam_sample.timestamp - last_draw_timestamp >= args.trajectory_period_s:
                        scaled_pose = replay.scale_pose_translation(left_cam_sample, stage3_map.map_units_per_meter)
                        current_map_pose = map_from_vio @ scaled_pose.transform
                        point = current_map_pose[:3, 3].copy()
                        trajectory.append(point)
                        append_csv_row(
                            trajectory_csv,
                            trajectory_fields,
                            {"timestamp": f"{left_cam_sample.timestamp:.6f}", "x": point[0], "y": point[1], "z": point[2]},
                        )
                        last_draw_timestamp = left_cam_sample.timestamp
                    last_pose_timestamp = sample.timestamp
            elif pose_samples:
                last_pose_timestamp = max(last_pose_timestamp, pose_samples[-1].timestamp)

            now = time.monotonic()
            pairs = replay.read_live_stereo_pairs(capture_dir / "metadata/frames.csv", capture_dir)
            pair = pairs[-1] if pairs else None
            if (
                pair is not None
                and pair.timestamp > last_preview_timestamp
                and pair.left_path.exists()
                and pair.right_path.exists()
            ):
                try:
                    live_calib = read_live_calibration(capture_dir)
                    left_raw = replay.read_pgm(pair.left_path)
                    right_raw = replay.read_pgm(pair.right_path)
                    if args.preview_raw:
                        left_preview = left_raw
                        right_preview = right_raw
                    else:
                        left_preview = replay.undistort_fov_image(left_raw, live_calib["left"])
                        right_preview = replay.undistort_fov_image(right_raw, live_calib["right"])
                    last_preview_timestamp = pair.timestamp
                    if not preview.update(left_preview, right_preview, pair.timestamp, latest_status):
                        break
                except Exception as exc:
                    print(f"camera preview failed at {pair.timestamp:.3f}: {exc}", file=sys.stderr)

            if (
                pair is not None
                and pair.timestamp > last_pair_timestamp
                and now - last_relocalize_attempt >= args.relocalize_interval_s
                and pair.left_path.exists()
                and pair.right_path.exists()
            ):
                last_relocalize_attempt = now
                last_pair_timestamp = pair.timestamp
                try:
                    live_calib = read_live_calibration(capture_dir)
                    left_raw = replay.read_pgm(pair.left_path)
                    right_raw = replay.read_pgm(pair.right_path)
                    left_undistorted = replay.undistort_fov_image(left_raw, live_calib["left"])
                    right_undistorted = replay.undistort_fov_image(right_raw, live_calib["right"])
                    result, quality = localize_stereo_pair(
                        stage3_map,
                        pair.timestamp,
                        left_undistorted,
                        right_undistorted,
                        min_inliers=args.min_inliers,
                        max_left_rmse_px=args.max_left_rmse_px,
                        min_right_points=args.min_right_points,
                        max_right_rmse_px=args.max_right_rmse_px,
                        max_right_match_distance_px=args.max_right_match_distance_px,
                        ratio=args.ratio,
                    )
                    latest_status = quality.label
                    nearest_pose = replay.nearest_pose_sample(pose_samples, pair.timestamp)
                    accepted = quality.stereo_ok or (args.allow_left_only_correction and quality.left_ok)
                    diag: AlignmentDiagnostics | None = None
                    if accepted and result is not None and nearest_pose is not None and cam_from_imu is not None:
                        left_cam_pose = pose_to_left_camera(nearest_pose, cam_from_imu)
                        previous_map_from_vio = None if map_from_vio is None else map_from_vio.copy()
                        map_from_vio = replay.map_from_vio_transform(
                            result,
                            left_cam_pose,
                            vio_translation_scale=stage3_map.map_units_per_meter,
                        )
                        diag = alignment_diagnostics(map_from_vio, previous_map_from_vio)
                        correction_count += 1
                        if not trajectory:
                            trajectory.append(result.center.copy())
                    else:
                        failed_count += 1
                    append_csv_row(
                        correction_csv,
                        correction_fields,
                        {
                            "timestamp": f"{pair.timestamp:.6f}",
                            "status": quality.label,
                            "left_inliers": "" if result is None else result.left_inliers,
                            "left_rmse_px": "" if result is None else f"{result.left_rmse_px:.6f}",
                            "right_checked_points": "" if result is None else result.right_checked_points,
                            "right_rmse_px": "" if result is None or result.right_rmse_px is None else f"{result.right_rmse_px:.6f}",
                            "stereo_joint_refined": "" if result is None else int(result.stereo_joint_refined),
                            "map_units_per_meter": f"{stage3_map.map_units_per_meter:.9f}",
                            "map_from_vio_x": "" if diag is None else f"{diag.translation[0]:.9f}",
                            "map_from_vio_y": "" if diag is None else f"{diag.translation[1]:.9f}",
                            "map_from_vio_z": "" if diag is None else f"{diag.translation[2]:.9f}",
                            "map_from_vio_rot_deg": "" if diag is None else f"{diag.rotation_deg:.6f}",
                            "map_from_vio_delta_m": "" if diag is None else format_float_or_empty(diag.delta_translation_m),
                            "map_from_vio_delta_rot_deg": "" if diag is None else format_float_or_empty(diag.delta_rotation_deg),
                            "x": "" if result is None else f"{result.center[0]:.9f}",
                            "y": "" if result is None else f"{result.center[1]:.9f}",
                            "z": "" if result is None else f"{result.center[2]:.9f}",
                        },
                    )
                    print(
                        f"{pair.timestamp:.3f} {quality.label} "
                        f"corr={correction_count} fail={failed_count} "
                        f"left={format_left_status(result)} "
                        f"right={format_right_status(result)} "
                        f"align_jump={'' if diag is None else format_float_or_empty(diag.delta_translation_m)}m/"
                        f"{'' if diag is None else format_float_or_empty(diag.delta_rotation_deg)}deg"
                    )
                except Exception as exc:
                    failed_count += 1
                    latest_status = "RELOCALIZE_ERROR"
                    print(f"relocalization failed at {pair.timestamp:.3f}: {exc}", file=sys.stderr)

            if not viewer.update(trajectory, current_map_pose=current_map_pose):
                break
            time.sleep(args.poll_s)
    finally:
        preview.close()
        viewer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
        summary = "\n".join(
            [
                "A1088 Stage3 live run",
                f"capture_dir: {capture_dir}",
                f"trajectory_csv: {trajectory_csv}",
                f"correction_csv: {correction_csv}",
                f"corrections: {correction_count}",
                f"failed_attempts: {failed_count}",
                f"trajectory_points: {len(trajectory)}",
                "",
            ]
        )
        (output_dir / "summary.txt").write_text(summary, encoding="utf-8")
        print(summary)
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="A1088 Stage3 live map display with VIO trajectory and stereo relocalization.")
    parser.add_argument("--offline-check", action="store_true", help="Run localization on existing Stage2 stereo images instead of live SDK capture.")
    parser.add_argument("--stage2-dir", type=Path, default=STAGE2)
    parser.add_argument("--dense-ply", type=Path, default=DENSE_PLY)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--capture-dir", type=Path)
    parser.add_argument("--no-start-capture", action="store_true", help="Read an existing capture directory instead of starting a1088_capture.")
    parser.add_argument("--capture-bin", type=Path, default=A1088_CAPTURE_BIN)
    parser.add_argument("--sdk-config", type=Path, default=SDK_CONFIG)
    parser.add_argument("--sdk-database", type=Path, default=SDK_DATABASE)
    parser.add_argument("--duration-seconds", type=int, default=60)
    parser.add_argument("--stop-when-capture-exits", action="store_true", default=True)
    parser.add_argument("--image-fps", type=float, default=2.0)
    parser.add_argument("--poll-s", type=float, default=0.10)
    parser.add_argument("--trajectory-period-s", type=float, default=0.05)
    parser.add_argument("--relocalize-interval-s", type=float, default=1.0)
    parser.add_argument("--min-inliers", type=int, default=30)
    parser.add_argument("--max-left-rmse-px", type=float, default=3.0)
    parser.add_argument("--min-right-points", type=int, default=8)
    parser.add_argument("--max-right-rmse-px", type=float, default=12.0)
    parser.add_argument("--max-right-match-distance-px", type=float, default=12.0)
    parser.add_argument("--ratio", type=float, default=0.78)
    parser.add_argument("--allow-left-only-correction", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-sdk-camera-preview", action="store_true", help="Disable C++ SDK callback preview windows.")
    parser.add_argument("--sdk-preview-fps", type=float, default=30.0)
    parser.add_argument("--disk-camera-preview", action="store_true", help="Also show the old Python preview from saved relocalization frames.")
    parser.add_argument("--preview-raw", action="store_true", help="Show raw fisheye frames in the optional disk preview windows.")
    parser.add_argument("--usbreset-device", default=USBRESET_DEVICE, help="Run usbreset on this device before live capture. Set to empty string to disable.")
    parser.add_argument("--usbreset-wait-s", type=float, default=2.0)
    parser.add_argument("--downsample-voxel", type=float, default=0.03)
    parser.add_argument("--viewer-forward-axis", choices=sorted(VIEWER_FORWARD_AXES), default=DEFAULT_VIEWER_FORWARD_AXIS)
    parser.add_argument("--offline-limit", type=int, default=12)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.offline_check:
        return run_offline_check(args)
    return run_live(args)


if __name__ == "__main__":
    raise SystemExit(main())
