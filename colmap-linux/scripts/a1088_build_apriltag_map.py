#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import a1088_stereo_vio_replay as replay


DEFAULT_STAGE2_DIR = ROOT / "data" / "room_full_180s_20260603_165000_stage2_stereo"


@dataclass(frozen=True)
class TagCornerDetection:
    image_name: str
    stream: str
    timestamp: float
    tag_id: int
    corner_idx: int
    x: float
    y: float


@dataclass(frozen=True)
class CornerObservation:
    image_name: str
    stream: str
    timestamp: float
    camera_matrix: np.ndarray
    cam_from_world: np.ndarray
    xy: np.ndarray


@dataclass(frozen=True)
class TriangulatedCorner:
    point: np.ndarray
    rmse_px: float
    max_reproj_px: float
    observations_used: int
    observations_total: int


@dataclass(frozen=True)
class TagPose:
    tag_id: int
    corners: dict[int, TriangulatedCorner]
    center: np.ndarray
    x_axis: np.ndarray
    y_axis: np.ndarray
    normal: np.ndarray
    side_lengths: np.ndarray
    diagonal_lengths: np.ndarray


@dataclass(frozen=True)
class DetectionStats:
    images_total: int
    images_with_tags: int
    detections_total: int
    missing_pose_images: int
    tag_counts: Counter[int]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Detect AprilTag markers in the A1088 stage2 stereo images and triangulate them into the COLMAP map frame.",
    )
    parser.add_argument("--stage2-dir", type=Path, default=DEFAULT_STAGE2_DIR)
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--dictionary", choices=["36h11", "36h10", "25h9", "16h5"], default="36h11")
    parser.add_argument("--images-subdir", default="images_undistorted")
    parser.add_argument("--max-reproj-px", type=float, default=5.0)
    parser.add_argument("--min-observations-per-corner", type=int, default=4)
    parser.add_argument("--limit-images", type=int, default=0, help="Debug limit across left+right images; 0 means all.")
    return parser.parse_args()


def parse_timestamp_from_image_name(name: str) -> float:
    match = re.search(r"_(\d+\.\d+)\.(?:png|pgm|jpg|jpeg)$", name, re.IGNORECASE)
    if match is None:
        raise ValueError(f"Cannot parse timestamp from image name: {name}")
    return float(match.group(1))


def get_apriltag_dictionary(dictionary_name: str):
    import cv2

    attr_by_name = {
        "36h11": "DICT_APRILTAG_36h11",
        "36h10": "DICT_APRILTAG_36h10",
        "25h9": "DICT_APRILTAG_25h9",
        "16h5": "DICT_APRILTAG_16h5",
    }
    attr = attr_by_name[dictionary_name]
    if not hasattr(cv2.aruco, attr):
        raise ValueError(f"OpenCV aruco dictionary is unavailable: {attr}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, attr))


def create_aruco_detector(dictionary):
    import cv2

    params = cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 30
        params.cornerRefinementMinAccuracy = 0.01
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, params)
    return dictionary, params


def detect_marker_corners(gray: np.ndarray, detector) -> list[tuple[int, np.ndarray]]:
    import cv2

    if hasattr(cv2.aruco, "ArucoDetector") and hasattr(detector, "detectMarkers"):
        corners, ids, _rejected = detector.detectMarkers(gray)
    else:
        dictionary, params = detector
        corners, ids, _rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None:
        return []
    detections: list[tuple[int, np.ndarray]] = []
    for tag_id, marker_corners in zip(ids.reshape(-1), corners):
        detections.append((int(tag_id), np.asarray(marker_corners, dtype=np.float64).reshape(4, 2)))
    return detections


def iter_image_paths(stage2_dir: Path, images_subdir: str) -> list[tuple[str, Path]]:
    image_root = stage2_dir / images_subdir
    paths: list[tuple[str, Path]] = []
    for stream in ("left", "right"):
        stream_dir = image_root / stream
        paths.extend((stream, path) for path in sorted(stream_dir.glob("*")) if path.suffix.lower() in {".png", ".pgm", ".jpg", ".jpeg"})
    paths.sort(key=lambda item: (parse_timestamp_from_image_name(item[1].name), item[0]))
    return paths


def collect_tag_observations(
    stage2_dir: Path,
    images_subdir: str,
    dictionary_name: str,
    cameras: dict[int, replay.PinholeCamera],
    poses_by_name: dict[str, replay.ImagePose],
    limit_images: int = 0,
) -> tuple[list[TagCornerDetection], dict[tuple[int, int], list[CornerObservation]], DetectionStats]:
    import cv2

    dictionary = get_apriltag_dictionary(dictionary_name)
    detector = create_aruco_detector(dictionary)
    detections: list[TagCornerDetection] = []
    observations_by_corner: dict[tuple[int, int], list[CornerObservation]] = defaultdict(list)
    tag_counts: Counter[int] = Counter()
    images_total = 0
    images_with_tags = 0
    detections_total = 0
    missing_pose_images = 0

    image_paths = iter_image_paths(stage2_dir, images_subdir)
    if limit_images > 0:
        image_paths = image_paths[:limit_images]

    for stream, image_path in image_paths:
        images_total += 1
        image_name = f"{stream}/{image_path.name}"
        pose = poses_by_name.get(image_name)
        if pose is None:
            missing_pose_images += 1
            continue
        gray = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError(f"Failed to read image: {image_path}")
        marker_detections = detect_marker_corners(gray, detector)
        if marker_detections:
            images_with_tags += 1
        camera = cameras[pose.camera_id]
        timestamp = parse_timestamp_from_image_name(image_path.name)
        for tag_id, corners in marker_detections:
            detections_total += 1
            tag_counts[tag_id] += 1
            for corner_idx, xy in enumerate(corners):
                x = float(xy[0])
                y = float(xy[1])
                detections.append(
                    TagCornerDetection(
                        image_name=image_name,
                        stream=stream,
                        timestamp=timestamp,
                        tag_id=tag_id,
                        corner_idx=corner_idx,
                        x=x,
                        y=y,
                    )
                )
                observations_by_corner[(tag_id, corner_idx)].append(
                    CornerObservation(
                        image_name=image_name,
                        stream=stream,
                        timestamp=timestamp,
                        camera_matrix=camera.matrix,
                        cam_from_world=pose.cam_from_world,
                        xy=np.asarray([x, y], dtype=np.float64),
                    )
                )

    return (
        detections,
        dict(observations_by_corner),
        DetectionStats(
            images_total=images_total,
            images_with_tags=images_with_tags,
            detections_total=detections_total,
            missing_pose_images=missing_pose_images,
            tag_counts=tag_counts,
        ),
    )


def projection_matrix(observation: CornerObservation) -> np.ndarray:
    return observation.camera_matrix @ observation.cam_from_world[:3, :]


def project_world_point(point: np.ndarray, cam_from_world: np.ndarray, camera_matrix: np.ndarray) -> np.ndarray:
    xyz = np.asarray(point, dtype=np.float64).reshape(3)
    cam = cam_from_world[:3, :3] @ xyz + cam_from_world[:3, 3]
    if abs(float(cam[2])) < 1e-12:
        return np.asarray([math.nan, math.nan], dtype=np.float64)
    return np.asarray(
        [
            camera_matrix[0, 0] * cam[0] / cam[2] + camera_matrix[0, 2],
            camera_matrix[1, 1] * cam[1] / cam[2] + camera_matrix[1, 2],
        ],
        dtype=np.float64,
    )


def linear_triangulate_point(observations: list[CornerObservation]) -> np.ndarray | None:
    if len(observations) < 2:
        return None
    rows: list[np.ndarray] = []
    for observation in observations:
        p = projection_matrix(observation)
        u, v = observation.xy
        rows.append(u * p[2, :] - p[0, :])
        rows.append(v * p[2, :] - p[1, :])
    a = np.asarray(rows, dtype=np.float64)
    _u, _s, vh = np.linalg.svd(a)
    homogeneous = vh[-1]
    if abs(float(homogeneous[3])) < 1e-12:
        return None
    point = homogeneous[:3] / homogeneous[3]
    if not np.isfinite(point).all():
        return None
    return point


def reprojection_errors(point: np.ndarray, observations: list[CornerObservation]) -> np.ndarray:
    errors: list[float] = []
    for observation in observations:
        projected = project_world_point(point, observation.cam_from_world, observation.camera_matrix)
        if not np.isfinite(projected).all():
            errors.append(math.inf)
        else:
            errors.append(float(np.linalg.norm(projected - observation.xy)))
    return np.asarray(errors, dtype=np.float64)


def triangulate_corner(
    observations: list[CornerObservation],
    max_reproj_px: float,
    min_observations: int,
) -> TriangulatedCorner | None:
    if min_observations < 2:
        raise ValueError("min_observations must be at least 2")
    if max_reproj_px <= 0.0:
        raise ValueError("max_reproj_px must be positive")
    if len(observations) < min_observations:
        return None

    active = list(observations)
    while len(active) >= min_observations:
        point = linear_triangulate_point(active)
        if point is None:
            return None
        errors = reprojection_errors(point, active)
        finite = np.isfinite(errors)
        if not np.all(finite):
            worst_idx = int(np.argmax(np.where(finite, errors, math.inf)))
        else:
            worst_idx = int(np.argmax(errors))
        max_error = float(errors[worst_idx])
        rmse = float(np.sqrt(np.mean(errors[finite] * errors[finite]))) if np.any(finite) else math.inf
        if max_error <= max_reproj_px and math.isfinite(rmse):
            return TriangulatedCorner(
                point=point,
                rmse_px=rmse,
                max_reproj_px=max_error,
                observations_used=len(active),
                observations_total=len(observations),
            )
        if len(active) == min_observations:
            return None
        active.pop(worst_idx)
    return None


def triangulate_all_corners(
    observations_by_corner: dict[tuple[int, int], list[CornerObservation]],
    max_reproj_px: float,
    min_observations_per_corner: int,
) -> dict[tuple[int, int], TriangulatedCorner]:
    triangulated: dict[tuple[int, int], TriangulatedCorner] = {}
    for key, observations in sorted(observations_by_corner.items()):
        corner = triangulate_corner(
            observations,
            max_reproj_px=max_reproj_px,
            min_observations=min_observations_per_corner,
        )
        if corner is not None:
            triangulated[key] = corner
    return triangulated


def normalize(vector: np.ndarray) -> np.ndarray | None:
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        return None
    return np.asarray(vector, dtype=np.float64) / norm


def estimate_tag_poses(triangulated: dict[tuple[int, int], TriangulatedCorner]) -> list[TagPose]:
    by_tag: dict[int, dict[int, TriangulatedCorner]] = defaultdict(dict)
    for (tag_id, corner_idx), corner in triangulated.items():
        by_tag[tag_id][corner_idx] = corner

    tag_poses: list[TagPose] = []
    for tag_id, corners in sorted(by_tag.items()):
        if any(idx not in corners for idx in range(4)):
            continue
        points = [corners[idx].point for idx in range(4)]
        edge_x = points[1] - points[0]
        edge_y_hint = points[3] - points[0]
        x_axis = normalize(edge_x)
        if x_axis is None:
            continue
        normal = normalize(np.cross(edge_x, edge_y_hint))
        if normal is None:
            continue
        y_axis = normalize(np.cross(normal, x_axis))
        if y_axis is None:
            continue
        side_lengths = np.asarray(
            [
                np.linalg.norm(points[1] - points[0]),
                np.linalg.norm(points[2] - points[1]),
                np.linalg.norm(points[3] - points[2]),
                np.linalg.norm(points[0] - points[3]),
            ],
            dtype=np.float64,
        )
        diagonal_lengths = np.asarray(
            [
                np.linalg.norm(points[2] - points[0]),
                np.linalg.norm(points[3] - points[1]),
            ],
            dtype=np.float64,
        )
        tag_poses.append(
            TagPose(
                tag_id=tag_id,
                corners=dict(corners),
                center=np.mean(np.asarray(points, dtype=np.float64), axis=0),
                x_axis=x_axis,
                y_axis=y_axis,
                normal=normal,
                side_lengths=side_lengths,
                diagonal_lengths=diagonal_lengths,
            )
        )
    return tag_poses


def write_observations_csv(path: Path, detections: list[TagCornerDetection]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["timestamp", "stream", "image_name", "tag_id", "corner_idx", "x", "y"])
        for detection in detections:
            writer.writerow(
                [
                    f"{detection.timestamp:.6f}",
                    detection.stream,
                    detection.image_name,
                    detection.tag_id,
                    detection.corner_idx,
                    f"{detection.x:.6f}",
                    f"{detection.y:.6f}",
                ]
            )


def write_corners_csv(path: Path, triangulated: dict[tuple[int, int], TriangulatedCorner]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "tag_id",
                "corner_idx",
                "x_colmap",
                "y_colmap",
                "z_colmap",
                "rmse_px",
                "max_reproj_px",
                "observations_used",
                "observations_total",
            ]
        )
        for (tag_id, corner_idx), corner in sorted(triangulated.items()):
            writer.writerow(
                [
                    tag_id,
                    corner_idx,
                    f"{corner.point[0]:.9f}",
                    f"{corner.point[1]:.9f}",
                    f"{corner.point[2]:.9f}",
                    f"{corner.rmse_px:.6f}",
                    f"{corner.max_reproj_px:.6f}",
                    corner.observations_used,
                    corner.observations_total,
                ]
            )


def write_tag_counts_csv(path: Path, tag_counts: Counter[int]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["tag_id", "detections"])
        for tag_id, count in sorted(tag_counts.items()):
            writer.writerow([tag_id, count])


def as_float_list(values: np.ndarray) -> list[float]:
    return [float(value) for value in np.asarray(values, dtype=np.float64).reshape(-1)]


def tag_pose_to_yaml(tag_pose: TagPose) -> dict:
    corner_points = {idx: as_float_list(tag_pose.corners[idx].point) for idx in range(4)}
    corner_rmse = {idx: float(tag_pose.corners[idx].rmse_px) for idx in range(4)}
    corner_observations_used = {idx: int(tag_pose.corners[idx].observations_used) for idx in range(4)}
    corner_observations_total = {idx: int(tag_pose.corners[idx].observations_total) for idx in range(4)}
    return {
        "tag_id": int(tag_pose.tag_id),
        "center_colmap": as_float_list(tag_pose.center),
        "corners_colmap": corner_points,
        "x_axis_colmap": as_float_list(tag_pose.x_axis),
        "y_axis_colmap": as_float_list(tag_pose.y_axis),
        "normal_colmap": as_float_list(tag_pose.normal),
        "side_lengths_colmap": as_float_list(tag_pose.side_lengths),
        "side_mean_colmap": float(np.mean(tag_pose.side_lengths)),
        "side_std_colmap": float(np.std(tag_pose.side_lengths)),
        "diagonal_lengths_colmap": as_float_list(tag_pose.diagonal_lengths),
        "corner_rmse_px": corner_rmse,
        "corner_observations_used": corner_observations_used,
        "corner_observations_total": corner_observations_total,
    }


def write_tag_poses_yaml(
    path: Path,
    stage2_dir: Path,
    dictionary_name: str,
    map_units_per_meter: float,
    max_reproj_px: float,
    min_observations_per_corner: int,
    stats: DetectionStats,
    triangulated: dict[tuple[int, int], TriangulatedCorner],
    tag_poses: list[TagPose],
) -> None:
    payload = {
        "stage2_dir": str(stage2_dir),
        "dictionary": dictionary_name,
        "map_units_per_meter": float(map_units_per_meter),
        "max_reproj_px": float(max_reproj_px),
        "min_observations_per_corner": int(min_observations_per_corner),
        "images_total": int(stats.images_total),
        "images_with_tags": int(stats.images_with_tags),
        "detections_total": int(stats.detections_total),
        "unique_detected_tags": int(len(stats.tag_counts)),
        "triangulated_corners": int(len(triangulated)),
        "complete_tag_poses": int(len(tag_poses)),
        "tags": [tag_pose_to_yaml(tag_pose) for tag_pose in tag_poses],
    }
    path.write_text(yaml.safe_dump(payload, sort_keys=False, allow_unicode=False), encoding="utf-8")


def write_tag_poses_ply(path: Path, tag_poses: list[TagPose]) -> None:
    vertices: list[tuple[np.ndarray, tuple[int, int, int]]] = []
    edges: list[tuple[int, int, tuple[int, int, int]]] = []
    for tag_pose in tag_poses:
        base = len(vertices)
        for idx in range(4):
            vertices.append((tag_pose.corners[idx].point, (0, 220, 90)))
        center_idx = len(vertices)
        vertices.append((tag_pose.center, (255, 60, 60)))
        normal_len = max(float(np.mean(tag_pose.side_lengths)) * 0.45, 0.03)
        normal_idx = len(vertices)
        vertices.append((tag_pose.center + tag_pose.normal * normal_len, (60, 120, 255)))
        for start, end in [(0, 1), (1, 2), (2, 3), (3, 0)]:
            edges.append((base + start, base + end, (0, 220, 90)))
        edges.append((center_idx, normal_idx, (60, 120, 255)))

    lines = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(vertices)}",
        "property float x",
        "property float y",
        "property float z",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        f"element edge {len(edges)}",
        "property int vertex1",
        "property int vertex2",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
    ]
    for point, color in vertices:
        lines.append(
            f"{point[0]:.9f} {point[1]:.9f} {point[2]:.9f} {color[0]} {color[1]} {color[2]}"
        )
    for start, end, color in edges:
        lines.append(f"{start} {end} {color[0]} {color[1]} {color[2]}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_summary_txt(
    path: Path,
    stats: DetectionStats,
    map_units_per_meter: float,
    triangulated: dict[tuple[int, int], TriangulatedCorner],
    tag_poses: list[TagPose],
    output_dir: Path,
) -> None:
    side_means = np.asarray([np.mean(tag_pose.side_lengths) for tag_pose in tag_poses], dtype=np.float64)
    side_stds = np.asarray([np.std(tag_pose.side_lengths) for tag_pose in tag_poses], dtype=np.float64)
    rmse_values = np.asarray([corner.rmse_px for corner in triangulated.values()], dtype=np.float64)
    lines = [
        "A1088 offline AprilTag map trial",
        f"images_total: {stats.images_total}",
        f"images_with_tags: {stats.images_with_tags}",
        f"detections_total: {stats.detections_total}",
        f"unique_detected_tags: {len(stats.tag_counts)}",
        f"triangulated_corners: {len(triangulated)}",
        f"complete_tag_poses: {len(tag_poses)}",
        f"missing_pose_images: {stats.missing_pose_images}",
        f"map_units_per_meter: {map_units_per_meter:.9f}",
    ]
    if len(rmse_values) > 0:
        lines.extend(
            [
                f"corner_rmse_px_median: {float(np.median(rmse_values)):.6f}",
                f"corner_rmse_px_p90: {float(np.percentile(rmse_values, 90)):.6f}",
            ]
        )
    if len(side_means) > 0:
        lines.extend(
            [
                f"tag_side_colmap_median: {float(np.median(side_means)):.9f}",
                f"tag_side_colmap_p10: {float(np.percentile(side_means, 10)):.9f}",
                f"tag_side_colmap_p90: {float(np.percentile(side_means, 90)):.9f}",
                f"tag_side_internal_std_median: {float(np.median(side_stds)):.9f}",
            ]
        )
    lines.extend(
        [
            "",
            f"observations_csv: {output_dir / 'apriltag_observations.csv'}",
            f"triangulated_corners_csv: {output_dir / 'apriltag_triangulated_corners.csv'}",
            f"tag_poses_yaml: {output_dir / 'apriltag_map_poses.yaml'}",
            f"tag_poses_ply: {output_dir / 'apriltag_map_poses.ply'}",
            f"tag_counts_csv: {output_dir / 'apriltag_detection_counts.csv'}",
        ]
    )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    args = parse_args()
    stage2_dir = args.stage2_dir.resolve()
    output_dir = args.output_dir.resolve() if args.output_dir is not None else stage2_dir / "tags"
    output_dir.mkdir(parents=True, exist_ok=True)

    cameras = replay.parse_pinhole_cameras(stage2_dir / "colmap/sparse_text/cameras.txt")
    image_poses = replay.parse_image_poses(stage2_dir / "colmap/sparse_text/images.txt")
    poses_by_name = {pose.name: pose for pose in image_poses}
    calibration_text = (stage2_dir / "calibration/undistorted_pinhole.yaml").read_text(encoding="utf-8")
    right_from_left_m = replay.parse_stereo_transform_yaml(calibration_text)
    map_units_per_meter = replay.estimate_map_units_per_meter(
        image_poses,
        calibrated_baseline_m=float(np.linalg.norm(right_from_left_m[:3, 3])),
    )

    detections, observations_by_corner, stats = collect_tag_observations(
        stage2_dir,
        images_subdir=args.images_subdir,
        dictionary_name=args.dictionary,
        cameras=cameras,
        poses_by_name=poses_by_name,
        limit_images=args.limit_images,
    )
    triangulated = triangulate_all_corners(
        observations_by_corner,
        max_reproj_px=args.max_reproj_px,
        min_observations_per_corner=args.min_observations_per_corner,
    )
    tag_poses = estimate_tag_poses(triangulated)

    write_observations_csv(output_dir / "apriltag_observations.csv", detections)
    write_corners_csv(output_dir / "apriltag_triangulated_corners.csv", triangulated)
    write_tag_counts_csv(output_dir / "apriltag_detection_counts.csv", stats.tag_counts)
    write_tag_poses_yaml(
        output_dir / "apriltag_map_poses.yaml",
        stage2_dir=stage2_dir,
        dictionary_name=args.dictionary,
        map_units_per_meter=map_units_per_meter,
        max_reproj_px=args.max_reproj_px,
        min_observations_per_corner=args.min_observations_per_corner,
        stats=stats,
        triangulated=triangulated,
        tag_poses=tag_poses,
    )
    write_tag_poses_ply(output_dir / "apriltag_map_poses.ply", tag_poses)
    write_summary_txt(output_dir / "summary.txt", stats, map_units_per_meter, triangulated, tag_poses, output_dir)

    print(f"images: {stats.images_with_tags}/{stats.images_total} with tags")
    print(f"detections: {stats.detections_total}, unique tags: {len(stats.tag_counts)}")
    print(f"triangulated corners: {len(triangulated)}, complete tag poses: {len(tag_poses)}")
    print(f"output: {output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
