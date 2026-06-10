from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

import a1088_stereo_vio_replay as replay


@dataclass(frozen=True)
class AprilTagLandmark:
    tag_id: int
    corners: dict[int, np.ndarray]


@dataclass(frozen=True)
class AprilTagMap:
    tags: dict[int, AprilTagLandmark]
    map_units_per_meter: float
    dictionary: str


@dataclass(frozen=True)
class DetectedTag:
    tag_id: int
    corners: np.ndarray


@dataclass(frozen=True)
class TagLocalizationQuality:
    stereo_ok: bool
    left_ok: bool
    label: str
    tag_ids: tuple[int, ...]
    left_corners: int
    right_corners: int


def load_apriltag_map(path: Path) -> AprilTagMap:
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    tags: dict[int, AprilTagLandmark] = {}
    for item in payload.get("tags", []):
        tag_id = int(item["tag_id"])
        raw_corners = item["corners_colmap"]
        corners = {
            int(index): np.asarray(point, dtype=np.float64).reshape(3)
            for index, point in raw_corners.items()
        }
        if all(index in corners for index in range(4)):
            tags[tag_id] = AprilTagLandmark(tag_id=tag_id, corners=corners)
    if not tags:
        raise ValueError(f"No complete AprilTag landmarks found in {path}")
    return AprilTagMap(
        tags=tags,
        map_units_per_meter=float(payload.get("map_units_per_meter", 1.0)),
        dictionary=str(payload.get("dictionary", "36h11")),
    )


def get_apriltag_dictionary(dictionary_name: str):
    import cv2

    attr_by_name = {
        "36h11": "DICT_APRILTAG_36h11",
        "36h10": "DICT_APRILTAG_36h10",
        "25h9": "DICT_APRILTAG_25h9",
        "16h5": "DICT_APRILTAG_16h5",
    }
    attr = attr_by_name.get(dictionary_name, dictionary_name)
    if not hasattr(cv2.aruco, attr):
        raise ValueError(f"OpenCV aruco dictionary is unavailable: {attr}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, attr))


def create_detector(dictionary_name: str):
    import cv2

    dictionary = get_apriltag_dictionary(dictionary_name)
    params = cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 30
        params.cornerRefinementMinAccuracy = 0.01
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, params)
    return dictionary, params


def detect_tags(gray: np.ndarray, detector, allowed_ids: set[int] | None = None) -> list[DetectedTag]:
    import cv2

    if hasattr(cv2.aruco, "ArucoDetector") and hasattr(detector, "detectMarkers"):
        corners, ids, _rejected = detector.detectMarkers(gray)
    else:
        dictionary, params = detector
        corners, ids, _rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None:
        return []
    detections: list[DetectedTag] = []
    for tag_id, marker_corners in zip(ids.reshape(-1), corners):
        int_id = int(tag_id)
        if allowed_ids is not None and int_id not in allowed_ids:
            continue
        detections.append(
            DetectedTag(
                tag_id=int_id,
                corners=np.asarray(marker_corners, dtype=np.float64).reshape(4, 2),
            )
        )
    return detections


def collect_correspondences(
    tag_map: AprilTagMap,
    detections: list[DetectedTag],
) -> tuple[np.ndarray, np.ndarray, tuple[int, ...]]:
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    tag_ids: set[int] = set()
    for detection in detections:
        landmark = tag_map.tags.get(detection.tag_id)
        if landmark is None:
            continue
        if detection.corners.shape != (4, 2):
            continue
        tag_ids.add(detection.tag_id)
        for corner_idx in range(4):
            object_points.append(landmark.corners[corner_idx])
            image_points.append(detection.corners[corner_idx])
    if not object_points:
        return (
            np.zeros((0, 3), dtype=np.float64),
            np.zeros((0, 2), dtype=np.float64),
            tuple(),
        )
    return (
        np.asarray(object_points, dtype=np.float64),
        np.asarray(image_points, dtype=np.float64),
        tuple(sorted(tag_ids)),
    )


def solve_tag_left_pnp(
    object_points: np.ndarray,
    image_points: np.ndarray,
    camera_matrix: np.ndarray,
    timestamp: float,
    ransac_reproj_px: float,
    min_left_corners: int,
) -> replay.StereoLocalizationResult | None:
    import cv2

    objects = np.asarray(object_points, dtype=np.float64).reshape(-1, 3)
    images = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)
    if len(objects) < max(4, min_left_corners):
        return None
    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        objects.reshape(-1, 1, 3),
        images.reshape(-1, 1, 2),
        np.asarray(camera_matrix, dtype=np.float64),
        None,
        iterationsCount=200,
        reprojectionError=float(ransac_reproj_px),
        confidence=0.999,
        flags=cv2.SOLVEPNP_EPNP,
    )
    if not success or inliers is None or len(inliers) < min_left_corners:
        return None
    inlier_idx = inliers[:, 0].astype(np.int64)
    inlier_objects = objects[inlier_idx]
    inlier_images = images[inlier_idx]
    cv2.solvePnP(
        inlier_objects.reshape(-1, 1, 3),
        inlier_images.reshape(-1, 1, 2),
        np.asarray(camera_matrix, dtype=np.float64),
        None,
        rvec,
        tvec,
        useExtrinsicGuess=True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    rotation, _ = cv2.Rodrigues(rvec)
    left_cam_from_map = np.eye(4, dtype=np.float64)
    left_cam_from_map[:3, :3] = rotation
    left_cam_from_map[:3, 3] = tvec.reshape(3)
    map_from_left_cam = np.linalg.inv(left_cam_from_map)
    left_rmse = replay.compute_reprojection_rmse(
        inlier_objects,
        inlier_images,
        left_cam_from_map,
        camera_matrix,
    )
    return replay.StereoLocalizationResult(
        timestamp=timestamp,
        left_cam_from_world=left_cam_from_map,
        map_from_left_cam=map_from_left_cam,
        center=map_from_left_cam[:3, 3].copy(),
        correspondences=len(objects),
        left_inliers=len(inlier_idx),
        left_rmse_px=left_rmse,
        right_rmse_px=None,
        right_checked_points=0,
    )


def localize_from_detected_tags(
    tag_map: AprilTagMap,
    timestamp: float,
    left_detections: list[DetectedTag],
    right_detections: list[DetectedTag],
    left_camera_matrix: np.ndarray,
    right_camera_matrix: np.ndarray,
    right_from_left: np.ndarray,
    min_left_corners: int,
    min_right_corners: int,
    max_left_rmse_px: float,
    max_right_rmse_px: float,
    ransac_reproj_px: float,
) -> tuple[replay.StereoLocalizationResult | None, TagLocalizationQuality]:
    left_objects, left_images, left_tag_ids = collect_correspondences(tag_map, left_detections)
    right_objects, right_images, right_tag_ids = collect_correspondences(tag_map, right_detections)
    tag_ids = tuple(sorted(set(left_tag_ids) | set(right_tag_ids)))
    if len(left_objects) < min_left_corners:
        return (
            None,
            TagLocalizationQuality(
                stereo_ok=False,
                left_ok=False,
                label="NO_TAG_LEFT_PNP",
                tag_ids=tag_ids,
                left_corners=len(left_objects),
                right_corners=len(right_objects),
            ),
        )
    result = solve_tag_left_pnp(
        left_objects,
        left_images,
        left_camera_matrix,
        timestamp=timestamp,
        ransac_reproj_px=ransac_reproj_px,
        min_left_corners=min_left_corners,
    )
    if result is None:
        return (
            None,
            TagLocalizationQuality(
                stereo_ok=False,
                left_ok=False,
                label="BAD_TAG_LEFT_PNP",
                tag_ids=tag_ids,
                left_corners=len(left_objects),
                right_corners=len(right_objects),
            ),
        )

    checked = result
    if len(right_objects) >= min_right_corners:
        checked = replay.refine_stereo_pose_joint(
            result,
            left_objects,
            left_images,
            right_objects,
            right_images,
            right_from_left,
            left_camera_matrix,
            right_camera_matrix,
            max_nfev=40,
        )
    elif len(right_objects) > 0:
        rmse = replay.compute_reprojection_rmse(
            right_objects,
            right_images,
            right_from_left @ result.left_cam_from_world,
            right_camera_matrix,
        )
        checked = replay.StereoLocalizationResult(
            timestamp=result.timestamp,
            left_cam_from_world=result.left_cam_from_world,
            map_from_left_cam=result.map_from_left_cam,
            center=result.center,
            correspondences=result.correspondences,
            left_inliers=result.left_inliers,
            left_rmse_px=result.left_rmse_px,
            right_rmse_px=rmse,
            right_checked_points=len(right_objects),
            stereo_joint_refined=False,
        )

    left_ok = checked.left_inliers >= min_left_corners and checked.left_rmse_px <= max_left_rmse_px
    stereo_ok = (
        left_ok
        and checked.stereo_joint_refined
        and checked.right_rmse_px is not None
        and math.isfinite(checked.right_rmse_px)
        and checked.right_checked_points >= min_right_corners
        and checked.right_rmse_px <= max_right_rmse_px
    )
    if stereo_ok:
        label = "TAG_STEREO_LOCK"
    elif left_ok:
        label = "TAG_LEFT_LOCK"
    else:
        label = "BAD_TAG_PNP"
    return (
        checked,
        TagLocalizationQuality(
            stereo_ok=stereo_ok,
            left_ok=left_ok,
            label=label,
            tag_ids=tag_ids,
            left_corners=len(left_objects),
            right_corners=len(right_objects),
        ),
    )


class StereoAprilTagLocalizer:
    def __init__(
        self,
        tag_map: AprilTagMap,
        left_camera_matrix: np.ndarray,
        right_camera_matrix: np.ndarray,
        right_from_left: np.ndarray,
    ) -> None:
        self.tag_map = tag_map
        self.left_camera_matrix = np.asarray(left_camera_matrix, dtype=np.float64)
        self.right_camera_matrix = np.asarray(right_camera_matrix, dtype=np.float64)
        self.right_from_left = np.asarray(right_from_left, dtype=np.float64)
        self.detector = create_detector(tag_map.dictionary)
        self.allowed_ids = set(tag_map.tags)

    def localize(
        self,
        timestamp: float,
        left_undistorted: np.ndarray,
        right_undistorted: np.ndarray,
        min_left_corners: int,
        min_right_corners: int,
        max_left_rmse_px: float,
        max_right_rmse_px: float,
        ransac_reproj_px: float,
    ) -> tuple[replay.StereoLocalizationResult | None, TagLocalizationQuality]:
        left_detections = detect_tags(left_undistorted, self.detector, self.allowed_ids)
        right_detections = detect_tags(right_undistorted, self.detector, self.allowed_ids)
        return localize_from_detected_tags(
            self.tag_map,
            timestamp=timestamp,
            left_detections=left_detections,
            right_detections=right_detections,
            left_camera_matrix=self.left_camera_matrix,
            right_camera_matrix=self.right_camera_matrix,
            right_from_left=self.right_from_left,
            min_left_corners=min_left_corners,
            min_right_corners=min_right_corners,
            max_left_rmse_px=max_left_rmse_px,
            max_right_rmse_px=max_right_rmse_px,
            ransac_reproj_px=ransac_reproj_px,
        )
