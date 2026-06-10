#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ctypes
import csv
import math
import os
import pickle
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterator

CODE_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = CODE_ROOT.parent
sys.path.insert(0, str(CODE_ROOT))

import numpy as np
import yaml

import a1088_apriltag_localization as tagloc
import a1088_live_stage3_viewer as stage3
import a1088_stereo_vio_replay as replay


SDK = PROJECT_ROOT / "carina_SDK_2.5.13/Ubuntu20.04/x86_64"
LIB = SDK / "lib/libcarina_vio.so"
CONFIG = SDK / "custom_config.yaml"
SDK_DATABASE = SDK / "database.bin"
DEFAULT_STAGE2 = CODE_ROOT / "data/room_full_180s_20260603_165000_stage2_stereo"
DEFAULT_APRILTAG_MAP = DEFAULT_STAGE2 / "tags/apriltag_map_poses.yaml"
DEFAULT_DENSE_PLY = (
    CODE_ROOT
    / "output/output/room_full_180s_20260603_165000_stage2_dense/room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply"
)
DEFAULT_OUTPUT = CODE_ROOT / "output"
SOURCE_RAW_CALIBRATION = CODE_ROOT / "data/room_full_180s_20260603_165000/calibration/a1088_cam_param_raw.yaml"
PREFERRED_PYTHON = Path("/home/linux-2004/桌面/conda-envs/a1088-stage3/bin/python")
SYSTEM_LIBFFI = Path("/usr/lib/x86_64-linux-gnu/libffi.so.7")
DEFAULT_REQUIRED_USB_DEVICE = ""


PoseCb = ctypes.CFUNCTYPE(None, ctypes.POINTER(ctypes.c_float), ctypes.c_double, ctypes.c_void_p)
VsyncCb = ctypes.CFUNCTYPE(None, ctypes.c_double, ctypes.c_void_p)
ImuCb = ctypes.CFUNCTYPE(None, ctypes.POINTER(ctypes.c_float), ctypes.c_double, ctypes.c_void_p)
CameraCb = ctypes.CFUNCTYPE(
    None,
    ctypes.c_void_p,
    ctypes.c_void_p,
    ctypes.c_void_p,
    ctypes.c_void_p,
    ctypes.c_double,
    ctypes.c_int,
    ctypes.c_int,
    ctypes.c_void_p,
)
PointsCb = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_double, ctypes.c_void_p)
EventCb = ctypes.CFUNCTYPE(None, ctypes.c_ubyte, ctypes.c_void_p)


@dataclass(frozen=True)
class LiveFrame:
    timestamp: float
    left: np.ndarray | None
    right: np.ndarray | None
    received_wall: float = 0.0


@dataclass(frozen=True)
class OutputPaths:
    trajectory_csv: Path
    corrections_csv: Path
    summary_txt: Path

    def __iter__(self) -> Iterator[Path]:
        yield self.trajectory_csv
        yield self.corrections_csv
        yield self.summary_txt


@dataclass(frozen=True)
class AlignmentDiagnostics:
    translation: np.ndarray
    rotation_deg: float
    delta_translation_m: float
    delta_rotation_deg: float


@dataclass(frozen=True)
class RuntimeLocalization:
    name: str
    map_units_per_meter: float
    localizer: object


class LiveMapAlignment:
    def __init__(self, vio_translation_scale: float = 1.0) -> None:
        self._lock = threading.Lock()
        self._map_from_vio: np.ndarray | None = None
        self._vio_translation_scale = float(vio_translation_scale)

    def update(self, map_from_vio: np.ndarray) -> None:
        matrix = np.asarray(map_from_vio, dtype=np.float64)
        if matrix.shape != (4, 4):
            raise ValueError("map_from_vio must be 4x4")
        with self._lock:
            self._map_from_vio = matrix.copy()

    def matrix(self) -> np.ndarray | None:
        with self._lock:
            return None if self._map_from_vio is None else self._map_from_vio.copy()

    def transform(self, vio_transform: np.ndarray) -> np.ndarray | None:
        transform = self.transform_pose(vio_transform)
        if transform is None:
            return None
        return transform[:3, 3].copy()

    def transform_pose(self, vio_transform: np.ndarray) -> np.ndarray | None:
        current = self.matrix()
        if current is None:
            return None
        scaled_vio_transform = np.asarray(vio_transform, dtype=np.float64).copy()
        scaled_vio_transform[:3, 3] *= self._vio_translation_scale
        return current @ scaled_vio_transform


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


class LiveState:
    def __init__(self, max_pose_samples: int = 600) -> None:
        self.lock = threading.Lock()
        self.running = True
        self.latest_frame: LiveFrame | None = None
        self.latest_pose: replay.PoseSample | None = None
        self.pose_samples: deque[replay.PoseSample] = deque(maxlen=max_pose_samples)
        self.latest_status = "WAITING_FOR_MAP_LOCK"
        self.camera_callbacks = 0
        self.pose_callbacks = 0
        self.corrections = 0
        self.failed_corrections = 0
        self.last_event: int | None = None
        self.sdk_error: str | None = None
        self.sdk_started = False

    def stop(self) -> None:
        with self.lock:
            self.running = False

    def is_running(self) -> bool:
        with self.lock:
            return self.running

    def set_frame(self, frame: LiveFrame) -> None:
        with self.lock:
            self.latest_frame = frame
            self.camera_callbacks += 1

    def set_pose(self, pose: replay.PoseSample) -> None:
        with self.lock:
            self.latest_pose = pose
            self.pose_samples.append(pose)
            self.pose_callbacks += 1

    def snapshot(self) -> tuple[LiveFrame | None, replay.PoseSample | None, list[replay.PoseSample], str]:
        with self.lock:
            return self.latest_frame, self.latest_pose, list(self.pose_samples), self.latest_status

    def stats(self) -> tuple[int, int, int, int, int | None]:
        with self.lock:
            return (
                self.camera_callbacks,
                self.pose_callbacks,
                self.corrections,
                self.failed_corrections,
                self.last_event,
            )

    def set_status(self, status: str) -> None:
        with self.lock:
            self.latest_status = status

    def set_sdk_error(self, message: str) -> None:
        with self.lock:
            self.sdk_error = message
            self.latest_status = "SDK_PRODUCER_ERROR"
            self.running = False

    def mark_sdk_started(self) -> None:
        with self.lock:
            self.sdk_started = True
            self.latest_status = "WAITING_FOR_MAP_LOCK"


STATE = LiveState()


def send_bridge_message(sock: socket.socket, message: object) -> None:
    payload = pickle.dumps(message, protocol=pickle.HIGHEST_PROTOCOL)
    sock.sendall(struct.pack("<I", len(payload)) + payload)


def recv_exact(sock: socket.socket, size: int) -> bytes:
    chunks: list[bytes] = []
    remaining = size
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise EOFError("bridge socket closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def recv_bridge_message(sock: socket.socket) -> object:
    header = recv_exact(sock, 4)
    (size,) = struct.unpack("<I", header)
    return pickle.loads(recv_exact(sock, size))


class UndistortCache:
    def __init__(self, calibration: dict[str, replay.FovCameraCalibration]) -> None:
        self.calibration = calibration
        self._lock = threading.Lock()
        self._maps: dict[tuple[str, tuple[int, int]], tuple[np.ndarray, np.ndarray]] = {}

    def maps_for(self, stream: str, image_shape: tuple[int, int]) -> tuple[np.ndarray, np.ndarray]:
        key = (stream, image_shape)
        with self._lock:
            maps = self._maps.get(key)
            if maps is None:
                maps = replay.build_fov_undistort_map(self.calibration[stream], image_shape)
                self._maps[key] = maps
            return maps

    def undistort(self, stream: str, image: np.ndarray) -> np.ndarray:
        return replay.remap_fov_image(image, self.maps_for(stream, image.shape))


def maybe_reexec_with_runtime() -> None:
    if os.environ.get("A1088_LIVE_PREVIEW_NO_REEXEC") == "1":
        return
    if os.environ.get("A1088_LIVE_PREVIEW_PY_READY") == "1":
        return
    if not PREFERRED_PYTHON.exists():
        return
    if Path(sys.executable).resolve() == PREFERRED_PYTHON.resolve():
        return
    env = os.environ.copy()
    env["A1088_LIVE_PREVIEW_PY_READY"] = "1"
    os.execve(str(PREFERRED_PYTHON), [str(PREFERRED_PYTHON), *sys.argv], env)


def ensure_sdk_library_path() -> None:
    sdk_lib = str(SDK / "lib")
    extra_libs = [
        sdk_lib,
        "/home/linux-2004/ORB-SLAM2/deps/pangolin-compat",
        "/home/linux-2004/ORB-SLAM2/deps/Pangolin-build",
    ]
    existing = os.environ.get("LD_LIBRARY_PATH", "")
    existing_preload = os.environ.get("LD_PRELOAD", "")
    preload_ready = not SYSTEM_LIBFFI.exists() or str(SYSTEM_LIBFFI) in existing_preload.split(":")
    library_path_ready = all(path in existing.split(":") for path in extra_libs)
    if library_path_ready and preload_ready:
        return
    env = os.environ.copy()
    if not library_path_ready:
        env["LD_LIBRARY_PATH"] = ":".join(extra_libs + ([existing] if existing else []))
    if not preload_ready:
        env["LD_PRELOAD"] = ":".join([str(SYSTEM_LIBFFI)] + ([existing_preload] if existing_preload else []))
    env["A1088_LIVE_PREVIEW_PY_READY"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], env)


def default_output_paths(output_dir: Path) -> OutputPaths:
    return OutputPaths(
        trajectory_csv=output_dir / "trajectory_map.csv",
        corrections_csv=output_dir / "corrections.csv",
        summary_txt=output_dir / "summary.txt",
    )


def pose_payload_to_sample(payload: np.ndarray, timestamp: float) -> replay.PoseSample:
    values = np.asarray(payload, dtype=np.float64).reshape(-1)
    if len(values) < 16:
        raise ValueError("A1088 pose payload must contain at least 16 floats")
    matrix = values[:16].reshape((4, 4), order="F")
    return replay.PoseSample(timestamp=float(timestamp), transform=matrix)


def write_csv_header(path: Path, fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()


def append_csv_row(path: Path, fieldnames: list[str], row: dict[str, object]) -> None:
    with path.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writerow(row)


def write_run_summary(
    state: LiveState,
    args: argparse.Namespace,
    output_dir: Path,
    paths: OutputPaths,
    trajectory_points: int,
) -> str:
    with state.lock:
        summary = "\n".join(
            [
                "A1088 direct live preview",
                "image_saving: disabled",
                f"localizer: {args.localizer}",
                f"apriltag_map: {args.apriltag_map}",
                f"output_dir: {output_dir}",
                f"dense_ply: {args.dense_ply}",
                f"trajectory_csv: {paths.trajectory_csv}",
                f"corrections_csv: {paths.corrections_csv}",
                f"camera_callbacks: {state.camera_callbacks}",
                f"pose_callbacks: {state.pose_callbacks}",
                f"corrections: {state.corrections}",
                f"failed_corrections: {state.failed_corrections}",
                f"trajectory_points: {trajectory_points}",
                f"sdk_error: {state.sdk_error or ''}",
                "",
            ]
        )
    paths.summary_txt.write_text(summary, encoding="utf-8")
    print(summary)
    return summary


def configure_opencv_threads(num_threads: int) -> None:
    try:
        import cv2
    except Exception:
        return
    cv2.setNumThreads(max(1, int(num_threads)))
    if hasattr(cv2, "ocl"):
        cv2.ocl.setUseOpenCL(False)


def check_required_usb_device(device_spec: str, lsusb_output: str | None = None) -> str | None:
    expected = device_spec.strip().lower()
    if not expected:
        return None
    if lsusb_output is None:
        try:
            result = subprocess.run(
                ["lsusb"],
                check=False,
                capture_output=True,
                text=True,
                timeout=5,
            )
        except FileNotFoundError:
            return "lsusb not found; cannot verify required USB device before SDK init"
        except subprocess.TimeoutExpired:
            return "lsusb timed out; cannot verify required USB device before SDK init"
        lsusb_output = result.stdout
    if expected in lsusb_output.lower():
        return None
    return (
        f"Required USB device {device_spec} not found in lsusb output. "
        "Check the camera cable/power/USB mode, or pass --require-usb-device '' to skip this precheck."
    )


def wait_for_sdk_startup(state: LiveState, timeout_s: float) -> tuple[bool, str | None]:
    deadline = time.monotonic() + max(0.1, float(timeout_s))
    while time.monotonic() < deadline:
        with state.lock:
            if state.sdk_error:
                return False, state.sdk_error
            if state.sdk_started:
                return True, None
            if not state.running:
                return False, "SDK bridge closed before startup completed"
        time.sleep(0.02)
    return False, f"SDK startup timed out after {timeout_s:.1f}s"


def bridge_reader(sock: socket.socket, state: LiveState) -> None:
    while state.is_running():
        try:
            message = recv_bridge_message(sock)
        except Exception as exc:
            if state.is_running():
                print(f"SDK bridge closed: {exc}", file=sys.stderr)
                state.set_status("SDK_BRIDGE_CLOSED")
                state.stop()
            return
        if not isinstance(message, tuple) or not message:
            continue
        kind = message[0]
        if kind == "frame":
            _kind, timestamp, left, right = message
            state.set_frame(LiveFrame(timestamp=float(timestamp), left=left, right=right, received_wall=time.monotonic()))
        elif kind == "pose":
            _kind, timestamp, payload = message
            state.set_pose(pose_payload_to_sample(np.asarray(payload, dtype=np.float32), float(timestamp)))
        elif kind == "event":
            with state.lock:
                state.last_event = int(message[1])
        elif kind == "sdk_started":
            state.mark_sdk_started()
        elif kind == "producer_error":
            error = str(message[1])
            print(f"SDK producer error: {error}", file=sys.stderr)
            state.set_sdk_error(error)
        elif kind == "producer_started":
            state.set_status("WAITING_FOR_SDK")


def start_sdk_producer(args: argparse.Namespace, socket_path: Path) -> tuple[subprocess.Popen, socket.socket]:
    try:
        socket_path.unlink()
    except FileNotFoundError:
        pass
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(str(socket_path))
    server.listen(1)
    server.settimeout(12.0)
    env = os.environ.copy()
    env["A1088_LIVE_PREVIEW_NO_REEXEC"] = "1"
    command = [
        str(args.sdk_python),
        str(Path(__file__).resolve()),
        "--sdk-producer",
        "--bridge-socket",
        str(socket_path),
        "--sdk-config",
        str(args.sdk_config),
        "--sdk-database",
        str(args.sdk_database),
    ]
    process = subprocess.Popen(command, cwd=str(PROJECT_ROOT), env=env)
    try:
        conn, _addr = server.accept()
    finally:
        server.close()
        try:
            socket_path.unlink()
        except FileNotFoundError:
            pass
    conn.settimeout(None)
    return process, conn


def run_sdk_producer(args: argparse.Namespace) -> int:
    ensure_sdk_library_path()
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.connect(str(args.bridge_socket))
    send_bridge_message(sock, ("producer_started",))
    lib = load_sdk()
    try:
        start_sdk(lib, args.sdk_config, args.sdk_database)
        send_bridge_message(sock, ("sdk_started",))
        last_frame_callbacks = -1
        last_pose_callbacks = -1
        while STATE.is_running():
            frame, latest_pose, _pose_samples, _status = STATE.snapshot()
            camera_callbacks, pose_callbacks, _corrections, _failed, last_event = STATE.stats()
            if frame is not None and camera_callbacks > last_frame_callbacks:
                send_bridge_message(sock, ("frame", frame.timestamp, frame.left, frame.right))
                last_frame_callbacks = camera_callbacks
            if latest_pose is not None and pose_callbacks > last_pose_callbacks:
                send_bridge_message(sock, ("pose", latest_pose.timestamp, latest_pose.transform.reshape(16, order="F")))
                last_pose_callbacks = pose_callbacks
            if last_event is not None:
                send_bridge_message(sock, ("event", last_event))
                with STATE.lock:
                    STATE.last_event = None
            time.sleep(0.002)
    except BrokenPipeError:
        return 0
    except Exception as exc:
        try:
            send_bridge_message(sock, ("producer_error", str(exc)))
        except Exception:
            pass
        return 1
    finally:
        STATE.stop()
        try:
            lib.carina_a1088_pause()
            lib.carina_a1088_stop()
        except Exception:
            pass
        try:
            lib.carina_a1088_release()
        except Exception:
            pass
        sock.close()
    return 0


def parse_sdk_calibration(lib: ctypes.CDLL, fallback_path: Path) -> dict[str, replay.FovCameraCalibration]:
    if hasattr(lib, "carina_a1088_get_cam_param"):
        lib.carina_a1088_get_cam_param.restype = ctypes.c_char_p
        raw = lib.carina_a1088_get_cam_param()
        if raw:
            try:
                return replay.parse_a1088_fov_calibration(raw.decode("utf-8", errors="replace"))
            except Exception as exc:
                print(f"SDK calibration parse failed, using file fallback: {exc}", file=sys.stderr)
    return replay.parse_a1088_fov_calibration(fallback_path.read_text())


def parse_cam0_from_imu(lib: ctypes.CDLL, fallback_path: Path) -> np.ndarray:
    if hasattr(lib, "carina_a1088_get_cam_param"):
        lib.carina_a1088_get_cam_param.restype = ctypes.c_char_p
        raw = lib.carina_a1088_get_cam_param()
        if raw:
            text = raw.decode("utf-8", errors="replace")
            try:
                return replay.parse_camera_transform_yaml(text, "cam0", "T_cam_imu")
            except Exception:
                pass
    return replay.parse_camera_transform_yaml(fallback_path.read_text(), "cam0", "T_cam_imu")


@PoseCb
def pose_cb(pose: ctypes.POINTER(ctypes.c_float), ts: float, _user: ctypes.c_void_p) -> None:
    try:
        payload = np.ctypeslib.as_array(pose, shape=(32,)).copy()
        STATE.set_pose(pose_payload_to_sample(payload, ts))
    except Exception as exc:
        print(f"pose callback failed: {exc}", file=sys.stderr)


@VsyncCb
def vsync_cb(_ts: float, _user: ctypes.c_void_p) -> None:
    return


@ImuCb
def imu_cb(_imu: ctypes.POINTER(ctypes.c_float), _ts: float, _user: ctypes.c_void_p) -> None:
    return


@PointsCb
def points_cb(_points: ctypes.c_void_p, _ts: float, _user: ctypes.c_void_p) -> None:
    return


@EventCb
def event_cb(event: int, _user: ctypes.c_void_p) -> None:
    with STATE.lock:
        STATE.last_event = int(event)


@CameraCb
def camera_cb(
    img0: ctypes.c_void_p,
    img1: ctypes.c_void_p,
    _img2: ctypes.c_void_p,
    _img3: ctypes.c_void_p,
    ts: float,
    width: int,
    height: int,
    _user: ctypes.c_void_p,
) -> None:
    if width <= 0 or height <= 0:
        return
    size = int(width) * int(height)
    left = None
    right = None
    if img0:
        left = np.frombuffer(ctypes.string_at(img0, size), dtype=np.uint8).reshape((height, width)).copy()
    if img1:
        right = np.frombuffer(ctypes.string_at(img1, size), dtype=np.uint8).reshape((height, width)).copy()
    STATE.set_frame(LiveFrame(timestamp=float(ts), left=left, right=right, received_wall=time.monotonic()))


def load_sdk() -> ctypes.CDLL:
    mode = getattr(os, "RTLD_LAZY", 1) | getattr(os, "RTLD_GLOBAL", ctypes.RTLD_GLOBAL)
    lib = ctypes.CDLL(str(LIB), mode=mode)
    lib.carina_a1088_init.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int]
    lib.carina_a1088_init.restype = ctypes.c_int
    lib.carina_a1088_start.argtypes = [PoseCb, VsyncCb, ImuCb, CameraCb, PointsCb, EventCb, ctypes.c_void_p]
    lib.carina_a1088_start.restype = ctypes.c_int
    lib.carina_a1088_resume.restype = ctypes.c_int
    lib.carina_a1088_pause.restype = ctypes.c_int
    lib.carina_a1088_stop.restype = ctypes.c_int
    lib.carina_a1088_release.restype = ctypes.c_int
    return lib


def start_sdk(lib: ctypes.CDLL, config: Path, database: Path) -> None:
    ret = lib.carina_a1088_init(config.read_bytes(), os.fsencode(database), -1, -1, -1)
    if ret != 0:
        raise RuntimeError(f"carina_a1088_init failed: {ret}")
    ret = lib.carina_a1088_start(pose_cb, vsync_cb, imu_cb, camera_cb, points_cb, event_cb, None)
    if ret != 0:
        lib.carina_a1088_release()
        raise RuntimeError(f"carina_a1088_start failed: {ret}")
    ret = lib.carina_a1088_resume()
    if ret != 0:
        print(f"carina_a1088_resume returned {ret}", file=sys.stderr)


def localization_worker(
    state: LiveState,
    alignment: LiveMapAlignment,
    runtime: RuntimeLocalization,
    undistorter: UndistortCache,
    cam_from_imu: np.ndarray,
    args: argparse.Namespace,
    paths: OutputPaths,
) -> None:
    fields = [
        "timestamp",
        "status",
        "accepted",
        "left_inliers",
        "left_rmse_px",
        "right_checked_points",
        "right_rmse_px",
        "stereo_joint_refined",
        "map_units_per_meter",
        "visible_tag_ids",
        "left_tag_corners",
        "right_tag_corners",
        "pnp_x",
        "pnp_y",
        "pnp_z",
        "map_from_vio_x",
        "map_from_vio_y",
        "map_from_vio_z",
        "map_from_vio_rot_deg",
        "map_from_vio_delta_m",
        "map_from_vio_delta_rot_deg",
        "frame_age_s",
        "pose_dt_s",
        "undistort_s",
        "localize_s",
        "total_s",
    ]
    last_attempt_wall = -1.0
    last_frame_timestamp = -1.0
    while state.is_running():
        frame, _latest_pose, pose_samples, _status = state.snapshot()
        now = time.monotonic()
        if (
            frame is None
            or frame.left is None
            or frame.right is None
            or frame.timestamp <= last_frame_timestamp
            or now - last_attempt_wall < args.relocalize_interval_s
        ):
            time.sleep(0.02)
            continue
        last_attempt_wall = now
        last_frame_timestamp = frame.timestamp
        try:
            attempt_started = time.monotonic()
            frame_age_s = attempt_started - frame.received_wall if frame.received_wall > 0.0 else math.nan
            left = undistorter.undistort("left", frame.left)
            right = undistorter.undistort("right", frame.right)
            undistorted_at = time.monotonic()
            result: replay.StereoLocalizationResult | None
            if runtime.name == "apriltag":
                result, quality = runtime.localizer.localize(
                    frame.timestamp,
                    left,
                    right,
                    min_left_corners=args.min_tag_left_corners,
                    min_right_corners=args.min_tag_right_corners,
                    max_left_rmse_px=args.max_tag_left_rmse_px,
                    max_right_rmse_px=args.max_tag_right_rmse_px,
                    ransac_reproj_px=args.tag_ransac_reproj_px,
                )
            else:
                result, quality = stage3.localize_stereo_pair(
                    runtime.localizer,
                    frame.timestamp,
                    left,
                    right,
                    min_inliers=args.min_inliers,
                    max_left_rmse_px=args.max_left_rmse_px,
                    min_right_points=args.min_right_points,
                    max_right_rmse_px=args.max_right_rmse_px,
                    max_right_match_distance_px=args.max_right_match_distance_px,
                    ratio=args.ratio,
                )
            localized_at = time.monotonic()
            nearest_pose = replay.nearest_pose_sample(pose_samples, frame.timestamp)
            pose_dt_s = math.nan if nearest_pose is None else nearest_pose.timestamp - frame.timestamp
            accepted = quality.stereo_ok or (args.allow_left_only_correction and quality.left_ok)
            diag: AlignmentDiagnostics | None = None
            if accepted and result is not None and nearest_pose is not None:
                left_cam_pose = stage3.pose_to_left_camera(nearest_pose, cam_from_imu)
                previous_map_from_vio = alignment.matrix()
                map_from_vio = replay.map_from_vio_transform(
                    result,
                    left_cam_pose,
                    vio_translation_scale=runtime.map_units_per_meter,
                )
                diag = alignment_diagnostics(map_from_vio, previous_map_from_vio)
                alignment.update(map_from_vio)
                state.set_status(quality.label)
                with state.lock:
                    state.corrections += 1
            else:
                state.set_status(quality.label)
                with state.lock:
                    state.failed_corrections += 1
            append_csv_row(
                paths.corrections_csv,
                fields,
                {
                    "timestamp": f"{frame.timestamp:.6f}",
                    "status": quality.label,
                    "accepted": int(bool(accepted and result is not None and nearest_pose is not None)),
                    "left_inliers": "" if result is None else result.left_inliers,
                    "left_rmse_px": "" if result is None else f"{result.left_rmse_px:.6f}",
                    "right_checked_points": "" if result is None else result.right_checked_points,
                    "right_rmse_px": "" if result is None or result.right_rmse_px is None else f"{result.right_rmse_px:.6f}",
                    "stereo_joint_refined": "" if result is None else int(result.stereo_joint_refined),
                    "map_units_per_meter": f"{runtime.map_units_per_meter:.9f}",
                    "visible_tag_ids": ",".join(str(tag_id) for tag_id in getattr(quality, "tag_ids", ())),
                    "left_tag_corners": getattr(quality, "left_corners", ""),
                    "right_tag_corners": getattr(quality, "right_corners", ""),
                    "pnp_x": "" if result is None else f"{result.center[0]:.9f}",
                    "pnp_y": "" if result is None else f"{result.center[1]:.9f}",
                    "pnp_z": "" if result is None else f"{result.center[2]:.9f}",
                    "map_from_vio_x": "" if diag is None else f"{diag.translation[0]:.9f}",
                    "map_from_vio_y": "" if diag is None else f"{diag.translation[1]:.9f}",
                    "map_from_vio_z": "" if diag is None else f"{diag.translation[2]:.9f}",
                    "map_from_vio_rot_deg": "" if diag is None else f"{diag.rotation_deg:.6f}",
                    "map_from_vio_delta_m": "" if diag is None else format_float_or_empty(diag.delta_translation_m),
                    "map_from_vio_delta_rot_deg": "" if diag is None else format_float_or_empty(diag.delta_rotation_deg),
                    "frame_age_s": "" if math.isnan(frame_age_s) else f"{frame_age_s:.6f}",
                    "pose_dt_s": "" if math.isnan(pose_dt_s) else f"{pose_dt_s:.6f}",
                    "undistort_s": f"{undistorted_at - attempt_started:.6f}",
                    "localize_s": f"{localized_at - undistorted_at:.6f}",
                    "total_s": f"{time.monotonic() - attempt_started:.6f}",
                },
            )
            print(
                f"{frame.timestamp:.3f} {quality.label} "
                f"accepted={int(bool(accepted and result is not None and nearest_pose is not None))} "
                f"tags={','.join(str(tag_id) for tag_id in getattr(quality, 'tag_ids', ()))} "
                f"left={stage3.format_left_status(result)} right={stage3.format_right_status(result)} "
                f"age={frame_age_s:.2f}s undist={undistorted_at - attempt_started:.2f}s "
                f"loc={localized_at - undistorted_at:.2f}s total={time.monotonic() - attempt_started:.2f}s "
                f"align_jump={'' if diag is None else format_float_or_empty(diag.delta_translation_m)}m/"
                f"{'' if diag is None else format_float_or_empty(diag.delta_rotation_deg)}deg"
            )
        except Exception as exc:
            state.set_status("RELOCALIZE_ERROR")
            with state.lock:
                state.failed_corrections += 1
            print(f"relocalization failed at {frame.timestamp:.3f}: {exc}", file=sys.stderr)


def make_output_dir(args: argparse.Namespace) -> Path:
    if args.output_dir is not None:
        return args.output_dir
    return DEFAULT_OUTPUT / f"a1088_live_preview_{datetime.now().strftime('%Y%m%d_%H%M%S')}"


def parse_pinhole_camera_from_yaml(calibration_text: str, camera_key: str) -> np.ndarray:
    data = yaml.safe_load("\n".join(line for line in calibration_text.splitlines() if not line.startswith("%YAML"))) or {}
    fx, fy, cx, cy = [float(value) for value in data[camera_key]["intrinsics"]]
    return np.asarray([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def build_runtime_localization(args: argparse.Namespace) -> RuntimeLocalization:
    if args.localizer == "apriltag":
        tag_map = tagloc.load_apriltag_map(args.apriltag_map)
        calibration_text = args.raw_calibration.read_text(encoding="utf-8")
        left_camera_matrix = parse_pinhole_camera_from_yaml(calibration_text, "cam0")
        right_camera_matrix = parse_pinhole_camera_from_yaml(calibration_text, "cam1")
        right_from_left = replay.parse_transform_yaml(calibration_text, key="T_cn_cnm1")
        right_from_left = right_from_left.copy()
        right_from_left[:3, 3] *= tag_map.map_units_per_meter
        localizer = tagloc.StereoAprilTagLocalizer(
            tag_map,
            left_camera_matrix=left_camera_matrix,
            right_camera_matrix=right_camera_matrix,
            right_from_left=right_from_left,
        )
        print(
            f"loading AprilTag map: {args.apriltag_map} "
            f"tags={len(tag_map.tags)} scale={tag_map.map_units_per_meter:.6f} map_units_per_meter"
        )
        return RuntimeLocalization(
            name="apriltag",
            map_units_per_meter=tag_map.map_units_per_meter,
            localizer=localizer,
        )

    print("loading COLMAP sparse descriptor map")
    stage3_map = stage3.load_stage3_map(args.stage2_dir)
    return RuntimeLocalization(
        name="sift",
        map_units_per_meter=stage3_map.map_units_per_meter,
        localizer=stage3_map,
    )


def run_live(args: argparse.Namespace) -> int:
    ensure_sdk_library_path()
    configure_opencv_threads(args.opencv_threads)
    usb_error = check_required_usb_device(args.require_usb_device)
    if usb_error is not None:
        print(usb_error, file=sys.stderr)
        return 2
    output_dir = make_output_dir(args)
    output_dir.mkdir(parents=True, exist_ok=True)
    paths = default_output_paths(output_dir)
    trajectory_fields = ["timestamp", "x", "y", "z", "status"]
    correction_fields = [
        "timestamp",
        "status",
        "accepted",
        "left_inliers",
        "left_rmse_px",
        "right_checked_points",
        "right_rmse_px",
        "stereo_joint_refined",
        "map_units_per_meter",
        "visible_tag_ids",
        "left_tag_corners",
        "right_tag_corners",
        "pnp_x",
        "pnp_y",
        "pnp_z",
        "map_from_vio_x",
        "map_from_vio_y",
        "map_from_vio_z",
        "map_from_vio_rot_deg",
        "map_from_vio_delta_m",
        "map_from_vio_delta_rot_deg",
        "frame_age_s",
        "pose_dt_s",
        "undistort_s",
        "localize_s",
        "total_s",
    ]
    write_csv_header(paths.trajectory_csv, trajectory_fields)
    write_csv_header(paths.corrections_csv, correction_fields)

    bridge_socket = Path("/tmp") / f"a1088_live_preview_{os.getpid()}.sock"
    producer_process, bridge_sock = start_sdk_producer(args, bridge_socket)
    reader = threading.Thread(target=bridge_reader, args=(bridge_sock, STATE), daemon=True)
    reader.start()
    sdk_ready, sdk_startup_error = wait_for_sdk_startup(STATE, args.sdk_startup_timeout_s)
    if not sdk_ready:
        if sdk_startup_error:
            with STATE.lock:
                if STATE.sdk_error is None:
                    STATE.sdk_error = sdk_startup_error
        STATE.stop()
        reader.join(timeout=2.0)
        bridge_sock.close()
        if producer_process.poll() is None:
            producer_process.terminate()
            try:
                producer_process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                producer_process.kill()
        write_run_summary(STATE, args, output_dir, paths, trajectory_points=0)
        return 2

    runtime = build_runtime_localization(args)
    live_calibration = replay.parse_a1088_fov_calibration(args.raw_calibration.read_text())
    undistorter = UndistortCache(live_calibration)
    cam_from_imu = replay.parse_camera_transform_yaml(args.raw_calibration.read_text(), "cam0", "T_cam_imu")

    headless = args.headless or not os.environ.get("DISPLAY")
    preview = stage3.CameraPreview(enabled=not headless)
    viewer = stage3.Open3DViewer(
        args.dense_ply,
        headless=headless,
        downsample_voxel=args.downsample_voxel,
        forward_axis=args.viewer_forward_axis,
    )
    alignment = LiveMapAlignment(vio_translation_scale=runtime.map_units_per_meter)
    trajectory: list[np.ndarray] = []
    latest_map_pose: np.ndarray | None = None
    last_preview_timestamp = -1.0
    last_trajectory_timestamp = -1.0
    last_preview_callbacks = -1
    last_status_log_wall = -1.0
    worker = threading.Thread(
        target=localization_worker,
        args=(STATE, alignment, runtime, undistorter, cam_from_imu, args, paths),
        daemon=True,
    )
    worker.start()

    def handle_stop(_signum: int, _frame: object) -> None:
        STATE.stop()

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)
    start_wall = time.monotonic()
    try:
        while STATE.is_running():
            if args.duration_seconds > 0 and time.monotonic() - start_wall >= args.duration_seconds:
                break
            frame, latest_pose, _pose_samples, status = STATE.snapshot()
            camera_callbacks, pose_callbacks, corrections, failed_corrections, last_event = STATE.stats()
            if frame is not None and frame.left is not None and frame.right is not None and (
                frame.timestamp > last_preview_timestamp or camera_callbacks > last_preview_callbacks
            ):
                left_preview = frame.left
                right_preview = frame.right
                if args.preview_undistorted:
                    left_preview = undistorter.undistort("left", frame.left)
                    right_preview = undistorter.undistort("right", frame.right)
                last_preview_timestamp = frame.timestamp
                last_preview_callbacks = camera_callbacks
                if not preview.update(left_preview, right_preview, frame.timestamp, status):
                    break
            elif camera_callbacks == 0:
                message = f"WAITING_FOR_IMAGE cam_cb=0 pose_cb={pose_callbacks} event={last_event}"
                if not preview.show_message(message):
                    break
            elif not preview.poll():
                break

            if latest_pose is not None and latest_pose.timestamp - last_trajectory_timestamp >= args.trajectory_period_s:
                left_cam_pose = stage3.pose_to_left_camera(latest_pose, cam_from_imu)
                map_pose = alignment.transform_pose(left_cam_pose.transform)
                if map_pose is not None:
                    point = map_pose[:3, 3].copy()
                    latest_map_pose = map_pose
                    trajectory.append(point)
                    append_csv_row(
                        paths.trajectory_csv,
                        trajectory_fields,
                        {
                            "timestamp": f"{left_cam_pose.timestamp:.6f}",
                            "x": f"{point[0]:.9f}",
                            "y": f"{point[1]:.9f}",
                            "z": f"{point[2]:.9f}",
                            "status": status,
                        },
                    )
                    last_trajectory_timestamp = latest_pose.timestamp

            if not viewer.update(trajectory, current_map_pose=latest_map_pose):
                break
            now_wall = time.monotonic()
            if now_wall - last_status_log_wall >= args.status_log_interval_s:
                print(
                    "status "
                    f"cam_cb={camera_callbacks} pose_cb={pose_callbacks} "
                    f"corrections={corrections} failed={failed_corrections} "
                    f"status={status} event={last_event}"
                )
                last_status_log_wall = now_wall
            time.sleep(args.poll_s)
    finally:
        STATE.stop()
        worker.join(timeout=2.0)
        reader.join(timeout=2.0)
        preview.close()
        viewer.close()
        bridge_sock.close()
        if producer_process.poll() is None:
            producer_process.terminate()
            try:
                producer_process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                producer_process.kill()
        write_run_summary(STATE, args, output_dir, paths, trajectory_points=len(trajectory))
    return 2 if STATE.sdk_error else 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="A1088 direct live stereo preview + COLMAP map relocalization + corrected VIO red trajectory."
    )
    parser.add_argument("--stage2-dir", type=Path, default=DEFAULT_STAGE2)
    parser.add_argument("--localizer", choices=["apriltag", "sift"], default="apriltag")
    parser.add_argument("--apriltag-map", type=Path, default=DEFAULT_APRILTAG_MAP)
    parser.add_argument("--dense-ply", type=Path, default=DEFAULT_DENSE_PLY)
    parser.add_argument("--raw-calibration", type=Path, default=SOURCE_RAW_CALIBRATION)
    parser.add_argument("--sdk-config", type=Path, default=CONFIG)
    parser.add_argument("--sdk-database", type=Path, default=SDK_DATABASE)
    parser.add_argument("--sdk-python", type=Path, default=Path("/usr/bin/python3"))
    parser.add_argument("--require-usb-device", default=DEFAULT_REQUIRED_USB_DEVICE)
    parser.add_argument("--sdk-producer", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--bridge-socket", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--duration-seconds", type=float, default=0.0, help="0 means run until q/Ctrl-C.")
    parser.add_argument("--poll-s", type=float, default=0.005)
    parser.add_argument("--trajectory-period-s", type=float, default=0.03)
    parser.add_argument("--relocalize-interval-s", type=float, default=1.0)
    parser.add_argument("--min-inliers", type=int, default=30)
    parser.add_argument("--max-left-rmse-px", type=float, default=3.0)
    parser.add_argument("--min-right-points", type=int, default=8)
    parser.add_argument("--max-right-rmse-px", type=float, default=12.0)
    parser.add_argument("--max-right-match-distance-px", type=float, default=12.0)
    parser.add_argument("--ratio", type=float, default=0.78)
    parser.add_argument("--min-tag-left-corners", type=int, default=8)
    parser.add_argument("--min-tag-right-corners", type=int, default=4)
    parser.add_argument("--max-tag-left-rmse-px", type=float, default=5.0)
    parser.add_argument("--max-tag-right-rmse-px", type=float, default=8.0)
    parser.add_argument("--tag-ransac-reproj-px", type=float, default=6.0)
    parser.add_argument("--allow-left-only-correction", action="store_true")
    parser.add_argument("--preview-undistorted", action="store_true")
    parser.add_argument("--opencv-threads", type=int, default=1)
    parser.add_argument("--status-log-interval-s", type=float, default=2.0)
    parser.add_argument("--sdk-startup-timeout-s", type=float, default=8.0)
    parser.add_argument("--downsample-voxel", type=float, default=0.03)
    parser.add_argument("--viewer-forward-axis", choices=sorted(stage3.VIEWER_FORWARD_AXES), default=stage3.DEFAULT_VIEWER_FORWARD_AXIS)
    parser.add_argument("--headless", action="store_true")
    return parser.parse_args()


def main() -> int:
    if "--sdk-producer" not in sys.argv:
        maybe_reexec_with_runtime()
    args = parse_args()
    if args.sdk_producer:
        return run_sdk_producer(args)
    return run_live(args)


if __name__ == "__main__":
    raise SystemExit(main())
