#!/usr/bin/python3
import ctypes
import os
import signal
import sys
import threading
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT / "carina_SDK_2.5.13/Ubuntu20.04/x86_64"
LIB = SDK / "lib/libcarina_vio.so"
CONFIG = SDK / "custom_config.yaml"
DATABASE = SDK / "database.bin"

os.environ["LD_LIBRARY_PATH"] = ":".join(
    [
        str(SDK / "lib"),
        "/home/linux-2004/ORB-SLAM2/deps/pangolin-compat",
        "/home/linux-2004/ORB-SLAM2/deps/Pangolin-build",
        os.environ.get("LD_LIBRARY_PATH", ""),
    ]
)

if os.environ.get("A1088_PREVIEW_ENV_READY") != "1":
    env = os.environ.copy()
    env["A1088_PREVIEW_ENV_READY"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], env)

import cv2
import numpy as np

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

latest_left = None
latest_right = None
lock = threading.Lock()
running = True


@PoseCb
def pose_cb(_pose, _ts, _user):
    pass


@VsyncCb
def vsync_cb(_ts, _user):
    pass


@ImuCb
def imu_cb(_imu, _ts, _user):
    pass


@PointsCb
def points_cb(_points, _ts, _user):
    pass


@EventCb
def event_cb(_event, _user):
    pass


@CameraCb
def camera_cb(img0, img1, _img2, _img3, _ts, width, height, _user):
    global latest_left, latest_right
    if width <= 0 or height <= 0:
        return

    size = width * height
    left = None
    right = None
    if img0:
        left = np.frombuffer(ctypes.string_at(img0, size), dtype=np.uint8).reshape((height, width)).copy()
    if img1:
        right = np.frombuffer(ctypes.string_at(img1, size), dtype=np.uint8).reshape((height, width)).copy()

    with lock:
        latest_left = left
        latest_right = right


def stop(_signum=None, _frame=None):
    global running
    running = False


def main():
    global running
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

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

    ret = lib.carina_a1088_init(CONFIG.read_bytes(), os.fsencode(DATABASE), -1, -1, -1)
    if ret != 0:
        print(f"carina_a1088_init failed: {ret}", file=sys.stderr)
        return ret

    ret = lib.carina_a1088_start(pose_cb, vsync_cb, imu_cb, camera_cb, points_cb, event_cb, None)
    if ret != 0:
        print(f"carina_a1088_start failed: {ret}", file=sys.stderr)
        lib.carina_a1088_release()
        return ret

    lib.carina_a1088_resume()
    cv2.namedWindow("left", cv2.WINDOW_NORMAL)
    cv2.namedWindow("right", cv2.WINDOW_NORMAL)

    try:
        while running:
            with lock:
                left = None if latest_left is None else latest_left.copy()
                right = None if latest_right is None else latest_right.copy()

            if left is not None:
                cv2.imshow("left", left)
            if right is not None:
                cv2.imshow("right", right)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            time.sleep(0.001)
    finally:
        running = False
        lib.carina_a1088_pause()
        lib.carina_a1088_stop()
        lib.carina_a1088_release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
