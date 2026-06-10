# A1088 房间建图第一阶段 Implementation Plan

> **当前状态:** 本计划是后续离线建图扩展计划。当前主目标已经收窄为
> **只采集保存**，请优先执行
> [A1088 Capture-Only Implementation Plan](./2026-06-03-a1088-capture-only.md)
> 和 [A1088 房间只采集运行手册](../../runbooks/a1088-capture-only.md)。

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 建立一条可检查、可复现的后续建图保守路线：从 A1088 采集数据集中筛选主左目关键帧进入 COLMAP，用 AprilTag tag36h11 的 0.45 m 外侧黑边边长恢复米制尺度，并为第二阶段双目/VIO 定尺度路线保留清晰升级边界。

**Architecture:** C++ 采集程序只负责 A1088 SDK callback 快速复制、线程安全队列、后台写盘和实时健康输出；Python 工具链负责采集数据集校验、关键帧筛选、COLMAP 工作区派生、COLMAP 命令生成、text model/PLY 缩放、AprilTag 检测和三角化尺度报告。这个第一阶段是保守路线：COLMAP 只吃主左目图像，因此本质是单目重建，AprilTag 用于补回米制尺度。第一阶段不把 A1088 跟踪参考位姿写入 COLMAP 外参，不把 SDK ORB/LK descriptor 写入 COLMAP database；双目内外参和 VIO pose 作为第二阶段升级输入。

**Tech Stack:** C++17, CMake, Carina SDK `carina_SDK_2.5.13/Ubuntu20.04/x86_64`, Python 3.8+, pytest, numpy, PyYAML, Pillow, pupil-apriltags, COLMAP CLI。

---

## 执行边界

当前目录不是 git 仓库，执行时跳过 commit 步骤；如果后续把本项目放入 git 工作区，按每个 task 的文件范围提交即可。本计划先实现小数据闭环，再接完整房间扫描。

本计划不是当前主流程。当前主流程仍然是只采集保存；只有当采集数据集通过 smoke test、小采集和 validator 检查后，才执行本后续建图计划。

## 反馈修订后的建图判断

反馈里的核心判断纳入本计划：

- AprilTag 不是建出点云的必需品。COLMAP 可以只靠图像做稀疏/稠密重建。
- 在本第一阶段里，AprilTag 的主要价值是解决 **主左目单目 COLMAP 尺度不确定** 的问题。
- 更准确地说，tag 是尺度锚点、坐标锚点和质量校验点，不是让 COLMAP “看懂房间”的必要输入。
- 这条第一阶段路线是保守路线，优点是绕开 A1088 坐标系、COLMAP world-to-camera、body 到 camera 外参、双目 rig 和时间同步等复杂问题。
- 如果后续能稳定拿到左图、右图、左右相机内参、双目外参、VIO pose 和可靠时间戳，则应升级为第二阶段路线：双目内外参提供米制尺度，VIO pose 做轨迹先验、关键帧筛选或点云融合，AprilTag 降级为外部质量校验和房间坐标锚点。

因此，本计划保留第一阶段左目 COLMAP + tag 尺度校准，但不把 tag 描述成建图必需品；同时明确第二阶段应该充分利用 A1088 的双目和 VIO 能力。

检查点：

- Checkpoint A：Python 离线工具链测试通过。
- Checkpoint B：C++ 合成采集可生成并校验采集数据集。
- Checkpoint C：A1088 真机 smoke/capture 命令已准备好，等待现场连接设备运行。
- Checkpoint D：AprilTag synthetic 尺度估计和 COLMAP model/PLY 缩放测试通过。

## 本次执行状态，2026-06-03

本次按计划检查并加固了程序代码。由于项目里已经存在一版 Python/C++ 实现，本次没有把下方从零开发时的 “Expected: FAIL” 步骤重新伪造为失败；本次采用 **现有实现审计 + 新增失败测试 + 修复 + 总体验证** 的方式推进。

已完成并验证：

- Task 1 的 Python 采集数据集 writer、schema、health、validator 已存在。本次新增 validator 硬检查：完整采集必须同时包含左右目；`frames.csv` 宽高必须匹配实际 PGM；pose/IMU CSV 行宽必须正确；`write_health.csv` 不能出现非零 `dropped_items` 或 `write_failures`；`features/orb_lk.jsonl` 必须是合法 JSONL。
- Task 2 的关键帧筛选、COLMAP 工作区派生、COLMAP 命令生成、text model/PLY 缩放已存在，并由 `tests/test_keyframes_colmap.py` 覆盖。
- Task 3 的 AprilTag synthetic 尺度估计、尺度报告、CLI 入口已存在，并由 `tests/test_tag_scale.py` 覆盖。
- Task 4 的 C++ A1088 采集工具、合成采集、runtime `dlopen` SDK 入口、后台写盘和 smoke test 程序已存在；本次 CMake 构建和合成采集 validator 已通过。
- Task 5 的本地总体验证命令已通过。

本次验证命令：

```bash
set -e
python3 -m pytest -v
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
rm -rf /tmp/a1088_synthetic_capture
build/a1088_capture/a1088_capture/a1088_capture --synthetic --output /tmp/a1088_synthetic_capture
python3 -m a1088_room_mapping.cli validate /tmp/a1088_synthetic_capture
```

本次结果：14 个 Python 测试通过，C++ 构建通过，合成采集 validator 输出 `PASS`。

仍需现场验证：

- A1088 真机 smoke test。
- A1088 真机 30 秒小采集。
- 基于真机采集数据集派生 COLMAP workspace。
- 在真实房间图像上运行 AprilTag 检测、尺度报告和 scale application。

## 文件结构

```text
pyproject.toml
requirements-dev.txt
a1088_room_mapping/
  __init__.py
  cli.py
  dataset/
    __init__.py
    schema.py
    writer.py
    health.py
    validator.py
  image/
    __init__.py
    pgm.py
    quality.py
    keyframes.py
  colmap_tools/
    __init__.py
    commands.py
    workspace.py
    model.py
    scale_model.py
  geometry/
    __init__.py
    triangulation.py
  tags/
    __init__.py
    observations.py
    detector.py
    scale.py
    report.py
cpp/
  CMakeLists.txt
  a1088_capture/
    CMakeLists.txt
    include/a1088_capture/callback_state.hpp
    include/a1088_capture/blocking_queue.hpp
    include/a1088_capture/dataset_writer.hpp
    include/a1088_capture/capture_options.hpp
    src/callback_state.cpp
    src/dataset_writer.cpp
    src/a1088_smoke_test.cpp
    src/a1088_capture.cpp
tests/
  test_cli.py
  test_dataset.py
  test_keyframes_colmap.py
  test_tag_scale.py
docs/runbooks/
  a1088-first-phase.md
```

## Task 1: Python 工具链基础、采集数据集 schema、writer、health、validator

**Files:**
- Create: `pyproject.toml`
- Create: `requirements-dev.txt`
- Create: `a1088_room_mapping/__init__.py`
- Create: `a1088_room_mapping/cli.py`
- Create: `a1088_room_mapping/dataset/__init__.py`
- Create: `a1088_room_mapping/dataset/schema.py`
- Create: `a1088_room_mapping/dataset/writer.py`
- Create: `a1088_room_mapping/dataset/health.py`
- Create: `a1088_room_mapping/dataset/validator.py`
- Create: `a1088_room_mapping/image/__init__.py`
- Create: `a1088_room_mapping/image/pgm.py`
- Test: `tests/test_cli.py`
- Test: `tests/test_dataset.py`

- [ ] **Step 1: 写失败测试**

```python
# tests/test_cli.py
from a1088_room_mapping.cli import build_parser


def test_cli_has_first_phase_subcommands():
    parser = build_parser()
    action = next(item for item in parser._actions if getattr(item, "choices", None))
    assert set(action.choices) == {
        "validate",
        "select-keyframes",
        "make-colmap-workspace",
        "colmap-commands",
        "estimate-scale",
        "apply-scale",
    }
```

```python
# tests/test_dataset.py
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


def test_health_marks_abort_for_queue_or_disk_failure():
    health = CaptureHealth(max_queue_depth=2, min_disk_free_bytes=1024)
    health.record_frame("left", 1.0, queue_depth=3, disk_free_bytes=2048)
    health.record_write_failure("disk write failed")
    snapshot = health.snapshot()
    assert snapshot["queue_overflows"] == 1
    assert snapshot["write_failures"] == 1
    assert snapshot["should_abort"] is True
```

- [ ] **Step 2: 运行失败测试**

Run: `python3 -m pytest tests/test_cli.py tests/test_dataset.py -v`

Expected: FAIL because package files are not present.

- [ ] **Step 3: 实现 Python 基础工具链**

Implement the files listed in this task with these interfaces:

```python
CaptureDatasetWriter.write_frame(stream, sdk_timestamp, host_receive_time, host_write_time, image) -> FrameRecord
CaptureDatasetWriter.write_pose(sdk_timestamp, pose32) -> None
CaptureDatasetWriter.write_imu(sdk_timestamp, imu6) -> None
CaptureDatasetWriter.write_vsync(sdk_timestamp) -> None
CaptureDatasetWriter.write_event(event, sdk_timestamp) -> None
CaptureDatasetWriter.write_feature_observation(record) -> None
CaptureDatasetWriter.write_health(snapshot) -> None
validate_dataset(root) -> ValidationResult
CaptureHealth.snapshot() -> dict[str, object]
```

Implementation requirements:

- `manifest.yaml` preserves `tag_family=tag36h11` and `tag_outer_black_edge_m=0.45`.
- `metadata/frames.csv` references every written PGM by relative path.
- `metadata/poses.csv` stores raw 32-float A1088 pose payload.
- `metadata/imu.csv`, `metadata/vsync.csv`, `metadata/events.csv`, `metadata/write_health.csv` are append-only.
- `features/orb_lk.jsonl` stores ORB/LK feature observation records as JSON lines.
- `validator` fails on missing referenced images and wrong tag family/edge length.

- [ ] **Step 4: 运行通过测试**

Run: `python3 -m pytest tests/test_cli.py tests/test_dataset.py -v`

Expected: all tests pass.

## Task 2: 关键帧筛选、COLMAP 工作区、命令生成、text model 与 PLY 缩放

**Files:**
- Create: `a1088_room_mapping/image/quality.py`
- Create: `a1088_room_mapping/image/keyframes.py`
- Create: `a1088_room_mapping/colmap_tools/__init__.py`
- Create: `a1088_room_mapping/colmap_tools/workspace.py`
- Create: `a1088_room_mapping/colmap_tools/commands.py`
- Create: `a1088_room_mapping/colmap_tools/model.py`
- Create: `a1088_room_mapping/colmap_tools/scale_model.py`
- Modify: `a1088_room_mapping/cli.py`
- Test: `tests/test_keyframes_colmap.py`

- [ ] **Step 1: 写失败测试**

```python
# tests/test_keyframes_colmap.py
from pathlib import Path

import numpy as np
from PIL import Image

from a1088_room_mapping.colmap_tools.commands import build_colmap_commands
from a1088_room_mapping.colmap_tools.model import read_cameras_txt, read_images_txt
from a1088_room_mapping.colmap_tools.scale_model import scale_ply_vertices, scale_text_model
from a1088_room_mapping.colmap_tools.workspace import create_colmap_workspace
from a1088_room_mapping.dataset.schema import CaptureManifest
from a1088_room_mapping.dataset.writer import CaptureDatasetWriter
from a1088_room_mapping.image.keyframes import select_keyframes


def make_capture(root: Path) -> None:
    writer = CaptureDatasetWriter(root, CaptureManifest("capture_test", "sdk", "tag36h11", 0.45, "img0", False))
    writer.write_calibration("raw: true\n", "sdk=2.5.13\n")
    sharp = (np.indices((16, 16)).sum(axis=0) * 8).astype(np.uint8)
    flat = np.full((16, 16), 127, dtype=np.uint8)
    writer.write_frame("left", 1.0, 1.0, 1.0, sharp)
    writer.write_frame("right", 1.0, 1.0, 1.0, sharp)
    writer.write_frame("left", 1.1, 1.1, 1.1, flat)
    writer.write_frame("left", 1.4, 1.4, 1.4, sharp)
    writer.close(True)


def test_keyframes_and_workspace(tmp_path: Path):
    capture = tmp_path / "capture"
    workspace = tmp_path / "workspace"
    make_capture(capture)
    selected = select_keyframes(capture, min_interval_seconds=0.2, min_focus_score=1.0)
    assert [frame.frame_id for frame in selected] == [1, 4]
    create_colmap_workspace(capture, workspace, selected)
    images = sorted((workspace / "images").glob("*.png"))
    assert len(images) == 2
    assert Image.open(images[0]).mode == "L"
    assert (workspace / "selected_keyframes.json").exists()


def test_colmap_commands_are_ordered():
    commands = build_colmap_commands(Path("/ws"), use_gpu=False)
    assert commands[0][1] == "feature_extractor"
    assert commands[1][1] == "sequential_matcher"
    assert commands[2][1] == "mapper"
    assert commands[-1][1] == "stereo_fusion"


def test_colmap_model_parse_and_scale(tmp_path: Path):
    model_in = tmp_path / "in"
    model_out = tmp_path / "out"
    model_in.mkdir()
    (model_in / "cameras.txt").write_text("1 PINHOLE 640 480 100 120 320 240\n")
    (model_in / "images.txt").write_text("1 1 0 0 0 2 3 4 1 image.png\n0 0 -1\n")
    (model_in / "points3D.txt").write_text("7 1 2 3 255 255 255 0.5 1 0\n")
    cameras = read_cameras_txt(model_in / "cameras.txt")
    images = read_images_txt(model_in / "images.txt")
    assert cameras[1].params == (100.0, 120.0, 320.0, 240.0)
    assert images[1].name == "image.png"
    scale_text_model(model_in, model_out, 0.5)
    assert "7 0.5 1 1.5" in (model_out / "points3D.txt").read_text()


def test_scale_ply_vertices(tmp_path: Path):
    source = tmp_path / "source.ply"
    target = tmp_path / "target.ply"
    source.write_text(
        "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n1 2 3\n"
    )
    scale_ply_vertices(source, target, 0.5)
    assert target.read_text().endswith("0.5 1 1.5\n")
```

- [ ] **Step 2: 运行失败测试**

Run: `python3 -m pytest tests/test_keyframes_colmap.py -v`

Expected: FAIL because COLMAP helper files are not present.

- [ ] **Step 3: 实现模块**

Implementation requirements:

- `select_keyframes()` only selects `stream=="left"` frames and filters by timestamp interval and focus score.
- `create_colmap_workspace()` converts selected PGM files to grayscale PNG under `workspace/images`.
- `build_colmap_commands()` returns feature extraction, sequential matching, mapper, image undistorter, patch match, and stereo fusion commands.
- `read_cameras_txt()` supports `PINHOLE`, `SIMPLE_PINHOLE`, `OPENCV`, and `SIMPLE_RADIAL` intrinsics by returning the raw COLMAP params and a `camera_matrix()` helper for supported pinhole-like models.
- `scale_text_model()` scales image translations and points3D coordinates, leaving cameras unchanged.
- `scale_ply_vertices()` scales ASCII PLY vertex XYZ while preserving extra vertex fields and all header lines.

- [ ] **Step 4: 运行通过测试**

Run: `python3 -m pytest tests/test_keyframes_colmap.py tests/test_cli.py -v`

Expected: all tests pass.

## Task 3: AprilTag 观测、检测适配、三角化尺度估计、报告和 CLI

**Files:**
- Create: `a1088_room_mapping/geometry/__init__.py`
- Create: `a1088_room_mapping/geometry/triangulation.py`
- Create: `a1088_room_mapping/tags/__init__.py`
- Create: `a1088_room_mapping/tags/observations.py`
- Create: `a1088_room_mapping/tags/detector.py`
- Create: `a1088_room_mapping/tags/scale.py`
- Create: `a1088_room_mapping/tags/report.py`
- Modify: `a1088_room_mapping/cli.py`
- Test: `tests/test_tag_scale.py`

- [ ] **Step 1: 写失败测试**

```python
# tests/test_tag_scale.py
from pathlib import Path

import json
import numpy as np

from a1088_room_mapping.colmap_tools.model import ColmapCamera, ColmapImage
from a1088_room_mapping.tags.observations import TagCornerObservation
from a1088_room_mapping.tags.report import write_scale_report
from a1088_room_mapping.tags.scale import estimate_scale_from_tag_observations


def project(point, camera_center_x):
    x, y, z = point
    return (100.0 * (x - camera_center_x) / z + 320.0, 100.0 * y / z + 240.0)


def test_estimate_scale_from_synthetic_tag_edges():
    tag = [
        np.array([-1.0, -1.0, 5.0]),
        np.array([1.0, -1.0, 5.0]),
        np.array([1.0, 1.0, 5.0]),
        np.array([-1.0, 1.0, 5.0]),
    ]
    cameras = {1: ColmapCamera(1, "PINHOLE", 640, 480, (100.0, 100.0, 320.0, 240.0))}
    images = {
        1: ColmapImage(1, (1.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 1, "left.png", ""),
        2: ColmapImage(2, (1.0, 0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), 1, "right.png", ""),
    }
    observations = []
    for name, center_x in [("left.png", -1.0), ("right.png", 1.0)]:
        for corner_index, point in enumerate(tag):
            x, y = project(point, center_x)
            observations.append(TagCornerObservation(name, 17, corner_index, x, y))
    estimate = estimate_scale_from_tag_observations(observations, images, cameras, 0.45)
    assert abs(estimate.scale - 0.225) < 1e-6
    assert estimate.used_edge_count == 4


def test_write_scale_report(tmp_path: Path):
    path = tmp_path / "apriltag_scale_report.json"
    write_scale_report(path, scale=0.225, used_edge_count=4, tag_outer_black_edge_m=0.45, residuals=[0.0])
    data = json.loads(path.read_text())
    assert data["tag_family"] == "tag36h11"
    assert data["scale"] == 0.225
```

- [ ] **Step 2: 运行失败测试**

Run: `python3 -m pytest tests/test_tag_scale.py -v`

Expected: FAIL because tag modules are not present.

- [ ] **Step 3: 实现真实尺度链路**

Implementation requirements:

- `triangulate_point()` uses DLT from two or more camera projection matrices.
- `detect_tag36h11_corners(image_paths)` imports `pupil_apriltags` inside the function so tests can run without importing the detector dependency.
- `estimate_scale_from_tag_observations()` groups observations by `(tag_id, corner_index)`, triangulates corners observed in at least two registered images, computes four tag edges per tag, returns median `0.45 / edge_length_colmap_units`.
- `write_scale_report()` writes JSON with `tag_family`, `tag_outer_black_edge_m`, `scale`, `used_edge_count`, and residuals.
- CLI `estimate-scale` reads `dense/sparse/cameras.txt`, `dense/sparse/images.txt`, detects tags in `dense/images/*.png`, estimates scale, and writes `scale/apriltag_scale_report.json`.
- CLI `apply-scale` scales a text model and optionally scales a PLY file when `--ply-in` and `--ply-out` are supplied.

- [ ] **Step 4: 运行通过测试**

Run: `python3 -m pytest tests/test_tag_scale.py tests/test_keyframes_colmap.py tests/test_cli.py -v`

Expected: all tests pass.

## Task 4: A1088 C++ callback、线程安全队列、后台写盘、合成采集和 smoke test

**Files:**
- Create: `cpp/CMakeLists.txt`
- Create: `cpp/a1088_capture/CMakeLists.txt`
- Create: `cpp/a1088_capture/include/a1088_capture/callback_state.hpp`
- Create: `cpp/a1088_capture/include/a1088_capture/blocking_queue.hpp`
- Create: `cpp/a1088_capture/include/a1088_capture/dataset_writer.hpp`
- Create: `cpp/a1088_capture/include/a1088_capture/capture_options.hpp`
- Create: `cpp/a1088_capture/src/callback_state.cpp`
- Create: `cpp/a1088_capture/src/dataset_writer.cpp`
- Create: `cpp/a1088_capture/src/a1088_smoke_test.cpp`
- Create: `cpp/a1088_capture/src/a1088_capture.cpp`

- [ ] **Step 1: 运行失败构建检查**

Run: `cmake -S cpp -B build/a1088_capture && cmake --build build/a1088_capture -j2`

Expected: FAIL because C++ project files are not present.

- [ ] **Step 2: 实现 C++ 采集结构**

Implementation requirements:

- `callback_state` callback signatures exactly match `carina_a1088.h`, including `void *user_data`.
- `camera_callback` copies up to four grayscale images immediately into heap-owned vectors, then pushes `ImagePacket` into `BlockingQueue`.
- `pose_callback`, `imu_callback`, `vsync_callback`, `points_callback`, and `event_callback` copy data immediately and push typed packets or update atomic counters.
- `a1088_capture` has `--synthetic` mode that writes left/right images, pose, IMU, VSync, event, ORB/LK JSONL, and write health.
- Real capture mode starts SDK callbacks and a writer thread; disk IO happens in the writer thread, not inside callbacks.
- Queue overflow increments `dropped_items`; write failures increment `write_failures`; both are written to `metadata/write_health.csv`.
- `a1088_smoke_test` prints SDK version, firmware version, serial number, raw camera params, and counts for image, pose, IMU, VSync, points, events.

- [ ] **Step 3: 运行构建和合成采集校验**

Run:

```bash
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
rm -rf /tmp/a1088_synthetic_capture
build/a1088_capture/a1088_capture/a1088_capture --synthetic --output /tmp/a1088_synthetic_capture
python3 -m a1088_room_mapping.cli validate /tmp/a1088_synthetic_capture
```

Expected: build passes, synthetic capture exits 0, validator prints `PASS`.

- [ ] **Step 4: 准备真机 smoke test 命令**

Run when A1088 is attached:

```bash
LD_LIBRARY_PATH=carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib \
build/a1088_capture/a1088_capture/a1088_smoke_test \
carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml \
carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin \
10
```

Expected: `image_count`, `pose_count`, `imu_count`, and `vsync_count` are greater than 0.

## Task 5: 运行手册和总体验证

**Files:**
- Create: `docs/runbooks/a1088-first-phase.md`

- [ ] **Step 1: 写运行手册**

Create `docs/runbooks/a1088-first-phase.md` with the exact commands for Python install, tests, C++ build, synthetic capture,真机 smoke test,真机 30 秒采集, COLMAP workspace creation, COLMAP command execution, scale estimation, and scale application.

- [ ] **Step 2: 运行总体验证**

Run:

```bash
python3 -m pytest -v
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
rm -rf /tmp/a1088_synthetic_capture
build/a1088_capture/a1088_capture/a1088_capture --synthetic --output /tmp/a1088_synthetic_capture
python3 -m a1088_room_mapping.cli validate /tmp/a1088_synthetic_capture
```

Expected: pytest passes, C++ build passes, synthetic capture validates with `PASS`.

## 自查

- 采集完整性由 Task 1 和 Task 4 覆盖：图像、pose、IMU、VSync、events、ORB/LK、write health 均落盘。
- 后台写盘由 Task 4 覆盖：callback 只复制并入队，writer thread 写文件。
- 尺度正确性由 Task 2 和 Task 3 覆盖：COLMAP text model 可读，AprilTag 角点可三角化，尺度报告给出米制 scale，sparse/PLY 可缩放。
- 第一阶段边界保持清晰：A1088 pose 是跟踪参考位姿，不写入 COLMAP 外参；ORB/LK 是特征观测，不注入 COLMAP descriptor。
