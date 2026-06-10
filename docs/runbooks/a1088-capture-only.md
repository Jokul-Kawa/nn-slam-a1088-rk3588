# A1088 房间只采集运行手册

## 目标

本手册只用于保存 A1088 扫描房间时的图像帧和关键元数据。当前主流程不运行
COLMAP，不生成点云，不检测 AprilTag，不做尺度校准。

一次成功采集应生成一份 **采集数据集**，其中包含：

- 左右目灰度图。
- 图像帧时间戳和文件路径。
- A1088 原始 32-float pose payload。
- IMU、VSync、events。
- SDK ORB/LK 特征观测。
- SDK 原始相机参数。
- 写盘队列、丢弃计数和写盘失败计数。

## 1. 安装 Python 工具

```bash
python3 -m pip install --user -r requirements-dev.txt
python3 -m pytest -v
```

通过标准：pytest 全部通过。

## 2. 构建 A1088 C++ 工具

```bash
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
```

通过标准：生成：

```text
build/a1088_capture/a1088_capture/a1088_capture
build/a1088_capture/a1088_capture/a1088_smoke_test
```

## 3. 合成采集自检

先不接设备，确认 writer 和 validator 正常。

```bash
rm -rf /tmp/a1088_synthetic_capture
build/a1088_capture/a1088_capture/a1088_capture \
  --synthetic \
  --output /tmp/a1088_synthetic_capture
python3 -m a1088_room_mapping.cli validate /tmp/a1088_synthetic_capture
```

通过标准：输出 `PASS`。

检查目录：

```bash
find /tmp/a1088_synthetic_capture -maxdepth 3 -type f | sort
```

应看到 `images_left_raw/`、`images_right_raw/`、`metadata/`、`features/` 和
`calibration/` 下的文件。

## 4. 一键式房间采集

如果你只是要按当前推荐流程采集房间，优先使用脚本：

```bash
cd /home/linux-2004/colmap_room_info
scripts/a1088_room_capture.sh guided-room
```

脚本会按顺序执行：

1. 预检查构建产物、SDK 文件和磁盘空间。
2. A1088 smoke test。
3. 房间 30 秒小采集，默认每秒保存 1 帧左右目图像。
4. validator 校验小采集。
5. 基于 SDK FOV 内参生成顶层 `images_left/`、`images_right/` 正常画面图片。
6. 完整房间采集，默认 180 秒。
7. validator 和写盘健康检查。

可单独运行的命令：

```bash
scripts/a1088_room_capture.sh preflight
scripts/a1088_room_capture.sh smoke
scripts/a1088_room_capture.sh test30
scripts/a1088_room_capture.sh full 180
```

默认输出目录是：

```text
$HOME/a1088_captures/
```

可以通过环境变量修改：

```bash
A1088_CAPTURE_ROOT=/path/to/captures scripts/a1088_room_capture.sh guided-room
A1088_FULL_SECONDS=300 scripts/a1088_room_capture.sh guided-room
A1088_IMAGE_FPS=2 scripts/a1088_room_capture.sh guided-room
A1088_UNDISTORT_FOCAL_SCALE=2.0 scripts/a1088_room_capture.sh guided-room
```

小房间推荐完整采集 180 秒；如果想更保守，可以改成 300 秒。
默认 `A1088_IMAGE_FPS=1`，也就是每秒保存一对左右图。最终要查看和使用的正常画面 PNG 在
采集目录顶层的 `images_left/` 和 `images_right/`。
原始鱼眼 PGM 只作为备份保留在 `images_left_raw/` 和 `images_right_raw/`。
默认 `A1088_UNDISTORT_FOCAL_SCALE=2.0`，用于在“降低鱼眼感”和“保留边缘画面”之间折中。
数值越大，视角越窄，裁切越多。
如果后续建图使用这些正常照片，必须同时使用
`calibration/undistorted_camera_params.yaml` 里的虚拟 PINHOLE 内参。

## 5. 真机 Smoke Test

先确认设备和 SDK 能正常吐数据。

```bash
export A1088_RUNTIME_PATH=carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_smoke_test \
  carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml \
  carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin \
  10
```

通过标准：

- 输出包含 `cam_param_begin` 和 `cam_param_end`。
- `image_count` 大于 0。
- `pose_count` 大于 0。
- `imu_count` 大于 0。
- `vsync_count` 大于 0。

如果 `dlopen libcarina_vio.so failed`，检查 `A1088_RUNTIME_PATH` 是否已导出。

## 6. 真机 30 秒小采集

小采集用于确认图像、元数据和写盘健康状态。

```bash
rm -rf /tmp/a1088_real_capture_30s
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_capture \
  --output /tmp/a1088_real_capture_30s \
  --duration-seconds 30
python3 -m a1088_room_mapping.cli validate /tmp/a1088_real_capture_30s
```

通过标准：

- validator 输出 `PASS`。
- `images_left_raw/` 有 PGM 文件。
- `images_right_raw/` 有 PGM 文件。
- `metadata/frames.csv` 中每条图像记录都能找到对应文件。
- `metadata/write_health.csv` 中 `dropped_items` 和 `write_failures` 为 0。

检查写盘健康：

```bash
tail -n 20 /tmp/a1088_real_capture_30s/metadata/write_health.csv
```

## 7. 完整房间采集

小采集通过后，再扫完整房间。下面示例采集 5 分钟：

```bash
CAPTURE_DIR=/tmp/a1088_room_capture_$(date +%Y%m%d_%H%M%S)
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_capture \
  --output "$CAPTURE_DIR" \
  --duration-seconds 300
python3 -m a1088_room_mapping.cli validate "$CAPTURE_DIR"
```

采集完成后保存 `CAPTURE_DIR` 的实际路径。后续所有分析都从这个采集数据集开始。

## 8. 采集后人工检查

```bash
CAPTURE_DIR=/tmp/a1088_room_capture_YYYYMMDD_HHMMSS
find "$CAPTURE_DIR" -maxdepth 2 -type f | sort | sed -n '1,80p'
wc -l "$CAPTURE_DIR"/metadata/frames.csv
tail -n 20 "$CAPTURE_DIR"/metadata/write_health.csv
```

重点看：

- 左右目图像数量是否符合预期。
- `frames.csv` 是否持续增长。
- `write_health.csv` 是否出现非零 `dropped_items` 或 `write_failures`。
- `calibration/a1088_cam_param_raw.yaml` 是否存在且非空。
- `features/orb_lk.jsonl` 是否存在。

## 不属于当前流程

这些能力保留为后续扩展，但当前只采集流程不运行：

- COLMAP 图像集派生。
- COLMAP sparse/dense 重建。
- AprilTag 检测。
- AprilTag 尺度校准。
- 点云或 mesh 输出。
