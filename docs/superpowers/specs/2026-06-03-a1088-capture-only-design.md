# A1088 房间只采集第一阶段设计

## 目的

当前阶段的目标从“采集后离线建图”收窄为“先把房间扫描过程中的图像帧和关键
信息完整保存下来”。换句话说，本阶段只做可靠留档，不做 COLMAP，不做点云，
不做 AprilTag 尺度校准。

这个阶段的产物是一份 **采集数据集**：它像一次现场扫描的证据包，里面有 A1088
看到的左右灰度图，也有 A1088 在扫描过程中输出的位姿、IMU、VSync、事件、
ORB/LK 特征观测、相机参数和写盘健康状态。

## 已确认边界

- 设备：耀宇/Carina A1088 双目模组。
- SDK：`carina_SDK_2.5.13/Ubuntu20.04/x86_64`。
- 主机：当前 Ubuntu 20.04 x86_64 PC。
- 图像策略：左右目灰度图尽量 **全量保存**。
- 数据形式：普通目录和普通文件，不使用 ROS bag 作为主格式。
- 保存优先级：优先保证数据完整、可检查、可复查，不追求实时建图。
- 建图相关能力：保留已有 COLMAP/AprilTag 代码作为后续扩展，但当前主流程不使用。

## 本阶段要做什么

1. 运行 A1088 smoke test。
   验证设备能启动，能返回相机参数，并且 image、pose、IMU、VSync、ORB/LK、
   event callback 都有数据。

2. 采集房间数据。
   A1088 callback 内只做快速复制，把数据放入内存队列；后台 writer 负责写盘。

3. 保存完整采集数据集。
   保存左右灰度图、每帧时间戳、原始 32-float pose payload、IMU、VSync、events、
   ORB/LK 特征观测、原始相机参数、SDK 版本和写盘健康状态。

4. 采集后校验。
   使用 validator 检查目录结构、manifest、图像引用、关键元数据文件是否存在。

5. 检查采集是否可信。
   查看 `metadata/write_health.csv`，确认没有队列溢出、静默丢帧或写盘失败。

## 本阶段不做什么

- 不运行 COLMAP。
- 不生成 sparse/dense 点云。
- 不筛选主左目关键帧作为主流程。
- 不检测 AprilTag。
- 不做 AprilTag 尺度校准。
- 不把 A1088 跟踪参考位姿当作 COLMAP 外参。
- 不把 SDK ORB/LK descriptor 注入 COLMAP database。
- 不承诺当前产物具有米制点云或房间坐标系。

## 采集数据集目录

```text
capture_YYYYMMDD_HHMMSS/
  manifest.yaml
  calibration/
    a1088_cam_param_raw.yaml
    sdk_versions.txt
  images_left_raw/
    000001_12345.678901.pgm
  images_right_raw/
    000002_12345.678901.pgm
  metadata/
    frames.csv
    poses.csv
    imu.csv
    vsync.csv
    events.csv
    write_health.csv
  features/
    orb_lk.jsonl
  tags/
  logs/
```

说明：

- `images_left_raw/` 和 `images_right_raw/` 保存左右目灰度图。
- `metadata/frames.csv` 是图像同步的事实源，文件名不是同步机制。
- `metadata/poses.csv` 保存 A1088 原始 pose payload，当前不解释成 COLMAP 外参。
- `metadata/imu.csv` 保存加速度和角速度。
- `metadata/vsync.csv` 保存 VSync 时间戳。
- `metadata/events.csv` 保存 SDK event。
- `metadata/write_health.csv` 保存队列深度、丢弃计数和写盘失败计数。
- `features/orb_lk.jsonl` 保存 SDK ORB/LK 特征观测。
- `calibration/a1088_cam_param_raw.yaml` 原样保存 SDK 返回的相机参数。

## 运行流程

### 1. 构建工具

```bash
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
```

### 2. 合成采集自检

```bash
rm -rf /tmp/a1088_synthetic_capture
build/a1088_capture/a1088_capture/a1088_capture \
  --synthetic \
  --output /tmp/a1088_synthetic_capture
python3 -m a1088_room_mapping.cli validate /tmp/a1088_synthetic_capture
```

通过标准：输出 `PASS`。

### 3. 真机 smoke test

```bash
export A1088_RUNTIME_PATH=carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_smoke_test \
  carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml \
  carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin \
  10
```

通过标准：`image_count`、`pose_count`、`imu_count`、`vsync_count` 都大于 0，并且
能打印原始相机参数。

### 4. 真机小采集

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
- 左右目目录中都有 PGM 图像。
- `metadata/frames.csv` 中每条图像记录都能找到对应文件。
- `metadata/write_health.csv` 中 `dropped_items` 和 `write_failures` 为 0。

### 5. 房间正式采集

小采集通过后，再扩大到完整房间扫描。正式采集时长由现场决定，例如：

```bash
CAPTURE_DIR=/tmp/a1088_room_capture_$(date +%Y%m%d_%H%M%S)
LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
build/a1088_capture/a1088_capture/a1088_capture \
  --output "$CAPTURE_DIR" \
  --duration-seconds 300
python3 -m a1088_room_mapping.cli validate "$CAPTURE_DIR"
```

## 成功标准

本阶段成功，不是指已经得到点云，而是指得到了一份可信的房间采集数据集：

- 左右灰度图被保存下来。
- 图像帧记录、pose、IMU、VSync、events、ORB/LK 和相机参数都存在。
- validator 通过。
- 写盘健康状态没有队列溢出和写盘失败。
- 数据目录能被人工检查，也能被后续脚本继续处理。

## 风险与处理

- 如果磁盘写入跟不上，`write_health.csv` 会记录丢弃或失败计数。出现这种情况时，
  这次采集不应当被当作完整数据集使用。
- 如果 smoke test 没有图像计数，先检查 USB、udev 规则、SDK runtime path 和设备连接。
- 如果左右目方向或顺序不确定，先用短采集拍摄有明显左右差异的场景，人工确认
  `images_left_raw/` 和 `images_right_raw/`。
- 如果磁盘空间不足，应先换输出目录或降低采集时长；不建议为了省空间改用有损视频。

## 后续可选扩展

当前保留已有 COLMAP 和 AprilTag 代码。等只采集链路稳定后，可以再把采集数据集
用于：

- 离线筛选关键帧。
- 生成 COLMAP 图像集。
- 跑 sparse/dense 重建。
- 用 AprilTag 恢复米制尺度。

这些都是后续阶段，不属于当前只采集目标。
