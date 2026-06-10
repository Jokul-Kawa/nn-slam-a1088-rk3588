# A1088 RoomTrace

A1088 RoomTrace 是一个围绕耀宇/Carina A1088 双目 VIO 模组的房间采集与轨迹显示项目。

这个分支保存的是项目代码、文档、测试和少量必要配置。大体积运行数据没有提交到 GitHub，
包括 SDK 二进制、PLY 点云、原始图片、COLMAP 数据库和实时运行输出。

## 项目当前在做什么

项目目前有两条线。

### 1. 只采集主线

这是当前最重要的主流程。

目标是用 A1088 扫描房间时，把有价值的原始证据稳定保存下来，形成可以检查、复查和后续处理的采集数据集。

一次采集会尽量保存：

- 左右目灰度图。
- SDK 图像时间戳和文件路径。
- A1088 VIO pose 原始 payload。
- IMU、VSync、events。
- SDK ORB/LK 特征观测。
- SDK 原始相机参数。
- 写盘队列、丢弃计数和写盘失败计数。

这条主线当前不实时运行 COLMAP，不生成点云，不检测 AprilTag，也不做尺度校准。

### 2. 实时定位显示实验线

这是一条演示和实验链路。

它读取 A1088 实时双目图像和 VIO 位姿，用已经离线构建好的 AprilTag 地图把 VIO 轨迹对齐到房间离线地图里，
然后用 Open3D 显示房间点云背景、当前位置和轨迹。

理解重点：

- 实时定位主要依赖 AprilTag 地图和 A1088 VIO。
- PLY 点云只作为显示背景，不参与实时定位。
- 当前默认没有使用 ORB 点云匹配做实时定位。
- 双目图像会用于 AprilTag 定位和右目一致性校验。

## 快速运行

### 只采集房间数据

```bash
cd /home/linux-2004/colmap_room_info

python3 -m pip install -e ".[dev]"
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2

scripts/a1088_room_capture.sh guided-room
```

默认输出目录：

```text
$HOME/a1088_captures/
```

详细说明见：

```text
docs/runbooks/a1088-capture-only.md
```

### 实时 AprilTag + VIO 定位显示

```bash
cd /home/linux-2004/colmap_room_info
./colmap-linux/scripts/a1088_live_preview.py --preview-undistorted
```

如果要确认 A1088 USB 设备存在，可以加：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --require-usb-device 0906:5678
```

如果要一秒两次 tag 修正：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --relocalize-interval-s 0.5
```

每次运行会生成：

```text
colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/
```

重点查看：

```text
summary.txt
corrections.csv
trajectory_map.csv
```

详细说明见：

```text
docs/runbooks/a1088-realtime-apriltag-vio-localization-quick.md
docs/runbooks/a1088-realtime-apriltag-vio-localization.md
```

## 关键文件导航

| 文件或目录 | 作用 |
| --- | --- |
| `AGENTS.md` | 当前项目边界和 agent 工作规则，强调只采集主线。 |
| `CONTEXT.md` | 项目标准术语。 |
| `docs/runbooks/a1088-project-current-overview.md` | 当前项目总览，建议先读。 |
| `docs/runbooks/a1088-capture-only.md` | 只采集主线运行手册。 |
| `docs/runbooks/a1088-realtime-apriltag-vio-localization-quick.md` | 实时定位显示简单版说明。 |
| `docs/runbooks/a1088-realtime-apriltag-vio-localization.md` | 实时定位显示详细版说明。 |
| `docs/runbooks/a1088-stage3-linux-offline-map.md` | 离线地图、dense PLY、COLMAP dense 相关说明。 |
| `cpp/a1088_capture/` | A1088 C++ 采集工具和 smoke test。 |
| `a1088_room_mapping/` | Python 工具包：数据集校验、反畸变、关键帧、tag scale 等。 |
| `scripts/a1088_room_capture.sh` | 一键式只采集脚本。 |
| `colmap-linux/scripts/a1088_live_preview.py` | 当前实时显示主入口。 |
| `colmap-linux/a1088_apriltag_localization.py` | AprilTag 地图读取、双目 tag 定位和质量判断。 |
| `colmap-linux/a1088_live_stage3_viewer.py` | Open3D 点云、轨迹和方向显示。 |

## 当前默认离线资产

实时定位显示依赖一些本地大文件和离线结果。它们通常放在工作机本地，不在 GitHub 仓库里。

默认 AprilTag 地图：

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/tags/apriltag_map_poses.yaml
```

当前已提交一份小型 tag map YAML，关键事实是：

```text
complete_tag_poses: 54
map_units_per_meter: 4.565880168327825
dictionary: 36h11
```

默认显示 PLY：

```text
colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
  room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply
```

注意：这个 PLY 不在 GitHub 仓库里，需要在本机准备好。

## 单位和尺度

COLMAP 会生成自己的坐标系和单位，COLMAP unit 不是天然米制。

当前离线 AprilTag 地图给出的尺度是：

```text
1 meter = 4.565880168327825 COLMAP map units
```

换算：

```text
meters = colmap_map_units / 4.565880168327825
colmap_map_units = meters * 4.565880168327825
```

如果换了新的离线地图、PLY 或 tag map，需要确认它们来自同一套离线结果，并重新检查 `map_units_per_meter`。

## 仓库没有提交什么

以下内容故意不放进 GitHub：

- A1088 SDK 二进制和厂商包。
- `.ply` 点云文件。
- 原始或反畸变后的图片数据集。
- COLMAP database、sparse、dense、stereo 工作目录。
- 实时预览输出目录和运行日志。
- 本机 build 产物。

这些内容需要按 runbook 在本机准备。

## 验证命令

只采集主线测试：

```bash
PYTHONPATH=. pytest -q tests
```

实时定位显示相关测试：

```bash
PYTHONPATH=colmap-linux python3 -m unittest discover -s colmap-linux/tests
```

在只上传代码、不上传大图片数据的 GitHub 分支里，依赖真实离线图片的测试会自动跳过。

## 推荐阅读顺序

第一次接手时建议按这个顺序读：

1. `docs/runbooks/a1088-project-current-overview.md`
2. `docs/runbooks/a1088-capture-only.md`
3. `docs/runbooks/a1088-realtime-apriltag-vio-localization-quick.md`
4. `docs/runbooks/a1088-realtime-apriltag-vio-localization.md`
5. `docs/runbooks/a1088-stage3-linux-offline-map.md`
