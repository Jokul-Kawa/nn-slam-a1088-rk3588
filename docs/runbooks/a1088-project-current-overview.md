# A1088 房间项目当前总览

更新日期：2026-06-10

## 这份文档解决什么问题

这份文档是当前项目的“地图”。它把关键文件、关键流程、关键概念和常用运行步骤放在一处，
方便自己回看，也方便同事接手。

当前项目同时存在两条线：

1. **只采集主线**  
   目标是稳定保存 A1088 扫描房间时的左右目图像、VIO、IMU、VSync、ORB/LK 特征和写盘健康状态。
   这是项目当前主流程。

2. **实时定位显示实验线**  
   目标是使用已经做好的离线点云和 AprilTag 地图，实时读取 A1088 双目图像和 VIO，
   把轨迹画到离线房间点云里。这条线是实验和演示链路，不是只采集主流程。

一句话区分：

```text
只采集主线：先把原始证据完整保存下来。
实时定位显示：在已有离线地图上，用 tag 修正 VIO 并显示轨迹。
```

## 当前最重要的边界

当前主流程不做这些事情：

- 不实时运行 COLMAP。
- 不实时生成 dense 点云。
- 不把 A1088 VIO pose 写进 COLMAP 当外参。
- 不假设 COLMAP unit 天然等于米。
- 不把 PLY 点云作为实时定位输入。

实时定位显示实验线的默认定位来源是：

```text
离线 AprilTag 地图 + 实时 A1088 双目图像 + 实时 A1088 VIO
```

PLY 点云只负责显示背景。

## 最推荐先读的文件

| 文件 | 作用 |
| --- | --- |
| `CONTEXT.md` | 项目标准术语。只写概念，不写实现细节。 |
| `AGENTS.md` | 当前 agent/project 工作边界，强调只采集主线。 |
| `docs/runbooks/a1088-capture-only.md` | 只采集主线运行手册。 |
| `docs/runbooks/a1088-realtime-apriltag-vio-localization.md` | 实时 AprilTag + VIO 定位显示详细说明。 |
| `docs/runbooks/a1088-realtime-apriltag-vio-localization-quick.md` | 实时定位显示简单版说明。 |
| `docs/runbooks/a1088-stage3-linux-offline-map.md` | Linux 侧离线地图、dense PLY、COLMAP dense 相关说明。 |
| `docs/adr/0001-apriltag-post-scaling.md` | 重要决策：用 AprilTag 后处理定尺，而不是把 A1088 pose 注入 COLMAP。 |

## 当前目录结构怎么理解

### 根目录

```text
/home/linux-2004/colmap_room_info
```

这是当前工作区。里面既有采集工具，也有 COLMAP/Linux 实验代码，也有从 Windows 复制来的离线地图结果。

### 只采集主线相关目录

| 路径 | 作用 |
| --- | --- |
| `cpp/a1088_capture/` | A1088 C++ 采集工具源码。 |
| `build/a1088_capture/a1088_capture/a1088_capture` | 编译后的采集程序。 |
| `build/a1088_capture/a1088_capture/a1088_smoke_test` | 编译后的真机 smoke test 程序。 |
| `scripts/a1088_room_capture.sh` | 一键式只采集脚本，包含 preflight、smoke、小采集、完整采集和校验。 |
| `a1088_room_mapping/` | Python 工具包：validator、undistort、keyframe、COLMAP workspace、tag scale 等。 |
| `tests/` | 只采集主线 Python 测试。 |

### 实时定位显示相关目录

| 路径 | 作用 |
| --- | --- |
| `colmap-linux/scripts/a1088_live_preview.py` | 当前主要实时入口。直接从 A1088 SDK 读取双目图像和 VIO，并显示轨迹。 |
| `colmap-linux/a1088_apriltag_localization.py` | AprilTag 地图读取、实时 tag 检测、左/右目 tag 定位和质量判断。 |
| `colmap-linux/a1088_stereo_vio_replay.py` | 反畸变、COLMAP/sparse 读取、PnP、双目验证、VIO 和 map 坐标变换工具。 |
| `colmap-linux/a1088_live_stage3_viewer.py` | Open3D 点云显示、轨迹绘制、离线 replay/旧 capture-viewer 入口。 |
| `colmap-linux/scripts/a1088_build_apriltag_map.py` | 从离线 stage2 stereo 数据构建 AprilTag 3D 地图。 |
| `colmap-linux/tests/` | 实时定位、tag 地图、viewer、replay 相关测试。 |

### A1088 SDK 相关目录

| 路径 | 作用 |
| --- | --- |
| `carina_SDK_2.5.13/Ubuntu20.04/x86_64/` | 当前使用的 A1088 Linux SDK。 |
| `carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib/libcarina_vio.so` | Python/C++ 都会加载的核心 SDK 动态库。 |
| `carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml` | SDK 配置。 |
| `carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin` | SDK 使用的 ORB database/vocabulary 文件。 |
| `carina_SDK_2.5.13/Ubuntu20.04/cpld.rules` | udev 权限规则来源。 |

## 当前关键数据文件

### 离线 stage2 stereo 数据包

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/
```

重要内容：

```text
images_undistorted/
  left/
  right/
colmap/
  database.db
  sparse/0/
  sparse_text/
  dense/
tags/
  apriltag_map_poses.yaml
calibration/
  a1088_cam_param_raw.yaml
  undistorted_pinhole.yaml
manifest.yaml
```

### 当前默认 AprilTag 地图

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/tags/apriltag_map_poses.yaml
```

当前这份 tag 地图的关键事实：

```text
complete_tag_poses: 54
map_units_per_meter: 4.565880168327825
dictionary: 36h11
```

### 当前默认显示 PLY

```text
colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
  room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply
```

注意：

- 这个 PLY 只用于 Open3D 背景显示。
- 实时定位不靠 PLY 里的点做匹配。
- 如果同事替换离线地图，要确认 PLY、AprilTag 地图和 `map_units_per_meter` 来自同一套离线结果。

### 当前默认原始相机参数

```text
colmap-linux/data/room_full_180s_20260603_165000/calibration/a1088_cam_param_raw.yaml
```

实时预览和反畸变会读取它。只采集数据集里也会保存 SDK 原始相机参数。

## 关键概念

### 采集数据集

A1088 一次扫描得到的完整原始记录。典型结构：

```text
capture_YYYYMMDD_HHMMSS/
  manifest.yaml
  calibration/
    a1088_cam_param_raw.yaml
    sdk_versions.txt
    undistorted_camera_params.yaml
  images_left_raw/
  images_right_raw/
  images_left/
  images_right/
  metadata/
    frames.csv
    poses.csv
    imu.csv
    vsync.csv
    events.csv
    write_health.csv
  features/
    orb_lk.jsonl
  logs/
```

重点：文件顺序不是同步机制。同步要看 SDK 时间戳。

### 跟踪参考位姿

A1088 VIO 输出的 pose。它表示设备自己估计的运动轨迹。当前只采集主线只保存它，
不把它当 COLMAP 外参。

### COLMAP map unit

COLMAP 重建会生成自己的坐标系和单位。这个单位不是天然米制。当前实时显示里，
点云、tag 地图和最终 `trajectory_map.csv` 都在 COLMAP map unit 中。

当前尺度：

```text
1 meter = 4.565880168327825 COLMAP map units
```

换算：

```text
meters = colmap_map_units / 4.565880168327825
colmap_map_units = meters * 4.565880168327825
```

### AprilTag 地图

它不是单帧检测结果，而是离线构建出来的全局 tag 3D 地图。每个 tag 有 4 个角点的
COLMAP map 坐标。实时阶段看到某个 tag ID 后，就能查它在离线地图里的 3D 位置。

### `map_from_vio`

这是实时定位显示里最重要的变换。它表示：

```text
A1088 VIO 坐标系 -> 离线 COLMAP 地图坐标系
```

程序通过 AprilTag 定位结果和同一时刻附近的 VIO pose 估计它。估计成功后，后续 VIO
轨迹就能被投到离线点云上显示。

### 左目、右目和双目

当前实时 tag 定位的思想：

```text
左目：用 tag 3D 角点和左目 2D 角点先求一个位姿。
右目：用右目看到的 tag 角点校验并参与联合优化。
VIO：在两次 tag 修正之间提供连续轨迹。
```

最好状态是左右目都通过，也就是 `TAG_STEREO_LOCK`。

## 只采集主线流程

### 1. 构建工具

```bash
cd /home/linux-2004/colmap_room_info
cmake -S cpp -B build/a1088_capture
cmake --build build/a1088_capture -j2
```

期望生成：

```text
build/a1088_capture/a1088_capture/a1088_capture
build/a1088_capture/a1088_capture/a1088_smoke_test
```

### 2. 一键房间采集

```bash
cd /home/linux-2004/colmap_room_info
scripts/a1088_room_capture.sh guided-room
```

脚本会执行：

```text
preflight
  -> smoke
  -> 30 秒小采集
  -> validator
  -> 生成正常视角 images_left/images_right
  -> 180 秒完整采集
  -> validator
  -> 写盘健康检查
```

### 3. 单独运行子步骤

```bash
scripts/a1088_room_capture.sh preflight
scripts/a1088_room_capture.sh smoke
scripts/a1088_room_capture.sh test30
scripts/a1088_room_capture.sh full 180
```

### 4. 校验采集数据集

```bash
python3 -m a1088_room_mapping.cli validate /path/to/capture_dir
```

通过标准：

- 输出 `PASS`。
- 左右目图像存在。
- `metadata/frames.csv` 里的路径能找到文件。
- `metadata/write_health.csv` 没有非零 dropped/write failures。
- `calibration/a1088_cam_param_raw.yaml` 存在且非空。

## 离线地图和 AprilTag 地图流程

这部分不是当前只采集主流程，但实时定位显示依赖它。

### 1. 已有离线地图

当前默认直接使用已有 PLY：

```text
colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
  room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply
```

### 2. 重新构建 AprilTag 地图

```bash
cd /home/linux-2004/colmap_room_info
./colmap-linux/scripts/a1088_build_apriltag_map.py
```

它会读取 stage2 stereo 的去畸变左右目图、COLMAP sparse 位姿和相机参数，
检测 AprilTag 36h11，并把 tag 角点三角化到 COLMAP map 坐标中。

输出重点：

```text
tags/apriltag_map_poses.yaml
tags/apriltag_observations.csv
tags/apriltag_corners.csv
tags/apriltag_map_poses.ply
tags/summary.txt
```

### 3. 重新跑 COLMAP dense

参考：

```text
docs/runbooks/a1088-stage3-linux-offline-map.md
```

当前本机曾遇到 CUDA driver/runtime 不匹配。CPU build 可以读模型和做部分处理，
但 dense PatchMatch 能力要看 COLMAP build 和机器环境。

## 实时定位显示流程

### 一句话链路

```text
离线 PLY + 离线 AprilTag 地图
  + 实时 A1088 左右目图像
  + 实时 A1088 VIO
  -> 双目 tag 定位
  -> 估计 map_from_vio
  -> 把 VIO 轨迹画到 PLY 背景上
```

### 当前主运行命令

```bash
cd /home/linux-2004/colmap_room_info
./colmap-linux/scripts/a1088_live_preview.py --preview-undistorted
```

### 常用参数

```bash
# 只检查 SDK/数据链路，不开 Open3D 窗口
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --headless \
  --sdk-startup-timeout-s 3

# 已明确 lsusb 里有 0906:5678 时，可以加 USB 预检查
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --require-usb-device 0906:5678

# 改 tag 修正频率；0.5 表示一秒两次
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --relocalize-interval-s 0.5

# 如果方向箭头上下反，可以切换相机 forward 轴
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --viewer-forward-axis camera-minus-z
```

### 当前显示风格

Open3D 窗口里：

- 背景是默认 dense PLY。
- 轨迹是亮青色 3D 管状线。
- 轨迹半径当前是 `0.055` map units。
- 当前方向箭头是同色 3D 箭头。
- 箭头尾巴从当前轨迹末端接出去，方向来自当前 map-frame pose 的相机 forward 方向。

相关代码在：

```text
colmap-linux/a1088_live_stage3_viewer.py
```

### 实时输出目录

每次运行生成：

```text
colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/
```

重点文件：

```text
summary.txt
corrections.csv
trajectory_map.csv
```

`summary.txt` 看：

```text
camera_callbacks    是否收到图像
pose_callbacks      是否收到 VIO pose
corrections         成功 tag 修正次数
failed_corrections  失败 tag 修正次数
trajectory_points   轨迹点数量
sdk_error           SDK 是否报错
```

`corrections.csv` 看每次 tag 修正质量：

```text
status
left_inliers
left_rmse_px
right_checked_points
right_rmse_px
stereo_joint_refined
map_from_vio_delta_m
map_from_vio_delta_rot_deg
undistort_s
localize_s
total_s
```

`trajectory_map.csv` 是最终显示在离线地图上的轨迹点。

## 关键状态怎么读

### `TAG_STEREO_LOCK`

最好状态。左右目 tag 定位都通过，本次修正可信。

### `TAG_LEFT_LOCK`

左目定位通过，右目没有完整通过。默认不作为完整双目修正，除非显式允许 left-only。

### `NO_TAG_LEFT_PNP`

左目可用 tag 角点太少，算不出位置。常见原因：

- 画面里 tag 太少。
- tag 太远或太糊。
- tag ID 不在离线 tag 地图里。
- 反光、遮挡、曝光导致角点检测失败。

### `BAD_TAG_LEFT_PNP`

角点数量够，但 PnP 解不可靠。常见原因：

- 角点误检。
- tag 地图和当前房间布局不一致。
- 图像模糊。
- tag 大面积反光。
- 看到的 tag 空间分布太差。

### `SDK_PRODUCER_ERROR` / `carina_a1088_init failed: -1`

SDK 没启动成功。实时定位还没开始。

## USB 和 SDK 判断

插上 A1088 后先看：

```bash
lsusb
```

理想情况下要看到：

```text
0906:5678 Faraday Technology Corp. FUSB300
```

可能同时看到：

```text
1a40:0101 Terminus Technology Inc. Hub
```

判断：

- 只看到 `1a40:0101` hub，看不到 `0906:5678`，说明 A1088 主设备没有枚举起来。
- `Bus XXX Device YYY` 变化是正常的，插拔后编号会变。
- 如果 `0906:5678` 存在但 SDK 仍 `init failed: -1`，问题已经不是“系统看不到 USB 设备”，而是 SDK 和设备握手失败。
- 权限可看 `/dev/bus/usb/<bus>/<device>`，理想是当前用户可读写，例如 `crw-rw-rw-`。

常用诊断：

```bash
lsusb
lsusb -t
dmesg -T | tail -100
ls -l /dev/bus/usb/002/002
```

排查建议：

- 尽量直连 USB3 口。
- 避免被动 hub 或质量差的数据线。
- 插拔后等 5 到 10 秒再启动 SDK。
- 如果系统睡眠/恢复后异常，优先完整断电重插。
- `0906:5678` 不出现时，Python/Open3D/AprilTag 代码还没有机会工作。

## 常见问题怎么定位

### 有画面但没有轨迹

优先看：

```text
summary.txt:
  camera_callbacks
  pose_callbacks
  corrections
  failed_corrections

corrections.csv:
  status
  left_inliers
  left_rmse_px
  right_checked_points
  right_rmse_px
```

可能原因：

- tag 没识别到。
- tag ID 不在地图里。
- PnP 质量不好。
- 右目验证失败。
- `map_from_vio` 还没有初始化成功。

### 轨迹跑到房间外

重点检查：

- 当前 PLY 是否和当前 AprilTag 地图来自同一套离线结果。
- 当前 `map_units_per_meter` 是否对应这套 PLY。
- `corrections.csv` 里的 rmse 和 inliers 是否可靠。
- 是否有一次质量很差的 tag 修正把 `map_from_vio` 拉偏。
- 方向轴是否需要 `--viewer-forward-axis camera-minus-z`。

### 现实走 2 米，地图里像走 1 米

可能原因：

- PLY 被额外缩放过。
- tag 地图和 PLY 不是同一尺度。
- `map_units_per_meter` 估计不准。
- VIO 自身尺度不准。
- `map_from_vio` 被错误修正影响。

不要只看一项就下结论。需要同时看 PLY、tag map、VIO、`corrections.csv`。

### 延迟大

重点看 `corrections.csv`：

```text
undistort_s
localize_s
total_s
frame_age_s
pose_dt_s
```

如果 `localize_s` 很大，主要是实时 tag/SIFT/PnP 计算慢。  
如果 `frame_age_s` 很大，可能是相机回调、队列或显示刷新滞后。  
如果 Open3D 窗口卡顿，但 CSV 计算不慢，可能是显示层负担较大。

## 当前测试命令

实时定位相关：

```bash
PYTHONPATH=colmap-linux python3 -m unittest \
  colmap-linux/tests/test_a1088_live_stage3_viewer.py \
  colmap-linux/tests/test_a1088_live_preview_direct.py
```

语法检查：

```bash
python3 -m py_compile \
  colmap-linux/a1088_live_stage3_viewer.py \
  colmap-linux/scripts/a1088_live_preview.py \
  colmap-linux/tests/test_a1088_live_stage3_viewer.py \
  colmap-linux/tests/test_a1088_live_preview_direct.py
```

只采集主线测试：

```bash
python3 -m pytest -v
```

## 如果同事要替换离线地图

不要只替换 PLY。至少要确认这几件事：

1. 新 PLY 是哪套 COLMAP/stage2 结果生成的。
2. 当前 `apriltag_map_poses.yaml` 是否也是同一套结果生成的。
3. `map_units_per_meter` 是否对应新地图。
4. 新 PLY 是否被额外缩放过。
5. `a1088_live_preview.py` 默认 PLY 路径是否需要更新。

当前默认 PLY 路径写在：

```text
colmap-linux/scripts/a1088_live_preview.py
colmap-linux/a1088_live_stage3_viewer.py
```

当前默认 tag map 路径写在：

```text
colmap-linux/scripts/a1088_live_preview.py
```

## 推荐工作顺序

### 只做采集

```text
1. 读 CONTEXT.md
2. 读 docs/runbooks/a1088-capture-only.md
3. 构建 C++ 工具
4. smoke test
5. 30 秒小采集
6. validator
7. 完整房间采集
8. 保存采集目录路径
```

### 做实时定位显示

```text
1. 确认 A1088 USB 枚举正常
2. 确认默认 PLY 存在
3. 确认 apriltag_map_poses.yaml 存在
4. 运行 a1088_live_preview.py --preview-undistorted
5. 看 summary.txt
6. 看 corrections.csv
7. 看 trajectory_map.csv 和 Open3D 轨迹
8. 如果轨迹跑偏，再查 PLY/tag map/scale/map_from_vio
```

### 做离线地图或 tag 地图维护

```text
1. 读 docs/runbooks/a1088-stage3-linux-offline-map.md
2. 确认 stage2 stereo 数据包完整
3. 确认 sparse_text、database.db、images_undistorted 是否对应
4. 构建或更新 apriltag_map_poses.yaml
5. 确认 complete_tag_poses 和 map_units_per_meter
6. 再让实时定位读取新结果
```

## 现在最容易混淆的点

1. **COLMAP unit 不是米**  
   当前地图显示单位是 COLMAP map unit，换算米要用 `map_units_per_meter`。

2. **PLY 不负责定位**  
   PLY 只是背景。实时定位靠 AprilTag 地图和双目 tag 观测。

3. **VIO 本身可能连续，但不等于已经在地图里对齐**  
   VIO 需要通过 tag 修正得到 `map_from_vio`，才能画到离线地图上。

4. **USB 编号变化正常**  
   `Bus` 和 `Device` 号插拔后会变。真正要看的是 VID:PID，比如 `0906:5678`。

5. **实时定位显示不是当前只采集主流程**  
   采集主线目标仍然是完整保存原始数据和元数据。

## 当前文档维护规则

- 术语变化先改 `CONTEXT.md`。
- 运行方式变化更新对应 runbook。
- 难以回退的架构决策写到 `docs/adr/`。
- 这份总览文档用于串联当前状态；如果某个细节和专门 runbook 冲突，以专门 runbook 和代码为准。
