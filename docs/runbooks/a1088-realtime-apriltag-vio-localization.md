# A1088 实时 AprilTag + VIO 定位显示方案

## 目标

这份文档梳理当前已经实现的实验性实时定位显示链路：使用已有离线房间地图作为背景，
实时读取 A1088 双目图像和 VIO 位姿，用房间里贴好的 AprilTag 修正 VIO 到离线地图
坐标系的对齐关系，并在 Open3D 中画出高亮轨迹。当前路径用亮青色显示，当前位置方向用
黄色箭头标出。

注意：这不是当前项目的只采集主流程。当前只采集主流程仍然是保存 A1088 图像和元数据。
本链路属于后续实时定位显示实验，默认运行时不跑 COLMAP，也不做新的 COLMAP 建图。

## 给非技术同事的理解

可以把这套系统理解成“人在一个提前扫描好的房间模型里走路，电脑要把人走过的路画到
这个模型上”。

里面有几个角色：

- 离线点云 PLY：提前扫描好的房间模型，像一张三维背景图。
- AprilTag：贴在房间里的黑白二维码路标，每个 tag 都有一个固定 ID。
- AprilTag 地图：记录每个 tag 在三维房间模型里的准确位置。
- A1088 双目相机：实时看到房间画面，相当于人的双眼。
- A1088 VIO：A1088 自己估计的运动轨迹，相当于“我刚才往前走了一点、转了一点”的连续记录。
- 实时程序：把“看到了哪些 tag”和“A1088 自己觉得走到哪里了”合在一起，算出现在在房间模型里的位置。

为什么不能只靠 VIO？

VIO 很像手机里的惯性定位。它短时间内很连续、很平滑，但它不知道离线点云地图的坐标原点
在哪里，也不知道自己一开始相对于房间模型有没有偏移、旋转或尺度误差。走久了以后还可能
有漂移。

为什么需要 AprilTag？

AprilTag 像贴在房间里的固定路标。只要相机看到 tag，就能知道“我现在看到的是 21 号 tag，
而 21 号 tag 在离线地图里的位置已经知道”。这样程序就能把 A1088 当前相机位置重新拉回
离线地图坐标系。

为什么还需要 VIO？

AprilTag 不是每一帧都一定能稳定识别，人在转身、快速移动、tag 出画面、画面模糊时都会失败。
VIO 可以在两次 tag 修正之间持续提供轨迹，所以画出来的路径不会只是一秒一个点，而是连续的。

所以这套方案的核心不是“重新建图”，而是：

```text
VIO 负责连续运动
AprilTag 负责纠偏和找回地图位置
离线点云负责显示房间背景
```

## 一句话链路

离线 COLMAP 地图和离线 AprilTag 地图先准备好；实时阶段只做：

```text
A1088 双目图像 + A1088 VIO
  -> 双目反畸变
  -> 左右目 AprilTag 检测
  -> 已知 tag 3D 角点和实时 2D 角点做双目定位
  -> 估计 map_from_vio
  -> 把 VIO 轨迹投到离线点云地图上显示
```

## 这套方案不做什么

为了避免误解，先把边界说清楚：

- 实时运行时不重新跑 COLMAP。
- 实时运行时不重新生成 dense 点云。
- PLY 点云不参与实时定位计算，只负责显示。
- 当前默认实时定位不走 SIFT/COLMAP descriptor 匹配。
- 当前默认实时定位靠 AprilTag 地图和 A1088 双目图像。
- A1088 VIO pose 不被写进 COLMAP 当外参。

如果把这套系统比作导航：

- 离线 COLMAP 是提前画好的地图。
- PLY 是地图的三维外观。
- AprilTag 是地图上的路牌。
- A1088 VIO 是脚步计和陀螺仪。
- 实时程序是把路牌和脚步计合起来定位的导航器。

## 当前关键路径

实时入口：

```bash
/home/linux-2004/colmap_room_info/colmap-linux/scripts/a1088_live_preview.py
```

默认 AprilTag 地图：

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/tags/apriltag_map_poses.yaml
```

默认显示点云：

```text
colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
  room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply
```

默认 A1088 原始相机参数：

```text
colmap-linux/data/room_full_180s_20260603_165000/calibration/a1088_cam_param_raw.yaml
```

核心实时定位模块：

```text
colmap-linux/a1088_apriltag_localization.py
colmap-linux/scripts/a1088_live_preview.py
colmap-linux/a1088_stereo_vio_replay.py
colmap-linux/a1088_live_stage3_viewer.py
```

## 离线准备阶段

### 1. 离线房间地图

离线地图来自之前的 A1088 双目数据和 COLMAP 处理结果。当前实时程序不重新建图，
只读取已有 PLY 作为显示背景。

当前默认 PLY 是去噪后的版本：

```text
room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply
```

这个 PLY 只参与显示，不参与实时定位计算。实时定位主要依赖 AprilTag 地图。

### 2. 离线 AprilTag 地图

脚本：

```bash
./colmap-linux/scripts/a1088_build_apriltag_map.py
```

它做的事情：

1. 读取离线 stage2 stereo 数据中的左右目去畸变图像。
2. 读取 COLMAP sparse 结果中的相机位姿。
3. 在离线图像中检测 AprilTag 36h11。
4. 把同一个 tag 角点在多张图像中的观测三角化到 COLMAP map 坐标系。
5. 输出每个 tag 的 4 个 3D 角点、中心、法向、重投影误差和尺度信息。

当前 tag 地图统计：

```text
images_total: 356
images_with_tags: 355
detections_total: 1729
unique_detected_tags: 54
complete_tag_poses: 54
map_units_per_meter: 4.565880168327825
```

`map_units_per_meter` 的含义是：

```text
1 meter = 4.565880168327825 COLMAP map units
```

所以离线点云和轨迹显示都在 COLMAP map unit 中；需要换算成米时，用坐标差除以
`map_units_per_meter`。

## 两种坐标和尺度

这套方案里最容易混淆的是“单位”和“坐标系”。

### 1. 离线地图坐标系

COLMAP 离线建图会生成一个自己的三维坐标系。这个坐标系的原点、方向和单位都是 COLMAP
自己估计出来的。它不是天然等于真实世界的米制坐标。

例如离线点云里的一个点可能是：

```text
x = 3.2
y = -1.5
z = 7.8
```

这些数字表示的是 COLMAP map unit，不是米。

### 2. A1088 VIO 坐标系

A1088 VIO 输出的是设备自己从启动时刻开始估计的运动。它的坐标原点通常接近“设备启动时
所在的位置”，不是离线房间地图的原点。

所以即使 VIO 本身走得比较准，它也可能整体放错到离线地图里。常见表现是：

- 起点不在房间里。
- 轨迹整体旋转了。
- 轨迹高度不对。
- 轨迹比例看起来偏大或偏小。

### 3. `map_units_per_meter`

当前 tag 地图估计出：

```text
map_units_per_meter = 4.565880168327825
```

可以粗略理解为：

```text
现实中 1 米，在这个 COLMAP 地图里约等于 4.56588 个地图单位
```

实时显示时，为了让 VIO 轨迹能画到 PLY 上，程序会把 VIO 的米制平移乘以这个比例，
换成 COLMAP map unit。

### 4. 为什么轨迹可能看起来比例不对

如果出现“现实走了 2 米，点云里看起来只走了 1 米”，通常不是单看一项就能判断。
可能原因包括：

- `map_units_per_meter` 估计不准。
- PLY 和 tag 地图不是同一套离线结果。
- 当前显示 PLY 被额外缩放过。
- VIO 自身尺度和真实米制有偏差。
- `map_from_vio` 被一次质量不好的 tag 修正带偏。

所以排查尺度问题时，要同时看 PLY、tag map、VIO、`corrections.csv` 里的重投影误差。

## 实时运行阶段

### 1. 启动命令

正常运行：

```bash
cd /home/linux-2004/colmap_room_info
./colmap-linux/scripts/a1088_live_preview.py --preview-undistorted
```

建议设备已明确枚举为 `0906:5678` 时加上 USB 预检查：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --require-usb-device 0906:5678
```

只做快速 SDK/定位链路检查，不打开 Open3D：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --headless \
  --sdk-startup-timeout-s 3
```

当前默认每 1 秒尝试一次 AprilTag 修正：

```text
--relocalize-interval-s 1.0
```

如果要一秒两次修正，显式传：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --relocalize-interval-s 0.5
```

### 2. A1088 SDK 数据进入程序

`a1088_live_preview.py` 会启动一个 SDK producer 子进程。子进程负责：

1. 设置 SDK 运行库路径。
2. 加载 `libcarina_vio.so`。
3. 调用 `carina_a1088_init()`。
4. 注册 pose、camera、IMU、VSync、points、event callback。
5. 把最新双目图像和 VIO pose 通过 Unix socket 发回主进程。

主进程收到数据后，继续做预览、反畸变、AprilTag 定位、VIO 对齐和轨迹显示。

如果 SDK 初始化失败，程序会直接退出并写 `summary.txt`，不会继续加载 AprilTag map
或打开 Open3D 空窗口。

可以把 SDK producer 理解成“设备读数员”。它只负责从 A1088 设备里拿图像和位姿，
然后交给主程序。主程序再负责定位和显示。这样做的好处是：如果 SDK 崩了或设备没插好，
主程序能更清楚地知道失败发生在设备层，而不是误以为是 AprilTag 或点云显示的问题。

### 3. 双目图像反畸变

A1088 原始图像是鱼眼/FOV 模型。实时定位前会用：

```text
colmap-linux/data/room_full_180s_20260603_165000/calibration/a1088_cam_param_raw.yaml
```

中的左右目 FOV 内参建立 undistort map，把左右目图像 remap 成用于 tag 检测和 PnP
的图像。

`--preview-undistorted` 只影响你看到的实时预览窗口，也方便判断 tag 是否清晰可见。

为什么要反畸变？

A1088 原始左右目是广角/鱼眼效果，画面边缘会弯。人眼看可能还能理解，但 PnP 这类几何算法
需要“图像上的点”和“真实空间里的点”关系尽量符合相机模型。反畸变就是把弯曲的图像拉正，
让 tag 角点的位置更适合做定位。

### 4. 双目 AprilTag 定位

当前默认 localizer 是：

```text
--localizer apriltag
```

实时定位流程：

1. 在左目去畸变图像中检测 AprilTag。
2. 在右目去畸变图像中检测 AprilTag。
3. 只保留离线 tag 地图中已经有 3D 坐标的 tag ID。
4. 用左目 `2D tag corner -> 3D tag corner` 做 PnP，得到左相机在离线地图中的位姿。
5. 如果右目也看到足够角点，用右目观测和已知双目外参做 joint refinement。
6. 用左右目重投影误差和角点数量判断本次修正是否可靠。

当前不是运行 COLMAP 做匹配；也不是实时 SIFT 建图。COLMAP 只在离线阶段产生地图和
tag 角点坐标。

用更直白的话说：

```text
离线时：已经知道 tag 21 的四个角在房间模型里的 3D 坐标。
实时中：相机看到 tag 21，并检测到它四个角在图像上的 2D 像素坐标。
算法：根据 3D 角点和 2D 角点，反推出相机现在在哪里、朝向哪里。
```

这就是 PnP。PnP 不是建图，它只是“已知地图点，反推相机位置”。

### 5. VIO 到地图的对齐

A1088 VIO 本身输出的是一个 VIO 坐标系下的连续轨迹。这个坐标系和离线 COLMAP map
坐标系不是天然重合的，会有旋转、平移和尺度换算关系。

每次 AprilTag 定位成功时，程序会：

1. 找到时间戳最接近当前图像帧的 A1088 VIO pose。
2. 把 A1088 IMU/body pose 转成左相机 pose。
3. 用 AprilTag PnP 得到的左相机 map 位姿和同一时刻 VIO 左相机位姿，估计
   `map_from_vio`。
4. 后续每个 VIO pose 都通过 `map_from_vio` 投到离线地图坐标系。
5. VIO 平移会乘以 `map_units_per_meter`，从米制尺度换到 COLMAP map unit。

这就是“用 tag 修正 VIO 轨迹”的核心。VIO 提供高频连续运动；AprilTag 提供低频、
有全局地图约束的校正。

可以把这个过程想成：

```text
VIO：我从启动点往前走了 0.8 米，向右转了 10 度。
AprilTag：你现在其实在地图里的这个位置，朝这个方向。
程序：那我就算出 VIO 启动点应该放在地图哪里、旋转多少、按什么比例画。
```

之后 VIO 每来一个新 pose，程序都用这个对齐关系把它画到点云地图上。等下一次 tag 修正成功，
程序会更新这个对齐关系。

## 双目在这里的作用

当前实现不是只用左目。左目用于建立 PnP 初值，右目用于双目一致性检查和 joint
refinement。

这样做的原因：

- 左目作为主相机，和离线地图中的相机位姿约定更清晰。
- 右目能检查左目 PnP 是否和真实双目几何一致。
- 右目参与优化后，可以降低单目 tag 检测误差、误匹配和偶发抖动的影响。
- 默认只有 `TAG_STEREO_LOCK` 会被接受为一次可靠修正。

如果只左目通过，会出现 `TAG_LEFT_LOCK`。默认它不会被当作完整双目修正，除非显式加：

```bash
--allow-left-only-correction
```

为什么不是一开始就只用一个相机？

单目也能通过 tag 算位姿，但单目更容易受角点误差、反光、模糊和误检影响。双目多了一次几何
校验：同一个 tag 在左目和右目里看到的位置，必须和 A1088 两个镜头之间的固定距离、固定方向
匹配。匹配不上时，程序就不轻易相信这次结果。

简单说：

```text
左目负责“我大概在哪里”
右目负责“这个结果从双目几何看是否靠谱”
```

## 状态含义

`corrections.csv` 里的 `status` 是最重要的定位状态。

```text
TAG_STEREO_LOCK
```

左右目 tag 定位和重投影误差都通过，本次修正被接受。

```text
TAG_LEFT_LOCK
```

左目 PnP 通过，但右目角点不足或右目误差没有通过。默认不作为完整双目修正。

```text
NO_TAG_LEFT_PNP
```

左目没有足够的已知 tag 角点做 PnP。常见原因是左目没看到足够 tag、tag 太远、
画面模糊、曝光差，或者看到的 tag 不在离线 tag 地图中。

```text
BAD_TAG_LEFT_PNP
```

左目角点数量够，但 PnP/RANSAC 没解出可靠位姿。常见原因是角点检测错、图像模糊、
离线 tag 地图和当前房间 tag 布局不一致，或相机内参/反畸变不匹配。

```text
BAD_TAG_PNP
```

PnP 有结果，但重投影误差或内点数量没有达到阈值。

```text
SDK_PRODUCER_ERROR
```

SDK 初始化或运行失败，实时定位还没有开始。

## 从人走进房间到屏幕出现轨迹

现场可以按这个故事理解整条链路：

1. 电脑已经有一个离线房间点云，知道房间大概长什么样。
2. 电脑也已经知道墙上每个 AprilTag 在这个点云里的位置。
3. 你插上 A1088，`lsusb` 里出现 `0906:5678`，说明设备被系统识别到了。
4. 你运行 `a1088_live_preview.py --preview-undistorted`。
5. SDK 开始推送左右目图像和 VIO pose。
6. 预览窗口显示左右目画面。
7. 程序把左右目图像反畸变。
8. 程序在左右目图像里找 tag ID 和角点。
9. 程序用 tag 地图算出当前相机在离线点云里的位置。
10. 程序把这一刻的 A1088 VIO pose 和 tag 定位结果对齐。
11. 后续 VIO 轨迹不断被投到点云地图里。
12. Open3D 里显示亮青色轨迹和黄色方向箭头。
13. 每隔一段时间，只要 tag 定位成功，程序就重新修正一次对齐关系。

如果中间任何一步失败，对应的日志会体现在 `summary.txt` 或 `corrections.csv`。

## 输出文件

每次运行会生成一个目录：

```text
colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/
```

里面最重要的文件：

```text
summary.txt
trajectory_map.csv
corrections.csv
```

`summary.txt` 记录本次运行概况：

```text
camera_callbacks
pose_callbacks
corrections
failed_corrections
trajectory_points
sdk_error
```

`corrections.csv` 记录每次 AprilTag 修正尝试，包括：

```text
status
accepted
left_inliers
left_rmse_px
right_checked_points
right_rmse_px
visible_tag_ids
left_tag_corners
right_tag_corners
map_units_per_meter
frame_age_s
pose_dt_s
undistort_s
localize_s
total_s
```

`trajectory_map.csv` 记录已经投到离线地图坐标系的轨迹点：

```text
timestamp,x,y,z,status
```

这里的 `x,y,z` 是 COLMAP map unit，不是米。如果要换成米制距离，坐标差除以
`map_units_per_meter`。

## 三个文件应该怎么读

### 1. 先看 `summary.txt`

这是本次运行的总览。非技术同事只需要先看：

```text
sdk_error
camera_callbacks
pose_callbacks
corrections
trajectory_points
```

判断方法：

- `sdk_error` 为空：SDK 没有报错。
- `camera_callbacks` 大于 0：A1088 图像进来了。
- `pose_callbacks` 大于 0：A1088 VIO pose 进来了。
- `corrections` 大于 0：至少有 tag 修正成功。
- `trajectory_points` 大于 0：轨迹确实被画出来了。

### 2. 再看 `corrections.csv`

这是每次 tag 修正尝试的细节。重点看：

- `status`：本次修正结果。
- `accepted`：是否被接受。
- `visible_tag_ids`：看到了哪些 tag。
- `left_rmse_px`、`right_rmse_px`：重投影误差，越小越好。
- `total_s`：本次修正耗时。

### 3. 最后看 `trajectory_map.csv`

这是最终轨迹点。它适合后续画图、分析路径、高度和速度。

如果 `corrections.csv` 里修正成功很多，但 `trajectory_map.csv` 为空，说明 VIO
轨迹没有成功投到地图上，需要查 `pose_callbacks`、`pose_dt_s` 和对齐逻辑。

## 如何判断一次运行是否正常

先看 summary：

```bash
tail -n +1 colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/summary.txt
```

正常应看到：

```text
sdk_error:
camera_callbacks: 大于 0
pose_callbacks: 大于 0
corrections: 大于 0
trajectory_points: 大于 0
```

再看 corrections：

```bash
python3 - <<'PY'
import csv
from collections import Counter
from pathlib import Path

path = Path("colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/corrections.csv")
rows = list(csv.DictReader(path.open()))
print("attempts", len(rows))
print("status", Counter(row["status"] for row in rows))
print("accepted", sum(row["accepted"] == "1" for row in rows))
for row in rows[-5:]:
    print(row["timestamp"], row["status"], row["visible_tag_ids"], row["total_s"])
PY
```

如果大部分是 `TAG_STEREO_LOCK`，说明 tag 地图、实时图像、双目外参和 VIO 对齐链路基本
跑通。如果大量是 `NO_TAG_LEFT_PNP`，先让左目看到更多 tag，再看画面清晰度。

## 推荐现场操作顺序

第一次现场跑时，建议不要直接拿着设备走完整房间。按下面顺序来，定位问题会快很多。

### 第一步：确认 USB 设备枚举

```bash
lsusb
```

确认出现：

```text
0906:5678 Faraday Technology Corp. FUSB300
```

如果只出现 `1a40:0101 Hub`，说明只看到 hub，还没看到 A1088 主设备。

### 第二步：确认 SDK 能启动

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --headless \
  --sdk-startup-timeout-s 3 \
  --require-usb-device 0906:5678
```

如果这里还报 `carina_a1088_init failed: -1`，先不要查 AprilTag，先查设备权限和线缆。

### 第三步：打开画面但先别走

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --require-usb-device 0906:5678
```

把 A1088 对着贴满 tag 的墙面或角落，先让画面稳定。

### 第四步：看是否出现 `TAG_STEREO_LOCK`

如果终端或 `corrections.csv` 里出现 `TAG_STEREO_LOCK`，说明双目 tag 定位通了。

### 第五步：慢慢移动

先小范围移动 1-2 米，看亮青色轨迹和黄色方向箭头的方向、长度、高度是否大致合理。确认合理后再做完整房间
走动测试。

## 设备和 SDK 检查

插上 A1088 后，`lsusb` 应该至少看到类似：

```text
Bus 002 Device 006: ID 0906:5678 Faraday Technology Corp. FUSB300
```

也可能同时看到：

```text
ID 1a40:0101 Terminus Technology Inc. Hub
```

`1a40:0101` 只是 USB hub，不是 A1088 主设备。真正关键的是 `0906:5678` 这类 SDK
规则里包含的设备。

检查 USB 树：

```bash
lsusb -t
```

检查权限，注意 Bus/Device 编号会随插拔变化：

```bash
ls -l /dev/bus/usb/002/006
```

期望权限类似：

```text
crw-rw-rw-
```

如果权限不对，可以临时测试：

```bash
sudo chmod 666 /dev/bus/usb/002/006
```

udev 规则文件：

```text
/etc/udev/rules.d/99-carina-cpld.rules
carina_SDK_2.5.13/Ubuntu20.04/cpld.rules
```

官方 SDK demo：

```bash
cd /home/linux-2004/colmap_room_info/carina_SDK_2.5.13/Ubuntu20.04/x86_64
./run_a1088.sh
```

如果官方 demo 都拿不到相机参数、SN 或图像，优先排查硬件、权限、供电和线缆。

## 常见问题

### `carina_a1088_init failed: -1`

SDK 初始化失败。优先检查：

- `lsusb` 是否出现 `0906:5678`。
- `/dev/bus/usb/<bus>/<device>` 权限是否为普通用户可读写。
- 是否有其他 A1088 程序占用设备。
- 是否使用 x86_64 SDK 下的 `custom_config.yaml` 和 `database.bin`。
- 线缆是否支持数据传输，设备供电是否稳定。

### 只看到 `1a40:0101 Hub`

系统只识别到 USB hub，没有识别到 A1088 主设备。换线、换 USB 口、确认供电，并用
`dmesg -w` 看插拔时内核日志。

### 轨迹跑到房间外

优先确认三件事必须来自同一套离线结果：

- `apriltag_map_poses.yaml`
- 显示用 dense PLY
- A1088 原始 calibration

如果 tag 地图和 PLY 不是同一次离线地图，坐标系就会错。若 `map_units_per_meter` 和
VIO 的米制尺度不一致，也会表现为轨迹比例不对。

### 延迟很大

看 `corrections.csv` 中的耗时字段：

```text
undistort_s
localize_s
total_s
frame_age_s
```

如果 `undistort_s` 高，说明反畸变耗时大。  
如果 `localize_s` 高，说明 tag 检测/PnP 或旧 SIFT localizer 耗时大。  
如果 Open3D 画面卡但 CSV 耗时不高，说明主要是点云显示压力，可以加大下采样：

```bash
--downsample-voxel 0.05
```

或先用：

```bash
--headless
```

确认定位链路本身是否正常。

### `NO_TAG_LEFT_PNP`

左目可用角点不足。处理顺序：

1. 用 `--preview-undistorted` 看左目是否清晰看到 tag。
2. 让画面里同时出现更多 tag。
3. 看 `visible_tag_ids` 是否为空或很少。
4. 看 `left_tag_corners` 是否小于 `--min-tag-left-corners`。

### `BAD_TAG_LEFT_PNP`

角点数量够但 PnP 不可靠。处理顺序：

1. 检查画面是否运动模糊。
2. 检查 tag 是否反光、遮挡或检测错角。
3. 确认当前房间 tag 布局没有变动。
4. 确认使用的 `apriltag_map_poses.yaml` 来自当前房间离线地图。

## 旧 SIFT/COLMAP descriptor 路线

当前默认不用旧 SIFT 路线。旧路线只作为对比实验保留：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --localizer sift
```

这条路线会加载 COLMAP sparse descriptor map 做 2D-3D 匹配和 PnP，速度慢且更容易受
实时画面质量影响。当前推荐实时主线是 AprilTag 双目定位。

## 后续可扩展方向

当前实时主线已经具备：

- A1088 SDK 实时双目输入。
- 双目反畸变。
- 左右目 AprilTag 检测。
- tag 地图约束的实时定位。
- VIO 轨迹到离线地图的对齐和显示。
- `corrections.csv` 和 `trajectory_map.csv` 留档。

后续可以继续做：

- 把 `--relocalize-interval-s` 调到 0.5 秒并实测 CPU 占用和延迟。
- 对 `map_from_vio` 做滤波，避免单次 tag 抖动造成轨迹跳变。
- 加入 tag 观测置信度，按 tag 数量、角点分布和重投影误差加权。
- 在不运行 COLMAP 的前提下，加入离线导出的 ORB/点云特征索引，用 tag 位姿作为初值做快速局部匹配。
- 在界面里显示当前 tag IDs、高度、俯仰角、速度和定位状态。

这些扩展都应保持运行时不依赖 COLMAP 建图或 COLMAP 命令行。
