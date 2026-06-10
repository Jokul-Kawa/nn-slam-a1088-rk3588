# A1088 实时定位显示方案简单版

## 这套方案做什么

用已经做好的离线房间点云当背景地图，实时读取 A1088 的双目图像和 VIO 位姿。
程序通过房间里贴好的 AprilTag 识别自己在离线地图里的位置，然后把 A1088 VIO
轨迹画到点云地图上。现在界面里的路径会用亮青色高亮显示，当前位置方向会用黄色箭头标出。

一句话：

```text
离线地图 + 离线 tag 地图 + 实时 A1088 双目图像/VIO
  -> 实时算出 A1088 在房间地图里的位置
  -> 画出高亮轨迹和当前方向箭头
```

这条链路默认运行时不跑 COLMAP。COLMAP 只用于之前已经完成的离线建图。

## 30 秒解释

可以把这套方案想成一个室内导航：

- 离线点云：提前画好的三维房间地图。
- AprilTag：贴在墙上的固定路牌。
- A1088 双目：实时看到这些路牌的眼睛。
- A1088 VIO：设备自己估计“我刚才怎么走”的连续轨迹。
- 实时程序：把“看到的路牌”和“自己估计的运动”合起来，判断设备在地图里的位置。

为什么不能只用 A1088 VIO？

因为 VIO 知道自己相对起点怎么动，但它不知道这个起点在离线房间点云里的哪个位置。
它就像一个人闭眼走路时记步数：短时间连续，但不知道自己在地图上的准确坐标。

为什么需要 AprilTag？

AprilTag 像房间里的门牌号。相机看到 tag 以后，程序就知道“我看到了 21 号路牌”，
再查离线 tag 地图，就能知道这个路牌在三维房间地图里的位置。

为什么还要 VIO？

Tag 不是每一帧都能稳定看到。VIO 可以在两次 tag 修正之间提供连续轨迹，让屏幕上的
轨迹线不会断断续续。

## 离线阶段准备了什么

离线阶段已经准备好三类东西：

1. 房间点云 PLY  
   用来在 Open3D 里显示房间背景。

2. AprilTag 地图  
   记录每个 tag ID 在离线地图里的 3D 位置。当前识别到 54 个完整 tag。

3. A1088 相机参数  
   用来把左右目鱼眼图反畸变，方便实时检测 tag。

关键文件：

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/tags/apriltag_map_poses.yaml

colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
  room_full_180s_20260603_165000_dense_photometric_glass_reprojected.ply

colmap-linux/data/room_full_180s_20260603_165000/calibration/a1088_cam_param_raw.yaml
```

## 实时阶段怎么跑

正常运行：

```bash
cd /home/linux-2004/colmap_room_info
./colmap-linux/scripts/a1088_live_preview.py --preview-undistorted
```

如果当前 `lsusb` 里能看到：

```text
0906:5678 Faraday Technology Corp. FUSB300
```

可以加 USB 预检查：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --require-usb-device 0906:5678
```

只想快速检查 SDK 是否能启动：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --headless \
  --sdk-startup-timeout-s 3
```

如果要一秒两次 tag 修正：

```bash
./colmap-linux/scripts/a1088_live_preview.py \
  --preview-undistorted \
  --relocalize-interval-s 0.5
```

## 实时链路

程序运行后，内部链路是：

```text
1. A1088 SDK 输出左右目图像和 VIO pose
2. 程序复制最新左右目图像和 pose
3. 左右目图像做反畸变
4. 左右目分别检测 AprilTag
5. 根据 tag ID 查离线 tag 地图里的 3D 角点
6. 用实时 2D 角点和离线 3D 角点算相机位置
7. 用这个位置修正 VIO 到离线地图的对齐关系
8. 把 VIO 轨迹画到离线点云地图上
```

理解重点：

- PLY 点云只负责显示，不负责定位。
- AprilTag 地图负责告诉程序 tag 在离线地图里的位置。
- A1088 VIO 负责提供连续轨迹。
- AprilTag 负责定期把 VIO 拉回正确的地图位置。
- 双目不是摆设：左目先算位姿，右目负责校验和联合优化。

换成更直白的话：

```text
左目：我大概看到 tag 在这里，所以我大概在这个位置。
右目：我也看到了同一个 tag，从双目角度看这个位置是否靠谱。
VIO：两次 tag 修正之间，我继续记录你怎么移动。
```

## 输出在哪里

每次运行会生成：

```text
colmap-linux/output/a1088_live_preview_YYYYMMDD_HHMMSS/
```

重点看三个文件：

```text
summary.txt
corrections.csv
trajectory_map.csv
```

`summary.txt` 看这几个字段：

```text
camera_callbacks   是否收到图像
pose_callbacks     是否收到 VIO pose
corrections        成功修正次数
failed_corrections 失败修正次数
trajectory_points  画出来的轨迹点数量
sdk_error          SDK 是否报错
```

`corrections.csv` 看每次 tag 修正结果。

`trajectory_map.csv` 是最终画在离线地图上的轨迹点。

## 三个输出文件怎么读

先看 `summary.txt`。它像体检报告，告诉你设备和程序有没有跑起来：

- `sdk_error` 为空：SDK 没报错。
- `camera_callbacks` 大于 0：相机图像进来了。
- `pose_callbacks` 大于 0：VIO 位姿进来了。
- `corrections` 大于 0：tag 修正成功过。
- `trajectory_points` 大于 0：轨迹已经产生。

再看 `corrections.csv`。它像每次定位考试的成绩单：

- `TAG_STEREO_LOCK`：最好，左右目都通过。
- `NO_TAG_LEFT_PNP`：左目可用 tag 太少。
- `BAD_TAG_LEFT_PNP`：tag 角点够，但算出来不可靠。
- `total_s`：这次修正花了多久。

最后看 `trajectory_map.csv`。它是最终路径表，后续可以用来画轨迹、看高度、看走了多远。

## 最重要的状态

```text
TAG_STEREO_LOCK
```

最好状态。左右目 tag 定位都通过，本次修正可信。

```text
TAG_LEFT_LOCK
```

左目通过，右目没有完整通过。默认不作为完整双目修正。

```text
NO_TAG_LEFT_PNP
```

左目看到的可用 tag 角点太少，算不出位置。通常是画面里 tag 太少、太远、太糊，
或者看到的 tag 不在离线 tag 地图里。

```text
BAD_TAG_LEFT_PNP
```

角点数量够，但 PnP 解不稳定。通常是角点检测错、画面糊、tag 反光，或者 tag 地图
和当前房间布局不一致。

```text
SDK_PRODUCER_ERROR
```

A1088 SDK 没启动成功，实时定位还没开始。

## 正常跑通应该长什么样

一个比较正常的运行结果应该是：

```text
summary.txt:
  sdk_error: 空
  camera_callbacks: 持续增加
  pose_callbacks: 持续增加
  corrections: 大于 0
  trajectory_points: 大于 0

corrections.csv:
  经常出现 TAG_STEREO_LOCK

Open3D 窗口:
  能看到房间点云
  能看到亮青色轨迹和黄色方向箭头
```

如果只看到画面但没有轨迹，多半是 tag 定位没有成功。
如果连画面都没有，多半是 SDK 或 USB 设备问题。
如果轨迹有但跑到房间外，多半是地图、tag 地图、尺度或对齐关系不一致。

## 设备检查

插上 A1088 后，先看：

```bash
lsusb
```

关键是要看到类似：

```text
0906:5678 Faraday Technology Corp. FUSB300
```

如果只看到：

```text
1a40:0101 Terminus Technology Inc. Hub
```

说明只识别到 USB hub，没有识别到 A1088 主设备。

如果 SDK 报：

```text
carina_a1088_init failed: -1
```

按顺序查：

1. `lsusb` 有没有 `0906:5678`。
2. `/dev/bus/usb/<bus>/<device>` 权限是否可读写。
3. 是否有其他 A1088 程序占用设备。
4. USB 线是否是数据线。
5. 是否直接插电脑 USB3 口。

这里要注意：

```text
1a40:0101 Terminus Technology Inc. Hub
```

这个只是 hub，不是 A1088 主设备。看到它只能说明 USB hub 被识别了，不能说明 A1088
相机核心已经正常工作。

```text
0906:5678 Faraday Technology Corp. FUSB300
```

这个才是当前最关键的 A1088/FUSB300 设备。

## 怎么快速判断跑通了

运行后，如果 `summary.txt` 里满足：

```text
sdk_error: 空
camera_callbacks: 大于 0
pose_callbacks: 大于 0
corrections: 大于 0
trajectory_points: 大于 0
```

并且 `corrections.csv` 里能看到：

```text
TAG_STEREO_LOCK
```

就说明实时定位链路基本跑通了。

## 当前方案的核心思路

不要让 VIO 单独决定轨迹在地图里的位置。VIO 很适合提供连续运动，但它自己的坐标系
不等于离线地图坐标系。

所以当前方案是：

```text
VIO 负责连续和平滑
AprilTag 负责全局定位和纠偏
离线点云负责显示背景
```

这样可以在不实时运行 COLMAP 的情况下，把 A1088 的实时轨迹画到已有房间地图里。

## 最容易混淆的点

### PLY 是地图背景，不是定位算法

PLY 点云只是让你看见房间长什么样。实时定位不是拿当前画面去和 PLY 点云直接匹配。
真正用来定位的是 AprilTag 地图。

### COLMAP 不在实时阶段运行

COLMAP 已经在离线阶段完成了建图。实时阶段不重新跑 COLMAP，所以速度更快，也更稳定。

### VIO 准，不等于放到地图里就准

VIO 可能能比较准确地记录自己走了多远，但它的坐标系和离线点云地图坐标系不是同一个。
AprilTag 修正就是为了解决“把 VIO 放到地图里的正确位置”这个问题。

### 轨迹单位默认是 COLMAP map unit

`trajectory_map.csv` 里的坐标是为了画到 PLY 上，默认是 COLMAP map unit。要换成米，
需要结合 `map_units_per_meter`。
