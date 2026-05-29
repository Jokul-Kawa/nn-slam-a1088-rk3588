# A1088 VIO-Map Live Demo 详细说明

更新时间：2026-05-29

## 1. Demo 名称

当前最终 demo 名称：

```text
A1088 VIO-Map Live Demo
```

中文名：

```text
A1088 VIO 地图实时 Demo
```

这个名称表示：

1. `A1088`：使用 MD-FT62 / A1088 模组作为实时传感器。
2. `VIO`：主轨迹来自 Carina SDK 内部视觉惯性里程计。
3. `Map`：环境点云、关键帧和 Current Frame 来自 ORB-SLAM2。
4. `Live`：输入不是离线数据集，而是模组实时拍摄到的当前环境。

## 2. 最终效果

本 demo 的最终效果是：

```text
A1088 模组实时拍摄身边环境
  -> ORB-SLAM2 Viewer 显示环境 MapPoint、KeyFrame 和当前相机
  -> Current Frame 显示当前图像跟踪状态
  -> CameraTrajectory.txt 输出 Carina SDK VIO 主轨迹
  -> OrbSlam2CameraTrajectory.txt 输出 ORB-SLAM2 对照轨迹
```

用户看到的主要窗口：

1. `Map Viewer`：显示稀疏地图点、关键帧、当前相机位姿和轨迹。
2. `Current Frame`：显示当前图像和 ORB-SLAM2 跟踪标记。

推荐运行时关闭额外左右目预览窗口，让显示负担更低。

## 3. 推荐运行命令

进入项目根目录：

```bash
cd /home/linux-2004/ORB-SLAM2
```

推荐运行：

```bash
./scripts/run_a1088_vio_map_live.sh --no-preview
```

只做预检，不打开窗口：

```bash
CARINA_CHECK_ONLY=1 ./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

无窗口运行：

```bash
./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

显示额外左右目矫正图：

```bash
./scripts/run_a1088_vio_map_live.sh
```

退出方式：

```text
有预览窗口时按 q
任意模式可按 Ctrl-C
```

## 4. 输出文件

默认输出目录：

```text
results/a1088_vio_map_live/
```

主轨迹：

```text
results/a1088_vio_map_live/CameraTrajectory.txt
```

主轨迹来源：

```text
Carina SDK VIO pose
  -> 对齐到 ORB-SLAM2 地图坐标系
  -> 写入 CameraTrajectory.txt
```

ORB-SLAM2 对照轨迹：

```text
results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
```

对照轨迹来源：

```text
ORB-SLAM2 TrackStereo()
  -> SaveTrajectoryTUM()
  -> OrbSlam2CameraTrajectory.txt
```

运行日志：

```text
results/a1088_vio_map_live/run.log
```

轨迹格式为 TUM trajectory 格式：

```text
timestamp tx ty tz qx qy qz qw
```

字段含义：

| 字段 | 含义 |
| --- | --- |
| `timestamp` | 时间戳 |
| `tx ty tz` | 三维平移，表示相机位置 |
| `qx qy qz qw` | 四元数，表示相机姿态 |

## 5. 运行前提

硬件：

```text
MD-FT62 / A1088 模组
Type-C 数据线
PC USB 接口
```

设备枚举要求：

```bash
lsusb | grep '0906:5678'
```

SDK 路径：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

ORB-SLAM2 源码路径：

```text
/home/linux-2004/ORB-SLAM2/source
```

相机配置：

```text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/CarinaA1088.yaml
```

核心配置内容包括：

```text
Camera.fx / Camera.fy / Camera.cx / Camera.cy
Camera.bf
ORBextractor.nFeatures
ORBextractor.scaleFactor
ORBextractor.nLevels
Carina.RectificationMode
```

## 6. 完整链路

### 6.1 双目图像到 ORB-SLAM2 地图

```text
MD-FT62 / A1088 模组
  -> USB 设备 0906:5678
  -> Carina SDK
  -> camera callback
  -> 左目灰度图 img0
  -> 右目灰度图 img1
  -> A1088 图像缓存
      -> 深拷贝左右目图像
      -> 保留最新帧
      -> 统计 received / consumed / dropped
  -> 双目矫正
      -> 读取 CarinaA1088.yaml
      -> OpenCV remap
      -> 输出矫正后的左右目图像
  -> ORB-SLAM2 TrackStereo()
  -> Tracking
      -> ORB 特征提取
      -> 双目匹配
      -> 当前帧位姿估计
      -> 局部地图跟踪
  -> LocalMapping
      -> 插入关键帧
      -> 生成 MapPoint
      -> 局部 Bundle Adjustment
  -> LoopClosing
      -> 回环检测
      -> 图优化校正
  -> Viewer / Current Frame
```

这条链路负责：

1. 生成 ORB-SLAM2 稀疏地图点。
2. 生成 ORB-SLAM2 关键帧。
3. 维护 ORB-SLAM2 Current Frame 显示。
4. 生成 ORB-SLAM2 对照轨迹。

### 6.2 SDK VIO 到主轨迹和 Viewer 当前相机

```text
MD-FT62 / A1088 模组
  -> 双目图像 + IMU
  -> Carina SDK 内部 VIO
  -> pose callback
  -> SDK VIO pose 缓存
  -> 与 ORB-SLAM2 地图坐标系做初始对齐
  -> 写入 CameraTrajectory.txt
  -> 更新 Viewer 当前相机位姿
```

这条链路负责：

1. 产生主轨迹。
2. 让 Viewer 中当前相机位置使用对齐后的 SDK VIO 位姿。
3. 输出 `CameraTrajectory.txt`。

### 6.3 IMU 数据链路

```text
A1088 IMU
  -> Carina SDK
  -> SDK 内部 VIO
  -> imu callback
  -> IMU 统计和缓存
```

当前 demo 不把原始 IMU 数据直接送入 ORB-SLAM2 后端。IMU 由 Carina SDK 内部 VIO 使用。

## 7. 坐标和位姿

ORB-SLAM2 的位姿通常用 `Tcw` 表示：

```text
X_camera = Tcw * X_world
```

其中：

| 符号 | 含义 |
| --- | --- |
| `Tcw` | 世界坐标到相机坐标的变换 |
| `Twc` | 相机坐标到世界坐标的变换 |
| `Twc = inverse(Tcw)` | 从 `Tcw` 得到相机在世界中的位姿 |

Carina SDK VIO pose 在本 demo 中作为 SDK 坐标系下的相机位姿使用：

```text
sdk_twc
```

为了把 SDK VIO 轨迹放进 ORB-SLAM2 地图坐标系，demo 在第一组可用位姿上建立初始对齐：

```text
orb_tcw = TrackStereo(...)
orb_twc = inverse(orb_tcw)
T_orb_sdk = orb_twc * inverse(sdk_twc)
aligned_sdk_twc = T_orb_sdk * sdk_twc
viewer_tcw = inverse(aligned_sdk_twc)
```

每个符号的含义：

| 符号 | 含义 |
| --- | --- |
| `orb_tcw` | ORB-SLAM2 当前帧位姿，世界到相机 |
| `orb_twc` | ORB-SLAM2 当前相机在地图坐标系下的位置 |
| `sdk_twc` | SDK VIO 当前相机在 SDK 坐标系下的位置 |
| `T_orb_sdk` | SDK 坐标系到 ORB-SLAM2 地图坐标系的变换 |
| `aligned_sdk_twc` | 对齐后的 SDK VIO 相机位姿 |
| `viewer_tcw` | 传给 Viewer 用于绘制当前相机的位姿 |

## 8. 双目深度原理

双目相机通过左右图像视差估计深度。

视差：

```text
d = u_left - u_right
```

深度公式：

```text
Z = fx * B / d
```

也可写成：

```text
Z = bf / d
```

其中：

| 符号 | 含义 |
| --- | --- |
| `Z` | 深度 |
| `fx` | x 方向焦距 |
| `B` | 双目基线 |
| `bf` | `baseline * fx` |
| `d` | 视差 |

当前配置中：

```text
Camera.fx = 225.1632010678388
Camera.bf = 18.93
baseline ~= 18.93 / 225.1632010678388 ~= 0.0841 m
```

## 9. 可视化内容

### 9.1 Map Viewer

Map Viewer 显示：

1. ORB-SLAM2 MapPoint。
2. ORB-SLAM2 KeyFrame。
3. 当前相机位姿。
4. 运动轨迹。

在本 demo 中：

```text
MapPoint / KeyFrame 来自 ORB-SLAM2
当前相机位姿来自对齐后的 Carina SDK VIO
```

### 9.2 Current Frame

Current Frame 显示当前图像上的 ORB-SLAM2 跟踪结果。它用于判断当前帧是否有足够特征、是否正在稳定跟踪局部地图。

### 9.3 左右目预览

不加 `--no-preview` 时，会额外显示左右目矫正图：

```text
carina_left_rectified
carina_right_rectified
```

常规演示建议使用：

```bash
./scripts/run_a1088_vio_map_live.sh --no-preview
```

这样保留 Viewer 和 Current Frame，同时减少额外显示开销。

## 10. 当前边界

当前 demo 的定位是：

```text
Carina SDK VIO 主轨迹
ORB-SLAM2 地图点、关键帧和 Current Frame
```

它不是完整的 ORB-SLAM2 VIO 后端。也就是说：

```text
SDK VIO pose 不进入 ORB-SLAM2 Optimizer
原始 IMU 不进入 ORB-SLAM2 IMU 预积分
SDK VIO 不参与 ORB-SLAM2 LocalMapping / LoopClosing 优化
```

当前数据分工是：

```text
A1088 双目图像 -> ORB-SLAM2 地图和 Current Frame
Carina SDK VIO pose -> 主轨迹和 Viewer 当前相机位姿
```

## 11. 运行日志字段

程序运行时会周期性输出统计信息：

```text
frames_received=...
frames_processed=...
frames_dropped=...
processed_fps=...
rectify_ms=...
track_ms=...
preview_ms=...
viewer_pose_ms=...
sdk_vio_poses_received=...
sdk_vio_poses_written=...
sdk_imu_received=...
```

字段含义：

| 字段 | 含义 |
| --- | --- |
| `frames_received` | SDK 收到的图像帧数 |
| `frames_processed` | 实际送入 ORB-SLAM2 的帧数 |
| `frames_dropped` | 未处理就被新帧覆盖的数量 |
| `processed_fps` | 实际处理帧率 |
| `rectify_ms` | 双目矫正平均耗时 |
| `track_ms` | ORB-SLAM2 TrackStereo 平均耗时 |
| `preview_ms` | 左右目预览平均耗时 |
| `viewer_pose_ms` | 更新 Viewer 当前相机位姿耗时 |
| `sdk_vio_poses_received` | SDK VIO pose 收到数量 |
| `sdk_vio_poses_written` | 写入主轨迹的 pose 数量 |
| `sdk_imu_received` | SDK IMU 数据收到数量 |

判断方式：

1. `frames_received` 增长，说明相机图像进入程序。
2. `frames_processed` 增长，说明图像正在进入 ORB-SLAM2。
3. `sdk_vio_poses_received` 增长，说明 SDK VIO 正在输出位姿。
4. `sdk_vio_poses_written` 增长，说明主轨迹正在写入。
5. `frames_dropped` 很高，说明处理速度跟不上输入速度。

## 12. 常见问题

### 12.1 看不到设备

检查：

```bash
lsusb | grep '0906:5678'
```

处理：

1. 翻转 Type-C 方向。
2. 换支持数据传输的 USB 线。
3. 直连 PC USB 口。
4. 重新插拔模组。
5. 检查 udev 权限。

### 12.2 Viewer 点云少

可能原因：

1. 环境纹理少。
2. 光照太暗。
3. 运动太快。
4. 图像模糊。
5. 场景太远导致视差小。

建议：

1. 对准书架、键盘、海报、桌面物体等有纹理区域。
2. 缓慢移动模组。
3. 保持光照充足。
4. 初始化阶段先静止几秒。

### 12.3 Current Frame 卡顿

优先使用：

```bash
./scripts/run_a1088_vio_map_live.sh --no-preview
```

如果仍然卡，用无窗口模式确认处理吞吐：

```bash
timeout --signal=INT 30s ./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

### 12.4 轨迹方向不对或跳变

可能原因：

1. SDK 坐标轴和 ORB-SLAM2 坐标轴定义不同。
2. SDK pose 对应的是 body frame，不是左目 camera frame。
3. 当前只做初始刚性对齐。
4. 相机快速运动导致视觉跟踪或 SDK VIO 输出不稳定。

## 13. 验证清单

运行前：

```bash
cd /home/linux-2004/ORB-SLAM2
lsusb | grep '0906:5678'
CARINA_CHECK_ONLY=1 ./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

运行中：

1. Viewer 能看到 MapPoint。
2. Current Frame 有 ORB-SLAM2 跟踪标记。
3. 移动模组时 Viewer 当前相机随之移动。
4. 终端中 `sdk_vio_poses_written` 持续增长。

运行后：

```bash
ls -lh results/a1088_vio_map_live/
wc -l results/a1088_vio_map_live/CameraTrajectory.txt
wc -l results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
```

期望：

1. `CameraTrajectory.txt` 非空。
2. `OrbSlam2CameraTrajectory.txt` 非空。
3. `run.log` 中没有 SDK 初始化错误。

## 14. 后续完善方向

后续完善聚焦当前最终 demo：

1. 做 SDK VIO 主轨迹和 ORB-SLAM2 对照轨迹的离线对比。
2. 用多帧位姿估计更稳定的坐标对齐关系。
3. 确认 SDK body/camera 坐标系和 ORB-SLAM2 camera 坐标系的外参。
4. 研究 SDK 点云输出是否可以叠加到 Viewer 中。
5. 优化显示性能，降低 Current Frame 和 Viewer 卡顿。
