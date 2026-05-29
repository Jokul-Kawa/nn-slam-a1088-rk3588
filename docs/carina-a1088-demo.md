# Carina A1088 / MD-FT62 Demo 说明

更新时间：2026-05-29

## 1. 文档范围

本文件只说明两类 demo：

1. GitHub 官方 ORB-SLAM2 demo。
2. A1088 最新 demo：`ORB-SLAM2 stereo SLAM + Carina SDK VIO 并行轨迹`。

## 2. GitHub 官方 Demo 链路

TUM RGB-D demo：

```text
TUM RGB-D 数据集
  -> rgb.txt / depth.txt / associations.txt
  -> Examples/RGB-D/rgbd_tum.cc
  -> 读取 RGB 图像
  -> 读取 Depth 图像
  -> 读取时间戳
  -> ORB_SLAM2::System
  -> TrackRGBD(rgb, depth, timestamp)
  -> Tracking
  -> LocalMapping
  -> LoopClosing
  -> Viewer / Current Frame
  -> CameraTrajectory.txt
  -> KeyFrameTrajectory.txt
```

Stereo demo：

```text
KITTI / EuRoC 双目数据集
  -> 左目图片 + 右目图片 + 时间戳
  -> Examples/Stereo/stereo_kitti.cc 或 stereo_euroc.cc
  -> ORB_SLAM2::System
  -> TrackStereo(left, right, timestamp)
  -> Tracking / LocalMapping / LoopClosing
  -> Viewer
  -> CameraTrajectory.txt
```

官方 demo 的边界：

```text
离线数据集 -> ORB-SLAM2 官方 example -> ORB-SLAM2 轨迹
```

## 3. A1088 最新 Demo 链路

### 3.1 链路 A：实时双目到 ORB-SLAM2

```text
MD-FT62 / A1088 模组
  -> USB 设备 0906:5678
  -> Carina SDK V2.5.13
  -> carina_a1088_init()
  -> carina_a1088_start()
  -> camera callback
  -> 左目灰度图 img0
  -> 右目灰度图 img1
  -> CarinaA1088Capture::OnCamera()
  -> StereoFrameBuffer
      -> 深拷贝左右目图像
      -> 保存最新帧
      -> 统计 received / consumed / dropped
  -> stereo_carina_a1088.cc 主循环
  -> StereoRectifier
      -> 读取 CarinaA1088.yaml
      -> 执行 opencv_rectify
      -> 输出矫正后的左右目图像
  -> ORB_SLAM2::System
  -> TrackStereo(left, right, timestamp)
  -> Tracking
      -> ORB 特征提取
      -> 双目匹配
      -> 位姿估计
      -> 跟踪局部地图
  -> LocalMapping
      -> 插入关键帧
      -> 局部 BA
      -> 地图点维护
  -> LoopClosing
      -> 回环检测
      -> Sim3 校正
      -> Essential Graph 优化
  -> ORB-SLAM2 Viewer / Current Frame
  -> CameraTrajectory.txt
```

### 3.2 链路 B：Carina SDK VIO 到单独轨迹

```text
MD-FT62 / A1088 模组
  -> A1088 双目 + IMU
  -> Carina SDK V2.5.13 内部 VIO
  -> pose callback
      -> 32 个 float
      -> 0-15: T_WB 位姿矩阵
      -> 16-18: velocity
      -> 22-24: gyro bias
      -> 25-27: accel bias
  -> CarinaA1088Capture::OnPose()
  -> SdkPoseBuffer
      -> 深拷贝 pose
      -> 按顺序缓存
      -> 统计 pose received / consumed / dropped
  -> stereo_carina_a1088.cc 主循环
  -> DrainPoseSamples()
  -> WriteTumPoseLine()
      -> timestamp tx ty tz qx qy qz qw
  -> CarinaSdkVioTrajectory.txt
```

IMU 回调链路：

```text
Carina SDK 内部 VIO
  -> imu callback
      -> 6 个 float
      -> 0-2: acceleration
      -> 3-5: gyro
  -> CarinaA1088Capture::OnImu()
  -> SdkImuBuffer
      -> 深拷贝 IMU
      -> 统计 imu received / consumed / dropped
```

IMU 数据只进入 SDK VIO 链路和本地统计，不进入 ORB-SLAM2。

## 4. 对照表

| 项目 | GitHub 官方 demo | A1088 最新 demo |
| --- | --- | --- |
| 输入 | TUM / KITTI / EuRoC 离线数据集 | MD-FT62 / A1088 实时双目图像 |
| 是否连接 A1088 | 否 | 是 |
| 是否调用 Carina SDK | 否 | 是 |
| ORB-SLAM2 入口 | `TrackRGBD()` 或 `TrackStereo()` | `TrackStereo()` |
| ORB-SLAM2 核心算法 | 官方 Tracking / LocalMapping / LoopClosing | 同官方 Tracking / LocalMapping / LoopClosing |
| ORB-SLAM2 轨迹 | `CameraTrajectory.txt` | `CameraTrajectory.txt` |
| 关键帧轨迹 | TUM RGB-D demo 输出 `KeyFrameTrajectory.txt` | A1088 入口不额外保存关键帧轨迹 |
| SDK VIO 轨迹 | 无 | `CarinaSdkVioTrajectory.txt` |
| 轨迹来源 | ORB-SLAM2 | ORB-SLAM2 + Carina SDK VIO 两个来源 |

## 5. 核心边界

```text
GitHub 官方 demo:
  数据集 -> ORB-SLAM2 -> ORB-SLAM2 轨迹

A1088 最新 demo:
  A1088 实时双目 -> ORB-SLAM2 -> ORB-SLAM2 轨迹
  A1088 双目 + IMU -> Carina SDK VIO -> SDK VIO 轨迹
```

A1088 最新 demo 没有把 ORB-SLAM2 改造成 VIO 后端：

1. SDK VIO pose 不喂给 ORB-SLAM2。
2. IMU 不喂给 ORB-SLAM2。
3. ORB-SLAM2 的 Tracking、LocalMapping、LoopClosing、Optimizer 保持原有职责。
4. Carina SDK VIO 轨迹只作为并行结果导出。

## 6. 运行命令

官方 TUM RGB-D demo：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

A1088 最新 demo，保留 ORB-SLAM2 Viewer，关闭额外左右目预览：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

A1088 最新 demo，无窗口运行：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

## 7. 输出文件

官方 TUM RGB-D demo：

```text
results/tum_rgbd/CameraTrajectory.txt
results/tum_rgbd/KeyFrameTrajectory.txt
```

A1088 最新 demo：

```text
results/carina_a1088_live/CameraTrajectory.txt
results/carina_a1088_live/CarinaSdkVioTrajectory.txt
results/carina_a1088_live/run.log
```
