# ORB-SLAM2 + Carina A1088 Pure 分支说明

更新时间：2026-05-29

## 1. 文档范围

本文件只说明两类 demo：

1. GitHub 官方 ORB-SLAM2 demo。
2. 当前 A1088 最新 demo：`ORB-SLAM2 stereo SLAM + Carina SDK VIO 并行轨迹`。

## 2. GitHub 官方 Demo

GitHub 官方 demo 使用离线数据集作为输入，不连接 A1088，不调用 Carina SDK。

### 2.1 TUM RGB-D Demo 链路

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
      -> ORB 特征提取
      -> 深度图生成 3D 点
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
  -> Viewer / Current Frame
  -> CameraTrajectory.txt
  -> KeyFrameTrajectory.txt
```

### 2.2 官方 Stereo Demo 链路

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

官方 demo 的共同边界：

```text
离线数据集 -> ORB-SLAM2 官方 example -> ORB-SLAM2 轨迹
```

## 3. A1088 最新 Demo

A1088 最新 demo 使用 MD-FT62 / A1088 模组实时采集当前环境，同时输出两条轨迹：

```text
ORB-SLAM2 stereo SLAM 轨迹:
  results/carina_a1088_live/CameraTrajectory.txt

Carina SDK VIO 轨迹:
  results/carina_a1088_live/CarinaSdkVioTrajectory.txt
```

这两条轨迹是并行结果，没有融合。

### 3.1 链路 A：A1088 实时双目到 ORB-SLAM2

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

## 4. 两个 Demo 的核心区别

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
| 可视化对象 | 离线数据集回放 | 模组实时拍到的当前环境 |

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

## 6. 关键路径

```text
/home/linux-2004/ORB-SLAM2
  source/                                      ORB-SLAM2 源码
  source/Examples/RGB-D/rgbd_tum.cc            官方 TUM RGB-D demo 入口
  source/Examples/Stereo/stereo_kitti.cc       官方 KITTI stereo demo 入口
  source/Examples/Stereo/stereo_euroc.cc       官方 EuRoC stereo demo 入口
  source/Examples/Stereo/stereo_carina_a1088.cc
  source/Examples/Stereo/CarinaA1088/
  source/Examples/Stereo/CarinaA1088.yaml
  scripts/test_tum_rgbd.sh
  scripts/run_carina_a1088_orbslam2.sh
  third_party/Carina/carina_SDK_2.5.13
  results/tum_rgbd
  results/carina_a1088_live
  docs/carina-a1088-demo.md
  PURE_BRANCH_SUMMARY.md
```

项目内 Carina SDK 默认路径：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

## 7. 常用命令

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

构建 A1088 入口和单元测试：

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target stereo_carina_a1088 carina_a1088_unit_tests --parallel "$(nproc)"
```

运行 A1088 单元测试：

```bash
export LD_LIBRARY_PATH="/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build:/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:${LD_LIBRARY_PATH:-}"
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

## 8. 输出文件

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

## 9. 上传边界

建议上传到 pure 分支的稳定内容：

```text
source/
scripts/
docs/
third_party/Carina/carina_SDK_2.5.13
README.md
cmd.txt
PURE_BRANCH_SUMMARY.md
CLAUDE.md
```

建议排除运行产物和离线数据：

```text
source/build/
results/
datasets/
CMakeFiles/
```

`third_party/Carina/carina_SDK_2.5.13` 是第三方厂商 SDK。公开仓库中保留该目录前，需要确认 SDK 授权允许公开分发。

## 10. 当前状态快照

当前可运行状态已做本地快照：

```text
/home/linux-2004/ORB-SLAM2-backups/pure-orb-slam2-a1088-20260529-160007
```

快照说明：

```text
BACKUP_SNAPSHOT.md
```

## 11. A1088 VIO-Map Live Demo

A1088 VIO-Map Live Demo 用于实现“保留原 ORB-SLAM2 可视化效果，但主轨迹换成 A1088 SDK VIO”的目标：

```text
A1088 实时双目 -> ORB-SLAM2 -> MapPoint / KeyFrame / Current Frame
A1088 双目 + IMU -> Carina SDK VIO -> Viewer 当前相机位姿 + CameraTrajectory.txt
```

运行：

```bash
./scripts/run_a1088_vio_map_live.sh --no-preview
```

输出：

```text
results/a1088_vio_map_live/CameraTrajectory.txt
results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
results/a1088_vio_map_live/run.log
```

其中：

1. `CameraTrajectory.txt`：Carina SDK VIO pose，经过一次初始对齐后写入 ORB-SLAM2 地图坐标系。
2. `OrbSlam2CameraTrajectory.txt`：ORB-SLAM2 自己的轨迹，作为辅助对照。

ORB-SLAM2 没有融合 IMU；SDK VIO pose 用于显示当前相机和主轨迹输出。
