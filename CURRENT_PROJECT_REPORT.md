# 当前项目进度报告

更新时间：2026-05-29

## 1. 当前目标

本项目的主线目标是：把原始 ORB-SLAM2 GitHub demo 从“读取离线数据集”推进到“接入 MD-FT62 / A1088 模组，实时拍摄身边环境并获得类似官方 demo 的可视化效果”。

目前保留三类用户侧结果：

1. GitHub 官方 ORB-SLAM2 数据集 demo。
2. A1088 稳定实时 demo：A1088 双目图像进入 ORB-SLAM2，Carina SDK VIO 轨迹并行导出。
3. A1088 VIO-Map Live Demo：ORB-SLAM2 负责地图点、关键帧和 Current Frame，Carina SDK VIO 负责主轨迹和 Viewer 当前相机位姿。

当前最终推荐 demo 是 A1088 VIO-Map Live Demo。它实现：

```text
原 ORB-SLAM2 Viewer / Current Frame 观感基本保留
主轨迹来源从 ORB-SLAM2 视觉轨迹切换为 A1088 / Carina SDK VIO 轨迹
```

## 2. 当前目录和关键文件

项目根目录：

```text
/home/linux-2004/ORB-SLAM2
```

关键目录：

```text
source/                                      ORB-SLAM2 源码和新增 A1088 example
scripts/                                     项目运行脚本
third_party/Carina/carina_SDK_2.5.13         项目内 Carina SDK
deps/Pangolin-build                          本机 Pangolin 构建目录
deps/pangolin-compat                         Pangolin 兼容库
results/                                     运行输出目录
datasets/                                    官方数据集目录
docs/                                        补充文档
```

根目录重要文档：

```text
README.md
PURE_BRANCH_SUMMARY.md
PROJECT_TERMS_AND_PRINCIPLES.md
CURRENT_PROJECT_REPORT.md
A1088_VIO_MAP_LIVE_DEMO.md
BACKUP_SNAPSHOT.md
cmd.txt
```

需要特别注意：当前根目录本身不是有效 git 仓库，执行 `git status` 会失败；`source/` 目录才是一个有效 git 仓库。后续如果要把“根目录文档 + scripts + third_party SDK + source 代码”一起上传为一个干净仓库，需要重新整理 git 根目录或重新初始化仓库。

## 3. 当前状态快照

当前可运行状态已经保存了一个本地快照：

```text
/home/linux-2004/ORB-SLAM2-backups/pure-orb-slam2-a1088-20260529-160007
```

快照说明：

```text
BACKUP_SNAPSHOT.md
```

该快照用于保留当时已跑通的稳定状态，排除项包括：

```text
source/build/
results/
datasets/
CMakeFiles/
```

## 4. GitHub 官方 demo 完整链路

GitHub 官方 demo 使用离线数据集作为输入，不连接 A1088，不调用 Carina SDK。

### 4.1 TUM RGB-D demo 链路

```text
TUM RGB-D 数据集
  -> rgb.txt / depth.txt / associations.txt
  -> source/Examples/RGB-D/rgbd_tum.cc
  -> 读取 RGB 图像、Depth 图像、时间戳
  -> ORB_SLAM2::System
  -> TrackRGBD(rgb, depth, timestamp)
  -> Tracking
      -> ORB 特征提取
      -> RGB-D 深度反投影
      -> 当前帧位姿估计
      -> 局部地图跟踪
  -> LocalMapping
      -> 插入关键帧
      -> 创建和筛选 MapPoint
      -> 局部 Bundle Adjustment
  -> LoopClosing
      -> 回环检测
      -> Sim3 校正
      -> Essential Graph 优化
  -> Viewer / Current Frame
  -> results/tum_rgbd/CameraTrajectory.txt
  -> results/tum_rgbd/KeyFrameTrajectory.txt
```

运行命令：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

### 4.2 官方 stereo demo 链路

```text
KITTI / EuRoC 双目数据集
  -> 左目图像 + 右目图像 + 时间戳
  -> source/Examples/Stereo/stereo_kitti.cc 或 stereo_euroc.cc
  -> ORB_SLAM2::System
  -> TrackStereo(left, right, timestamp)
  -> Tracking / LocalMapping / LoopClosing
  -> Viewer
  -> CameraTrajectory.txt
```

官方 demo 的本质边界：

```text
离线数据集 -> ORB-SLAM2 官方 example -> ORB-SLAM2 自己估计轨迹和地图
```

## 5. A1088 稳定实时 demo 完整链路

脚本：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

入口源码：

```text
source/Examples/Stereo/stereo_carina_a1088.cc
```

输出：

```text
results/carina_a1088_live/CameraTrajectory.txt
results/carina_a1088_live/CarinaSdkVioTrajectory.txt
results/carina_a1088_live/run.log
```

### 5.1 ORB-SLAM2 双目链路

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
  -> StereoRectifier
      -> 读取 source/Examples/Stereo/CarinaA1088.yaml
      -> cv::initUndistortRectifyMap()
      -> cv::remap()
      -> 输出矫正后的左右目图像
  -> ORB_SLAM2::System
  -> TrackStereo(left, right, timestamp)
  -> Tracking / LocalMapping / LoopClosing
  -> ORB-SLAM2 Viewer / Current Frame
  -> CameraTrajectory.txt
```

### 5.2 Carina SDK VIO 并行链路

```text
MD-FT62 / A1088 模组
  -> A1088 双目 + IMU
  -> Carina SDK 内部 VIO
  -> pose callback
      -> 32 个 float
      -> pose[0..15]: T_WB 位姿矩阵
      -> pose[16..18]: velocity
      -> pose[22..24]: gyro bias
      -> pose[25..27]: accel bias
  -> CarinaA1088Capture::OnPose()
  -> SdkPoseBuffer
  -> DrainPoseSamples()
  -> WriteTumPoseLine()
  -> CarinaSdkVioTrajectory.txt
```

IMU 回调：

```text
Carina SDK 内部 VIO
  -> imu callback
      -> imu[0..2]: acceleration
      -> imu[3..5]: gyro
  -> CarinaA1088Capture::OnImu()
  -> SdkImuBuffer
  -> 统计和缓存
```

这个稳定实时 demo 的核心边界：

```text
A1088 实时双目 -> ORB-SLAM2 TrackStereo() -> ORB-SLAM2 地图和 CameraTrajectory.txt
A1088 双目 + IMU -> Carina SDK 内部 VIO -> CarinaSdkVioTrajectory.txt
```

两条轨迹并行导出，没有融合。Carina SDK VIO pose 没有喂给 ORB-SLAM2，IMU 也没有喂给 ORB-SLAM2。

## 6. A1088 VIO-Map Live Demo 完整链路

脚本：

```bash
./scripts/run_a1088_vio_map_live.sh --no-preview
```

输出：

```text
results/a1088_vio_map_live/CameraTrajectory.txt
results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
results/a1088_vio_map_live/run.log
```

这是当前最终推荐 demo。完整链路是：

```text
A1088 实时双目
  -> Carina SDK camera callback
  -> StereoRectifier
  -> ORB-SLAM2 TrackStereo()
  -> ORB-SLAM2 Tracking / LocalMapping / LoopClosing
  -> 生成 ORB-SLAM2 MapPoint / KeyFrame / Current Frame
```

并行地：

```text
A1088 双目 + IMU
  -> Carina SDK 内部 VIO
  -> SDK pose callback
  -> SdkPoseBuffer
  -> 与 ORB-SLAM2 当前位姿做初始坐标对齐
  -> SetViewerCameraPose()
  -> Viewer 当前相机位姿
  -> CameraTrajectory.txt
```

同时保留 ORB-SLAM2 自己估计的轨迹作为对照：

```text
ORB-SLAM2 TrackStereo() 输出位姿
  -> SaveTrajectoryTUM("OrbSlam2CameraTrajectory.txt")
```

A1088 VIO-Map Live Demo 的目标不是让 ORB-SLAM2 真正吸收 IMU，而是让可视化更接近官方 demo：

1. 地图点和关键帧仍由 ORB-SLAM2 生成。
2. Current Frame 仍来自 ORB-SLAM2 Tracking。
3. 主轨迹文件 `CameraTrajectory.txt` 来自 Carina SDK VIO。
4. Viewer 里当前相机 pose 被 SDK VIO 对齐后的 pose 覆盖。

## 7. A1088 VIO-Map Live Demo 坐标对齐原理

ORB-SLAM2 内部常用 `Tcw` 表示从世界坐标到相机坐标的变换：

```text
X_camera = Tcw * X_world
```

SDK pose callback 中当前按 `Twb` 理解，也就是 body/camera 在 SDK world 下的位姿。代码中把它转成：

```text
sdk_twc
```

其中 `Twc` 表示从相机坐标到世界坐标的变换，也可以理解为“相机在世界中的位姿”。

A1088 VIO-Map Live Demo 当前使用第一组同时可用的 ORB 位姿和 SDK 位姿建立刚性对齐：

```text
orb_tcw = slam.TrackStereo(...)
orb_twc = inverse(orb_tcw)
T_orb_sdk = orb_twc * inverse(sdk_twc)
aligned_sdk_twc = T_orb_sdk * sdk_twc
viewer_tcw = inverse(aligned_sdk_twc)
```

公式含义：

1. `sdk_twc` 是 SDK VIO 自己坐标系里的当前位姿。
2. `orb_twc` 是 ORB-SLAM2 地图坐标系里的当前位姿。
3. `T_orb_sdk` 是把 SDK 坐标系转换到 ORB-SLAM2 地图坐标系的变换。
4. 后续每个 SDK VIO pose 都先乘 `T_orb_sdk`，再用于 Viewer 和主轨迹文件。

当前这只是“一次性初始对齐”，还不是严格的多帧标定或融合。

## 8. 核心概念和公式

更完整的名词解释在：

```text
PROJECT_TERMS_AND_PRINCIPLES.md
```

这里列当前项目最常用的概念。

### 8.1 SLAM

SLAM 是同步定位与建图。它同时估计相机在哪里，以及环境地图是什么样。

在 ORB-SLAM2 中，地图主要由：

```text
KeyFrame + MapPoint
```

组成，是稀疏地图，不是稠密三维重建。

### 8.2 VO

VO 是视觉里程计，只依靠图像估计相机运动。VO 容易累计漂移。

### 8.3 VIO

VIO 是视觉惯性里程计，融合相机和 IMU。当前项目中的 VIO 在 Carina SDK 内部完成，ORB-SLAM2 本体仍是双目视觉 SLAM。

### 8.4 IMU

IMU 是惯性测量单元，通常包含：

```text
accelerometer: 加速度
gyroscope: 角速度
```

当前 SDK IMU callback：

```text
imu[0..2] -> acceleration
imu[3..5] -> gyro
```

### 8.5 双目深度

双目深度公式：

```text
Z = fx * B / d
```

也可写成：

```text
Z = bf / d
```

其中：

```text
Z  = 深度
fx = x 方向焦距
B  = 双目基线
bf = baseline * fx
d  = 视差
```

当前 A1088 配置中：

```text
Camera.fx = 225.1632010678388
Camera.bf = 18.93
baseline ~= 18.93 / 225.1632010678388 ~= 0.0841 m
```

### 8.6 位姿和 TUM 轨迹格式

TUM 格式轨迹行：

```text
timestamp tx ty tz qx qy qz qw
```

其中：

```text
timestamp      时间戳
tx ty tz       平移
qx qy qz qw    四元数姿态
```

四元数用于表示三维旋转，比欧拉角更适合连续轨迹和优化。

### 8.7 BA

BA 是 Bundle Adjustment，目标是优化相机位姿和地图点，让重投影误差最小：

```text
minimize sum || x_observed - project(T, X_world) ||^2
```

其中：

```text
x_observed = 图像中观测到的特征点像素坐标
T          = 相机位姿
X_world    = 世界坐标系下的地图点
project()  = 相机投影模型
```

## 9. 当前实现文件清单

A1088 通用封装：

```text
source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc
source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h
source/Examples/Stereo/CarinaA1088/CarinaSdkVioData.h
source/Examples/Stereo/CarinaA1088/StereoFrame.h
source/Examples/Stereo/CarinaA1088/StereoRectifier.cc
source/Examples/Stereo/CarinaA1088/StereoRectifier.h
source/Examples/Stereo/CarinaA1088/RuntimeOptions.cc
source/Examples/Stereo/CarinaA1088/RuntimeOptions.h
source/Examples/Stereo/CarinaA1088.yaml
```

用户侧最新 demo 入口：

```text
scripts/run_a1088_vio_map_live.sh
A1088_VIO_MAP_LIVE_DEMO.md
```

ORB-SLAM2 Viewer pose 覆盖接口：

```text
source/include/System.h
source/src/System.cc
```

新增接口：

```cpp
void SetViewerCameraPose(const cv::Mat &Tcw);
```

它只覆盖 Viewer 当前相机位姿，不会把 pose 喂给 Tracking、LocalMapping、LoopClosing 或 Optimizer。

脚本：

```text
scripts/run_carina_a1088_orbslam2.sh
scripts/run_a1088_vio_map_live.sh
scripts/test_tum_rgbd.sh
scripts/check_env.sh
```

Carina SDK 默认路径：

```text
third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

## 10. 常用运行和验证命令

官方 TUM RGB-D demo：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

A1088 稳定实时 demo：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

A1088 稳定实时 demo，无窗口：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

A1088 VIO-Map Live Demo：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_a1088_vio_map_live.sh --no-preview
```

A1088 VIO-Map Live Demo 无窗口预检：

```bash
cd /home/linux-2004/ORB-SLAM2
CARINA_CHECK_ONLY=1 ./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

构建 A1088 相关 target：

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --parallel "$(nproc)"
```

脚本语法检查：

```bash
bash -n scripts/run_carina_a1088_orbslam2.sh
bash -n scripts/run_a1088_vio_map_live.sh
```

## 11. 当前已验证状态

已经验证过的内容：

```text
ORB-SLAM2 官方 TUM RGB-D demo 可以运行并输出轨迹
A1088 稳定实时 demo 可以连接 SDK 并进入运行链路
A1088 VIO-Map Live Demo target 可以构建
A1088 VIO-Map Live Demo 的 CARINA_CHECK_ONLY 预检可以通过
用户侧脚本的 bash 语法检查可以通过
```

注意：`CARINA_CHECK_ONLY=1` 只验证脚本入口、文件路径、SDK 动态库、USB 设备和参数预检，不代表窗口内轨迹质量已经满足最终效果。真实可视化效果还需要你在桌面环境下运行窗口模式观察。

## 12. 当前已知限制

### 12.1 稳定实时 demo 不是 VIO 后端

`run_carina_a1088_orbslam2.sh` 里 ORB-SLAM2 仍然只使用双目图像。SDK VIO 轨迹只是并行输出。

```text
不是：A1088 VIO -> ORB-SLAM2 后端
而是：A1088 双目 -> ORB-SLAM2，A1088 双目+IMU -> SDK VIO
```

### 12.2 A1088 VIO-Map Live Demo 只是初始对齐，不是真融合

A1088 VIO-Map Live Demo 当前只做一次：

```text
T_orb_sdk = orb_twc * inverse(sdk_twc)
```

这能把 SDK VIO 轨迹大致放进 ORB-SLAM2 地图坐标系，但还没有处理：

```text
相机坐标系和 IMU/body 坐标系外参
SDK 坐标轴定义和 ORB-SLAM2 坐标轴定义差异
时间同步误差
多帧鲁棒对齐
尺度一致性检查
VIO 轨迹漂移和 ORB-SLAM2 地图漂移的冲突
```

### 12.3 ORB-SLAM2 Optimizer 没有使用 SDK VIO

A1088 VIO-Map Live Demo 中 SDK VIO pose 只影响：

```text
Viewer 当前相机位姿
CameraTrajectory.txt
```

它不影响：

```text
Tracking
LocalMapping
LoopClosing
Optimizer
MapPoint 创建
KeyFrame 插入
BA
```

### 12.4 Carina SDK PointsCallback 未使用

SDK 提供了 `PointsCallback(struct carina_points*, ...)`，当前实现为空：

```text
CarinaA1088Capture::PointsCallback(...)
```

后续可以研究 SDK 是否能输出自己的点云或特征点。如果能拿到稳定三维点，可考虑叠加到可视化中，但这仍不等价于 ORB-SLAM2 的 MapPoint。

### 12.5 GitHub 上传策略还需要清理

当前根目录不是有效 git 仓库，而 `source/` 是有效 git 仓库。后续如果要上传完整项目，需要决定：

1. 以根目录重新初始化一个新仓库。
2. 把 `source/` 作为普通子目录纳入新仓库。
3. 清理 build、results、datasets、临时二进制和大文件。
4. 确认 Carina SDK 是否允许随仓库分发。

## 13. 下一步建议

### 13.1 第一优先级：观察 A1088 VIO-Map Live Demo 可视化效果

运行：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_a1088_vio_map_live.sh --no-preview
```

重点观察：

1. Viewer 里是否能看到 ORB-SLAM2 MapPoint。
2. Current Frame 是否有正常 ORB-SLAM2 特征和跟踪标记。
3. 当前相机位姿是否跟随真实移动。
4. 轨迹是否出现明显跳变、反向、尺度不一致或旋转轴错误。
5. `CameraTrajectory.txt` 和 `OrbSlam2CameraTrajectory.txt` 是否都持续增长。

### 13.2 第二优先级：做轨迹对比工具

需要新增一个离线对比脚本，读取：

```text
results/a1088_vio_map_live/CameraTrajectory.txt
results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
```

完成：

```text
时间戳关联
平移轨迹绘图
ATE / RPE 误差估计
首帧对齐和多帧对齐对比
```

ATE 是 Absolute Trajectory Error，用于衡量全局轨迹误差。RPE 是 Relative Pose Error，用于衡量相邻或间隔帧运动误差。

### 13.3 第三优先级：改进 A1088 VIO-Map Live Demo 对齐

当前是一帧刚性对齐。更稳的方案是：

1. 收集多组 `(ORB pose, SDK VIO pose)`。
2. 做时间戳同步。
3. 估计 `T_orb_sdk`，必要时估计 `Sim3`。
4. 验证是否存在固定外参 `T_body_camera`。
5. 记录坐标轴转换和单位假设。

如果 SDK pose 的坐标系是 body/IMU，而 ORB-SLAM2 使用左目 camera frame，那么必须明确：

```text
T_world_camera = T_world_body * T_body_camera
```

否则 Viewer 里的相机姿态可能看起来方向不对。

### 13.4 第四优先级：研究 SDK PointsCallback

需要查看 SDK 头文件和示例，确认 `carina_points` 包含：

```text
点数量
三维点坐标
坐标系定义
是否带置信度
是否和 pose 同时间戳
```

如果可用，可以把 SDK 点云作为单独颜色叠加显示，帮助判断 SDK VIO 的空间结构输出。

### 13.5 第五优先级：统一运行入口

当前有三个 A1088 脚本：

```text
run_carina_a1088_orbslam2.sh
run_a1088_vio_map_live.sh
```

后续可以统一成一个入口：

```bash
./scripts/run_carina_a1088.sh --mode orbslam2
./scripts/run_carina_a1088.sh --mode vio-map-live
```

这样更适合上传和交付。

### 13.6 第六优先级：决定最终技术路线

如果目标只是“用 A1088 实拍环境替代 GitHub 数据集 demo”，稳定实时 demo 已经满足主线。

如果目标是“主轨迹必须来自 A1088 SDK VIO，但还要保留 ORB-SLAM2 地图点和 Current Frame”，继续完善 A1088 VIO-Map Live Demo。

如果目标是“真正让 ORB-SLAM2 后端融合 IMU”，建议评估 ORB-SLAM3、VINS-Fusion 或 OpenVINS。直接把 ORB-SLAM2 改成完整 VIO 后端成本较高，因为要加入 IMU 预积分、bias 状态、重力方向、视觉惯性初始化和新的优化边。

## 14. 推荐当前路线

短期推荐路线：

```text
先把 A1088 VIO-Map Live Demo 打磨到视觉上可稳定演示
再用轨迹对比工具判断 SDK VIO 和 ORB-SLAM2 轨迹差异
最后决定是否继续深挖真 VIO 融合
```

原因是 A1088 VIO-Map Live Demo 最贴近你的目标效果，同时风险低于重写 ORB-SLAM2 后端。

当前下一步最具体的执行项：

1. 在桌面环境运行 `./scripts/run_a1088_vio_map_live.sh --no-preview`。
2. 观察是否有环境 MapPoint、Current Frame 标记和跟随运动的相机。
3. 根据观察结果修正坐标轴、外参和对齐策略。
4. 增加轨迹对比脚本，用数据判断效果，而不是只靠肉眼。
5. 清理仓库结构，为 GitHub 分支上传做准备。
