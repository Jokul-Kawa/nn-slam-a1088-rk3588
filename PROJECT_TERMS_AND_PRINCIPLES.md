# 项目名词、概念、公式和原理说明

更新时间：2026-05-29

## 1. 文档目的

这份文档解释当前项目中实际用到的名词、概念、公式和工作原理。它不是通用 SLAM 教材，而是围绕本仓库里的两类 demo 展开：

1. GitHub 官方 ORB-SLAM2 demo：读取 TUM / KITTI / EuRoC 等离线数据集，输出 ORB-SLAM2 轨迹。
2. A1088 最新 demo：通过 Carina SDK 连接 MD-FT62 / A1088 模组，实时采集双目图像，运行 ORB-SLAM2 stereo SLAM，同时导出 Carina SDK VIO 轨迹。

当前项目最重要的边界是：

```text
A1088 实时双目 -> ORB-SLAM2 TrackStereo() -> CameraTrajectory.txt
A1088 双目 + IMU -> Carina SDK 内部 VIO -> CarinaSdkVioTrajectory.txt
```

这两条轨迹是并行输出。当前没有把 IMU 喂给 ORB-SLAM2，也没有把 Carina SDK VIO pose 喂给 ORB-SLAM2。

## 2. 项目级名词

### 2.1 ORB-SLAM2

ORB-SLAM2 是一个视觉 SLAM 系统，支持单目、双目和 RGB-D 输入。它的核心目标是：从相机图像中估计相机运动轨迹，并构建稀疏三维地图。

本项目中 ORB-SLAM2 的源码位于：

```text
source/
```

核心模块包括：

| 名词 | 含义 | 本项目位置 |
| --- | --- | --- |
| `System` | ORB-SLAM2 的总入口，负责初始化 Tracking、LocalMapping、LoopClosing、Viewer 等线程 | `source/include/System.h` |
| `Tracking` | 每来一帧图像就估计当前相机位姿 | `source/include/Tracking.h` |
| `LocalMapping` | 维护局部地图、插入关键帧、做局部 BA | `source/src/LocalMapping.cc` |
| `LoopClosing` | 检测回环并修正累计漂移 | `source/src/LoopClosing.cc` |
| `Viewer` | Pangolin 可视化窗口，显示地图点、关键帧和相机位姿 | `source/src/Viewer.cc` |
| `MapPoint` | 地图中的三维点 | `source/include/MapPoint.h` |
| `KeyFrame` | 被选作地图约束的关键帧 | `source/include/KeyFrame.h` |

### 2.2 GitHub 官方 demo

GitHub 官方 demo 指 ORB-SLAM2 原项目自带的 example。它们从离线数据集读取图像和时间戳，不连接 A1088，也不调用 Carina SDK。

本项目中常用的官方 demo 是：

```text
source/Examples/RGB-D/rgbd_tum.cc
source/Examples/Stereo/stereo_kitti.cc
source/Examples/Stereo/stereo_euroc.cc
```

典型链路：

```text
离线数据集 -> example 读取图像和时间戳 -> ORB_SLAM2::System
  -> TrackRGBD() 或 TrackStereo()
  -> Tracking / LocalMapping / LoopClosing
  -> CameraTrajectory.txt / KeyFrameTrajectory.txt
```

### 2.3 A1088 最新 demo

A1088 最新 demo 是本项目新增的实时入口，用 MD-FT62 / A1088 模组代替离线数据集，让 ORB-SLAM2 处理现实环境中的实时双目图像。

主要入口和配置：

```text
source/Examples/Stereo/stereo_carina_a1088.cc
source/Examples/Stereo/CarinaA1088/
source/Examples/Stereo/CarinaA1088.yaml
scripts/run_carina_a1088_orbslam2.sh
```

它输出两条轨迹：

```text
results/carina_a1088_live/CameraTrajectory.txt
results/carina_a1088_live/CarinaSdkVioTrajectory.txt
```

`CameraTrajectory.txt` 来自 ORB-SLAM2 `TrackStereo()`。

`CarinaSdkVioTrajectory.txt` 来自 Carina SDK 的 pose callback。

### 2.4 MD-FT62 / A1088 模组

MD-FT62 是耀宇 / Mesiontech 的一个模组形态。当前项目中重点关注的是其中的 A1088 芯片和双目摄像头能力。

在 PC 上运行 demo 时，脚本会检查 USB 设备：

```text
0906:5678
```

如果找不到设备，常见原因包括 Type-C 正反方向、USB 线材、USB 口供电、udev 权限或 SDK 初始化失败。

### 2.5 Carina SDK

Carina SDK 是厂商提供的二进制 SDK，用来和 A1088 模组通信、获取图像、IMU、SDK 内部 VIO pose 等数据。

当前项目内的默认 SDK 路径：

```text
third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

A1088 demo 里实际调用的 SDK 函数包括：

```text
carina_a1088_init()
carina_a1088_start()
carina_a1088_resume()
carina_a1088_pause()
carina_a1088_stop()
carina_a1088_release()
carina_a1088_is_device_connect()
```

这些调用封装在：

```text
source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc
```

### 2.6 Pure 分支

Pure 分支是当前准备上传的干净状态。它只保留两类稳定内容：

1. GitHub 官方 ORB-SLAM2 demo。
2. 当前 A1088 最新 demo：实时双目跑 ORB-SLAM2，同时导出 Carina SDK VIO 轨迹。

## 3. SLAM、VO、VIO、IMU

### 3.1 SLAM

SLAM 是 `Simultaneous Localization and Mapping`，中文通常叫“同步定位与建图”。

它解决两个问题：

1. 定位：相机或机器人现在在哪里。
2. 建图：周围环境长什么样。

“同步”的意思是：定位需要地图，建图又需要知道相机位置，所以系统要边运动边估计这两件事。

在 ORB-SLAM2 里，地图不是稠密三维模型，而是稀疏地图，主要由关键帧和地图点组成。

### 3.2 VO

VO 是 `Visual Odometry`，中文叫“视觉里程计”。

它只依靠视觉输入估计相机相对运动。例如从第 1 帧到第 2 帧、从第 2 帧到第 3 帧，逐步估计相机移动。

VO 的问题是容易累计漂移。走得越久，误差可能越大。

ORB-SLAM2 比普通 VO 多了局部建图和回环检测，所以它是 SLAM，不只是 VO。

### 3.3 VIO

VIO 是 `Visual-Inertial Odometry`，中文叫“视觉惯性里程计”。

它融合两类传感器：

1. 视觉：相机图像。
2. 惯性：IMU 的加速度和角速度。

VIO 的优势是：

1. 运动快、图像模糊、纹理少时，IMU 能提供短时间运动约束。
2. IMU 对旋转变化很敏感，可以帮助估计姿态。
3. 视觉能修正 IMU 的积分漂移。

当前项目中有 VIO，但 VIO 在 Carina SDK 内部完成。ORB-SLAM2 本身仍然只使用双目图像。

### 3.4 IMU

IMU 是 `Inertial Measurement Unit`，中文叫“惯性测量单元”。

常见 IMU 包含：

| 传感器 | 英文 | 测量内容 | 单位 |
| --- | --- | --- | --- |
| 加速度计 | accelerometer | 三个轴向的线加速度 | m/s^2 |
| 陀螺仪 | gyroscope | 三个轴向的角速度 | rad/s 或 deg/s |

Carina SDK 给当前项目的 IMU callback 是 6 个 float：

```text
imu[0..2] -> acceleration
imu[3..5] -> gyro
```

当前项目只是接收和统计这些 IMU 数据，不把它送进 ORB-SLAM2。

### 3.5 Bias

Bias 是传感器零偏。理想情况下，设备静止时加速度计和陀螺仪应该输出稳定值；实际传感器会有偏差。

VIO 里常见两种 bias：

```text
gyro bias  -> 陀螺仪零偏
accel bias -> 加速度计零偏
```

Carina SDK pose callback 的 32 个 float 中：

```text
pose[22..24] -> gyro bias
pose[25..27] -> accel bias
```

这些 bias 是 SDK 内部 VIO 的估计结果，目前只缓存和统计，不进入 ORB-SLAM2。

### 3.6 Odometry

Odometry 是“里程计”。它表示通过传感器连续估计运动轨迹。

视觉里程计用图像估计轨迹，惯性里程计用 IMU 积分估计轨迹，视觉惯性里程计融合图像和 IMU 估计轨迹。

## 4. 相机、双目和标定

### 4.1 图像帧

一帧图像是某个时刻相机看到的二维像素矩阵。

当前 A1088 demo 中，SDK camera callback 给出左右目灰度图：

```text
img0 -> 左目图像
img1 -> 右目图像
```

代码中包装成 OpenCV 矩阵：

```text
CV_8UC1
```

含义是：

| 字段 | 含义 |
| --- | --- |
| `CV_8U` | 每个像素是 8-bit unsigned integer，范围 0 到 255 |
| `C1` | 单通道，也就是灰度图 |

### 4.2 双目相机

双目相机有两个相机，通常叫左目和右目。两个相机之间有固定距离，这个距离叫基线。

双目能估计深度的核心原因是：同一个空间点在左图和右图里的横向位置不同，这个差值叫视差。

### 4.3 Baseline

Baseline 是双目相机左右目光心之间的距离，中文叫“基线”。

基线越大，同样深度下产生的视差越明显，远距离深度估计通常更容易。但基线太大也会增加近距离匹配难度。

ORB-SLAM2 配置里通常不直接写 baseline，而是写：

```text
Camera.bf
```

它表示：

```text
bf = baseline * fx
```

当前 A1088 配置中：

```text
Camera.fx = 225.1632010678388
Camera.bf = 18.93
```

所以可反推出近似基线：

```text
baseline = bf / fx
baseline = 18.93 / 225.1632010678388
baseline ≈ 0.0841 m
```

也就是约 8.4 cm。这个值取决于当前配置和标定结果。

### 4.4 Camera Intrinsics

Camera intrinsics 是相机内参，描述三维相机坐标如何投影到二维像素坐标。

常见参数：

| 参数 | 含义 |
| --- | --- |
| `fx` | x 方向焦距，单位是像素 |
| `fy` | y 方向焦距，单位是像素 |
| `cx` | 主点 x 坐标 |
| `cy` | 主点 y 坐标 |

内参矩阵通常写成：

```text
K = [ fx  0  cx
       0 fy  cy
       0  0   1 ]
```

三维点从相机坐标投影到像素坐标的基本公式：

```text
u = fx * X / Z + cx
v = fy * Y / Z + cy
```

其中：

| 符号 | 含义 |
| --- | --- |
| `(X, Y, Z)` | 点在相机坐标系下的位置 |
| `(u, v)` | 点在图像上的像素坐标 |
| `Z` | 深度，也就是点到相机前方的距离 |

当前 A1088 配置：

```text
Camera.fx = 225.1632010678388
Camera.fy = 225.0436914827571
Camera.cx = 324.2067547192306
Camera.cy = 241.0005548099031
Camera.width = 640
Camera.height = 480
```

### 4.5 Distortion

Distortion 是镜头畸变。真实镜头不是理想针孔模型，图像边缘可能弯曲或拉伸。

ORB-SLAM2 / OpenCV 常用畸变参数：

| 参数 | 含义 |
| --- | --- |
| `k1, k2, k3` | 径向畸变参数 |
| `p1, p2` | 切向畸变参数 |

当前 A1088 配置里这些值为 0：

```text
Camera.k1 = 0.0
Camera.k2 = 0.0
Camera.p1 = 0.0
Camera.p2 = 0.0
Camera.k3 = 0.0
```

这表示当前配置按“已经无畸变或畸变可忽略”的方式给 ORB-SLAM2 使用。

### 4.6 Rectification

Rectification 是双目矫正。

理想双目匹配希望同一个空间点在左图和右图中位于同一水平线。这样匹配时只需要沿 x 方向搜索，不需要在二维区域里搜索。

当前 A1088 demo 的矫正方式由配置项决定：

```text
Carina.RectificationMode: "opencv_rectify"
```

代码使用 OpenCV：

```text
cv::initUndistortRectifyMap()
cv::remap()
```

相关矩阵：

| 名称 | 含义 |
| --- | --- |
| `LEFT.K` / `RIGHT.K` | 左右目原始内参 |
| `LEFT.D` / `RIGHT.D` | 左右目畸变参数 |
| `LEFT.R` / `RIGHT.R` | 矫正旋转 |
| `LEFT.P` / `RIGHT.P` | 矫正后的投影矩阵 |

### 4.7 Disparity

Disparity 是视差。对双目图像中的同一个空间点：

```text
disparity = u_left - u_right
```

其中 `u_left` 是左图横坐标，`u_right` 是右图横坐标。

ORB-SLAM2 在 `Frame::ComputeStereoMatches()` 里通过左右图 ORB 描述子匹配和局部窗口相关性搜索得到右目匹配位置，然后计算：

```text
depth = bf / disparity
```

### 4.8 双目深度公式

双目深度的核心公式：

```text
Z = fx * B / d
```

也可以写成：

```text
Z = bf / d
```

其中：

| 符号 | 含义 |
| --- | --- |
| `Z` | 深度 |
| `fx` | x 方向焦距 |
| `B` | baseline，左右目基线 |
| `bf` | `baseline * fx` |
| `d` | disparity，视差 |

直观理解：

1. 越近的物体，左右图位置差越大，视差 `d` 越大。
2. 越远的物体，左右图位置差越小，视差 `d` 越小。
3. 当 `d` 很小时，深度误差会被放大，所以远距离深度更不稳定。

### 4.9 RGB-D

RGB-D 指 RGB 图像加深度图。TUM RGB-D demo 使用这种输入。

TUM RGB-D 链路：

```text
RGB 图像 + depth 图像 + timestamp -> TrackRGBD()
```

RGB-D 里深度不是通过左右目实时匹配得到，而是数据集直接提供 depth map。ORB-SLAM2 配置中的：

```text
DepthMapFactor
```

用于把深度图里的整数值转换成米制或实际深度单位。TUM1 配置中：

```text
DepthMapFactor = 5000.0
```

代码会使用其倒数进行缩放。

## 5. ORB-SLAM2 核心原理

### 5.1 ORB 特征

ORB 是 `Oriented FAST and Rotated BRIEF`。

它由两部分组成：

| 部分 | 作用 |
| --- | --- |
| FAST | 找图像中的角点，也就是容易被再次识别的位置 |
| BRIEF | 为角点生成二进制描述子，用来做匹配 |

`Oriented` 表示它会估计关键点方向，让特征对旋转更鲁棒。

`Rotated BRIEF` 表示 BRIEF 描述子会根据关键点方向旋转采样模式，提高旋转不变性。

当前 A1088 配置：

```text
ORBextractor.nFeatures = 1000
ORBextractor.scaleFactor = 1.2
ORBextractor.nLevels = 8
ORBextractor.iniThFAST = 20
ORBextractor.minThFAST = 7
```

含义：

| 参数 | 含义 |
| --- | --- |
| `nFeatures` | 每帧希望提取的特征点数量 |
| `scaleFactor` | 图像金字塔相邻层缩放倍率 |
| `nLevels` | 图像金字塔层数 |
| `iniThFAST` | FAST 初始阈值 |
| `minThFAST` | 特征不够时使用的较低 FAST 阈值 |

### 5.2 图像金字塔

图像金字塔是把同一张图缩放成多层。近处和远处的物体尺度不同，金字塔可以让同一个物体在不同距离下仍然被匹配。

当前配置中：

```text
scaleFactor = 1.2
nLevels = 8
```

第 0 层是原图，第 1 层约为原图的 `1 / 1.2`，第 2 层约为原图的 `1 / 1.2^2`，依此类推。

### 5.3 Tracking

Tracking 是 ORB-SLAM2 的前端。它处理每一帧输入图像，估计当前帧位姿。

主要工作：

1. 把输入图像转成灰度图。
2. 提取 ORB 特征。
3. 对双目输入做左右目匹配，估计部分特征点深度。
4. 根据上一帧、运动模型、参考关键帧或局部地图估计当前相机位姿。
5. 判断是否需要插入新关键帧。

当前 A1088 demo 进入 Tracking 的调用是：

```text
slam.TrackStereo(rectified.left, rectified.right, rectified.timestamp)
```

### 5.4 LocalMapping

LocalMapping 是局部建图线程。它不处理每一帧，而是处理 Tracking 选出的关键帧。

主要工作：

1. 插入新的关键帧。
2. 生成新的 MapPoint。
3. 删除质量差的 MapPoint。
4. 删除冗余关键帧。
5. 对局部关键帧和地图点做局部 BA。

### 5.5 LoopClosing

LoopClosing 是回环检测线程。

当相机回到曾经到过的位置时，纯视觉里程计可能已经积累了误差。LoopClosing 会识别“这里以前来过”，然后通过图优化修正整条轨迹和地图。

主要工作：

1. 通过 Bag of Words 查询相似关键帧。
2. 验证几何一致性。
3. 估计 Sim3 变换。
4. 执行 Essential Graph 优化。
5. 必要时触发全局 BA。

### 5.6 KeyFrame

KeyFrame 是关键帧。不是每一帧都会成为关键帧。

关键帧的作用：

1. 保存稳定的图像特征和位姿。
2. 作为建图和优化节点。
3. 支撑重定位和回环检测。

TUM RGB-D 官方 demo 会输出：

```text
KeyFrameTrajectory.txt
```

当前 A1088 入口主要输出每帧相机轨迹：

```text
CameraTrajectory.txt
```

### 5.7 MapPoint

MapPoint 是地图点，也就是 ORB-SLAM2 从多帧观测中恢复出的三维点。

一个 MapPoint 通常包含：

1. 三维坐标。
2. 被哪些关键帧看到。
3. 代表性 ORB 描述子。
4. 可观测距离范围。

### 5.8 Bundle Adjustment

Bundle Adjustment 简称 BA，中文常叫“光束法平差”。

它的目标是同时优化相机位姿和三维地图点，让重投影误差最小。

重投影误差可以理解为：

```text
误差 = 实际观测到的像素位置 - 用当前位姿和地图点投影出来的像素位置
```

优化目标可简化写成：

```text
minimize sum || x_observed - project(T, X_world) ||^2
```

其中：

| 符号 | 含义 |
| --- | --- |
| `x_observed` | 图像里实际检测到的特征点像素坐标 |
| `X_world` | 世界坐标系下的三维地图点 |
| `T` | 相机位姿变换 |
| `project()` | 用相机模型把三维点投影到图像 |

ORB-SLAM2 使用 g2o 做图优化。

### 5.9 g2o

g2o 是 `General Graph Optimization`，一个通用图优化库。

在 SLAM 中，很多问题可以建模成图：

| 图元素 | SLAM 中的含义 |
| --- | --- |
| vertex | 待优化变量，例如相机位姿、地图点 |
| edge | 约束，例如某个地图点被某帧观测到 |
| error | 约束误差，例如重投影误差 |

ORB-SLAM2 的 BA、位姿优化、Essential Graph 优化等都依赖 g2o。

### 5.10 DBoW2

DBoW2 是 `Database of Binary Words`，用于图像检索。

ORB-SLAM2 用它做：

1. 重定位：跟踪丢失后，找当前图像像不像过去某个关键帧。
2. 回环检测：判断当前关键帧是否回到过去的位置。

它的直观原理是：把图像里的 ORB 描述子量化成“视觉词”，再把一张图表示成词袋向量。两张图词袋向量相似，就可能看到了同一个地方。

### 5.11 Sim3

Sim3 是三维相似变换，包括：

1. 旋转。
2. 平移。
3. 尺度。

可写成：

```text
X2 = s * R * X1 + t
```

其中：

| 符号 | 含义 |
| --- | --- |
| `X1` | 变换前的三维点 |
| `X2` | 变换后的三维点 |
| `s` | 尺度 |
| `R` | 旋转矩阵 |
| `t` | 平移向量 |

ORB-SLAM2 在回环校正中会使用 Sim3。

### 5.12 Essential Graph

Essential Graph 是 ORB-SLAM2 用于回环后全局校正的关键帧图。

它不是保留所有可能连接，而是保留重要约束，例如：

1. 生成树连接。
2. 强共视连接。
3. 回环连接。

这样可以在控制计算量的同时，把回环修正传播到全局地图。

### 5.13 Pangolin

Pangolin 是 ORB-SLAM2 用来显示地图和相机轨迹的可视化库。

在本项目中：

1. ORB-SLAM2 Viewer 窗口来自 Pangolin。
2. Current Frame / 左右目预览来自 OpenCV highgui。

如果运行很卡，常见原因可能是：

1. Viewer 渲染占用资源。
2. OpenCV 预览窗口占用资源。
3. `TrackStereo()` 本身耗时较高。
4. 实时输入帧率高于处理帧率，导致 dropped frame 增加。

## 6. 位姿、坐标系和轨迹

### 6.1 Pose

Pose 是位姿，由位置和姿态组成。

| 部分 | 含义 |
| --- | --- |
| position / translation | 位置，通常是 `tx, ty, tz` |
| orientation / rotation | 姿态，表示朝向，常用旋转矩阵或四元数 |

### 6.2 坐标系

SLAM 里常见坐标系：

| 坐标系 | 含义 |
| --- | --- |
| camera frame | 相机坐标系 |
| body frame | 机体坐标系，通常和 IMU 或设备本体绑定 |
| world frame | 世界坐标系，通常由系统初始化时确定 |

当前 SDK VIO pose 名为：

```text
T_WB
```

可理解为 body 在 world 中的位姿，或从 body 坐标到 world 坐标的变换。具体坐标轴方向以厂商 SDK 定义为准。

### 6.3 齐次变换矩阵

三维刚体位姿常用 4x4 齐次变换矩阵表示：

```text
T = [ R  t
      0  1 ]
```

其中：

| 符号 | 含义 |
| --- | --- |
| `R` | 3x3 旋转矩阵 |
| `t` | 3x1 平移向量 |
| 最后一行 | `[0 0 0 1]`，用于齐次坐标计算 |

点变换公式：

```text
X_world = R * X_body + t
```

或者用齐次坐标：

```text
[X_world, 1]^T = T_WB * [X_body, 1]^T
```

### 6.4 旋转矩阵

旋转矩阵是 3x3 矩阵，用于表示三维旋转。

它有两个重要性质：

```text
R^T * R = I
det(R) = 1
```

其中：

| 符号 | 含义 |
| --- | --- |
| `R^T` | R 的转置 |
| `I` | 单位矩阵 |
| `det(R)` | R 的行列式 |

### 6.5 四元数

四元数是另一种表示三维旋转的方式。TUM 轨迹格式使用四元数：

```text
qx qy qz qw
```

四元数应满足单位长度：

```text
qx^2 + qy^2 + qz^2 + qw^2 = 1
```

当前 A1088 demo 会把 SDK pose callback 里的旋转矩阵转换成四元数，再写入：

```text
CarinaSdkVioTrajectory.txt
```

转换函数在：

```text
source/Examples/Stereo/CarinaA1088/CarinaSdkVioData.h
```

### 6.6 TUM 轨迹格式

TUM trajectory format 每行 8 个字段：

```text
timestamp tx ty tz qx qy qz qw
```

含义：

| 字段 | 含义 |
| --- | --- |
| `timestamp` | 时间戳 |
| `tx ty tz` | 平移 |
| `qx qy qz qw` | 四元数姿态 |

当前项目里这些文件都使用这个格式：

```text
results/carina_a1088_live/CameraTrajectory.txt
results/carina_a1088_live/CarinaSdkVioTrajectory.txt
results/a1088_vio_map_live/CameraTrajectory.txt
results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt
```

不过来源不同：

| 文件 | 来源 |
| --- | --- |
| `results/carina_a1088_live/CameraTrajectory.txt` | ORB-SLAM2 保存的相机轨迹 |
| `results/carina_a1088_live/CarinaSdkVioTrajectory.txt` | Carina SDK pose callback 导出的 SDK VIO 轨迹 |
| `results/a1088_vio_map_live/CameraTrajectory.txt` | 对齐到 ORB-SLAM2 地图坐标系后的 Carina SDK VIO 主轨迹 |
| `results/a1088_vio_map_live/OrbSlam2CameraTrajectory.txt` | ORB-SLAM2 自己估计的对照轨迹 |

### 6.7 CameraTrajectory.txt

`CameraTrajectory.txt` 是 ORB-SLAM2 保存的每帧相机轨迹。

在 A1088 demo 中保存调用：

```text
slam.SaveTrajectoryTUM("CameraTrajectory.txt")
```

注意：ORB-SLAM2 的 `SaveTrajectoryTUM()` 不支持 monocular 保存完整尺度轨迹，但支持 stereo 和 RGB-D。本项目 A1088 demo 使用 stereo。

### 6.8 KeyFrameTrajectory.txt

`KeyFrameTrajectory.txt` 是关键帧轨迹，不是每一帧的轨迹。

官方 TUM RGB-D demo 会输出：

```text
results/tum_rgbd/KeyFrameTrajectory.txt
```

当前 A1088 最新 demo 不额外保存关键帧轨迹。

### 6.9 CarinaSdkVioTrajectory.txt

`CarinaSdkVioTrajectory.txt` 是当前项目新增的 SDK VIO 轨迹文件。

Carina SDK pose callback 给出 32 个 float。当前项目使用：

```text
pose[0..15]  -> T_WB 位姿矩阵
pose[16..18] -> velocity
pose[22..24] -> gyro bias
pose[25..27] -> accel bias
```

写 TUM 行时使用：

```text
tx = pose[12]
ty = pose[13]
tz = pose[14]
qx qy qz qw = rotation_matrix_to_quaternion(pose[0..15])
```

这里的矩阵按当前 SDK 数据和代码实现以 column-major 的方式解析旋转部分。

## 7. 当前 A1088 demo 数据链路

### 7.1 启动链路

A1088 demo 命令：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

脚本负责：

1. 检查 A1088 USB 设备。
2. 设置 Carina SDK 动态库路径。
3. 进入输出目录。
4. 启动 `stereo_carina_a1088`。

C++ 程序启动后：

```text
ParseRuntimeOptions()
  -> StereoRectifier::Load()
  -> ORB_SLAM2::System(..., STEREO, use_viewer)
  -> CarinaA1088Capture::Start()
  -> carina_a1088_init()
  -> carina_a1088_start()
  -> carina_a1088_resume()
```

### 7.2 图像链路

图像链路负责把 A1088 双目图像喂给 ORB-SLAM2。

```text
A1088 模组
  -> Carina SDK camera callback
  -> img0 / img1
  -> CarinaA1088Capture::OnCamera()
  -> StereoFrameBuffer::Push()
  -> WaitForFrame()
  -> StereoRectifier::Rectify()
  -> slam.TrackStereo()
  -> ORB-SLAM2 Tracking / LocalMapping / LoopClosing
  -> CameraTrajectory.txt
```

关键点：

1. `StereoFrameBuffer` 保存最新帧。
2. 如果新帧到了但旧帧还没被处理，旧帧会被覆盖，`frames_dropped` 增加。
3. 这是为了实时性：宁可丢旧帧，也尽量处理最新画面。

### 7.3 SDK VIO pose 链路

SDK VIO pose 链路负责导出厂商 SDK 内部 VIO 的位姿。

```text
A1088 双目 + IMU
  -> Carina SDK 内部 VIO
  -> pose callback
  -> CarinaA1088Capture::OnPose()
  -> SdkPoseBuffer::Push()
  -> DrainPoseSamples()
  -> WriteTumPoseLine()
  -> CarinaSdkVioTrajectory.txt
```

关键点：

1. 这是 SDK 内部 VIO 输出。
2. 它没有进入 ORB-SLAM2。
3. 它可以和 ORB-SLAM2 的 `CameraTrajectory.txt` 做并行对比。

### 7.4 IMU 链路

IMU 链路当前用于接收和统计。

```text
Carina SDK IMU callback
  -> CarinaA1088Capture::OnImu()
  -> SdkImuBuffer::Push()
  -> DrainImuSamples()
  -> sdk_imu_received 等统计
```

当前没有：

```text
IMU -> ORB-SLAM2
```

因此当前 ORB-SLAM2 仍是 stereo SLAM，不是 ORB-SLAM2 VIO。

## 8. 运行指标和日志名词

A1088 demo 运行时会周期性打印性能指标，例如：

```text
frames_received
frames_processed
frames_dropped
processed_fps
rectify_ms
track_ms
preview_ms
sdk_vio_poses_received
sdk_vio_poses_written
sdk_imu_received
```

含义：

| 指标 | 含义 |
| --- | --- |
| `frames_received` | SDK camera callback 收到的双目帧数量 |
| `frames_processed` | 已经送进 ORB-SLAM2 的帧数量 |
| `frames_dropped` | 因处理不过来而覆盖掉的帧数量 |
| `processed_fps` | ORB-SLAM2 实际处理帧率 |
| `rectify_ms` | 每帧双目矫正平均耗时 |
| `track_ms` | 每帧 `TrackStereo()` 平均耗时 |
| `preview_ms` | OpenCV 左右目预览平均耗时 |
| `preview=on/off` | 是否显示额外左右目预览窗口 |
| `sdk_vio_poses_received` | 收到的 SDK VIO pose 数量 |
| `sdk_vio_poses_written` | 写入轨迹文件的 SDK VIO pose 数量 |
| `sdk_imu_received` | 收到的 IMU 样本数量 |
| `last_timestamp` | 最近处理图像帧时间戳 |
| `sdk_last_pose_timestamp` | 最近 SDK pose 时间戳 |
| `sdk_last_imu_timestamp` | 最近 IMU 时间戳 |

判断卡顿时可以先看：

1. `track_ms` 是否很高。
2. `preview_ms` 是否明显。
3. `processed_fps` 是否远低于 `Camera.fps`。
4. `frames_dropped` 是否持续增加。

## 9. 常见公式汇总

### 9.1 相机内参矩阵

```text
K = [ fx  0  cx
       0 fy  cy
       0  0   1 ]
```

### 9.2 三维点投影到像素

```text
u = fx * X / Z + cx
v = fy * Y / Z + cy
```

### 9.3 像素和深度反投影到三维

```text
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = Z
```

ORB-SLAM2 在 `Frame::UnprojectStereo()` 中使用这个思想把有深度的特征点反投影成三维点。

### 9.4 双目视差

```text
d = u_left - u_right
```

### 9.5 双目深度

```text
Z = fx * B / d
Z = bf / d
```

### 9.6 `bf` 和 baseline

```text
bf = baseline * fx
baseline = bf / fx
```

当前 A1088 配置近似：

```text
baseline ≈ 18.93 / 225.1632010678388 ≈ 0.0841 m
```

### 9.7 齐次变换

```text
T = [ R  t
      0  1 ]
```

```text
[X_world, 1]^T = T_WB * [X_body, 1]^T
```

### 9.8 BA 重投影误差

```text
minimize sum || x_observed - project(T, X_world) ||^2
```

### 9.9 Sim3

```text
X2 = s * R * X1 + t
```

### 9.10 四元数单位长度

```text
qx^2 + qy^2 + qz^2 + qw^2 = 1
```

## 10. 当前项目边界和容易混淆的点

### 10.1 当前 A1088 demo 是不是 VIO？

要分两条链路看：

1. ORB-SLAM2 输出的 `CameraTrajectory.txt`：不是 VIO，是 stereo SLAM。
2. Carina SDK 输出的 `CarinaSdkVioTrajectory.txt`：是 SDK 内部 VIO 结果。

所以当前 demo 整体可以描述为：

```text
ORB-SLAM2 stereo SLAM + Carina SDK VIO 并行轨迹
```

不应描述为：

```text
ORB-SLAM2 已经改造成 VIO
```

### 10.2 IMU 有没有被 ORB-SLAM2 使用？

没有。

当前 IMU 只在 Carina SDK 内部 VIO 中使用，并由本项目接收、缓存、统计。ORB-SLAM2 的 `TrackStereo()` 只接收左右目图像和 timestamp。

### 10.3 SDK VIO pose 有没有修正 ORB-SLAM2？

没有。

当前只是把 SDK VIO pose 单独写成 `CarinaSdkVioTrajectory.txt`，没有把它作为先验、约束或融合结果送入 ORB-SLAM2。

### 10.4 GitHub 官方 demo 和 A1088 demo 的最大区别是什么？

官方 demo：

```text
离线数据集 -> ORB-SLAM2 -> ORB-SLAM2 轨迹
```

A1088 最新 demo：

```text
实时 A1088 双目 -> ORB-SLAM2 -> ORB-SLAM2 轨迹
实时 A1088 双目 + IMU -> Carina SDK VIO -> SDK VIO 轨迹
```

### 10.5 为什么实时 demo 会丢帧？

实时输入有固定帧率，例如 30 FPS。如果 ORB-SLAM2 处理一帧超过 33 ms，就可能处理不过来。

当前 `StereoFrameBuffer` 的策略是保留最新帧。如果旧帧还没处理，新帧又来了，旧帧会被覆盖。

这样做的目的：

1. 保持实时性。
2. 避免处理越来越旧的积压帧。
3. 让画面和轨迹尽量跟当前真实环境同步。

### 10.6 `--no-preview` 和 `--no-viewer` 的区别

| 参数 | 关闭内容 |
| --- | --- |
| `--no-preview` | 关闭 OpenCV 左右目预览窗口 |
| `--no-viewer` | 关闭 ORB-SLAM2 Pangolin 地图 Viewer |

常用命令：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

表示保留 ORB-SLAM2 地图 Viewer，但关闭额外左右目预览，通常比全开更流畅。

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

表示无窗口运行，适合吞吐测试。

## 11. 关键文件索引

| 文件 | 作用 |
| --- | --- |
| `README.md` | 项目构建、运行和验证入口 |
| `PURE_BRANCH_SUMMARY.md` | Pure 分支稳定状态总结 |
| `A1088_VIO_MAP_LIVE_DEMO.md` | A1088 VIO-Map Live Demo 最终说明 |
| `docs/carina-a1088-demo.md` | GitHub 官方 demo 和 A1088 最新 demo 链路说明 |
| `PROJECT_TERMS_AND_PRINCIPLES.md` | 当前文档，解释名词、概念、公式和原理 |
| `cmd.txt` | 常用命令速查 |
| `scripts/test_tum_rgbd.sh` | 官方 TUM RGB-D demo 验证脚本 |
| `scripts/run_carina_a1088_orbslam2.sh` | A1088 最新 demo 启动脚本 |
| `scripts/run_a1088_vio_map_live.sh` | A1088 VIO-Map Live Demo 启动脚本 |
| `source/Examples/Stereo/stereo_carina_a1088.cc` | A1088 最新 demo C++ 主入口 |
| `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc` | Carina SDK 初始化和 callback 封装 |
| `source/Examples/Stereo/CarinaA1088/StereoFrame.h` | 双目帧缓存和 dropped frame 统计 |
| `source/Examples/Stereo/CarinaA1088/StereoRectifier.cc` | 双目矫正 |
| `source/Examples/Stereo/CarinaA1088/CarinaSdkVioData.h` | SDK VIO pose / IMU 数据结构和 TUM 输出 |
| `source/Examples/Stereo/CarinaA1088.yaml` | A1088 相机参数、ORB 参数和 Viewer 参数 |
| `source/include/System.h` | ORB-SLAM2 系统入口 |
| `source/include/Tracking.h` | ORB-SLAM2 Tracking 模块接口 |
| `third_party/Carina/carina_SDK_2.5.13` | 项目内 Carina SDK |

## 12. 推荐阅读顺序

如果是第一次理解这个项目，建议按这个顺序看：

1. `README.md`：先知道怎么构建和运行。
2. `PURE_BRANCH_SUMMARY.md`：理解当前 Pure 分支保留了什么。
3. `docs/carina-a1088-demo.md`：理解官方 demo 和 A1088 demo 的完整链路。
4. `PROJECT_TERMS_AND_PRINCIPLES.md`：查名词、概念、公式和边界。
5. `source/Examples/Stereo/stereo_carina_a1088.cc`：看实时 demo 的主循环。
6. `source/Examples/Stereo/CarinaA1088/`：看 SDK 封装、缓存、矫正和 VIO 导出。
