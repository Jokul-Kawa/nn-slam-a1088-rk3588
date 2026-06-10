# A1088 房间建图第一阶段设计

## 目的

本文档定义第一阶段方案：使用耀宇 A1088 双目 VIO 模组扫描大空间房间，并用
COLMAP 离线重建房间稠密点云。房间内贴有 AprilTag tag36h11，每个 tag 的外侧
黑边边长按 0.45 m 处理。

第一阶段目标不是一步到位做出工程级最终模型，而是建立一条可靠、可检查、
可复现的链路：先完整采集 A1088 数据，再从主左目筛选图像进入 COLMAP，最后用
AprilTag 的已知物理尺寸恢复米制尺度。

## 已确认输入与边界

- 设备：耀宇 A1088 双目模组。
- SDK：本地 Carina SDK，路径为 `carina_SDK_2.5.13/Ubuntu20.04/x86_64`。
- 主机：当前 x86_64 Ubuntu 20.04 PC。
- 主输出形式：普通文件目录和元数据，不以 ROS bag 作为第一阶段主格式。
- COLMAP 第一阶段输入：只使用从 **主左目** 中筛选出的图像。
- 双目数据：采集时左右灰度图都保存；第一阶段处理时先只用左目跑通 COLMAP。
- 位姿角色：A1088 pose 是 **跟踪参考位姿**，不是第一阶段 COLMAP 外参。
- 特征角色：SDK 输出的 ORB/LK 保存为 **ORB/LK 特征观测**，不注入第一阶段 COLMAP。
- Tag 角色：AprilTag 提供每帧 **AprilTag 观测**，并在 COLMAP 后处理阶段做
  **尺度校准**。
- 坐标目标：第一阶段需要正确米制尺度；暂不要求人为定义房间世界坐标系。
- 标定来源：优先使用 `carina_a1088_get_cam_param()` 作为相机参数来源，并原样
  存档；转换成 COLMAP 相机模型前必须验证其语义。
- 实时反馈：采集时必须提供实时质量反馈。

## 核心决策

第一阶段的 COLMAP 重建来自单个相机流，因此尺度天然任意。米制尺度不通过
把 A1088 位姿写进 COLMAP 来获得，而是在重建完成后，通过已知 0.45 m 的
AprilTag 边长估计全局尺度因子。A1088 跟踪参考位姿只用于一致性检查。

这个决策已记录在 [ADR 0001](../../adr/0001-apriltag-post-scaling.md)。

## 为什么采用这个架构

A1088 可以提供很丰富的在线数据：双目灰度图、VIO 位姿、IMU、VSync、ORB/LK
特征观测、事件和相机参数。COLMAP 需要的则是图像集合、相机模型、特征/匹配
数据库，以及符合 COLMAP 坐标约定的重建结果。

如果第一阶段直接把 A1088 pose 当成 COLMAP 外参，需要同时确认以下复杂关系：

- A1088 VIO 坐标系与 COLMAP world-to-camera 坐标系的方向和手性。
- VIO body/rig 坐标与主左目相机坐标之间的外参。
- pose、图像、IMU、VSync 的时间戳同步关系。
- SDK 相机参数 YAML 的具体语义。
- COLMAP rig / frames 机制与 A1088 双目数据的对应关系。

这些问题都可以做，但不适合作为第一阶段入口。第一阶段选择更稳的路线：A1088
完整记录数据，COLMAP 用图像证据自行做 SfM/MVS，AprilTag 在后处理阶段恢复尺度。

## 总体架构

流程分为四个阶段。

### 1. SDK 验证

先构建并运行一个最小 smoke test，直接对接当前 A1088 头文件和库。它需要确认：

- `init/start/stop/release` 能正常工作。
- `carina_a1088_get_cam_param()` 能返回相机参数。
- 图像 callback 能拿到左右灰度图。
- pose callback 有更新。
- IMU callback 有更新。
- VSync callback 有更新。
- ORB/LK 特征 callback 有数据。
- event callback 能运行。
- callback 中的图像顺序、左右命名、旋转/镜像情况被实际验证。

本地 demo 只作为理解 SDK 的参考，不作为生产采集程序。

### 2. 全量采集

采集程序从 A1088 callback 中接收数据。callback 内只做快速内存复制，不做耗时 IO。
后台 worker 负责写盘。实时界面展示图像、状态和质量指标。

采集阶段生成 **采集数据集**，其中包含左右灰度图、跟踪参考位姿、IMU、VSync、
ORB/LK 特征观测、AprilTag 在线观测、相机参数和日志。

### 3. 派生 COLMAP 图像集

从采集数据集的 **主左目** 中离线筛选 **关键帧**，生成 **COLMAP 图像集**。
第一阶段只让这些主左目关键帧进入 COLMAP。

之后运行 COLMAP 的常规离线流程：

- feature extraction
- matching
- sparse mapping
- image undistortion
- PatchMatch stereo
- stereo fusion

### 4. 尺度校准与报告

离线检测关键帧或全量帧中的 AprilTag。基于 tag36h11 和 0.45 m 已知边长，估计
COLMAP 输出的全局尺度因子。用 A1088 跟踪参考位姿检查尺度是否离谱，但不强制
把 A1088 轨迹贴到 COLMAP 轨迹上。

## 采集数据集设计

采集数据集应是普通文件目录，便于人工检查、脚本处理和故障恢复。

```text
capture_YYYYMMDD_HHMMSS/
  manifest.yaml
  calibration/
    a1088_cam_param_raw.yaml
    parsed_camera_params.yaml
    sdk_versions.txt
  images_left_raw/
    000001_12345.678901.pgm
  images_right_raw/
    000001_12345.678901.pgm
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
    online_apriltag_observations.jsonl
  logs/
    acquisition.log
```

### `manifest.yaml`

建议记录：

- 采集开始/结束时间。
- SDK 路径和版本。
- 设备序列号。
- 主机系统信息。
- 图像尺寸。
- 保存格式。
- AprilTag family：tag36h11。
- AprilTag 已知边长：0.45 m。
- 本次采集是否完整结束。
- 是否出现丢帧、队列溢出或写盘失败。

### 相机参数

必须保存：

- `a1088_cam_param_raw.yaml`：SDK 原始返回内容，原样保存，不做改写。
- `parsed_camera_params.yaml`：后处理解析结果，包括内参、畸变、分辨率、左右目关系。

在确认 SDK 参数语义前，不要直接硬套 COLMAP 的 `OPENCV`、`PINHOLE` 或其他模型。
如果解析不清楚，第一阶段可以临时让 COLMAP 自己估计内参，但必须在报告中标明。

### 图像帧元数据

每一帧图像至少记录：

- `frame_id`
- SDK image timestamp
- host receive time
- host write time
- camera stream name
- 图像宽高
- 图像文件路径
- 写入延迟或队列等待时间
- 帧状态

文件名可以带 timestamp，但后处理同步必须使用元数据表，而不是依赖文件顺序。

### 位姿元数据

每条 pose 记录至少包含：

- SDK pose timestamp
- 原始 32-float pose payload
- 在确认坐标约定后的平移
- 在确认坐标约定后的旋转矩阵或四元数
- pose 有效性状态

即使第一版解析逻辑有误，原始 32-float payload 也必须保留，便于后续重新解析。

### IMU 元数据

每条 IMU 记录至少包含：

- SDK IMU timestamp
- 加速度 x/y/z
- 角速度 x/y/z

### ORB/LK 特征观测

每条特征观测建议包含：

- SDK feature timestamp
- camera index
- feature type：ORB 或 LK
- 图像坐标
- feature ID
- ORB octave、angle、response
- ORB 32-byte descriptor

这些数据用于分析 A1088 跟踪质量、低纹理区域、运动退化等问题。第一阶段不写入
COLMAP 数据库。

### AprilTag 在线观测

在线检测低频运行即可，建议记录：

- 来源 frame ID
- 来源图像 timestamp
- tag family：tag36h11
- tag ID
- 四个图像角点
- 已知 tag 边长：0.45 m
- 有相机参数时估计出的相对位姿
- 检测状态

在线检测只用于现场反馈，不承担最终尺度校准的全部责任。尺度校准应在离线阶段
重新检测或补全检测。

## 图像保存格式

第一版采集程序应优先保证写入稳定性。推荐现场主数据使用 `.pgm` 或原始灰度块
加索引文件。后处理阶段再转换成 `.png` 或其他 COLMAP 友好的格式。

不建议把视频作为主数据格式。视频会带来几个问题：

- COLMAP 最终需要独立图像。
- 视频编码可能引入压缩伪影。
- 每帧与 pose、IMU、ORB/LK、AprilTag 观测的 timestamp 对齐会更麻烦。
- 抽关键帧和排查单帧问题不如逐帧文件直接。

## 实时反馈

采集工具应显示：

- 左右目图像预览。
- 图像帧率。
- pose 更新率。
- IMU 更新率。
- VSync 活跃状态。
- 磁盘写入队列深度。
- 丢帧或队列溢出计数。
- 剩余磁盘空间。
- 模糊提示。
- 过曝/欠曝提示。
- 低频 AprilTag 数量和可见 ID。

AprilTag 在线检测不能阻塞全速采集。建议每 5 到 10 帧在主左目上检测一次。
离线阶段再对关键帧或全量帧补跑更完整的 AprilTag 检测。

## 故障策略

采集系统不能静默损坏数据集。

- callback 中只复制数据并快速返回。
- 磁盘写入由后台 worker 执行。
- 队列水位必须监控。
- 队列溢出、丢帧、写盘失败必须写入元数据。
- 如果机器跟不上，界面必须明显报警，并允许中止本次采集。
- 一次明确失败的采集，比一个看似完整但实际残缺的数据集更好。

## 关键帧筛选

**关键帧** 从主左目图像中离线筛选。筛选依据可以包括：

- 清晰度分数。
- 曝光分数。
- 帧间时间间隔。
- 基于 **跟踪参考位姿** 估计的位移和转角。
- 足够平移，避免只选纯旋转帧。
- 与邻近图像有足够重叠。
- AprilTag 可见数量作为辅助信号。
- COLMAP 匹配结果作为二次筛选信号。

可以使用 A1088 跟踪参考位姿帮助筛关键帧，但它不会因此变成 COLMAP 外参。

## COLMAP 工作流

从采集数据集派生第一阶段 COLMAP 工作区：

```text
colmap_workspace/
  images/
    selected_left_frames...
  database.db
  sparse/
  dense/
  scale/
    apriltag_scale_report.json
```

典型步骤：

1. 从主左目关键帧创建或填充 `images/`。
2. 创建 COLMAP database。
3. 对选中图像运行 feature extraction。
4. 运行 matching。
5. 运行 sparse mapping。
6. 运行 image undistortion。
7. 运行 dense PatchMatch stereo 和 stereo fusion。
8. 对重建结果执行 AprilTag 尺度校准。

具体命令取决于本机 COLMAP 构建方式和是否启用 GPU。

## 尺度校准

第一阶段只使用一个相机流进入 COLMAP，因此 COLMAP 输出尺度是任意的。尺度校准
流程应当：

1. 在选中帧或全量主左目帧中检测 tag36h11。
2. 使用 0.45 m 已知 tag 边长。
3. 将 tag 角点观测与 COLMAP 相机位姿和/或重建出的 3D 点关联。
4. 从多个 tag 观测估计尺度。
5. 使用 median、RANSAC 等稳健方法剔除错误检测。
6. 将尺度因子应用到 sparse 和 dense 输出。
7. 输出尺度报告，包括使用的 tag 数量、残差、置信度，以及与 A1088 跟踪参考位姿
   的尺度差异。

第一阶段不要求构建全局 AprilTag 地图。

## 现场扫描建议

操作时建议：

- 先扫一小段：一面墙或一个房间角落，时长 30 到 60 秒。
- 确认图像、pose、IMU、tag 和写盘健康状态都正常。
- 缓慢移动，避免快速转身。
- 不要主要依赖原地旋转；原地旋转对 SfM 三角化帮助很小。
- 每面墙至少从两个距离或两个角度采集。
- 保持相邻视角之间有足够重叠。
- 最后回到起点附近，形成闭环，便于一致性检查。
- 小数据 COLMAP 和尺度校准通过后，再扫描完整房间。

## 预期输出质量

第一阶段应产出一个具有正确米制尺度、结构完整、可检查的大空间房间稠密点云。
它不承诺是干净无噪、可直接工程量测的最终模型。

由于 A1088 输出是灰度图，第一阶段点云颜色主要是灰度或伪彩，而不是 RGB 真实纹理。
由于房间贴满 AprilTag，墙面点云中可能会保留 tag 图案的纹理痕迹。

## 已知风险

- SDK demo 可能与当前头文件不完全一致。
- 图像流顺序、方向、左右命名可能与 demo 假设不同。
- SDK 相机参数 YAML 的语义必须验证后才能转换为 COLMAP 相机模型。
- 全帧无损双目采集可能超过 CPU 或磁盘吞吐。
- 低纹理区域、重复 tag 图案、强反光或大角度观察仍可能影响 COLMAP 匹配。
- AprilTag 在模糊、眩光、遮挡或倾斜角过大时可能误检或漏检。
- 单目 COLMAP 尺度必须在重建后校准。
- A1088 VIO 轨迹和 COLMAP 轨迹可能不完全一致，因为二者来自不同估计系统和坐标系。

## 里程碑

1. A1088 SDK smoke test 通过。
2. 小采集数据集在无静默丢帧的情况下保存完成。
3. 小采集数据集包含有效图像、时间戳、相机参数、pose、IMU、ORB/LK 观测和
   AprilTag 观测。
4. 使用主左目关键帧的小型 COLMAP 重建成功。
5. AprilTag 尺度校准给出合理米制尺度。
6. 小闭环健康后，再进行完整房间采集。

## 第一阶段不做的事

- 不把 A1088 pose 直接写入 COLMAP `images.txt`。
- 不用 A1088 VIO 约束 COLMAP bundle adjustment。
- 不构建完整全局 AprilTag 房间地图。
- 不把 SDK ORB descriptor 当作 COLMAP descriptor 使用。
- 不从第一版就启用 COLMAP stereo rig 工作流。
- 不承诺输出最终精修 mesh 或 RGB 真实纹理。
- 不要求人为定义房间世界坐标系。
