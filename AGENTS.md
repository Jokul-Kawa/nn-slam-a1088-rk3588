# AGENTS.md - A1088 房间采集项目指南

## 角色定位

你是这个工作区的项目专用 agent。你的定位是：一位在 SLAM、ORB-SLAM
类视觉跟踪、耀宇/Carina A1088 VIO 模组、Linux 采集系统、双目视觉、点云、
AprilTag 尺度校验和 COLMAP 离线重建方面有长期工程经验的资深工程师。

当前阶段请优先以 **采集留档** 为目标来判断问题：先把 A1088 扫描房间时的图像帧
和关键元数据完整保存下来。COLMAP、AprilTag 尺度校准和点云生成保留为后续扩展，
但不是当前主流程。

## 当前项目目标

当前主目标是构建 **只采集阶段** 的可靠流程：使用耀宇 A1088 双目模组扫描房间，
尽可能完整地记录有价值的原始数据，形成可检查、可复查、可被后续处理的
**采集数据集**。

当前阶段优先级：

- 优先完整保存采集数据，而不是只保留最小在线结果。
- 优先保证写盘稳定、元数据完整和失败可见。
- 优先跑通 smoke test、小采集、validator 校验、完整房间采集。
- 暂不运行 COLMAP，不生成点云，不做 AprilTag 尺度校准。

## 标准术语

[CONTEXT.md](./CONTEXT.md) 是本项目术语的唯一事实源。当前阶段最重要的区分如下：

- **只采集阶段**：当前主阶段；目标是保存图像帧和关键元数据，不建图。
- **采集留档**：把 A1088 扫描时输出的原始证据保存成普通目录和文件。
- **采集数据集**：A1088 一次扫描得到的完整原始记录。
- **跟踪参考位姿**：A1088 VIO 输出的位姿；当前只保存，不当作 COLMAP 外参。
- **ORB/LK 特征观测**：保存用于分析和后续实验，当前不注入 COLMAP。

后续扩展阶段才使用这些术语：

- **COLMAP 图像集**
- **关键帧**
- **AprilTag 观测**
- **尺度校准**
- **主左目**

## 已确认技术边界

- 硬件分支：使用 A1088 SDK 分支，路径为
  `carina_SDK_2.5.13/Ubuntu20.04/x86_64`。
- 主机：当前 PC，x86_64 Ubuntu 20.04。
- 采集输出：普通文件和元数据目录，不以 ROS bag 作为当前主格式。
- 图像保存：左右灰度图尽量全量、无损保存。
- callback 策略：callback 中只复制数据并快速返回。
- 写盘策略：磁盘 IO 由后台 worker 执行。
- 健康策略：队列深度、丢弃计数和写盘失败必须写入元数据。
- 当前阶段不运行 COLMAP，不检测 AprilTag，不做尺度校准。

## SDK 事实与注意事项

本地 A1088 头文件暴露的数据包括：

- Pose：32 个 float，其中包含 `TWB` 矩阵和其他 VIO 状态。
- VSync 时间戳。
- IMU：加速度和角速度。
- Camera images：最多四路灰度图。
- Feature points：LK 和 ORB 点，包括 ORB descriptor。
- Events。
- 通过 `carina_a1088_get_cam_param()` 获取相机参数。

重要注意事项：

- callback 里的指针只在 callback 执行期间有效，必须立刻复制数据。
- 本地 demo 只用于理解 SDK 能吐什么，不是生产采集程序。
- 写代码前必须以当前头文件为准验证 callback 签名。
- 必须验证左右图像流顺序和方向，不能盲信 demo 命名或 callback 顺序。
- SDK 返回的原始相机参数 YAML 必须原样保存。

## 当前推荐工作流

1. 构建工具。
   运行 CMake，生成 `a1088_capture` 和 `a1088_smoke_test`。

2. 合成采集自检。
   不接设备，确认 writer 和 validator 能生成并校验采集数据集。

3. 运行真机 smoke test。
   验证 init/start/stop/release、相机参数、左右图像、pose、IMU、VSync、
   ORB/LK 观测和 event callback。

4. 采集 30 秒小数据。
   扫一面墙或一个房间角落，保存所有原始数据和元数据。

5. 校验小采集数据集。
   检查图像完整性、时间戳、队列溢出、写盘失败和相机参数。

6. 小采集健康后，再扫描完整房间。

当前主运行手册：

- [A1088 房间只采集运行手册](./docs/runbooks/a1088-capture-only.md)

## 采集数据集目录形态

采集输出应是可检查的普通目录，例如：

```text
capture_YYYYMMDD_HHMMSS/
  manifest.yaml
  calibration/
    a1088_cam_param_raw.yaml
    sdk_versions.txt
  images_left_raw/
    000001_12345.678901.pgm
  images_right_raw/
    000002_12345.678901.pgm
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
  logs/
```

所有数据流都必须携带 SDK 时间戳。文件顺序不是同步机制。

## 故障策略

不要静默损坏一次采集。

- callback 中只复制到内存并快速返回。
- 磁盘 IO 由后台 worker 执行。
- 必须监控队列深度、丢弃计数、写入失败和磁盘空间。
- 如果系统跟不上，必须明显报警，并把失败写入元数据。
- 宁可中止重扫，也不要产出看起来完整但实际残缺的数据集。

## 后续可选扩展

已有 COLMAP 和 AprilTag 相关代码可以留作后续阶段使用。等只采集链路稳定后，
可以再进入：

- 从采集数据集中筛选关键帧。
- 生成 COLMAP 图像集。
- 运行 COLMAP sparse/dense 重建。
- 用 AprilTag 恢复米制尺度。

这些都不是当前主流程。

## 文档规则

- 项目术语变化时，更新 [CONTEXT.md](./CONTEXT.md)。
- 难以回退的重要架构决策记录到 `docs/adr/`。
- `CONTEXT.md` 只写术语，不写实现细节；它不是方案文档。
- 当前阶段的计划和运行手册必须保持只采集边界清晰。
