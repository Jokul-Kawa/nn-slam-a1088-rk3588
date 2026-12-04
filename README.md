<div align="center">

# nn-slam-a1088-rk3588

**面向 Carina A1088 / MD-FT62 双目 VIO 模组的 ORB-SLAM2 现代依赖适配、实时双目建图与 VIO-Map 联合演示工程**

[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04.6%20LTS-E95420?style=flat-square&logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![C++14](https://img.shields.io/badge/C%2B%2B-14-00599C?style=flat-square&logo=cplusplus&logoColor=white)](#构建与环境验证)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.2.0-5C3EE8?style=flat-square&logo=opencv&logoColor=white)](#构建与环境验证)
[![CMake](https://img.shields.io/badge/CMake-3.16%2B-064F8C?style=flat-square&logo=cmake&logoColor=white)](#构建与环境验证)
[![Hardware](https://img.shields.io/badge/Sensor-Carina%20A1088%20%2F%20MD--FT62-0EA5E9?style=flat-square)](#核心运行模式)

[分支导航](#分支导航) · [系统架构](#系统架构与边界) · [快速运行](#核心运行模式) · [TUM 基准验证](#tum-rgb-d-基准验证) · [构建指南](#构建与环境验证) · [专题文档](#专题文档索引)

</div>

---

## 项目简介

本仓库围绕 **耀宇 / Mesiontech Carina A1088（MD-FT62）双目 + IMU 模组** 构建视觉定位与实时建图验证链路。当前默认分支 `Pure_ORB_SLAM2` 将经典 [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2) 完整适配至现代 **OpenCV 4.2 + Pangolin 0.9.5（修复 EGL 退出上下文异常）+ C++14** 环境，实现了从离线数据集回放到 **A1088 实时双目 SLAM** 与 **A1088 VIO-Map Live Demo**（ORB-SLAM2 实时地图可视化 + Carina SDK VIO 主轨迹对齐输出）的完整演进。

---

## 分支导航

仓库包含两条独立演进的工程分支，按需切换查看：

| 分支 | 定位与核心内容 |
| --- | --- |
| **`Pure_ORB_SLAM2`**（当前默认） | C++ ORB-SLAM2 现代依赖适配、TUM RGB-D 精度验证、A1088 实时双目 SLAM 与 **VIO-Map Live Demo** |
| [`A1088_RoomTrace`](https://github.com/Jokul-Kawa/nn-slam-a1088-rk3588/tree/A1088_RoomTrace) | A1088 房间原始多模态采集（双目灰度 + VIO Pose + IMU + 特征观测）与离线 AprilTag 地图对齐 + Open3D 点云实时定位可视化 |

---

## 系统架构与边界

在 `Pure_ORB_SLAM2` 分支中，A1088 实时双目图像进入 ORB-SLAM2 构建稀疏地图点与关键帧，Carina SDK V2.5.13 内部 VIO 独立输出高精度视觉惯性位姿，两路并行解耦（IMU / SDK VIO 不反向侵入 ORB-SLAM2 优化器）：

```mermaid
flowchart LR
    HW["MD-FT62 / Carina A1088<br/>USB 0906:5678<br/>双目灰度 + IMU"] --> SDK["Carina SDK V2.5.13"]

    subgraph PathA["链路 A · 视觉地图与特征跟踪"]
        SDK -->|"camera callback (img0, img1)"| BUF["StereoFrameBuffer<br/>深拷贝 + 丢帧统计"]
        BUF --> RECT["StereoRectifier<br/>CarinaA1088.yaml (opencv_rectify)"]
        RECT --> ORB["ORB-SLAM2 TrackStereo()<br/>Tracking · LocalMapping · LoopClosing"]
        ORB --> MAP["MapPoints · KeyFrames<br/>Current Frame"]
    end

    subgraph PathB["链路 B · 视觉惯性主轨迹"]
        SDK -->|"pose callback (T_WB, vel, bias)"| PBUF["SdkPoseBuffer"]
        PBUF --> ALIGN["初始坐标系对齐<br/>VIO Frame → ORB-SLAM2 Map Frame"]
    end

    MAP --> VIEW["Pangolin Map Viewer<br/>+ OpenCV Current Frame"]
    ALIGN --> VIEW
    ALIGN --> T1["CameraTrajectory.txt<br/>(VIO 主轨迹 / TUM 格式)"]
    ORB --> T2["OrbSlam2CameraTrajectory.txt<br/>(ORB-SLAM2 对照轨迹)"]
```

> **架构边界说明**：A1088 Live Demo / VIO-Map Demo 均属于**并行对照与坐标对齐架构**，而非将 ORB-SLAM2 改造为紧耦合视觉惯性后端；SDK VIO 位姿与 IMU 均不回灌至 ORB-SLAM2 的 Bundle Adjustment 优化器。

---

## 核心运行模式

### 1. A1088 VIO-Map Live Demo（推荐演示模式）

保留原版 ORB-SLAM2 的地图点云、关键帧与 Current Frame 跟踪视图，同时将 Viewer 当前相机位姿与主输出轨迹切换为对齐后的 **Carina SDK VIO 轨迹**：

```bash
# 推荐：保留 ORB-SLAM2 Viewer，关闭额外左右目预览以降低显示开销
./scripts/run_a1088_vio_map_live.sh --no-preview

# 仅做设备与环境预检
CARINA_CHECK_ONLY=1 ./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview

# 无窗口 headless 模式
./scripts/run_a1088_vio_map_live.sh --no-viewer --no-preview
```

输出目录 `results/a1088_vio_map_live/`：
- `CameraTrajectory.txt`：对齐到 ORB-SLAM2 地图坐标系的 Carina SDK VIO 主轨迹
- `OrbSlam2CameraTrajectory.txt`：ORB-SLAM2 `TrackStereo()` 对照轨迹
- `run.log`：运行日志与帧率/丢帧统计

### 2. A1088 双目 ORB-SLAM2 + SDK VIO 并行对照模式

实时采集 A1088 双目流驱动 ORB-SLAM2，并同步导出独立 SDK VIO 轨迹：

```bash
# 降低额外预览频率（每 3 帧刷新一次）
./scripts/run_carina_a1088_orbslam2.sh --preview-every 3

# 仅保留 ORB-SLAM2 Viewer
./scripts/run_carina_a1088_orbslam2.sh --no-preview

# 30 秒无头吞吐基准测试
timeout --signal=INT 30s ./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

输出目录 `results/carina_a1088_live/`：`CameraTrajectory.txt`（ORB-SLAM2）与 `CarinaSdkVioTrajectory.txt`（Carina SDK VIO）。

> 脚本默认检查 USB 设备 `0906:5678` 并加载 `third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib`；可通过环境变量 `CARINA_A1088_SDK_ROOT` 覆盖路径。

### 3. 官方 ORB-SLAM2 离线数据集模式（TUM RGB-D）

```bash
# 下载并解压测试序列
mkdir -p datasets
wget -c -P datasets https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz
tar -xzf datasets/rgbd_dataset_freiburg1_xyz.tgz -C datasets

# 带可视化运行（需 X11 DISPLAY）
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz

# 无界面环境运行
ORB_SLAM2_USE_VIEWER=0 ./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

> 仓库内置实测演示录像：[`docs/media/RGB-D_demo_TUM-dataset.mp4`](./docs/media/RGB-D_demo_TUM-dataset.mp4)

---

## TUM RGB-D 基准验证

在 `Ubuntu 20.04.6 LTS` + `GCC 9.4.0` + `OpenCV 4.2.0` + `Eigen 3.3.7` + `Pangolin 0.9.5` 实机环境下，使用 `rgbd_dataset_freiburg1_xyz` 完成端到端回归验证：

| 验证指标 | 实测结果 |
| --- | --- |
| 关联输入帧数 | `792` 帧 |
| 输出相机位姿 / 关键帧 | `792` poses / `47` keyframes |
| 平均单帧跟踪耗时 | **`18.43 ms`** (`0.0184277 s`) |
| 中位单帧跟踪耗时 | **`17.50 ms`** (`0.0175026 s`) |
| 绝对轨迹误差（ATE RMSE） | **`0.009542 m`**（匹配 `790` 帧真值） |
| 可视化状态 | `x11://` Map Viewer (`1024×768`) + Current Frame (`640×500`) |

### 现代依赖兼容性修复亮点

- **OpenCV 4 / C++14 适配**：更新了遗留 OpenCV 常量与头文件，修正 `LoopClosing` 模板与标准库类型，全部 6 个官方非 ROS 示例可执行文件编译通过。
- **Pangolin 0.9.5 EGL 退出修复**：在 `Viewer` 线程渲染结束后显式调用 `RemoveCurrent()` 再交由应用线程执行 `System::Shutdown()`，彻底消除 `EGL_BAD_ACCESS` 崩溃。

---

## 构建与环境验证

```bash
# 1. 重建工作区本地 Pangolin（首次或目录迁移后）
./scripts/build_pangolin.sh

# 2. 检查系统依赖与库路径
./scripts/check_env.sh

# 3. 编译第三方库与 ORB-SLAM2（可按需设置 JOBS=2 或自定义路径变量）
./scripts/build_orb_slam2.sh
```

<details>
<summary>点击展开自定义路径覆盖与 A1088 单元测试命令</summary>

覆盖源码与依赖路径：

```bash
ORB_SLAM2_ROOT=/path/to/ORB_SLAM2 \
Pangolin_DIR=/path/to/Pangolin/build \
OpenCV_DIR=/path/to/opencv/cmake \
./scripts/build_orb_slam2.sh
```

单独编译并运行 A1088 入口与单元测试：

```bash
cmake --build source/build --target stereo_carina_a1088 carina_a1088_unit_tests --parallel "$(nproc)"

export LD_LIBRARY_PATH="$PWD/deps/pangolin-compat:$PWD/deps/Pangolin-build:$PWD/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:${LD_LIBRARY_PATH:-}"
./source/Examples/Stereo/carina_a1088_unit_tests
```

</details>

---

## 目录结构与专题文档索引

```text
nn-slam-a1088-rk3588/
├── source/                         # 适配 OpenCV 4 / Pangolin 0.9.5 的 ORB-SLAM2 源码与 A1088 示例
├── scripts/                        # 环境检查、编译、TUM 测试与 A1088 实时启动脚本
├── deps/                           # 本地 Pangolin 兼容层与构建依赖
├── third_party/Carina/             # Carina SDK 2.5.13（请遵循厂商授权边界使用）
└── docs/
    ├── carina-a1088-demo.md        # A1088 与官方 Demo 链路对照说明
    └── media/                      # TUM RGB-D 实测演示视频
```

| 专题文档 | 内容概要 |
| --- | --- |
| [`A1088_VIO_MAP_LIVE_DEMO.md`](./A1088_VIO_MAP_LIVE_DEMO.md) | 推荐模式：A1088 VIO-Map Live Demo 原理、命令与输出说明 |
| [`PURE_BRANCH_SUMMARY.md`](./PURE_BRANCH_SUMMARY.md) | `Pure_ORB_SLAM2` 分支完整数据链路与对照总结 |
| [`CURRENT_PROJECT_REPORT.md`](./CURRENT_PROJECT_REPORT.md) | 项目阶段进度报告、已知限制与下一步计划 |
| [`PROJECT_TERMS_AND_PRINCIPLES.md`](./PROJECT_TERMS_AND_PRINCIPLES.md) | SLAM / VIO 项目核心术语、数学公式与原理手册 |
| [`docs/carina-a1088-demo.md`](./docs/carina-a1088-demo.md) | Carina A1088 / MD-FT62 中文接入链路详解 |

---

## 致谢与说明

- 上游 SLAM 算法基于 [raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2)（GPLv3）与 [TUM RGB-D Benchmark](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download)。
- `third_party/Carina/` 包含第三方硬件厂商 SDK，公开复用或二次分发前请确认相应许可授权。
