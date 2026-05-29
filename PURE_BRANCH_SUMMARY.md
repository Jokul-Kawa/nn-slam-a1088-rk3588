# ORB-SLAM2 + Carina A1088 Pure 分支总结

更新时间：2026-05-29

## 1. 分支目标

这个工作区的目标是保留一个“当前能跑通”的干净状态，后续可以单独整理成一个 pure 分支上传。

最初跑通的是 ORB-SLAM2 GitHub 官方 demo：使用下载好的公开数据集作为输入。当前 pure 分支要保留的是新的实时 demo：使用耀宇 / Mesiontech MD-FT62 模组，也就是 A1088 芯片加双目摄像头，实时拍摄当前环境，并把实时双目图像送入 ORB-SLAM2。

核心目标可以概括为：

```text
把 ORB-SLAM2 官方 demo 的“数据集图片输入”
替换为
A1088 / MD-FT62 模组的“实时双目图像输入”
```

进入 ORB-SLAM2 之后，仍然使用原来的 `ORB_SLAM2::System::TrackStereo()` 流程。

## 2. 当前可运行状态

当前已经完成第一版闭环：

1. PC 能识别 A1088 USB 设备 `0906:5678`。
2. Carina SDK 能连接 MD-FT62 / A1088 模组。
3. SDK 能通过回调输出左右目灰度图像。
4. 新增的 A1088 适配层能把实时左右目图像送入 ORB-SLAM2。
5. ORB-SLAM2 能创建地图并保存轨迹。
6. SDK 已移动到项目内，默认运行不再依赖外部 `/home/linux-2004/yaoyu/...` 路径。
7. 已增加显示优化参数和性能日志，方便排查卡顿。

当前主运行命令：

```bash
cd /home/linux-2004/ORB-SLAM2
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

这个命令会打开 ORB-SLAM2 Viewer / Current Frame，但关闭额外的左右目 OpenCV 预览窗口。

## 3. 当前数据流

```text
MD-FT62 / A1088 模组
  -> USB 设备 0906:5678
  -> Carina SDK V2.5.13
  -> Carina camera callback
  -> StereoFrameBuffer 最新帧缓存
  -> StereoRectifier 双目矫正
  -> ORB_SLAM2::System::TrackStereo(left, right, timestamp)
  -> ORB-SLAM2 Tracking / LocalMapping / LoopClosing
  -> ORB-SLAM2 Viewer / Current Frame
  -> results/carina_a1088_live/CameraTrajectory.txt
```

这里的边界非常重要：

```text
A1088 适配层只负责 TrackStereo 之前的数据来源和预处理。
TrackStereo 之后仍然是 ORB-SLAM2 原来的算法流程。
```

## 4. 和 GitHub 官方 demo 的区别

官方 stereo demo 的输入是磁盘上的数据集图片：

```text
KITTI / EuRoC / TUM 数据集图片
  -> 官方 example
  -> TrackStereo 或 TrackRGBD
```

当前 A1088 live demo 的输入是实时摄像头：

```text
A1088 实拍图像
  -> Carina SDK
  -> 新增 A1088 适配层
  -> TrackStereo
```

没有改变的部分：

1. 没有重写 ORB-SLAM2 核心算法。
2. 没有把 SDK 自己输出的 VIO pose 喂给 ORB-SLAM2。
3. 没有接入 IMU。
4. 没有迁移到 ORB-SLAM3。
5. 没有替换官方 demo；官方 demo 和 A1088 live demo 是并列入口。

## 5. 关键目录

```text
/home/linux-2004/ORB-SLAM2
  source/                                      ORB-SLAM2 源码
  source/Examples/Stereo/stereo_carina_a1088.cc
  source/Examples/Stereo/CarinaA1088/          A1088 适配层
  source/Examples/Stereo/CarinaA1088.yaml      A1088 双目标定和 ORB 参数
  source/Examples/Stereo/tests/                A1088 单元测试
  scripts/run_carina_a1088_orbslam2.sh         A1088 live demo 入口
  third_party/Carina/carina_SDK_2.5.13         项目内 Carina SDK
  results/carina_a1088_live                    A1088 运行日志和轨迹输出
  docs/carina-a1088-current-status.md          当前进度总览
  PURE_BRANCH_SUMMARY.md                       pure 分支总结
```

项目内 SDK 默认路径：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

SDK 中保留了：

```text
Ubuntu20.04/cpld.rules
Ubuntu20.04/x86_64/include
Ubuntu20.04/x86_64/lib
Ubuntu20.04/x86_64/custom_config.yaml
Ubuntu20.04/x86_64/database.bin
Ubuntu20.04/x86_64/bin
Ubuntu20.04/x86_64/cpp_example
Ubuntu20.04/aarch64
```

## 6. 新增和改动文件

A1088 live demo 相关：

```text
source/Examples/Stereo/stereo_carina_a1088.cc
source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h
source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc
source/Examples/Stereo/CarinaA1088/RuntimeOptions.h
source/Examples/Stereo/CarinaA1088/RuntimeOptions.cc
source/Examples/Stereo/CarinaA1088/StereoFrame.h
source/Examples/Stereo/CarinaA1088/StereoRectifier.h
source/Examples/Stereo/CarinaA1088/StereoRectifier.cc
source/Examples/Stereo/CarinaA1088.yaml
source/Examples/Stereo/tests/carina_a1088_unit_tests.cc
scripts/run_carina_a1088_orbslam2.sh
```

构建和文档相关：

```text
source/CMakeLists.txt
README.md
cmd.txt
docs/carina-a1088-current-status.md
docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md
docs/superpowers/plans/2026-05-28-carina-a1088-live-stereo-orbslam2.md
```

项目内 SDK：

```text
third_party/Carina/carina_SDK_2.5.13
```

## 7. 常用命令

进入项目：

```bash
cd /home/linux-2004/ORB-SLAM2
```

官方 TUM RGB-D demo：

```bash
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

A1088 推荐可视化 demo：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

A1088 显示左右目矫正图像：

```bash
./scripts/run_carina_a1088_orbslam2.sh --preview-every 3
```

A1088 无窗口性能测试：

```bash
timeout --signal=INT 30s ./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

只做 A1088 预检，不启动实际 demo：

```bash
CARINA_CHECK_ONLY=1 ./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

构建 A1088 demo 和单元测试：

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target stereo_carina_a1088 carina_a1088_unit_tests --parallel "$(nproc)"
```

运行 A1088 单元测试：

```bash
export LD_LIBRARY_PATH="/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build:/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:${LD_LIBRARY_PATH:-}"
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

## 8. 已验证结果

设备和 SDK 曾输出：

```text
sn: MD_FT62MS24122600005
sdk_version: V2.5.13
firmware_version: 0.1.1.7
```

ORB-SLAM2 live run 曾输出：

```text
New map created with 284 points
New map created with 288 points
```

轨迹输出：

```text
/home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt
```

SDK 移动到项目内部后的验证：

```text
bash -n scripts/run_carina_a1088_orbslam2.sh: passed
cmake build stereo_carina_a1088 carina_a1088_unit_tests: passed
carina_a1088_unit_tests: PASS
CARINA_CHECK_ONLY=1 run_carina_a1088_orbslam2.sh --no-viewer --no-preview: passed
```

`ldd` 已确认可执行文件链接到项目内 SDK：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib/libcarina_vio.so
```

## 9. 性能现状

已实现每 30 帧输出一次 profiling：

```text
frames_received
frames_processed
frames_dropped
processed_fps
rectify_ms
track_ms
preview_ms
last_timestamp
```

无 Viewer、无预览短测结果：

```text
processed_fps: about 26 to 29 FPS after startup
rectify_ms: about 1.4 to 1.6 ms/frame
track_ms: about 34 to 36 ms/frame
preview_ms: 0 ms/frame
```

当前判断：

```text
主要瓶颈是 ORB-SLAM2 的 TrackStereo。
USB 取流和双目矫正不是主要瓶颈。
```

已降低默认 ORB 特征点数：

```text
ORBextractor.nFeatures: 1500 -> 1000
```

这个调整能降低跟踪耗时，但可能降低弱纹理场景下的跟踪鲁棒性。

## 10. 关键实现说明

### CarinaA1088Capture

职责：

```text
读取 custom_config.yaml 和 database.bin
调用 carina_a1088_init / start / resume
注册 SDK camera callback
在回调中接收左右目图像
向 StereoFrameBuffer 写入最新帧
退出时 pause / stop / release
```

### StereoFrameBuffer

职责：

```text
保存最新一组左右目图像
深拷贝图像，避免 SDK 回调内存生命周期问题
如果 ORB-SLAM2 处理不过来，旧帧会被新帧覆盖
记录 received / consumed / dropped 统计
```

这个策略牺牲“每帧都处理”，换取“实时性更好”。

### StereoRectifier

职责：

```text
读取 CarinaA1088.yaml
按配置执行 opencv_rectify 或 raw_approx
输出可传给 TrackStereo 的左右目图像
```

当前默认：

```text
Carina.RectificationMode: "opencv_rectify"
```

### RuntimeOptions

支持的参数：

```text
--no-preview
--preview-every N
--no-viewer
```

### stereo_carina_a1088

主循环：

```text
等待最新 SDK 图像
-> 双目矫正
-> TrackStereo
-> 可选左右目预览
-> 每 30 帧打印 profiling
-> 退出时保存 CameraTrajectory.txt
```

## 11. 依赖和环境

已验证环境：

```text
Ubuntu 20.04.6 LTS
GCC/G++ 9.4.0
CMake 3.16.3
OpenCV 4.2.0
Eigen 3.3.7
Pangolin build: deps/Pangolin-build
Carina SDK: V2.5.13
```

A1088 live demo 依赖：

```text
libcarina_vio_client.so
libcarina_vio.so
libcarina_client.so
custom_config.yaml
database.bin
USB device 0906:5678
```

脚本会自动设置：

```text
LD_LIBRARY_PATH
PANGOLIN_WINDOW_URI
```

如果要无窗口运行，使用：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

## 12. 已知限制

1. 当前只使用 A1088 左右目图像，不使用 SDK pose。
2. 当前没有使用 IMU。
3. 当前不是 VIO，只是 ORB-SLAM2 stereo SLAM。
4. 当前双目标定是可运行的初版，后续仍需要结合实际运动效果继续校准。
5. `TrackStereo()` 是主要性能瓶颈，显示优化只能减轻窗口渲染开销。
6. 如果 USB Type-C 方向不对，SDK 可能无法正常连接设备。
7. 如果没有桌面显示，需要使用 `--no-viewer --no-preview`。

## 13. Pure 分支上传前建议清单

建议保留：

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

建议谨慎处理或按需排除：

```text
source/build/
results/
datasets/
CMakeFiles/
.scratch/
nn-slam-benchmark/
```

如果上传到 GitHub，需要特别注意：

```text
third_party/Carina/carina_SDK_2.5.13 是第三方厂商 SDK，约 202M。
上传前需要确认 SDK 授权是否允许公开分发。
如果不能公开分发，建议改成文档说明下载位置和本地放置路径，而不是提交 SDK 二进制。
```

## 14. 下一步建议

短期目标：

1. 用 `--no-preview` 多跑几次真实环境，观察是否容易丢跟踪。
2. 如果丢跟踪，优先检查标定、左右目配对和场景纹理。
3. 对比 `opencv_rectify` 和 `raw_approx`。
4. 记录不同场景下 `processed_fps`、`track_ms`、建图质量。

中期目标：

1. 提供更准确的 A1088 双目标定。
2. 根据实测结果决定是否继续降特征点、降分辨率或做预览线程。
3. 如果项目目标变成真正 VIO，再评估 ORB-SLAM3 或专门接入 IMU。

