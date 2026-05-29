# Carina A1088 / MD-FT62 当前进度

更新时间：2026-05-29

## 目标

最初跑通的是 ORB-SLAM2 官方 demo：程序读取已经下载好的公开数据集图片，再交给 ORB-SLAM2 做跟踪、建图和显示。

当前目标已经切换为：用耀宇 / Mesiontech MD-FT62 模组，也就是 A1088 芯片加双目摄像头，实时拍摄当前环境，并把实时双目图像送进 ORB-SLAM2，达到类似官方 demo 的可视化效果。

当前数据流是：

```text
MD-FT62 / A1088 模组
  -> Carina SDK
  -> 左右目图像回调
  -> 最新帧缓存
  -> 双目矫正
  -> ORB_SLAM2::System::TrackStereo(left, right, timestamp)
  -> ORB-SLAM2 Viewer / Current Frame / CameraTrajectory.txt
```

## 当前结论

这个目标已经做到第一版闭环：

1. PC 能识别 A1088 USB 设备 `0906:5678`。
2. Carina SDK 能连接模组并输出设备信息。
3. ORB-SLAM2 能接收 A1088 实时双目图像。
4. ORB-SLAM2 能创建地图并输出轨迹。
5. SDK 已经移动到项目内部，默认运行不再依赖 `/home/linux-2004/yaoyu/...`。
6. 增加了显示优化和性能日志，方便判断卡顿来源。

## 项目目录

关键目录如下：

```text
/home/linux-2004/ORB-SLAM2
  source/                                      ORB-SLAM2 源码
  source/Examples/Stereo/stereo_carina_a1088.cc
  source/Examples/Stereo/CarinaA1088/          A1088 适配层
  source/Examples/Stereo/CarinaA1088.yaml      A1088 双目标定和 ORB 参数
  scripts/run_carina_a1088_orbslam2.sh         A1088 live demo 入口
  third_party/Carina/carina_SDK_2.5.13         项目内 Carina SDK
  results/carina_a1088_live                    A1088 运行日志和轨迹输出
  docs/carina-a1088-current-status.md          当前进度总览
```

Carina SDK 当前默认路径：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

## 运行命令

从项目根目录运行：

```bash
cd /home/linux-2004/ORB-SLAM2
```

推荐的可视化运行方式：

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

这个命令会保留 ORB-SLAM2 Viewer 和 Current Frame，但关闭额外的左右目预览窗口，通常比全开显示更流畅。

如果想看左右目矫正图像：

```bash
./scripts/run_carina_a1088_orbslam2.sh --preview-every 3
```

如果只想测性能，不开任何窗口：

```bash
timeout --signal=INT 30s ./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

官方 TUM RGB-D demo 仍然可以运行：

```bash
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

## 和官方 demo 的边界

官方 demo 的典型数据流是：

```text
下载好的数据集图片
  -> ORB-SLAM2 示例程序
  -> TrackStereo 或 TrackRGBD
  -> Viewer / trajectory
```

当前 A1088 live demo 的数据流是：

```text
A1088 实拍图像
  -> Carina SDK
  -> A1088 适配层
  -> TrackStereo
  -> Viewer / trajectory
```

也就是说：

```text
改变的是 TrackStereo 之前的输入来源。
没有改变的是 TrackStereo 之后的 ORB-SLAM2 核心算法流程。
```

没有做的事情：

1. 没有把 Carina SDK 的 VIO 位姿喂给 ORB-SLAM2。
2. 没有接入 IMU。
3. 没有迁移到 ORB-SLAM3。
4. 没有重写 ORB-SLAM2 的 Tracking、LocalMapping、LoopClosing、Optimizer。
5. 没有把官方 demo 替换掉；官方 demo 和 A1088 demo 是两条并列入口。

## 已验证结果

SDK 和设备信息曾成功输出：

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

轨迹输出位置：

```text
/home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt
```

最近一次 SDK 内置路径整理后的验证：

```text
carina_a1088_unit_tests: PASS
stereo_carina_a1088: build passed
run_carina_a1088_orbslam2.sh preflight: passed
```

`ldd` 已确认 `stereo_carina_a1088` 链接到项目内 SDK：

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib/libcarina_vio.so
```

## 性能现状

已增加每 30 帧一次的 profiling 输出：

```text
processed_fps
rectify_ms
track_ms
preview_ms
frames_dropped
```

无 Viewer、无预览短测结果：

```text
processed_fps: about 26 to 29 FPS after startup
rectify_ms: about 1.4 to 1.6 ms/frame
track_ms: about 34 to 36 ms/frame
preview_ms: 0 ms/frame
```

判断：

```text
主要瓶颈是 ORB-SLAM2 的 TrackStereo，不是 USB 取流，也不是图像矫正。
```

为了降低负载，A1088 配置里的 ORB 特征点数已经调整为：

```text
ORBextractor.nFeatures: 1000
```

## 当前代码新增内容

新增的 A1088 相关代码：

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

## 后续建议

下一步建议按优先级做：

1. 继续用 `--no-preview` 观察真实移动时的建图稳定性。
2. 如果建图容易丢，优先检查双目标定和左右目配对。
3. 对比 `opencv_rectify` 和 `raw_approx` 的效果。
4. 如果速度仍不够，再考虑降低图像分辨率、减少 ORB 特征点、或者做异步预览线程。
5. 如果目标变成真正 VIO，再评估 ORB-SLAM3 或专门接入 IMU，而不是强行改 ORB-SLAM2。

