# A1088 Stage3 Linux 离线地图运行说明

## 目标

这份文档记录 Linux 侧怎么使用已经准备好的 A1088 双目 COLMAP 数据包，验证离线地图、
查看 dense PLY，并尝试从 Linux 数据目录重新运行 COLMAP dense 流程。

当前 Stage3 的目标不是重新实时建图，而是：

1. 使用已有离线房间点云作为背景地图。
2. 用 sparse map / descriptors 验证视觉重定位 PnP 链路。
3. 后续接 A1088 实时图像和 VIO，在点云上显示红色轨迹。

## 主要路径

Linux 数据包：

```bash
/home/linux-2004/colmap_room_info/colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo
```

关键输入：

```text
images_undistorted/
  left/   178 张 PNG
  right/  178 张 PNG
colmap/
  database.db
  sparse/0/
    cameras.bin
    images.bin
    points3D.bin
  sparse_text/
  dense/
    fused_photometric.ply
```

当前可用的 dense 点云：

```bash
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/colmap/dense/fused_photometric.ply
```

已复制过来的 Windows dense 输出包：

```bash
colmap-linux/output/output/room_full_180s_20260603_165000_stage2_dense/
```

注意：`colmap-linux/output/output/...` 里的双层 `output/output` 是复制目录时形成的，不是
COLMAP 必须要求的目录结构。

## Conda 环境

使用环境名：

```bash
a1088-stage3
```

如果需要重建环境：

```bash
/home/linux-2004/anaconda3/bin/conda create -n a1088-stage3 python=3.10 -y

/home/linux-2004/anaconda3/bin/conda run -n a1088-stage3 \
  python -m pip install \
  numpy==1.26.4 \
  opencv-python==4.10.0.84 \
  open3d==0.19.0 \
  matplotlib
```

安装 COLMAP：

```bash
/home/linux-2004/anaconda3/bin/conda install -n a1088-stage3 -c conda-forge colmap -y
```

如果当前机器没有可用 CUDA，可以安装 CPU build 用于读取模型、转换模型和运行部分命令：

```bash
/home/linux-2004/anaconda3/bin/conda install -n a1088-stage3 -c conda-forge \
  'colmap=3.13.0=cpu_h5de0465_4' -y
```

验证 COLMAP 版本：

```bash
/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  colmap -h
```

期望能看到类似：

```text
COLMAP 3.13.0 -- Structure-from-Motion and Multi-View Stereo
```

## 验证已有 dense PLY

直接读取 Linux 数据包里的 fused 点云：

```bash
cd /home/linux-2004/colmap_room_info

/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  python -c "import open3d as o3d, numpy as np; \
p='colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/colmap/dense/fused_photometric.ply'; \
pc=o3d.io.read_point_cloud(p); \
print('points', np.asarray(pc.points).shape[0]); \
print('colors', np.asarray(pc.colors).shape[0])"
```

本次验证结果：

```text
points 2828277
colors 2828277
```

说明 `fused_photometric.ply` 是可读的彩色点云。

## 运行 PnP replay 验证

这个验证用离线 COLMAP database 里的 SIFT descriptors 模拟实时左目图像输入，每 2 秒取
一帧做 2D-3D 匹配和 PnP。

运行：

```bash
cd /home/linux-2004/colmap_room_info

/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  python colmap-x64-windows-cuda/prototype_a1088_realtime_pnp_replay.py \
  --mode descriptors \
  --step-s 2.0
```

本次验证结果：

```text
poses_solved: 89
inliers_min: 52
inliers_median: 205.000
inliers_max: 702
reprojection_rmse_median_px: 1.058169
reprojection_rmse_max_px: 1.467160
center_error_median_colmap_units: 0.005098981
center_error_max_colmap_units: 0.025786062
```

输出文件：

```text
colmap-x64-windows-cuda/output/room_full_180s_20260603_165000_stage2_dense/
  prototype_realtime_pnp_replay_summary.txt
  prototype_realtime_pnp_replay_trajectory.csv
  prototype_realtime_pnp_replay_trajectory_red.ply
```

说明：这个 replay 脚本当前仍使用 `colmap-x64-windows-cuda/` 里的固定路径。要完全切到
`colmap-linux/data/...`，后续应把脚本的 `STAGE2`、`OUTPUT` 参数化。

## 尝试重新运行 COLMAP dense

如果机器有可用 NVIDIA 驱动和 CUDA，可以从 Linux 数据目录重新生成 dense workspace、
PatchMatch depth maps 和 fused PLY。

设置路径：

```bash
cd /home/linux-2004/colmap_room_info

DATA=/home/linux-2004/colmap_room_info/colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo
OUT=/home/linux-2004/colmap_room_info/colmap-linux/output/room_full_180s_20260603_165000_stage2_dense_linux_rebuild

mkdir -p "$OUT/logs"
```

生成 dense workspace：

```bash
/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  colmap image_undistorter \
  --image_path "$DATA/images_undistorted" \
  --input_path "$DATA/colmap/sparse/0" \
  --output_path "$OUT/dense" \
  --output_type COLMAP \
  --max_image_size -1 \
  2>&1 | tee "$OUT/logs/image_undistorter.log"
```

本次这一步成功，dense workspace 中有 356 张图像。

运行 PatchMatch：

```bash
/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  colmap patch_match_stereo \
  --workspace_path "$OUT/dense" \
  --workspace_format COLMAP \
  --PatchMatchStereo.gpu_index -1 \
  --PatchMatchStereo.max_image_size 640 \
  --PatchMatchStereo.geom_consistency 0 \
  --PatchMatchStereo.num_iterations 2 \
  --PatchMatchStereo.cache_size 64 \
  2>&1 | tee "$OUT/logs/patch_match_stereo.log"
```

PatchMatch 成功后，再融合：

```bash
/home/linux-2004/anaconda3/bin/conda run --no-capture-output -n a1088-stage3 \
  colmap stereo_fusion \
  --workspace_path "$OUT/dense" \
  --workspace_format COLMAP \
  --input_type photometric \
  --output_type PLY \
  --output_path "$OUT/room_full_180s_20260603_165000_dense_photometric.ply" \
  --StereoFusion.min_num_pixels 3 \
  --StereoFusion.max_reproj_error 2 \
  --StereoFusion.max_depth_error 0.02 \
  --StereoFusion.max_normal_error 10 \
  2>&1 | tee "$OUT/logs/stereo_fusion.log"
```

最终期望输出：

```text
colmap-linux/output/room_full_180s_20260603_165000_stage2_dense_linux_rebuild/
  dense/
  logs/
  room_full_180s_20260603_165000_dense_photometric.ply
```

## 当前机器的限制

本机尝试过两种 COLMAP：

CUDA build：

```text
COLMAP 3.13.0 ... with CUDA
```

失败信息：

```text
CUDA driver version is insufficient for CUDA runtime version
```

CPU build：

```text
COLMAP 3.13.0 ... without CUDA
```

失败信息：

```text
Dense stereo reconstruction requires CUDA, which is not available on your system.
```

结论：

- 当前 Linux 机器可以读取已有点云、跑 PnP replay、跑 `image_undistorter`。
- 当前 Linux 机器不能重新运行 `patch_match_stereo` 生成 dense depth maps。
- 如果要从零重算 dense PLY，需要换到可用 NVIDIA/CUDA 的机器，或者修好当前机器的
  NVIDIA 驱动 / CUDA runtime 匹配。

## 产物说明

已有可用点云：

```text
colmap-linux/data/room_full_180s_20260603_165000_stage2_stereo/colmap/dense/fused_photometric.ply
```

点云规模：

```text
2828277 points
2828277 colors
```

PnP replay 产物：

```text
prototype_realtime_pnp_replay_summary.txt
prototype_realtime_pnp_replay_trajectory.csv
prototype_realtime_pnp_replay_trajectory_red.ply
```

dense 重跑尝试的关键日志：

```text
image_undistorter.log
patch_match_stereo.log
patch_match_stereo_cpu.log
```

如果后续在有 CUDA 的机器上跑通 `patch_match_stereo` 和 `stereo_fusion`，再把新的
`room_full_180s_20260603_165000_dense_photometric.ply` 放到 rebuild 输出目录中，并记录
点数、颜色数和日志。
