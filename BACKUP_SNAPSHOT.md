# 当前状态快照说明

快照时间：2026-05-29 16:00:07

本地快照路径：

```text
/home/linux-2004/ORB-SLAM2-backups/pure-orb-slam2-a1088-20260529-160007
```

该快照用于保留当前可运行状态。

快照包含：

```text
source/
scripts/
docs/
third_party/Carina/carina_SDK_2.5.13
deps/
README.md
PURE_BRANCH_SUMMARY.md
PROJECT_TERMS_AND_PRINCIPLES.md
cmd.txt
CLAUDE.md
CONTEXT.md
```

快照排除：

```text
source/build/
results/
datasets/
CMakeFiles/
```

快照对应的稳定 demo 边界：

```text
A1088 实时双目 -> ORB-SLAM2 TrackStereo() -> CameraTrajectory.txt
A1088 双目 + IMU -> Carina SDK VIO -> CarinaSdkVioTrajectory.txt
```

这两条轨迹在该状态中是并行输出，没有融合；SDK VIO pose 不喂给 ORB-SLAM2，IMU 也不喂给 ORB-SLAM2。
