# A1088 第一阶段运行手册索引

当前主目标已经收窄为 **只采集保存**：全量保存 A1088 房间扫描时的左右灰度图和
关键元数据。请优先使用：

[A1088 房间只采集运行手册](./a1088-capture-only.md)

## 当前主流程

1. 构建 A1088 工具。
2. 运行合成采集自检。
3. 运行真机 smoke test。
4. 运行真机 30 秒小采集。
5. validator 校验采集数据集。
6. 小采集健康后，再做完整房间采集。

## 暂不执行

以下能力保留为后续扩展，但不属于当前主流程：

- 派生 COLMAP 图像集。
- 运行 COLMAP sparse/dense 重建。
- 检测 AprilTag。
- 执行 AprilTag 尺度校准。
- 输出点云或 mesh。

## 后续建图资料

如果以后重新进入离线建图阶段，再参考：

- [A1088 房间建图第一阶段设计](../superpowers/specs/2026-06-02-a1088-room-mapping-design.md)
- [A1088 房间建图第一阶段实施计划](../superpowers/plans/2026-06-03-a1088-room-mapping-first-phase.md)
