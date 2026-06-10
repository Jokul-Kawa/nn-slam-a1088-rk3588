# A1088 stage2 stereo dataset

这个目录由 `a1088_stage2_prepare.py` 从原始鱼眼采集数据生成。

- `images_undistorted/`: 去除 FOV 鱼眼畸变后的左右 pinhole 图，作为 COLMAP 输入。
- `images_rectified/`: 基于双目外参 stereoRectify 后的左右图，用于双目检查或后续稠密算法。
- `calibration/undistorted_pinhole.yaml`: 去畸变后的内参、原始 FOV 参数、左右目外参。
- `metadata/stereo_pairs.csv`: 左右图 timestamp 配对索引。
- `colmap/*.txt`: COLMAP 图像列表。
