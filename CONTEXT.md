# Context Glossary

## GitHub 官方 demo

Upstream ORB-SLAM2 examples that consume offline datasets and produce ORB-SLAM2 trajectories without using A1088 hardware or the Carina SDK.

## A1088 最新 demo

The project-local live demo that consumes MD-FT62 / A1088 stereo images through the Carina SDK, runs ORB-SLAM2 stereo SLAM, and exports Carina SDK VIO pose as a parallel trajectory.

## ORB-SLAM2 stereo SLAM 轨迹

The trajectory produced by ORB-SLAM2 from stereo image input through `TrackStereo()`.

## Carina SDK VIO 轨迹

The trajectory exported from the Carina SDK VIO pose callback. It is not fed back into ORB-SLAM2.
