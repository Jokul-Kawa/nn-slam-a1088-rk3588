# ORB-SLAM2 local build and validation

This workspace is prepared for building the upstream ORB-SLAM2 repository on
this machine.  The actual upstream source tree is expected at `source/`, or at
the directory set through `ORB_SLAM2_ROOT`.

## Machine audit

Verified on 2026-05-27:

| Component | Local value |
| --- | --- |
| OS | Ubuntu 20.04.6 LTS |
| Compiler | GCC/G++ 9.4.0 |
| CMake | 3.16.3 |
| OpenCV | 4.2.0 (`opencv4`) |
| Eigen | 3.3.7 |
| Pangolin source | `/home/linux-2004/apriltag_slam_ws/external/Pangolin` |
| Pangolin build | `deps/Pangolin-build` |

The Pangolin source and OpenCV installation have already been used by an
ORB-SLAM3 build on this host.  Its former Pangolin CMake cache names a previous
absolute source location and cannot configure a new dependent target after the
workspace move.  Pangolin has therefore been rebuilt locally under
`deps/Pangolin-build`.

The official ORB-SLAM2 checkout is present at `source/`.  The TUM RGB-D
sequence `rgbd_dataset_freiburg1_xyz` has been downloaded and extracted under
`datasets/` for an actual algorithm run.

The checkout has been adapted locally for the system OpenCV 4 installation
and the newer Pangolin headers.  In particular, the ORB-SLAM2 target is built
as C++14, legacy OpenCV constants/includes have been updated, and the
`LoopClosing` types have been corrected for this compiler and standard
library.  On 2026-05-27, `./scripts/check_env.sh` and
`JOBS=2 ./scripts/build_orb_slam2.sh` both completed successfully; all six
non-ROS example executables were generated.

## Inputs

For the shortest end-to-end functional check, download and extract the TUM
RGB-D sequence `rgbd_dataset_freiburg1_xyz` under `datasets/`.  The upstream
repository already contains the matching association file and calibration
file.

```bash
mkdir -p datasets
wget -c -P datasets \
  https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz
tar -xzf datasets/rgbd_dataset_freiburg1_xyz.tgz -C datasets
```

References:

- Upstream ORB-SLAM2: <https://github.com/raulmur/ORB_SLAM2>
- TUM RGB-D datasets: <https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download>

## Build

Rebuild the relocated Pangolin dependency when starting from a clean workspace:

```bash
./scripts/build_pangolin.sh
```

Run the dependency audit:

```bash
./scripts/check_env.sh
```

After `source/` exists, build the two bundled third-party libraries and
ORB-SLAM2:

```bash
./scripts/build_orb_slam2.sh
```

The build script selects `deps/Pangolin-build` and the system OpenCV 4 CMake
package.  Override locations only when needed:

```bash
ORB_SLAM2_ROOT=/path/to/ORB_SLAM2 \
Pangolin_DIR=/path/to/Pangolin/build \
OpenCV_DIR=/path/to/opencv/cmake \
./scripts/build_orb_slam2.sh
```

The upstream repository predates OpenCV 4 and current Pangolin releases.  The
necessary compatibility fixes are already present in this `source/` checkout.

## Carina A1088 / MD-FT62 Live Demo

Pure branch summary:

```text
PURE_BRANCH_SUMMARY.md
```

Current Chinese status summary:

```text
docs/carina-a1088-current-status.md
```

The Yaoyu / Mesiontech Carina SDK has been moved into this workspace:

```text
third_party/Carina/carina_SDK_2.5.13
third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
```

The live A1088 demo script uses that project-local SDK path by default. It still
accepts `CARINA_A1088_SDK_ROOT=/path/to/Ubuntu20.04/x86_64` when a different SDK
copy is needed.

Run the visual demo with reduced left/right preview overhead:

```bash
./scripts/run_carina_a1088_orbslam2.sh --preview-every 3
```

Keep the ORB-SLAM2 Viewer but disable the extra left/right OpenCV preview:

```bash
./scripts/run_carina_a1088_orbslam2.sh --no-preview
```

Run a headless throughput benchmark:

```bash
timeout --signal=INT 30s ./scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

The launch script checks for the A1088 USB device `0906:5678`, loads SDK
libraries from `third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib`,
and writes runtime output under `results/carina_a1088_live/`.

## Functional Test

With the TUM sequence extracted, run:

```bash
./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```

This uses the upstream `Examples/RGB-D/TUM1.yaml` and
`Examples/RGB-D/associations/fr1_xyz.txt`.  It passes only if the executable
returns successfully and produces non-empty `CameraTrajectory.txt` and
`KeyFrameTrajectory.txt` under `results/tum_rgbd/`.  The validation script
defaults to viewer mode and requires a desktop session with `DISPLAY`
available.  It starts both the Pangolin map viewer and the OpenCV current-frame
window while processing the sequence.

The RGB-D validation completed successfully on 2026-05-27:

| Result | Value |
| --- | --- |
| Associated input frames | 792 |
| Camera trajectory poses | 792 |
| Keyframe trajectory poses | 47 |
| Viewer | Enabled (`x11://`) |
| Visible windows | Map Viewer `1024x768`; Current Frame `640x500` |
| Mean tracking time | 0.0184277 s |
| Median tracking time | 0.0175026 s |

Using the official TUM `evaluate_ate.py` tool, converted temporarily to
Python 3 syntax because the published script is Python 2, the generated
camera trajectory matched 790 ground-truth poses with translational ATE RMSE
`0.009542 m`.  The trajectory, runtime log, and ATE output are retained in
`results/tum_rgbd/`.

On Pangolin 0.9.5, `System::Shutdown()` binds the map viewer context from the
application thread after rendering ended in the Viewer thread.  The Viewer now
calls `RemoveCurrent()` before that handoff, as required by Pangolin's EGL
backend; this fixes the former `EGL_BAD_ACCESS` shutdown failure.

For non-interactive checks on a machine without a desktop display, explicitly
disable viewer mode:

```bash
ORB_SLAM2_USE_VIEWER=0 ./scripts/test_tum_rgbd.sh datasets/rgbd_dataset_freiburg1_xyz
```
