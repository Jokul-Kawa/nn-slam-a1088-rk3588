# Carina A1088 / MD-FT62 Live Stereo Integration for ORB-SLAM2

Date: 2026-05-28

## 1. Goal

Use the Yaoyu / Mesiontech MD-FT62 module as a live stereo camera source for ORB-SLAM2.

The first implementation will connect the Carina SDK A1088 image stream to ORB-SLAM2's stereo tracking pipeline:

```text
MD-FT62 module
  -> A1088 USB device
  -> Carina SDK camera callback
  -> left/right grayscale frame buffer
  -> stereo rectification / preprocessing
  -> ORB_SLAM2::System::TrackStereo()
  -> ORB-SLAM2 map viewer and trajectory output
```

The first implementation will not use the Carina SDK pose output as ORB-SLAM2 input. It will also not use IMU data. Carina SDK is only the camera capture layer; ORB-SLAM2 remains responsible for visual tracking, local mapping, loop closing, map display, and trajectory saving.

## 2. Current Verified Hardware and SDK State

The MD-FT62 module has been successfully connected to the PC.

Verified Linux USB devices:

```text
1a40:0101 Terminus Technology Inc. USB 2.0 Hub
0906:5678 Faraday Technology Corp. FUSB300
```

The `0906:5678` device is the important A1088/FUSB300 SuperSpeed USB device needed by the SDK.

The SDK demo has been verified:

```text
connect state: 1
sn: MD_FT62MS24122600005
sdk_version: V2.5.13
firmware_version: 0.1.1.7
```

The SDK demo also opens OpenCV windows named `left` and `right`, and writes trajectory output to:

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/output/<timestamp>/tum_traj.csv
```

This proves that the SDK can stream images and pose from the module.

## 3. Non-Goals for the First Version

The first version will deliberately exclude several tempting features:

1. No IMU integration.
2. No ORB-SLAM3 migration.
3. No ROS wrapper.
4. No reuse of Carina SDK pose inside ORB-SLAM2.
5. No four-camera SLAM.
6. No online calibration.
7. No automatic USB recovery daemon.

These exclusions keep the first implementation narrow: prove that live MD-FT62 stereo images can drive ORB-SLAM2's existing stereo pipeline.

## 4. Relevant Existing Code

### 4.1 ORB-SLAM2 Stereo Example

The closest existing ORB-SLAM2 example is:

```text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/stereo_euroc.cc
```

That example:

1. Reads left and right images from disk.
2. Loads stereo calibration from a YAML file.
3. Builds OpenCV rectification maps.
4. Rectifies each stereo pair.
5. Calls:

```cpp
SLAM.TrackStereo(imLeftRect, imRightRect, tframe);
```

The new live example should preserve this ORB-SLAM2 pattern, but replace file loading with Carina SDK frame callbacks.

### 4.2 Carina SDK A1088 Example

The closest SDK example is:

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/cpp_example/run_a1088_demo.cpp
```

That example:

1. Reads `custom_config.yaml`.
2. Calls `carina_a1088_init(...)`.
3. Calls `carina_a1088_start(...)` with callbacks.
4. Calls `carina_a1088_resume()`.
5. Receives grayscale images in `CarinaA1088CameraCallBack(...)`.
6. Displays images through OpenCV `cv::imshow(...)`.
7. Prints SDK pose output.

The new ORB-SLAM2 example should reuse the SDK callback pattern but feed image data into ORB-SLAM2 instead of only showing it.

## 5. Core Terms and Concepts

### 5.1 Module

The MD-FT62 module is the physical device. In this setup it contains an A1088 processor and at least two cameras. Linux sees the module through USB. The SDK communicates with it through the FUSB300 device.

### 5.2 A1088

A1088 is the device/chip interface exposed by the Carina SDK. From the PC program's perspective, A1088 is not a normal UVC `/dev/video*` camera. It must be accessed through the SDK.

### 5.3 Carina SDK

Carina SDK is the vendor SDK that handles:

1. USB device communication.
2. Camera frame transport.
3. IMU transport.
4. Vendor VIO processing.
5. Device metadata such as serial number, firmware version, and camera calibration.

In this design, Carina SDK is only used for image capture.

### 5.4 ORB-SLAM2

ORB-SLAM2 is the SLAM library that estimates camera motion and builds a sparse map from image features.

For stereo mode, ORB-SLAM2 expects synchronized left and right camera images and a stereo calibration file. It then estimates depth from disparity and tracks camera motion over time.

### 5.5 Stereo

Stereo means two cameras observe the same scene from slightly different positions. The horizontal offset between corresponding image points is called disparity. If the cameras are calibrated and rectified, disparity can be converted into depth.

### 5.6 Baseline

The baseline is the physical distance between the two camera optical centers. In a stereo rig, a larger baseline usually improves depth precision for distant objects, but it can make near-field matching harder.

### 5.7 Intrinsics

Camera intrinsics describe how a 3D ray projects into a 2D image. The standard pinhole intrinsic matrix is:

```text
K = [ fx   0  cx
      0   fy  cy
      0    0   1 ]
```

Where:

1. `fx`, `fy` are focal lengths in pixel units.
2. `cx`, `cy` are the principal point coordinates.
3. The principal point is usually near the image center.

The SDK returned these intrinsics for camera 0:

```text
fx = 225.1632010678388
fy = 225.0436914827571
cx = 324.2067547192306
cy = 241.0005548099031
resolution = 640 x 480
```

And for camera 1:

```text
fx = 223.4585229978557
fy = 223.2643194222322
cx = 314.0446301533052
cy = 239.1909773946139
resolution = 640 x 480
```

### 5.8 Extrinsics

Camera extrinsics describe the rigid transform between coordinate frames. The SDK returned `T_cn_cnm1` for camera 1, which describes the transform between two camera frames.

A rigid transform is usually represented as:

```text
T = [ R  t
      0  1 ]
```

Where:

1. `R` is a 3x3 rotation matrix.
2. `t` is a 3x1 translation vector.
3. The bottom row makes the matrix a homogeneous 4x4 transform.

The SDK returned camera 1 relative to camera 0 approximately as:

```text
t = [-0.08406169132441249, -0.000190490065167092, -0.0002017722452263194]
```

The baseline magnitude is therefore approximately:

```text
baseline = sqrt(tx^2 + ty^2 + tz^2)
         = sqrt(0.08406169^2 + 0.00019049^2 + 0.00020177^2)
         ~= 0.084062 m
```

So the stereo baseline is about 8.4 cm.

### 5.9 Distortion

Real lenses do not perfectly follow the pinhole model. Distortion describes how pixels deviate from ideal projection.

The SDK reports:

```text
camera_model: pinhole
distortion_model: fov
distortion_coeffs: [0.896...]
```

The `fov` model is not the same as ORB-SLAM2's default OpenCV radial-tangential distortion fields `k1`, `k2`, `p1`, `p2`, `k3`.

This is the main calibration risk in the first version. ORB-SLAM2's existing EuRoC example assumes OpenCV-style distortion and rectification maps. We need either:

1. Convert the FOV model into rectification maps.
2. Pre-undistort images with an implementation of the FOV model.
3. Temporarily approximate distortion as zero to get a tracer-bullet pipeline working, then refine calibration.

### 5.10 Rectification

Stereo rectification warps the left and right images so that corresponding points lie on the same horizontal row.

After rectification, matching a feature in the left image only needs to search along the same row in the right image. ORB-SLAM2 stereo mode relies on this property.

### 5.11 Disparity and Depth

In rectified stereo, disparity is:

```text
d = u_left - u_right
```

Depth is:

```text
Z = fx * b / d
```

Where:

1. `Z` is depth.
2. `fx` is focal length in pixels.
3. `b` is baseline in meters.
4. `d` is disparity in pixels.

ORB-SLAM2 configuration uses:

```text
Camera.bf = fx * b
```

Using camera 0 `fx ~= 225.16` and baseline `b ~= 0.08406 m`:

```text
Camera.bf ~= 225.16 * 0.08406 ~= 18.93
```

This is an initial estimate. Final `Camera.bf` should come from the rectified projection matrix `P_right`, because rectification can choose a common focal length.

### 5.12 Timestamp

The Carina image callback provides a `double ts`. This timestamp should be passed into ORB-SLAM2 as `tframe`.

ORB-SLAM2 only needs timestamps to be increasing and reasonably close to real frame timing. Absolute epoch does not matter for tracking, but stable monotonic timing matters for trajectory output and frame pacing.

### 5.13 Callback Lifetime

The SDK documents that callback image pointers are only valid during callback execution. Therefore the new example must copy image bytes inside the callback.

It must not store SDK pointers for later use.

### 5.14 Thread Boundary

The SDK invokes callbacks from its own worker threads. ORB-SLAM2 should not be called directly from the SDK callback in the first version.

The safer design is:

1. SDK callback copies the latest stereo frame into a protected buffer.
2. Main thread waits for a new frame.
3. Main thread rectifies and calls `TrackStereo(...)`.

This keeps ORB-SLAM2 calls in one predictable thread.

## 6. Recommended Architecture

### 6.1 New Files

Add:

```text
source/Examples/Stereo/stereo_carina_a1088.cc
source/Examples/Stereo/CarinaA1088.yaml
scripts/run_carina_a1088_orbslam2.sh
docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md
```

Modify:

```text
source/CMakeLists.txt
```

The first implementation should keep all new runtime logic inside the new example file. ORB-SLAM2 library internals should remain unchanged.

### 6.2 Main Components

#### CarinaA1088FrameSource

Purpose:

1. Initialize Carina SDK.
2. Register callbacks.
3. Copy incoming left/right images.
4. Expose the latest synchronized stereo frame to the main loop.

Inputs:

1. SDK config path: `custom_config.yaml`
2. SDK database path: `database.bin`

Outputs:

1. `cv::Mat left`
2. `cv::Mat right`
3. `double timestamp`
4. frame width and height

Dependencies:

1. `carina_a1088.h`
2. `libcarina_vio_client.so`
3. `libcarina_vio.so`
4. OpenCV
5. C++ mutex/condition variable

#### StereoRectifier

Purpose:

1. Load ORB-SLAM2 stereo settings.
2. Build rectification maps.
3. Convert raw SDK stereo images into rectified images.

Inputs:

1. `CarinaA1088.yaml`
2. raw left/right grayscale images

Outputs:

1. rectified left image
2. rectified right image

Dependencies:

1. OpenCV calibration and image processing APIs

#### ORB-SLAM2 Main Loop

Purpose:

1. Create `ORB_SLAM2::System`.
2. Pull frames from `CarinaA1088FrameSource`.
3. Rectify images.
4. Call `SLAM.TrackStereo(...)`.
5. Save trajectory on exit.

Inputs:

1. `Vocabulary/ORBvoc.txt`
2. `CarinaA1088.yaml`
3. rectified stereo frames

Outputs:

1. ORB-SLAM2 Viewer window
2. `CameraTrajectory.txt`
3. optional log output

## 7. Runtime Flow

### 7.1 Startup Flow

```text
Start process
  -> parse CLI arguments
  -> load ORB-SLAM2 YAML
  -> initialize rectification maps
  -> create ORB_SLAM2::System in STEREO mode
  -> read Carina SDK custom_config.yaml
  -> call carina_a1088_init(...)
  -> call carina_a1088_start(...)
  -> call carina_a1088_resume()
  -> verify device connection through carina_a1088_is_device_connect()
  -> print SN, firmware, SDK version, camera parameters
  -> enter frame loop
```

### 7.2 Frame Flow

```text
SDK receives image frame
  -> SDK calls camera callback(left, right, left1, right1, ts, w, h)
  -> callback copies left/right into cv::Mat
  -> callback stores timestamp
  -> callback notifies condition variable
  -> main thread wakes
  -> main thread clones frame out of shared buffer
  -> main thread rectifies left/right
  -> main thread calls SLAM.TrackStereo(left_rect, right_rect, ts)
```

### 7.3 Shutdown Flow

```text
User presses q or Ctrl-C
  -> stop frame loop
  -> carina_a1088_pause()
  -> carina_a1088_stop()
  -> carina_a1088_release()
  -> SLAM.Shutdown()
  -> SLAM.SaveTrajectoryTUM("CameraTrajectory.txt")
  -> process exits
```

## 8. CLI Design

Proposed command:

```bash
./Examples/Stereo/stereo_carina_a1088 \
  Vocabulary/ORBvoc.txt \
  Examples/Stereo/CarinaA1088.yaml \
  /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml \
  /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin
```

Arguments:

1. `path_to_vocabulary`: ORB-SLAM2 ORB vocabulary file.
2. `path_to_settings`: ORB-SLAM2 stereo settings YAML.
3. `path_to_carina_config`: Carina SDK runtime config.
4. `path_to_carina_database`: Carina SDK database file.

Supported runtime tuning arguments:

1. `--no-preview`: disable the extra OpenCV left/right rectified preview windows.
2. `--preview-every N`: render the extra OpenCV left/right rectified preview once every `N` processed frames.
3. `--no-viewer`: disable the ORB-SLAM2 Pangolin viewer and its `Current Frame` OpenCV window.

The default command keeps the ORB-SLAM2 Viewer and the left/right preview enabled. Use the tuning arguments when visual display becomes the bottleneck or when measuring pure tracking throughput.

## 9. Initial ORB-SLAM2 Settings

Create:

```text
source/Examples/Stereo/CarinaA1088.yaml
```

Initial values from SDK:

```text
Camera.width: 640
Camera.height: 480
Camera.fps: 30.0
Camera.RGB: 1
Camera.fx: 225.16
Camera.fy: 225.04
Camera.cx: 324.21
Camera.cy: 241.00
Camera.bf: 18.93
ThDepth: 35
```

Important: these values are only an initial estimate. The correct values should reflect the rectified stereo pair, not just raw camera 0.

The ORB extractor settings can initially copy EuRoC's values:

```text
ORBextractor.nFeatures: 1200
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
```

Because the image is only 640x480 and focal length is wide-angle, we may later tune:

1. `ORBextractor.nFeatures` up to 1500-2000 if tracking is sparse.
2. `ORBextractor.iniThFAST` down if low-texture scenes fail.
3. `ThDepth` after observing map quality.

## 10. Calibration and Rectification Strategy

### 10.1 First-Pass Strategy

Build a tracer-bullet implementation first:

1. Use SDK camera 0 and camera 1.
2. Use SDK intrinsics.
3. Use SDK `T_cn_cnm1` to estimate baseline.
4. Start with approximate distortion handling.
5. Feed rectified or minimally processed frames into ORB-SLAM2.

The purpose of the tracer bullet is to verify:

1. SDK and ORB-SLAM2 can coexist in one process.
2. Live frames can reach `TrackStereo(...)`.
3. ORB-SLAM2 Viewer starts.
4. Tracking state changes from initializing to tracking.
5. A trajectory file is written.

### 10.2 Correct Rectification

For stable tracking, the correct solution is to build valid left/right rectification maps.

Stereo rectification needs:

1. Left camera intrinsics `K_left`.
2. Right camera intrinsics `K_right`.
3. Left distortion model and parameters.
4. Right distortion model and parameters.
5. Rotation from left to right.
6. Translation from left to right.

OpenCV's common stereo rectification API is:

```cpp
cv::stereoRectify(K1, D1, K2, D2, imageSize, R, T, R1, R2, P1, P2, Q);
cv::initUndistortRectifyMap(K1, D1, R1, P1, imageSize, CV_32F, M1l, M2l);
cv::initUndistortRectifyMap(K2, D2, R2, P2, imageSize, CV_32F, M1r, M2r);
```

But this API expects OpenCV distortion coefficients. The SDK's FOV model needs special handling.

### 10.3 FOV Distortion Model

The FOV model commonly maps distorted normalized radius `rd` and undistorted normalized radius `ru` using a parameter `omega`.

A common form is:

```text
rd = (1 / omega) * atan(2 * ru * tan(omega / 2))
```

The inverse can be written as:

```text
ru = tan(rd * omega) / (2 * tan(omega / 2))
```

The SDK reports one coefficient around `0.896`, which likely corresponds to `omega`.

This must be verified empirically because vendors can define FOV parameters differently. The implementation should isolate FOV undistortion logic so it can be replaced if the exact SDK convention differs.

### 10.4 Practical First Implementation Choice

The first implementation should support a calibration mode flag internally:

1. `raw_approx`: use images directly or with minimal preprocessing.
2. `opencv_rectify`: use OpenCV rectification with a deliberate zero-distortion approximation.
3. `fov_rectify`: use explicit FOV undistortion and stereo rectification.

Only one mode needs to be exposed in the first runnable version. The code should be structured so calibration can be corrected without rewriting SDK capture or ORB-SLAM2 loop logic.

## 11. Frame Synchronization and Dropping Policy

The SDK camera callback gives left and right images together in one callback, so the stereo pair is already synchronized at the SDK boundary.

The first version should use a latest-frame policy:

1. The callback overwrites the shared latest frame.
2. The main loop processes the latest available frame.
3. If ORB-SLAM2 is slower than 30 FPS, old frames are dropped.

This avoids latency growth.

Why dropping is acceptable:

1. Real-time demo responsiveness matters more than processing every frame.
2. ORB-SLAM2 can operate below camera FPS.
3. Processing stale frames would make the Viewer lag behind physical motion.

The frame object should contain:

```cpp
struct StereoFrame {
    cv::Mat left;
    cv::Mat right;
    double timestamp = 0.0;
    uint64_t sequence = 0;
};
```

The callback must deep-copy data:

```cpp
frame.left = cv::Mat(h, w, CV_8UC1, left).clone();
frame.right = cv::Mat(h, w, CV_8UC1, right).clone();
```

## 12. Error Handling

### 12.1 USB Device Missing

If `carina_a1088_is_device_connect()` is false, print a direct diagnostic:

```text
A1088 device not connected.
Expected lsusb to show 0906:5678.
Check Type-C orientation, USB3 cable, direct PC port, and module power.
```

Then exit with non-zero status.

### 12.2 SDK Init Failure

If `carina_a1088_init(...)` returns non-zero, print:

1. Return code.
2. SDK config path.
3. SDK database path.
4. Current `LD_LIBRARY_PATH` hint.

### 12.3 No Frames

If no image callback arrives within a timeout, print:

```text
SDK connected but no camera frames arrived within N seconds.
```

Then continue waiting or exit based on first-version behavior. For a demo, exiting after 10 seconds is clearer.

### 12.4 Invalid Frame Shape

If images are not 640x480 `CV_8UC1`, print actual width, height, and channel assumptions. Continue only if the settings file matches the runtime shape.

### 12.5 ORB-SLAM2 Tracking Loss

ORB-SLAM2 internally displays tracking state. The example should also print basic frame counters:

```text
frames_received
frames_processed
frames_dropped
last_timestamp
```

This helps separate capture problems from SLAM problems.

## 13. Build Integration

Modify:

```text
source/CMakeLists.txt
```

Add include directory:

```cmake
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/include
```

Add library directory or absolute library paths:

```text
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib/libcarina_vio_client.so
/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib/libcarina_vio.so
```

Add executable:

```cmake
add_executable(stereo_carina_a1088
Examples/Stereo/stereo_carina_a1088.cc)

target_link_libraries(stereo_carina_a1088
${PROJECT_NAME}
<carina sdk libraries>)
```

Runtime will also need:

```bash
export LD_LIBRARY_PATH=/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build:$LD_LIBRARY_PATH
```

The `pangolin-compat` path is needed because the SDK binary expects `libpangolin.so`, while this local ORB-SLAM2 setup has Pangolin 0.9 split libraries.

## 14. Run Script

Add:

```text
scripts/run_carina_a1088_orbslam2.sh
```

Responsibilities:

1. Set `LD_LIBRARY_PATH`.
2. Check that `lsusb` contains `0906:5678`.
3. Check that the ORB vocabulary exists.
4. Launch the new example with correct paths.

Proposed command inside script:

```bash
cd /home/linux-2004/ORB-SLAM2/source
./Examples/Stereo/stereo_carina_a1088 \
  ./Vocabulary/ORBvoc.txt \
  ./Examples/Stereo/CarinaA1088.yaml \
  /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml \
  /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin
```

## 15. Verification Plan

### 15.1 Hardware Verification

Run:

```bash
lsusb | grep '0906:5678'
```

Expected:

```text
0906:5678 Faraday Technology Corp. FUSB300
```

### 15.2 SDK Verification

Run:

```bash
cd /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
./run_a1088.sh
```

Expected:

```text
connect state: 1
sn: MD_FT62MS24122600005
firmware_version: 0.1.1.7
```

### 15.3 Build Verification

Run:

```bash
cd /home/linux-2004/ORB-SLAM2/source
./build.sh
```

Expected:

1. `stereo_carina_a1088` builds successfully.
2. No unresolved Carina SDK symbols.
3. No missing Pangolin link errors.

### 15.4 Runtime Verification

Run:

```bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected:

1. Carina SDK reports connected device.
2. Frame counters increase.
3. ORB-SLAM2 Viewer opens.
4. The frame display shows live camera motion.
5. ORB-SLAM2 does not crash during initialization.
6. `CameraTrajectory.txt` is written on exit.

### 15.5 SLAM Quality Verification

Move the module slowly in a textured scene.

Expected:

1. Tracking initializes.
2. Map points appear in Viewer.
3. Camera trajectory changes smoothly.
4. Slow loop-like motion does not immediately lose tracking.

If tracking fails:

1. Verify rectification.
2. Verify `Camera.bf`.
3. Verify image contrast.
4. Lower FAST thresholds.
5. Increase ORB features.
6. Revisit FOV distortion handling.

## 16. Expected Failure Modes

### 16.1 Device Falls Back to Hub Only

Symptom:

```text
lsusb shows 1a40:0101 but not 0906:5678
```

Cause:

The PC only sees the USB2 hub, not the A1088 SuperSpeed device.

Action:

1. Flip Type-C direction.
2. Use a USB3 data cable.
3. Plug directly into PC.
4. Power-cycle or reset the module.

### 16.2 SDK Works but ORB-SLAM2 Does Not Initialize

Likely causes:

1. Stereo images are not rectified.
2. Wrong baseline.
3. Wrong focal length.
4. Distortion not handled.
5. Scene lacks texture.
6. Images are too dark or blurred.

### 16.3 Viewer Starts but Tracking Is Poor

Likely causes:

1. Calibration mismatch.
2. Wide-angle distortion unmodeled.
3. Feature thresholds too high.
4. Motion too fast.
5. Low light.

### 16.4 Program Crashes on Exit

Likely causes:

1. SDK callback thread still running while buffers are destroyed.
2. ORB-SLAM2 shutdown order conflicts with SDK release.

Required shutdown order:

```text
stop capture loop
-> pause/stop/release Carina SDK
-> shutdown ORB-SLAM2
-> save trajectory
```

## 17. Implementation Milestones

### Milestone 1: Build Skeleton

1. Add `stereo_carina_a1088.cc`.
2. Link it into CMake.
3. Build without running hardware logic.

Success:

The executable exists and links.

### Milestone 2: SDK Capture Only

1. Initialize SDK.
2. Print SN and firmware.
3. Count frames.
4. Optionally show left/right preview.

Success:

Frame counter increases and preview shows live images.

### Milestone 3: ORB-SLAM2 Live Feed

1. Create ORB-SLAM2 system.
2. Feed live stereo frames into `TrackStereo`.
3. Open Viewer.
4. Save trajectory on exit.

Success:

ORB-SLAM2 runs with live MD-FT62 images.

### Milestone 4: Calibration Refinement

1. Improve `CarinaA1088.yaml`.
2. Implement or correct FOV undistortion.
3. Tune ORB parameters.

Success:

Tracking becomes stable in a textured indoor scene.

## 18. Open Questions

1. Does the SDK's FOV coefficient exactly match the common FOV camera model formula?
2. Does `T_cn_cnm1` represent camera 1 relative to camera 0 in the same direction expected by OpenCV stereo rectification?
3. Are the SDK images already undistorted or still raw distorted images?
4. Are `left` and `right` in the SDK callback the intended stereo pair for MD-FT62, or should `left1/right1` be used for this exact module configuration?

These questions do not block Milestone 1 or 2. They mainly affect tracking quality in Milestone 3 and 4.

## 19. Recommended First Implementation

Implement Milestones 1 through 3 first.

Use camera pair `left/right` from the SDK callback.

Use a latest-frame buffer with deep-copy semantics.

Use a simple initial `CarinaA1088.yaml` derived from the SDK returned calibration.

Treat calibration quality as an iteration item after live ORB-SLAM2 can run end to end.

This path gives the shortest route to a real demo:

```text
module connected
-> live images received
-> ORB-SLAM2 Viewer opens
-> trajectory saved
```

After that, calibration can be improved with concrete runtime evidence instead of designing in the abstract.

## 20. Implementation Result

Date: 2026-05-28

Built executable:

```text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/stereo_carina_a1088
```

Launch command:

```bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Runtime output directory:

```text
/home/linux-2004/ORB-SLAM2/results/carina_a1088_live
```

Observed device:

```text
sn: MD_FT62MS24122600005
sdk_version: V2.5.13
firmware_version: 0.1.1.7
```

Observed frame counters after the verified short live run:

```text
frames_received=581
frames_processed=380
frames_dropped=200
```

Trajectory result:

```text
CameraTrajectory.txt lines: 106
```

Calibration mode used:

```text
Carina.RectificationMode: "opencv_rectify"
```

Tracking notes:

```text
The live process connected to the A1088 device, opened the live tracking path, and ORB-SLAM2 reported "New map created with 284 points".
The executable saved CameraTrajectory.txt on SIGINT shutdown.
The terminal reported GLib Source ID warnings after shutdown; they did not prevent trajectory saving.
```

Next calibration action:

```text
If tracking quality is poor during hand-held movement, compare opencv_rectify against raw_approx, verify left/right versus left1/right1 camera pairing, and then implement exact FOV undistortion.
```

## 21. Performance Tuning Result

Date: 2026-05-29

The first live run showed that the camera stream was close to 30 FPS, while ORB-SLAM2 tracking and display processed fewer frames. The optimization pass added runtime switches and profiling logs.

New switches:

```bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh --preview-every 3
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh --no-preview
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

Profiling fields printed every 30 processed frames:

```text
processed_fps: ORB-SLAM2 live loop throughput for the last 30 processed frames.
rectify_ms: average stereo rectification time per processed frame.
track_ms: average ORB_SLAM2::System::TrackStereo() time per processed frame.
preview_ms: average extra left/right OpenCV preview rendering time per processed frame.
frames_dropped: camera frames overwritten by the latest-frame buffer before tracking consumed them.
```

Default tracking load was reduced by changing:

```text
ORBextractor.nFeatures: 1500 -> 1000
```

This lowers the number of ORB features extracted per frame. It usually improves speed, but it can reduce tracking robustness in weak-texture scenes.

Short benchmark command:

```bash
timeout --signal=INT 30s /home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh --no-viewer --no-preview
```

Observed result:

```text
ORBextractor.nFeatures: 1000
New map created with 288 points
processed_fps: about 26 to 29 FPS after startup
rectify_ms: about 1.4 to 1.6 ms/frame
track_ms: about 34 to 36 ms/frame
preview_ms: 0 ms/frame with --no-preview
```

Interpretation:

```text
The main remaining cost is TrackStereo(), not USB capture or rectification.
The no-viewer/no-preview profile is close to real-time 30 FPS.
For visual demos, start with --preview-every 3. If the ORB-SLAM2 Viewer is still choppy, use --no-preview. If measuring maximum tracking throughput, use --no-viewer --no-preview.
```
