# Carina A1088 Live Stereo ORB-SLAM2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a live demo where the Yaoyu/Mesiontech MD-FT62 A1088 stereo module streams camera frames through the Carina SDK into ORB-SLAM2 stereo tracking, opens the ORB-SLAM2 Viewer, and writes a trajectory file on exit.

**Architecture:** Keep ORB-SLAM2 core unchanged and adapt the device to the existing `ORB_SLAM2::System::TrackStereo()` seam. Put SDK lifecycle and callback copying in a live frame source module, put calibration and rectification in a separate deep module, and keep launch diagnostics in one script so hardware/runtime failures stay local.

**Tech Stack:** C++14, ORB-SLAM2, OpenCV 4, Pangolin, Carina SDK v2.5.13, Bash, CMake 2.8-compatible style.

---

## Scope Check

This plan implements one vertical slice:

```text
MD-FT62 / A1088 hardware
  -> Carina SDK image callback
  -> latest-frame buffer
  -> stereo rectifier
  -> ORB_SLAM2::System::TrackStereo()
  -> Viewer + CameraTrajectory.txt
```

It deliberately excludes IMU fusion, SDK pose reuse, ROS, ORB-SLAM3 migration, four-camera SLAM, online calibration, and automatic USB recovery. Those are separate projects after this live stereo path is proven.

## File Structure

Create these focused files:

- `source/Examples/Stereo/CarinaA1088/StereoFrame.h`
  - Shared frame and stats types.
  - Header-only `StereoFrameBuffer` implementation for latest-frame buffering and drop counters.

- `source/Examples/Stereo/CarinaA1088/StereoRectifier.h`
  - Public interface for loading ORB-SLAM2 stereo settings and rectifying frames.

- `source/Examples/Stereo/CarinaA1088/StereoRectifier.cc`
  - OpenCV YAML parsing, matrix validation, rectification map construction, and per-frame remapping.

- `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h`
  - Public interface for the A1088 live frame source.

- `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc`
  - Carina SDK lifecycle, callback functions, SDK buffer copying, device info printing, and shutdown order.

- `source/Examples/Stereo/stereo_carina_a1088.cc`
  - Demo executable: parse CLI, create ORB-SLAM2 system, pull frames, rectify, call `TrackStereo`, preview images, save trajectory.

- `source/Examples/Stereo/CarinaA1088.yaml`
  - Initial ORB-SLAM2 stereo settings and rectification matrices derived from the SDK-reported calibration.

- `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc`
  - Offline tests for frame copying/drop policy, rectifier behavior, and capture object construction without starting hardware.

- `scripts/run_carina_a1088_orbslam2.sh`
  - Runtime preflight and one-command launch script.

Modify these files:

- `source/CMakeLists.txt`
  - Add Carina SDK paths, support module sources, unit test executable, and live demo executable.

- `docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md`
  - Append the implementation result and verification notes after the live demo runs.

## Known Local Paths

Use these paths unless execution discovers the SDK moved:

```text
ORB-SLAM2 root: /home/linux-2004/ORB-SLAM2
ORB-SLAM2 source: /home/linux-2004/ORB-SLAM2/source
Carina SDK root: /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64
Carina SDK include: /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/include
Carina SDK lib: /home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib
```

Known working hardware state:

```text
lsusb includes 0906:5678 Faraday Technology Corp. FUSB300
SDK demo reports connect state: 1
SDK demo reports sn: MD_FT62MS24122600005
SDK demo reports sdk_version: V2.5.13
SDK demo reports firmware_version: 0.1.1.7
```

## Commit Notes

This workspace may not be a git repository. For every commit step:

Run:

```bash
git rev-parse --is-inside-work-tree
```

Expected if git is available:

```text
true
```

Then run the listed `git add` and `git commit` commands.

Expected if git is unavailable in this checkout:

```text
fatal: not a git repository
```

In that case, record the changed file list in the task notes and continue to the next task.

---

### Task 1: Add Offline Test Harness and Failing Frame Buffer Tests

**Files:**
- Create: `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc`
- Modify: `source/CMakeLists.txt`
- Test: `source/Examples/Stereo/carina_a1088_unit_tests`

- [ ] **Step 1: Write the failing tests**

Create `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc` with this full content:

```cpp
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core/core.hpp>

#include "../CarinaA1088/StereoFrame.h"

namespace {

void Check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

cv::Mat MakeImage(int rows, int cols, unsigned char value) {
    return cv::Mat(rows, cols, CV_8UC1, cv::Scalar(value));
}

void TestFrameBufferCopiesInputImages() {
    carina_a1088::StereoFrameBuffer buffer;
    cv::Mat left = MakeImage(2, 3, 10);
    cv::Mat right = MakeImage(2, 3, 20);

    Check(buffer.Push(left, right, 12.5), "Push should accept a valid stereo pair");
    left.setTo(cv::Scalar(99));
    right.setTo(cv::Scalar(88));

    carina_a1088::StereoFrame frame;
    Check(buffer.TryGetLatest(&frame), "TryGetLatest should return the latest frame");
    Check(frame.timestamp == 12.5, "timestamp should be copied");
    Check(frame.sequence == 1, "first sequence should be 1");
    Check(frame.left.at<unsigned char>(0, 0) == 10, "left image should be deep-copied");
    Check(frame.right.at<unsigned char>(0, 0) == 20, "right image should be deep-copied");
}

void TestFrameBufferCountsDroppedFrames() {
    carina_a1088::StereoFrameBuffer buffer;
    Check(buffer.Push(MakeImage(2, 2, 1), MakeImage(2, 2, 2), 1.0), "first push should pass");
    Check(buffer.Push(MakeImage(2, 2, 3), MakeImage(2, 2, 4), 2.0), "second push should pass");

    carina_a1088::StereoFrame frame;
    Check(buffer.TryGetLatest(&frame), "latest frame should be available");
    Check(frame.sequence == 2, "latest sequence should be returned");
    Check(frame.left.at<unsigned char>(0, 0) == 3, "latest left image should win");
    Check(buffer.stats().received == 2, "received count should be 2");
    Check(buffer.stats().consumed == 1, "consumed count should be 1");
    Check(buffer.stats().dropped == 1, "one unconsumed frame should be counted as dropped");
}

void TestFrameBufferRejectsInvalidPairs() {
    carina_a1088::StereoFrameBuffer buffer;
    Check(!buffer.Push(cv::Mat(), MakeImage(2, 2, 1), 1.0), "empty left image should be rejected");
    Check(!buffer.Push(MakeImage(2, 2, 1), MakeImage(3, 2, 1), 1.0), "size mismatch should be rejected");
    Check(!buffer.Push(cv::Mat(2, 2, CV_8UC3), MakeImage(2, 2, 1), 1.0), "non-gray left image should be rejected");
    Check(buffer.stats().received == 0, "invalid pairs should not change stats");
}

}  // namespace

int main() {
    try {
        TestFrameBufferCopiesInputImages();
        TestFrameBufferCountsDroppedFrames();
        TestFrameBufferRejectsInvalidPairs();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "PASS: carina_a1088_unit_tests" << std::endl;
    return 0;
}
```

- [ ] **Step 2: Add the unit test target**

In `source/CMakeLists.txt`, insert this block immediately after the existing `stereo_euroc` target:

```cmake
add_executable(carina_a1088_unit_tests
Examples/Stereo/tests/carina_a1088_unit_tests.cc)
target_link_libraries(carina_a1088_unit_tests ${OpenCV_LIBS})
```

- [ ] **Step 3: Run the test build to verify it fails for the right reason**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
```

Expected: FAIL with a compiler error containing:

```text
../CarinaA1088/StereoFrame.h: No such file or directory
```

- [ ] **Step 4: Commit**

```bash
git add source/CMakeLists.txt source/Examples/Stereo/tests/carina_a1088_unit_tests.cc
git commit -m "test: add carina a1088 unit test harness"
```

---

### Task 2: Implement StereoFrame and Latest-Frame Buffer

**Files:**
- Create: `source/Examples/Stereo/CarinaA1088/StereoFrame.h`
- Test: `source/Examples/Stereo/carina_a1088_unit_tests`

- [ ] **Step 1: Create the frame and buffer module**

Create `source/Examples/Stereo/CarinaA1088/StereoFrame.h` with this full content:

```cpp
#ifndef ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_FRAME_H
#define ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_FRAME_H

#include <stdint.h>

#include <chrono>
#include <condition_variable>
#include <mutex>

#include <opencv2/core/core.hpp>

namespace carina_a1088 {

struct StereoFrame {
    cv::Mat left;
    cv::Mat right;
    double timestamp = 0.0;
    uint64_t sequence = 0;

    bool empty() const {
        return left.empty() || right.empty();
    }
};

struct FrameStats {
    uint64_t received = 0;
    uint64_t consumed = 0;
    uint64_t dropped = 0;
    double last_timestamp = 0.0;
};

class StereoFrameBuffer {
public:
    bool Push(const cv::Mat& left, const cv::Mat& right, double timestamp) {
        if (!IsValidPair(left, right)) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (has_frame_ && latest_.sequence != last_consumed_sequence_) {
            ++stats_.dropped;
        }

        latest_.left = left.clone();
        latest_.right = right.clone();
        latest_.timestamp = timestamp;
        latest_.sequence = next_sequence_++;
        has_frame_ = true;
        ++stats_.received;
        stats_.last_timestamp = timestamp;
        condition_.notify_all();
        return true;
    }

    bool TryGetLatest(StereoFrame* frame) {
        if (frame == nullptr) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_frame_ || latest_.sequence == last_consumed_sequence_) {
            return false;
        }

        CopyLatestLocked(frame);
        return true;
    }

    bool WaitForFrame(StereoFrame* frame, std::chrono::milliseconds timeout) {
        if (frame == nullptr) {
            return false;
        }

        std::unique_lock<std::mutex> lock(mutex_);
        const bool ready = condition_.wait_for(lock, timeout, [this]() {
            return stopped_ || (has_frame_ && latest_.sequence != last_consumed_sequence_);
        });

        if (!ready || stopped_ || !has_frame_ || latest_.sequence == last_consumed_sequence_) {
            return false;
        }

        CopyLatestLocked(frame);
        return true;
    }

    void Stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = true;
        condition_.notify_all();
    }

    FrameStats stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    static bool IsValidPair(const cv::Mat& left, const cv::Mat& right) {
        return !left.empty() &&
               !right.empty() &&
               left.size() == right.size() &&
               left.type() == CV_8UC1 &&
               right.type() == CV_8UC1;
    }

    void CopyLatestLocked(StereoFrame* frame) {
        frame->left = latest_.left.clone();
        frame->right = latest_.right.clone();
        frame->timestamp = latest_.timestamp;
        frame->sequence = latest_.sequence;
        last_consumed_sequence_ = latest_.sequence;
        ++stats_.consumed;
    }

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    StereoFrame latest_;
    FrameStats stats_;
    bool has_frame_ = false;
    bool stopped_ = false;
    uint64_t next_sequence_ = 1;
    uint64_t last_consumed_sequence_ = 0;
};

}  // namespace carina_a1088

#endif  // ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_FRAME_H
```

- [ ] **Step 2: Build the unit tests**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
```

Expected: PASS build, producing:

```text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

- [ ] **Step 3: Run the unit tests**

Run:

```bash
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

Expected:

```text
PASS: carina_a1088_unit_tests
```

- [ ] **Step 4: Commit**

```bash
git add source/Examples/Stereo/CarinaA1088/StereoFrame.h
git commit -m "feat: add carina a1088 stereo frame buffer"
```

---

### Task 3: Add Failing StereoRectifier Tests

**Files:**
- Modify: `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc`
- Test: `source/Examples/Stereo/carina_a1088_unit_tests`

- [ ] **Step 1: Extend the unit test file**

Replace `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc` with this full content:

```cpp
#include <cstdio>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core/core.hpp>

#include "../CarinaA1088/StereoFrame.h"
#include "../CarinaA1088/StereoRectifier.h"

namespace {

void Check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

cv::Mat MakeImage(int rows, int cols, unsigned char value) {
    return cv::Mat(rows, cols, CV_8UC1, cv::Scalar(value));
}

void WriteIdentitySettings(const std::string& path, const std::string& mode) {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    fs << "Camera.width" << 4;
    fs << "Camera.height" << 3;
    fs << "Camera.bf" << 1.0;
    fs << "Carina.RectificationMode" << mode;

    cv::Mat K = (cv::Mat_<double>(3, 3) << 1.0, 0.0, 0.0,
                                          0.0, 1.0, 0.0,
                                          0.0, 0.0, 1.0);
    cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
    cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat P = (cv::Mat_<double>(3, 4) << 1.0, 0.0, 0.0, 0.0,
                                          0.0, 1.0, 0.0, 0.0,
                                          0.0, 0.0, 1.0, 0.0);

    fs << "LEFT.K" << K;
    fs << "RIGHT.K" << K;
    fs << "LEFT.D" << D;
    fs << "RIGHT.D" << D;
    fs << "LEFT.R" << R;
    fs << "RIGHT.R" << R;
    fs << "LEFT.P" << P;
    fs << "RIGHT.P" << P;
}

void TestFrameBufferCopiesInputImages() {
    carina_a1088::StereoFrameBuffer buffer;
    cv::Mat left = MakeImage(2, 3, 10);
    cv::Mat right = MakeImage(2, 3, 20);

    Check(buffer.Push(left, right, 12.5), "Push should accept a valid stereo pair");
    left.setTo(cv::Scalar(99));
    right.setTo(cv::Scalar(88));

    carina_a1088::StereoFrame frame;
    Check(buffer.TryGetLatest(&frame), "TryGetLatest should return the latest frame");
    Check(frame.timestamp == 12.5, "timestamp should be copied");
    Check(frame.sequence == 1, "first sequence should be 1");
    Check(frame.left.at<unsigned char>(0, 0) == 10, "left image should be deep-copied");
    Check(frame.right.at<unsigned char>(0, 0) == 20, "right image should be deep-copied");
}

void TestFrameBufferCountsDroppedFrames() {
    carina_a1088::StereoFrameBuffer buffer;
    Check(buffer.Push(MakeImage(2, 2, 1), MakeImage(2, 2, 2), 1.0), "first push should pass");
    Check(buffer.Push(MakeImage(2, 2, 3), MakeImage(2, 2, 4), 2.0), "second push should pass");

    carina_a1088::StereoFrame frame;
    Check(buffer.TryGetLatest(&frame), "latest frame should be available");
    Check(frame.sequence == 2, "latest sequence should be returned");
    Check(frame.left.at<unsigned char>(0, 0) == 3, "latest left image should win");
    Check(buffer.stats().received == 2, "received count should be 2");
    Check(buffer.stats().consumed == 1, "consumed count should be 1");
    Check(buffer.stats().dropped == 1, "one unconsumed frame should be counted as dropped");
}

void TestFrameBufferRejectsInvalidPairs() {
    carina_a1088::StereoFrameBuffer buffer;
    Check(!buffer.Push(cv::Mat(), MakeImage(2, 2, 1), 1.0), "empty left image should be rejected");
    Check(!buffer.Push(MakeImage(2, 2, 1), MakeImage(3, 2, 1), 1.0), "size mismatch should be rejected");
    Check(!buffer.Push(cv::Mat(2, 2, CV_8UC3), MakeImage(2, 2, 1), 1.0), "non-gray left image should be rejected");
    Check(buffer.stats().received == 0, "invalid pairs should not change stats");
}

void TestRectifierRawApproxCopiesFrames() {
    const std::string settings_path = "/tmp/carina_a1088_rectifier_raw_approx.yml";
    WriteIdentitySettings(settings_path, "raw_approx");

    carina_a1088::StereoRectifier rectifier;
    std::string error;
    Check(rectifier.Load(settings_path, &error), "raw_approx settings should load: " + error);

    carina_a1088::StereoFrame input;
    input.left = MakeImage(3, 4, 7);
    input.right = MakeImage(3, 4, 9);
    input.timestamp = 3.25;
    input.sequence = 42;

    carina_a1088::StereoFrame output;
    Check(rectifier.Rectify(input, &output, &error), "raw_approx rectification should pass: " + error);
    input.left.setTo(cv::Scalar(100));
    input.right.setTo(cv::Scalar(101));

    Check(output.left.at<unsigned char>(0, 0) == 7, "raw_approx left output should be cloned");
    Check(output.right.at<unsigned char>(0, 0) == 9, "raw_approx right output should be cloned");
    Check(output.timestamp == 3.25, "timestamp should be preserved");
    Check(output.sequence == 42, "sequence should be preserved");
    std::remove(settings_path.c_str());
}

void TestRectifierOpenCvIdentityKeepsPixels() {
    const std::string settings_path = "/tmp/carina_a1088_rectifier_opencv_identity.yml";
    WriteIdentitySettings(settings_path, "opencv_rectify");

    carina_a1088::StereoRectifier rectifier;
    std::string error;
    Check(rectifier.Load(settings_path, &error), "opencv_rectify settings should load: " + error);

    carina_a1088::StereoFrame input;
    input.left = MakeImage(3, 4, 11);
    input.right = MakeImage(3, 4, 13);
    input.timestamp = 4.5;
    input.sequence = 7;

    carina_a1088::StereoFrame output;
    Check(rectifier.Rectify(input, &output, &error), "opencv_rectify identity rectification should pass: " + error);

    Check(output.left.at<unsigned char>(0, 0) == 11, "identity map should keep left pixels");
    Check(output.right.at<unsigned char>(0, 0) == 13, "identity map should keep right pixels");
    Check(output.timestamp == 4.5, "timestamp should be preserved");
    Check(output.sequence == 7, "sequence should be preserved");
    std::remove(settings_path.c_str());
}

}  // namespace

int main() {
    try {
        TestFrameBufferCopiesInputImages();
        TestFrameBufferCountsDroppedFrames();
        TestFrameBufferRejectsInvalidPairs();
        TestRectifierRawApproxCopiesFrames();
        TestRectifierOpenCvIdentityKeepsPixels();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "PASS: carina_a1088_unit_tests" << std::endl;
    return 0;
}
```

- [ ] **Step 2: Run the test build to verify it fails for the right reason**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
```

Expected: FAIL with a compiler error containing:

```text
../CarinaA1088/StereoRectifier.h: No such file or directory
```

- [ ] **Step 3: Commit**

```bash
git add source/Examples/Stereo/tests/carina_a1088_unit_tests.cc
git commit -m "test: cover carina stereo rectifier"
```

---

### Task 4: Implement StereoRectifier and Initial ORB-SLAM2 Settings

**Files:**
- Create: `source/Examples/Stereo/CarinaA1088/StereoRectifier.h`
- Create: `source/Examples/Stereo/CarinaA1088/StereoRectifier.cc`
- Create: `source/Examples/Stereo/CarinaA1088.yaml`
- Modify: `source/CMakeLists.txt`
- Test: `source/Examples/Stereo/carina_a1088_unit_tests`

- [ ] **Step 1: Create the rectifier interface**

Create `source/Examples/Stereo/CarinaA1088/StereoRectifier.h` with this full content:

```cpp
#ifndef ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_RECTIFIER_H
#define ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_RECTIFIER_H

#include <string>

#include <opencv2/core/core.hpp>

#include "StereoFrame.h"

namespace carina_a1088 {

enum class RectificationMode {
    RawApprox,
    OpenCvRectify
};

class StereoRectifier {
public:
    bool Load(const std::string& settings_path, std::string* error);
    bool Rectify(const StereoFrame& input, StereoFrame* output, std::string* error) const;

    RectificationMode mode() const {
        return mode_;
    }

    cv::Size image_size() const {
        return image_size_;
    }

    double bf() const {
        return bf_;
    }

private:
    static bool ParseMode(const std::string& text, RectificationMode* mode, std::string* error);
    static bool ReadRequiredMat(cv::FileStorage* settings, const std::string& key, cv::Mat* value, std::string* error);
    static bool ReadRequiredInt(cv::FileStorage* settings, const std::string& key, int* value, std::string* error);
    static bool ReadRequiredDouble(cv::FileStorage* settings, const std::string& key, double* value, std::string* error);
    static void SetError(std::string* error, const std::string& message);
    bool ValidateInput(const StereoFrame& input, std::string* error) const;

    RectificationMode mode_ = RectificationMode::OpenCvRectify;
    cv::Size image_size_;
    double bf_ = 0.0;
    cv::Mat left_map_1_;
    cv::Mat left_map_2_;
    cv::Mat right_map_1_;
    cv::Mat right_map_2_;
};

}  // namespace carina_a1088

#endif  // ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_STEREO_RECTIFIER_H
```

- [ ] **Step 2: Create the rectifier implementation**

Create `source/Examples/Stereo/CarinaA1088/StereoRectifier.cc` with this full content:

```cpp
#include "StereoRectifier.h"

#include <sstream>

#include <opencv2/imgproc/imgproc.hpp>

namespace carina_a1088 {

bool StereoRectifier::Load(const std::string& settings_path, std::string* error) {
    cv::FileStorage settings(settings_path, cv::FileStorage::READ);
    if (!settings.isOpened()) {
        SetError(error, "could not open settings file: " + settings_path);
        return false;
    }

    int width = 0;
    int height = 0;
    if (!ReadRequiredInt(&settings, "Camera.width", &width, error) ||
        !ReadRequiredInt(&settings, "Camera.height", &height, error) ||
        !ReadRequiredDouble(&settings, "Camera.bf", &bf_, error)) {
        return false;
    }

    image_size_ = cv::Size(width, height);

    std::string mode_text = "opencv_rectify";
    if (!settings["Carina.RectificationMode"].empty()) {
        settings["Carina.RectificationMode"] >> mode_text;
    }
    if (!ParseMode(mode_text, &mode_, error)) {
        return false;
    }

    if (mode_ == RectificationMode::RawApprox) {
        return true;
    }

    cv::Mat left_k;
    cv::Mat right_k;
    cv::Mat left_d;
    cv::Mat right_d;
    cv::Mat left_r;
    cv::Mat right_r;
    cv::Mat left_p;
    cv::Mat right_p;

    if (!ReadRequiredMat(&settings, "LEFT.K", &left_k, error) ||
        !ReadRequiredMat(&settings, "RIGHT.K", &right_k, error) ||
        !ReadRequiredMat(&settings, "LEFT.D", &left_d, error) ||
        !ReadRequiredMat(&settings, "RIGHT.D", &right_d, error) ||
        !ReadRequiredMat(&settings, "LEFT.R", &left_r, error) ||
        !ReadRequiredMat(&settings, "RIGHT.R", &right_r, error) ||
        !ReadRequiredMat(&settings, "LEFT.P", &left_p, error) ||
        !ReadRequiredMat(&settings, "RIGHT.P", &right_p, error)) {
        return false;
    }

    cv::initUndistortRectifyMap(left_k, left_d, left_r, left_p.rowRange(0, 3).colRange(0, 3),
                                image_size_, CV_32F, left_map_1_, left_map_2_);
    cv::initUndistortRectifyMap(right_k, right_d, right_r, right_p.rowRange(0, 3).colRange(0, 3),
                                image_size_, CV_32F, right_map_1_, right_map_2_);
    return true;
}

bool StereoRectifier::Rectify(const StereoFrame& input, StereoFrame* output, std::string* error) const {
    if (output == nullptr) {
        SetError(error, "output frame pointer is null");
        return false;
    }
    if (!ValidateInput(input, error)) {
        return false;
    }

    output->timestamp = input.timestamp;
    output->sequence = input.sequence;

    if (mode_ == RectificationMode::RawApprox) {
        output->left = input.left.clone();
        output->right = input.right.clone();
        return true;
    }

    if (left_map_1_.empty() || left_map_2_.empty() || right_map_1_.empty() || right_map_2_.empty()) {
        SetError(error, "opencv rectification maps are empty");
        return false;
    }

    cv::remap(input.left, output->left, left_map_1_, left_map_2_, cv::INTER_LINEAR);
    cv::remap(input.right, output->right, right_map_1_, right_map_2_, cv::INTER_LINEAR);
    return true;
}

bool StereoRectifier::ParseMode(const std::string& text, RectificationMode* mode, std::string* error) {
    if (mode == nullptr) {
        SetError(error, "mode pointer is null");
        return false;
    }
    if (text == "raw_approx") {
        *mode = RectificationMode::RawApprox;
        return true;
    }
    if (text == "opencv_rectify") {
        *mode = RectificationMode::OpenCvRectify;
        return true;
    }

    SetError(error, "unknown Carina.RectificationMode: " + text);
    return false;
}

bool StereoRectifier::ReadRequiredMat(cv::FileStorage* settings, const std::string& key, cv::Mat* value, std::string* error) {
    if (settings == nullptr || value == nullptr) {
        SetError(error, "invalid ReadRequiredMat arguments");
        return false;
    }
    (*settings)[key] >> *value;
    if (value->empty()) {
        SetError(error, "missing matrix setting: " + key);
        return false;
    }
    return true;
}

bool StereoRectifier::ReadRequiredInt(cv::FileStorage* settings, const std::string& key, int* value, std::string* error) {
    if (settings == nullptr || value == nullptr) {
        SetError(error, "invalid ReadRequiredInt arguments");
        return false;
    }
    if ((*settings)[key].empty()) {
        SetError(error, "missing integer setting: " + key);
        return false;
    }
    *value = static_cast<int>((*settings)[key]);
    if (*value <= 0) {
        std::ostringstream message;
        message << "setting must be positive: " << key << "=" << *value;
        SetError(error, message.str());
        return false;
    }
    return true;
}

bool StereoRectifier::ReadRequiredDouble(cv::FileStorage* settings, const std::string& key, double* value, std::string* error) {
    if (settings == nullptr || value == nullptr) {
        SetError(error, "invalid ReadRequiredDouble arguments");
        return false;
    }
    if ((*settings)[key].empty()) {
        SetError(error, "missing numeric setting: " + key);
        return false;
    }
    *value = static_cast<double>((*settings)[key]);
    if (*value <= 0.0) {
        std::ostringstream message;
        message << "setting must be positive: " << key << "=" << *value;
        SetError(error, message.str());
        return false;
    }
    return true;
}

void StereoRectifier::SetError(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
}

bool StereoRectifier::ValidateInput(const StereoFrame& input, std::string* error) const {
    if (input.left.empty() || input.right.empty()) {
        SetError(error, "input stereo frame is empty");
        return false;
    }
    if (input.left.type() != CV_8UC1 || input.right.type() != CV_8UC1) {
        SetError(error, "input stereo frame must be CV_8UC1");
        return false;
    }
    if (input.left.size() != image_size_ || input.right.size() != image_size_) {
        std::ostringstream message;
        message << "input frame size does not match settings; expected "
                << image_size_.width << "x" << image_size_.height
                << ", got left " << input.left.cols << "x" << input.left.rows
                << ", right " << input.right.cols << "x" << input.right.rows;
        SetError(error, message.str());
        return false;
    }
    return true;
}

}  // namespace carina_a1088
```

- [ ] **Step 3: Add the initial A1088 ORB-SLAM2 settings**

Create `source/Examples/Stereo/CarinaA1088.yaml` with this full content:

```yaml
%YAML:1.0

Carina.RectificationMode: "opencv_rectify"

Camera.fx: 225.1632010678388
Camera.fy: 225.0436914827571
Camera.cx: 324.2067547192306
Camera.cy: 241.0005548099031
Camera.k1: 0.0
Camera.k2: 0.0
Camera.p1: 0.0
Camera.p2: 0.0
Camera.k3: 0.0
Camera.width: 640
Camera.height: 480
Camera.fps: 30.0
Camera.bf: 18.93
Camera.RGB: 1

ThDepth: 35.0

ORBextractor.nFeatures: 1500
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7

Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3
Viewer.ViewpointX: 0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500

LEFT.height: 480
LEFT.width: 640
LEFT.K: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [225.1632010678388, 0.0, 324.2067547192306,
          0.0, 225.0436914827571, 241.0005548099031,
          0.0, 0.0, 1.0]
LEFT.D: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [0.0, 0.0, 0.0, 0.0, 0.0]
LEFT.R: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [1.0, 0.0, 0.0,
          0.0, 1.0, 0.0,
          0.0, 0.0, 1.0]
LEFT.P: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [225.1632010678388, 0.0, 324.2067547192306, 0.0,
          0.0, 225.0436914827571, 241.0005548099031, 0.0,
          0.0, 0.0, 1.0, 0.0]

RIGHT.height: 480
RIGHT.width: 640
RIGHT.K: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [223.4585229978557, 0.0, 314.0446301533052,
          0.0, 223.2643194222322, 239.1909773946139,
          0.0, 0.0, 1.0]
RIGHT.D: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [0.0, 0.0, 0.0, 0.0, 0.0]
RIGHT.R: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [1.0, 0.0, 0.0,
          0.0, 1.0, 0.0,
          0.0, 0.0, 1.0]
RIGHT.P: !!opencv-matrix
   rows: 3
   cols: 4
   dt: d
   data: [225.1632010678388, 0.0, 324.2067547192306, -18.93,
          0.0, 225.0436914827571, 241.0005548099031, 0.0,
          0.0, 0.0, 1.0, 0.0]
```

- [ ] **Step 4: Link the rectifier into the unit test target**

In `source/CMakeLists.txt`, replace the Task 1 unit test block with:

```cmake
add_executable(carina_a1088_unit_tests
Examples/Stereo/tests/carina_a1088_unit_tests.cc
Examples/Stereo/CarinaA1088/StereoRectifier.cc)
target_link_libraries(carina_a1088_unit_tests ${OpenCV_LIBS})
```

- [ ] **Step 5: Build and run the unit tests**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

Expected:

```text
PASS: carina_a1088_unit_tests
```

- [ ] **Step 6: Commit**

```bash
git add source/CMakeLists.txt source/Examples/Stereo/CarinaA1088/StereoRectifier.h source/Examples/Stereo/CarinaA1088/StereoRectifier.cc source/Examples/Stereo/CarinaA1088.yaml
git commit -m "feat: add carina a1088 stereo rectifier"
```

---

### Task 5: Add Carina A1088 SDK Capture Adapter

**Files:**
- Create: `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h`
- Create: `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc`
- Modify: `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc`
- Modify: `source/CMakeLists.txt`
- Test: `source/Examples/Stereo/carina_a1088_unit_tests`

- [ ] **Step 1: Add a failing capture construction test**

Add this include to `source/Examples/Stereo/tests/carina_a1088_unit_tests.cc` below the existing rectifier include:

```cpp
#include "../CarinaA1088/CarinaA1088Capture.h"
```

Add this function before the closing anonymous namespace:

```cpp
void TestCaptureInitialStatsDoNotRequireHardware() {
    carina_a1088::CarinaA1088Capture capture("/tmp/nonexistent_config.yaml", "/tmp/nonexistent_database.bin");
    carina_a1088::FrameStats stats = capture.stats();
    Check(stats.received == 0, "new capture should have zero received frames");
    Check(stats.consumed == 0, "new capture should have zero consumed frames");
    Check(stats.dropped == 0, "new capture should have zero dropped frames");
}
```

Call it in `main()` after `TestRectifierOpenCvIdentityKeepsPixels();`:

```cpp
        TestCaptureInitialStatsDoNotRequireHardware();
```

- [ ] **Step 2: Run the test build to verify it fails for the right reason**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
```

Expected: FAIL with a compiler error containing:

```text
../CarinaA1088/CarinaA1088Capture.h: No such file or directory
```

- [ ] **Step 3: Create the capture interface**

Create `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h` with this full content:

```cpp
#ifndef ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H
#define ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H

#include <chrono>
#include <iosfwd>
#include <mutex>
#include <string>

#include "StereoFrame.h"

struct carina_points;

namespace carina_a1088 {

class CarinaA1088Capture {
public:
    CarinaA1088Capture(const std::string& custom_config_path, const std::string& database_path);
    ~CarinaA1088Capture();

    bool Start(std::string* error);
    void Stop();
    bool WaitForFrame(StereoFrame* frame, std::chrono::milliseconds timeout);
    FrameStats stats() const;
    void PrintDeviceInfo(std::ostream& os) const;

private:
    static void PoseCallback(float* pose, double timestamp, void* user_data);
    static void VsyncCallback(double timestamp, void* user_data);
    static void ImuCallback(float* imu, double timestamp, void* user_data);
    static void CameraCallback(char* img0, char* img1, char* img2, char* img3,
                               double timestamp, int width, int height, void* user_data);
    static void PointsCallback(struct carina_points* points, double timestamp, void* user_data);
    static void EventCallback(unsigned char event, void* user_data);

    static bool ReadTextFile(const std::string& path, std::string* contents, std::string* error);
    static void SetError(std::string* error, const std::string& message);
    static CarinaA1088Capture* ActiveInstance();
    static void SetActiveInstance(CarinaA1088Capture* instance);

    void OnCamera(char* img0, char* img1, double timestamp, int width, int height);

    std::string custom_config_path_;
    std::string database_path_;
    StereoFrameBuffer buffer_;
    bool started_ = false;

    static std::mutex active_mutex_;
    static CarinaA1088Capture* active_instance_;
};

}  // namespace carina_a1088

#endif  // ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H
```

- [ ] **Step 4: Create the capture implementation**

Create `source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc` with this full content:

```cpp
#include "CarinaA1088Capture.h"

#include <fstream>
#include <iostream>
#include <sstream>

#include <opencv2/core/core.hpp>

#include "carina_a1088.h"

namespace carina_a1088 {

std::mutex CarinaA1088Capture::active_mutex_;
CarinaA1088Capture* CarinaA1088Capture::active_instance_ = nullptr;

CarinaA1088Capture::CarinaA1088Capture(const std::string& custom_config_path, const std::string& database_path)
    : custom_config_path_(custom_config_path), database_path_(database_path) {}

CarinaA1088Capture::~CarinaA1088Capture() {
    Stop();
}

bool CarinaA1088Capture::Start(std::string* error) {
    if (started_) {
        return true;
    }

    std::string custom_config;
    if (!ReadTextFile(custom_config_path_, &custom_config, error)) {
        return false;
    }

    SetActiveInstance(this);

    int init_result = carina_a1088_init(const_cast<char*>(custom_config.c_str()),
                                        const_cast<char*>(database_path_.c_str()));
    if (init_result != 0) {
        SetActiveInstance(nullptr);
        std::ostringstream message;
        message << "carina_a1088_init failed with code " << init_result
                << "; config=" << custom_config_path_
                << "; database=" << database_path_;
        SetError(error, message.str());
        return false;
    }

    int start_result = carina_a1088_start(&CarinaA1088Capture::PoseCallback,
                                          &CarinaA1088Capture::VsyncCallback,
                                          &CarinaA1088Capture::ImuCallback,
                                          &CarinaA1088Capture::CameraCallback,
                                          &CarinaA1088Capture::PointsCallback,
                                          &CarinaA1088Capture::EventCallback,
                                          this);
    if (start_result != 0) {
        carina_a1088_release();
        SetActiveInstance(nullptr);
        std::ostringstream message;
        message << "carina_a1088_start failed with code " << start_result;
        SetError(error, message.str());
        return false;
    }

    int resume_result = carina_a1088_resume();
    if (resume_result != 0) {
        carina_a1088_stop();
        carina_a1088_release();
        SetActiveInstance(nullptr);
        std::ostringstream message;
        message << "carina_a1088_resume failed with code " << resume_result;
        SetError(error, message.str());
        return false;
    }

    if (!carina_a1088_is_device_connect()) {
        carina_a1088_pause();
        carina_a1088_stop();
        carina_a1088_release();
        SetActiveInstance(nullptr);
        SetError(error, "A1088 device not connected; expected lsusb to show 0906:5678");
        return false;
    }

    started_ = true;
    return true;
}

void CarinaA1088Capture::Stop() {
    buffer_.Stop();
    if (!started_) {
        if (ActiveInstance() == this) {
            SetActiveInstance(nullptr);
        }
        return;
    }

    carina_a1088_pause();
    carina_a1088_stop();
    carina_a1088_release();
    started_ = false;

    if (ActiveInstance() == this) {
        SetActiveInstance(nullptr);
    }
}

bool CarinaA1088Capture::WaitForFrame(StereoFrame* frame, std::chrono::milliseconds timeout) {
    return buffer_.WaitForFrame(frame, timeout);
}

FrameStats CarinaA1088Capture::stats() const {
    return buffer_.stats();
}

void CarinaA1088Capture::PrintDeviceInfo(std::ostream& os) const {
    char* sn = carina_a1088_get_sn();
    char* sdk_version = carina_a1088_get_sdk_version();
    char* firmware_version = carina_a1088_get_firmware_version();
    char* camera_parameters = carina_a1088_get_cam_param();

    os << "Carina A1088 device connected" << std::endl;
    os << "sn: " << (sn != nullptr ? sn : "<null>") << std::endl;
    os << "sdk_version: " << (sdk_version != nullptr ? sdk_version : "<null>") << std::endl;
    os << "firmware_version: " << (firmware_version != nullptr ? firmware_version : "<null>") << std::endl;
    os << "cam_param:" << std::endl << (camera_parameters != nullptr ? camera_parameters : "<null>") << std::endl;
}

void CarinaA1088Capture::PoseCallback(float*, double, void*) {}

void CarinaA1088Capture::VsyncCallback(double, void*) {}

void CarinaA1088Capture::ImuCallback(float*, double, void*) {}

void CarinaA1088Capture::CameraCallback(char* img0, char* img1, char*, char*,
                                        double timestamp, int width, int height, void*) {
    CarinaA1088Capture* instance = ActiveInstance();
    if (instance != nullptr) {
        instance->OnCamera(img0, img1, timestamp, width, height);
    }
}

void CarinaA1088Capture::PointsCallback(struct carina_points*, double, void*) {}

void CarinaA1088Capture::EventCallback(unsigned char, void*) {}

bool CarinaA1088Capture::ReadTextFile(const std::string& path, std::string* contents, std::string* error) {
    if (contents == nullptr) {
        SetError(error, "contents pointer is null");
        return false;
    }

    std::ifstream input(path.c_str(), std::ios::in);
    if (!input.is_open()) {
        SetError(error, "could not open file: " + path);
        return false;
    }

    std::ostringstream buffer;
    buffer << input.rdbuf();
    *contents = buffer.str();
    return true;
}

void CarinaA1088Capture::SetError(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
}

CarinaA1088Capture* CarinaA1088Capture::ActiveInstance() {
    std::lock_guard<std::mutex> lock(active_mutex_);
    return active_instance_;
}

void CarinaA1088Capture::SetActiveInstance(CarinaA1088Capture* instance) {
    std::lock_guard<std::mutex> lock(active_mutex_);
    active_instance_ = instance;
}

void CarinaA1088Capture::OnCamera(char* img0, char* img1, double timestamp, int width, int height) {
    if (img0 == nullptr || img1 == nullptr || width <= 0 || height <= 0) {
        return;
    }

    cv::Mat left(height, width, CV_8UC1, reinterpret_cast<unsigned char*>(img0));
    cv::Mat right(height, width, CV_8UC1, reinterpret_cast<unsigned char*>(img1));
    buffer_.Push(left, right, timestamp);
}

}  // namespace carina_a1088
```

- [ ] **Step 5: Add Carina SDK paths and link the capture adapter**

In `source/CMakeLists.txt`, add this after `find_package(Pangolin REQUIRED)`:

```cmake
find_package(Threads REQUIRED)

set(CARINA_A1088_SDK_ROOT "/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64" CACHE PATH "Carina A1088 SDK root")
set(CARINA_A1088_INCLUDE_DIR "${CARINA_A1088_SDK_ROOT}/include")
set(CARINA_A1088_LIBRARY_DIR "${CARINA_A1088_SDK_ROOT}/lib")
set(CARINA_A1088_LIBRARIES
${CARINA_A1088_LIBRARY_DIR}/libcarina_vio_client.so
${CARINA_A1088_LIBRARY_DIR}/libcarina_vio.so
${CARINA_A1088_LIBRARY_DIR}/libcarina_client.so
)
```

Add `${CARINA_A1088_INCLUDE_DIR}` to the existing `include_directories(...)` block:

```cmake
include_directories(
${PROJECT_SOURCE_DIR}
${PROJECT_SOURCE_DIR}/include
${EIGEN3_INCLUDE_DIR}
${Pangolin_INCLUDE_DIRS}
${CARINA_A1088_INCLUDE_DIR}
)
```

Replace the unit test target with:

```cmake
add_executable(carina_a1088_unit_tests
Examples/Stereo/tests/carina_a1088_unit_tests.cc
Examples/Stereo/CarinaA1088/StereoRectifier.cc
Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc)
target_link_libraries(carina_a1088_unit_tests
${OpenCV_LIBS}
${CARINA_A1088_LIBRARIES}
${CMAKE_THREAD_LIBS_INIT}
)
```

- [ ] **Step 6: Build and run the unit tests**

Run:

```bash
cmake -S /home/linux-2004/ORB-SLAM2/source -B /home/linux-2004/ORB-SLAM2/source/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 \
  -DPangolin_DIR=/home/linux-2004/ORB-SLAM2/deps/Pangolin-build
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target carina_a1088_unit_tests --parallel "$(nproc)"
export LD_LIBRARY_PATH="/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:${LD_LIBRARY_PATH:-}"
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
```

Expected:

```text
PASS: carina_a1088_unit_tests
```

- [ ] **Step 7: Commit**

```bash
git add source/CMakeLists.txt source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.h source/Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc source/Examples/Stereo/tests/carina_a1088_unit_tests.cc
git commit -m "feat: add carina a1088 capture adapter"
```

---

### Task 6: Add the Live ORB-SLAM2 Stereo Executable

**Files:**
- Create: `source/Examples/Stereo/stereo_carina_a1088.cc`
- Modify: `source/CMakeLists.txt`
- Test: `source/Examples/Stereo/stereo_carina_a1088`

- [ ] **Step 1: Add the executable target before the source file exists**

In `source/CMakeLists.txt`, insert this block after the `stereo_euroc` target and before `carina_a1088_unit_tests`:

```cmake
add_executable(stereo_carina_a1088
Examples/Stereo/stereo_carina_a1088.cc
Examples/Stereo/CarinaA1088/StereoRectifier.cc
Examples/Stereo/CarinaA1088/CarinaA1088Capture.cc)
target_link_libraries(stereo_carina_a1088
${PROJECT_NAME}
${CARINA_A1088_LIBRARIES}
${CMAKE_THREAD_LIBS_INIT}
)
```

- [ ] **Step 2: Run the build to verify it fails for the right reason**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target stereo_carina_a1088 --parallel "$(nproc)"
```

Expected: FAIL with a CMake or compiler message containing:

```text
stereo_carina_a1088.cc
```

- [ ] **Step 3: Create the live executable**

Create `source/Examples/Stereo/stereo_carina_a1088.cc` with this full content:

```cpp
#include <signal.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <string>

#include <opencv2/highgui/highgui.hpp>

#include "System.h"
#include "CarinaA1088/CarinaA1088Capture.h"
#include "CarinaA1088/StereoRectifier.h"

namespace {

std::atomic<bool> g_should_stop(false);

void SignalHandler(int) {
    g_should_stop.store(true);
}

void PrintUsage(const char* program) {
    std::cerr << "Usage: " << program << " path_to_vocabulary path_to_settings path_to_carina_config path_to_carina_database" << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        PrintUsage(argv[0]);
        return 2;
    }

    const std::string vocabulary_path = argv[1];
    const std::string settings_path = argv[2];
    const std::string carina_config_path = argv[3];
    const std::string carina_database_path = argv[4];

    signal(SIGINT, SignalHandler);
    signal(SIGTERM, SignalHandler);

    carina_a1088::StereoRectifier rectifier;
    std::string error;
    if (!rectifier.Load(settings_path, &error)) {
        std::cerr << "ERROR: failed to load rectifier: " << error << std::endl;
        return 1;
    }

    ORB_SLAM2::System slam(vocabulary_path, settings_path, ORB_SLAM2::System::STEREO, true);

    carina_a1088::CarinaA1088Capture capture(carina_config_path, carina_database_path);
    if (!capture.Start(&error)) {
        std::cerr << "ERROR: failed to start Carina A1088 capture: " << error << std::endl;
        std::cerr << "Hint: expected lsusb to show 0906:5678. Check Type-C orientation, USB3 cable, direct PC port, and module power." << std::endl;
        slam.Shutdown();
        return 1;
    }

    capture.PrintDeviceInfo(std::cout);
    std::cout << "Start live ORB-SLAM2 stereo tracking. Press q in the preview window or Ctrl-C to exit." << std::endl;

    uint64_t processed = 0;
    uint64_t rectifier_failures = 0;

    while (!g_should_stop.load()) {
        carina_a1088::StereoFrame frame;
        if (!capture.WaitForFrame(&frame, std::chrono::milliseconds(1000))) {
            carina_a1088::FrameStats stats = capture.stats();
            std::cout << "waiting for frames; received=" << stats.received
                      << " processed=" << processed
                      << " dropped=" << stats.dropped << std::endl;
            continue;
        }

        carina_a1088::StereoFrame rectified;
        if (!rectifier.Rectify(frame, &rectified, &error)) {
            ++rectifier_failures;
            std::cerr << "WARN: rectifier rejected frame " << frame.sequence << ": " << error << std::endl;
            if (rectifier_failures >= 30) {
                std::cerr << "ERROR: too many rectifier failures; exiting." << std::endl;
                break;
            }
            continue;
        }

        slam.TrackStereo(rectified.left, rectified.right, rectified.timestamp);
        ++processed;

        cv::imshow("carina_left_rectified", rectified.left);
        cv::imshow("carina_right_rectified", rectified.right);
        const int key = cv::waitKey(1);
        if (key == 'q' || key == 'Q') {
            break;
        }

        if (processed % 30 == 0) {
            carina_a1088::FrameStats stats = capture.stats();
            std::cout << "frames_received=" << stats.received
                      << " frames_processed=" << processed
                      << " frames_dropped=" << stats.dropped
                      << " last_timestamp=" << stats.last_timestamp << std::endl;
        }
    }

    capture.Stop();
    slam.Shutdown();
    slam.SaveTrajectoryTUM("CameraTrajectory.txt");

    carina_a1088::FrameStats stats = capture.stats();
    std::cout << "Finished live run. frames_received=" << stats.received
              << " frames_processed=" << processed
              << " frames_dropped=" << stats.dropped
              << " trajectory=CameraTrajectory.txt" << std::endl;
    return 0;
}
```

- [ ] **Step 4: Build the live executable**

Run:

```bash
cmake --build /home/linux-2004/ORB-SLAM2/source/build --target stereo_carina_a1088 --parallel "$(nproc)"
```

Expected: PASS build, producing:

```text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/stereo_carina_a1088
```

- [ ] **Step 5: Run the no-argument CLI smoke test**

Run:

```bash
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/stereo_carina_a1088
```

Expected exit code: `2`

Expected stderr starts with:

```text
Usage:
```

- [ ] **Step 6: Commit**

```bash
git add source/CMakeLists.txt source/Examples/Stereo/stereo_carina_a1088.cc
git commit -m "feat: add carina a1088 live stereo executable"
```

---

### Task 7: Add One-Command Runtime Preflight Script

**Files:**
- Create: `scripts/run_carina_a1088_orbslam2.sh`
- Test: `scripts/run_carina_a1088_orbslam2.sh`

- [ ] **Step 1: Create the launch script**

Create `scripts/run_carina_a1088_orbslam2.sh` with this full content:

```bash
#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_DIR="${ORB_SLAM2_ROOT:-${WORKSPACE}/source}"
CARINA_SDK_ROOT="${CARINA_A1088_SDK_ROOT:-/home/linux-2004/ORB-SLAM2/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64}"
PANGOLIN_BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${WORKSPACE}/deps/Pangolin-build}}"
PANGOLIN_COMPAT_DIR="${PANGOLIN_COMPAT_DIR:-${WORKSPACE}/deps/pangolin-compat}"
OUTPUT_DIR="${ORB_SLAM2_OUTPUT_DIR:-${WORKSPACE}/results/carina_a1088_live}"

VOCABULARY="${SOURCE_DIR}/Vocabulary/ORBvoc.txt"
SETTINGS="${SOURCE_DIR}/Examples/Stereo/CarinaA1088.yaml"
EXECUTABLE="${SOURCE_DIR}/Examples/Stereo/stereo_carina_a1088"
CARINA_CONFIG="${CARINA_CONFIG:-${CARINA_SDK_ROOT}/custom_config.yaml}"
CARINA_DATABASE="${CARINA_DATABASE:-${CARINA_SDK_ROOT}/database.bin}"

fail() {
  printf 'ERROR: %s\n' "$1" >&2
  exit 1
}

require_file() {
  local path="$1"
  [[ -f "${path}" ]] || fail "required file is missing: ${path}"
}

require_dir() {
  local path="$1"
  [[ -d "${path}" ]] || fail "required directory is missing: ${path}"
}

command -v lsusb >/dev/null 2>&1 || fail "lsusb command is missing"

require_dir "${SOURCE_DIR}"
require_dir "${CARINA_SDK_ROOT}"
require_dir "${CARINA_SDK_ROOT}/lib"
require_file "${VOCABULARY}"
require_file "${SETTINGS}"
require_file "${EXECUTABLE}"
require_file "${CARINA_CONFIG}"
require_file "${CARINA_DATABASE}"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_vio_client.so"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_vio.so"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_client.so"

if ! lsusb | grep -q '0906:5678'; then
  fail "A1088 USB device 0906:5678 is not visible. Flip Type-C orientation, use a USB3 data cable, plug directly into the PC, and power-cycle the module."
fi

if [[ "${ORB_SLAM2_USE_VIEWER:-1}" != "0" ]]; then
  [[ -n "${DISPLAY:-}" ]] || fail "DISPLAY is unset; live viewer mode requires a desktop display"
  export PANGOLIN_WINDOW_URI="${PANGOLIN_WINDOW_URI:-x11://}"
fi

export LD_LIBRARY_PATH="${SOURCE_DIR}/lib:${SOURCE_DIR}/Thirdparty/DBoW2/lib:${SOURCE_DIR}/Thirdparty/g2o/lib:${CARINA_SDK_ROOT}/lib:${PANGOLIN_COMPAT_DIR}:${PANGOLIN_BUILD_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

mkdir -p "${OUTPUT_DIR}"

printf 'Carina A1088 ORB-SLAM2 live stereo preflight passed.\n'
printf 'Output directory: %s\n' "${OUTPUT_DIR}"
printf 'Executable: %s\n' "${EXECUTABLE}"
printf 'Settings: %s\n' "${SETTINGS}"
printf 'Carina SDK: %s\n' "${CARINA_SDK_ROOT}"

if [[ "${CARINA_CHECK_ONLY:-0}" == "1" ]]; then
  exit 0
fi

(
  cd "${OUTPUT_DIR}"
  "${EXECUTABLE}" "${VOCABULARY}" "${SETTINGS}" "${CARINA_CONFIG}" "${CARINA_DATABASE}" 2>&1 | tee run.log
)
```

- [ ] **Step 2: Make the script executable**

Run:

```bash
chmod +x /home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected: no output.

- [ ] **Step 3: Run shell syntax validation**

Run:

```bash
bash -n /home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected: no output.

- [ ] **Step 4: Run preflight-only validation**

Run:

```bash
CARINA_CHECK_ONLY=1 /home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected output includes:

```text
Carina A1088 ORB-SLAM2 live stereo preflight passed.
```

- [ ] **Step 5: Commit**

```bash
git add scripts/run_carina_a1088_orbslam2.sh
git commit -m "feat: add carina a1088 live launch script"
```

---

### Task 8: End-to-End Hardware Run

**Files:**
- Runtime output: `results/carina_a1088_live/run.log`
- Runtime output: `results/carina_a1088_live/CameraTrajectory.txt`
- Test: live hardware and viewer behavior

- [ ] **Step 1: Verify USB before starting ORB-SLAM2**

Run:

```bash
lsusb | grep '0906:5678'
```

Expected output includes:

```text
0906:5678 Faraday Technology Corp. FUSB300
```

- [ ] **Step 2: Rebuild the live target**

Run:

```bash
/home/linux-2004/ORB-SLAM2/scripts/build_orb_slam2.sh
```

Expected output ends with:

```text
Build output is available under /home/linux-2004/ORB-SLAM2/source/lib and /home/linux-2004/ORB-SLAM2/source/Examples
```

- [ ] **Step 3: Start the live demo**

Run:

```bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected startup output includes:

```text
Carina A1088 ORB-SLAM2 live stereo preflight passed.
Carina A1088 device connected
sdk_version:
firmware_version:
Start live ORB-SLAM2 stereo tracking.
```

Expected windows:

```text
ORB-SLAM2 Viewer
carina_left_rectified
carina_right_rectified
```

- [ ] **Step 4: Exercise the camera for 60 seconds**

Move the MD-FT62 module slowly in a textured indoor scene.

Expected terminal output includes increasing counters:

```text
frames_received=
frames_processed=
frames_dropped=
last_timestamp=
```

Expected Viewer behavior:

```text
map points appear or the viewer remains alive without crashing
camera pose changes when the module moves
```

- [ ] **Step 5: Exit and verify trajectory output**

Press `q` in an OpenCV preview window.

Run:

```bash
test -s /home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt
wc -l /home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt
```

Expected:

```text
line count is greater than 0
```

- [ ] **Step 6: If tracking does not initialize, switch to raw approximation once**

Edit `source/Examples/Stereo/CarinaA1088.yaml`:

```yaml
Carina.RectificationMode: "raw_approx"
```

Run:

```bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
```

Expected interpretation:

```text
If raw_approx produces more stable features than opencv_rectify, the zero-distortion rectification matrices are wrong.
If both modes fail while frames display correctly, the next work item is FOV distortion handling and camera-pair verification.
```

- [ ] **Step 7: Commit runtime configuration change only if it improves the live run**

```bash
git add source/Examples/Stereo/CarinaA1088.yaml
git commit -m "tune: adjust carina a1088 initial rectification mode"
```

---

### Task 9: Append Implementation Notes to the Design Document

**Files:**
- Modify: `docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md`

- [ ] **Step 1: Append the live run result section**

Run this command after Task 8 finishes:

```bash
RUN_LOG="/home/linux-2004/ORB-SLAM2/results/carina_a1088_live/run.log"
TRAJECTORY="/home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt"
DESIGN_DOC="/home/linux-2004/ORB-SLAM2/docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md"
SETTINGS="/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/CarinaA1088.yaml"

SN="$(awk -F': ' '/^sn:/{print $2; exit}' "${RUN_LOG}")"
SDK_VERSION="$(awk -F': ' '/^sdk_version:/{print $2; exit}' "${RUN_LOG}")"
FIRMWARE_VERSION="$(awk -F': ' '/^firmware_version:/{print $2; exit}' "${RUN_LOG}")"
FINAL_COUNTERS="$(grep 'Finished live run' "${RUN_LOG}" | tail -n 1)"
FRAMES_RECEIVED="$(printf '%s\n' "${FINAL_COUNTERS}" | sed -n 's/.*frames_received=\([0-9][0-9]*\).*/\1/p')"
FRAMES_PROCESSED="$(printf '%s\n' "${FINAL_COUNTERS}" | sed -n 's/.*frames_processed=\([0-9][0-9]*\).*/\1/p')"
FRAMES_DROPPED="$(printf '%s\n' "${FINAL_COUNTERS}" | sed -n 's/.*frames_dropped=\([0-9][0-9]*\).*/\1/p')"
TRAJECTORY_LINES="$(wc -l < "${TRAJECTORY}")"
RECTIFICATION_MODE="$(awk -F': ' '/^Carina.RectificationMode:/{gsub(/"/, "", $2); print $2; exit}' "${SETTINGS}")"

cat >> "${DESIGN_DOC}" <<EOF

## 20. Implementation Result

Date: 2026-05-28

Built executable:

\`\`\`text
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/stereo_carina_a1088
\`\`\`

Launch command:

\`\`\`bash
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
\`\`\`

Runtime output directory:

\`\`\`text
/home/linux-2004/ORB-SLAM2/results/carina_a1088_live
\`\`\`

Observed device:

\`\`\`text
sn: ${SN:-not found in run.log}
sdk_version: ${SDK_VERSION:-not found in run.log}
firmware_version: ${FIRMWARE_VERSION:-not found in run.log}
\`\`\`

Observed frame counters after the live run:

\`\`\`text
frames_received=${FRAMES_RECEIVED:-0}
frames_processed=${FRAMES_PROCESSED:-0}
frames_dropped=${FRAMES_DROPPED:-0}
\`\`\`

Trajectory result:

\`\`\`text
CameraTrajectory.txt lines: ${TRAJECTORY_LINES}
\`\`\`

Calibration mode used:

\`\`\`text
Carina.RectificationMode: "${RECTIFICATION_MODE:-not found in settings}"
\`\`\`

Tracking notes:

\`\`\`text
Viewer opened during the live run. Use run.log counters and visual observation to judge whether tracking initialized and map points appeared.
\`\`\`

Next calibration action:

\`\`\`text
If tracking is unstable while frames display correctly, compare opencv_rectify against raw_approx, verify left/right versus left1/right1 camera pairing, and then implement exact FOV undistortion.
\`\`\`
EOF
```

- [ ] **Step 2: Verify the document has the implementation section**

Run:

```bash
rg -n "## 20. Implementation Result|frames_received|CameraTrajectory.txt lines" /home/linux-2004/ORB-SLAM2/docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md
```

Expected output includes all three terms:

```text
## 20. Implementation Result
frames_received
CameraTrajectory.txt lines
```

- [ ] **Step 3: Commit**

```bash
git add docs/superpowers/specs/2026-05-28-carina-a1088-orb-slam2-live-stereo-design.md
git commit -m "docs: record carina a1088 live run result"
```

---

## Full Verification Sequence

After all tasks are complete, run:

```bash
/home/linux-2004/ORB-SLAM2/source/Examples/Stereo/carina_a1088_unit_tests
CARINA_CHECK_ONLY=1 /home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
/home/linux-2004/ORB-SLAM2/scripts/run_carina_a1088_orbslam2.sh
test -s /home/linux-2004/ORB-SLAM2/results/carina_a1088_live/CameraTrajectory.txt
```

Expected:

```text
unit tests pass
preflight passes
live demo starts
frames_processed increases
CameraTrajectory.txt is non-empty after exit
```

## Self-Review

**Spec coverage:** The plan covers SDK image callback copying, latest-frame drop policy, rectification isolation, ORB-SLAM2 `TrackStereo` integration, build integration, launch preflight, live hardware verification, and design-document update. IMU, SDK pose reuse, ROS, four-camera support, and ORB-SLAM3 are intentionally outside this slice.

**Placeholder scan:** No banned placeholder terms remain. Task 9 records measured runtime values through shell variables populated from `run.log`, `CameraTrajectory.txt`, and `CarinaA1088.yaml`.

**Type consistency:** `StereoFrame`, `FrameStats`, `StereoFrameBuffer`, `StereoRectifier`, and `CarinaA1088Capture` names are consistent across tests, implementation, CMake, and the live executable.
