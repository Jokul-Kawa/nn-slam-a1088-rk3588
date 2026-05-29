#include <signal.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/highgui/highgui.hpp>

#include "System.h"
#include "CarinaA1088/CarinaA1088Capture.h"
#include "CarinaA1088/CarinaSdkVioData.h"
#include "CarinaA1088/RuntimeOptions.h"
#include "CarinaA1088/StereoRectifier.h"

namespace {

std::atomic<bool> g_should_stop(false);

void SignalHandler(int) {
    g_should_stop.store(true);
}

double MsSince(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

struct ProfileWindow {
    uint64_t frames = 0;
    double rectifier_ms = 0.0;
    double track_ms = 0.0;
    double preview_ms = 0.0;
    std::chrono::steady_clock::time_point started_at = std::chrono::steady_clock::now();

    void Reset() {
        frames = 0;
        rectifier_ms = 0.0;
        track_ms = 0.0;
        preview_ms = 0.0;
        started_at = std::chrono::steady_clock::now();
    }
};

void PrintProfile(const ProfileWindow& profile, const carina_a1088::FrameStats& stats,
                  const carina_a1088::SdkVioStats& vio_stats, uint64_t processed,
                  uint64_t sdk_vio_poses_written, bool preview_enabled) {
    const double window_sec =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - profile.started_at).count();
    const double fps = window_sec > 0.0 ? static_cast<double>(profile.frames) / window_sec : 0.0;
    const double frames = profile.frames > 0 ? static_cast<double>(profile.frames) : 1.0;

    std::cout << "frames_received=" << stats.received
              << " frames_processed=" << processed
              << " frames_dropped=" << stats.dropped
              << " processed_fps=" << fps
              << " rectify_ms=" << profile.rectifier_ms / frames
              << " track_ms=" << profile.track_ms / frames
              << " preview_ms=" << profile.preview_ms / frames
              << " preview=" << (preview_enabled ? "on" : "off")
              << " last_timestamp=" << stats.last_timestamp
              << " sdk_vio_poses_received=" << vio_stats.pose.received
              << " sdk_vio_poses_written=" << sdk_vio_poses_written
              << " sdk_imu_received=" << vio_stats.imu.received
              << " sdk_last_pose_timestamp=" << vio_stats.pose.last_timestamp
              << " sdk_last_imu_timestamp=" << vio_stats.imu.last_timestamp << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
    carina_a1088::RuntimeOptions options;
    std::string error;
    if (!carina_a1088::ParseRuntimeOptions(argc, argv, &options, &error)) {
        std::cerr << "ERROR: " << error << std::endl;
        std::cerr << carina_a1088::RuntimeUsage(argv[0]) << std::endl;
        return 2;
    }

    signal(SIGINT, SignalHandler);
    signal(SIGTERM, SignalHandler);

    carina_a1088::StereoRectifier rectifier;
    if (!rectifier.Load(options.settings_path, &error)) {
        std::cerr << "ERROR: failed to load rectifier: " << error << std::endl;
        return 1;
    }

    ORB_SLAM2::System slam(options.vocabulary_path, options.settings_path, ORB_SLAM2::System::STEREO,
                           options.use_viewer);

    carina_a1088::CarinaA1088Capture capture(options.carina_config_path, options.carina_database_path);
    if (!capture.Start(&error)) {
        std::cerr << "ERROR: failed to start Carina A1088 capture: " << error << std::endl;
        std::cerr << "Hint: expected lsusb to show 0906:5678. Check Type-C orientation, USB3 cable, direct PC port, and module power." << std::endl;
        slam.Shutdown();
        return 1;
    }

    capture.PrintDeviceInfo(std::cout);
    std::ofstream sdk_vio_trajectory("CarinaSdkVioTrajectory.txt", std::ios::out | std::ios::trunc);
    if (!sdk_vio_trajectory.is_open()) {
        std::cerr << "ERROR: could not open CarinaSdkVioTrajectory.txt for writing." << std::endl;
        capture.Stop();
        slam.Shutdown();
        return 1;
    }

    std::cout << "Start live ORB-SLAM2 stereo tracking. viewer=" << (options.use_viewer ? "on" : "off")
              << " preview=" << (options.show_preview ? "on" : "off")
              << " preview_every=" << options.preview_every << std::endl;
    std::cout << "SDK VIO pose export enabled: CarinaSdkVioTrajectory.txt" << std::endl;
    if (options.show_preview) {
        std::cout << "Press q in the preview window or Ctrl-C to exit." << std::endl;
    } else {
        std::cout << "Press Ctrl-C to exit." << std::endl;
    }

    uint64_t processed = 0;
    uint64_t sdk_vio_poses_written = 0;
    uint64_t rectifier_failures = 0;
    ProfileWindow profile;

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
        const std::chrono::steady_clock::time_point rectify_start = std::chrono::steady_clock::now();
        if (!rectifier.Rectify(frame, &rectified, &error)) {
            ++rectifier_failures;
            std::cerr << "WARN: rectifier rejected frame " << frame.sequence << ": " << error << std::endl;
            if (rectifier_failures >= 30) {
                std::cerr << "ERROR: too many rectifier failures; exiting." << std::endl;
                break;
            }
            continue;
        }
        profile.rectifier_ms += MsSince(rectify_start);

        const std::chrono::steady_clock::time_point track_start = std::chrono::steady_clock::now();
        slam.TrackStereo(rectified.left, rectified.right, rectified.timestamp);
        profile.track_ms += MsSince(track_start);
        ++processed;
        ++profile.frames;

        const bool render_preview = options.show_preview && (processed % options.preview_every == 0);
        if (render_preview) {
            const std::chrono::steady_clock::time_point preview_start = std::chrono::steady_clock::now();
            cv::imshow("carina_left_rectified", rectified.left);
            cv::imshow("carina_right_rectified", rectified.right);
            const int key = cv::waitKey(1);
            profile.preview_ms += MsSince(preview_start);
            if (key == 'q' || key == 'Q') {
                break;
            }
        }

        std::vector<carina_a1088::SdkPoseSample> sdk_poses;
        capture.DrainPoseSamples(&sdk_poses);
        for (size_t i = 0; i < sdk_poses.size(); ++i) {
            carina_a1088::WriteTumPoseLine(sdk_vio_trajectory, sdk_poses[i]);
            ++sdk_vio_poses_written;
        }

        std::vector<carina_a1088::SdkImuSample> sdk_imus;
        capture.DrainImuSamples(&sdk_imus);

        if (processed % 30 == 0) {
            carina_a1088::FrameStats stats = capture.stats();
            carina_a1088::SdkVioStats vio_stats = capture.vio_stats();
            PrintProfile(profile, stats, vio_stats, processed, sdk_vio_poses_written, options.show_preview);
            profile.Reset();
        }
    }

    capture.Stop();
    sdk_vio_trajectory.flush();
    sdk_vio_trajectory.close();
    slam.Shutdown();
    slam.SaveTrajectoryTUM("CameraTrajectory.txt");

    carina_a1088::FrameStats stats = capture.stats();
    carina_a1088::SdkVioStats vio_stats = capture.vio_stats();
    std::cout << "Finished live run. frames_received=" << stats.received
              << " frames_processed=" << processed
              << " frames_dropped=" << stats.dropped
              << " sdk_vio_poses_received=" << vio_stats.pose.received
              << " sdk_vio_poses_written=" << sdk_vio_poses_written
              << " sdk_imu_received=" << vio_stats.imu.received
              << " trajectory=CameraTrajectory.txt"
              << " sdk_vio_trajectory=CarinaSdkVioTrajectory.txt" << std::endl;
    return 0;
}
