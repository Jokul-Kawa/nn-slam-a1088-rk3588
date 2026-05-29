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

bool CarinaA1088Capture::TryGetLatestPose(SdkPoseSample* pose) {
    return pose_buffer_.TryGetLatest(pose);
}

bool CarinaA1088Capture::TryGetLatestImu(SdkImuSample* imu) {
    return imu_buffer_.TryGetLatest(imu);
}

size_t CarinaA1088Capture::DrainPoseSamples(std::vector<SdkPoseSample>* poses) {
    return pose_buffer_.DrainTo(poses);
}

size_t CarinaA1088Capture::DrainImuSamples(std::vector<SdkImuSample>* imus) {
    return imu_buffer_.DrainTo(imus);
}

SdkVioStats CarinaA1088Capture::vio_stats() const {
    SdkVioStats stats;
    stats.pose = pose_buffer_.stats();
    stats.imu = imu_buffer_.stats();
    return stats;
}

void CarinaA1088Capture::PrintDeviceInfo(std::ostream& os) const {
    char* sn_raw = carina_a1088_get_sn();
    const std::string sn = sn_raw != nullptr ? sn_raw : "<null>";
    char* sdk_version_raw = carina_a1088_get_sdk_version();
    const std::string sdk_version = sdk_version_raw != nullptr ? sdk_version_raw : "<null>";
    char* firmware_version_raw = carina_a1088_get_firmware_version();
    const std::string firmware_version = firmware_version_raw != nullptr ? firmware_version_raw : "<null>";
    char* camera_parameters_raw = carina_a1088_get_cam_param();
    const std::string camera_parameters = camera_parameters_raw != nullptr ? camera_parameters_raw : "<null>";

    os << "Carina A1088 device connected" << std::endl;
    os << "sn: " << sn << std::endl;
    os << "sdk_version: " << sdk_version << std::endl;
    os << "firmware_version: " << firmware_version << std::endl;
    os << "cam_param:" << std::endl << camera_parameters << std::endl;
}

void CarinaA1088Capture::PoseCallback(float* pose, double timestamp, void*) {
    CarinaA1088Capture* instance = ActiveInstance();
    if (instance != nullptr) {
        instance->OnPose(pose, timestamp);
    }
}

void CarinaA1088Capture::VsyncCallback(double, void*) {}

void CarinaA1088Capture::ImuCallback(float* imu, double timestamp, void*) {
    CarinaA1088Capture* instance = ActiveInstance();
    if (instance != nullptr) {
        instance->OnImu(imu, timestamp);
    }
}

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

void CarinaA1088Capture::OnPose(float* pose, double timestamp) {
    pose_buffer_.Push(pose, timestamp);
}

void CarinaA1088Capture::OnImu(float* imu, double timestamp) {
    imu_buffer_.Push(imu, timestamp);
}

}  // namespace carina_a1088
