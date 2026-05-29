#ifndef ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H
#define ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H

#include <chrono>
#include <iosfwd>
#include <mutex>
#include <string>
#include <vector>

#include "StereoFrame.h"
#include "CarinaSdkVioData.h"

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
    bool TryGetLatestPose(SdkPoseSample* pose);
    bool TryGetLatestImu(SdkImuSample* imu);
    size_t DrainPoseSamples(std::vector<SdkPoseSample>* poses);
    size_t DrainImuSamples(std::vector<SdkImuSample>* imus);
    SdkVioStats vio_stats() const;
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
    void OnPose(float* pose, double timestamp);
    void OnImu(float* imu, double timestamp);

    std::string custom_config_path_;
    std::string database_path_;
    StereoFrameBuffer buffer_;
    SdkPoseBuffer pose_buffer_;
    SdkImuBuffer imu_buffer_;
    bool started_ = false;

    static std::mutex active_mutex_;
    static CarinaA1088Capture* active_instance_;
};

}  // namespace carina_a1088

#endif  // ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_CAPTURE_H
