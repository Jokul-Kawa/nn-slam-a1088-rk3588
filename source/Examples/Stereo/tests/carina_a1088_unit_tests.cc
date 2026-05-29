#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>

#include "../CarinaA1088/CarinaA1088Capture.h"
#include "../CarinaA1088/CarinaSdkVioData.h"
#include "../CarinaA1088/RuntimeOptions.h"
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
    std::ofstream out(path.c_str(), std::ios::out | std::ios::trunc);
    out << "%YAML:1.0\n"
        << "Camera.width: 4\n"
        << "Camera.height: 3\n"
        << "Camera.bf: 1.0\n"
        << "Carina.RectificationMode: \"" << mode << "\"\n"
        << "LEFT.K: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 3\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
        << "RIGHT.K: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 3\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
        << "LEFT.D: !!opencv-matrix\n"
        << "   rows: 1\n"
        << "   cols: 5\n"
        << "   dt: d\n"
        << "   data: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
        << "RIGHT.D: !!opencv-matrix\n"
        << "   rows: 1\n"
        << "   cols: 5\n"
        << "   dt: d\n"
        << "   data: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
        << "LEFT.R: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 3\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
        << "RIGHT.R: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 3\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
        << "LEFT.P: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 4\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]\n"
        << "RIGHT.P: !!opencv-matrix\n"
        << "   rows: 3\n"
        << "   cols: 4\n"
        << "   dt: d\n"
        << "   data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]\n";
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

void TestCaptureInitialStatsDoNotRequireHardware() {
    carina_a1088::CarinaA1088Capture capture("/tmp/nonexistent_config.yaml", "/tmp/nonexistent_database.bin");
    carina_a1088::FrameStats stats = capture.stats();
    Check(stats.received == 0, "new capture should have zero received frames");
    Check(stats.consumed == 0, "new capture should have zero consumed frames");
    Check(stats.dropped == 0, "new capture should have zero dropped frames");

    carina_a1088::SdkVioStats vio_stats = capture.vio_stats();
    Check(vio_stats.pose.received == 0, "new capture should have zero SDK VIO poses");
    Check(vio_stats.imu.received == 0, "new capture should have zero SDK IMU samples");

    carina_a1088::SdkPoseSample pose;
    carina_a1088::SdkImuSample imu;
    Check(!capture.TryGetLatestPose(&pose), "new capture should not return an SDK VIO pose");
    Check(!capture.TryGetLatestImu(&imu), "new capture should not return an SDK IMU sample");
}

void TestSdkPoseSampleCopiesPoseFields() {
    float pose[32] = {0.0f};
    pose[0] = 1.0f;
    pose[5] = 1.0f;
    pose[10] = 1.0f;
    pose[15] = 1.0f;
    pose[12] = 1.25f;
    pose[13] = -2.5f;
    pose[14] = 3.75f;
    pose[16] = 0.1f;
    pose[17] = 0.2f;
    pose[18] = 0.3f;
    pose[22] = 0.01f;
    pose[23] = 0.02f;
    pose[24] = 0.03f;
    pose[25] = 0.04f;
    pose[26] = 0.05f;
    pose[27] = 0.06f;

    carina_a1088::SdkPoseSample sample;
    Check(carina_a1088::TryMakePoseSample(pose, 123.5, &sample), "valid pose should produce a sample");
    Check(sample.timestamp == 123.5, "pose timestamp should be copied");
    Check(sample.twb[12] == 1.25f, "pose tx should be copied");
    Check(sample.twb[13] == -2.5f, "pose ty should be copied");
    Check(sample.twb[14] == 3.75f, "pose tz should be copied");
    Check(sample.velocity[0] == 0.1f && sample.velocity[1] == 0.2f && sample.velocity[2] == 0.3f,
          "pose velocity should be copied");
    Check(sample.gyro_bias[0] == 0.01f && sample.gyro_bias[1] == 0.02f && sample.gyro_bias[2] == 0.03f,
          "pose gyro bias should be copied");
    Check(sample.accel_bias[0] == 0.04f && sample.accel_bias[1] == 0.05f && sample.accel_bias[2] == 0.06f,
          "pose accel bias should be copied");
}

void TestSdkPoseSampleWritesTumLine() {
    float pose[32] = {0.0f};
    pose[0] = 1.0f;
    pose[5] = 1.0f;
    pose[10] = 1.0f;
    pose[15] = 1.0f;
    pose[12] = 1.0f;
    pose[13] = 2.0f;
    pose[14] = 3.0f;

    carina_a1088::SdkPoseSample sample;
    Check(carina_a1088::TryMakePoseSample(pose, 7.25, &sample), "identity pose should produce a sample");

    std::ostringstream out;
    carina_a1088::WriteTumPoseLine(out, sample);
    Check(out.str() == "7.250000000 1.000000000 2.000000000 3.000000000 0.000000000 0.000000000 0.000000000 1.000000000\n",
          "identity pose should be written as a TUM trajectory line");
}

void TestSdkImuSampleCopiesAccelerationAndGyro() {
    float imu[6] = {9.8f, -0.1f, 0.2f, 0.01f, 0.02f, -0.03f};

    carina_a1088::SdkImuSample sample;
    Check(carina_a1088::TryMakeImuSample(imu, 8.5, &sample), "valid IMU data should produce a sample");
    Check(sample.timestamp == 8.5, "IMU timestamp should be copied");
    Check(sample.acceleration[0] == 9.8f && sample.acceleration[1] == -0.1f && sample.acceleration[2] == 0.2f,
          "IMU acceleration should be copied");
    Check(sample.gyro[0] == 0.01f && sample.gyro[1] == 0.02f && sample.gyro[2] == -0.03f,
          "IMU gyro should be copied");
}

void TestSdkVioBuffersTrackLatestValues() {
    float pose[32] = {0.0f};
    pose[0] = 1.0f;
    pose[5] = 1.0f;
    pose[10] = 1.0f;
    pose[15] = 1.0f;
    pose[12] = 4.0f;
    float imu[6] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};

    carina_a1088::SdkPoseBuffer pose_buffer;
    carina_a1088::SdkImuBuffer imu_buffer;
    Check(pose_buffer.Push(pose, 10.0), "pose buffer should accept a valid pose");
    Check(imu_buffer.Push(imu, 11.0), "IMU buffer should accept a valid sample");

    carina_a1088::SdkPoseSample pose_sample;
    carina_a1088::SdkImuSample imu_sample;
    Check(pose_buffer.TryGetLatest(&pose_sample), "pose buffer should return latest pose");
    Check(imu_buffer.TryGetLatest(&imu_sample), "IMU buffer should return latest sample");
    Check(pose_sample.twb[12] == 4.0f, "pose buffer should preserve latest pose data");
    Check(imu_sample.gyro[2] == 6.0f, "IMU buffer should preserve latest gyro data");

    carina_a1088::SdkVioStats stats;
    stats.pose = pose_buffer.stats();
    stats.imu = imu_buffer.stats();
    Check(stats.pose.received == 1 && stats.pose.consumed == 1, "pose stats should count received and consumed");
    Check(stats.imu.received == 1 && stats.imu.consumed == 1, "IMU stats should count received and consumed");
}

void TestSdkPoseBufferDrainsSamplesInOrder() {
    float pose_a[32] = {0.0f};
    pose_a[0] = 1.0f;
    pose_a[5] = 1.0f;
    pose_a[10] = 1.0f;
    pose_a[15] = 1.0f;
    pose_a[12] = 1.0f;

    float pose_b[32] = {0.0f};
    pose_b[0] = 1.0f;
    pose_b[5] = 1.0f;
    pose_b[10] = 1.0f;
    pose_b[15] = 1.0f;
    pose_b[12] = 2.0f;

    carina_a1088::SdkPoseBuffer buffer;
    Check(buffer.Push(pose_a, 1.0), "first pose should be accepted");
    Check(buffer.Push(pose_b, 2.0), "second pose should be accepted");

    std::vector<carina_a1088::SdkPoseSample> samples;
    Check(buffer.DrainTo(&samples) == 2, "pose buffer should drain both pending samples");
    Check(samples.size() == 2, "pose drain should append two samples");
    Check(samples[0].timestamp == 1.0 && samples[0].twb[12] == 1.0f, "first drained pose should be first pushed pose");
    Check(samples[1].timestamp == 2.0 && samples[1].twb[12] == 2.0f, "second drained pose should be second pushed pose");
    Check(buffer.stats().consumed == 2, "pose drain should count both samples as consumed");
    Check(buffer.stats().dropped == 0, "pose drain should not drop queued samples");
}

void TestSdkImuBufferDrainsSamplesInOrder() {
    float imu_a[6] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
    float imu_b[6] = {7.0f, 8.0f, 9.0f, 10.0f, 11.0f, 12.0f};

    carina_a1088::SdkImuBuffer buffer;
    Check(buffer.Push(imu_a, 1.0), "first IMU sample should be accepted");
    Check(buffer.Push(imu_b, 2.0), "second IMU sample should be accepted");

    std::vector<carina_a1088::SdkImuSample> samples;
    Check(buffer.DrainTo(&samples) == 2, "IMU buffer should drain both pending samples");
    Check(samples.size() == 2, "IMU drain should append two samples");
    Check(samples[0].timestamp == 1.0 && samples[0].gyro[2] == 6.0f, "first drained IMU sample should be first pushed sample");
    Check(samples[1].timestamp == 2.0 && samples[1].gyro[2] == 12.0f, "second drained IMU sample should be second pushed sample");
    Check(buffer.stats().consumed == 2, "IMU drain should count both samples as consumed");
    Check(buffer.stats().dropped == 0, "IMU drain should not drop queued samples");
}

std::vector<char*> MakeArgv(std::vector<std::string>* args) {
    std::vector<char*> argv;
    argv.reserve(args->size());
    for (std::string& arg : *args) {
        argv.push_back(&arg[0]);
    }
    return argv;
}

carina_a1088::RuntimeOptions ParseOrThrow(std::vector<std::string> args) {
    std::vector<char*> argv = MakeArgv(&args);
    carina_a1088::RuntimeOptions options;
    std::string error;
    Check(carina_a1088::ParseRuntimeOptions(static_cast<int>(argv.size()), argv.data(), &options, &error),
          "runtime options should parse: " + error);
    return options;
}

void TestRuntimeOptionsDefaults() {
    carina_a1088::RuntimeOptions options =
        ParseOrThrow({"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin"});

    Check(options.vocabulary_path == "vocab.txt", "vocabulary path should be positional arg 1");
    Check(options.settings_path == "settings.yaml", "settings path should be positional arg 2");
    Check(options.carina_config_path == "custom_config.yaml", "config path should be positional arg 3");
    Check(options.carina_database_path == "database.bin", "database path should be positional arg 4");
    Check(options.use_viewer, "viewer should be enabled by default");
    Check(options.show_preview, "preview should be enabled by default");
    Check(options.preview_every == 1, "preview should render every processed frame by default");
}

void TestRuntimeOptionsDisablePreview() {
    carina_a1088::RuntimeOptions options =
        ParseOrThrow({"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin", "--no-preview"});

    Check(!options.show_preview, "--no-preview should disable OpenCV preview windows");
    Check(options.preview_every == 1, "--no-preview should not mutate preview cadence");
}

void TestRuntimeOptionsPreviewEvery() {
    carina_a1088::RuntimeOptions options =
        ParseOrThrow({"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin", "--preview-every", "3"});

    Check(options.show_preview, "--preview-every should keep preview enabled");
    Check(options.preview_every == 3, "--preview-every should set preview cadence");
}

void TestRuntimeOptionsDisableViewer() {
    carina_a1088::RuntimeOptions options =
        ParseOrThrow({"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin", "--no-viewer"});

    Check(!options.use_viewer, "--no-viewer should disable Pangolin viewer");
}

void TestRuntimeOptionsRejectInvalidPreviewEvery() {
    std::vector<std::string> args = {"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin",
                                     "--preview-every", "0"};
    std::vector<char*> argv = MakeArgv(&args);
    carina_a1088::RuntimeOptions options;
    std::string error;

    Check(!carina_a1088::ParseRuntimeOptions(static_cast<int>(argv.size()), argv.data(), &options, &error),
          "--preview-every 0 should be rejected");
    Check(error.find("--preview-every") != std::string::npos, "error should mention --preview-every");
}

void TestRuntimeOptionsRejectUnknownOption() {
    std::vector<std::string> args = {"program", "vocab.txt", "settings.yaml", "custom_config.yaml", "database.bin",
                                     "--surprise"};
    std::vector<char*> argv = MakeArgv(&args);
    carina_a1088::RuntimeOptions options;
    std::string error;

    Check(!carina_a1088::ParseRuntimeOptions(static_cast<int>(argv.size()), argv.data(), &options, &error),
          "unknown runtime option should be rejected");
    Check(error.find("--surprise") != std::string::npos, "error should mention the unknown option");
}

}  // namespace

int main() {
    try {
        TestFrameBufferCopiesInputImages();
        TestFrameBufferCountsDroppedFrames();
        TestFrameBufferRejectsInvalidPairs();
        TestRectifierRawApproxCopiesFrames();
        TestRectifierOpenCvIdentityKeepsPixels();
        TestCaptureInitialStatsDoNotRequireHardware();
        TestSdkPoseSampleCopiesPoseFields();
        TestSdkPoseSampleWritesTumLine();
        TestSdkImuSampleCopiesAccelerationAndGyro();
        TestSdkVioBuffersTrackLatestValues();
        TestSdkPoseBufferDrainsSamplesInOrder();
        TestSdkImuBufferDrainsSamplesInOrder();
        TestRuntimeOptionsDefaults();
        TestRuntimeOptionsDisablePreview();
        TestRuntimeOptionsPreviewEvery();
        TestRuntimeOptionsDisableViewer();
        TestRuntimeOptionsRejectInvalidPreviewEvery();
        TestRuntimeOptionsRejectUnknownOption();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "PASS: carina_a1088_unit_tests" << std::endl;
    return 0;
}
