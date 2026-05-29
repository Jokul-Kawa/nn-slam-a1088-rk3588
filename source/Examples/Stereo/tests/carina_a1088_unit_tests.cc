#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core/core.hpp>

#include "../CarinaA1088/CarinaA1088Capture.h"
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
