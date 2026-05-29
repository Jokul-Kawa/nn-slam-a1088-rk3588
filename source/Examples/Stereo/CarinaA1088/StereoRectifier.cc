#include "StereoRectifier.h"

#include <sstream>

#include <opencv2/calib3d/calib3d.hpp>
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
