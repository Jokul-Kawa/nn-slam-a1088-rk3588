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
