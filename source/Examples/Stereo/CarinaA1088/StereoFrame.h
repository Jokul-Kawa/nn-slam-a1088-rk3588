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
