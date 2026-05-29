#ifndef ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_SDK_VIO_DATA_H
#define ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_SDK_VIO_DATA_H

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ios>
#include <mutex>
#include <ostream>
#include <vector>
#include <stdint.h>

namespace carina_a1088 {

struct SdkStreamStats {
    uint64_t received = 0;
    uint64_t consumed = 0;
    uint64_t dropped = 0;
    double last_timestamp = 0.0;
};

struct SdkVioStats {
    SdkStreamStats pose;
    SdkStreamStats imu;
};

struct SdkPoseSample {
    double timestamp = 0.0;
    float twb[16] = {0.0f};
    float velocity[3] = {0.0f};
    float gyro_bias[3] = {0.0f};
    float accel_bias[3] = {0.0f};
    uint64_t sequence = 0;
};

struct SdkImuSample {
    double timestamp = 0.0;
    float acceleration[3] = {0.0f};
    float gyro[3] = {0.0f};
    uint64_t sequence = 0;
};

inline bool TryMakePoseSample(const float* pose, double timestamp, SdkPoseSample* sample) {
    if (pose == nullptr || sample == nullptr || timestamp <= 0.0) {
        return false;
    }

    sample->timestamp = timestamp;
    std::copy(pose, pose + 16, sample->twb);
    std::copy(pose + 16, pose + 19, sample->velocity);
    std::copy(pose + 22, pose + 25, sample->gyro_bias);
    std::copy(pose + 25, pose + 28, sample->accel_bias);
    return true;
}

inline bool TryMakeImuSample(const float* imu, double timestamp, SdkImuSample* sample) {
    if (imu == nullptr || sample == nullptr || timestamp <= 0.0) {
        return false;
    }

    sample->timestamp = timestamp;
    std::copy(imu, imu + 3, sample->acceleration);
    std::copy(imu + 3, imu + 6, sample->gyro);
    return true;
}

class SdkPoseBuffer {
public:
    explicit SdkPoseBuffer(size_t max_pending_samples = 2048)
        : max_pending_samples_(max_pending_samples > 0 ? max_pending_samples : 1) {}

    bool Push(const float* pose, double timestamp) {
        SdkPoseSample sample;
        if (!TryMakePoseSample(pose, timestamp, &sample)) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_.size() >= max_pending_samples_) {
            pending_.erase(pending_.begin());
            ++stats_.dropped;
        }
        sample.sequence = next_sequence_++;
        latest_ = sample;
        has_sample_ = true;
        pending_.push_back(sample);
        ++stats_.received;
        stats_.last_timestamp = timestamp;
        return true;
    }

    bool TryGetLatest(SdkPoseSample* sample) {
        if (sample == nullptr) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_sample_ || latest_.sequence == last_consumed_sequence_) {
            return false;
        }

        *sample = latest_;
        last_consumed_sequence_ = latest_.sequence;
        ++stats_.consumed;
        pending_.clear();
        return true;
    }

    size_t DrainTo(std::vector<SdkPoseSample>* samples) {
        if (samples == nullptr) {
            return 0;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        const size_t count = pending_.size();
        samples->insert(samples->end(), pending_.begin(), pending_.end());
        if (count > 0) {
            last_consumed_sequence_ = pending_.back().sequence;
            stats_.consumed += count;
            pending_.clear();
        }
        return count;
    }

    SdkStreamStats stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    mutable std::mutex mutex_;
    SdkPoseSample latest_;
    std::vector<SdkPoseSample> pending_;
    SdkStreamStats stats_;
    bool has_sample_ = false;
    size_t max_pending_samples_;
    uint64_t next_sequence_ = 1;
    uint64_t last_consumed_sequence_ = 0;
};

class SdkImuBuffer {
public:
    explicit SdkImuBuffer(size_t max_pending_samples = 4096)
        : max_pending_samples_(max_pending_samples > 0 ? max_pending_samples : 1) {}

    bool Push(const float* imu, double timestamp) {
        SdkImuSample sample;
        if (!TryMakeImuSample(imu, timestamp, &sample)) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_.size() >= max_pending_samples_) {
            pending_.erase(pending_.begin());
            ++stats_.dropped;
        }
        sample.sequence = next_sequence_++;
        latest_ = sample;
        has_sample_ = true;
        pending_.push_back(sample);
        ++stats_.received;
        stats_.last_timestamp = timestamp;
        return true;
    }

    bool TryGetLatest(SdkImuSample* sample) {
        if (sample == nullptr) {
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_sample_ || latest_.sequence == last_consumed_sequence_) {
            return false;
        }

        *sample = latest_;
        last_consumed_sequence_ = latest_.sequence;
        ++stats_.consumed;
        pending_.clear();
        return true;
    }

    size_t DrainTo(std::vector<SdkImuSample>* samples) {
        if (samples == nullptr) {
            return 0;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        const size_t count = pending_.size();
        samples->insert(samples->end(), pending_.begin(), pending_.end());
        if (count > 0) {
            last_consumed_sequence_ = pending_.back().sequence;
            stats_.consumed += count;
            pending_.clear();
        }
        return count;
    }

    SdkStreamStats stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    mutable std::mutex mutex_;
    SdkImuSample latest_;
    std::vector<SdkImuSample> pending_;
    SdkStreamStats stats_;
    bool has_sample_ = false;
    size_t max_pending_samples_;
    uint64_t next_sequence_ = 1;
    uint64_t last_consumed_sequence_ = 0;
};

inline void RotationMatrixToQuaternion(const float* column_major_twb,
                                       double* qx, double* qy, double* qz, double* qw) {
    const double r00 = column_major_twb[0];
    const double r01 = column_major_twb[4];
    const double r02 = column_major_twb[8];
    const double r10 = column_major_twb[1];
    const double r11 = column_major_twb[5];
    const double r12 = column_major_twb[9];
    const double r20 = column_major_twb[2];
    const double r21 = column_major_twb[6];
    const double r22 = column_major_twb[10];

    const double trace = r00 + r11 + r22;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        *qw = 0.25 * s;
        *qx = (r21 - r12) / s;
        *qy = (r02 - r20) / s;
        *qz = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
        *qw = (r21 - r12) / s;
        *qx = 0.25 * s;
        *qy = (r01 + r10) / s;
        *qz = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
        *qw = (r02 - r20) / s;
        *qx = (r01 + r10) / s;
        *qy = 0.25 * s;
        *qz = (r12 + r21) / s;
    } else {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
        *qw = (r10 - r01) / s;
        *qx = (r02 + r20) / s;
        *qy = (r12 + r21) / s;
        *qz = 0.25 * s;
    }

    const double norm = std::sqrt((*qx * *qx) + (*qy * *qy) + (*qz * *qz) + (*qw * *qw));
    if (norm > 0.0) {
        *qx /= norm;
        *qy /= norm;
        *qz /= norm;
        *qw /= norm;
    }
}

inline void WriteTumPoseLine(std::ostream& out, const SdkPoseSample& sample) {
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    RotationMatrixToQuaternion(sample.twb, &qx, &qy, &qz, &qw);

    std::ios::fmtflags flags = out.flags();
    std::streamsize precision = out.precision();
    out << std::fixed << std::setprecision(9)
        << sample.timestamp << ' '
        << sample.twb[12] << ' '
        << sample.twb[13] << ' '
        << sample.twb[14] << ' '
        << qx << ' '
        << qy << ' '
        << qz << ' '
        << qw << '\n';
    out.flags(flags);
    out.precision(precision);
}

}  // namespace carina_a1088

#endif  // ORB_SLAM2_EXAMPLES_STEREO_CARINA_A1088_SDK_VIO_DATA_H
