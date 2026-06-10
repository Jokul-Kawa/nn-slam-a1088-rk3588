#pragma once

#include "a1088_capture/blocking_queue.hpp"
#include "carina_a1088.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace a1088_capture {

struct ImagePacket {
  double timestamp = 0.0;
  int width = 0;
  int height = 0;
  std::array<std::vector<uint8_t>, 4> images;
};

struct PosePacket {
  double timestamp = 0.0;
  std::array<float, 32> pose{};
};

struct ImuPacket {
  double timestamp = 0.0;
  std::array<float, 6> imu{};
};

struct VsyncPacket {
  double timestamp = 0.0;
};

struct EventPacket {
  double timestamp = 0.0;
  unsigned char event = 0;
};

struct FeaturePointCopy {
  std::string feature_type;
  int camera_index = 0;
  float x = 0.0f;
  float y = 0.0f;
  unsigned int id = 0;
  int octave = 0;
  float angle = 0.0f;
  float response = 0.0f;
  bool has_descriptor = false;
  std::array<unsigned char, 32> descriptor{};
};

struct FeaturePacket {
  double timestamp = 0.0;
  std::vector<FeaturePointCopy> points;
};

struct CallbackState {
  BlockingQueue<ImagePacket> images{128};
  BlockingQueue<ImagePacket> preview_images{2};
  BlockingQueue<PosePacket> poses{512};
  BlockingQueue<ImuPacket> imus{4096};
  BlockingQueue<VsyncPacket> vsyncs{4096};
  BlockingQueue<EventPacket> events{512};
  BlockingQueue<FeaturePacket> features{512};
  std::atomic<int> image_count{0};
  std::atomic<int> pose_count{0};
  std::atomic<int> imu_count{0};
  std::atomic<int> vsync_count{0};
  std::atomic<int> points_count{0};
  std::atomic<int> event_count{0};
  std::atomic<int> dropped_items{0};
  std::atomic<bool> preview_enabled{false};
};

void pose_callback(float *pose, double timestamp, void *user_data);
void vsync_callback(double timestamp, void *user_data);
void imu_callback(float *imu, double timestamp, void *user_data);
void camera_callback(char *img0, char *img1, char *img2, char *img3, double timestamp, int width, int height, void *user_data);
void points_callback(carina_points *points, double timestamp, void *user_data);
void event_callback(unsigned char event, void *user_data);

}  // namespace a1088_capture
