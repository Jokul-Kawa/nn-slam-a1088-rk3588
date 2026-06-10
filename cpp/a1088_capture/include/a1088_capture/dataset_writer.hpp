#pragma once

#include "a1088_capture/callback_state.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace a1088_capture {

class DatasetWriter {
 public:
  explicit DatasetWriter(std::filesystem::path root);
  void write_manifest(bool complete);
  void write_calibration(const std::string &cam_param, const std::string &sdk_versions);
  void write_frame(const std::string &stream, double sdk_timestamp, int width, int height, const std::vector<uint8_t> &image);
  void write_pose(const PosePacket &packet);
  void write_imu(const ImuPacket &packet);
  void write_vsync(const VsyncPacket &packet);
  void write_event(const EventPacket &packet);
  void write_features(const FeaturePacket &packet);
  void write_health(int queue_depth, int dropped_items, int write_failures);
  void flush();
  void close(bool complete);

 private:
  std::filesystem::path root_;
  int frame_id_ = 0;
  std::ofstream frames_;
  std::ofstream poses_;
  std::ofstream imu_;
  std::ofstream vsync_;
  std::ofstream events_;
  std::ofstream health_;
  std::ofstream features_;

  void write_pgm(const std::filesystem::path &path, int width, int height, const std::vector<uint8_t> &image);
};

std::string descriptor_to_hex(const std::array<unsigned char, 32> &descriptor);

}  // namespace a1088_capture
