#include "a1088_capture/dataset_writer.hpp"

#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace a1088_capture {

DatasetWriter::DatasetWriter(fs::path root) : root_(std::move(root)) {
  fs::create_directories(root_ / "calibration");
  fs::create_directories(root_ / "images_left_raw");
  fs::create_directories(root_ / "images_right_raw");
  fs::create_directories(root_ / "metadata");
  fs::create_directories(root_ / "features");
  fs::create_directories(root_ / "tags");
  fs::create_directories(root_ / "logs");

  frames_.open(root_ / "metadata/frames.csv");
  poses_.open(root_ / "metadata/poses.csv");
  imu_.open(root_ / "metadata/imu.csv");
  vsync_.open(root_ / "metadata/vsync.csv");
  events_.open(root_ / "metadata/events.csv");
  health_.open(root_ / "metadata/write_health.csv");
  features_.open(root_ / "features/orb_lk.jsonl");

  frames_ << "frame_id,stream,sdk_timestamp,host_receive_time,host_write_time,width,height,relative_path,status\n";
  poses_ << "sdk_timestamp";
  for (int index = 0; index < 32; ++index) {
    poses_ << ",pose_" << index;
  }
  poses_ << "\n";
  imu_ << "sdk_timestamp,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z\n";
  vsync_ << "sdk_timestamp\n";
  events_ << "sdk_timestamp,event\n";
  health_ << "queue_depth,dropped_items,write_failures\n";
  write_manifest(false);
}

void DatasetWriter::write_manifest(bool complete) {
  std::ofstream out(root_ / "manifest.yaml");
  out << "complete: " << (complete ? "true" : "false") << "\n";
  out << "dataset_id: " << root_.filename().string() << "\n";
  out << "primary_left_stream: img0\n";
  out << "sdk_path: carina_SDK_2.5.13/Ubuntu20.04/x86_64\n";
  out << "tag_family: tag36h11\n";
  out << "tag_outer_black_edge_m: 0.45\n";
}

void DatasetWriter::write_calibration(const std::string &cam_param, const std::string &sdk_versions) {
  std::ofstream(root_ / "calibration/a1088_cam_param_raw.yaml") << cam_param;
  std::ofstream(root_ / "calibration/sdk_versions.txt") << sdk_versions;
}

void DatasetWriter::write_pgm(const fs::path &path, int width, int height, const std::vector<uint8_t> &image) {
  if (image.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) {
    throw std::runtime_error("image byte size does not match width and height");
  }
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << width << " " << height << "\n255\n";
  out.write(reinterpret_cast<const char *>(image.data()), static_cast<std::streamsize>(image.size()));
}

void DatasetWriter::write_frame(const std::string &stream, double sdk_timestamp, int width, int height, const std::vector<uint8_t> &image) {
  frame_id_ += 1;
  const std::string folder = stream == "left" ? "images_left_raw" : "images_right_raw";
  std::ostringstream filename;
  filename << std::setw(6) << std::setfill('0') << frame_id_ << "_" << std::fixed << std::setprecision(6) << sdk_timestamp << ".pgm";
  const fs::path relative = fs::path(folder) / filename.str();
  write_pgm(root_ / relative, width, height, image);
  frames_ << frame_id_ << "," << stream << "," << std::fixed << std::setprecision(6) << sdk_timestamp << ","
          << sdk_timestamp << "," << sdk_timestamp << "," << width << "," << height << "," << relative.string() << ",written\n";
}

void DatasetWriter::write_pose(const PosePacket &packet) {
  poses_ << std::fixed << std::setprecision(6) << packet.timestamp;
  for (float value : packet.pose) {
    poses_ << "," << std::setprecision(9) << value;
  }
  poses_ << "\n";
}

void DatasetWriter::write_imu(const ImuPacket &packet) {
  imu_ << std::fixed << std::setprecision(6) << packet.timestamp;
  for (float value : packet.imu) {
    imu_ << "," << std::setprecision(9) << value;
  }
  imu_ << "\n";
}

void DatasetWriter::write_vsync(const VsyncPacket &packet) {
  vsync_ << std::fixed << std::setprecision(6) << packet.timestamp << "\n";
}

void DatasetWriter::write_event(const EventPacket &packet) {
  events_ << std::fixed << std::setprecision(6) << packet.timestamp << "," << static_cast<int>(packet.event) << "\n";
}

std::string descriptor_to_hex(const std::array<unsigned char, 32> &descriptor) {
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (unsigned char byte : descriptor) {
    out << std::setw(2) << static_cast<int>(byte);
  }
  return out.str();
}

void DatasetWriter::write_features(const FeaturePacket &packet) {
  for (const auto &point : packet.points) {
    features_ << "{\"camera_index\":" << point.camera_index
              << ",\"feature_type\":\"" << point.feature_type << "\""
              << ",\"id\":" << point.id
              << ",\"sdk_timestamp\":" << std::fixed << std::setprecision(6) << packet.timestamp
              << ",\"x\":" << std::setprecision(6) << point.x
              << ",\"y\":" << std::setprecision(6) << point.y;
    if (point.has_descriptor) {
      features_ << ",\"octave\":" << point.octave
                << ",\"angle\":" << std::setprecision(6) << point.angle
                << ",\"response\":" << std::setprecision(6) << point.response
                << ",\"descriptor_hex\":\"" << descriptor_to_hex(point.descriptor) << "\"";
    }
    features_ << "}\n";
  }
}

void DatasetWriter::write_health(int queue_depth, int dropped_items, int write_failures) {
  health_ << queue_depth << "," << dropped_items << "," << write_failures << "\n";
}

void DatasetWriter::flush() {
  frames_.flush();
  poses_.flush();
  imu_.flush();
  vsync_.flush();
  events_.flush();
  health_.flush();
  features_.flush();
}

void DatasetWriter::close(bool complete) {
  flush();
  write_manifest(complete);
}

}  // namespace a1088_capture
