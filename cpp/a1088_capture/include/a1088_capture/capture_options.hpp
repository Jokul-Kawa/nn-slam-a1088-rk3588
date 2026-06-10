#pragma once

#include <string>

namespace a1088_capture {

struct CaptureOptions {
  std::string output_dir;
  std::string config_path = "carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml";
  std::string database_path = "carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin";
  int duration_seconds = 30;
  double image_fps = 0.0;
  bool show_preview = false;
  double preview_fps = 30.0;
  bool no_dataset = false;
  std::string ipc_socket_path;
  double ipc_image_fps = 1.0;
  double ipc_pose_fps = 30.0;
  bool synthetic = false;
};

}  // namespace a1088_capture
