#include "a1088_capture/callback_state.hpp"
#include "carina_a1088.h"

#include <chrono>
#include <dlfcn.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

namespace {
std::string read_text(const std::string &path) {
  std::ifstream input(path);
  std::stringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

struct SdkApi {
  void *handle = nullptr;
  int (*init)(char *, char *, int, int, int) = nullptr;
  int (*start)(CarinaA1088PoseCallBackType, CarinaA1088VsyncCallBackType, CarinaA1088ImuCallBackType, CarinaA1088CameraCallBackType,
               CarinaA1088PointsCallBackType, CarinaA1088EventCallBackType, void *) = nullptr;
  int (*resume)() = nullptr;
  int (*pause)() = nullptr;
  int (*stop)() = nullptr;
  int (*release)() = nullptr;
  char *(*get_sdk_version)() = nullptr;
  char *(*get_firmware_version)() = nullptr;
  char *(*get_sn)() = nullptr;
  char *(*get_cam_param)() = nullptr;
};

template <typename T>
T load_symbol(void *handle, const char *name) {
  auto *symbol = dlsym(handle, name);
  if (symbol == nullptr) {
    std::cerr << "missing SDK symbol: " << name << "\n";
    std::exit(65);
  }
  return reinterpret_cast<T>(symbol);
}

SdkApi load_sdk() {
  SdkApi sdk;
  sdk.handle = dlopen("libcarina_vio.so", RTLD_LAZY | RTLD_GLOBAL);
  if (sdk.handle == nullptr) {
    std::cerr << "dlopen libcarina_vio.so failed: " << dlerror() << "\n";
    std::exit(66);
  }
  sdk.init = load_symbol<decltype(sdk.init)>(sdk.handle, "carina_a1088_init");
  sdk.start = load_symbol<decltype(sdk.start)>(sdk.handle, "carina_a1088_start");
  sdk.resume = load_symbol<decltype(sdk.resume)>(sdk.handle, "carina_a1088_resume");
  sdk.pause = load_symbol<decltype(sdk.pause)>(sdk.handle, "carina_a1088_pause");
  sdk.stop = load_symbol<decltype(sdk.stop)>(sdk.handle, "carina_a1088_stop");
  sdk.release = load_symbol<decltype(sdk.release)>(sdk.handle, "carina_a1088_release");
  sdk.get_sdk_version = load_symbol<decltype(sdk.get_sdk_version)>(sdk.handle, "carina_a1088_get_sdk_version");
  sdk.get_firmware_version = load_symbol<decltype(sdk.get_firmware_version)>(sdk.handle, "carina_a1088_get_firmware_version");
  sdk.get_sn = load_symbol<decltype(sdk.get_sn)>(sdk.handle, "carina_a1088_get_sn");
  sdk.get_cam_param = load_symbol<decltype(sdk.get_cam_param)>(sdk.handle, "carina_a1088_get_cam_param");
  return sdk;
}

void drain_callback_queues(a1088_capture::CallbackState &state) {
  a1088_capture::ImagePacket image;
  while (state.images.try_pop(image)) {
  }
  a1088_capture::PosePacket pose;
  while (state.poses.try_pop(pose)) {
  }
  a1088_capture::ImuPacket imu;
  while (state.imus.try_pop(imu)) {
  }
  a1088_capture::VsyncPacket vsync;
  while (state.vsyncs.try_pop(vsync)) {
  }
  a1088_capture::EventPacket event;
  while (state.events.try_pop(event)) {
  }
  a1088_capture::FeaturePacket feature;
  while (state.features.try_pop(feature)) {
  }
}
}  // namespace

int main(int argc, char **argv) {
  if (argc < 3) {
    std::cerr << "usage: a1088_smoke_test <custom_config.yaml> <database.bin> [duration_seconds]\n";
    return 64;
  }

  const std::string config = read_text(argv[1]);
  const int duration_seconds = argc >= 4 ? std::stoi(argv[3]) : 10;
  a1088_capture::CallbackState state;
  SdkApi sdk = load_sdk();

  int init_result = sdk.init(const_cast<char *>(config.c_str()), argv[2], -1, -1, -1);
  if (init_result != 0) {
    std::cerr << "carina_a1088_init failed: " << init_result << "\n";
    return 2;
  }

  std::cout << "sdk_version=" << (sdk.get_sdk_version() ? sdk.get_sdk_version() : "") << "\n";
  std::cout << "firmware_version=" << (sdk.get_firmware_version() ? sdk.get_firmware_version() : "") << "\n";
  std::cout << "serial_number=" << (sdk.get_sn() ? sdk.get_sn() : "") << "\n";
  std::cout << "cam_param_begin\n" << (sdk.get_cam_param() ? sdk.get_cam_param() : "") << "\ncam_param_end\n";

  int start_result = sdk.start(
      a1088_capture::pose_callback,
      a1088_capture::vsync_callback,
      a1088_capture::imu_callback,
      a1088_capture::camera_callback,
      a1088_capture::points_callback,
      a1088_capture::event_callback,
      &state);
  if (start_result != 0) {
    std::cerr << "carina_a1088_start failed: " << start_result << "\n";
    sdk.release();
    return 3;
  }

  sdk.resume();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(duration_seconds);
  while (std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    drain_callback_queues(state);
  }
  sdk.pause();
  drain_callback_queues(state);
  sdk.stop();
  sdk.release();

  std::cout << "image_count=" << state.image_count.load() << "\n";
  std::cout << "pose_count=" << state.pose_count.load() << "\n";
  std::cout << "imu_count=" << state.imu_count.load() << "\n";
  std::cout << "vsync_count=" << state.vsync_count.load() << "\n";
  std::cout << "points_count=" << state.points_count.load() << "\n";
  std::cout << "event_count=" << state.event_count.load() << "\n";
  std::cout << "dropped_items=" << state.dropped_items.load() << "\n";
  return state.image_count.load() > 0 ? 0 : 4;
}
