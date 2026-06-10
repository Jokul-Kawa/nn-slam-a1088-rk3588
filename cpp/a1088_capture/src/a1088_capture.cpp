#include "a1088_capture/callback_state.hpp"
#include "a1088_capture/capture_options.hpp"
#include "a1088_capture/dataset_writer.hpp"
#include "carina_a1088.h"

#include <opencv2/opencv.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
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
  sdk.get_cam_param = load_symbol<decltype(sdk.get_cam_param)>(sdk.handle, "carina_a1088_get_cam_param");
  return sdk;
}

a1088_capture::CaptureOptions parse_args(int argc, char **argv) {
  a1088_capture::CaptureOptions options;
  for (int index = 1; index < argc; ++index) {
    std::string arg = argv[index];
    if (arg == "--synthetic") {
      options.synthetic = true;
    } else if (arg == "--output" && index + 1 < argc) {
      options.output_dir = argv[++index];
    } else if (arg == "--duration-seconds" && index + 1 < argc) {
      options.duration_seconds = std::stoi(argv[++index]);
    } else if (arg == "--image-fps" && index + 1 < argc) {
      options.image_fps = std::stod(argv[++index]);
    } else if (arg == "--config" && index + 1 < argc) {
      options.config_path = argv[++index];
    } else if (arg == "--database" && index + 1 < argc) {
      options.database_path = argv[++index];
    } else if (arg == "--show-preview") {
      options.show_preview = true;
    } else if (arg == "--preview-fps" && index + 1 < argc) {
      options.preview_fps = std::stod(argv[++index]);
    }
  }
  return options;
}

int queue_depth(const a1088_capture::CallbackState &state) {
  return static_cast<int>(
      state.images.size() + state.poses.size() + state.imus.size() + state.vsyncs.size() + state.events.size() + state.features.size());
}

void drain_metadata(a1088_capture::CallbackState &state, a1088_capture::DatasetWriter &writer, std::atomic<int> &write_failures) {
  a1088_capture::PosePacket pose;
  while (state.poses.try_pop(pose)) {
    try {
      writer.write_pose(pose);
    } catch (...) {
      write_failures.fetch_add(1);
    }
  }

  a1088_capture::ImuPacket imu;
  while (state.imus.try_pop(imu)) {
    try {
      writer.write_imu(imu);
    } catch (...) {
      write_failures.fetch_add(1);
    }
  }

  a1088_capture::VsyncPacket vsync;
  while (state.vsyncs.try_pop(vsync)) {
    try {
      writer.write_vsync(vsync);
    } catch (...) {
      write_failures.fetch_add(1);
    }
  }

  a1088_capture::EventPacket event;
  while (state.events.try_pop(event)) {
    try {
      writer.write_event(event);
    } catch (...) {
      write_failures.fetch_add(1);
    }
  }

  a1088_capture::FeaturePacket features;
  while (state.features.try_pop(features)) {
    try {
      writer.write_features(features);
    } catch (...) {
      write_failures.fetch_add(1);
    }
  }
}

bool should_write_image_packet(const a1088_capture::ImagePacket &image, double image_fps, double &last_written_timestamp) {
  if (image_fps <= 0.0) {
    return true;
  }
  const double interval_seconds = 1.0 / image_fps;
  if (last_written_timestamp < 0.0 || image.timestamp - last_written_timestamp >= interval_seconds) {
    last_written_timestamp = image.timestamp;
    return true;
  }
  return false;
}

void writer_loop(a1088_capture::CallbackState &state, a1088_capture::DatasetWriter &writer, std::atomic<bool> &running, double image_fps) {
  std::atomic<int> write_failures{0};
  double last_written_image_timestamp = -1.0;
  auto last_flush_time = std::chrono::steady_clock::now();
  while (running.load() || queue_depth(state) > 0) {
    a1088_capture::ImagePacket image;
    if (state.images.wait_pop_for(image, std::chrono::milliseconds(20))) {
      try {
        if (should_write_image_packet(image, image_fps, last_written_image_timestamp)) {
          if (!image.images[0].empty()) {
            writer.write_frame("left", image.timestamp, image.width, image.height, image.images[0]);
          }
          if (!image.images[1].empty()) {
            writer.write_frame("right", image.timestamp, image.width, image.height, image.images[1]);
          }
        }
      } catch (...) {
        write_failures.fetch_add(1);
      }
    }
    drain_metadata(state, writer, write_failures);
    writer.write_health(queue_depth(state), state.dropped_items.load(), write_failures.load());
    const auto now = std::chrono::steady_clock::now();
    if (now - last_flush_time >= std::chrono::milliseconds(250)) {
      writer.flush();
      last_flush_time = now;
    }
  }
  writer.flush();
}

void show_preview_frame(const a1088_capture::ImagePacket &image) {
  if (!image.images[0].empty()) {
    cv::Mat left(image.height, image.width, CV_8UC1, const_cast<uint8_t *>(image.images[0].data()));
    cv::imshow("A1088 left live", left);
  }
  if (!image.images[1].empty()) {
    cv::Mat right(image.height, image.width, CV_8UC1, const_cast<uint8_t *>(image.images[1].data()));
    cv::imshow("A1088 right live", right);
  }
}

void preview_loop(
    a1088_capture::CallbackState &state,
    std::atomic<bool> &running,
    std::atomic<bool> &stop_requested,
    double preview_fps) {
  cv::namedWindow("A1088 left live", cv::WINDOW_NORMAL);
  cv::namedWindow("A1088 right live", cv::WINDOW_NORMAL);
  cv::resizeWindow("A1088 left live", 640, 480);
  cv::resizeWindow("A1088 right live", 640, 480);
  const double min_interval_s = preview_fps > 0.0 ? 1.0 / preview_fps : 0.0;
  auto last_show = std::chrono::steady_clock::time_point{};
  while (running.load() || state.preview_images.size() > 0) {
    a1088_capture::ImagePacket image;
    if (!state.preview_images.wait_pop_for(image, std::chrono::milliseconds(5))) {
      const int key = cv::waitKey(1) & 0xff;
      if (key == 'q' || key == 27) {
        stop_requested.store(true);
      }
      continue;
    }

    a1088_capture::ImagePacket newer;
    while (state.preview_images.try_pop(newer)) {
      image = std::move(newer);
    }

    const auto now = std::chrono::steady_clock::now();
    if (min_interval_s > 0.0 && last_show.time_since_epoch().count() != 0) {
      const auto elapsed = std::chrono::duration<double>(now - last_show).count();
      if (elapsed < min_interval_s) {
        const int wait_ms = std::max(1, static_cast<int>(std::floor((min_interval_s - elapsed) * 1000.0)));
        const int key = cv::waitKey(wait_ms) & 0xff;
        if (key == 'q' || key == 27) {
          stop_requested.store(true);
        }
      }
    }
    show_preview_frame(image);
    last_show = std::chrono::steady_clock::now();
    const int key = cv::waitKey(1) & 0xff;
    if (key == 'q' || key == 27) {
      stop_requested.store(true);
    }
  }
  cv::destroyWindow("A1088 left live");
  cv::destroyWindow("A1088 right live");
}

void write_synthetic_capture(const std::string &output_dir) {
  a1088_capture::DatasetWriter writer(output_dir);
  writer.write_calibration("synthetic: true\n", "sdk=synthetic\n");
  std::vector<uint8_t> left(16 * 12, 80);
  std::vector<uint8_t> right(16 * 12, 120);
  for (int frame = 0; frame < 5; ++frame) {
    const double timestamp = 100.0 + frame * 0.1;
    writer.write_frame("left", timestamp, 16, 12, left);
    writer.write_frame("right", timestamp, 16, 12, right);

    a1088_capture::PosePacket pose;
    pose.timestamp = timestamp;
    pose.pose[0] = 1.0f;
    pose.pose[5] = 1.0f;
    pose.pose[10] = 1.0f;
    pose.pose[15] = 1.0f;
    pose.pose[12] = static_cast<float>(frame) * 0.01f;
    writer.write_pose(pose);

    a1088_capture::ImuPacket imu;
    imu.timestamp = timestamp;
    imu.imu = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f};
    writer.write_imu(imu);

    a1088_capture::VsyncPacket vsync;
    vsync.timestamp = timestamp;
    writer.write_vsync(vsync);

    a1088_capture::EventPacket event;
    event.timestamp = timestamp;
    event.event = 7;
    writer.write_event(event);
  }

  a1088_capture::FeaturePacket features;
  features.timestamp = 100.0;
  a1088_capture::FeaturePointCopy point;
  point.feature_type = "ORB";
  point.camera_index = 0;
  point.x = 10.0f;
  point.y = 20.0f;
  point.id = 99;
  point.has_descriptor = true;
  features.points.push_back(point);
  writer.write_features(features);
  writer.write_health(0, 0, 0);
  writer.close(true);
}
}  // namespace

int main(int argc, char **argv) {
  auto options = parse_args(argc, argv);
  if (options.output_dir.empty()) {
    std::cerr << "usage: a1088_capture --output <capture_dir> [--synthetic] [--duration-seconds N] [--image-fps FPS] [--show-preview] [--preview-fps FPS] [--config path] [--database path]\n";
    return 64;
  }

  if (options.synthetic) {
    write_synthetic_capture(options.output_dir);
    return 0;
  }

  a1088_capture::DatasetWriter writer(options.output_dir);
  const std::string config = read_text(options.config_path);
  a1088_capture::CallbackState state;
  SdkApi sdk = load_sdk();

  int init_result = sdk.init(const_cast<char *>(config.c_str()), const_cast<char *>(options.database_path.c_str()), -1, -1, -1);
  if (init_result != 0) {
    std::cerr << "carina_a1088_init failed: " << init_result << "\n";
    writer.close(false);
    return 2;
  }

  writer.write_calibration(
      sdk.get_cam_param() ? sdk.get_cam_param() : "",
      std::string("sdk_version=") + (sdk.get_sdk_version() ? sdk.get_sdk_version() : "") + "\n");

  std::atomic<bool> running{true};
  std::atomic<bool> stop_requested{false};
  state.preview_enabled.store(options.show_preview);
  std::thread writer_thread(writer_loop, std::ref(state), std::ref(writer), std::ref(running), options.image_fps);
  std::thread preview_thread;
  if (options.show_preview) {
    preview_thread = std::thread(preview_loop, std::ref(state), std::ref(running), std::ref(stop_requested), options.preview_fps);
  }

  int start_result = sdk.start(
      a1088_capture::pose_callback,
      a1088_capture::vsync_callback,
      a1088_capture::imu_callback,
      a1088_capture::camera_callback,
      a1088_capture::points_callback,
      a1088_capture::event_callback,
      &state);
  if (start_result != 0) {
    running.store(false);
    writer_thread.join();
    sdk.release();
    writer.close(false);
    return 3;
  }

  sdk.resume();
  const auto end_time = std::chrono::steady_clock::now() + std::chrono::seconds(options.duration_seconds);
  while (std::chrono::steady_clock::now() < end_time && !stop_requested.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::cout << "images=" << state.image_count.load()
              << " pose=" << state.pose_count.load()
              << " imu=" << state.imu_count.load()
              << " vsync=" << state.vsync_count.load()
              << " queue=" << queue_depth(state)
              << " dropped=" << state.dropped_items.load() << "\n";
  }

  sdk.pause();
  sdk.stop();
  sdk.release();
  running.store(false);
  state.images.close();
  state.poses.close();
  state.imus.close();
  state.vsyncs.close();
  state.events.close();
  state.features.close();
  state.preview_images.close();
  writer_thread.join();
  if (preview_thread.joinable()) {
    preview_thread.join();
  }
  writer.close(true);
  return 0;
}
