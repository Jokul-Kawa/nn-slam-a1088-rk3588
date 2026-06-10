#include "a1088_capture/callback_state.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace a1088_capture {

namespace {
CallbackState *state_from(void *user_data) {
  return static_cast<CallbackState *>(user_data);
}

double host_timestamp_seconds() {
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}
}  // namespace

void pose_callback(float *pose, double timestamp, void *user_data) {
  auto *state = state_from(user_data);
  PosePacket packet;
  packet.timestamp = timestamp;
  std::copy(pose, pose + 32, packet.pose.begin());
  if (!state->poses.try_push(std::move(packet))) {
    state->dropped_items.fetch_add(1);
  }
  state->pose_count.fetch_add(1);
}

void vsync_callback(double timestamp, void *user_data) {
  auto *state = state_from(user_data);
  VsyncPacket packet;
  packet.timestamp = timestamp;
  if (!state->vsyncs.try_push(packet)) {
    state->dropped_items.fetch_add(1);
  }
  state->vsync_count.fetch_add(1);
}

void imu_callback(float *imu, double timestamp, void *user_data) {
  auto *state = state_from(user_data);
  ImuPacket packet;
  packet.timestamp = timestamp;
  std::copy(imu, imu + 6, packet.imu.begin());
  if (!state->imus.try_push(packet)) {
    state->dropped_items.fetch_add(1);
  }
  state->imu_count.fetch_add(1);
}

void camera_callback(char *img0, char *img1, char *img2, char *img3, double timestamp, int width, int height, void *user_data) {
  auto *state = state_from(user_data);
  ImagePacket packet;
  packet.timestamp = timestamp;
  packet.width = width;
  packet.height = height;
  std::array<char *, 4> images{img0, img1, img2, img3};
  const std::size_t bytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  for (std::size_t index = 0; index < images.size(); ++index) {
    if (images[index] == nullptr) {
      continue;
    }
    packet.images[index].resize(bytes);
    std::memcpy(packet.images[index].data(), images[index], bytes);
  }
  if (state->preview_enabled.load()) {
    ImagePacket preview_packet;
    preview_packet.timestamp = timestamp;
    preview_packet.width = width;
    preview_packet.height = height;
    for (std::size_t index = 0; index < packet.images.size(); ++index) {
      if (!packet.images[index].empty()) {
        preview_packet.images[index] = packet.images[index];
      }
    }
    state->preview_images.try_push_drop_oldest(std::move(preview_packet));
  }
  if (!state->images.try_push(std::move(packet))) {
    state->dropped_items.fetch_add(1);
  }
  state->image_count.fetch_add(1);
}

void points_callback(carina_points *points, double timestamp, void *user_data) {
  auto *state = state_from(user_data);
  FeaturePacket packet;
  packet.timestamp = timestamp;
  if (points != nullptr) {
    for (int camera = 0; camera < points->points_lk_rows && camera < 4; ++camera) {
      for (int index = 0; index < points->points_lk_cols[camera]; ++index) {
        const auto &source = points->points_lk[camera][index];
        FeaturePointCopy copy;
        copy.feature_type = "LK";
        copy.camera_index = camera;
        copy.x = source.x;
        copy.y = source.y;
        copy.id = source.id;
        packet.points.push_back(copy);
      }
    }
    for (int camera = 0; camera < points->points_orb_rows && camera < 4; ++camera) {
      for (int index = 0; index < points->points_orb_cols[camera]; ++index) {
        const auto &source = points->points_orb[camera][index];
        FeaturePointCopy copy;
        copy.feature_type = "ORB";
        copy.camera_index = camera;
        copy.x = source.x;
        copy.y = source.y;
        copy.id = source.id;
        copy.octave = source.octave;
        copy.angle = source.angle;
        copy.response = source.response;
        copy.has_descriptor = true;
        std::copy(source.desc, source.desc + 32, copy.descriptor.begin());
        packet.points.push_back(copy);
      }
    }
  }
  if (!state->features.try_push(std::move(packet))) {
    state->dropped_items.fetch_add(1);
  }
  state->points_count.fetch_add(1);
}

void event_callback(unsigned char event, void *user_data) {
  auto *state = state_from(user_data);
  EventPacket packet;
  packet.timestamp = host_timestamp_seconds();
  packet.event = event;
  if (!state->events.try_push(packet)) {
    state->dropped_items.fetch_add(1);
  }
  state->event_count.fetch_add(1);
}

}  // namespace a1088_capture
