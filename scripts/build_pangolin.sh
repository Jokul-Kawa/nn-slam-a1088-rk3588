#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEFAULT_SOURCE_DIR="/home/linux-2004/apriltag_slam_ws/external/Pangolin"
SOURCE_DIR="${PANGOLIN_SOURCE_DIR:-${DEFAULT_SOURCE_DIR}}"
BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${WORKSPACE}/deps/Pangolin-build}}"
JOBS="${JOBS:-$(nproc)}"

[[ -f "${SOURCE_DIR}/CMakeLists.txt" ]] || {
  printf 'ERROR: Pangolin source is not present at %s\n' "${SOURCE_DIR}" >&2
  exit 1
}

cmake -S "${SOURCE_DIR}" -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_TOOLS=OFF \
  -DBUILD_TESTS=OFF \
  -DBUILD_PANGOLIN_PYTHON=OFF \
  -DBUILD_PANGOLIN_FFMPEG=OFF \
  -DBUILD_PANGOLIN_LIBDC1394=OFF \
  -DBUILD_PANGOLIN_LIBOPENEXR=OFF \
  -DBUILD_PANGOLIN_LIBRAW=OFF \
  -DBUILD_PANGOLIN_LIBUVC=OFF \
  -DBUILD_PANGOLIN_OPENNI=OFF \
  -DBUILD_PANGOLIN_OPENNI2=OFF \
  -DBUILD_PANGOLIN_REALSENSE=OFF \
  -DBUILD_PANGOLIN_REALSENSE2=OFF \
  -DBUILD_PANGOLIN_DEPTHSENSE=OFF \
  -DBUILD_PANGOLIN_TELICAM=OFF \
  -DBUILD_PANGOLIN_PLEORA=OFF \
  -DBUILD_PANGOLIN_UVC_MEDIAFOUNDATION=OFF

cmake --build "${BUILD_DIR}" --parallel "${JOBS}"

printf '\nPangolin build output is available under %s\n' "${BUILD_DIR}"
