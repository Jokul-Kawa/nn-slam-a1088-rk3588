#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_DIR="${ORB_SLAM2_ROOT:-${WORKSPACE}/source}"
DEFAULT_PANGOLIN_DIR="${WORKSPACE}/deps/Pangolin-build"
PANGOLIN_BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${DEFAULT_PANGOLIN_DIR}}}"
OPENCV_CMAKE_DIR="${OpenCV_DIR:-/usr/lib/x86_64-linux-gnu/cmake/opencv4}"
JOBS="${JOBS:-$(nproc)}"

fail() {
  printf 'ERROR: %s\n' "$1" >&2
  exit 1
}

[[ -f "${SOURCE_DIR}/CMakeLists.txt" ]] ||
  fail "ORB-SLAM2 source is not present at ${SOURCE_DIR}"
[[ -d "${SOURCE_DIR}/Thirdparty/DBoW2" ]] ||
  fail "missing ${SOURCE_DIR}/Thirdparty/DBoW2"
[[ -d "${SOURCE_DIR}/Thirdparty/g2o" ]] ||
  fail "missing ${SOURCE_DIR}/Thirdparty/g2o"
[[ -f "${PANGOLIN_BUILD_DIR}/PangolinConfig.cmake" ]] ||
  fail "Pangolin configuration is not present at ${PANGOLIN_BUILD_DIR}; run scripts/build_pangolin.sh"
[[ -d "${OPENCV_CMAKE_DIR}" ]] ||
  fail "OpenCV CMake directory is not present at ${OPENCV_CMAKE_DIR}"

build_project() {
  local directory="$1"
  printf '\nConfiguring %s\n' "${directory}"
  cmake -S "${directory}" -B "${directory}/build" \
    -DCMAKE_BUILD_TYPE=Release
  printf 'Building %s\n' "${directory}"
  cmake --build "${directory}/build" --parallel "${JOBS}"
}

build_project "${SOURCE_DIR}/Thirdparty/DBoW2"
build_project "${SOURCE_DIR}/Thirdparty/g2o"

if [[ ! -f "${SOURCE_DIR}/Vocabulary/ORBvoc.txt" ]]; then
  [[ -f "${SOURCE_DIR}/Vocabulary/ORBvoc.txt.tar.gz" ]] ||
    fail "neither ORBvoc.txt nor ORBvoc.txt.tar.gz is available"
  printf '\nExtracting ORB vocabulary\n'
  tar -xf "${SOURCE_DIR}/Vocabulary/ORBvoc.txt.tar.gz" \
    -C "${SOURCE_DIR}/Vocabulary"
fi

printf '\nConfiguring ORB-SLAM2\n'
cmake -S "${SOURCE_DIR}" -B "${SOURCE_DIR}/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR="${OPENCV_CMAKE_DIR}" \
  -DPangolin_DIR="${PANGOLIN_BUILD_DIR}"

printf 'Building ORB-SLAM2\n'
cmake --build "${SOURCE_DIR}/build" --parallel "${JOBS}"

printf '\nBuild output is available under %s/lib and %s/Examples\n' \
  "${SOURCE_DIR}" "${SOURCE_DIR}"
