#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_DIR="${ORB_SLAM2_ROOT:-${WORKSPACE}/source}"
DEFAULT_PANGOLIN_DIR="${WORKSPACE}/deps/Pangolin-build"
PANGOLIN_BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${DEFAULT_PANGOLIN_DIR}}}"

failed=0

pass() {
  printf 'PASS    %s\n' "$1"
}

missing() {
  printf 'MISSING %s\n' "$1" >&2
  failed=1
}

check_command() {
  if command -v "$1" >/dev/null 2>&1; then
    pass "$1: $(command -v "$1")"
  else
    missing "command: $1"
  fi
}

check_pkg_config() {
  local package="$1"
  local version
  if version="$(pkg-config --modversion "${package}" 2>/dev/null)"; then
    pass "${package}: ${version}"
  else
    missing "pkg-config package: ${package}"
  fi
}

printf 'ORB-SLAM2 environment audit\n'
printf 'Source directory: %s\n' "${SOURCE_DIR}"
printf 'Pangolin directory: %s\n\n' "${PANGOLIN_BUILD_DIR}"

check_command g++
check_command cmake
check_command make
check_command tar
check_pkg_config opencv4
check_pkg_config eigen3

if [[ -f "${PANGOLIN_BUILD_DIR}/PangolinConfig.cmake" ]]; then
  pass "Pangolin CMake configuration"
else
  missing "PangolinConfig.cmake under ${PANGOLIN_BUILD_DIR}"
fi

if [[ -f "${PANGOLIN_BUILD_DIR}/libpango_display.so" ]]; then
  pass "Pangolin display library"
else
  missing "libpango_display.so under ${PANGOLIN_BUILD_DIR}"
fi

if [[ -f "${SOURCE_DIR}/CMakeLists.txt" &&
      -d "${SOURCE_DIR}/Thirdparty/DBoW2" &&
      -d "${SOURCE_DIR}/Thirdparty/g2o" ]]; then
  pass "ORB-SLAM2 source tree"
else
  missing "official ORB-SLAM2 source tree at ${SOURCE_DIR}"
fi

exit "${failed}"
