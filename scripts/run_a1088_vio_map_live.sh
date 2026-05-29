#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_DIR="${ORB_SLAM2_ROOT:-${WORKSPACE}/source}"
CARINA_SDK_ROOT="${CARINA_A1088_SDK_ROOT:-${WORKSPACE}/third_party/Carina/carina_SDK_2.5.13/Ubuntu20.04/x86_64}"
PANGOLIN_BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${WORKSPACE}/deps/Pangolin-build}}"
PANGOLIN_COMPAT_DIR="${PANGOLIN_COMPAT_DIR:-${WORKSPACE}/deps/pangolin-compat}"
OUTPUT_DIR="${A1088_VIO_MAP_LIVE_OUTPUT_DIR:-${WORKSPACE}/results/a1088_vio_map_live}"

VOCABULARY="${SOURCE_DIR}/Vocabulary/ORBvoc.txt"
SETTINGS="${SOURCE_DIR}/Examples/Stereo/CarinaA1088.yaml"
EXECUTABLE="${SOURCE_DIR}/Examples/Stereo/a1088_vio_map_live"
CARINA_CONFIG="${CARINA_CONFIG:-${CARINA_SDK_ROOT}/custom_config.yaml}"
CARINA_DATABASE="${CARINA_DATABASE:-${CARINA_SDK_ROOT}/database.bin}"
RUNTIME_ARGS=("$@")

fail() {
  printf 'ERROR: %s\n' "$1" >&2
  exit 1
}

require_file() {
  local path="$1"
  [[ -f "${path}" ]] || fail "required file is missing: ${path}"
}

require_dir() {
  local path="$1"
  [[ -d "${path}" ]] || fail "required directory is missing: ${path}"
}

command -v lsusb >/dev/null 2>&1 || fail "lsusb command is missing"

require_dir "${SOURCE_DIR}"
require_dir "${CARINA_SDK_ROOT}"
require_dir "${CARINA_SDK_ROOT}/lib"
require_file "${VOCABULARY}"
require_file "${SETTINGS}"
require_file "${EXECUTABLE}"
require_file "${CARINA_CONFIG}"
require_file "${CARINA_DATABASE}"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_vio_client.so"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_vio.so"
require_file "${CARINA_SDK_ROOT}/lib/libcarina_client.so"

if ! lsusb | grep -q '0906:5678'; then
  fail "A1088 USB device 0906:5678 is not visible. Flip Type-C orientation, use a USB3 data cable, plug directly into the PC, and power-cycle the module."
fi

if [[ "${A1088_VIO_MAP_LIVE_USE_VIEWER:-1}" == "0" ]]; then
  if [[ " ${RUNTIME_ARGS[*]} " != *" --no-viewer "* ]]; then
    RUNTIME_ARGS+=("--no-viewer")
  fi
fi

if [[ " ${RUNTIME_ARGS[*]} " != *" --no-viewer "* || " ${RUNTIME_ARGS[*]} " != *" --no-preview "* ]]; then
  [[ -n "${DISPLAY:-}" ]] || fail "DISPLAY is unset; windowed mode requires a desktop display; use --no-viewer --no-preview for headless benchmarking"
fi

if [[ " ${RUNTIME_ARGS[*]} " != *" --no-viewer "* ]]; then
  export PANGOLIN_WINDOW_URI="${PANGOLIN_WINDOW_URI:-x11://}"
fi

export LD_LIBRARY_PATH="${SOURCE_DIR}/lib:${SOURCE_DIR}/Thirdparty/DBoW2/lib:${SOURCE_DIR}/Thirdparty/g2o/lib:${CARINA_SDK_ROOT}/lib:${PANGOLIN_COMPAT_DIR}:${PANGOLIN_BUILD_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

mkdir -p "${OUTPUT_DIR}"

printf 'A1088 VIO-Map Live Demo preflight passed.\n'
printf 'Output directory: %s\n' "${OUTPUT_DIR}"
printf 'Executable: %s\n' "${EXECUTABLE}"
printf 'Settings: %s\n' "${SETTINGS}"
printf 'Carina SDK: %s\n' "${CARINA_SDK_ROOT}"
printf 'Main trajectory: CameraTrajectory.txt from Carina SDK VIO aligned to ORB-SLAM2 map frame.\n'
printf 'Auxiliary trajectory: OrbSlam2CameraTrajectory.txt from ORB-SLAM2.\n'

if [[ "${CARINA_CHECK_ONLY:-0}" == "1" ]]; then
  exit 0
fi

(
  cd "${OUTPUT_DIR}"
  "${EXECUTABLE}" "${VOCABULARY}" "${SETTINGS}" "${CARINA_CONFIG}" "${CARINA_DATABASE}" "${RUNTIME_ARGS[@]}" 2>&1 | tee run.log
)
