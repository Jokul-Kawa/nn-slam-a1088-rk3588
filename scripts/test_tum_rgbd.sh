#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE_DIR="${ORB_SLAM2_ROOT:-${WORKSPACE}/source}"
DEFAULT_PANGOLIN_DIR="${WORKSPACE}/deps/Pangolin-build"
PANGOLIN_BUILD_DIR="${Pangolin_DIR:-${PANGOLIN_DIR:-${DEFAULT_PANGOLIN_DIR}}}"
OUTPUT_DIR="${ORB_SLAM2_OUTPUT_DIR:-${WORKSPACE}/results/tum_rgbd}"

usage() {
  printf 'Usage: %s PATH_TO_rgbd_dataset_freiburg1_xyz [ASSOCIATIONS_FILE]\n' "$0" >&2
  exit 2
}

[[ "$#" -ge 1 && "$#" -le 2 ]] || usage

SEQUENCE_DIR="$1"
ASSOCIATIONS_FILE="${2:-${SOURCE_DIR}/Examples/RGB-D/associations/fr1_xyz.txt}"
VOCABULARY="${SOURCE_DIR}/Vocabulary/ORBvoc.txt"
SETTINGS="${SOURCE_DIR}/Examples/RGB-D/TUM1.yaml"
EXECUTABLE="${SOURCE_DIR}/Examples/RGB-D/rgbd_tum"

for input in "${VOCABULARY}" "${SETTINGS}" "${ASSOCIATIONS_FILE}" "${EXECUTABLE}"; do
  [[ -e "${input}" ]] || {
    printf 'ERROR: required input is missing: %s\n' "${input}" >&2
    exit 1
  }
done

[[ -d "${SEQUENCE_DIR}/rgb" && -d "${SEQUENCE_DIR}/depth" ]] || {
  printf 'ERROR: not a TUM RGB-D sequence directory: %s\n' "${SEQUENCE_DIR}" >&2
  exit 1
}

SEQUENCE_DIR="$(realpath "${SEQUENCE_DIR}")"
ASSOCIATIONS_FILE="$(realpath "${ASSOCIATIONS_FILE}")"

export ORB_SLAM2_USE_VIEWER="${ORB_SLAM2_USE_VIEWER:-1}"
if [[ "${ORB_SLAM2_USE_VIEWER}" != "0" ]]; then
  [[ -n "${DISPLAY:-}" ]] || {
    printf 'ERROR: DISPLAY is unset; viewer mode requires a desktop display.\n' >&2
    exit 1
  }
  export PANGOLIN_WINDOW_URI="${PANGOLIN_WINDOW_URI:-x11://}"
fi

mkdir -p "${OUTPUT_DIR}"
rm -f "${OUTPUT_DIR}/CameraTrajectory.txt" "${OUTPUT_DIR}/KeyFrameTrajectory.txt"

export LD_LIBRARY_PATH="${SOURCE_DIR}/lib:${SOURCE_DIR}/Thirdparty/DBoW2/lib:${SOURCE_DIR}/Thirdparty/g2o/lib:${PANGOLIN_BUILD_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

printf 'Running TUM RGB-D validation; output directory: %s\n' "${OUTPUT_DIR}"
if [[ "${ORB_SLAM2_USE_VIEWER}" == "0" ]]; then
  printf 'ORB-SLAM2 viewer: disabled\n'
else
  printf 'ORB-SLAM2 viewer: enabled; Pangolin window backend: %s\n' "${PANGOLIN_WINDOW_URI}"
fi
(
  cd "${OUTPUT_DIR}"
  "${EXECUTABLE}" "${VOCABULARY}" "${SETTINGS}" "${SEQUENCE_DIR}" "${ASSOCIATIONS_FILE}" \
    2>&1 | tee run.log
)

for trajectory in CameraTrajectory.txt KeyFrameTrajectory.txt; do
  [[ -s "${OUTPUT_DIR}/${trajectory}" ]] || {
    printf 'ERROR: no non-empty output trajectory: %s\n' "${OUTPUT_DIR}/${trajectory}" >&2
    exit 1
  }
done

printf 'PASS: ORB-SLAM2 produced camera and keyframe trajectories.\n'
