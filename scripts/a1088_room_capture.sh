#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAPTURE_ROOT="${A1088_CAPTURE_ROOT:-$HOME/a1088_captures}"
RUNTIME_PATH_DEFAULT="carina_SDK_2.5.13/Ubuntu20.04/x86_64/lib:/home/linux-2004/ORB-SLAM2/deps/pangolin-compat:/home/linux-2004/ORB-SLAM2/deps/Pangolin-build"
A1088_RUNTIME_PATH="${A1088_RUNTIME_PATH:-$RUNTIME_PATH_DEFAULT}"
A1088_USBRESET_DEVICE="${A1088_USBRESET_DEVICE:-0906:5678}"

CAPTURE_BIN="$ROOT_DIR/build/a1088_capture/a1088_capture/a1088_capture"
SMOKE_BIN="$ROOT_DIR/build/a1088_capture/a1088_capture/a1088_smoke_test"
SDK_CONFIG="$ROOT_DIR/carina_SDK_2.5.13/Ubuntu20.04/x86_64/custom_config.yaml"
SDK_DATABASE="$ROOT_DIR/carina_SDK_2.5.13/Ubuntu20.04/x86_64/database.bin"

SMOKE_SECONDS="${A1088_SMOKE_SECONDS:-10}"
TEST_SECONDS="${A1088_TEST_SECONDS:-30}"
FULL_SECONDS="${A1088_FULL_SECONDS:-180}"
IMAGE_FPS="${A1088_IMAGE_FPS:-1}"
UNDISTORT_FOCAL_SCALE="${A1088_UNDISTORT_FOCAL_SCALE:-2.0}"

usage() {
  cat <<'EOF'
用法:
  scripts/a1088_room_capture.sh guided-room
  scripts/a1088_room_capture.sh preflight
  scripts/a1088_room_capture.sh smoke
  scripts/a1088_room_capture.sh test30
  scripts/a1088_room_capture.sh full [seconds]

环境变量:
  A1088_CAPTURE_ROOT   采集输出根目录，默认: $HOME/a1088_captures
  A1088_RUNTIME_PATH   SDK 运行库路径
  A1088_SMOKE_SECONDS  smoke test 时长，默认: 10
  A1088_TEST_SECONDS   试采集时长，默认: 30
  A1088_FULL_SECONDS   正式采集时长，默认: 180
  A1088_IMAGE_FPS      保存图像帧率，默认: 1
  A1088_UNDISTORT_FOCAL_SCALE  正常画面虚拟焦距倍率，默认: 2.0
EOF
}

require_file() {
  if [[ ! -f "$1" ]]; then
    echo "缺少文件: $1" >&2
    exit 2
  fi
}

require_executable() {
  if [[ ! -x "$1" ]]; then
    echo "缺少可执行程序: $1" >&2
    echo "请先运行: cmake -S cpp -B build/a1088_capture && cmake --build build/a1088_capture -j2" >&2
    exit 2
  fi
}

show_prompt() {
  local message="$1"
  printf '\a'
  echo
  echo "============================================================"
  echo "$message"
  echo "============================================================"
}

reset_usb_if_configured() {
  if [[ -z "$A1088_USBRESET_DEVICE" ]]; then
    return
  fi
  if ! command -v usbreset >/dev/null 2>&1; then
    echo "提示: 系统里没有 usbreset，跳过 USB 预复位。"
    return
  fi
  echo "先执行 USB 预复位: $A1088_USBRESET_DEVICE"
  if usbreset "$A1088_USBRESET_DEVICE"; then
    sleep 2
  else
    echo "提示: usbreset 失败，继续直接尝试启动采集。"
  fi
}

preflight() {
  require_executable "$CAPTURE_BIN"
  require_executable "$SMOKE_BIN"
  require_file "$SDK_CONFIG"
  require_file "$SDK_DATABASE"
  mkdir -p "$CAPTURE_ROOT"

  echo "项目目录: $ROOT_DIR"
  echo "采集输出根目录: $CAPTURE_ROOT"
  echo "SDK 配置: $SDK_CONFIG"
  echo "SDK database: $SDK_DATABASE"
  echo "运行库路径: $A1088_RUNTIME_PATH"
  echo "保存图像帧率: ${IMAGE_FPS} fps"
  echo "正常视角虚拟焦距倍率: ${UNDISTORT_FOCAL_SCALE}x"
  echo
  df -h "$CAPTURE_ROOT"
}

timeline_schedule() {
  local seconds="$1"
  case "$seconds" in
    30)
      cat <<'EOF'
0|开始。对准第一面有 tag 的墙，保持不动。
2|慢慢扫第一面墙。
8|慢慢转向第二面墙。
14|慢慢转向第三面墙。
20|慢慢转向第四面墙。
26|镜头向下 30 到 45 度，扫地板 tag。
29|回到稳定姿态，保持不动，等待结束。
EOF
      ;;
    180)
      cat <<'EOF'
0|开始。对准第一面有 tag 的墙，保持不动。
5|慢慢扫第一面墙，移动要稳。
35|慢慢转向第二面墙，继续扫墙面 tag。
65|慢慢转向第三面墙，经过墙角时停一下。
95|慢慢转向第四面墙，继续保持镜头稳定。
125|镜头向下 30 到 45 度，扫地板 tag。
155|补扫墙角和刚才可能漏掉的位置。
175|回到起点附近，对准墙面，保持不动，等待结束。
EOF
      ;;
    *)
      cat <<EOF
0|开始。对准第一面有 tag 的墙，保持不动。
$((seconds / 4))|慢慢移动到下一面墙。
$((seconds / 2))|继续扫下一面墙或墙角。
$((seconds * 3 / 4))|镜头向下扫地板 tag，或者补扫漏掉的位置。
$((seconds - 5))|回到稳定姿态，保持不动，等待结束。
EOF
      ;;
  esac
}

run_timeline() {
  local seconds="$1"
  local capture_pid="$2"
  mapfile -t schedule < <(timeline_schedule "$seconds")
  local index=0
  local start_epoch
  start_epoch="$(date +%s)"

  while kill -0 "$capture_pid" 2>/dev/null; do
    local elapsed
    elapsed="$(( $(date +%s) - start_epoch ))"
    while [[ "$index" -lt "${#schedule[@]}" ]]; do
      local entry="${schedule[$index]}"
      local checkpoint="${entry%%|*}"
      local message="${entry#*|}"
      if [[ "$elapsed" -lt "$checkpoint" ]]; then
        break
      fi
      printf '\a\n[采集到第 %3s 秒] %s\n' "$checkpoint" "$message"
      index=$((index + 1))
    done
    sleep 1
  done
}

smoke() {
  preflight
  echo
  show_prompt "现在开始 smoke test，时长 ${SMOKE_SECONDS} 秒。这个阶段不用扫墙，保持模组连接稳定即可。"
  reset_usb_if_configured
  LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
    "$SMOKE_BIN" \
      "$SDK_CONFIG" \
      "$SDK_DATABASE" \
      "$SMOKE_SECONDS"
}

capture_once() {
  local label="$1"
  local seconds="$2"
  local capture_dir="$CAPTURE_ROOT/${label}_${seconds}s_$(date +%Y%m%d_%H%M%S)"

  preflight
  echo
  echo "本次采集目录: $capture_dir"
  show_prompt "现在开始 ${seconds} 秒采集。按终端里的中文时间节点行动，不要自己数秒。"
  reset_usb_if_configured
  LD_LIBRARY_PATH="$A1088_RUNTIME_PATH" \
    "$CAPTURE_BIN" \
      --output "$capture_dir" \
      --duration-seconds "$seconds" \
      --image-fps "$IMAGE_FPS" &
  local capture_pid=$!
  run_timeline "$seconds" "$capture_pid" &
  local timeline_pid=$!
  wait "$capture_pid"
  local capture_status=$?
  kill "$timeline_pid" 2>/dev/null || true
  wait "$timeline_pid" 2>/dev/null || true
  if [[ "$capture_status" -ne 0 ]]; then
    exit "$capture_status"
  fi

  echo
  show_prompt "采集结束。现在自动校验数据集，请看是否输出 PASS。"
  python3 -m a1088_room_mapping.cli validate "$capture_dir"

  echo
  show_prompt "现在自动生成最终正常照片。保存位置就是 images_left 和 images_right，不要看 raw 鱼眼备份目录。"
  python3 -m a1088_room_mapping.cli undistort-images "$capture_dir" --fps "$IMAGE_FPS" --focal-scale "$UNDISTORT_FOCAL_SCALE" --output-dir "$capture_dir"

  cat > "$capture_dir/README_先看这里.txt" <<EOF
这次采集的最终正常照片在这里：

左目正常照片: $capture_dir/images_left
右目正常照片: $capture_dir/images_right
正常照片内参: $capture_dir/calibration/undistorted_camera_params.yaml
普通视角倍率: $UNDISTORT_FOCAL_SCALE

不要把下面两个目录当成最终照片，它们只是原始鱼眼备份：
$capture_dir/images_left_raw
$capture_dir/images_right_raw
EOF

  echo
  echo "最近 20 条写盘健康记录。正常情况应全部是 0,0,0："
  tail -n 20 "$capture_dir/metadata/write_health.csv"

  echo
  echo "关键 metadata 行数："
  wc -l \
    "$capture_dir/metadata/frames.csv" \
    "$capture_dir/metadata/poses.csv" \
    "$capture_dir/metadata/imu.csv" \
    "$capture_dir/metadata/vsync.csv"

  echo
  echo "本次采集目录: $capture_dir"
  echo "最终正常照片左目: $capture_dir/images_left"
  echo "最终正常照片右目: $capture_dir/images_right"
  echo "正常照片内参: $capture_dir/calibration/undistorted_camera_params.yaml"
  echo "原始鱼眼备份: $capture_dir/images_left_raw 和 $capture_dir/images_right_raw"
}

test30() {
  capture_once "room_test" "$TEST_SECONDS"
}

full() {
  local seconds="${1:-$FULL_SECONDS}"
  capture_once "room_full" "$seconds"
}

pause_for_operator() {
  local message="$1"
  show_prompt "$message"
  read -r -p "准备好了按回车继续；要停止就按 Ctrl-C。"
}

guided_room() {
  preflight
  cat <<'EOF'

操作提醒:
  1. 双手拿稳模组，镜头朝前，不要挡住左右镜头。
  2. 模组高度保持在胸口到眼睛之间。
  3. 尽量离有 tag 的墙 0.8m 到 1.2m。
  4. 慢慢移动，90 度转身用 5 到 8 秒。
  5. 先扫四面有 tag 的墙，再低头扫地板 tag。
  6. 不要长时间拍天花板。
EOF

  pause_for_operator "第 1 步，共 3 步：保持模组连接稳定。现在要跑 smoke test。"
  smoke

  pause_for_operator "第 2 步，共 3 步：站到房间起点，镜头对准第一面有 tag 的墙。按回车后先静止 2 秒，然后跟随中文时间提示做 30 秒试采集。"
  test30

  pause_for_operator "第 3 步，共 3 步：如果刚才输出 PASS，并且写盘健康都是 0,0,0，现在开始正式房间采集。按回车后跟随中文时间提示行动。"
  full "$FULL_SECONDS"
}

command="${1:-help}"
case "$command" in
  help|--help|-h)
    usage
    ;;
  preflight)
    preflight
    ;;
  smoke)
    smoke
    ;;
  test30)
    test30
    ;;
  full)
    shift || true
    full "${1:-$FULL_SECONDS}"
    ;;
  guided-room)
    guided_room
    ;;
  *)
    echo "未知命令: $command" >&2
    usage >&2
    exit 64
    ;;
esac
