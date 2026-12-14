#!/usr/bin/env bash
# ============================================================================
# 无 RViz 录包：启动 FAST-LIVO2 并录制 rosbag
#
# 机器人配置：由 $WS/.fastlivo_robot 决定（先运行 ./scripts/set_robot.sh <robot>）
#
# 默认：
#   - 用 run_livo.sh 启动（带 TimeSyncV2 同步板 + 实测 Δ），rviz 固定关闭
#   - 录原始传感器 + 关键输出话题到 ~/bags/fast_livo/
#   - Ctrl+C 同时停止录包和算法；已生成的 bag 会正常收尾
#
# 用法:
#   ./scripts/record_bag.sh                         # 启动 + 录到 Ctrl+C
#   ./scripts/record_bag.sh --duration 120          # 只录 2 分钟
#   ./scripts/record_bag.sh --no-launch             # 系统已在跑，只录包
#   ./scripts/record_bag.sh --no-timesync           # 不启动同步板，用 launch.sh
#   ./scripts/record_bag.sh --raw-only              # 只录原始传感器
#   ./scripts/record_bag.sh --bag-dir ~/bags --name test1
#   ./scripts/record_bag.sh --topics "/livox/lidar /livox/imu /camera/color/image_raw"
#   ./scripts/record_bag.sh --skip-preflight        # 跳过启动前自检
#   ./scripts/record_bag.sh --lz4                   # LZ4 压缩（CPU 换体积）
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DURATION=0
BAG_DIR="${BAG_DIR:-$HOME/bags/fast_livo}"
BAG_NAME=""
MIN_SPACE="2G"
LZ4=0
LAUNCH=1
TIMESYNC=1
SKIP_PREFLIGHT=0
RAW_ONLY=0
TOPICS_OVERRIDE=""
PASS_ARGS=()

usage() { sed -n '2,22p' "$0"; }

while [ "$#" -gt 0 ]; do
  case "$1" in
    robot:=*)         echo "错误: robot:= 已移除；机器人配置由 .fastlivo_robot 决定，请先运行 ./scripts/set_robot.sh <robot>" >&2; exit 2 ;;
    --duration=*)     DURATION="${1#*=}" ;;
    --duration)       shift; DURATION="${1:-}" ;;
    --bag-dir=*)      BAG_DIR="${1#*=}" ;;
    --bag-dir)        shift; BAG_DIR="${1:-}" ;;
    --name=*)         BAG_NAME="${1#*=}" ;;
    --name)           shift; BAG_NAME="${1:-}" ;;
    --min-space=*)    MIN_SPACE="${1#*=}" ;;
    --min-space)      shift; MIN_SPACE="${1:-}" ;;
    --topics=*)       TOPICS_OVERRIDE="${1#*=}" ;;
    --topics)         shift; TOPICS_OVERRIDE="${1:-}" ;;
    --lz4)            LZ4=1 ;;
    --raw-only)       RAW_ONLY=1 ;;
    --no-launch)      LAUNCH=0 ;;
    --no-timesync)    TIMESYNC=0 ;;
    --skip-preflight) SKIP_PREFLIGHT=1 ;;
    rviz:=*)          echo "提示: 录包脚本固定 rviz:=false，忽略 $1" >&2 ;;
    -h|--help)        usage; exit 0 ;;
    *)                PASS_ARGS+=("$1") ;;
  esac
  shift
done

# 机器人配置的唯一来源：$WS/.fastlivo_robot（由 scripts/set_robot.sh 写入）
# shellcheck source=../src/fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"
ROBOT="$(fastlivo_robot)" || exit 1

case "$DURATION" in
  ''|*[!0-9]*) echo "错误: --duration 需要整数秒，当前为 '$DURATION'" >&2; exit 2 ;;
esac
[ -n "$BAG_DIR" ] || { echo "错误: --bag-dir 不能为空" >&2; exit 2; }

ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
[ -f "$ROS_SETUP" ] || { echo "找不到 $ROS_SETUP" >&2; exit 1; }
# shellcheck disable=SC1090
source "$ROS_SETUP"
if ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
    if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
      # shellcheck disable=SC1090
      source "$cand/devel/setup.bash" --extend
      break
    fi
  done
fi
# Xsens 驱动在兄弟工作区（/status 是自定义消息，录包前先 source）
for cand in "${XSENS_WS:-}" "$HOME/catkin_ws/xsens_ws" \
            "$HOME/catkin_ws/xsens_ws/src/Xsens_MTi_ROS_Driver_and_Ntrip_Client" \
            "$HOME/catkin_ws/Xsens_MTi_ROS_Driver_and_Ntrip_Client"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "$cand/devel/setup.bash" --extend
    break
  fi
done
# shellcheck disable=SC1090
source "$WS/devel/setup.bash" --extend

for b in rosbag rostopic roslaunch; do
  command -v "$b" >/dev/null 2>&1 || { echo "错误: 找不到 $b，请先安装/编译 ROS 工作区" >&2; exit 1; }
done

DEFAULT_TOPICS=(
  /livox/lidar
  /livox/imu
  /imu/data
  /status
  /camera/color/image_raw
  /camera/color/camera_info
  /tf
  /tf_static
  /aft_mapped_to_init
  /cloud_registered
  /LIVO2/imu_propagate
)
RAW_TOPICS=(
  /livox/lidar
  /livox/imu
  /imu/data
  /status
  /camera/color/image_raw
  /camera/color/camera_info
  /tf
  /tf_static
)

if [ -n "$TOPICS_OVERRIDE" ]; then
  read -r -a TOPICS <<< "$TOPICS_OVERRIDE"
elif [ "$RAW_ONLY" = 1 ]; then
  TOPICS=("${RAW_TOPICS[@]}")
else
  TOPICS=("${DEFAULT_TOPICS[@]}")
fi
[ "${#TOPICS[@]}" -gt 0 ] || { echo "错误: 话题列表为空" >&2; exit 2; }

mkdir -p "$BAG_DIR"
if [ -z "$BAG_NAME" ]; then
  BAG_NAME="fast_livo_${ROBOT}_$(date +%Y%m%d_%H%M%S)"
fi
BAG_NAME="${BAG_NAME%.bag}.bag"
BAG_PATH="$BAG_DIR/$BAG_NAME"
[ ! -e "$BAG_PATH" ] || { echo "错误: 文件已存在: $BAG_PATH" >&2; exit 2; }
META_PATH="$BAG_PATH.meta.txt"
LAUNCH_LOG="$BAG_DIR/${BAG_NAME%.bag}.launch.log"
RECORD_LOG="$BAG_DIR/${BAG_NAME%.bag}.record.log"

free_kb="$(df -Pk "$BAG_DIR" | awk 'NR==2{print $4}')"
echo "=== 录包 ==="
echo "bag    : $BAG_PATH"
echo "topics : ${TOPICS[*]}"
echo "磁盘剩余: $((free_kb / 1024 / 1024)) GB（低于 $MIN_SPACE 时 rosbag 会自动停止）"
case " ${TOPICS[*]} " in
  *"/camera/color/image_raw "*) echo "提示: 默认 D455 原始 RGB 为 1280x800@30，约 92 MB/s；仅图像 10 分钟约 55 GB" ;;
esac

STACK_PID=""
if [ "$LAUNCH" = 1 ]; then
  if [ "$TIMESYNC" = 1 ]; then
    echo "=== 启动: run_livo.sh（同步板 + 实测 Δ，rviz:=false）==="
    setsid env SKIP_PREFLIGHT="$SKIP_PREFLIGHT" \
      "$WS/src/time_sync/scripts/run_livo.sh" rviz:=false "${PASS_ARGS[@]+"${PASS_ARGS[@]}"}" \
      > "$LAUNCH_LOG" 2>&1 &
    STACK_PID=$!
  else
    echo "=== 启动: launch.sh（不启动同步板，rviz:=false）==="
    LAUNCH_ARGS=("rviz:=false")
    [ "$SKIP_PREFLIGHT" = 1 ] && LAUNCH_ARGS+=("--skip-preflight")
    setsid "$WS/scripts/launch.sh" "${LAUNCH_ARGS[@]}" "${PASS_ARGS[@]+"${PASS_ARGS[@]}"}" \
      > "$LAUNCH_LOG" 2>&1 &
    STACK_PID=$!
  fi
  echo "启动日志: $LAUNCH_LOG"
else
  echo "=== 只录包（不启动系统）==="
  if ! timeout 3 rostopic list >/dev/null 2>&1; then
    echo "错误: 没有运行中的 ROS master；先启动系统，或去掉 --no-launch" >&2
    exit 1
  fi
fi

topic_in_list() {
  local t="$1" x
  for x in "${TOPICS[@]}"; do [ "$x" = "$t" ] && return 0; done
  return 1
}

wait_topic() {
  local topic="$1" timeout="${2:-60}" i=0
  while [ "$i" -lt "$timeout" ]; do
    if [ -n "$STACK_PID" ] && ! kill -0 "$STACK_PID" 2>/dev/null; then
      echo "错误: 启动进程已退出" >&2
      tail -40 "$LAUNCH_LOG" >&2 || true
      return 1
    fi
    if rostopic list 2>/dev/null | grep -qx "$topic"; then
      echo "  OK $topic"
      return 0
    fi
    sleep 1
    i=$((i + 1))
  done
  return 1
}

if topic_in_list /livox/lidar; then
  wait_topic /livox/lidar 60 || { echo "错误: 60s 内没有 /livox/lidar" >&2; exit 1; }
fi
if topic_in_list /livox/imu; then
  wait_topic /livox/imu 30 || echo "警告: 30s 内没有 /livox/imu，继续录制" >&2
fi
if topic_in_list /imu/data; then
  wait_topic /imu/data 30 || echo "警告: 30s 内没有 /imu/data，继续录制" >&2
fi
if topic_in_list /camera/color/image_raw; then
  wait_topic /camera/color/image_raw 30 || echo "警告: 30s 内没有 /camera/color/image_raw，继续录制" >&2
fi

ROSBAG_ARGS=(record -O "$BAG_PATH" --min-space="$MIN_SPACE")
[ "$LZ4" = 1 ] && ROSBAG_ARGS+=(--lz4)
[ "$DURATION" -gt 0 ] && ROSBAG_ARGS+=(--duration="$DURATION")
ROSBAG_ARGS+=("${TOPICS[@]}")

echo "=== 录制中（Ctrl+C 停止）==="
setsid rosbag "${ROSBAG_ARGS[@]}" > "$RECORD_LOG" 2>&1 &
BAG_PID=$!

CLEANED=0
META_DONE=0
finalize_meta() {
  [ "$META_DONE" = 1 ] && return
  META_DONE=1
  [ -f "$BAG_PATH" ] || return
  local delta="" timesync_val="$TIMESYNC" launch_log_val="${LAUNCH_LOG:-n/a}"
  if [ "$LAUNCH" = 0 ]; then
    timesync_val="n/a"
    launch_log_val="n/a"
  fi
  if [ -n "${LAUNCH_LOG:-}" ] && [ -f "$LAUNCH_LOG" ]; then
    delta="$(grep -oE 'img_time_offset = [-0-9.]+' "$LAUNCH_LOG" | tail -1 | awk '{print $3}' || true)"
  fi
  if [ -z "$delta" ] && [ -f "$WS/src/fastlivo_bringup/config/robots/$ROBOT.yaml" ]; then
    delta="$(python3 -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1])) or {}; print((d.get("time_offset") or {}).get("img_time_offset",""))' "$WS/src/fastlivo_bringup/config/robots/$ROBOT.yaml" 2>/dev/null || true)"
  fi
  [ -n "$delta" ] || delta="unknown"
  local git_commit
  git_commit="$(git -C "$WS" rev-parse --short HEAD 2>/dev/null || echo unknown)"
  {
    echo "# FAST-LIVO2 bag metadata"
    echo "date=$(date -Is)"
    echo "host=$(hostname)"
    echo "ros_distro=${ROS_DISTRO:-unknown}"
    echo "git_commit=$git_commit"
    echo "robot=$ROBOT"
    echo "launch=$LAUNCH"
    echo "timesync=$timesync_val"
    echo "duration=$DURATION"
    echo "img_time_offset=$delta"
    echo "topics=${TOPICS[*]}"
    echo "bag=$BAG_PATH"
    echo "launch_log=$launch_log_val"
    echo "record_log=$RECORD_LOG"
    echo
    echo "## rosbag info"
    rosbag info "$BAG_PATH" 2>&1
  } > "$META_PATH"
}

cleanup() {
  [ "$CLEANED" = 1 ] && return
  CLEANED=1
  # 收尾期间忽略重复 Ctrl+C，避免 bag 还在写就被打断
  trap '' INT TERM
  trap - EXIT
  echo
  echo "=== 停止 ==="
  if [ -n "${BAG_PID:-}" ] && kill -0 "$BAG_PID" 2>/dev/null; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    for _ in $(seq 1 10); do
      kill -0 "$BAG_PID" 2>/dev/null || break
      sleep 1
    done
    if kill -0 "$BAG_PID" 2>/dev/null; then
      echo "警告: rosbag 10s 内未退出，发送 SIGTERM" >&2
      kill -TERM "$BAG_PID" 2>/dev/null || true
    fi
    wait "$BAG_PID" 2>/dev/null || true
  fi
  if [ -n "${STACK_PID:-}" ] && kill -0 "$STACK_PID" 2>/dev/null; then
    # setsid 后 STACK_PID 也是进程组号；对整组发 SIGINT，确保 roslaunch/节点一起退出
    if kill -0 -- -"$STACK_PID" 2>/dev/null; then
      kill -INT -- -"$STACK_PID" 2>/dev/null || true
    else
      kill -INT "$STACK_PID" 2>/dev/null || true
    fi
    for _ in $(seq 1 15); do
      kill -0 "$STACK_PID" 2>/dev/null || break
      sleep 1
    done
    if kill -0 -- -"$STACK_PID" 2>/dev/null; then
      kill -TERM -- -"$STACK_PID" 2>/dev/null || true
    else
      kill -TERM "$STACK_PID" 2>/dev/null || true
    fi
    wait "$STACK_PID" 2>/dev/null || true
  fi
  finalize_meta
  echo "bag : $BAG_PATH"
  [ -f "$META_PATH" ] && echo "meta: $META_PATH"
  [ -f "$RECORD_LOG" ] && echo "log : $RECORD_LOG"
}
trap cleanup INT TERM EXIT

if [ "$DURATION" -gt 0 ]; then
  echo "录制时长: ${DURATION}s"
else
  echo "录制时长: 直到 Ctrl+C"
fi

wait "$BAG_PID" 2>/dev/null || true
cleanup
