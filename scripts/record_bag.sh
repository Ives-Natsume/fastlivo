#!/usr/bin/env bash
# ============================================================================
# 无 RViz 录包：启动 FAST-LIVO2 并录制 rosbag
#
# 机器人配置：由 $WS/.fastlivo_robot 决定（先运行 ./scripts/set_robot.sh <robot>）
#
# 默认：
#   - 用 run_livo.sh 启动（带 TimeSyncV2 同步板 + 实测 Δ），rviz 固定关闭
#   - --profile fastlivo：录原始传感器及关键算法输出到 ~/bags/fast_livo/
#   - --profile vision：录 RGB、深度、相机信息/元数据、IMU、状态与静态 TF，不录点云
#   - Ctrl+C 同时停止录包和算法；已生成的 bag 会正常收尾
#
# 用法:
#   ./scripts/record_bag.sh                         # 启动 + 录到 Ctrl+C
#   ./scripts/record_bag.sh --duration 120          # 只录 2 分钟
#   ./scripts/record_bag.sh --profile vision --duration 60
#   ./scripts/record_bag.sh --buffsize 1536         # rosbag 缓冲 MiB，默认 1024
#   ./scripts/record_bag.sh --no-launch             # 系统已在跑，只录包
#   ./scripts/record_bag.sh --no-timesync           # 不启动同步板，用 launch.sh
#   ./scripts/record_bag.sh --raw-only              # 只录原始传感器
#   ./scripts/record_bag.sh --bag-dir ~/bags --name test1
#   ./scripts/record_bag.sh --topics "/livox/lidar /livox/imu /camera/color/image_raw"
#   ./scripts/record_bag.sh --skip-preflight        # 跳过启动前自检
#   ./scripts/record_bag.sh --lz4                   # LZ4 压缩（CPU 换体积）
#   ./scripts/record_bag.sh --depth                 # fastlivo 附加原始深度；默认 848×480@30
#   ./scripts/record_bag.sh --depth --depth-width 640 --depth-height 480 --depth-fps 30
#   ./scripts/record_bag.sh --align-depth           # 额外录对齐到 RGB 的深度
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DURATION=0
BAG_DIR="${BAG_DIR:-$HOME/bags/fast_livo}"
BAG_NAME=""
MIN_SPACE="2G"
BUFFSIZE=1024
PROFILE=fastlivo
LZ4=0
LAUNCH=1
TIMESYNC=1
SKIP_PREFLIGHT=0
RAW_ONLY=0
DEPTH=0
DEPTH_WIDTH=848
DEPTH_HEIGHT=480
DEPTH_FPS=30
ALIGN_DEPTH=0
TOPICS_OVERRIDE=""
PASS_ARGS=()

usage() { awk 'NR==1{next} /^#/{print; next} {exit}' "$0"; }
die() { echo "错误: $*" >&2; exit 1; }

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
    --buffsize=*)     BUFFSIZE="${1#*=}" ;;
    --buffsize)       shift; BUFFSIZE="${1:-}" ;;
    --profile=*)      PROFILE="${1#*=}" ;;
    --profile)        shift; PROFILE="${1:-}" ;;
    --topics=*)       TOPICS_OVERRIDE="${1#*=}" ;;
    --topics)         shift; TOPICS_OVERRIDE="${1:-}" ;;
    --lz4)            LZ4=1 ;;
    --raw-only)       RAW_ONLY=1 ;;
    --no-launch)      LAUNCH=0 ;;
    --no-timesync)    TIMESYNC=0 ;;
    --skip-preflight) SKIP_PREFLIGHT=1 ;;
    --depth)          DEPTH=1 ;;
    --align-depth)    DEPTH=1; ALIGN_DEPTH=1 ;;
    --depth-width=*)  DEPTH_WIDTH="${1#*=}" ;;
    --depth-width)    shift; DEPTH_WIDTH="${1:-}" ;;
    --depth-height=*) DEPTH_HEIGHT="${1#*=}" ;;
    --depth-height)   shift; DEPTH_HEIGHT="${1:-}" ;;
    --depth-fps=*)    DEPTH_FPS="${1#*=}" ;;
    --depth-fps)      shift; DEPTH_FPS="${1:-}" ;;
    rviz:=*)          echo "提示: 录包脚本固定 rviz:=false，忽略 $1" >&2 ;;
    -h|--help)        usage; exit 0 ;;
    *)                PASS_ARGS+=("$1") ;;
  esac
  shift
done

case "$DURATION" in
  ''|*[!0-9]*) die "--duration 需要非负整数秒，当前为 '$DURATION'" ;;
esac
case "$PROFILE" in
  fastlivo) ;;
  vision)
    [ -z "$TOPICS_OVERRIDE" ] || die "--profile vision 不与 --topics 一起使用"
    DEPTH=1 ;;
  *) die "--profile 仅支持 fastlivo 或 vision" ;;
esac
[ -n "$BAG_DIR" ] || die "--bag-dir 不能为空"
for value in "$BUFFSIZE" "$DEPTH_WIDTH" "$DEPTH_HEIGHT" "$DEPTH_FPS"; do
  [[ "$value" =~ ^[1-9][0-9]*$ ]] || die "缓冲和深度参数必须为正整数，当前为 '$value'"
done
# Noetic 的 recorder 用有符号 int 乘 1048576；2048 MiB 起溢出。
[[ ${#BUFFSIZE} -le 4 ]] && [ "$BUFFSIZE" -le 2047 ] || die "--buffsize 最大为 2047 MiB"

# 机器人配置的唯一来源：$WS/.fastlivo_robot（由 scripts/set_robot.sh 写入）
# shellcheck source=../src/fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"
ROBOT="$(fastlivo_robot)" || exit 1
SENSOR_IMU="$(fastlivo_sensor_of imu)"

CAMERA_NS=camera
if [ "$TIMESYNC" = 1 ]; then CAMERA_NS="${CAM_NS:-camera}"; fi
for arg in "${PASS_ARGS[@]}"; do
  case "$arg" in camera_ns:=*) CAMERA_NS="${arg#*:=}" ;; esac
done
CAMERA_NS="${CAMERA_NS#/}"
CAMERA_NS="${CAMERA_NS%/}"
CAMERA="/${CAMERA_NS:?camera_ns 不能为空}"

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

for b in rosbag rosrun rosparam roslaunch; do
  command -v "$b" >/dev/null 2>&1 || { echo "错误: 找不到 $b，请先安装/编译 ROS 工作区" >&2; exit 1; }
done

CAMERA_TOPICS=(
  "$CAMERA/color/image_raw"
  "$CAMERA/color/camera_info"
  "$CAMERA/color/metadata"
)
IMU_TOPICS=(
  /livox/imu
)
case "$SENSOR_IMU" in
  xsens|xsens_mti630) IMU_TOPICS+=(/imu/data /status) ;;
esac
OPTIONAL_TOPICS=(
  /LIVO2/imu_propagate
  "$CAMERA/color/metadata"
  "$CAMERA/depth/metadata"
)

if [ -n "$TOPICS_OVERRIDE" ]; then
  read -r -a TOPICS <<< "$TOPICS_OVERRIDE"
elif [ "$PROFILE" = vision ]; then
  TOPICS=("${CAMERA_TOPICS[@]}" "${IMU_TOPICS[@]}" /tf_static)
else
  TOPICS=(/livox/lidar "${IMU_TOPICS[@]}" "${CAMERA_TOPICS[@]}" /tf /tf_static)
  if [ "$RAW_ONLY" = 0 ]; then TOPICS+=(/aft_mapped_to_init /cloud_registered /LIVO2/imu_propagate); fi
fi
[ "${#TOPICS[@]}" -gt 0 ] || die "话题列表为空"

has_topic() {
  local target="$1" topic
  shift
  for topic in "$@"; do [ "$topic" != "$target" ] || return 0; done
  return 1
}

if [ "$DEPTH" = 1 ]; then
  depth_topics=("$CAMERA/depth/image_rect_raw" "$CAMERA/depth/camera_info" "$CAMERA/depth/metadata")
  if [ "$ALIGN_DEPTH" = 1 ]; then
    depth_topics+=("$CAMERA/aligned_depth_to_color/image_raw" "$CAMERA/aligned_depth_to_color/camera_info")
  fi
  for topic in "${depth_topics[@]}"; do has_topic "$topic" "${TOPICS[@]}" || TOPICS+=("$topic"); done
  PASS_ARGS+=("enable_depth:=true" "depth_width:=$DEPTH_WIDTH" "depth_height:=$DEPTH_HEIGHT" "depth_fps:=$DEPTH_FPS")
  if [ "$ALIGN_DEPTH" = 1 ]; then PASS_ARGS+=(align_depth:=true); else PASS_ARGS+=(align_depth:=false); fi
fi

mkdir -p "$BAG_DIR"
if [ -z "$BAG_NAME" ]; then
  prefix=fast_livo
  if [ "$PROFILE" = vision ]; then prefix=vision; fi
  BAG_NAME="${prefix}_${ROBOT}_$(date +%Y%m%d_%H%M%S)"
fi
BAG_NAME="${BAG_NAME%.bag}.bag"
BAG_PATH="$BAG_DIR/$BAG_NAME"
META_PATH="$BAG_PATH.meta.txt"
PARAMS_PATH="$BAG_PATH.rosparams.yaml"
LAUNCH_LOG="$BAG_DIR/${BAG_NAME%.bag}.launch.log"
RECORD_LOG="$BAG_DIR/${BAG_NAME%.bag}.record.log"
free_kb="$(df -Pk "$BAG_DIR" | awk 'NR==2{print $4}')"
echo "=== 录包 ==="
echo "bag    : $BAG_PATH"
echo "profile: $PROFILE（缓冲 ${BUFFSIZE} MiB）"
echo "topics : ${TOPICS[*]}"
echo "磁盘剩余: $((free_kb / 1024 / 1024)) GiB（最低保留 $MIN_SPACE）"
if [ "$LAUNCH" = 1 ] && [ "$DEPTH" = 1 ]; then
  echo "深度   : 请求 ${DEPTH_WIDTH}×${DEPTH_HEIGHT}@${DEPTH_FPS}，对齐=$ALIGN_DEPTH"
fi

STACK_PID="" BAG_PID="" PROBE_PID=""
RECORDER_RC=not_started
CAPTURE_IMG_OFFSET="" CAPTURE_IMU_OFFSET=""
REQUIRED_TOPICS=()
for topic in "${TOPICS[@]}"; do
  if ! has_topic "$topic" "${OPTIONAL_TOPICS[@]}"; then REQUIRED_TOPICS+=("$topic"); fi
done

wait_for_exit() {
  local target="$1" end=$((SECONDS + $2))
  while kill -0 -- "$target" 2>/dev/null; do
    [ "$SECONDS" -lt "$end" ] || return 1
    sleep 1
  done
}

stop_job() {
  local pid="$1" signal="$2" target="$3" grace="$4"
  kill "-$signal" -- "$target" 2>/dev/null || true
  if ! wait_for_exit "-$pid" "$grace"; then
    kill -TERM -- "-$pid" 2>/dev/null || true
    if ! wait_for_exit "-$pid" 5; then
      echo "警告: 进程组 $pid 未正常退出，强制停止" >&2
      kill -KILL -- "-$pid" 2>/dev/null || true
    fi
  fi
  wait "$pid" 2>/dev/null
}

stop_launch_stack() {
  if [ "$TIMESYNC" = 1 ]; then
    # run_livo.sh 收到 TERM 后先关闭 ROS，再停同步板。
    stop_job "$STACK_PID" TERM "$STACK_PID" 20
    # 在 roslaunch 启动前退出时，run_livo.sh 可能还没有装好自己的 trap。
    if grep -Fq '[1/3] 同步板:' "$LAUNCH_LOG" && ! grep -Fq '相机 enabled=' "$LAUNCH_LOG"; then
      timeout 12 python3 "$WS/src/time_sync/scripts/time_sync_board.py" stop >>"$LAUNCH_LOG" 2>&1
    fi
  else
    stop_job "$STACK_PID" TERM "-$STACK_PID" 20
  fi
}

finalize() {
  local result="$1" status=ok info="" summary="" actual=unknown missing="" messages=0 overflows=0 write_errors=0
  if [ -f "$RECORD_LOG" ]; then
    overflows="$(grep -ic 'record buffer exceeded' "$RECORD_LOG")"
    write_errors="$(grep -ic 'Error writing:' "$RECORD_LOG")"
  fi
  if [ -f "$BAG_PATH" ] && info="$(timeout 60 rosbag info --yaml "$BAG_PATH" 2>&1)"; then
    summary="$(printf '%s\n' "$info" | python3 -c '
import sys
import yaml
info = yaml.safe_load(sys.stdin)
counts = {row["topic"]: row["messages"] for row in info["topics"]}
print(info["duration"])
print(info["messages"])
print(" ".join(topic for topic in sys.argv[1:] if not counts.get("/" + topic.lstrip("/"))))
' "${REQUIRED_TOPICS[@]}")"
    if [ -n "$summary" ]; then
      { read -r actual; read -r messages; read -r missing; } <<< "$summary"
    fi
  fi
  if [ "$RECORDER_RC" != 0 ] || [ "$messages" -eq 0 ] || [ "$overflows" -gt 0 ] ||
     [ "$write_errors" -gt 0 ] || [ -n "$missing" ]; then
    status=incomplete
  elif [ "$result" -eq 0 ] && [ "$DURATION" -gt 0 ] &&
       ! awk -v actual="$actual" -v requested="$DURATION" 'BEGIN {exit !(actual >= requested - 2)}'; then
    status=incomplete
    echo "警告: bag 时长 ${actual}s 短于请求的 ${DURATION}s" >&2
  elif [ "$result" -ge 128 ]; then
    status=interrupted
  elif [ "$result" -ne 0 ]; then
    status=incomplete
  fi
  if [ "$status" = incomplete ] && [ "$result" -eq 0 ]; then result=1; fi

  local timesync_val="$TIMESYNC" launch_log_val="$LAUNCH_LOG"
  if [ "$LAUNCH" = 0 ]; then timesync_val=n/a; launch_log_val=n/a; fi
  {
    echo "# FAST-LIVO2 bag metadata"
    echo "date=$(date '+%Y-%m-%dT%H:%M:%S%z')"
    echo "host=$(hostname)"
    echo "ros_distro=${ROS_DISTRO:-unknown}"
    echo "git_commit=$GIT_COMMIT"
    echo "git_dirty=$GIT_DIRTY"
    echo "robot=$ROBOT"
    echo "profile=$PROFILE"
    echo "launch=$LAUNCH"
    echo "timesync=$timesync_val"
    echo "duration=$DURATION"
    echo "actual_duration=$actual"
    echo "img_time_offset=${CAPTURE_IMG_OFFSET:-unknown}"
    echo "imu_time_offset=${CAPTURE_IMU_OFFSET:-unknown}"
    echo "depth=$DEPTH"
    echo "depth_width=$DEPTH_WIDTH"
    echo "depth_height=$DEPTH_HEIGHT"
    echo "depth_fps=$DEPTH_FPS"
    echo "align_depth=$ALIGN_DEPTH"
    echo "buffsize_mib=$BUFFSIZE"
    echo "record_status=$status"
    echo "rosbag_exit_code=$RECORDER_RC"
    echo "buffer_overflow_warnings=$overflows"
    echo "write_errors=$write_errors"
    echo "missing_topics=$missing"
    echo "topics=${TOPICS[*]}"
    echo "bag=$BAG_PATH"
    echo "launch_log=$launch_log_val"
    echo "record_log=$RECORD_LOG"
    if [ -f "$PARAMS_PATH" ]; then echo "rosparams=$PARAMS_PATH"; fi
    echo
    echo "## rosbag info --yaml"
    printf '%s\n' "$info"
  } > "$META_PATH" || { echo "错误: 无法写入 $META_PATH" >&2; return 1; }
  if [ "$status" = incomplete ]; then
    echo "录包不完整: rosbag=$RECORDER_RC，缓冲溢出警告=$overflows，写入错误=$write_errors，缺少话题=${missing:-无/未知}" >&2
  fi
  if [ -f "$BAG_PATH" ]; then echo "bag : $BAG_PATH"; fi
  echo "meta: $META_PATH"
  return "$result"
}

cleanup() {
  local result=$?
  trap - EXIT
  trap '' INT TERM HUP
  set +e
  if [ -n "$PROBE_PID" ]; then kill -TERM "$PROBE_PID" 2>/dev/null; wait "$PROBE_PID" 2>/dev/null; fi
  if [ -n "$BAG_PID" ]; then
    stop_job "$BAG_PID" INT "$BAG_PID" 20
    RECORDER_RC=$?
  fi
  if [ -n "$STACK_PID" ]; then stop_launch_stack; fi
  finalize "$result"
  result=$?
  rmdir -- "$LOCK_DIR"
  exit "$result"
}

GIT_COMMIT="$(git -C "$WS" rev-parse --short HEAD 2>/dev/null || echo unknown)"
GIT_DIRTY=unknown
if git_status="$(GIT_OPTIONAL_LOCKS=0 git -C "$WS" status --porcelain 2>/dev/null)"; then
  if [ -n "$git_status" ]; then GIT_DIRTY=1; else GIT_DIRTY=0; fi
fi
LOCK_DIR="$BAG_PATH.lock"
mkdir -- "$LOCK_DIR" || die "同名录包已占用: $BAG_PATH"
for output in "$BAG_PATH" "$BAG_PATH.active" "$META_PATH" "$PARAMS_PATH" "$LAUNCH_LOG" "$RECORD_LOG"; do
  if [ -e "$output" ]; then
    rmdir -- "$LOCK_DIR"
    die "文件已存在: $output"
  fi
done
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if [ "$LAUNCH" = 1 ]; then
  if [ "$TIMESYNC" = 1 ]; then
    echo "=== 启动 run_livo.sh（有 TimeSyncV2）==="
    setsid env SKIP_PREFLIGHT="$SKIP_PREFLIGHT" \
      "$WS/src/time_sync/scripts/run_livo.sh" rviz:=false "${PASS_ARGS[@]}" >"$LAUNCH_LOG" 2>&1 &
  else
    echo "=== 启动 launch.sh（无 TimeSyncV2）==="
    launch_args=(rviz:=false)
    if [ "$SKIP_PREFLIGHT" = 1 ]; then launch_args+=(--skip-preflight); fi
    setsid "$WS/scripts/launch.sh" "${launch_args[@]}" "${PASS_ARGS[@]}" >"$LAUNCH_LOG" 2>&1 &
  fi
  STACK_PID=$!
  echo "启动日志: $LAUNCH_LOG"
else
  echo "=== 只录包（不启动系统）==="
fi

check_stack() {
  if [ -n "$STACK_PID" ] && ! kill -0 "$STACK_PID" 2>/dev/null; then
    tail -30 "$LAUNCH_LOG" >&2
    die "启动进程已退出"
  fi
}

master_deadline=$((SECONDS + 45))
until timeout 2 rosparam list >/dev/null 2>&1; do
  check_stack
  if [ "$LAUNCH" = 0 ] || [ "$SECONDS" -ge "$master_deadline" ]; then die "ROS master 不可用"; fi
  sleep 1
done

if [ "${#REQUIRED_TOPICS[@]}" -gt 0 ]; then
  # 用 AnyMsg 并行等首帧，避免把图像和点云反序列化为文本。
  timeout -k 2 95 python3 -u - "${REQUIRED_TOPICS[@]}" <<'PY' &
import sys
import threading
import time

import rospy

def timeout_for(topic):
    if topic in ("/aft_mapped_to_init", "/cloud_registered"):
        return 90
    if topic == "/livox/lidar" or topic.endswith(("/image_raw", "/image_rect_raw")):
        return 60
    return 30

rospy.init_node("record_bag_probe", anonymous=True)
topics = dict.fromkeys(sys.argv[1:])
received = {topic: threading.Event() for topic in topics}

def on_message(_msg, topic):
    received[topic].set()

start = time.monotonic()
subscribers = {
    topic: rospy.Subscriber(topic, rospy.AnyMsg, on_message, callback_args=topic,
                            queue_size=1, buff_size=4 * 1024 * 1024)
    for topic in topics
}
while subscribers and not rospy.is_shutdown():
    for topic in tuple(subscribers):
        if received[topic].is_set():
            subscribers.pop(topic).unregister()
            print(f"  OK {topic}（收到数据）")
    expired = [topic for topic in subscribers if time.monotonic() - start >= timeout_for(topic)]
    if expired:
        sys.exit("首帧超时: " + "、".join(f"{topic} ({timeout_for(topic)}s)" for topic in expired))
    time.sleep(0.05)
if subscribers:
    sys.exit("首帧检查时 ROS 已退出")
PY
  PROBE_PID=$!
  if ! wait "$PROBE_PID"; then
    PROBE_PID=""
    check_stack
    die "未收到所有必需话题的数据"
  fi
  PROBE_PID=""
fi

CAPTURE_IMG_OFFSET="$(timeout 3 rosparam get /time_offset/img_time_offset 2>/dev/null || true)"
CAPTURE_IMU_OFFSET="$(timeout 3 rosparam get /time_offset/imu_time_offset 2>/dev/null || true)"
if ! timeout 10 rosparam dump "$PARAMS_PATH"; then
  echo "警告: 未能保存 ROS 参数快照" >&2
fi

# 直接调用 Noetic 录制程序；rosbag Python 包装器不会转发子进程的退出码。
ROSBAG_ARGS=(-O "$BAG_PATH" --buffsize "$BUFFSIZE" --min-space "$MIN_SPACE")
if [ "$LZ4" = 1 ]; then ROSBAG_ARGS+=(--lz4); fi
if [ "$DURATION" -gt 0 ]; then ROSBAG_ARGS+=(--duration "$DURATION"); fi
echo "=== 录制中（Ctrl+C 停止）==="
setsid rosrun rosbag record "${ROSBAG_ARGS[@]}" "${TOPICS[@]}" >"$RECORD_LOG" 2>&1 &
BAG_PID=$!
if [ "$LAUNCH" = 1 ]; then
  while kill -0 "$BAG_PID" 2>/dev/null; do
    check_stack
    sleep 1
  done
fi
RECORDER_RC=0
wait "$BAG_PID" || RECORDER_RC=$?
BAG_PID=""
exit "$RECORDER_RC"
