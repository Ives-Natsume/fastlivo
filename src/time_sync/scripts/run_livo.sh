#!/usr/bin/env bash
# 一键启动: 同步板 LOCAL 时基 -> 测 Δ -> FAST-LIVO2 (MID-360 / MID-360S + D455)
#
# 用法:
#   ./scripts/set_robot.sh lattepanda_a   # 先指定机器人（唯一方式）
#   ./run_livo.sh                 # 带 rviz，读 .fastlivo_robot
#   ./run_livo.sh rviz:=false     # 无 rviz
#   ./run_livo.sh img_en:=0       # 纯 LiDAR 模式
#   IMG_TIME_OFFSET=-0.879 ./run_livo.sh   # 手动覆盖图像-雷达时间偏移
#   IMU_TIME_OFFSET=0.866 ./run_livo.sh    # 手动覆盖 Xsens-雷达时间偏移
#
# 如果 sensors.imu=xsens_mti630，会自动 source xsens_ws、启动 Xsens 驱动，
# 并默认用 imu_time_offset = -Δ（可用 IMU_TIME_OFFSET 覆盖）。
# Ctrl+C 退出时会自动停止同步板的相机/雷达输出。
set -u

for a in "$@"; do
  case "$a" in
    robot:=*) echo "错误: robot:= 已移除；机器人配置由 .fastlivo_robot 决定，请先运行 ./scripts/set_robot.sh <robot>" >&2; exit 2 ;;
  esac
done

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SRC_DIR/../../.." && pwd)"
BOARD="$SRC_DIR/time_sync_board.py"
# 机器人配置的唯一来源：$WS/.fastlivo_robot（由 scripts/set_robot.sh 写入）
# shellcheck source=../../fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"
ROBOT="$(fastlivo_robot)" || exit 1
# RealSense 命名空间；与 bringup.launch 的 camera_ns 对应
CAM_NS="${CAM_NS:-camera}"
# 1 = 跳过启动前自检（只建议回放 bag 时用）
SKIP_PREFLIGHT="${SKIP_PREFLIGHT:-0}"
# 手动覆盖 img_time_offset（MID360S 帧时间戳延迟与 MID360 不同时可用）
IMG_TIME_OFFSET="${IMG_TIME_OFFSET:-}"
# 手动覆盖 Xsens -> 同步板时基的偏移；留空则用 -Δ 初值
IMU_TIME_OFFSET="${IMU_TIME_OFFSET:-}"

if [ ! -f "$WS/devel/setup.bash" ]; then
  echo "找不到 $WS/devel/setup.bash, 请先 catkin_make" >&2
  exit 1
fi

# ROS 的 setup.bash 在 set -u 下会因未定义 ROS_DISTRO 等变量报错；
# source 期间临时关闭 -u，source 完再恢复。
set +u
source /opt/ros/noetic/setup.bash
# livox_ros_driver2 复用兄弟工作区里已编译好的那份（本工作区不再重复编译）
LIVOX_SETUP=""
for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    LIVOX_SETUP="$cand/devel/setup.bash"
    break
  fi
done
if [ -n "$LIVOX_SETUP" ]; then
  source "$LIVOX_SETUP" --extend
else
  echo "警告: 未找到 livox_ws/fastlio_ws 的 devel/setup.bash（livox_ros_driver2 需要它）" >&2
fi
# Xsens 驱动在兄弟工作区；当前板端是「包内 devel」结构，优先找标准 devel。
XSENS_SETUP=""
for cand in "${XSENS_WS:-}" "$HOME/catkin_ws/xsens_ws" \
            "$HOME/catkin_ws/xsens_ws/src/Xsens_MTi_ROS_Driver_and_Ntrip_Client" \
            "$HOME/catkin_ws/Xsens_MTi_ROS_Driver_and_Ntrip_Client"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    XSENS_SETUP="$cand/devel/setup.bash"
    break
  fi
done
if [ -n "$XSENS_SETUP" ]; then
  source "$XSENS_SETUP" --extend
fi
source "$WS/devel/setup.bash" --extend
set -u

# RViz 需要可用的 DISPLAY；SSH 会话没有 -X 时自动复用本机图形会话
# shellcheck disable=SC1091
source "$WS/scripts/ensure_display.sh"
HAS_DISPLAY=0
if ensure_display; then
  HAS_DISPLAY=1
  echo "显示环境: DISPLAY=$DISPLAY"
else
  echo "警告: 未检测到可用 DISPLAY，自动关闭 rviz" >&2
  echo "      远程显示请用 ssh -X；只看算法可忽略本提示" >&2
fi

if ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  echo "找不到 livox_ros_driver2，请先 source ~/catkin_ws/livox_ws/devel/setup.bash" >&2
  exit 1
fi

# 启动前自检：网口 / 雷达驱动配置一致性 / 同步板 / 相机
if [ "$SKIP_PREFLIGHT" != 1 ]; then
  if ! rosrun fastlivo_bringup preflight.sh --require-board; then
    echo "preflight 未通过，已中止（先修好上面的 [FAIL]；确认硬件后可用 SKIP_PREFLIGHT=1 跳过）" >&2
    exit 1
  fi
fi

# 从 .fastlivo_robot 指向的 robots/<ROBOT>.yaml 读出传感器配置和帧延迟补偿
ROBOT_CFG="$(fastlivo_robot_yaml)" || exit 1
SENSOR_LIDAR="$(fastlivo_sensor_of lidar)"
SENSOR_CAM="$(fastlivo_sensor_of camera)"
SENSOR_IMU="$(fastlivo_sensor_of imu)"
SENSOR_LIDAR="${SENSOR_LIDAR:-mid360}"
SENSOR_CAM="${SENSOR_CAM:-d455_rgb_1280x800}"
IMU_ARGS=()
if [ "$SENSOR_IMU" = "xsens_mti630" ] || [ "$SENSOR_IMU" = "xsens" ]; then
  IMU_ARGS+=("start_imu_driver:=true")
  if ! rospack find xsens_mti_driver >/dev/null 2>&1; then
    echo "错误: sensors.imu=$SENSOR_IMU，但找不到 xsens_mti_driver；请先 source xsens_ws 的 devel/setup.bash" >&2
    exit 1
  fi
fi
LIDAR_FRAME_DELAY="$(python3 -c '
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
print((d.get("time_offset") or {}).get("lidar_frame_delay", 0.0))
' "$ROBOT_CFG" 2>/dev/null || echo 0.0)"

echo "=== [1/3] 同步板: LOCAL 时基 + MID-360/MID-360S PPS/RMC + CAM1 30Hz ==="
python3 "$BOARD" start || { echo "同步板配置失败" >&2; exit 1; }

# Xsens 的 PPS 来自同步板 LINK；time_sync_board.py start 会先 stop_all（LINKARM 0），
# 所以这里要在 start 之后重新 arm LINK，否则 /status 的 syncin_marker 永远为 false。
if [ "$SENSOR_IMU" = "xsens_mti630" ] || [ "$SENSOR_IMU" = "xsens" ]; then
  echo "--- 启动 Xsens LINK 1Hz PPS"
  python3 "$BOARD" raw "LINKARM 1" || {
    echo "错误: LINKARM 1 失败，Xsens PPS 不会工作" >&2
    python3 "$BOARD" stop
    exit 1
  }
fi

echo
echo "=== [2/3] 测量 板子-本机 偏差 Δ ==="
DELTA="$(python3 "$BOARD" measure --seconds 5 --json | tail -n1 | python3 -c \
  'import sys,json; print("%.4f" % json.load(sys.stdin)["delta"])')" || {
    echo "Δ 测量失败" >&2; python3 "$BOARD" stop; exit 1; }
DELTA_RAW="$DELTA"
if [ -n "$IMG_TIME_OFFSET" ]; then
  echo "img_time_offset = $IMG_TIME_OFFSET (manual override; measured Δ=$DELTA_RAW)"
  DELTA="$IMG_TIME_OFFSET"
else
  case "$LIDAR_FRAME_DELAY" in
    ''|0|0.0|0.00)
      echo "img_time_offset = $DELTA_RAW (板子时间 - 本机时间)"
      ;;
    *)
      DELTA="$(python3 -c 'import sys; print("%.4f" % (float(sys.argv[1]) - float(sys.argv[2])))' "$DELTA_RAW" "$LIDAR_FRAME_DELAY")"
      echo "img_time_offset = $DELTA (measured Δ=$DELTA_RAW - lidar_frame_delay=$LIDAR_FRAME_DELAY)"
      ;;
  esac
fi

# Xsens -> 同步板时基：代码里是 stamp - imu_time_offset，所以默认填 -Δ。
# 注意 Xsens USB 传输延迟会让实测两路 IMU 时间戳差比 -Δ 小 10~50ms；
# 要精确时先跑 tools/measure_imu_offset.py，再用 IMU_TIME_OFFSET=... 覆盖。
if [ "$SENSOR_IMU" = "xsens_mti630" ] || [ "$SENSOR_IMU" = "xsens" ]; then
  if [ -n "$IMU_TIME_OFFSET" ]; then
    echo "imu_time_offset = $IMU_TIME_OFFSET (manual override; measured Δ=$DELTA_RAW)"
  else
    IMU_TIME_OFFSET="$(python3 -c 'import sys; print("%.4f" % (-float(sys.argv[1])))' "$DELTA_RAW")"
    echo "imu_time_offset = $IMU_TIME_OFFSET (= -measured Δ; 可用 IMU_TIME_OFFSET 精调)"
  fi
else
  IMU_TIME_OFFSET=""
fi

echo
echo "=== [3/3] 启动 FAST-LIVO2 (robot=$ROBOT, lidar=$SENSOR_LIDAR, cam=$SENSOR_CAM, imu=${SENSOR_IMU:-livox}) ==="
# 时间戳策略（global_time_enabled=false）由 D455 公用 launch 在节点启动前设置，
# 不再用 dynparam 后置（后置存在“头几帧时间域不对 → 整场丢图”的竞争）。
# 没有 DISPLAY 且用户没有显式指定 rviz:= 时，自动关闭 RViz
RVIZ_ARGS=()
if [ "$HAS_DISPLAY" = 0 ]; then
  has_rviz_arg=0
  for a in "$@"; do
    case "$a" in rviz:=*) has_rviz_arg=1 ;; esac
  done
  if [ "$has_rviz_arg" = 0 ]; then
    RVIZ_ARGS+=("rviz:=false")
  fi
fi

fastlivo_roslaunch "$ROBOT" "$SENSOR_LIDAR" fastlivo_bringup bringup.launch robot:="$ROBOT" \
  sensor_lidar:="$SENSOR_LIDAR" sensor_cam:="$SENSOR_CAM" \
  sensor_imu:="${SENSOR_IMU:-livox}" \
  img_time_offset:="$DELTA" imu_time_offset:="$IMU_TIME_OFFSET" camera_ns:="$CAM_NS" \
  "${IMU_ARGS[@]+"${IMU_ARGS[@]}"}" \
  "${RVIZ_ARGS[@]+"${RVIZ_ARGS[@]}"}" "$@" &
LPID=$!

CLEANED=0
cleanup() {
  [ "$CLEANED" = 1 ] && return
  CLEANED=1
  echo
  echo "=== 停止 ==="
  kill -INT "$LPID" 2>/dev/null
  wait "$LPID" 2>/dev/null
  python3 "$BOARD" stop
}
trap cleanup INT TERM EXIT

wait "$LPID"
