#!/usr/bin/env bash
# 一键启动: 同步板 LOCAL 时基 -> 测 Δ -> FAST-LIVO2 (MID360 + D455)
#
# 用法:
#   ./run_livo.sh                 # 带 rviz (robot=orin_nx_lab)
#   ./run_livo.sh rviz:=false     # 无 rviz
#   ./run_livo.sh img_en:=0       # 纯 LiDAR 模式
#   ROBOT=lattepanda_a ./run_livo.sh   # 换机器人配置
#
# Ctrl+C 退出时会自动停止同步板的相机/雷达输出。
set -u

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SRC_DIR/../../.." && pwd)"
BOARD="$SRC_DIR/time_sync_board.py"
# 机器人配置名（对应 fastlivo_bringup/config/robots/<ROBOT>.yaml）
ROBOT="${ROBOT:-orin_nx_lab}"
# RealSense 命名空间；与 bringup.launch 的 camera_ns 对应
CAM_NS="${CAM_NS:-camera}"
# 1 = 跳过启动前自检（只建议回放 bag 时用）
SKIP_PREFLIGHT="${SKIP_PREFLIGHT:-0}"

if [ ! -f "$WS/devel/setup.bash" ]; then
  echo "找不到 $WS/devel/setup.bash, 请先 catkin_make" >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
# livox_ros_driver2 复用 fastlio_ws 里已编译好的那份（本工作区不再重复编译）
FASTLIO_WS="${FASTLIO_WS:-$HOME/catkin_ws/fastlio_ws}"
if [ -f "$FASTLIO_WS/devel/setup.bash" ]; then
  source "$FASTLIO_WS/devel/setup.bash" --extend
else
  echo "警告: 未找到 $FASTLIO_WS/devel/setup.bash（livox_ros_driver2 需要它）" >&2
fi
source "$WS/devel/setup.bash" --extend

if ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  echo "找不到 livox_ros_driver2，请先 source ~/catkin_ws/fastlio_ws/devel/setup.bash" >&2
  exit 1
fi

# 启动前自检：网口 / MID360_config.json 一致性 / 同步板 / 相机
if [ "$SKIP_PREFLIGHT" != 1 ]; then
  if ! rosrun fastlivo_bringup preflight.sh robot:="$ROBOT" --require-board; then
    echo "preflight 未通过，已中止（先修好上面的 [FAIL]；确认硬件后可用 SKIP_PREFLIGHT=1 跳过）" >&2
    exit 1
  fi
fi

echo "=== [1/3] 同步板: LOCAL 时基 + MID360 PPS/RMC + CAM1 30Hz ==="
python3 "$BOARD" start || { echo "同步板配置失败" >&2; exit 1; }

echo
echo "=== [2/3] 测量 板子-本机 偏差 Δ ==="
DELTA="$(python3 "$BOARD" measure --seconds 5 --json | tail -n1 | python3 -c \
  'import sys,json; print("%.4f" % json.load(sys.stdin)["delta"])')" || {
    echo "Δ 测量失败" >&2; python3 "$BOARD" stop; exit 1; }
echo "img_time_offset = $DELTA (板子时间 - 本机时间)"

# 从 robots/<ROBOT>.yaml 读出该用哪组传感器配置（保持单一真相）
ROBOT_CFG="$WS/src/fastlivo_bringup/config/robots/$ROBOT.yaml"
SENSOR_LIDAR="$(python3 -c 'import sys,yaml;print((yaml.safe_load(open(sys.argv[1])).get("sensors") or {}).get("lidar","mid360"))' "$ROBOT_CFG" 2>/dev/null || echo mid360)"
SENSOR_CAM="$(python3 -c 'import sys,yaml;print((yaml.safe_load(open(sys.argv[1])).get("sensors") or {}).get("camera","d455_rgb_640x480"))' "$ROBOT_CFG" 2>/dev/null || echo d455_rgb_640x480)"

echo
echo "=== [3/3] 启动 FAST-LIVO2 (robot=$ROBOT, lidar=$SENSOR_LIDAR, cam=$SENSOR_CAM) ==="
# 时间戳策略（global_time_enabled=false）由 launch 在节点启动前设置，
# 不再用 dynparam 后置（后置存在“头几帧时间域不对 → 整场丢图”的竞争）。
roslaunch fastlivo_bringup bringup.launch robot:="$ROBOT" \
  sensor_lidar:="$SENSOR_LIDAR" sensor_cam:="$SENSOR_CAM" \
  img_time_offset:="$DELTA" camera_ns:="$CAM_NS" "$@" &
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
