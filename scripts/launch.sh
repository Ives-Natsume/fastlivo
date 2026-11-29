#!/usr/bin/env bash
# ============================================================================
# 启动 FAST-LIVO2（推荐入口）
#
# 为什么不用裸 roslaunch：
#   roslaunch 读不到 yaml 里的值，sensor_lidar/sensor_cam 只能靠命令行传。
#   本脚本从 robots/<robot>.yaml 读出 sensors.* 再传参，并先跑 preflight，
#   避免“改了 yaml 但没生效”的静默错误。
#
# 用法:
#   ./scripts/launch.sh                          # robot=orin_nx_lab
#   ./scripts/launch.sh robot:=lattepanda_a
#   ./scripts/launch.sh robot:=lattepanda_a rviz:=false img_time_offset:=0.147
#   ./scripts/launch.sh --skip-preflight         # 回放 bag / 无硬件时
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROBOT="${ROBOT:-orin_nx_lab}"
SKIP_PREFLIGHT=0
PASS_ARGS=()

for a in "$@"; do
  case "$a" in
    robot:=*)         ROBOT="${a#robot:=}" ;;
    --skip-preflight) SKIP_PREFLIGHT=1 ;;
    -h|--help)        sed -n '2,17p' "$0"; exit 0 ;;
    *)                PASS_ARGS+=("$a") ;;
  esac
done

ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
source "$ROS_SETUP"
# livox_ros_driver2 可能在兄弟工作区
if [ -f "$HOME/catkin_ws/fastlio_ws/devel/setup.bash" ] && ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  source "$HOME/catkin_ws/fastlio_ws/devel/setup.bash" --extend
fi
source "$WS/devel/setup.bash" --extend

CFG="$WS/src/fastlivo_bringup/config/robots/$ROBOT.yaml"
[ -f "$CFG" ] || { echo "配置不存在: $CFG" >&2; exit 2; }

sensor_of() {  # sensor_of lidar|camera
  python3 -c '
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
print((d.get("sensors") or {}).get(sys.argv[2], ""))
' "$CFG" "$1"
}
SENSOR_LIDAR="$(sensor_of lidar)"
SENSOR_CAM="$(sensor_of camera)"
SENSOR_LIDAR="${SENSOR_LIDAR:-mid360}"
SENSOR_CAM="${SENSOR_CAM:-d455_rgb_640x480}"

if [ "$SKIP_PREFLIGHT" = 0 ]; then
  echo "=== preflight (robot=$ROBOT) ==="
  if ! rosrun fastlivo_bringup preflight.sh "robot:=$ROBOT"; then
    echo >&2
    echo "preflight 未通过，已中止。确认硬件后可加 --skip-preflight 跳过。" >&2
    exit 1
  fi
fi

echo "=== launch: robot=$ROBOT lidar=$SENSOR_LIDAR cam=$SENSOR_CAM ==="
roslaunch fastlivo_bringup bringup.launch \
  "robot:=$ROBOT" "sensor_lidar:=$SENSOR_LIDAR" "sensor_cam:=$SENSOR_CAM" \
  "${PASS_ARGS[@]+"${PASS_ARGS[@]}"}"
