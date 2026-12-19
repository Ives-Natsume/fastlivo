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
#   ./scripts/set_robot.sh lattepanda_a          # 先指定机器人（唯一方式）
#   ./scripts/launch.sh                          # 读 .fastlivo_robot
#   ./scripts/launch.sh rviz:=false img_time_offset:=0.147
#   ./scripts/launch.sh --skip-preflight         # 回放 bag / 无硬件时
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKIP_PREFLIGHT=0
PASS_ARGS=()

for a in "$@"; do
  case "$a" in
    robot:=*)         echo "错误: robot:= 已移除；机器人配置由 .fastlivo_robot 决定，请先运行 ./scripts/set_robot.sh <robot>" >&2; exit 2 ;;
    --skip-preflight) SKIP_PREFLIGHT=1 ;;
    -h|--help)        sed -n '2,15p' "$0"; exit 0 ;;
    *)                PASS_ARGS+=("$a") ;;
  esac
done

# 机器人配置的唯一来源：$WS/.fastlivo_robot（由 scripts/set_robot.sh 写入）
# shellcheck source=../src/fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"
ROBOT="$(fastlivo_robot)" || exit 1

ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
source "$ROS_SETUP"
# livox_ros_driver2 在兄弟工作区（本机 livox_ws；兼容 fastlio_ws）
if ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
    if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
      source "$cand/devel/setup.bash" --extend
      break
    fi
  done
fi
# Xsens 驱动在兄弟工作区；找不到时如果配置要求 Xsens，会在下面报错。
for cand in "${XSENS_WS:-}" "$HOME/catkin_ws/xsens_ws" \
            "$HOME/catkin_ws/xsens_ws/src/Xsens_MTi_ROS_Driver_and_Ntrip_Client" \
            "$HOME/catkin_ws/Xsens_MTi_ROS_Driver_and_Ntrip_Client"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    source "$cand/devel/setup.bash" --extend
    break
  fi
done
source "$WS/devel/setup.bash" --extend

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

CFG="$(fastlivo_robot_yaml)" || exit 1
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

if [ "$SKIP_PREFLIGHT" = 0 ]; then
  echo "=== preflight (robot=$ROBOT) ==="
  if ! rosrun fastlivo_bringup preflight.sh; then
    echo >&2
    echo "preflight 未通过，已中止。确认硬件后可加 --skip-preflight 跳过。" >&2
    exit 1
  fi
fi

# 没有 DISPLAY 且用户没有显式指定 rviz:= 时，自动关闭 RViz
if [ "$HAS_DISPLAY" = 0 ]; then
  has_rviz_arg=0
  for a in "${PASS_ARGS[@]+"${PASS_ARGS[@]}"}"; do
    case "$a" in rviz:=*) has_rviz_arg=1 ;; esac
  done
  if [ "$has_rviz_arg" = 0 ]; then
    PASS_ARGS+=("rviz:=false")
  fi
fi

echo "=== launch: robot=$ROBOT lidar=$SENSOR_LIDAR cam=$SENSOR_CAM imu=${SENSOR_IMU:-livox} ==="
if [ "$SENSOR_IMU" = "xsens_mti630" ] || [ "$SENSOR_IMU" = "xsens" ]; then
  echo "提示: imu_time_offset 默认取 robots/$ROBOT.yaml；手动启动可用 imu_time_offset:=... 覆盖"
fi
fastlivo_roslaunch "$ROBOT" "$SENSOR_LIDAR" fastlivo_bringup bringup.launch \
  "robot:=$ROBOT" "sensor_lidar:=$SENSOR_LIDAR" "sensor_cam:=$SENSOR_CAM" \
  "sensor_imu:=${SENSOR_IMU:-livox}" \
  "${IMU_ARGS[@]+"${IMU_ARGS[@]}"}" \
  "${PASS_ARGS[@]+"${PASS_ARGS[@]}"}"
