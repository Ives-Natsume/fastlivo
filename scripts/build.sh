#!/usr/bin/env bash
# ============================================================================
# 使用工作区内的 Sophus 编译，避免命中 CMake 缓存或用户包注册表里的旧版本。
#
# 用法:
#   ./scripts/build.sh                 # catkin_make -j$(nproc)
#   ./scripts/build.sh -j4             # 自定义并行度
#   ./scripts/build.sh --pkg fast_livo # 只编译某个包
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"

if [ ! -f "$ROS_SETUP" ]; then
  echo "找不到 $ROS_SETUP" >&2; exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"

SOPHUS="$WS/thirdparty/sophus/install"
if [ ! -f "$SOPHUS/include/sophus/se3.hpp" ]; then
  echo "缺少本地 Sophus：先运行 ./scripts/setup_host.sh" >&2
  exit 1
fi
SOPHUS_CMAKE_DIR="$SOPHUS/share/sophus/cmake"
if [ ! -f "$SOPHUS_CMAKE_DIR/SophusConfig.cmake" ]; then
  echo "缺少本地 Sophus 的 CMake 配置：运行 ./scripts/setup_host.sh --force 重建" >&2
  exit 1
fi
export CMAKE_PREFIX_PATH="$SOPHUS:${CMAKE_PREFIX_PATH:-}"

# livox_ros_driver2 在兄弟工作区，fastlivo_bringup 编译时需要能找到
LIVOX_SETUP=""
for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    LIVOX_SETUP="$cand/devel/setup.bash"
    break
  fi
done
if [ -n "$LIVOX_SETUP" ]; then
  # shellcheck disable=SC1090
  source "$LIVOX_SETUP" --extend
else
  echo "警告: 未找到 livox_ws/fastlio_ws 的 devel/setup.bash（fastlivo_bringup 可能找不到 livox_ros_driver2）" >&2
fi

JOBS="${JOBS:-$(nproc)}"
cd "$WS"
echo "=== catkin_make -j$JOBS (Sophus_DIR=$SOPHUS_CMAKE_DIR) ==="
catkin_make -j"$JOBS" "-DSophus_DIR:PATH=$SOPHUS_CMAKE_DIR" "$@"
