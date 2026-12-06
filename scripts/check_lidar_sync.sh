#!/usr/bin/env bash
# ============================================================================
# 校验 MID-360 是否真正锁定了同步板的 PPS + RMC。
#
# 原理：读雷达内部的 time_sync_type / last_sync_time。只看同步板计数或 ROS
# 时间戳不够——未同步时 livox_ros_driver2 会回退到主机时钟，时间戳看起来仍正常。
#
# 用法:
#   ./scripts/check_lidar_sync.sh
#   LIDAR_CONFIG=/path/MID360_config.json ./scripts/check_lidar_sync.sh
#
# 注意:
#   - 会占用雷达 UDP 端口，运行前必须停止 livox_ros_driver2。
#   - 先让同步板输出：python3 src/time_sync/scripts/time_sync_board.py start --no-camera
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$WS/src/time_sync/tools/lidar_sync_check.cpp"
BIN="${TMPDIR:-/tmp}/lidar_sync_check"
SDK_PREFIX="${LIVOX_SDK_PREFIX:-/usr/local}"

if pgrep -f "/livox_ros_driver2_node( |$)" >/dev/null 2>&1; then
  echo "错误: livox_ros_driver2_node 正在运行，请先停止（UDP 端口会冲突）" >&2
  exit 2
fi

if ! command -v g++ >/dev/null 2>&1; then
  echo "错误: 找不到 g++" >&2
  exit 2
fi
if [ ! -f "$SRC" ]; then
  echo "错误: 找不到 $SRC" >&2
  exit 2
fi
if [ ! -f "$SDK_PREFIX/include/livox_lidar_api.h" ]; then
  echo "错误: 找不到 Livox SDK 头文件：$SDK_PREFIX/include/livox_lidar_api.h" >&2
  echo "      可用 LIVOX_SDK_PREFIX=... 指定 SDK 安装前缀" >&2
  exit 2
fi

CFG="${LIDAR_CONFIG:-}"
if [ -z "$CFG" ]; then
  for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
    [ -n "$cand" ] || continue
    if [ -f "$cand/src/livox_ros_driver2/config/MID360_config.json" ]; then
      CFG="$cand/src/livox_ros_driver2/config/MID360_config.json"
      break
    fi
  done
fi
if [ -z "$CFG" ] && command -v rospack >/dev/null 2>&1; then
  pkg="$(rospack find livox_ros_driver2 2>/dev/null || true)"
  if [ -n "$pkg" ]; then
    CFG="$pkg/config/MID360_config.json"
  fi
fi
if [ -z "$CFG" ] || [ ! -f "$CFG" ]; then
  echo "错误: 找不到 MID360_config.json；用 LIDAR_CONFIG=... 指定" >&2
  exit 2
fi

echo "config: $CFG"
if [ ! -x "$BIN" ] || [ "$SRC" -nt "$BIN" ]; then
  echo "编译:   $BIN"
  g++ -O2 -std=c++11 "$SRC" \
      -I"$SDK_PREFIX/include" -L"$SDK_PREFIX/lib" \
      -llivox_lidar_sdk_shared -lpthread -Wl,-rpath,"$SDK_PREFIX/lib" \
      -o "$BIN"
fi

# 顺带打印同步板雷达计数（板子不存在时跳过）
BOARD="$WS/src/time_sync/scripts/time_sync_board.py"
if [ -f "$BOARD" ] && compgen -G "/dev/ttyACM*" >/dev/null; then
  board_line="$(python3 "$BOARD" raw RADAR 2>/dev/null | tail -n1 || true)"
  [ -n "$board_line" ] && echo "board : $board_line"
fi

exec "$BIN" "$CFG"
