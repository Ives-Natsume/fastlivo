#!/usr/bin/env bash
# ============================================================================
# 设置 / 查看当前机器人配置
#
# `.fastlivo_robot` 是指定机器人配置的**唯一方式**：
#   内容一行，对应 src/fastlivo_bringup/config/robots/<name>.yaml
#
# 用法:
#   ./scripts/set_robot.sh lattepanda_a
#   ./scripts/set_robot.sh --show
#   ./scripts/set_robot.sh --list
#   ./scripts/set_robot.sh --clear
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=../src/fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"

ROBOT_DIR="$WS/src/fastlivo_bringup/config/robots"
POINTER="$WS/.fastlivo_robot"

usage() {
  cat <<EOF
用法:
  ./scripts/set_robot.sh <robot>      # 写入 $POINTER
  ./scripts/set_robot.sh --show       # 显示当前配置
  ./scripts/set_robot.sh --list       # 列出可用配置
  ./scripts/set_robot.sh --clear      # 删除指针文件

可用配置见 --list；配置目录: $ROBOT_DIR
EOF
}

case "${1:-}" in
  ''|-h|--help)
    usage
    exit 0
    ;;
  --list)
    fastlivo_list_robots
    exit 0
    ;;
  --show)
    if robot="$(fastlivo_robot)"; then
      yaml="$(fastlivo_robot_yaml)"
      printf 'robot: %s\nyaml : %s\n' "$robot" "$yaml"
      exit 0
    fi
    exit 1
    ;;
  --clear)
    rm -f "$POINTER"
    echo "已删除 $POINTER"
    exit 0
    ;;
  --*)
    usage >&2
    exit 2
    ;;
esac

if [ "$#" -ne 1 ]; then
  usage >&2
  exit 2
fi

case "$1" in
  *:=*)
    echo "错误: 不再接受 robot:=...；请直接写名字，例如 ./scripts/set_robot.sh lattepanda_a" >&2
    exit 2
    ;;
esac

robot="$1"
yaml="$ROBOT_DIR/$robot.yaml"
if [ ! -f "$yaml" ]; then
  {
    echo "错误: 配置不存在: $yaml"
    echo "可用配置:"
    fastlivo_list_robots | sed 's/^/  /'
  } >&2
  exit 1
fi

printf '%s\n' "$robot" > "$POINTER"
echo "已设置 robot=$robot"
echo "  指针: $POINTER"
echo "  配置: $yaml"
