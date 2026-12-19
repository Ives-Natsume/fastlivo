#!/usr/bin/env bash
# ============================================================================
# 机器人配置解析器（被 scripts/*.sh 和 fastlivo_bringup/scripts/preflight.sh source）
#
# **唯一配置来源**：工作区根目录的 `.fastlivo_robot`，内容是一行机器人名，
# 对应 `config/robots/<name>.yaml`。不要读取 ROBOT/FASTLIVO_ROBOT 环境变量，
# 也不要接受用户侧 `robot:=`；改配置统一用 `scripts/set_robot.sh`。
#
# 文件位置：
#   源码树    <ws>/src/fastlivo_bringup/scripts/robot_env.sh
#   devel 安装 <ws>/devel/lib/fastlivo_bringup/robot_env.sh
# 两种情况下 `../../..` 都正好是工作区根目录。
# ============================================================================

fastlivo_ws_root() {
  local here
  here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  (cd "$here/../../.." && pwd)
}

fastlivo_robot_file() {
  printf '%s/.fastlivo_robot\n' "$(fastlivo_ws_root)"
}

fastlivo_list_robots() {
  local dir
  dir="$(fastlivo_ws_root)/src/fastlivo_bringup/config/robots"
  find "$dir" -maxdepth 1 -type f -name '*.yaml' ! -name 'template.yaml' -print \
    2>/dev/null | sed 's#.*/##; s#\.yaml$##' | sort
}

# 输出当前机器人名；未配置/文件为空时返回 1 并打印修复方法。
fastlivo_robot() {
  local file name
  file="$(fastlivo_robot_file)"
  if [ ! -f "$file" ]; then
    {
      echo "错误: 尚未指定机器人配置。"
      echo "  请先运行: $(fastlivo_ws_root)/scripts/set_robot.sh <robot>"
      echo "  可用配置:"
      fastlivo_list_robots | sed 's/^/    /'
    } >&2
    return 1
  fi
  name="$(tr -d '[:space:]' < "$file")"
  if [ -z "$name" ]; then
    echo "错误: $file 为空；请重新运行 $(fastlivo_ws_root)/scripts/set_robot.sh <robot>" >&2
    return 1
  fi
  printf '%s\n' "$name"
}

# 输出并校验当前机器人 yaml 的绝对路径。
fastlivo_robot_yaml() {
  local name yaml
  name="$(fastlivo_robot)" || return 1
  yaml="$(fastlivo_ws_root)/src/fastlivo_bringup/config/robots/$name.yaml"
  if [ ! -f "$yaml" ]; then
    {
      echo "错误: 指针文件指向的配置不存在: $yaml"
      echo "  可用配置:"
      fastlivo_list_robots | sed 's/^/    /'
    } >&2
    return 1
  fi
  printf '%s\n' "$yaml"
}

# 读取 robots/<name>.yaml 的 sensors.lidar / sensors.camera
fastlivo_sensor_of() {
  local yaml
  yaml="$(fastlivo_robot_yaml)" || return 1
  python3 -c '
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
print((d.get("sensors") or {}).get(sys.argv[2], ""))
' "$yaml" "$1"
}

# 两个实车入口共用板端 Livox 模式管理；回放和其他机器人走原入口。
fastlivo_roslaunch() {
  local robot="$1" lidar="$2" start_lidar_driver=true arg
  local wrapper="$HOME/mid360-control/with-mid360"
  local auto_idle="${MID360_AUTO_IDLE:-auto}"
  shift 2
  for arg in "$@"; do
    case "$arg" in
      sensor_lidar:=*) lidar="${arg#*:=}" ;;
      start_lidar_driver:=*) start_lidar_driver="${arg#*:=}" ;;
      --nodes|--files|--dump-params|--args|--args=*|--find-node|--find-node=*|--ros-args)
        exec roslaunch "$@"
        ;;
    esac
  done
  if [ "$robot" = lattepanda_a ] && [ "$auto_idle" != 0 ]; then
    case "$lidar:${start_lidar_driver,,}" in
      mid360:true|mid360:1|mid360s:true|mid360s:1|mid360l:true|mid360l:1)
        if [ -x "$wrapper" ]; then
          exec "$wrapper" -- roslaunch "$@"
        fi
        if [ "$auto_idle" = 1 ]; then
          echo "错误: MID360_AUTO_IDLE=1，但找不到可执行的 $wrapper。" >&2
          return 1
        fi
        ;;
    esac
  fi
  exec roslaunch "$@"
}
