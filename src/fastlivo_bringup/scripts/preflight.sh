#!/usr/bin/env bash
# ============================================================================
# 启动前自检 —— 一条命令回答「这台机器现在能不能跑 FAST-LIVO2」
#
# 用法:
#   ./scripts/set_robot.sh lattepanda_a     # 先指定机器人（唯一方式）
#   ./preflight.sh                          # 读 .fastlivo_robot
#   ./preflight.sh --no-ping                # 跳过 ping 雷达（雷达可能没上电）
#   ./preflight.sh --require-board          # 没同步板就算 FAIL（默认只 WARN）
#
# 退出码: 0 = 无 FAIL；1 = 有 FAIL
# ============================================================================
set -u

DO_PING=1
REQUIRE_BOARD=0

for a in "$@"; do
  case "$a" in
    robot:=*)        echo "错误: robot:= 已移除；机器人配置由 .fastlivo_robot 决定，请先运行 ./scripts/set_robot.sh <robot>" >&2; exit 2 ;;
    --no-ping)       DO_PING=0 ;;
    --require-board) REQUIRE_BOARD=1 ;;
    -h|--help)       sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "未知参数: $a" >&2; exit 2 ;;
  esac
done

OK=0; WARN=0; FAIL=0
c_ok()   { printf '\033[32m[ OK ]\033[0m %s\n' "$*"; OK=$((OK+1)); }
c_warn() { printf '\033[33m[WARN]\033[0m %s\n' "$*"; WARN=$((WARN+1)); }
c_fail() { printf '\033[31m[FAIL]\033[0m %s\n' "$*"; FAIL=$((FAIL+1)); }
c_info() { printf '\033[2m[ -- ]\033[0m %s\n' "$*"; }

# ---------------------------------------------------------------- ROS 环境
if ! command -v rospack >/dev/null 2>&1; then
  c_fail "没找到 rospack：先 source /opt/ros/noetic/setup.bash 和本工作区 devel/setup.bash"
  echo "结果: FAIL=$FAIL WARN=$WARN"; exit 1
fi

# 机器人配置的唯一来源：工作区根目录 .fastlivo_robot（scripts/set_robot.sh 写入）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HELPER="$SCRIPT_DIR/robot_env.sh"
if [ ! -f "$HELPER" ]; then
  HELPER="$(rospack find fastlivo_bringup 2>/dev/null)/scripts/robot_env.sh"
fi
if [ ! -f "$HELPER" ]; then
  c_fail "找不到 robot_env.sh（先 source 本工作区 devel/setup.bash）"
  echo "结果: FAIL=$FAIL WARN=$WARN"; exit 1
fi
# shellcheck source=robot_env.sh
source "$HELPER"
ROBOT="$(fastlivo_robot)" || { echo "结果: FAIL=1 WARN=0"; exit 1; }
echo "=== FAST-LIVO2 preflight: robot=$ROBOT ==="

for pkg in fast_livo fastlivo_bringup livox_ros_driver2 realsense2_camera; do
  if path=$(rospack find "$pkg" 2>/dev/null); then
    c_ok "$pkg -> $path"
  else
    case "$pkg" in
      livox_ros_driver2) c_fail "$pkg 找不到：source ~/catkin_ws/livox_ws/devel/setup.bash --extend（或 fastlio_ws）" ;;
      fastlivo_bringup)  c_fail "$pkg 找不到：本工作区 devel/setup.bash 未 source 或未编译" ;;
      *)                 c_fail "$pkg 找不到" ;;
    esac
  fi
done

BIN="$(rospack find fast_livo 2>/dev/null)/../../devel/lib/fast_livo/fastlivo_mapping"
if [ -x "$BIN" ]; then c_ok "fastlivo_mapping 已编译"; else c_fail "fastlivo_mapping 不存在：先 ./scripts/build.sh"; fi

# ---------------------------------------------------------------- 机器人配置
CFG="$(rospack find fastlivo_bringup 2>/dev/null)/config/robots/$ROBOT.yaml"
if [ -f "$CFG" ]; then c_ok "配置 $CFG"; else c_fail "配置不存在: $CFG"; echo "结果: FAIL=$FAIL WARN=$WARN"; exit 1; fi

read_cfg() {  # read_cfg <dotted.key>
  python3 - "$CFG" "$1" <<'PY'
import sys, yaml
cfg, key = sys.argv[1], sys.argv[2]
d = yaml.safe_load(open(cfg))
for k in key.split('.'):
    if not isinstance(d, dict) or k not in d:
        sys.exit(1)
    d = d[k]
print(d)
PY
}

HOST_IP="$(read_cfg network.host_ip)" || HOST_IP=""
LIDAR_IP="$(read_cfg network.lidar_ip)" || LIDAR_IP=""
HOST_IF="$(read_cfg network.host_iface)" || HOST_IF=""
TIME_SYNC="$(read_cfg sensors.time_sync)" || TIME_SYNC=""
LIDAR_MODEL="$(read_cfg sensors.lidar)" || LIDAR_MODEL="mid360"
IMU_MODEL="$(read_cfg sensors.imu 2>/dev/null || true)"
IMU_TOPIC="$(read_cfg common.imu_topic 2>/dev/null || true)"
case "$IMU_MODEL" in
  xsens*)
    if path=$(rospack find xsens_mti_driver 2>/dev/null); then
      c_ok "xsens_mti_driver -> $path"
    else
      c_fail "sensors.imu=$IMU_MODEL，但找不到 xsens_mti_driver：先 source ~/catkin_ws/xsens_ws/.../devel/setup.bash"
    fi
    if [ -e /dev/ttyUSB0 ]; then
      c_ok "Xsens 串口 /dev/ttyUSB0"
    elif lsusb 2>/dev/null | grep -q "1a86:7523"; then
      c_warn "看到 CH340 1a86:7523，但设备不是 /dev/ttyUSB0（改 config/drivers/xsens_mti630.yaml 的 port）"
    else
      c_warn "没看到 Xsens CH340（载板未插/USB 线/供电）"
    fi
    if [ "$IMU_TOPIC" != "/imu/data" ]; then
      c_warn "sensors.imu=$IMU_MODEL，但 common.imu_topic=$IMU_TOPIC（应为 /imu/data）"
    fi
    c_info "Xsens 时间戳必须用 time_option=1；PPS 可在 /status 的 syncin_marker 检查"
    ;;
  "")
    c_warn "配置里没有 sensors.imu；默认使用雷达内置 IMU（/livox/imu）"
    ;;
  *)
    c_info "sensors.imu=$IMU_MODEL（非 Xsens，按原配置）"
    ;;
esac
case "$LIDAR_MODEL" in
  mid360s) DRIVER_CFG="MID360s_config.json" ;;
  *)       DRIVER_CFG="MID360_config.json" ;;
esac

# ---------------------------------------------------------------- 网络
if [ -n "$HOST_IP" ]; then
  if ip -4 -o addr show | grep -qw "$HOST_IP"; then
    c_ok "主机 IP $HOST_IP 已配置在网卡上"
  else
    c_fail "主机 IP $HOST_IP 不在任何网卡上（检查 network.host_iface=$HOST_IF 与 $DRIVER_CFG 的 host_net_info）"
  fi
else
  c_warn "配置里没有 network.host_ip"
fi

if [ "$DO_PING" = 1 ] && [ -n "$LIDAR_IP" ]; then
  if ping -c 1 -W 1 "$LIDAR_IP" >/dev/null 2>&1; then
    c_ok "雷达 $LIDAR_IP 可达"
  else
    c_warn "ping 不通 $LIDAR_IP（雷达未上电/网线/网段不符；用 --no-ping 跳过）"
  fi
fi

# 驱动实际读的是 livox_ros_driver2/config/<model>_config.json 里的 host_net_info，
# 与本 yaml 的 network 段是两处真相 —— 不一致时驱动会绑错 IP，且没有任何报错。
LIVOX_PKG="$(rospack find livox_ros_driver2 2>/dev/null || true)"
LIVOX_CFG="$LIVOX_PKG/config/$DRIVER_CFG"
if [ -f "$LIVOX_CFG" ]; then
  LIVOX_INFO="$(python3 -c '
import json,sys
d=json.load(open(sys.argv[1])); model=sys.argv[2]
if model == "mid360s":
    h=(d.get("Mid360s",{}).get("host_net_info") or [{}])[0]
    host=h.get("host_ip","")
else:
    h=d.get("MID360",{}).get("host_net_info",{})
    host=h.get("cmd_data_ip","")
lid=(d.get("lidar_configs") or [{}])[0]
print(host, lid.get("ip",""))
' "$LIVOX_CFG" "$LIDAR_MODEL" 2>/dev/null || echo "  ")"
  set -- $LIVOX_INFO
  CFG_HOST="${1:-}"; CFG_LIDAR="${2:-}"
  if [ -n "$HOST_IP" ] && [ "$CFG_HOST" != "$HOST_IP" ]; then
    c_fail "$DRIVER_CFG 的 host_ip=$CFG_HOST 与配置的 $HOST_IP 不一致（驱动会绑错网卡）"
    c_info "修正: ./scripts/gen_livox_config.py"
  elif [ -n "$LIDAR_IP" ] && [ "$CFG_LIDAR" != "$LIDAR_IP" ]; then
    c_fail "$DRIVER_CFG 的 lidar ip=$CFG_LIDAR 与配置的 $LIDAR_IP 不一致"
    c_info "修正: ./scripts/gen_livox_config.py"
  else
    c_ok "$DRIVER_CFG 与 network 段一致 (host=$CFG_HOST lidar=$CFG_LIDAR)"
  fi
else
  c_warn "找不到 $LIVOX_CFG（livox_ros_driver2 未编译/source？）"
fi

# 传感器配置文件是否存在（launch 的 sensor_lidar/sensor_cam 必须指向存在的文件）
BRINGUP_DIR="$(rospack find fastlivo_bringup 2>/dev/null || true)"
for role in lidar camera; do
  fname="$(read_cfg "sensors.$role" 2>/dev/null || true)"
  if [ -z "$fname" ]; then
    c_warn "配置里没有 sensors.$role"
  elif [ -f "$BRINGUP_DIR/config/sensors/$fname.yaml" ]; then
    c_ok "传感器配置 sensors/$fname.yaml"
  else
    c_fail "sensors.$role=$fname，但 $BRINGUP_DIR/config/sensors/$fname.yaml 不存在"
  fi
done
c_info "提示: 直接 roslaunch 时要传 sensor_lidar/sensor_cam 与上面一致（run_livo.sh 会自动传）"

# ---------------------------------------------------------------- 同步板
if [ "$TIME_SYNC" = "timesyncv2_local" ]; then
  BOARD_DEV=""
  for dev in /dev/ttyACM*; do
    [ -e "$dev" ] || continue
    if udevadm info -q property -n "$dev" 2>/dev/null | grep -qE "Time_Sync_V2|Time Sync V2"; then
      BOARD_DEV="$dev"; break
    fi
  done
  if [ -n "$BOARD_DEV" ]; then
    c_ok "同步板 $BOARD_DEV"
  elif [ "$REQUIRE_BOARD" = 1 ]; then
    c_fail "配置要求 timesyncv2_local，但没有找到 Time_Sync_V2 串口"
  elif ls /dev/ttyACM* >/dev/null 2>&1; then
    c_warn "有 /dev/ttyACM* 但 udev 里没有 Time_Sync_V2：脚本只会在“唯一 CDC 设备”时回落，请确认不是别的板子"
  else
    c_warn "找不到同步板：没有 Δ 时只能手动 roslaunch（--require-board 可升级为 FAIL）"
  fi
fi

# ---------------------------------------------------------------- 相机
if lsusb 2>/dev/null | grep -qiE "8086:.*(RealSense|Intel)"; then
  c_ok "RealSense USB 设备在位"
elif lsusb 2>/dev/null | grep -qi "RealSense"; then
  c_ok "RealSense USB 设备在位"
else
  c_warn "lsusb 没看到 RealSense（未插/供电/USB 线；首次还需 udev 规则生效）"
fi

# ---------------------------------------------------------------- 平台/性能
if [ -f /etc/nv_tegra_release ]; then
  c_info "$(head -1 /etc/nv_tegra_release | cut -c1-80)"
  MODE="$(nvpmodel -q 2>/dev/null | head -1)"
  case "$MODE" in
    *MAXN*|*0*) c_ok "功耗模式: $MODE" ;;
    "")         c_warn "读不到 nvpmodel" ;;
    *)          c_warn "功耗模式: $MODE（长跑/对比实验建议 MAXN + jetson_clocks）" ;;
  esac
fi
GOV="$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo '')"
[ -n "$GOV" ] && c_info "cpu governor: $GOV"

if command -v jetson_clocks >/dev/null 2>&1; then
  if [ -f /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq ]; then
    C0="$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq)"
    C7="$(cat /sys/devices/system/cpu/cpu7/cpufreq/scaling_cur_freq 2>/dev/null || echo "$C0")"
    c_info "cpu0/cpu7 当前频率: $((C0/1000)) / $((C7/1000)) MHz"
  fi
fi

# ---------------------------------------------------------------- 汇总
echo "---------------------------------------------------------------"
echo "OK=$OK  WARN=$WARN  FAIL=$FAIL"
if [ "$FAIL" -gt 0 ]; then
  echo "结论: 有阻塞项，先处理上面 [FAIL] 再启动"
  exit 1
fi
if [ "$WARN" -gt 0 ]; then
  echo "结论: 可以启动，但有 [WARN] 需要人工确认"
else
  echo "结论: 全部通过"
fi
exit 0
