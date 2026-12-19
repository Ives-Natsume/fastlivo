#!/usr/bin/env bash
# ============================================================================
# rosbag 回放：不接硬件运行 FAST-LIVO2
#
# 和 launch.sh 的差别：
#   1. 不启动 MID360 / D455 / Xsens 驱动，也不跑 preflight（此时没有硬件）
#   2. 只回放原始传感器话题；bag 里录下的 /aft_mapped_to_init、/cloud_registered、
#      /tf 等输出会被忽略，避免和新结果混在一起
#   3. 自动读取 <bag>.meta.txt 里的 robot 和时间偏移，还原录制时的时间基准
#   4. 默认 --clock + use_sim_time，RViz 里的 TF/点云时间轴与 bag 一致；
#      没有 DISPLAY 时自动关 RViz
#
# 用法:
#   ./scripts/replay_bag.sh                     # 回放 ~/bag/fast_livo 下最新的 bag
#   ./scripts/replay_bag.sh /path/to/a.bag
#   ./scripts/replay_bag.sh --rate 0.5          # 慢放，给算法留余量
#   ./scripts/replay_bag.sh --start 30 --duration 60
#   ./scripts/replay_bag.sh --rviz              # 有 DISPLAY 时强制开 RViz
#   ./scripts/replay_bag.sh --robot lattepanda_a --img-time-offset 0.2304
#   ./scripts/replay_bag.sh --list              # 列出 bag
#   ./scripts/replay_bag.sh --exit-on-end       # bag 播完自动退出（默认保留现场）
#   ./scripts/replay_bag.sh --save-pcd out/ --pcd-leaf 0.02 --img-time-offset 0.2304
#                                               # 回放并保存赋色 PCD 到 out/
#   ./scripts/replay_bag.sh --lio-only          # 纯 LIO（img_en=0，不播图像话题）
#   ./scripts/replay_bag.sh --img-point-cov 800 # 弱 VIO 权重（默认 100）
#   ./scripts/replay_bag.sh --dept-err 0.05 --beam-err 0.1 --min-eigen-value 0.0025
#                                               # 覆盖 LIO 权重相关参数
#   ./scripts/replay_bag.sh --xsens-attitude true --zupt true
#                                               # 覆盖 XsensAid 开关
#   ./scripts/replay_bag.sh --rviz-config /path/fixed.rviz
#                                               # 固定 RViz 视角/布局配置
#   ./scripts/replay_bag.sh --record-outputs out.bag
#                                               # 同时录制 /aft_mapped_to_init 等输出
#   ./scripts/replay_bag.sh --gs-export-bag gs.bag --gs-export-period 0.1 --exit-on-end
#                                               # 导出同一测量时间的图像、点云和位姿
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

BAG=""
BAG_DIR="${BAG_DIR:-$HOME/bag/fast_livo}"
RATE=1.0
START=0
DURATION=""
RVIZ=""            # 空 = 按 DISPLAY 自动判断
RVIZ_CONFIG=""
RECORD_OUT=""
GS_BAG=""
GS_PERIOD=""
CLOCK=1            # --clock + use_sim_time
EXIT_ON_END=0
REUSE_MASTER=0
LIST=0
ROBOT=""
CAM_NS="camera"
IMG_OFF=""
IMU_OFF=""

# 算法开关与 VIO/LIO 权重覆盖（空 = 用 YAML 默认）
IMG_EN=1
LIDAR_EN=1
IMG_POINT_COV=""
DEPT_ERR=""
BEAM_ERR=""
MIN_EIGEN_VALUE=""
XSENS_ATTITUDE_EN=""
ZUPT_EN=""

# 保存赋色 PCD（--save-pcd 时生效）
SAVE_PCD=""
PCD_LEAF=""
PCD_POINT_FILTER=""
PCD_DENSE=""
PCD_TYPE=""
PCD_DRAIN=30       # 日志连续多少秒不再增长即认为队列排空
PCD_WAIT=240       # SIGINT 后等待 savePCD 写盘的最长秒数

usage() { awk 'NR>2 && /^# =====/{exit} NR>2 {sub(/^# ?/, ""); print}' "$0"; }
die() { echo "错误: $*" >&2; exit 1; }
is_num() { [[ "$1" =~ ^-?[0-9]+([.][0-9]+)?([eE][+-]?[0-9]+)?$ ]]; }

while [ "$#" -gt 0 ]; do
  case "$1" in
    -h|--help)               usage; exit 0 ;;
    --list)                  LIST=1 ;;
    --bag=*)                 BAG="${1#*=}" ;;
    --bag)                   shift; BAG="${1:-}" ;;
    --bag-dir=*)             BAG_DIR="${1#*=}" ;;
    --bag-dir)               shift; BAG_DIR="${1:-}" ;;
    --rate=*)                RATE="${1#*=}" ;;
    --rate)                  shift; RATE="${1:-}" ;;
    --start=*)               START="${1#*=}" ;;
    --start)                 shift; START="${1:-}" ;;
    --duration=*)            DURATION="${1#*=}" ;;
    --duration)              shift; DURATION="${1:-}" ;;
    --robot=*)               ROBOT="${1#*=}" ;;
    --robot)                 shift; ROBOT="${1:-}" ;;
    --camera-ns=*)           CAM_NS="${1#*=}" ;;
    --camera-ns)             shift; CAM_NS="${1:-}" ;;
    --img-time-offset=*)     IMG_OFF="${1#*=}" ;;
    --img-time-offset)       shift; IMG_OFF="${1:-}" ;;
    --imu-time-offset=*)     IMU_OFF="${1#*=}" ;;
    --imu-time-offset)       shift; IMU_OFF="${1:-}" ;;
    --rviz)                  RVIZ=true ;;
    --no-rviz)               RVIZ=false ;;
    --rviz-config=*)         RVIZ_CONFIG="${1#*=}" ;;
    --rviz-config)           shift; RVIZ_CONFIG="${1:-}" ;;
    --record-outputs=*)      RECORD_OUT="${1#*=}" ;;
    --record-outputs)        shift; RECORD_OUT="${1:-}" ;;
    --gs-export-bag=*)       GS_BAG="${1#*=}"; [ -n "$GS_BAG" ] || die "--gs-export-bag 需要路径" ;;
    --gs-export-bag)         GS_BAG="${2:?--gs-export-bag 需要路径}"; shift ;;
    --gs-export-period=*)    GS_PERIOD="${1#*=}"; [ -n "$GS_PERIOD" ] || die "--gs-export-period 需要秒数" ;;
    --gs-export-period)      GS_PERIOD="${2:?--gs-export-period 需要秒数}"; shift ;;
    --clock)                 CLOCK=1 ;;
    --no-clock)              CLOCK=0 ;;
    --exit-on-end)           EXIT_ON_END=1 ;;
    --reuse-master)          REUSE_MASTER=1 ;;
    --lio-only)              IMG_EN=0 ;;
    --img-en=*)              IMG_EN="${1#*=}" ;;
    --img-en)                shift; IMG_EN="${1:-}" ;;
    --lidar-en=*)            LIDAR_EN="${1#*=}" ;;
    --lidar-en)              shift; LIDAR_EN="${1:-}" ;;
    --img-point-cov=*)       IMG_POINT_COV="${1#*=}" ;;
    --img-point-cov)         shift; IMG_POINT_COV="${1:-}" ;;
    --dept-err=*)            DEPT_ERR="${1#*=}" ;;
    --dept-err)              shift; DEPT_ERR="${1:-}" ;;
    --beam-err=*)            BEAM_ERR="${1#*=}" ;;
    --beam-err)              shift; BEAM_ERR="${1:-}" ;;
    --min-eigen-value=*)     MIN_EIGEN_VALUE="${1#*=}" ;;
    --min-eigen-value)       shift; MIN_EIGEN_VALUE="${1:-}" ;;
    --xsens-attitude=*)      XSENS_ATTITUDE_EN="${1#*=}" ;;
    --xsens-attitude)        shift; XSENS_ATTITUDE_EN="${1:-}" ;;
    --zupt=*)                ZUPT_EN="${1#*=}" ;;
    --zupt)                  shift; ZUPT_EN="${1:-}" ;;
    --save-pcd=*)            SAVE_PCD="${1#*=}" ;;
    --save-pcd)              shift; SAVE_PCD="${1:-}" ;;
    --pcd-leaf=*)            PCD_LEAF="${1#*=}" ;;
    --pcd-leaf)              shift; PCD_LEAF="${1:-}" ;;
    --pcd-point-filter=*)    PCD_POINT_FILTER="${1#*=}" ;;
    --pcd-point-filter)      shift; PCD_POINT_FILTER="${1:-}" ;;
    --pcd-dense)             PCD_DENSE=true ;;
    --pcd-sparse)            PCD_DENSE=false ;;
    --pcd-type=*)            PCD_TYPE="${1#*=}" ;;
    --pcd-type)              shift; PCD_TYPE="${1:-}" ;;
    --pcd-drain=*)           PCD_DRAIN="${1#*=}" ;;
    --pcd-drain)             shift; PCD_DRAIN="${1:-}" ;;
    --pcd-wait=*)            PCD_WAIT="${1#*=}" ;;
    --pcd-wait)              shift; PCD_WAIT="${1:-}" ;;
    -*)                      echo "错误: 未知参数 $1" >&2; usage >&2; exit 2 ;;
    *)                       [ -z "$BAG" ] || { echo "错误: 只能指定一个 bag" >&2; exit 2; }
                             BAG="$1" ;;
  esac
  shift
done

is_num "$RATE" || die "--rate 需要数字，当前 '$RATE'"
is_num "$START" || die "--start 需要数字，当前 '$START'"
if [ -n "$DURATION" ]; then is_num "$DURATION" || die "--duration 需要数字，当前 '$DURATION'"; fi
[[ "$IMG_EN" =~ ^[01]$ ]] || die "--img-en 只能是 0 或 1，当前 '$IMG_EN'"
[[ "$LIDAR_EN" =~ ^[01]$ ]] || die "--lidar-en 只能是 0 或 1，当前 '$LIDAR_EN'"
[ -z "$IMG_POINT_COV" ] || is_num "$IMG_POINT_COV" || die "--img-point-cov 需要数字"
[ -z "$DEPT_ERR" ] || is_num "$DEPT_ERR" || die "--dept-err 需要数字"
[ -z "$BEAM_ERR" ] || is_num "$BEAM_ERR" || die "--beam-err 需要数字"
[ -z "$MIN_EIGEN_VALUE" ] || is_num "$MIN_EIGEN_VALUE" || die "--min-eigen-value 需要数字"
for v in "$XSENS_ATTITUDE_EN" "$ZUPT_EN"; do
  [ -z "$v" ] || [[ "$v" =~ ^(true|false)$ ]] || die "--xsens-attitude / --zupt 只能是 true 或 false，当前 '$v'"
done

if [ -n "$GS_PERIOD" ]; then
  [ -n "$GS_BAG" ] || die "--gs-export-period 需要 --gs-export-bag"
  is_num "$GS_PERIOD" && awk -v period="$GS_PERIOD" 'BEGIN { exit !(period > 0) }' ||
    die "--gs-export-period 必须是正数（秒）"
fi
if [ -n "$GS_BAG" ]; then
  [[ "$GS_BAG" == *.bag ]] || die "--gs-export-bag 需要 .bag 路径"
  [ "$IMG_EN" = 1 ] && [ "$LIDAR_EN" = 1 ] || die "GS 导出需要同时启用图像和雷达"
fi

if [ -n "$SAVE_PCD" ]; then
  [ -n "$PCD_LEAF" ] && { is_num "$PCD_LEAF" || die "--pcd-leaf 需要数字"; }
  [ -n "$PCD_POINT_FILTER" ] && [[ "$PCD_POINT_FILTER" =~ ^[1-9][0-9]*$ ]] || {
    [ -z "$PCD_POINT_FILTER" ] || die "--pcd-point-filter 需要正整数"; }
  [ -n "$PCD_TYPE" ] && { [[ "$PCD_TYPE" =~ ^[01]$ ]] || die "--pcd-type 只能是 0(world) 或 1(body)"; }
  is_num "$PCD_DRAIN" || die "--pcd-drain 需要数字"
  [[ "$PCD_WAIT" =~ ^[0-9]+$ ]] || die "--pcd-wait 需要整数"
fi

shopt -s nullglob
BAGS=("$BAG_DIR"/*.bag)
if [ "$LIST" = 1 ]; then
  [ "${#BAGS[@]}" -gt 0 ] || die "$BAG_DIR 下没有 .bag"
  for b in "${BAGS[@]}"; do printf '%8s  %s\n' "$(du -h "$b" | cut -f1)" "$b"; done
  exit 0
fi

# 默认取最新的 bag
if [ -z "$BAG" ]; then
  [ "${#BAGS[@]}" -gt 0 ] || die "$BAG_DIR 下没有 .bag；用 --bag <file> 指定，或 --bag-dir <dir>"
  BAG="$(ls -1t "${BAGS[@]}" | head -n1)"
fi
[ -f "$BAG" ] || die "bag 不存在: $BAG"
[ -s "$BAG" ] || die "bag 是空文件: $BAG"
BAG="$(readlink -f "$BAG")"

META="$BAG.meta.txt"
META_OK=0
[ -f "$META" ] && META_OK=1

# 从 .meta.txt 读 key=value 的一行
meta_val() {
  local key="$1"
  [ "$META_OK" = 1 ] || return 1
  awk -v k="$key" 'index($0, k "=") == 1 { print substr($0, length(k) + 2); exit }' "$META"
}

# 机器人配置：--robot > bag.meta.txt > .fastlivo_robot
# 以 bag 录制时的配置为准，避免 bag 是 lattepanda_a 却按别的 yaml 回放
# shellcheck source=../src/fastlivo_bringup/scripts/robot_env.sh
source "$WS/src/fastlivo_bringup/scripts/robot_env.sh"
ROBOT_SRC="--robot"
if [ -z "$ROBOT" ] && [ "$META_OK" = 1 ]; then
  meta_robot="$(meta_val robot || true)"
  if [ -n "$meta_robot" ]; then
    ROBOT="$meta_robot"; ROBOT_SRC="bag.meta.txt"
    if [ -f "$WS/.fastlivo_robot" ]; then
      cur="$(fastlivo_robot 2>/dev/null || true)"
      if [ -n "$cur" ] && [ "$cur" != "$ROBOT" ]; then
        echo "注意: .fastlivo_robot=$cur，但 bag 录制时是 $ROBOT；按 bag 的配置回放" >&2
      fi
    fi
  fi
fi
if [ -z "$ROBOT" ] && [ -f "$WS/.fastlivo_robot" ]; then
  ROBOT="$(fastlivo_robot)"; ROBOT_SRC=".fastlivo_robot"
fi
[ -n "$ROBOT" ] || die "无法确定机器人配置：bag 没有 meta.txt；用 --robot <name> 指定（可用: $(fastlivo_list_robots | tr '\n' ' ')）"

ROBOT_YAML="$WS/src/fastlivo_bringup/config/robots/$ROBOT.yaml"
[ -f "$ROBOT_YAML" ] || die "配置不存在: $ROBOT_YAML（可用: $(fastlivo_list_robots | tr '\n' ' ')）"

# 从机器人 yaml 读取传感器型号、话题和时间补偿
config_out="$(python3 - "$ROBOT_YAML" <<'PY'
import sys
try:
    import yaml
except ImportError:
    sys.exit("python3-yaml 未安装")
d = yaml.safe_load(open(sys.argv[1])) or {}
s = d.get("sensors") or {}
c = d.get("common") or {}
t = d.get("time_offset") or {}
for v in (s.get("lidar", ""), s.get("camera", ""), s.get("imu", ""),
          c.get("lid_topic", ""), c.get("imu_topic", ""),
          t.get("lidar_frame_delay", 0.0) or 0.0):
    print(v)
PY
)" || die "读取 $ROBOT_YAML 失败（需要 python3-yaml）"
{
  read -r SENSOR_LIDAR
  read -r SENSOR_CAM
  read -r SENSOR_IMU
  read -r LID_TOPIC
  read -r IMU_TOPIC
  read -r LIDAR_FRAME_DELAY
} <<< "$config_out"

SENSOR_LIDAR="${SENSOR_LIDAR:-mid360}"
SENSOR_CAM="${SENSOR_CAM:-d455_rgb_1280x800}"
LID_TOPIC="${LID_TOPIC:-/livox/lidar}"
IMU_TOPIC="${IMU_TOPIC:-/livox/imu}"
LIDAR_FRAME_DELAY="${LIDAR_FRAME_DELAY:-0}"
is_num "$LIDAR_FRAME_DELAY" || LIDAR_FRAME_DELAY=0

# 时间偏移：优先 --img-time-offset，其次录制时写进 meta 的实测值
META_IMG_OFF="$(meta_val img_time_offset || true)"
META_IMU_OFF="$(meta_val imu_time_offset || true)"
IMG_SRC="--img-time-offset"
if [ -z "$IMG_OFF" ]; then
  if is_num "$META_IMG_OFF"; then
    IMG_OFF="$META_IMG_OFF"
    IMG_SRC="bag.meta.txt"
  else
    IMG_OFF="0.0"
    IMG_SRC="默认值"
  fi
fi
is_num "$IMG_OFF" || die "img_time_offset 不是数字: '$IMG_OFF'"

if [ -n "$IMU_OFF" ]; then
  IMU_SRC="--imu-time-offset"
elif is_num "$META_IMU_OFF"; then
  IMU_OFF="$META_IMU_OFF"
  IMU_SRC="bag.meta.txt"
else
  # 旧 bag 没有 IMU 偏移：优先用录制时的图像偏移，图像偏移扫描时 IMU 时基不变。
  IMU_IMG_OFF="$IMG_OFF"
  if is_num "$META_IMG_OFF"; then IMU_IMG_OFF="$META_IMG_OFF"; fi
  IMU_OFF="$(awk -v a="$IMU_IMG_OFF" -v d="$LIDAR_FRAME_DELAY" 'BEGIN { printf "%.6f", -(a + d) }')"
  IMU_SRC="由原始 img_time_offset + lidar_frame_delay 推算"
fi
is_num "$IMU_OFF" || die "imu_time_offset 不是数字: '$IMU_OFF'"

# ROS 环境
ROS_SETUP="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
[ -f "$ROS_SETUP" ] || die "找不到 $ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_SETUP"
for cand in "${LIVOX_WS:-}" "$HOME/catkin_ws/livox_ws" "$HOME/catkin_ws/fastlio_ws"; do
  if [ -n "$cand" ] && [ -f "$cand/devel/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "$cand/devel/setup.bash" --extend
    break
  fi
done
# shellcheck disable=SC1091
source "$WS/devel/setup.bash" --extend
rospack find livox_ros_driver2 >/dev/null 2>&1 || die "找不到 livox_ros_driver2（bag 里的 CustomMsg 类型需要它）"
[ -x "$WS/devel/lib/fast_livo/fastlivo_mapping" ] || die "fastlivo_mapping 未编译，请先 ./scripts/build.sh"

# bag 里实际存在的话题
bag_topics="$(rosbag info "$BAG" 2>/dev/null | awk '/^topics:/ { f = 1; next } f && NF { print $1 }')"
[ -n "$bag_topics" ] || die "读取 bag 话题失败: $BAG"

# D455 的录制分辨率决定回放内参，不能用机器人现在的采集默认值推断旧包。
case "$SENSOR_CAM" in
  d455_rgb_640x480|d455_rgb_1280x800)
    camera_size="$(python3 - "$BAG" "/$CAM_NS/color" <<'PY'
import sys
import rosbag

with rosbag.Bag(sys.argv[1]) as bag:
    color_topic = sys.argv[2]
    for _, msg, _ in bag.read_messages(topics=[color_topic + "/image_raw"]):
        print(f"{msg.width}x{msg.height}")
        break
PY
    )" || die "读取 bag 的 D455 图像尺寸失败"
    case "$camera_size" in
      640x480|1280x800) SENSOR_CAM="d455_rgb_$camera_size" ;;
      '') ;;  # 没有彩色图像，沿用配置文件
      *) die "没有 D455 尺寸 $camera_size 的回放内参；请先配置匹配的 sensors.camera" ;;
    esac
    ;;
esac

TOPICS=()
TOPIC_CANDIDATES=("$LID_TOPIC" "$IMU_TOPIC")
[ "$IMG_EN" = 1 ] && TOPIC_CANDIDATES+=("/$CAM_NS/color/image_raw")
for t in "${TOPIC_CANDIDATES[@]}"; do
  if printf '%s\n' "$bag_topics" | grep -qxF -- "$t"; then
    dup=0
    for x in ${TOPICS[@]+"${TOPICS[@]}"}; do [ "$x" = "$t" ] && dup=1; done
    [ "$dup" = 1 ] || TOPICS+=("$t")
  else
    echo "注意: bag 中没有 $t，已跳过" >&2
  fi
done
case " ${TOPICS[*]-} " in *" $LID_TOPIC "*) ;; *) die "bag 缺少雷达话题 $LID_TOPIC" ;; esac
case " ${TOPICS[*]-} " in *" $IMU_TOPIC "*) ;; *) die "bag 缺少 IMU 话题 $IMU_TOPIC（检查 robots/$ROBOT.yaml 的 common/imu_topic）" ;; esac
if [ -n "$GS_BAG" ]; then
  case " ${TOPICS[*]-} " in *" /$CAM_NS/color/image_raw "*) ;; *) die "GS 导出需要 bag 含图像话题" ;; esac
fi
if [ "$META_OK" = 0 ]; then
  echo "注意: 没有 $META；可用 --img-time-offset / --imu-time-offset 指定录制时的偏移" >&2
fi

# DISPLAY / RViz
# shellcheck source=./ensure_display.sh
source "$WS/scripts/ensure_display.sh"
HAS_DISPLAY=0
ensure_display >/dev/null 2>&1 && HAS_DISPLAY=1
if [ -z "$RVIZ" ]; then
  if [ "$HAS_DISPLAY" = 1 ]; then RVIZ=true; else RVIZ=false; fi
fi
if [ "$RVIZ" = true ] && [ "$HAS_DISPLAY" = 0 ]; then
  die "没有可用 DISPLAY；用 --no-rviz，或 ssh -X 后再 --rviz"
fi
if [ -n "$RVIZ_CONFIG" ]; then
  [ -f "$RVIZ_CONFIG" ] || die "RViz 配置不存在: $RVIZ_CONFIG"
  RVIZ_CONFIG="$(readlink -f "$RVIZ_CONFIG")"
fi
if [ -n "$RECORD_OUT" ]; then
  mkdir -p "$(dirname "$RECORD_OUT")"
  RECORD_OUT="$(readlink -f "$RECORD_OUT")"
  [ "$BAG" != "$RECORD_OUT" ] && [ "$BAG" != "${RECORD_OUT%.bag}.bag" ] ||
    die "--record-outputs 不能覆盖输入 bag"
fi
if [ -n "$GS_BAG" ]; then
  mkdir -p "$(dirname "$GS_BAG")"
  GS_BAG="$(readlink -f "$(dirname "$GS_BAG")")/$(basename "$GS_BAG")"
  [ ! -e "$GS_BAG" ] && [ ! -L "$GS_BAG" ] || die "GS 导出路径已存在: $GS_BAG"
  [ ! -e "$GS_BAG.active" ] && [ ! -L "$GS_BAG.active" ] || die "GS 导出临时文件已存在: $GS_BAG.active"
  if [ -n "$RECORD_OUT" ] &&
     { [ "$GS_BAG" = "${RECORD_OUT%.bag}.bag" ] || [ "$GS_BAG.active" = "$RECORD_OUT" ]; }; then
    die "GS 导出和 --record-outputs 需要不同的文件"
  fi
fi

# 已有 master 时不要悄悄复用：/use_sim_time 是全局参数
MASTER_EXISTED=0
if rosnode list >/dev/null 2>&1; then
  MASTER_EXISTED=1
  [ "$REUSE_MASTER" = 1 ] || die "检测到已有 ROS master，请先停止它；确认要复用加 --reuse-master"
fi

LOG_DIR="${ROS_HOME:-$HOME/.ros}"
mkdir -p "$LOG_DIR"
REPLAY_LOG="$LOG_DIR/replay_$(date +%Y%m%d_%H%M%S).log"

echo "=== FAST-LIVO2 rosbag 回放 ==="
echo "bag     : $BAG"
echo "robot   : $ROBOT ($ROBOT_SRC)"
echo "sensors : lidar=$SENSOR_LIDAR cam=$SENSOR_CAM imu=${SENSOR_IMU:-livox}"
echo "topics  : ${TOPICS[*]}"
echo "offsets : img=$IMG_OFF ($IMG_SRC)"
echo "          imu=$IMU_OFF ($IMU_SRC)"
echo "rate    : $RATE  start=${START}s  duration=${DURATION:-全包}  clock=$CLOCK"
echo "algo    : img_en=$IMG_EN lidar_en=$LIDAR_EN${IMG_POINT_COV:+ img_point_cov=$IMG_POINT_COV}${DEPT_ERR:+ dept_err=$DEPT_ERR}${BEAM_ERR:+ beam_err=$BEAM_ERR}${MIN_EIGEN_VALUE:+ min_eigen_value=$MIN_EIGEN_VALUE}${XSENS_ATTITUDE_EN:+ xsens_attitude=$XSENS_ATTITUDE_EN}${ZUPT_EN:+ zupt=$ZUPT_EN}"
echo "rviz    : $RVIZ${RVIZ_CONFIG:+ config=$RVIZ_CONFIG}"
[ -z "$GS_BAG" ] || echo "GS bag  : $GS_BAG (最小采样间隔 ${GS_PERIOD:-0.1}s)"
echo "log     : $REPLAY_LOG"
echo

STACK_PID=""
RECORD_PID=""
cleanup() {
  local rc=$?
  trap - EXIT INT TERM
  if [ -n "$RECORD_PID" ] && kill -0 "$RECORD_PID" 2>/dev/null; then
    kill -INT "$RECORD_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$RECORD_PID" 2>/dev/null || break; sleep 0.25; done
    kill -TERM "$RECORD_PID" 2>/dev/null || true
  fi
  echo
  echo "=== 停止 FAST-LIVO2 ==="
  if [ -n "$STACK_PID" ] && kill -0 "$STACK_PID" 2>/dev/null; then
    kill -INT -- -"$STACK_PID" 2>/dev/null || kill -INT "$STACK_PID" 2>/dev/null || true
    for _ in $(seq 1 12); do
      kill -0 "$STACK_PID" 2>/dev/null || break
      sleep 0.5
    done
    if kill -0 "$STACK_PID" 2>/dev/null; then
      kill -TERM -- -"$STACK_PID" 2>/dev/null || kill -TERM "$STACK_PID" 2>/dev/null || true
      sleep 1
    fi
    kill -KILL -- -"$STACK_PID" 2>/dev/null || true
  fi
  # 复用了 master 时把全局参数恢复，避免影响后续启动
  if [ "$MASTER_EXISTED" = 1 ]; then
    rosparam set /use_sim_time false >/dev/null 2>&1 || true
  fi
  if [ "$rc" = 0 ] && [ -n "$GS_BAG" ] && [ ! -s "$GS_BAG" ]; then
    echo "错误: GS bag 未完成: $GS_BAG" >&2
    rc=1
  fi
  echo "日志: $REPLAY_LOG"
  exit "$rc"
}
trap cleanup EXIT INT TERM

PCD_ARGS=()
if [ -n "$SAVE_PCD" ]; then
  PCD_ARGS+=("pcd_save_en:=true" "pcd_interval:=-1")
  [ -n "$PCD_LEAF" ] && PCD_ARGS+=("filter_size_pcd:=$PCD_LEAF")
  [ -n "$PCD_POINT_FILTER" ] && PCD_ARGS+=("point_filter_num:=$PCD_POINT_FILTER")
  [ -n "$PCD_DENSE" ] && PCD_ARGS+=("dense_map_en:=$PCD_DENSE")
  [ -n "$PCD_TYPE" ] && PCD_ARGS+=("pcd_type:=$PCD_TYPE")
  # FAST-LIVO2 的输出路径是编译期 ROOT_DIR/Log/pcd，缺目录会导致静默写失败
  mkdir -p "$WS/src/FAST-LIVO2/Log/pcd"
fi

ALGO_ARGS=("img_en:=$IMG_EN" "lidar_en:=$LIDAR_EN")
[ -n "$IMG_POINT_COV" ] && ALGO_ARGS+=("img_point_cov:=$IMG_POINT_COV")
[ -n "$DEPT_ERR" ] && ALGO_ARGS+=("dept_err:=$DEPT_ERR")
[ -n "$BEAM_ERR" ] && ALGO_ARGS+=("beam_err:=$BEAM_ERR")
[ -n "$MIN_EIGEN_VALUE" ] && ALGO_ARGS+=("min_eigen_value:=$MIN_EIGEN_VALUE")
[ -n "$XSENS_ATTITUDE_EN" ] && ALGO_ARGS+=("xsens_attitude_enable:=$XSENS_ATTITUDE_EN")
[ -n "$ZUPT_EN" ] && ALGO_ARGS+=("zupt_enable:=$ZUPT_EN")
[ -n "$RVIZ_CONFIG" ] && ALGO_ARGS+=("rviz_config:=$RVIZ_CONFIG")

USE_SIM_TIME=false
[ "$CLOCK" = 1 ] && USE_SIM_TIME=true
setsid roslaunch fastlivo_bringup replay.launch \
  "robot:=$ROBOT" "sensor_lidar:=$SENSOR_LIDAR" "sensor_cam:=$SENSOR_CAM" \
  "sensor_imu:=${SENSOR_IMU:-livox}" \
  "rviz:=$RVIZ" "camera_ns:=$CAM_NS" \
  "img_time_offset:=$IMG_OFF" "imu_time_offset:=$IMU_OFF" \
  "use_sim_time:=$USE_SIM_TIME" \
  "gs_export_bag:=$GS_BAG" "gs_export_period:=${GS_PERIOD:-0.1}" \
  "${ALGO_ARGS[@]}" \
  ${PCD_ARGS[@]+"${PCD_ARGS[@]}"} \
  >"$REPLAY_LOG" 2>&1 &
STACK_PID=$!

printf '等待 /laserMapping 启动 ...'
for i in $(seq 1 60); do
  if ! kill -0 "$STACK_PID" 2>/dev/null; then
    echo
    tail -n 40 "$REPLAY_LOG" >&2 || true
    die "roslaunch 启动失败，见上面的日志"
  fi
  if rosnode list 2>/dev/null | grep -qx "/laserMapping"; then
    echo " OK"
    break
  fi
  sleep 0.5
  if [ "$i" = 60 ]; then
    echo
    tail -n 40 "$REPLAY_LOG" >&2 || true
    die "30s 内没等到 /laserMapping，见上面的日志"
  fi
done
if [ -n "$RECORD_OUT" ]; then
  rm -f "$RECORD_OUT" "$RECORD_OUT.active"
  rosbag record -O "$RECORD_OUT" \
    /aft_mapped_to_init /cloud_registered /LIVO2/imu_propagate \
    > "${RECORD_OUT}.log" 2>&1 &
  RECORD_PID=$!
  echo "输出录制: $RECORD_OUT (pid=$RECORD_PID)"
  sleep 1
fi
sleep 1

PLAY_ARGS=(--rate "$RATE" --start "$START")
[ "$CLOCK" = 1 ] && PLAY_ARGS+=(--clock)
[ -n "$DURATION" ] && PLAY_ARGS+=(--duration "$DURATION")
# 输出被重定向（不是终端）时 rosbag 的进度条会刷出大量日志
[ -t 1 ] || PLAY_ARGS+=(--quiet)

echo "=== 开始回放（Ctrl+C 结束）==="
PLAY_RC=0
rosbag play "${PLAY_ARGS[@]}" "$BAG" --topics "${TOPICS[@]}" || PLAY_RC=$?
echo "=== bag 播放结束 (rc=$PLAY_RC) ==="

if [ -n "$SAVE_PCD" ]; then
  echo "=== 等待算法排空队列（日志 ${PCD_DRAIN}s 无增长）==="
  prev=0; stable=0
  while [ "$stable" -lt "$PCD_DRAIN" ]; do
    sleep 5
    sz=$(stat -c%s "$REPLAY_LOG" 2>/dev/null || echo 0)
    if [ "$sz" = "$prev" ]; then stable=$((stable + 5)); else stable=0; fi
    prev=$sz
  done
  echo "队列已排空"

  MAP_PID="$(pgrep -P "$STACK_PID" -f 'devel/lib/fast_livo/fastlivo_mapping' || true)"
  [[ "$MAP_PID" =~ ^[0-9]+$ ]] || die "无法唯一定位本次回放的 fastlivo_mapping 进程"
  echo "SIGINT $MAP_PID，等待写盘（最多 ${PCD_WAIT}s）..."
  kill -INT "$MAP_PID" 2>/dev/null || true
  for _ in $(seq 1 "$PCD_WAIT"); do
    kill -0 "$MAP_PID" 2>/dev/null || break
    sleep 1
  done
  if kill -0 "$MAP_PID" 2>/dev/null; then
    echo "警告: ${PCD_WAIT}s 内进程未退出，PCD 可能不完整" >&2
  fi

  PCD_HOME="$WS/src/FAST-LIVO2/Log/pcd"
  mkdir -p "$SAVE_PCD"
  shopt -s nullglob
  moved=0
  for f in "$PCD_HOME"/*.pcd "$PCD_HOME"/lidar_poses.txt; do
    [ -f "$f" ] || continue
    mv -f "$f" "$SAVE_PCD/"
    moved=1
  done
  [ "$moved" = 1 ] || die "没有 PCD 输出（$PCD_HOME）：确认 livo_base.yaml 里 pcd_save/interval < 0"
  echo "=== PCD 已保存: $SAVE_PCD ==="
  ls -lh "$SAVE_PCD"
  grep -a "point cloud data saved to" "$REPLAY_LOG" | tail -2 || true
  echo "日志: $REPLAY_LOG"
  exit 0
fi

if [ "$EXIT_ON_END" = 1 ]; then
  echo "等待算法处理完队列 (5s) ..."
  sleep 5
  exit "$PLAY_RC"
fi

echo "算法仍在运行，可继续在 RViz 查看；按 Ctrl+C 退出并关闭算法"
while true; do sleep 1; done
