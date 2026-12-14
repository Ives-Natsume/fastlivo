#!/usr/bin/env bash
# ============================================================================
# 用 RViz 查看 FAST-LIVO2 保存的赋色 PCD
#
# RViz 不能直接打开 .pcd：这里用 pcl_ros/pcd_to_pointcloud 把点云发成
# sensor_msgs/PointCloud2（topic 默认 /cloud_pcd，frame camera_init），
# RViz 用 PointCloud2 + RGB8 显示。
#
# 用法:
#   ./scripts/view_pcd.sh                        # pcd_eval 里最新一组 offset_* 的降采样云
#   ./scripts/view_pcd.sh --offset 0.2304
#   ./scripts/view_pcd.sh --cloud /path/a.pcd --frame map
#   ./scripts/view_pcd.sh --offset 0.1904 --kind raw
#   ./scripts/view_pcd.sh --stop                 # 关闭本次启动的 RViz/发布器
#
# 依赖 pcl_ros（pcd_to_pointcloud）、rviz。没有 DISPLAY 时会尝试复用本机
# 图形会话（ensure_display.sh），否则报错退出。
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EVAL_ROOT="$WS/src/FAST-LIVO2/Log/pcd_eval"
CLOUD=""
OFFSET=""
KIND="down"
TOPIC="/cloud_pcd"
FRAME="camera_init"
STOP=0
PIDFILE="${TMPDIR:-/tmp}/fastlivo_view_roscore.pid"

usage() { awk 'NR > 2 && /^# =====/{exit} NR > 2 {sub(/^# ?/, ""); print}' "$0"; }
die() { echo "错误: $*" >&2; exit 1; }

while [ "$#" -gt 0 ]; do
  case "$1" in
    -h|--help)        usage; exit 0 ;;
    --stop)           STOP=1 ;;
    --cloud=*)        CLOUD="${1#*=}" ;;
    --cloud)          shift; CLOUD="${1:-}" ;;
    --offset=*)       OFFSET="${1#*=}" ;;
    --offset)         shift; OFFSET="${1:-}" ;;
    --kind=*)         KIND="${1#*=}" ;;
    --kind)           shift; KIND="${1:-}" ;;
    --topic=*)        TOPIC="${1#*=}" ;;
    --topic)          shift; TOPIC="${1:-}" ;;
    --frame=*)        FRAME="${1#*=}" ;;
    --frame)          shift; FRAME="${1:-}" ;;
    -*)               echo "错误: 未知参数 $1" >&2; usage >&2; exit 2 ;;
    *)                CLOUD="$1" ;;
  esac
  shift
done

if [ "$STOP" = 1 ]; then
  pkill -x rviz 2>/dev/null || true
  pkill -f '[p]cd_to_pointcloud' 2>/dev/null || true
  if [ -f "$PIDFILE" ]; then
    pid="$(cat "$PIDFILE")"
    # 只杀确实是 rosmaster/roscore 的进程组，避免 PID 复用误伤
    if [ -r "/proc/$pid/cmdline" ] && tr '\0' ' ' <"/proc/$pid/cmdline" | grep -q 'rosmaster\|roscore'; then
      kill -- "-$pid" 2>/dev/null || kill "$pid" 2>/dev/null || true
    fi
    rm -f "$PIDFILE"
    echo "已关闭 RViz / pcd_to_pointcloud / 本次启动的 roscore"
  else
    echo "已关闭 RViz / pcd_to_pointcloud（roscore 不是本脚本启动的，未动）"
  fi
  exit 0
fi

# ---- 选点云 ----
if [ -z "$CLOUD" ]; then
  if [ -z "$OFFSET" ]; then
    # pcd_eval 下最新一组 offset_*（按修改时间）
    OFFSET="$(ls -1dt "$EVAL_ROOT"/*/offset_* "$EVAL_ROOT"/offset_* 2>/dev/null \
      | head -n1 | sed 's#.*/offset_##' || true)"
    [ -n "$OFFSET" ] || die "找不到 $EVAL_ROOT 下的 offset_*，用 --cloud 指定"
  fi
  case "$KIND" in
    down) name=all_downsampled_points.pcd ;;
    raw)  name=all_raw_points.pcd ;;
    *)    die "--kind 只能是 down 或 raw" ;;
  esac
  # 兼容两种布局：pcd_eval/<bag>/offset_X/ 和 pcd_eval/offset_X/
  cands=("$EVAL_ROOT"/*/offset_"$OFFSET"/"$name"
         "$EVAL_ROOT"/offset_"$OFFSET"/"$name")
  CLOUD=""
  for c in "${cands[@]}"; do
    [ -f "$c" ] && { CLOUD="$c"; break; }
  done
  [ -n "$CLOUD" ] || die "找不到 offset=$OFFSET 的 $KIND 点云"
fi
[ -f "$CLOUD" ] || die "点云不存在: $CLOUD"

# ---- ROS / DISPLAY ----
# shellcheck disable=SC1090
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/scripts/ensure_display.sh"
ensure_display || die "没有可用的 DISPLAY；用 ssh -X，或到本机图形会话上运行"
RViz_CFG="$WS/src/FAST-LIVO2/rviz_cfg/pcd_view.rviz"
[ -f "$RViz_CFG" ] || die "缺少 RViz 配置: $RViz_CFG"

# --topic / --frame 与默认不同时，生成一份临时配置，保证 RViz 跟着变
if [ "$TOPIC" != "/cloud_pcd" ] || [ "$FRAME" != "camera_init" ]; then
  TMP_CFG="/tmp/fastlivo_view_$$.rviz"
  sed -e "s#^\( *\)Topic: /cloud_pcd#\1Topic: $TOPIC#" \
      -e "s#^\( *\)Fixed Frame: camera_init#\1Fixed Frame: $FRAME#" \
      "$RViz_CFG" >"$TMP_CFG"
  RViz_CFG="$TMP_CFG"
fi

# 已有 master（例如正在跑 SLAM）就直接用，不要另起
if ! rosnode list >/dev/null 2>&1; then
  setsid roscore >/tmp/fastlivo_view_roscore.log 2>&1 &
  echo $! >"$PIDFILE"
  sleep 3
fi

pkill -f '[p]cd_to_pointcloud' 2>/dev/null || true
pkill -x rviz 2>/dev/null || true
sleep 1
setsid rosrun pcl_ros pcd_to_pointcloud "$CLOUD" 5.0 \
  _frame_id:="$FRAME" "cloud_pcd:=$TOPIC" >/tmp/fastlivo_view_pub.log 2>&1 &
sleep 2
DISABLE_ROS1_EOL_WARNINGS=1 setsid rviz -d "$RViz_CFG" >/tmp/fastlivo_view_rviz.log 2>&1 &

echo "DISPLAY=$DISPLAY"
echo "cloud  : $CLOUD"
echo "topic  : $TOPIC (frame $FRAME)"
echo "rviz   : $RViz_CFG"
echo "停止   : $0 --stop"
