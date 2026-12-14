#!/usr/bin/env bash
# ============================================================================
# 批量保存 FAST-LIVO2 赋色点云（PCD）
#
# 对同一个 bag 逐个 img_time_offset 回放，每次回放结束后触发 savePCD()，
# 把 all_raw_points.pcd / all_downsampled_points.pcd / lidar_poses.txt
# 移到 <out>/offset_<值>/ 下。参数不再写死在脚本里。
#
# 默认“质量优先”：dense_map_en=true、point_filter_num=1、0.02m 体素。
# 想完全按 livo_base.yaml 保存，加 --pcd-default。
#
# 用法:
#   ./scripts/save_pcd.sh                          # 最新 bag + meta 里的 offset
#   ./scripts/save_pcd.sh --bag a.bag --offset 0.2304
#   ./scripts/save_pcd.sh --offset 0.2304 --offset 0.1904
#   ./scripts/save_pcd.sh --offset 0.2304 --pcd-default
#   ./scripts/save_pcd.sh --offset 0.1904 --leaf 0.05 --point-filter 2
#   ./scripts/save_pcd.sh --bag a.bag --offset 0.2304 --rviz
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG=""
BAG_DIR="${BAG_DIR:-$HOME/bag/fast_livo}"
OUT=""
OFFSETS=()
LEAF=0.02
POINT_FILTER=1
PCD_DEFAULT=0
PCD_TYPE=""
IMU_OFF=""
RATE=1.0
START=0
DURATION=""
ROBOT=""
DRAIN=30
WAIT=240
RVIZ=0

usage() { awk 'NR > 2 && /^# =====/{exit} NR > 2 {sub(/^# ?/, ""); print}' "$0"; }
die() { echo "错误: $*" >&2; exit 1; }
is_num() { [[ "$1" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; }
need_val() { [ -n "${1:-}" ] || die "$2 需要一个值"; }

while [ "$#" -gt 0 ]; do
  case "$1" in
    -h|--help)            usage; exit 0 ;;
    --bag=*)              BAG="${1#*=}" ;;
    --bag)                shift; BAG="${1:-}"; need_val "$BAG" --bag ;;
    --bag-dir=*)          BAG_DIR="${1#*=}" ;;
    --bag-dir)            shift; BAG_DIR="${1:-}" ;;
    --out=*)              OUT="${1#*=}" ;;
    --out)                shift; OUT="${1:-}" ;;
    --offset=*)           OFFSETS+=("${1#*=}") ;;
    --offset)             shift; OFFSETS+=("${1:-}") ;;
    --leaf=*)             LEAF="${1#*=}" ;;
    --leaf)               shift; LEAF="${1:-}" ;;
    --point-filter=*)     POINT_FILTER="${1#*=}" ;;
    --point-filter)       shift; POINT_FILTER="${1:-}" ;;
    --pcd-default)        PCD_DEFAULT=1 ;;
    --pcd-type=*)         PCD_TYPE="${1#*=}" ;;
    --pcd-type)           shift; PCD_TYPE="${1:-}" ;;
    --imu-offset=*)       IMU_OFF="${1#*=}" ;;
    --imu-offset)         shift; IMU_OFF="${1:-}" ;;
    --rate=*)             RATE="${1#*=}" ;;
    --rate)               shift; RATE="${1:-}" ;;
    --start=*)            START="${1#*=}" ;;
    --start)              shift; START="${1:-}" ;;
    --duration=*)         DURATION="${1#*=}" ;;
    --duration)           shift; DURATION="${1:-}" ;;
    --robot=*)            ROBOT="${1#*=}" ;;
    --robot)              shift; ROBOT="${1:-}" ;;
    --drain=*)            DRAIN="${1#*=}" ;;
    --drain)              shift; DRAIN="${1:-}" ;;
    --wait=*)             WAIT="${1#*=}" ;;
    --wait)               shift; WAIT="${1:-}" ;;
    --rviz)               RVIZ=1 ;;
    -*)                   echo "错误: 未知参数 $1" >&2; usage >&2; exit 2 ;;
    *)                    [ -z "$BAG" ] || die "只能指定一个 bag"
                          BAG="$1" ;;
  esac
  shift
done

is_num "$LEAF" || die "--leaf 需要数字"
[[ "$POINT_FILTER" =~ ^[1-9][0-9]*$ ]] || die "--point-filter 需要正整数"
is_num "$RATE" || die "--rate 需要数字"
is_num "$START" || die "--start 需要数字"
[ -n "$DURATION" ] && { is_num "$DURATION" || die "--duration 需要数字"; }
is_num "$DRAIN" || die "--drain 需要数字"
[[ "$WAIT" =~ ^[0-9]+$ ]] || die "--wait 需要整数"
[ -z "$PCD_TYPE" ] || [[ "$PCD_TYPE" =~ ^[01]$ ]] || die "--pcd-type 只能是 0(world) 或 1(body)"

# ---- bag ----
shopt -s nullglob
BAGS=("$BAG_DIR"/*.bag)
if [ -z "$BAG" ]; then
  [ "${#BAGS[@]}" -gt 0 ] || die "$BAG_DIR 下没有 .bag；用 --bag 指定"
  BAG="$(ls -1t "${BAGS[@]}" | head -n1)"
fi
[ -f "$BAG" ] || die "bag 不存在: $BAG"
BAG="$(readlink -f "$BAG")"
BAG_NAME="$(basename "$BAG" .bag)"
META="$BAG.meta.txt"
meta_val() {
  [ -f "$META" ] || return 1
  awk -v k="$1" 'index($0, k "=") == 1 { print substr($0, length(k) + 2); exit }' "$META"
}

# ---- offset ----
if [ "${#OFFSETS[@]}" = 0 ]; then
  m="$(meta_val img_time_offset || true)"
  [ -n "$m" ] || die "bag 没有 meta.txt，请用 --offset 显式指定 img_time_offset"
  OFFSETS=("$m")
fi
for o in "${OFFSETS[@]}"; do
  [ -n "$o" ] || die "--offset 不能为空"
  is_num "$o" || die "--offset 不是数字: '$o'"
done

# IMU 时基默认固定为 meta 记录的物理值（-(img + lidar_frame_delay)，lattepanda 的 delay=0），
# 这样多 offset 对比时只有图像偏移在变。
if [ -z "$IMU_OFF" ]; then
  m="$(meta_val img_time_offset || true)"
  if [ -n "$m" ] && is_num "$m"; then
    IMU_OFF="$(awk -v a="$m" 'BEGIN { printf "%.6f", -a }')"
  fi
fi

[ -n "$OUT" ] || OUT="$WS/src/FAST-LIVO2/Log/pcd_eval/$BAG_NAME"
mkdir -p "$OUT"

echo "=== 保存赋色 PCD ==="
echo "bag     : $BAG"
echo "out     : $OUT"
echo "offsets : ${OFFSETS[*]}"
echo "imu     : ${IMU_OFF:-由 img_time_offset 推算}"
if [ "$PCD_DEFAULT" = 1 ]; then
  echo "参数    : 按 livo_base.yaml（--pcd-default）"
else
  echo "参数    : dense_map_en=true  point_filter_num=$POINT_FILTER  filter_size_pcd=$LEAF"
fi
echo

FAILED=0
for off in "${OFFSETS[@]}"; do
  dir="$OUT/offset_$off"
  log="$OUT/run_$off.log"
  mkdir -p "$dir"
  echo "=== offset=$off -> $dir ==="

  args=(
    "$WS/scripts/replay_bag.sh"
    --bag "$BAG"
    --save-pcd "$dir"
    --img-time-offset "$off"
    --rate "$RATE" --start "$START"
    --pcd-drain "$DRAIN" --pcd-wait "$WAIT"
  )
  [ "$RVIZ" = 1 ] || args+=(--no-rviz)
  [ -n "$DURATION" ] && args+=(--duration "$DURATION")
  [ -n "$ROBOT" ] && args+=(--robot "$ROBOT")
  [ -n "$IMU_OFF" ] && args+=(--imu-time-offset "$IMU_OFF")
  [ -z "$PCD_TYPE" ] || args+=(--pcd-type "$PCD_TYPE")
  if [ "$PCD_DEFAULT" = 0 ]; then
    args+=(--pcd-dense --pcd-leaf "$LEAF" --pcd-point-filter "$POINT_FILTER")
  fi

  if ! "${args[@]}" 2>&1 | tee "$log"; then
    echo "offset=$off 失败，见 $log" >&2
    FAILED=1
    continue
  fi

  raw="$dir/all_raw_points.pcd"
  down="$dir/all_downsampled_points.pcd"
  if [ -f "$raw" ]; then
    echo "  raw   : $(awk '/^POINTS /{print $2; exit}' "$raw") 点"
  fi
  if [ -f "$down" ]; then
    echo "  leaf  : $(awk '/^POINTS /{print $2; exit}' "$down") 点"
  fi
  echo
done

echo "=== 完成，结果在 $OUT ==="
ls -1 "$OUT" || true
exit "$FAILED"
