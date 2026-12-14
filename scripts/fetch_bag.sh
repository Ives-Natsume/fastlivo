#!/usr/bin/env bash
# ============================================================================
# 从采集机（go2 等）把 bag 拉到本机，单流不压缩，断线自动续传 + 校验
#
# 先试 --host，失败自动切 --fallback。rsync 用 --append-verify，
# 断了重跑会从已有字节继续，不会 25 GB 从头再来。
#
# 用法:
#   ./scripts/fetch_bag.sh --host go2-edu-1@192.168.5.14 \
#       --fallback go2-edu-1@10.171.252.7 \
#       /home/go2-edu-1/bags/fast_livo/xxx.bag
#
#   ./scripts/fetch_bag.sh --host go2-edu-1@192.168.5.14 \
#       --dest ~/bag/fast_livo --no-verify xxx.bag
#
# 会顺带取同名的 .bag.meta.txt / .record.log / .launch.log（存在才取）。
# ============================================================================
set -eo pipefail

HOST=""
FALLBACK=""
SRC=""
DEST="$HOME/bag/fast_livo"
RETRIES=12
VERIFY=1
SSH_OPTS="-o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=15 -o ServerAliveCountMax=4"

usage() { awk 'NR > 2 && /^# =====/{exit} NR > 2 {sub(/^# ?/, ""); print}' "$0"; }
die() { echo "错误: $*" >&2; exit 1; }

while [ "$#" -gt 0 ]; do
  case "$1" in
    -h|--help)      usage; exit 0 ;;
    --host=*)       HOST="${1#*=}" ;;
    --host)         shift; HOST="${1:-}" ;;
    --fallback=*)   FALLBACK="${1#*=}" ;;
    --fallback)     shift; FALLBACK="${1:-}" ;;
    --dest=*)       DEST="${1#*=}" ;;
    --dest)         shift; DEST="${1:-}" ;;
    --retries=*)    RETRIES="${1#*=}" ;;
    --retries)      shift; RETRIES="${1:-}" ;;
    --verify)       VERIFY=1 ;;
    --no-verify)    VERIFY=0 ;;
    -*)             echo "错误: 未知参数 $1" >&2; usage >&2; exit 2 ;;
    *)              SRC="$1" ;;
  esac
  shift
done

[ -n "$HOST" ] || die "--host 必填，例如 go2-edu-1@192.168.5.14"
[ -n "$SRC" ] || die "缺少远端 bag 路径"
[[ "$RETRIES" =~ ^[1-9][0-9]*$ ]] || die "--retries 需要正整数"
SRC="${SRC%/}"
BASE="$(basename "$SRC")"
[ -n "$BASE" ] || die "远端路径不对: $SRC"
mkdir -p "$DEST"

# 同名附属文件（远端存在才取）
FILES=("$SRC")
for suf in .meta.txt .record.log .launch.log; do
  FILES+=("$SRC$suf")
done

rsync_one() {
  local host="$1" f="$2"
  rsync --append-verify --partial --inplace --timeout=180 --progress \
    -e "ssh $SSH_OPTS" "$host:$f" "$DEST/"
}

echo "=== 拉取 bag ==="
echo "host   : $HOST${FALLBACK:+ (fallback $FALLBACK)}"
echo "src    : $SRC"
echo "dest   : $DEST"
echo

USED_HOST=""
for host in "$HOST" ${FALLBACK:+"$FALLBACK"}; do
  echo "--- 尝试 $host ---"
  ok_all=1
  for f in "${FILES[@]}"; do
    # 远端文件不存在就跳过（附属日志可能没有）
    if ! ssh $SSH_OPTS "$host" "test -f '$f'"; then
      if [ "$f" = "$SRC" ]; then
        echo "远端缺少 $f"
        ok_all=0
      fi
      continue
    fi
    ok=0
    for try in $(seq 1 "$RETRIES"); do
      echo "[$(date +%T)] $(basename "$f") 第 $try 次"
      if rsync_one "$host" "$f"; then ok=1; break; fi
      sleep 5
    done
    [ "$ok" = 1 ] || { ok_all=0; break; }
  done
  if [ "$ok_all" = 1 ]; then USED_HOST="$host"; break; fi
  echo "经 $host 失败" >&2
done

[ "${ok_all:-0}" = 1 ] || die "多次重试后仍未完成"
echo "=== 传输完成 ==="
ls -lh "$DEST/$BASE"*

if [ "$VERIFY" = 1 ]; then
  echo "=== md5 校验（25 GB 约需几分钟）==="
  remote_md5="$(ssh $SSH_OPTS "$USED_HOST" "md5sum '$SRC'" | awk '{print $1}')"
  local_md5="$(md5sum "$DEST/$BASE" | awk '{print $1}')"
  echo "远端 $remote_md5"
  echo "本地 $local_md5"
  [ "$remote_md5" = "$local_md5" ] || die "md5 不一致！"
  echo "md5 OK"
fi
