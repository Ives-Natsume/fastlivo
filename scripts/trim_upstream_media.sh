#!/usr/bin/env bash
# ============================================================================
# 清掉上游带回来的大体积媒体文件（论文 PDF / 演示图）
#
# 背景：FAST-LIVO2 上游仓库带 Supplementary/LIVO2_supplementary.pdf（19MB）
#       和 pics/ 下的演示照片；本仓库已做历史裁剪（.git 从 115MB 降到 11MB）。
#       但 `git subtree pull` 会把这些文件重新带回来，跑一次本脚本即可清掉。
#
# 用法:
#   ./scripts/trim_upstream_media.sh            # 清 index + 工作区
#   ./scripts/trim_upstream_media.sh --dry-run  # 只列出会被删的文件
#
# 保留：src/FAST-LIVO2/pics/Framework.png（上游 README 引用的框架图）
# ============================================================================
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"

DRY=0
[ "${1:-}" = "--dry-run" ] && DRY=1

mapfile -t victims < <(
  {
    git ls-files 'src/FAST-LIVO2/Supplementary'
    git ls-files 'src/FAST-LIVO2/pics' | grep -v 'Framework\.png$' || true
  } | sort -u
)

if [ "${#victims[@]}" -eq 0 ]; then
  echo "没有需要清理的文件。"
  exit 0
fi

echo "将移除 ${#victims[@]} 个文件:"
printf '  %s\n' "${victims[@]}"
[ "$DRY" = 1 ] && exit 0

git rm -q --cached --ignore-unmatch -- "${victims[@]}"
for f in "${victims[@]}"; do
  [ -e "$f" ] && rm -f "$f"
done
rmdir src/FAST-LIVO2/Supplementary 2>/dev/null || true

echo
echo "已从索引和工作区删除。提交:"
echo "  git commit -m 'chore: 清理上游媒体文件（论文 PDF / 演示图）'"
