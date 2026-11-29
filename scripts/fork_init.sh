#!/usr/bin/env bash
# ============================================================================
# 把 src/FAST-LIVO2、src/rpg_vikit 转成 git submodule
#
# 前提：两个目录当前是独立的 git 仓库（分支 team/sophus12，带上游历史），
#       并且你已经在 GitHub/GitLab 建好两个**空**仓库。
#
# 用法:
#   ./scripts/fork_init.sh <FAST-LIVO2 仓库URL> <rpg_vikit 仓库URL>
#
# 例:
#   ./scripts/fork_init.sh git@github.com:yourlab/FAST-LIVO2.git \
#                          git@github.com:yourlab/rpg_vikit.git
#
# 安全性：
#   - 转换前先 `git ls-remote` 确认远端可达、`git push` 成功才动手
#   - 原目录备份在工作区内 .submodule-backup/（不是 /tmp）
#   - 任一步失败会自动恢复目录
# ============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FV_URL="${1:-}"
VK_URL="${2:-}"

if [ -z "$FV_URL" ] || [ -z "$VK_URL" ]; then
  sed -n '2,20p' "$0"
  exit 2
fi

cd "$ROOT"

git rev-parse --git-dir >/dev/null 2>&1 || {
  echo "错误: $ROOT 不是 git 仓库" >&2; exit 1; }

if [ -f .gitmodules ] && grep -q 'src/FAST-LIVO2' .gitmodules; then
  echo "已经是 submodule 布局，无需转换"
  git submodule status
  exit 0
fi

STAMP="$(date +%s)"
BACKUP="$ROOT/.submodule-backup"
mkdir -p "$BACKUP"

restore() {
  local rc=$?
  [ "$rc" -eq 0 ] && return 0
  echo "!! 转换失败（rc=$rc），尝试恢复 ..." >&2
  for name in FAST-LIVO2 rpg_vikit; do
    if [ -d "$BACKUP/$name.$STAMP" ] && [ ! -e "$ROOT/src/$name" ]; then
      mv "$BACKUP/$name.$STAMP" "$ROOT/src/$name"
      echo "   已恢复 src/$name" >&2
    fi
  done
  exit "$rc"
}
trap restore EXIT

convert() {
  local dir="$1" url="$2" name
  name="$(basename "$dir")"

  if [ ! -d "$dir/.git" ]; then
    echo "错误: $dir 不是独立 git 仓库，先按 docs/fork_layout.md 导入" >&2
    return 1
  fi

  echo
  echo "=== [$name] 检查远端 $url ==="
  git -C "$dir" remote get-url origin >/dev/null 2>&1 || git -C "$dir" remote add origin "$url"
  git -C "$dir" remote set-url origin "$url"
  if ! git -C "$dir" ls-remote --heads "$url" >/dev/null 2>&1; then
    echo "错误: 连不上 $url（仓库没建好/权限/网络）" >&2
    return 1
  fi

  echo "=== [$name] push team/sophus12 ==="
  git -C "$dir" push -u origin team/sophus12

  echo "=== [$name] 备份到 .submodule-backup/ 并换成 submodule ==="
  mv "$dir" "$BACKUP/$name.$STAMP"
  # -f: 根仓库 .gitignore 里忽略了这两个目录（独立仓库阶段），必须强制加入索引
  git submodule add -f -b team/sophus12 "$url" "$dir"
  git -C "$dir" checkout -q team/sophus12
}

convert "src/FAST-LIVO2" "$FV_URL"
convert "src/rpg_vikit"  "$VK_URL"

git add .gitmodules src/FAST-LIVO2 src/rpg_vikit

echo
echo "=== 结果 ==="
git submodule status
echo
echo "再提交一次：git commit -m 'build: 改为 submodule 布局'"
echo "原目录备份在 .submodule-backup/*.$STAMP（确认无误后可删）"
