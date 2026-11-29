#!/usr/bin/env bash
# ============================================================================
# 把 src/FAST-LIVO2、src/rpg_vikit 转成 git submodule
#
# 前提：两个目录当前是独立的 git 仓库（由 import 脚本建好，分支 team/sophus12），
#       并且你已经在 GitHub/GitLab 建好两个空仓库。
#
# 用法:
#   ./scripts/fork_init.sh <FAST-LIVO2 仓库URL> <rpg_vikit 仓库URL>
#
# 例:
#   ./scripts/fork_init.sh git@github.com:yourlab/FAST-LIVO2.git \
#                          git@github.com:yourlab/rpg_vikit.git
#
# 它做的事（每一步都会打印）：
#   1. 在两个子仓库里加 origin 并 push team/sophus12
#   2. 把原目录改名备份到 /tmp
#   3. git submodule add -b team/sophus12 <url> src/<name>
#   4. 打印 git submodule status
# ============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FV_URL="${1:-}"
VK_URL="${2:-}"

if [ -z "$FV_URL" ] || [ -z "$VK_URL" ]; then
  sed -n '2,22p' "$0"
  exit 2
fi

cd "$ROOT"

if [ -f .gitmodules ] && grep -q 'src/FAST-LIVO2' .gitmodules; then
  echo "已经是 submodule 布局，无需转换" ; git submodule status; exit 0
fi

STAMP="$(date +%s)"
convert() {  # convert <相对路径> <url>
  local dir="$1" url="$2" name
  name="$(basename "$dir")"
  if [ ! -d "$dir/.git" ]; then
    echo "错误: $dir 不是独立 git 仓库，先按 docs/fork_layout.md 导入" >&2
    exit 1
  fi
  echo
  echo "=== [$name] push 到 $url ==="
  ( cd "$dir"
    git remote get-url origin >/dev/null 2>&1 || git remote add origin "$url"
    git remote set-url origin "$url"
    git push -u origin team/sophus12
  )
  echo "=== [$name] 替换为 submodule ==="
  mv "$dir" "/tmp/${name}.pre-submodule.$STAMP"
  # -f: 根仓库 .gitignore 里把这两个目录忽略了（独立仓库阶段），
  #     转成 submodule 时必须强制加入索引
  git submodule add -f -b team/sophus12 "$url" "$dir"
}

convert "src/FAST-LIVO2" "$FV_URL"
convert "src/rpg_vikit"  "$VK_URL"

git add .gitmodules src/FAST-LIVO2 src/rpg_vikit
echo
echo "=== 结果 ==="
git submodule status
echo
echo "再提交一次：git commit -m 'build: 改为 submodule 布局'"
echo "旧目录备份在 /tmp/*.pre-submodule.$STAMP"
