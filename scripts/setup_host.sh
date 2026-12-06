#!/usr/bin/env bash
# ============================================================================
# 新机器一次性环境准备：apt 依赖 + 本地 Sophus（从 ros-noetic-sophus deb 解包）
#
# 用法:
#   ./scripts/setup_host.sh              # 安装依赖 + 生成 thirdparty/sophus
#   ./scripts/setup_host.sh --skip-apt   # 只生成 Sophus
#   ./scripts/setup_host.sh --force      # 强制重建 thirdparty/sophus
#
# 为什么不用 `git checkout a621ff`：
#   FAST-LIVO2 上游要求非模板版 Sophus，但 strasdat/Sophus 已重写历史，
#   旧提交取不到。这里统一用 ROS Noetic 源里的 Sophus 1.2.1（header-only），
#   并由本脚本从 deb 解包生成，保证任何机器上都可复现。
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SOPHUS="$WS/thirdparty/sophus"
INSTALL="$SOPHUS/install"

FORCE=0
SKIP_APT=0
for a in "$@"; do
  case "$a" in
    --force)    FORCE=1 ;;
    --skip-apt) SKIP_APT=1 ;;
    -h|--help)  sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "未知参数: $a" >&2; exit 2 ;;
  esac
done

echo "=== 环境 ==="
echo "workspace : $WS"
echo "arch      : $(dpkg --print-architecture)"
echo "ros       : ${ROS_DISTRO:-<未 source>}"
if [ -f /etc/nv_tegra_release ]; then
  echo "platform  : $(head -1 /etc/nv_tegra_release)"
else
  echo "platform  : $(. /etc/os-release && echo "$PRETTY_NAME")"
fi

if [ "$SKIP_APT" = 0 ]; then
  echo
  echo "=== 安装 apt 依赖 ==="
  sudo apt-get update -qq
  sudo apt-get install -y --no-install-recommends \
    build-essential cmake git x11-utils \
    ros-noetic-ros-base \
    ros-noetic-rosbash \
    python3-rosdep \
    ros-noetic-realsense2-camera \
    ros-noetic-librealsense2 \
    ros-noetic-ddynamic-reconfigure \
    ros-noetic-pcl-ros \
    ros-noetic-eigen-conversions \
    ros-noetic-cv-bridge \
    ros-noetic-image-transport \
    python3-yaml
  echo
  echo "提示：同步板串口需要 dialout 权限（重新登录生效）"
  echo "  sudo usermod -aG dialout \$USER"
fi

echo
echo "=== Sophus 1.2.1 (from ros-noetic-sophus deb) ==="
if [ -f "$INSTALL/include/sophus/se3.hpp" ] && [ "$FORCE" = 0 ]; then
  echo "已存在: $INSTALL （用 --force 重建）"
else
  TMP="$(mktemp -d)"
  trap 'rm -rf "$TMP"' EXIT
  ( cd "$TMP" && apt-get download ros-noetic-sophus >/dev/null )
  DEB="$(ls "$TMP"/ros-noetic-sophus_*.deb | head -1)"
  echo "deb: $(basename "$DEB")"
  dpkg-deb -x "$DEB" "$TMP/x"
  # ros-noetic-* 的 deb 解包在 opt/ros/noetic 下；兼容其它布局
  SRC=""
  for base in "$TMP/x/opt/ros/noetic" "$TMP/x/usr"; do
    if [ -d "$base/include/sophus" ]; then SRC="$base"; break; fi
  done
  if [ -z "$SRC" ]; then
    echo "错误: deb 里没找到 include/sophus" >&2
    exit 1
  fi
  echo "deb 布局: ${SRC#$TMP/x}"
  rm -rf "$INSTALL"
  mkdir -p "$INSTALL"
  cp -a "$SRC/include" "$INSTALL/include"
  if [ -d "$SRC/share/sophus" ]; then cp -a "$SRC/share" "$INSTALL/share"; fi

  cat > "$INSTALL/include/sophus/se3.h" <<'EOF'
// Compatibility shim: FAST-LIVO2/rpg_vikit expect the old non-templated
// Sophus API (sophus/se3.h, global type SE3). The ROS Noetic package ships
// the templated header-only version (sophus/se3.hpp, SE3d).
#pragma once
#include <sophus/se3.hpp>
using SE3 = Sophus::SE3d;
EOF

  echo "安装到: $INSTALL"
fi

echo
echo "=== 校验 ==="
for f in include/sophus/se3.hpp include/sophus/se3.h share/sophus/cmake/SophusConfig.cmake; do
  [ -e "$INSTALL/$f" ] && echo "  OK  $f" || { echo "  MISSING $f" >&2; exit 1; }
done

echo
echo "完成。下一步："
echo "  ./scripts/build.sh"
