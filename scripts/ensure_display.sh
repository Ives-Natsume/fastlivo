#!/usr/bin/env bash
# ============================================================================
# 供其它脚本 source：确保 DISPLAY/XAUTHORITY 可用。
#
# 场景：
#   - 本地图形终端：DISPLAY 已设置，直接通过。
#   - SSH 登录（没有 ssh -X）：DISPLAY 为空；尝试复用本机已登录的图形会话
#     （例如物理显示器上的 :1），这样 RViz 会显示在本机屏幕上。
#   - 完全没有图形会话：返回 1，调用方应关闭 RViz，避免 Qt abort（exit -6）。
# ============================================================================

ensure_display() {
  local uid d auth
  uid="$(id -u)"

  # 已有 DISPLAY 时先验证；xdpyinfo 不存在则直接信任
  if [ -n "${DISPLAY:-}" ]; then
    if ! command -v xdpyinfo >/dev/null 2>&1 || xdpyinfo >/dev/null 2>&1; then
      return 0
    fi
  fi

  # 从 who 里找本机图形会话（如 go2-edu-1 :1），再兜底 :1 / :0
  local displays
  displays="$(who 2>/dev/null | awk '$2 ~ /^:[0-9]+$/ {print $2}' | sort -u)"
  for d in $displays :1 :0; do
    [ -S "/tmp/.X11-unix/X${d#:}" ] || continue
    for auth in "/run/user/$uid/gdm/Xauthority" "$HOME/.Xauthority"; do
      [ -r "$auth" ] || continue
      if DISPLAY="$d" XAUTHORITY="$auth" xdpyinfo >/dev/null 2>&1; then
        export DISPLAY="$d" XAUTHORITY="$auth"
        return 0
      fi
    done
  done
  return 1
}
