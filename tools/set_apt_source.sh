#!/usr/bin/env bash
# =============================================================================
# set_apt_source.sh —— 把系统 apt 源固定为指定的镜像（不再测速/不再自动切换）
# =============================================================================
# 只做一件事：备份 /etc/apt/sources.list.d/ubuntu.sources，然后写入固定内容。
# 之后 install_deps.sh 等脚本**不再改动系统源**，直接使用这里写好的源。
#
# 默认 dry-run（只打印将要写入的内容）；加 --apply 才真正落盘（需要 root）。
#
# 用法：
#   ./tools/set_apt_source.sh              # 只看
#   sudo ./tools/set_apt_source.sh --apply # 备份并写入
#   sudo ./tools/set_apt_source.sh --apply --ros   # 顺带把 ROS 源也写成中科大
# =============================================================================
set -uo pipefail

SOURCES=/etc/apt/sources.list.d/ubuntu.sources
ROS_LIST=/etc/apt/sources.list.d/ros2.list
ROS_MIRROR="https://mirrors.ustc.edu.cn/ros2/ubuntu"

APPLY=0
DO_ROS=0
QUIET=0

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (($#)); do
  case "$1" in
    --apply) APPLY=1 ;;
    --ros)   DO_ROS=1 ;;
    --quiet) QUIET=1 ;;
    -h|--help) usage; exit 0 ;;
    *) printf '✗ 未知参数：%s（--help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

content() {
  cat <<'EOF'
Types: deb
URIs: http://mirrors.ustc.edu.cn/ubuntu/
Suites: noble noble-updates noble-security
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
}

if (( ! QUIET )); then
  echo "目标文件 : $SOURCES"
  echo "备份到   : $SOURCES.bak"
  echo
fi

if (( ! APPLY )); then
  echo "== dry-run：将写入以下内容（未修改文件）=="
  content
  (( DO_ROS )) && { echo; echo "== 同时写入 $ROS_LIST =="; \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] $ROS_MIRROR noble main"; }
  echo
  echo "确认执行：sudo $0 --apply$([ "$DO_ROS" = 1 ] && echo ' --ros')"
  exit 0
fi

if (( EUID != 0 )); then
  echo "✗ --apply 需要 root：sudo $0 --apply" >&2
  exit 1
fi

[[ -d "$(dirname "$SOURCES")" ]] || { echo "✗ 目录不存在：$(dirname "$SOURCES")" >&2; exit 1; }

# 备份（固定名 .bak，覆盖前保留一份旧的 .bak 以免丢失上一版）
if [[ -f "$SOURCES" ]]; then
  [[ -f "$SOURCES.bak" ]] && cp -a "$SOURCES.bak" "$SOURCES.bak.$(date +%Y%m%d-%H%M%S)" 2>/dev/null || true
  cp -a "$SOURCES" "$SOURCES.bak" || { echo "✗ 备份失败：$SOURCES.bak" >&2; exit 1; }
  echo "✓ 已备份到 $SOURCES.bak"
else
  echo "· $SOURCES 不存在，直接创建"
fi

content > "$SOURCES"
echo "✓ 已写入 $SOURCES"

if (( DO_ROS )); then
  if [[ -f "$ROS_LIST" ]]; then
    cp -a "$ROS_LIST" "$ROS_LIST.bak" 2>/dev/null || true
  fi
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] $ROS_MIRROR noble main" > "$ROS_LIST"
  echo "✓ 已写入 $ROS_LIST"
fi

if (( ! QUIET )); then
  echo
  echo "== apt-get update =="
  apt-get update -q || echo "! apt-get update 失败，可用 $SOURCES.bak 回滚"
fi
