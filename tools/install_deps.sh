#!/usr/bin/env bash
# =============================================================================
# install_deps.sh —— 装齐本工作区构建与运行所需的依赖
# =============================================================================
# 按顺序做四件事：
#   1. 校验归档完整性   sha256sum -c SHA256SUMS --quiet
#   2. 载入 ROS 2 Jazzy  source /opt/ros/jazzy/setup.bash
#   3. 安装 ROS 依赖     rosdep install --from-paths src --ignore-src -r -y
#   4. 补 rosdep 管不到的 apt 包
#                        build-essential cmake git iproute2 can-utils ros-jazzy-realsense2-camera
#
# 第 4 步补的是 rosdep 管不到的部分：
#   · 编译链：build-essential / cmake / git
#   · 配 CAN 与看总线：iproute2（ip）/ can-utils（candump）
#   · RealSense 相机驱动：ros-jazzy-realsense2-camera —— 没有任何 package.xml 声明它，
#     rosdep 不会装，必须显式拉
# 其中 cmake / g++ / ip 多数会随 ros-jazzy-ament-cmake 间接带出来，这里显式列出
# 只是为了不依赖那层细节；can-utils 只影响排查，不影响构建和运行。
#
# 用法：
#   ./tools/install_deps.sh                  # 正常安装
#   ./tools/install_deps.sh --dry-run        # 只打印将执行的动作，不改系统
#   ./tools/install_deps.sh --skip-checksum  # 跳过第 1 步（改动过归档文件时用）
#
# 装完的下一步：
#   PATH=/usr/bin:/bin:$PATH colcon build --base-paths src
#   ./tools/setup_pinocchio_compat.sh
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_SETUP=/opt/ros/jazzy/setup.bash
EXTRA_PKGS=(build-essential cmake git iproute2 can-utils ros-jazzy-realsense2-camera)

DRY_RUN=0
SKIP_CHECKSUM=0

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

for arg in "$@"; do
  case "$arg" in
    --dry-run)        DRY_RUN=1 ;;
    --skip-checksum)  SKIP_CHECKSUM=1 ;;
    -h|--help)        usage; exit 0 ;;
    *) echo "✗ 未知参数：$arg（用 --help 看用法）" >&2; exit 2 ;;
  esac
done

section() { printf '\n== %s ==\n' "$1"; }
info()    { printf '   %s\n' "$1"; }
fail()    { printf '✗ %s\n' "$1" >&2; exit 1; }

# ROS 的 setup.bash 与 set -u 不兼容，静默加载
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

# ---------------------------------------------------------------------------
# 前置检查
# ---------------------------------------------------------------------------
section "前置检查"
cd "$WORKSPACE"
info "工作空间：$WORKSPACE"

[[ -f "$ROS_SETUP" ]] || fail "找不到 $ROS_SETUP —— 本包要求 Ubuntu 24.04 + ROS 2 Jazzy"
command -v rosdep >/dev/null 2>&1 || fail "找不到 rosdep —— 先装 ROS 2 Jazzy 自带的 python3-rosdep"
command -v sha256sum >/dev/null 2>&1 || fail "找不到 sha256sum（coreutils 缺失？）"

SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
  command -v sudo >/dev/null 2>&1 || fail "需要 root 权限安装软件包，但本机没有 sudo"
  SUDO="sudo"
fi
(( DRY_RUN )) && SUDO=""
info "ROS 环境：$ROS_SETUP"
info "特权命令：${SUDO:-（无需 sudo）}"
(( DRY_RUN )) && info "模式：--dry-run（只打印，不实际安装）"

# ---------------------------------------------------------------------------
# 1) 归档完整性
# ---------------------------------------------------------------------------
section "1/4 校验归档 (SHA256SUMS)"
if (( SKIP_CHECKSUM )); then
  info "已按 --skip-checksum 跳过"
else
  if sha256sum -c SHA256SUMS --quiet; then
    info "全部文件与清单一致"
  else
    fail "归档校验失败（见上方输出）—— 文件被改动或缺失；确认无误可加 --skip-checksum"
  fi
fi

# ---------------------------------------------------------------------------
# 2) ROS 环境
# ---------------------------------------------------------------------------
section "2/4 载入 ROS 2 Jazzy"
quiet_source "$ROS_SETUP"
[[ -n "${ROS_DISTRO:-}" ]] || fail "加载 $ROS_SETUP 后 ROS_DISTRO 仍为空"
info "ROS_DISTRO=$ROS_DISTRO"

# ---------------------------------------------------------------------------
# 3) ROS 依赖
# ---------------------------------------------------------------------------
section "3/4 rosdep install"
ROSDEP_ARGS=(install --from-paths src --ignore-src -r -y)
(( DRY_RUN )) && ROSDEP_ARGS+=(-s)

# ament_python / robstride_hardware 在 rosdep 库里没有定义，-r 会跳过并继续
if ! rosdep "${ROSDEP_ARGS[@]}"; then
  fail "rosdep 执行失败 —— 若提示没有 rosdep 数据库，先跑：sudo rosdep init && rosdep update"
fi
info "rosdep 处理完毕"

# ---------------------------------------------------------------------------
# 4) 非 ROS 依赖
# ---------------------------------------------------------------------------
section "4/4 补充依赖（系统工具 + RealSense 驱动）"
APT_ARGS=(install -y "${EXTRA_PKGS[@]}")
(( DRY_RUN )) && APT_ARGS=(install -s "${EXTRA_PKGS[@]}")
info "包：${EXTRA_PKGS[*]}"

if ! $SUDO env DEBIAN_FRONTEND=noninteractive apt-get "${APT_ARGS[@]}"; then
  fail "apt-get 安装失败 —— 若是索引过期，先跑：${SUDO:-} apt-get update；若是 sudo 需要终端，请在交互终端里执行本脚本"
fi

# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
section "完成"
info "依赖已就绪。下一步："
info "  PATH=/usr/bin:/bin:\$PATH colcon build --base-paths src"
info "  ./tools/setup_pinocchio_compat.sh"
info "  source install/setup.bash"
