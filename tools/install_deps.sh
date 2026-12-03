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
#   ./tools/install_deps.sh --install-ros    # 机器上还没有 ROS 2 Jazzy 时，先装它再装依赖
#   ./tools/install_deps.sh --dry-run        # 只打印将执行的动作，不改系统
#   ./tools/install_deps.sh --skip-checksum  # 跳过第 1 步（改动过归档文件时用）
#
# 装完的下一步：
#   PATH=/usr/bin:/bin:$PATH colcon build --base-paths src
#   ./tools/setup_pinocchio_compat.sh
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
EXTRA_PKGS=(build-essential cmake git iproute2 can-utils ros-jazzy-realsense2-camera)

DRY_RUN=0
SKIP_CHECKSUM=0
INSTALL_ROS=0
ROS_MIRROR="${ROS_MIRROR:-https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu}"

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

for arg in "$@"; do
  case "$arg" in
    --dry-run)        DRY_RUN=1 ;;
    --install-ros)    INSTALL_ROS=1 ;;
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
# ROS 2 Jazzy 的安装 / 指引（新机器上常常还没有）
# ---------------------------------------------------------------------------
ros_help() {
  cat >&2 <<EOM
✗ 这台机器上没有 ROS 2 Jazzy（找不到 $ROS_SETUP）。

  两种装法，任选其一：

  A. 让本脚本装（需要 root + 网络，约 1.5 GB）：
       ./tools/install_deps.sh --install-ros

  B. 自己装（仅 Ubuntu 24.04 noble 有二进制包，镜像用 TUNA）：
       sudo apt update && sudo apt install -y curl gnupg
       sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \\
         -o /usr/share/keyrings/ros-archive-keyring.gpg
       echo "deb [arch=\$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] $ROS_MIRROR noble main" \\
         | sudo tee /etc/apt/sources.list.d/ros2.list
       sudo apt update
       sudo apt install -y ros-jazzy-desktop ros-dev-tools
       sudo rosdep init && rosdep update

  换个镜像可设 ROS_MIRROR，例如 ROS_MIRROR=https://packages.ros.org/ros2/ubuntu
EOM
}

install_ros() {
  local codename list=/etc/apt/sources.list.d/ros2.list
  codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}")"
  if [[ "$codename" != "noble" ]]; then
    fail "ROS 2 Jazzy 只有 noble(24.04) 的二进制包，当前系统是 ${codename:-未知} —— 请换 Ubuntu 24.04，或自行源码编译 ROS"
  fi

  if (( DRY_RUN )); then
    section "0/4 安装 ROS 2 Jazzy（dry-run）"
    info "将添加源：$ROS_MIRROR noble main"
    info "将执行：apt-get update && apt-get install ros-jazzy-desktop ros-dev-tools"
    info "将执行：rosdep init（缺省时）&& rosdep update"
    info "dry-run 到此结束：没有 ROS 时后续 3 步无从模拟，跳过"
    exit 0
  fi

  section "0/4 安装 ROS 2 Jazzy（$ROS_MIRROR）"
  $SUDO apt-get update
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y curl gnupg
  if [[ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]]; then
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      | $SUDO tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
  fi
  if ! grep -qs "$ROS_MIRROR" "$list" 2>/dev/null; then
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] $ROS_MIRROR noble main" \
      | $SUDO tee "$list" >/dev/null
  fi
  $SUDO apt-get update
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y ros-jazzy-desktop ros-dev-tools \
    || fail "ROS 2 Jazzy 安装失败 —— 检查网络与 $ROS_MIRROR 是否可访问"
  quiet_source "$ROS_SETUP"
  [[ -n "${ROS_DISTRO:-}" ]] || fail "装完了但 $ROS_SETUP 仍不可用"
  if [[ ! -d /etc/ros/rosdep/sources.list.d ]]; then
    $SUDO rosdep init || true
  fi
  rosdep update || fail "rosdep update 失败 —— 检查网络"
  info "ROS 2 Jazzy 已就绪（ROS_DISTRO=$ROS_DISTRO）"
}

# ---------------------------------------------------------------------------
# 前置检查
# ---------------------------------------------------------------------------
section "前置检查"
cd "$WORKSPACE"
info "工作空间：$WORKSPACE"

SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
  command -v sudo >/dev/null 2>&1 || fail "需要 root 权限安装软件包，但本机没有 sudo"
  SUDO="sudo"
fi
(( DRY_RUN )) && SUDO=""

if [[ ! -f "$ROS_SETUP" ]]; then
  if (( INSTALL_ROS )); then
    install_ros
  else
    ros_help
    fail "没有 ROS 2 Jazzy —— 先按上面的方法装，或加 --install-ros 让本脚本装"
  fi
fi

command -v rosdep >/dev/null 2>&1 || fail "找不到 rosdep —— ROS 安装不完整（缺 python3-rosdep）"
command -v sha256sum >/dev/null 2>&1 || fail "找不到 sha256sum（coreutils 缺失？）"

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
info "  ./tools/check_deps.sh      # 依赖自检"
info "  ./tools/build.sh           # colcon build + pinocchio 兼容层"
info "  ./tools/check_build.sh     # 构建结果自检"
info "  ./tools/select_domain.sh   # 只需一次：选本组 DDS 域号（10 个组）"
info "  source tools/env.sh        # 每个新终端都只要这一句"
