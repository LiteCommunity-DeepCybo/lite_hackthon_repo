#!/usr/bin/env bash
# =============================================================================
# check_deps.sh —— 依赖自检（install_deps.sh 之后跑）
# =============================================================================
# 逐项检查「装完依赖之后该有的东西」，缺什么就明确说缺什么、怎么补。
# 只有全部 ✓ 才退出码 0；! 是可忽略的提醒，不算失败。
#
# 用法：
#     ./tools/check_deps.sh
# =============================================================================
set -uo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_SETUP=/opt/ros/jazzy/setup.bash
PINOCCHIO_LIBDIR="${WORKSPACE}/third_party/pinocchio-4.0.0/opt/ros/jazzy/lib/x86_64-linux-gnu"

FAIL=0
ok()   { printf '  ✓ %s\n' "$*"; }
bad()  { printf '  ✗ %s\n' "$*"; FAIL=$((FAIL + 1)); }
warn() { printf '  ! %s\n' "$*"; }

# ROS 的 setup.bash 与 set -u 不兼容
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

echo "============================================================"
echo " 依赖自检"
echo " 工作空间：$WORKSPACE"
echo "============================================================"

# ---------------------------------------------------------------------------
# 1) 操作系统与 ROS
# ---------------------------------------------------------------------------
echo
echo "[1/6] 操作系统 / ROS"
if [[ -f /etc/os-release ]]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  case "${VERSION_ID:-}" in
    24.04) ok "Ubuntu $VERSION_ID（$PRETTY_NAME）" ;;
    *)     bad "Ubuntu ${VERSION_ID:-未知} —— 本包以 24.04 + Jazzy 验证" ;;
  esac
fi
if [[ -f "$ROS_SETUP" ]]; then
  ok "ROS 2 Jazzy 已安装（/opt/ros/jazzy）"
else
  bad "没找到 $ROS_SETUP —— 需要先装 ROS 2 Jazzy"
fi
quiet_source "$ROS_SETUP"
if [[ "${ROS_DISTRO:-}" == "jazzy" ]]; then
  ok "ROS 环境已载入（ROS_DISTRO=jazzy）"
else
  bad "载入 $ROS_SETUP 后 ROS_DISTRO 不是 jazzy"
fi
echo "  Python: $(/usr/bin/python3 -V 2>&1)（必须用系统 python）"

# ---------------------------------------------------------------------------
# 2) ROS 软件包（按包名逐个查，缺哪个写哪个）
# ---------------------------------------------------------------------------
echo
echo "[2/6] ROS 2 软件包"
# 已有 Jazzy 的机器可以按需安装组件，无需额外安装 desktop 元包。
PKGS="
controller_manager
controller_interface
hardware_interface
joint_state_broadcaster
forward_command_controller
joint_trajectory_controller
realtime_tools
moveit_core
moveit_msgs
moveit_kinematics
pick_ik
srdfdom
orocos_kdl_vendor
kdl_parser
pinocchio
pluginlib
rviz2
xacro
robot_state_publisher
joint_state_publisher
joint_state_publisher_gui
rosidl_default_generators
rosidl_default_runtime
ament_lint_auto
ament_cmake_gtest
moveit_configs_utils
moveit_ros_move_group
moveit_planners
moveit_simple_controller_manager
moveit_ros_visualization
moveit_setup_assistant
cv_bridge
image_transport
image_transport_plugins
camera_info_manager
tf2_geometry_msgs
shape_msgs
"
MISSING=""
COUNT=0
for p in $PKGS; do
  COUNT=$((COUNT + 1))
  ros2 pkg prefix "$p" >/dev/null 2>&1 || MISSING="$MISSING $p"
done
if [[ -z "$MISSING" ]]; then
  ok "全部 $COUNT 个 ROS 包就位"
else
  bad "缺少 ROS 包:$MISSING"
  echo "     补装：./tools/install_deps.sh（rosdep install 会按 package.xml 装齐）"
fi

# ---------------------------------------------------------------------------
# 3) 系统库 / 编译链
# ---------------------------------------------------------------------------
echo
echo "[3/6] 系统库 / 编译链"
if dpkg -l libyaml-cpp-dev >/dev/null 2>&1; then
  YV="$(dpkg -l libyaml-cpp-dev | awk '/^ii/{print $3}')"
  case "$YV" in
    0.8*) ok "yaml-cpp $YV" ;;
    *)    bad "yaml-cpp 是 $YV，需要 0.8.x（0.7 缺 yaml-cpp::yaml-cpp 目标）" ;;
  esac
else
  bad "没装 libyaml-cpp-dev"
fi
[[ -f /usr/include/eigen3/Eigen/Core ]] \
  && ok "Eigen 头文件" || bad "缺 Eigen 头文件（libeigen3-dev）"
if [[ -f /usr/include/curl/curl.h || -f /usr/include/x86_64-linux-gnu/curl/curl.h ]]; then
  ok "curl 头文件"
else
  bad "缺 curl 头文件（libcurl4-openssl-dev）"
fi
[[ -f /usr/include/zlib.h ]] \
  && ok "zlib 头文件" || bad "缺 zlib 头文件（zlib1g-dev）"
command -v cmake   >/dev/null && ok "$(cmake --version | head -1)"   || bad "缺 cmake"
command -v g++     >/dev/null && ok "$(g++ --version | head -1)"     || bad "缺 g++（build-essential）"
command -v colcon  >/dev/null && ok "colcon 可用"                    || bad "缺 colcon（python3-colcon-common-extensions）"
command -v git     >/dev/null && ok "git 可用"                       || bad "缺 git"
command -v ip      >/dev/null && ok "ip 可用（iproute2）"            || bad "缺 iproute2"

# ---------------------------------------------------------------------------
# 4) pinocchio 兼容层
# ---------------------------------------------------------------------------
echo
echo "[4/6] pinocchio 兼容层"
if dpkg -l ros-jazzy-pinocchio >/dev/null 2>&1; then
  PV="$(dpkg -l ros-jazzy-pinocchio | awk '/^ii/{print $3}' | cut -d- -f1)"
  ok "系统 ros-jazzy-pinocchio $PV"
  case "$PV" in
    4.1*) warn "系统是 4.1.0，预编译库链接的是 4.0.0 —— 由下面的兼容层补齐（正常情况下不影响运行）" ;;
    4.0*) ok "系统版本与预编译库一致，兼容层其实可以不用" ;;
    *)    warn "系统版本 $PV 不在验证过的 4.0/4.1 范围内" ;;
  esac
fi
if [[ -f "$PINOCCHIO_LIBDIR/libpinocchio_default.so.4.0.0" ]]; then
  ok "third_party/pinocchio-4.0.0 已就位"
else
  bad "缺 third_party/pinocchio-4.0.0 —— 跑 ./tools/setup_pinocchio_compat.sh（会从 ROS 快照源取回）"
fi
LINKED=0
for pkgdir in lite_move_controller lite_controller; do
  lib="${WORKSPACE}/lite_ws/install/${pkgdir}/lib"
  [[ -d "$lib" ]] || continue
  LINKED=1
  for comp in default parsers collision visualizers; do
    l="$lib/libpinocchio_${comp}.so.4.0.0"
    if [[ -e "$l" && -e "$(readlink -f "$l")" ]]; then
      :
    else
      bad "缺软链 $l —— 跑 ./tools/setup_pinocchio_compat.sh"
    fi
  done
done
if (( LINKED )); then
  ok "lite_ws/install 下的 SONAME 软链已建立"
else
  warn "还没构建（lite_ws/install 不存在），构建后再跑一次本脚本检查软链"
fi

# ---------------------------------------------------------------------------
# 5) Python 运行库
# ---------------------------------------------------------------------------
echo
echo "[5/6] Python 运行库"
if /usr/bin/python3 - <<'PY' >/dev/null 2>&1
import yaml, pytest  # noqa: F401
PY
then
  ok "yaml / pytest 可导入"
else
  bad "缺 python3-yaml 或 python3-pytest（跑 ./tools/install_deps.sh）"
fi

# ---------------------------------------------------------------------------
# 6) CAN 工具（真机才用得到，缺了不算失败）
# ---------------------------------------------------------------------------
echo
echo "[6/6] CAN（真机才需要）"
if command -v candump >/dev/null 2>&1; then
  ok "can-utils 可用（candump / cansend）"
else
  warn "没装 can-utils（排查总线时很有用）：sudo apt install -y can-utils"
fi
if lsmod 2>/dev/null | grep -q gs_usb; then
  ok "gs_usb 内核模块已加载"
else
  warn "gs_usb 未加载：插上 USB-CAN 适配器后一般会自动加载"
fi
if ip -br link 2>/dev/null | grep -qE '^can[0-9]+'; then
  ip -br link | grep -E '^can[0-9]+' | sed 's/^/     /'
else
  warn "当前没有 canX 接口（没插硬件时正常）"
fi

# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
echo
echo "============================================================"
if [[ "$FAIL" -eq 0 ]]; then
  echo " ✓ 依赖自检全部通过"
  echo
  echo " 下一步："
  echo "     ./tools/build.sh        # colcon build + pinocchio 兼容层"
  echo "     ./tools/check_build.sh  # 构建结果自检"
  exit 0
else
  echo " ✗ 有 $FAIL 项未通过，按上面的提示补装后重跑："
  echo "     ./tools/check_deps.sh"
  exit 1
fi
