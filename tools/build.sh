#!/usr/bin/env bash
# =============================================================================
# build.sh —— 构建工作区，并接上 pinocchio 兼容层
# =============================================================================
# 三步：
#   1. colcon build --base-paths src（PATH 前置 /usr/bin:/bin，避开 conda 等干扰）
#   2. ./tools/setup_pinocchio_compat.sh（把 4.0.0 的 SONAME 软链进 install/）
#   3. 校验 install/setup.bash 可用
#
# 注意：脚本无法修改你当前终端的变量，所以最后一步「source install/setup.bash」
# 只做校验并打印提示，真正加载需要你在自己的终端里执行。
#
# 用法：
#     ./tools/build.sh                       # Release 构建（推荐）
#     ./tools/build.sh --debug               # Debug 构建
#     ./tools/build.sh --clean               # 先删 build/ install/ 再全量构建
#     ./tools/build.sh --packages-select lite_bridge   # 其余参数透传给 colcon
# =============================================================================
set -uo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
WS="$WORKSPACE/lite_ws"   # colcon 工作区：src/ build/ install/ log/ 都在这里
ROS_SETUP=/opt/ros/jazzy/setup.bash

# ⚠️ 路径必须是纯 ASCII：rosidl 的代码生成在中文/空格路径下会报
#    "list index: 1 out of range (-1, 0)"（rosidl_generate_interfaces.cmake:234），
#    以及 "Target dependency ... .idl does not exist"。这里提前拦住，避免误以为是依赖问题。
if printf '%s' "$WORKSPACE" | LC_ALL=C grep -q '[^ -~]' || [[ "$WORKSPACE" == *" "* ]]; then
  echo "✗ 工作区路径含非 ASCII 字符或空格：" >&2
  echo "    $WORKSPACE" >&2
  echo "" >&2
  echo "  ROS 2 的 rosidl 代码生成不支持非 ASCII 路径（中文目录/空格/特殊符号），" >&2
  echo "  会报 list index: 1 out of range 或 .idl does not exist。" >&2
  echo "" >&2
  echo "  处理：把整个交付目录移到纯 ASCII 路径（例如 ~/lite_ws）后重新构建，" >&2
  echo "        并删除旧的 lite_ws/build、lite_ws/install（缓存里记着旧路径）：" >&2
  echo "          mv \"$WORKSPACE\" ~/lite_ws && cd ~/lite_ws" >&2
  echo "          rm -rf lite_ws/build lite_ws/install && ./tools/build.sh" >&2
  exit 1
fi

BUILD_TYPE="Release"
CLEAN=0
PASSTHRU=()

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (( $# )); do
  case "$1" in
    --debug)  BUILD_TYPE="Debug" ;;
    --clean)  CLEAN=1 ;;
    -h|--help) usage; exit 0 ;;
    *)        PASSTHRU+=("$1") ;;
  esac
  shift
done

quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

[[ -d "$WS/src" ]] || { echo "✗ 找不到 $WS/src" >&2; exit 1; }
cd "$WS" || { echo "✗ 进不去 $WS" >&2; exit 1; }

# 与 README 一致：把系统目录放在最前，避免 conda / 自编译工具链抢同名命令
export PATH="/usr/bin:/bin:$PATH"

echo "============================================================"
echo " 构建工作区"
echo "   仓库     : $WORKSPACE"
echo "   工作区   : $WS"
echo "   构建类型 : $BUILD_TYPE"
[[ "$CLEAN" -eq 1 ]] && echo "   模式     : --clean（先删 lite_ws/build、lite_ws/install）"
echo "============================================================"

# ---------------------------------------------------------------------------
# 0) 前置
# ---------------------------------------------------------------------------
[[ -f "$ROS_SETUP" ]] || { echo "✗ 找不到 $ROS_SETUP —— 先装 ROS 2 Jazzy" >&2; exit 1; }
quiet_source "$ROS_SETUP"
command -v colcon >/dev/null 2>&1 || { echo "✗ 找不到 colcon —— 先跑 ./tools/install_deps.sh" >&2; exit 1; }

if [[ "$CLEAN" -eq 1 ]]; then
  echo
  echo "== 清理 lite_ws/build lite_ws/install =="
  [[ -d "$WS/build"   ]] && rm -rf "$WS/build"   && echo "   已删 lite_ws/build/"
  [[ -d "$WS/install" ]] && rm -rf "$WS/install" && echo "   已删 lite_ws/install/"
fi

# ---------------------------------------------------------------------------
# 1) colcon build
# ---------------------------------------------------------------------------
echo
echo "== 1/3 colcon build =="
colcon build \
  --base-paths src \
  --event-handlers console_cohesion+ \
  --cmake-args "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" \
  "${PASSTHRU[@]+"${PASSTHRU[@]}"}"
RC=$?

if [[ "$RC" -ne 0 ]]; then
  echo
  echo "✗ 构建失败（退出码 $RC）。常见原因："
  echo "   · 依赖没装齐      → ./tools/check_deps.sh"
  echo "   · 残留的旧构建缓存 → ./tools/build.sh --clean"
  echo "   · 多个工作空间叠加 → 确认新终端只 source 这一个 lite_ws/install/setup.bash"
  exit "$RC"
fi

# ---------------------------------------------------------------------------
# 2) pinocchio 兼容层
# ---------------------------------------------------------------------------
echo
echo "== 2/3 pinocchio 兼容层 =="
if [[ -x "$WORKSPACE/tools/setup_pinocchio_compat.sh" ]]; then
  if ! "$WORKSPACE/tools/setup_pinocchio_compat.sh"; then
    echo
    echo "✗ 兼容层建立失败 —— 预编译库会找不到 libpinocchio_*.so.4.0.0。" >&2
    echo "  先确认 third_party/pinocchio-4.0.0 存在（./tools/check_deps.sh 会检查）。" >&2
    exit 1
  fi
else
  echo "✗ 找不到 tools/setup_pinocchio_compat.sh" >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 3) 校验 install/setup.bash
# ---------------------------------------------------------------------------
echo
echo "== 3/3 校验 install/setup.bash =="
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "✗ 没生成 lite_ws/install/setup.bash" >&2
  exit 1
fi
if (
  set +u
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash" >/dev/null 2>&1
  ros2 pkg prefix lite_move_controller >/dev/null 2>&1
); then
  echo "   ✓ lite_ws/install/setup.bash 可用"
else
  echo "✗ lite_ws/install/setup.bash 载入后找不到 lite_move_controller" >&2
  exit 1
fi

echo
echo "============================================================"
echo " ✓ 构建完成。"
echo
echo " 当前终端还要自己执行一次（会一并配好 DDS 域与 ROS_HOME）："
echo "     source $WORKSPACE/tools/env.sh"
echo "   还没选过域就先跑：./tools/select_domain.sh"
echo
echo " 下一步："
echo "     ./tools/check_build.sh      # 构建结果自检"
echo "============================================================"
