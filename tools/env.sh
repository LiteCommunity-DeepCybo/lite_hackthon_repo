#!/usr/bin/env bash
# =============================================================================
# env.sh —— 每个新终端只要一句：source tools/env.sh
# =============================================================================
# 一次配好「工作区 / ROS / DDS 域 / 日志目录」四件事：
#   · LITE_WS        本工作区根目录（由本文件位置推出，没有绝对路径）
#   · ROS_DOMAIN_ID  优先读 tools/domain.env（由 select_domain.sh 生成），
#                    其次读环境变量；两者都没有就报错，避免大家挤在域 0 上
#   · ROS_HOME       指向 lite_ws/roslog/，避免 ~/.ros 权限问题
#   · 顺带摘掉 conda，并把 /opt/ros/jazzy 与 lite_ws/install 载入
#
# 用法（当前终端直接生效）：
#     source tools/env.sh
#
# 在脚本里用：
#     source "$(dirname "$0")/env.sh"
#
# ⚠️ 本文件必须 source，不能直接执行；它没有任何绝对路径。
# =============================================================================

# 1) 仓库根 = tools/ 的上一级；ROS 工作区固定在 <仓库根>/lite_ws
_LITE_TOOLS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LITE_REPO="$(cd "$_LITE_TOOLS_DIR/.." && pwd)"
export LITE_WS="$LITE_REPO/lite_ws"

# 2) 摘掉 conda：它的 protobuf / yaml-cpp 会让构建期 #error、运行期 dlopen 失败
export PATH="$(echo "$PATH" | tr ':' '\n' \
    | grep -v -i miniconda | grep -v -i anaconda | paste -sd: -)"

# 3) DDS 域：先看 tools/domain.env，再看环境变量
if [[ -f "$_LITE_TOOLS_DIR/domain.env" ]]; then
  # shellcheck disable=SC1091
  . "$_LITE_TOOLS_DIR/domain.env"
fi

if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
  cat >&2 <<'EOM'
✗ 还没有设置 ROS_DOMAIN_ID（DDS 域）。

  本机是多组共用，每组必须用**不同的**域，否则会互相看见对方的话题：
    组 1 → 11    组 2 → 12    组 3 → 13    组 4 → 14    组 5 → 15
    组 6 → 16    组 7 → 17    组 8 → 18    组 9 → 19    组 10 → 20

  生成/修改域号（推荐，一次即可，之后所有终端自动读取）：
      ./tools/select_domain.sh

  或者本终端临时指定：
      export ROS_DOMAIN_ID=11
      source tools/env.sh
EOM
  return 1 2>/dev/null || exit 1
fi

# 4) ROS 日志目录：放工作区下，避免 ~/.ros 权限问题；不设可能静默退出
export ROS_HOME="${ROS_HOME:-$LITE_WS/roslog}"
mkdir -p "$ROS_HOME"

# 5) 载入 ROS 与工作区（顺序不能反）
#    ROS 的 setup.bash 里引用了未定义变量，开 set -u 的脚本会被判错，先关掉
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "$LITE_WS/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$LITE_WS/install/setup.bash"
fi
set -u

# 6) 统一的提示头（脚本里可以调用 _lite_env_report）
_lite_env_report() {
  echo "  仓库         : $LITE_REPO"
  echo "  ROS 工作区   : $LITE_WS"
  echo "  ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
  echo "  ROS_HOME     : $ROS_HOME"
  echo "  ROS 发行版    : ${ROS_DISTRO:-未载入}"
}
