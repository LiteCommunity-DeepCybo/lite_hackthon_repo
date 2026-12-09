#!/usr/bin/env bash
# dsh / 其它 MCP 客户端的 stdio 入口：把当前 bundle 的 lite_calib_agent 起成 MCP 服务。
#
#   <LITE_CALIB_PKG>/scripts/agent_mcp.sh（装到任意目录都可以）
#
# 说明：
#  * ROS 必须在这里 source —— dsh 拉起的进程没有登录 shell 的 ROS 环境；
#  * PYTHONPATH 同时包含本 bundle 与抓取包（LITE_GRASP_PKG，复用板模型/运动学/运动服务客户端）；
#  * 不进 ros2-shield：标定只在被调用时干活，绑 CPU 0-4，避免和桥/运控抢 5-7；
#  * 本服务**不会**另起 motion_service，只复用已在跑的 5599（两套栈并存会互相打架）。
set -eo pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/jazzy/setup.bash >&2
_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
if [ -z "${LITE_WS:-}" ]; then
  _d="$BUNDLE"
  while [ "$_d" != "/" ]; do
    if [ -d "$_d/src" ] && [ -d "$_d/install" ]; then WS="$_d"; break; fi
    _d="$(dirname "$_d")"
  done
  WS="${WS:-$(dirname "$(dirname "$_SELF_DIR")")}"
fi
source "${WS}/install/setup.bash" >&2

# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${WS}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[agent_mcp] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain)" || { echo "[agent_mcp] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
export LITE_CALIB_OUT="${LITE_CALIB_OUT:-$HOME/.calib/raw}"
mkdir -p "$LITE_CALIB_OUT"
export LITE_WS="$WS"
export PYTHONPATH="${BUNDLE}:${LITE_GRASP_PKG:-${WS}/.dsh/skills/lite-grasp}${PYTHONPATH:+:$PYTHONPATH}"

exec taskset -c 0-4 /usr/bin/python3 -m lite_calib_agent.mcp_server "$@"
