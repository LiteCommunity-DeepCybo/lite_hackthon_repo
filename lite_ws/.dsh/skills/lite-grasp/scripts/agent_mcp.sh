#!/usr/bin/env bash
# dsh / 其它 MCP 客户端 的 stdio 入口：把**当前 bundle** 里的 lite_grasp_agent 起成 MCP 服务。
#
# 用法（一般由 dsh 的 cordis.patch.yml 直接调用，不用手敲）：
#   <LITE_GRASP_PKG>/scripts/agent_mcp.sh（装到任意目录都可以）
#
# 说明：
#  * ROS 环境必须在这里 source——dsh 拉起的进程没有登录 shell 的 ROS 环境；
#  * PYTHONPATH 取脚本所在目录的上一级，所以两份 bundle 各自独立、互不串味；
#  * 不进 ros2-shield：MCP 服务只在被调用时干活，不需要隔离核，
#    也避免和 lite_bridge/运控 抢 CPU（同 lite_robot_mcp 的做法，绑 CPU 0-4）。
set -eo pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/jazzy/setup.bash >&2
_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
WS="${LITE_WS:-$(dirname "$(dirname "$_SELF_DIR")")}"
source "${WS}/install/setup.bash" >&2

# S100：域 42（与本机起栈脚本一致）；输出走 /userdata；DA 是 X5 BPU 专用，关掉
# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${WS}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[agent_mcp] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain)" || { echo "[agent_mcp] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
export LITE_GRASP_OUT="${LITE_GRASP_OUT:-/userdata/grasp_runs}"
export LITE_DA_PROBE="${LITE_DA_PROBE:-0}"
# AGENTS §11：S100 运动下发默认走 lite_mcp_server（30 Hz，MCP 8765）
export LITE_MOTION_PORT="${LITE_MOTION_PORT:-mcp}"

# 视觉语义 API（云端多模态）：endpoint/model 从 config/vision.env 读；
# key 只从环境变量或 config/vision.env.local 来，不入库
if [ -f "$BUNDLE/config/vision.env" ]; then
    set -a; . "$BUNDLE/config/vision.env"; set +a
fi
if [ -f "$BUNDLE/config/vision.env.local" ]; then
    set -a; . "$BUNDLE/config/vision.env.local"; set +a
fi
export PYTHONPATH="${BUNDLE}${PYTHONPATH:+:$PYTHONPATH}"

# 绑核自适应（SKILL §0.6）：先导出四类角色（后续 stack.up() 直接用同一套），
# 再把自己钉到 flow 角色；显式 LITE_TASKSET 优先。
_layout="$(/usr/bin/python3 -m lite_grasp_agent.cpu_layout --export 2>/dev/null || true)"
if [ -n "$_layout" ]; then eval "$_layout"; fi
exec taskset -c "${LITE_TASKSET:-0}" \
    /usr/bin/python3 -m lite_grasp_agent.mcp_server "$@"
