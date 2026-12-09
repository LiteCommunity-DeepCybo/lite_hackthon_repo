#!/usr/bin/env bash
# 与 run_grab_flow.sh 相同的环境（source ROS / PYTHONPATH / 绑核），但允许跑任意脚本。
# 用于一次性测量/诊断脚本；标准抓取流程仍走 run_grab_flow.sh。
set -eo pipefail

_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
_PKG_DEF="$(dirname "$_SELF_DIR")"
_find_ws() { local d="$1"; while [ "$d" != "/" ] && [ -n "$d" ]; do
    [ -d "$d/src" ] && [ -d "$d/install" ] && { printf '%s\n' "$d"; return 0; }; d="$(dirname "$d")"; done; return 1; }
WS="${LITE_WS:-$(_find_ws "$_PKG_DEF" || printf '%s\n' "$_PKG_DEF")}"
PKG="${LITE_GRASP_PKG:-${WS}/.dsh/skills/lite-grasp}"

source /opt/ros/jazzy/setup.bash >&2
source "${WS}/install/setup.bash" >&2

# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${WS}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[run_any] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain)" || { echo "[run_any] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
export LITE_GRASP_OUT="${LITE_GRASP_OUT:-${WS}/grasp_runs}"
export LITE_GRASP_PKG="$PKG"
export PYTHONPATH="${PKG}${PYTHONPATH:+:$PYTHONPATH}"

# 绑核自适应（SKILL §0.5）：先导出四类角色（脚本里若起栈也直接用），
# 再把自己钉到 flow 角色；显式 LITE_TASKSET 优先。
_layout="$(/usr/bin/python3 -m lite_grasp_agent.cpu_layout --export 2>/dev/null || true)"
if [ -n "$_layout" ]; then eval "$_layout"; fi
if [ -n "${LITE_TASKSET:-}" ]; then
  exec taskset -c "$LITE_TASKSET" /usr/bin/python3 "$@"
else
  exec /usr/bin/python3 "$@"
fi
