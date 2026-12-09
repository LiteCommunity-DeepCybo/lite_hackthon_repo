#!/usr/bin/env bash
_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
_PKG_DEF="$(dirname "$_SELF_DIR")"
_find_ws() { local d="$1"; while [ "$d" != "/" ] && [ -n "$d" ]; do
    [ -d "$d/src" ] && [ -d "$d/install" ] && { printf '%s\n' "$d"; return 0; }; d="$(dirname "$d")"; done; return 1; }
WS="${LITE_WS:-$(_find_ws "$_PKG_DEF" || printf '%s\n' "$_PKG_DEF")}"
export LITE_WS="$WS"

# 运动下发端口切换：motion_service(TCP 5599) ←→ motion_server(MCP 8765)
#
# 为什么必须用脚本切：**两个服务是同一个话题的写者**。同时活着时
# motion_service 的 50 Hz "保持当前"会把 motion_server 的 30 Hz 新目标盖掉，
# 表现是"指令 60 mm、实测 0.2 mm、运控日志 Δmax=0.000"（2026-11-23 实测）。
#
# 用法：
#   switch_motion_port.sh status      只读：两边进程/端口/运控状态
#   switch_motion_port.sh to-mcp      停旧 → 起新（不 arm，不发任何运动指令）
#   switch_motion_port.sh to-legacy   停新 → 起旧
#   switch_motion_port.sh verify      验收：单写者 + 端口 + armed=false + 运控状态
#
# ⚠️ 动臂前请确保已按 AGENTS §9 把臂放到安全位（demo 或 z>0.6）；
#    本脚本只切进程，**不移动机械臂**。
# 注意：**先 source 再 set -u**。ROS 的 setup.bash 里有未定义变量，
# 在 `set -u` 下 source 会以 "unbound variable" 直接退出（实测脚本静默无输出）。
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source "${LITE_WS}/install/setup.bash" >/dev/null 2>&1
set -uo pipefail
WS="${LITE_WS}"
PKG="${LITE_GRASP_PKG:-${WS}/.dsh/skills/lite-grasp}"
OUT="${LITE_GRASP_OUT:-${WS}/grasp_runs}"
# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${LITE_WS}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[switch_motion_port] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain)" || { echo "[switch_motion_port] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
MSVC_PID_PAT='lite_grasp_agent.motion_service'
MSVR_PID_PAT='lib/lite_mcp_server/motion_server'
MSVR_LAUNCH_PAT='ros2 launch lite_mcp_server motion_server.launch.py'
MCP_URL="${LITE_MOTION_URL:-http://127.0.0.1:8765/mcp}"
LOG=/tmp/motion_server.log

pids_of() {  # $1=pattern  → 打印 pid 列表（排除自身与 shell 父进程）
  local pat="$1" me=$$
  ps -eo pid=,cmd= | grep -F -- "$pat" | grep -v grep | awk '{print $1}' | while read -r pid; do
    [ "$pid" = "$me" ] && continue
    [ "$pid" = "$PPID" ] && continue
    echo "$pid"
  done
}

kill_pat() {  # $1=pattern
  local n=0
  for pid in $(pids_of "$1"); do kill -9 "$pid" 2>/dev/null && n=$((n+1)); done
  echo "$n"
}

port_up() {  # $1=port
  ss -tln 2>/dev/null | awk '{print $4}' | grep -q ":$1\$"
}

robot_status() {
  timeout 12 ros2 topic echo /lite_move_controller/status --once 2>/dev/null \
    | grep -E "^(state_name|state_detail|control_mode|bridge_mode_name|bridge_arbitration_state):" \
    | sed 's/^/    /'
}

mcp_armed() {
  # 必须用 /usr/bin/python3：PATH 里的 python3 是 miniforge 的，没有 mcp 包
  /usr/bin/python3 - "$MCP_URL" <<'PY' 2>/dev/null
import anyio, json, sys
from mcp.client import Client
async def main(url):
    async with Client(url) as c:
        r = await c.call_tool("get_status", {})
        txt = r.content[0].text if r.content else "{}"
        st = (json.loads(txt).get("status") or {})
        print(f"armed={st.get('armed')} mode={st.get('mode')} interfaces={st.get('interfaces')}")
anyio.run(main, sys.argv[1])
PY
}

cmd_status() {
  echo "== 进程 =="
  echo "  motion_service(旧): $(pids_of "$MSVC_PID_PAT" | tr '\n' ' ')"
  echo "  motion_server(新) : $(pids_of "$MSVR_PID_PAT" | tr '\n' ' ')"
  echo "== 端口 =="
  echo "  5599(旧 TCP): $(port_up 5599 && echo LISTEN || echo -)"
  echo "  8765(新 MCP): $(port_up 8765 && echo LISTEN || echo -)"
  echo "== narm/模式 =="
  port_up 8765 && echo "  $(mcp_armed)"
  echo "== 运控 =="
  robot_status
  echo "== 当前下发端（由环境变量决定）=="
  echo "  LITE_MOTION_PORT=${LITE_MOTION_PORT:-legacy}"
}

cmd_to_mcp() {
  echo "[1/3] 停旧 motion_service（臂会进 DWELL 低频保持，不卸力）"
  kill_pat "$MSVC_PID_PAT" >/dev/null; sleep 1.5
  if [ -n "$(pids_of "$MSVC_PID_PAT")" ]; then echo "  ✗ 旧服务未停干净"; return 1; fi
  echo "  ✓ 已停"
  echo "[2/3] 起 motion_server（不 arm，不会发目标）"
  if [ -z "$(pids_of "$MSVR_PID_PAT")" ]; then
    nohup bash -c "source /opt/ros/jazzy/setup.bash >/dev/null; source "${LITE_WS}/install/setup.bash" >/dev/null; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; exec ros2 launch lite_mcp_server motion_server.launch.py enable_moveit_planner:=false" >"$LOG" 2>&1 &
  fi
  for i in $(seq 1 30); do port_up 8765 && break; sleep 1; done
  port_up 8765 && echo "  ✓ 8765 LISTEN" || { echo "  ✗ 8765 未起，见 $LOG"; return 1; }
  echo "[3/3] 验收"
  cmd_verify
}

cmd_to_legacy() {
  echo "[1/2] 停 motion_server"
  kill_pat "$MSVR_PID_PAT" >/dev/null
  kill_pat "$MSVR_LAUNCH_PAT" >/dev/null; sleep 1.5
  echo "  ✓ 已停"
  echo "[2/2] 拉起 motion_service 并验收"
  _MOTION_CPUS="${LITE_MOTION_TASKSET:-}"
  if [ -z "$_MOTION_CPUS" ] && [ -n "${LITE_GRASP_PKG:-}" ]; then
    _MOTION_CPUS="$(PYTHONPATH="${LITE_GRASP_PKG}${PYTHONPATH:+:$PYTHONPATH}" \
      /usr/bin/python3 -m lite_grasp_agent.cpu_layout --get motion 2>/dev/null || true)"
  fi
  [ -n "$_MOTION_CPUS" ] || _MOTION_CPUS="0"
  bash -c "source /opt/ros/jazzy/setup.bash >/dev/null; source "${LITE_WS}/install/setup.bash" >/dev/null; export PYTHONPATH=\"${PKG}:\$PYTHONPATH\"; taskset -c $_MOTION_CPUS nohup /usr/bin/python3 -m lite_grasp_agent.motion_service >"${OUT}/motion_service.log" 2>&1 &" 
  for i in $(seq 1 20); do port_up 5599 && break; sleep 1; done
  port_up 5599 && echo "  ✓ 5599 LISTEN" || { echo "  ✗ 5599 未起"; return 1; }
  cmd_verify
}

cmd_verify() {
  local fail=0
  local a b
  a=$(pids_of "$MSVC_PID_PAT"); b=$(pids_of "$MSVR_PID_PAT")
  echo "== 单写者检查 =="
  if [ -n "$a" ] && [ -n "$b" ]; then
    echo "  ✗ 两个写者同时在跑（motion_service=$a / motion_server=$b）"; fail=1
  else
    echo "  ✓ 只有一个写者：${a:+motion_service=$a}${b:+motion_server=$b}"
  fi
  echo "== 端口 =="
  echo "  5599=$(port_up 5599 && echo up || echo -)  8765=$(port_up 8765 && echo up || echo -)"
  if port_up 8765; then
    echo "== 新服务 armed（必须 false：false 才不会自己发目标）=="
    local armed; armed=$(mcp_armed)
    if [ -z "$armed" ]; then
      echo "  ? 无法读取（服务刚起或 MCP 会话未就绪），请重跑 verify"
    else
      echo "  $armed"
      case "$armed" in
        *"armed=False"*) ;;
        *) echo "  ⚠️ 已 arm：切端口期间不该 arm" ;;
      esac
    fi
  fi
  echo "== 运控 =="
  robot_status
  echo "== 期望 =="
  echo "  bridge_mode_name: TRACKING（不是 ZERO_TORQUE）"
  echo "  state_name: DWELL 或 RUNNING（都正常；DWELL=没有目标流，低频保持）"
  return $fail
}

case "${1:-status}" in
  status)    cmd_status ;;
  to-mcp)    cmd_to_mcp ;;
  to-legacy) cmd_to_legacy ;;
  verify)    cmd_verify ;;
  *) echo "用法: $0 status|to-mcp|to-legacy|verify"; exit 2 ;;
esac
