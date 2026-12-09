#!/usr/bin/env bash
# 标准抓取流程 v3 的统一入口（S100 移植版）：负责 source ROS / 设 PYTHONPATH / 绑核，
# 然后转给 grab_flow.py。**不要再手敲 ros2 source + python -c 拼流程**。
#
# 与 X5 版的差异（S100 现场，2026-11-25）：
#   · 工作区 / agent / 输出目录默认改成 S100 的路径，且可用环境变量覆盖；
#   · 绑核：**自适应**（SKILL §0.6）。不写死 0/1/2/3/4，由
#     `lite_grasp_agent/cpu_layout.py` 按本机拓扑（cgroup cpuset ∩ affinity、
#     P/E/LP 快慢档）分配 control/motion/camera/flow，四者互不重叠；
#     显式 LITE_TASKSET / LITE_MOTION_TASKSET / LITE_CAM_CPU / LITE_CTRL_TASKSET 优先；
#   · **不设任何默认 domain**：域只由 scripts/preflight.sh 解析（ROS_DOMAIN_ID 显式给出；
#     没有就弹窗确认；LITE_ROS_DOMAIN_ID 只是候选，不算确认）。见 SKILL §0.-1；
#   · 启动前必须过标定数据检查（§0.5）；不通过 → 拒绝启动（`down` 除外，收工永远允许）；
#   · DA 探针默认关（Depth-Anything 是 X5 BPU 专用，S100 上没有）。
#
#   scripts/preflight.sh ensure                # 第一个动作：确认 domain + 标定数据
#   scripts/run_grab_flow.sh detect can '[496,278,626,488]'
#   scripts/run_grab_flow.sh plan
#   scripts/run_grab_flow.sh demo
#   scripts/run_grab_flow.sh tri '[770,310]'
#   scripts/run_grab_flow.sh pre
#   scripts/run_grab_flow.sh grasp '[625,360]'
#   scripts/run_grab_flow.sh place_block '{"x":0.04,"y":-0.41}' 0.557 --hover
#   scripts/run_grab_flow.sh down
#   scripts/run_grab_flow.sh up        # 起栈（bringup+运控+相机+运动服务）
set -eo pipefail

_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
_PKG_GUESS="$(dirname "$_SELF_DIR")"          # <skill>/scripts -> <skill>
# 工作区根：向上找含 src/+install/ 的目录。**不能拿 skill 根当工作区**，
# 否则 `source <skill>/install/setup.bash` 直接失败（新会话就是这个症状）。
_find_ws() {
    local d="$1"
    while [ "$d" != "/" ] && [ -n "$d" ]; do
        if [ -d "$d/src" ] && [ -d "$d/install" ]; then printf '%s\n' "$d"; return 0; fi
        d="$(dirname "$d")"
    done
    return 1
}
if [ -n "${LITE_WS:-}" ]; then
    WS="$LITE_WS"
else
    WS="$(_find_ws "$_PKG_GUESS" || printf '%s\n' "$_PKG_GUESS")"
fi
PKG="${LITE_GRASP_PKG:-$_PKG_GUESS}"

source /opt/ros/jazzy/setup.bash >&2
# shellcheck disable=SC1090
source "${WS}/install/setup.bash" >&2

export LITE_WS="$WS"
export LITE_GRASP_PKG="$PKG"

# =====================================================================
# 会话隔离（2026-12-08）：每次 up 新建 grasp_runs/sessions/<sid>/，
# 本会话所有图片/flow_trace 都落在这里；preflight.json 保持 per-boot 稳定。
# 下一步的 agent 只读 $LITE_GRASP_OUT，不再翻到上一轮的记录。
# =====================================================================
RUN_ROOT="${LITE_GRASP_ROOT:-${WS}/grasp_runs}"
if [[ -z "${LITE_GRASP_OUT:-}" ]]; then
    SID_FILE="${RUN_ROOT}/.current_session"
    if [[ "${1:-}" == "up" ]] || [[ ! -s "$SID_FILE" ]]; then
        SID="$(date +%Y%m%d_%H%M%S)_$$"
        mkdir -p "$RUN_ROOT"
        printf '%s\n' "$SID" > "$SID_FILE"
    else
        SID="$(head -n1 "$SID_FILE")"
    fi
    export LITE_GRASP_OUT="${RUN_ROOT}/sessions/${SID}"
fi
mkdir -p "$LITE_GRASP_OUT"
export LITE_PREFLIGHT_FILE="${LITE_PREFLIGHT_FILE:-${RUN_ROOT}/preflight.json}"
echo "[run_grab_flow] 会话产物：$LITE_GRASP_OUT（preflight=${LITE_PREFLIGHT_FILE}）" >&2

# =====================================================================
# 开工闸门（SKILL §0.-1，硬性）：**脚本不设任何默认 domain**。
#   域只由 <skill>/scripts/preflight.sh 解析：
#     · ROS_DOMAIN_ID 已显式设置 → 用它（打印出来）；
#     · 没设置 → 弹 zenity 由用户填写；LITE_ROS_DOMAIN_ID 只当候选预填，不算确认；
#     · 无 GUI/无 zenity → 打印提示并拒绝，**不得默认继续**。
#   同时跑标定数据检查（§0.5 八项）；不通过 → 弹窗三选一（去标定/用现有内参继续/结束）。
#   `down`：只要求 domain 已确认（没有标定也要能收工）。
# =====================================================================
PREFLIGHT="${PKG}/scripts/preflight.sh"   # 脚本随 skill 包（<skill>/scripts），不在 <ws>/scripts
if [[ ! -x "$PREFLIGHT" ]]; then
    echo "[run_grab_flow] 拒绝启动：缺少 ${PREFLIGHT}（SKILL §0.-1）。" >&2
    exit 4
fi
_phase="${1:-}"
if [[ "$_phase" == "down" ]]; then
    _domain="$(bash "$PREFLIGHT" domain --phase down)" || {
        echo "[run_grab_flow] 拒绝启动：domain 未确认（SKILL §0.-1①）。" >&2; exit 3; }
else
    if _domain="$(bash "$PREFLIGHT" ensure --phase "$_phase")"; then
        :
    else
        _rc=$?
        if (( _rc == 5 )); then
            echo "[run_grab_flow] 需要先标定：按 lite-camera-calibration skill 标定，" >&2
            echo "  完成后重跑本命令（scripts/preflight.sh ensure 会自动重查）。" >&2
            exit 5
        fi
        if (( _rc == 6 )); then
            echo "[run_grab_flow] 拒绝启动：CAN 总线未就绪（can0/can1 不存在或拉不起来，§0.-1③）。" >&2
            echo "  手工拉起：for c in can0 can1; do sudo ip link set \"\$c\" up type can bitrate 1000000; done" >&2
            echo "  或：scripts/can_up.sh" >&2
            exit 6
        fi
        echo "[run_grab_flow] 拒绝启动：开工闸门未通过（SKILL §0.-1：domain/标定）。" >&2
        exit 4
    fi
fi
export ROS_DOMAIN_ID="$_domain"
echo "[run_grab_flow] ROS_DOMAIN_ID=$_domain（来源：preflight.sh；确认人见 preflight.json 的 confirmed_by）" >&2
export ROS_HOME="${ROS_HOME:-${WS}/roslog}"
export LITE_GRASP_OUT="${LITE_GRASP_OUT:-${WS}/grasp_runs}"
export LITE_DA_PROBE="${LITE_DA_PROBE:-0}"
# AGENTS §11：S100 默认走 lite_mcp_server（30 Hz，MCP 8765）。
# 切回旧 motion_service：LITE_MOTION_PORT=legacy
export LITE_MOTION_PORT="${LITE_MOTION_PORT:-legacy}"
export PYTHONPATH="${PKG}${PYTHONPATH:+:$PYTHONPATH}"

# ---------------------------------------------------------------------
# 绑核：**自适应，不写死核号**（SKILL §0.6 / reference §6.4）
#   cpu_layout.py 只读拓扑（cgroup cpuset ∩ 当前 affinity + sysfs 快慢核），
#   把 control / motion / camera / flow 分到互不重叠的核；显式 LITE_* 优先。
#   任何机器（S100 6 核 ARM / x86 混合 P+E+LP / 开发机）都不需要改这里的数字。
# ---------------------------------------------------------------------
_layout_summary="$(/usr/bin/python3 -m lite_grasp_agent.cpu_layout --summary 2>/dev/null || true)"
_layout_exports="$(/usr/bin/python3 -m lite_grasp_agent.cpu_layout --export 2>/dev/null || true)"
if [[ -n "$_layout_exports" ]]; then
    eval "$_layout_exports"
fi
echo "[run_grab_flow] ${_layout_summary:-绑核: cpu_layout 不可用（不绑核）}" >&2
export LITE_NICE="${LITE_NICE:-5}"

if [[ -n "${LITE_TASKSET:-}" ]]; then
    exec taskset -c "$LITE_TASKSET" nice -n "$LITE_NICE" \
        /usr/bin/python3 "${PKG}/scripts/grab_flow.py" "$@"
else
    exec nice -n "$LITE_NICE" /usr/bin/python3 "${PKG}/scripts/grab_flow.py" "$@"
fi
