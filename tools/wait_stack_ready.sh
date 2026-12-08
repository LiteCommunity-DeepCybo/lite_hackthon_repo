#!/usr/bin/env bash
# =============================================================================
# wait_stack_ready.sh —— 等控制器就绪再启动 Move
# =============================================================================
# 背景：lite_bringup 的 spawner 是**异步**的 —— zero_torque_controller 先激活，
#       hold_controller / tracking_controller 由另一个 spawner 以 --inactive
#       加载，实测比 zero_torque 晚 1~3 秒。如果这之前就启动 move_controller
#       或跑示例，bridge 会判「tracking_controller 未加载」→ Move 直接 FAULT。
#
# 本脚本轮询 controller_manager 的 list_controllers，等下面两件事同时成立：
#   · MIT 组三个控制器 zero_torque / hold / tracking 都已**加载**
#     （具体哪个 active 无所谓：刚起栈时 zero_torque active，Move 接管后 tracking active）
#   · /joint_states 有数据且 ≥20 Hz（否则 Move 会因 state_timeout_ms 超时进 FAULT：
#     "待命中 /joint_states 不新鲜"）
# 就绪返回 0；超时返回 1，并打印当前状态。
#
# 用法：
#   ./tools/wait_stack_ready.sh              # 最多等 60 秒（含 /joint_states 频率检查）
#   ./tools/wait_stack_ready.sh --timeout 90
#   ./tools/wait_stack_ready.sh --quiet      # 只在就绪/失败时输出
#   ./tools/wait_stack_ready.sh --no-state   # 不检查 /joint_states（只等控制器）
# =============================================================================
set -uo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TIMEOUT=60
QUIET=0
CHECK_STATE=1

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (( $# )); do
  case "$1" in
    --timeout) TIMEOUT="${2:?--timeout 需要秒数}"; shift ;;
    --quiet)   QUIET=1 ;;
    --no-state) CHECK_STATE=0 ;;
    -h|--help) usage; exit 0 ;;
    *) printf '✗ 未知参数：%s（用 --help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

# 优先用 env.sh：它会一并配好 ROS_DOMAIN_ID 与 ROS_HOME（否则会在域 0 上查不到栈）
if [[ -f "$WORKSPACE/tools/env.sh" ]]; then
  quiet_source "$WORKSPACE/tools/env.sh" || true
fi
quiet_source /opt/ros/jazzy/setup.bash
quiet_source "$WORKSPACE/lite_ws/install/setup.bash"

command -v ros2 >/dev/null 2>&1 || { echo "✗ 找不到 ros2 —— 先装 ROS 2 Jazzy" >&2; exit 1; }

list_controllers() {
  timeout 10 ros2 service call /controller_manager/list_controllers \
    controller_manager_msgs/srv/ListControllers "{}" 2>/dev/null
}

state_of() {  # $1=输出  $2=控制器名 → 打印状态（找不到则空）
  printf '%s' "$1" | grep -oE "name='$2', state='[^']*'" | sed -E "s/.*state='([^']*)'/\1/" | head -1
}

DEADLINE=$((SECONDS + TIMEOUT))
LAST=""
while (( SECONDS < DEADLINE )); do
  OUT=$(list_controllers)
  if [[ -n "$OUT" ]]; then
    ZT=$(state_of "$OUT" zero_torque_controller)
    HD=$(state_of "$OUT" hold_controller)
    TR=$(state_of "$OUT" tracking_controller)
    CM=$(state_of "$OUT" csp_monitor_controller)
    CH=$(state_of "$OUT" csp_hold_controller)
    CT=$(state_of "$OUT" csp_tracking_controller)

    # 只要求“已加载”：MIT 三个控制器都在 CM 里（active 或 inactive 均可）
    MIT_OK=0; [[ -n "$ZT" && -n "$HD" && -n "$TR" ]] && MIT_OK=1
    CSP_OK=0; [[ -n "$CM" && -n "$CH" && -n "$CT" ]] && CSP_OK=1

    if (( MIT_OK || CSP_OK )); then
      # 控制器就绪还不够：Move 依赖 /joint_states 在 state_timeout_ms 内更新，
      # 硬件没激活/JSB 没起来时它会直接进 FAULT（"待命中 /joint_states 不新鲜"）。
      if (( CHECK_STATE )); then
        HZ=$(timeout 4 ros2 topic hz /joint_states 2>/dev/null \
             | grep -m1 'average rate' | awk '{print $NF}')
        if [[ -z "$HZ" ]]; then
          (( QUIET == 0 )) && echo "… 控制器已就绪，但 /joint_states 还没数据，继续等…"
          sleep 1
          continue
        fi
        # 频率低于 20 Hz 视为未真正在跑
        if awk -v h="$HZ" 'BEGIN{exit !(h < 20)}'; then
          (( QUIET == 0 )) && echo "… /joint_states 仅 ${HZ} Hz（<20），继续等…"
          sleep 1
          continue
        fi
        if (( CSP_OK )); then
          echo "✓ 就绪（CSP 组）：csp_monitor=${CM}，csp_hold=${CH}，csp_tracking=${CT}，/joint_states ${HZ} Hz"
        else
          ACTIVE="zero_torque"
          [[ "$TR" == "active" ]] && ACTIVE="tracking"
          [[ "$HD" == "active" ]] && ACTIVE="hold"
          echo "✓ 就绪（MIT 组）：zero_torque=${ZT}，hold=${HD}，tracking=${TR}（active=${ACTIVE}），/joint_states ${HZ} Hz"
        fi
        exit 0
      fi
      if (( CSP_OK )); then
        echo "✓ 控制器就绪（CSP 组，未检查 /joint_states）"
      else
        echo "✓ 控制器就绪（MIT 组：三个都已加载，未检查 /joint_states）"
      fi
      exit 0
    fi

    NOW="zero_torque=${ZT:-未加载} hold=${HD:-未加载} tracking=${TR:-未加载}"
    if [[ "$NOW" != "$LAST" && "$QUIET" -eq 0 ]]; then
      echo "… 等待控制器就绪：$NOW"
      LAST="$NOW"
    fi
  elif (( QUIET == 0 )); then
    echo "… 等 controller_manager 起来（list_controllers 服务不可用）"
  fi
  sleep 1
done

echo "✗ ${TIMEOUT}s 内仍未就绪。当前状态：" >&2
OUT=$(list_controllers)
printf '%s\n' "$OUT" | grep -oE "name='[^']*', state='[^']*'" | sed 's/^/    /' >&2
echo "  提示：确认 bringup 没报错；hold/tracking 由 spawner 加载，见启动日志里的 spawner；" >&2
echo "        若控制器已 active 但 /joint_states 没数据，检查硬件是否 activate 成功。" >&2
exit 1
