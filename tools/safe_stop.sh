#!/usr/bin/env bash
# safe_stop.sh —— 实机安全停止：先把电机放到安全档，再优雅关闭整套 ROS 栈。
#
# 为什么需要它：
#   lite_driver 每帧把 MIT 指令（位置/速度/力矩/Kp/Kd）发给电机，由**电机固件**
#   自己闭环执行。主机进程被杀掉后电机会一直执行最后一条指令 —— 表现为停止
#   进程后手臂仍带电、甚至持续抖动。所以正确的停法是：
#       ① 停掉运动（disable）
#       ② 让桥降到安全档（standby → MIT 组 HOLD 纯阻尼 / CSP 组 CSP_MONITOR）
#       ③ 确认安全档帧已经下发，再优雅关闭（SIGINT，绝不 SIGKILL）
#
# 用法：
#   ./tools/safe_stop.sh              # 安全停止并关闭整套栈
#   ./tools/safe_stop.sh -y           # 同上，不询问
#   ./tools/safe_stop.sh --keep-running   # 只切安全档，不关进程
#   ./tools/safe_stop.sh --disable-motors # 额外让电机彻底失能（臂会下沉！）
#   ./tools/safe_stop.sh --dry-run        # 只打印将要做什么
set -uo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
WORKSPACE=$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)

SHUTDOWN=1
DISABLE_MOTORS=0
ASSUME_YES=0
DRY_RUN=0
FORCE=0
TIMEOUT=15

usage() {
  cat <<'EOF'
用法: safe_stop.sh [选项]

  (默认)            ① disable 停止运动 ② 桥 standby 降安全档 ③ 优雅关闭整套栈
  -y, --yes         不询问，直接执行
  --keep-running    只做 ① ②（以及可选的 --disable-motors），不关闭任何进程
  --disable-motors  额外调用 /<arm>/set_enabled false，让电机彻底失能
                    ⚠️ 失能后手臂会立刻失去支撑往下沉，必须有人扶住
  --timeout S       等待进程优雅退出的秒数（默认 15）
  --force           超时后对残留进程发 SIGKILL
                    ⚠️ 真机不建议：强杀会跳过驱动的收尾，电机停在最后一条指令上
  --dry-run         只打印将要执行的动作，不做任何调用
  -h, --help        显示本帮助

停止流程（每一步失败都只告警，不会中断后续步骤）：
  1) 若示例仍在跑 → SIGINT 它，并调用 /lite_move_controller/disable 停掉轨迹
  2) 调用 /lite_bridge/standby → 解除源锁定 + 降级到本组安全档
     （MIT 组 → HOLD 纯阻尼；CSP 组 → CSP_MONITOR 失能）
  3) --disable-motors 时逐个调用 /<arm>/set_enabled false
  4) 等 1 秒让安全档帧落到电机，再 SIGINT 各 ros2 launch 父进程，等其退出
  5) 报告残留进程 + 校验 CAN 总线是否已静默
EOF
}

while (($#)); do
  case "$1" in
    -y|--yes) ASSUME_YES=1 ;;
    --keep-running) SHUTDOWN=0 ;;
    --disable-motors) DISABLE_MOTORS=1 ;;
    --timeout) TIMEOUT="${2:?--timeout 需要一个值}"; shift ;;
    --force) FORCE=1 ;;
    --dry-run) DRY_RUN=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

log()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
info() { printf '  - %s\n' "$*"; }
ok()   { printf '  \033[32m✓\033[0m %s\n' "$*"; }
warn() { printf '  \033[33m!\033[0m %s\n' "$*"; }

# ROS 的 setup.bash 与 set -u 不兼容
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}
quiet_source /opt/ros/jazzy/setup.bash
if [[ -f "${WORKSPACE}/lite_ws/install/setup.bash" ]]; then
  quiet_source "${WORKSPACE}/lite_ws/install/setup.bash"
else
  echo "找不到 ${WORKSPACE}/lite_ws/install/setup.bash" >&2
  exit 1
fi

ROS_DOMAIN_ID_SHOWN="${ROS_DOMAIN_ID:-0}"

# 保护自身与所有祖先进程（父 shell 的命令行里可能正好含有这些字样）
declare -A PROTECT=()
_p=$$
while [[ -n "${_p:-}" && "$_p" != "0" ]]; do
  PROTECT[$_p]=1
  _p=$(ps -o ppid= -p "$_p" 2>/dev/null | tr -d ' ')
done

# 按模式找进程，并排除：自身/祖先、以及命令行里只是"提到"这些字样的 shell
pids_matching() {
  local pid args
  for pid in $(pgrep -f "$1" 2>/dev/null); do
    [[ -n "${PROTECT[$pid]:-}" ]] && continue
    args=$(ps -o args= -p "$pid" 2>/dev/null) || continue
    [[ "$args" == *"safe_stop.sh"* ]] && continue
    printf '%s\n' "$pid"
  done
}

# 进程树：ppid -> 子进程列表（让 launch 的子进程也能被算进来）
declare -A CHILDREN=()
build_tree() {
  CHILDREN=()
  local pid ppid
  while read -r pid ppid; do
    CHILDREN[$ppid]+=" $pid"
  done < <(ps -eo pid=,ppid= 2>/dev/null)
}

# 种子 + 全部后代（ros2_control_node / robot_state_publisher 的命令行是
# /opt/ros/jazzy/...，不含工作空间路径，只能靠父 launch 把它们带进范围）
mine_pids() {
  local seeds
  seeds=$({ pids_matching "ros2 launch lite_"; pids_matching "${WORKSPACE}/lite_ws/install/"; } | sort -u)
  [[ -z "$seeds" ]] && return 0
  build_tree
  local -a queue=()
  local -A seen=()
  local cur child
  while read -r cur; do [[ -n "$cur" ]] && queue+=("$cur"); done <<<"$seeds"
  while ((${#queue[@]})); do
    cur=${queue[0]}
    queue=("${queue[@]:1}")
    [[ -n "${seen[$cur]:-}" ]] && continue
    seen[$cur]=1
    printf '%s\n' "$cur"
    for child in ${CHILDREN[$cur]:-}; do
      [[ -n "${PROTECT[$child]:-}" ]] && continue
      [[ -n "${seen[$child]:-}" ]] && continue
      queue+=("$child")
    done
  done
}

RUNNING=$(mine_pids)

log "环境"
info "工作空间   : ${WORKSPACE}"
info "ROS_DOMAIN : ${ROS_DOMAIN_ID_SHOWN}"
if [[ -z "$RUNNING" ]]; then
  info "运行中的 lite 进程: 无"
else
  info "运行中的 lite 进程: $(echo "$RUNNING" | wc -l) 个"
fi

if [[ -z "$RUNNING" ]]; then
  warn "没有检测到运行中的栈。若电机仍在带电/抖动，说明进程已经被强杀过了，"
  warn "此时软件无法再发失能帧 —— 请直接断电或拍急停。"
  exit 0
fi

if ((DRY_RUN)); then
  log "dry-run：以下步骤会被执行（未实际调用）"
  info "1) SIGINT 残留的 run_circle_square.py（若有）"
  info "2) ros2 service call /lite_move_controller/disable std_srvs/srv/Trigger"
  info "3) ros2 service call /lite_bridge/standby → 降级到本组安全档（MIT→HOLD，CSP→CSP_MONITOR）"
  ((DISABLE_MOTORS)) && info "4) /LiteLeftArm、/LiteRightArm 的 set_enabled false"
  if ((SHUTDOWN)); then
    info "5) SIGINT 各 ros2 launch 父进程，最多等 ${TIMEOUT}s"
    ((FORCE)) && info "   （超时后 SIGKILL）"
  else
    info "5) --keep-running：不关闭进程"
  fi
  exit 0
fi

if ((!ASSUME_YES)) && [[ -t 0 ]]; then
  echo
  warn "这会先把电机降到松劲档（手臂会缓慢下沉），然后关闭整套 ROS 栈。"
  read -r -p "确认继续？[y/N] " ans
  [[ "$ans" =~ ^[Yy]$ ]] || { echo "已取消。"; exit 1; }
fi

# ---------------------------------------------------------------- 1) 停运动
log "1/5 停止运动"
EX=$(pids_matching "run_circle_square" || true)
if [[ -n "$EX" ]]; then
  info "示例仍在运行，发送 SIGINT: $(echo "$EX" | tr '\n' ' ')"
  # shellcheck disable=SC2086
  kill -INT $EX 2>/dev/null || true
  sleep 1
else
  info "没有运行中的示例"
fi

DISABLE_OUT=/tmp/_safe_stop_disable.$$
if timeout 8 ros2 service call /lite_move_controller/disable std_srvs/srv/Trigger "{}" >"$DISABLE_OUT" 2>&1; then
  grep -q "success=True" "$DISABLE_OUT" && ok "disable 已受理" \
    || warn "disable 返回非成功：$(grep -o 'message=.*' "$DISABLE_OUT" | head -1)"
else
  warn "/lite_move_controller/disable 不可用（Move 没起或已停）—— 跳过"
  sed -n '1,3p' "$DISABLE_OUT" | sed 's/^/      /'
fi
rm -f "$DISABLE_OUT"

# ---------------------------------------------------------------- 2) 桥降安全档
log "2/5 桥降安全档（解除源锁定 + 降级到本组最安全的一档）"
STANDBY_OUT=/tmp/_safe_stop_standby.$$
if timeout 25 ros2 service call /lite_bridge/standby std_srvs/srv/Trigger "{}" >"$STANDBY_OUT" 2>&1; then
  if grep -q "success=True" "$STANDBY_OUT"; then
    ok "已降到安全档"
    grep -oE "已降到安全档 [A-Z_]+" "$STANDBY_OUT" | head -1 | sed 's/^/    /'
  else
    warn "standby 返回失败：$(grep -o 'message=.*' "$STANDBY_OUT" | head -1)"
  fi
else
  warn "/lite_bridge/standby 不可用（桥没起或已停）—— 跳过"
  sed -n '1,3p' "$STANDBY_OUT" | sed 's/^/      /'
fi
rm -f "$STANDBY_OUT"

# 让零力矩帧真正落到电机上再继续
info "等待 1s，让安全档帧下发到电机…"
sleep 1

# ---------------------------------------------------------------- 3) 电机失能（可选）
log "3/5 电机失能"
if ((DISABLE_MOTORS)); then
  for arm in LiteLeftArm LiteRightArm; do
    if timeout 8 ros2 service call "/${arm}/set_enabled" std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1; then
      ok "${arm} 已失能"
    else
      warn "${arm}/set_enabled 调用失败"
    fi
  done
  warn "电机已失能：手臂会立刻失去支撑下沉，请确认已有人扶住或有支撑。"
else
  info "未使用 --disable-motors：电机保持在安全档（MIT 组 HOLD 纯阻尼 / CSP 组 CSP_MONITOR），会缓慢下沉"
fi

# ---------------------------------------------------------------- 4) 优雅关闭
if ((!SHUTDOWN)); then
  log "4/5 跳过关闭（--keep-running）"
  ok "栈仍在运行，电机处于安全档。需要彻底停止时去掉 --keep-running 再跑一次。"
  exit 0
fi

log "4/5 优雅关闭（先 Move，后底层）"
for pat in "ros2 launch lite_move_controller" "ros2 launch lite_bringup" "ros2 launch lite_calibration"; do
  pids=$(pids_matching "$pat" || true)
  [[ -z "$pids" ]] && continue
  info "SIGINT ${pat#ros2 launch }: $(echo "$pids" | tr '\n' ' ')"
  # shellcheck disable=SC2086
  kill -INT $pids 2>/dev/null || true
done

deadline=$((SECONDS + TIMEOUT))
while ((SECONDS < deadline)); do
  remaining=$(mine_pids)
  [[ -z "$remaining" ]] && break
  sleep 1
done

remaining=$(mine_pids)
if [[ -n "$remaining" ]]; then
  # 孤儿节点（父 launch 已退但子进程还在）：补一发 SIGTERM，仍然不用 KILL
  info "仍有 $(echo "$remaining" | wc -l) 个进程存活，补发 SIGTERM"
  # shellcheck disable=SC2086
  kill -TERM $remaining 2>/dev/null || true
  sleep 2
  remaining=$(mine_pids)
fi

if [[ -n "$remaining" ]] && ((FORCE)); then
  warn "仍有残留，--force 生效：发送 SIGKILL"
  # shellcheck disable=SC2086
  kill -KILL $remaining 2>/dev/null || true
  sleep 1
  remaining=$(mine_pids)
fi

# ---------------------------------------------------------------- 5) 收尾校验
log "5/5 结果"
if [[ -z "$remaining" ]]; then
  ok "所有 lite 进程已退出"
else
  warn "仍有 $(echo "$remaining" | wc -l) 个进程存活："
  ps -o pid=,stat=,args= -p $(echo "$remaining" | tr '\n' ',' | sed 's/,$//') 2>/dev/null | sed 's/^/    /'
  warn "没有自动强杀。请先确认电机状态，必要时手动断电。"
fi

# CAN 是否静默：1 秒内 TX 计数不再增长即为静默
for c in can0 can1; do
  [[ -d "/sys/class/net/$c" ]] || continue
  t1=$(ip -statistics link show "$c" 2>/dev/null | awk '/TX:/{f=1;next} f&&/^[ ]+[0-9]/{print $2; exit}')
  sleep 1
  t2=$(ip -statistics link show "$c" 2>/dev/null | awk '/TX:/{f=1;next} f&&/^[ ]+[0-9]/{print $2; exit}')
  if [[ -n "$t1" && "$t1" == "$t2" ]]; then
    ok "$c 总线已静默（TX 停在 $t1）"
  else
    warn "$c 仍在发送（TX $t1 → $t2）：还有进程在驱动总线，别急着靠近"
  fi
done

echo
if ((DISABLE_MOTORS)); then
  echo "电机已失能、总线下发已停。可以断电收工。"
else
  echo "电机处于安全档（MIT 组 HOLD 纯阻尼，手臂会缓慢下沉），命令行工具已全部退出。"
  echo "如需彻底下电，现在断开 24V 电源或拍急停即可。"
fi
