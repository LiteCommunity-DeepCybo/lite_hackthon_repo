#!/usr/bin/env bash
# =============================================================================
# kill_all_ros.sh —— 一键清掉本机**所有** ROS 进程（不限于本工作空间）
# =============================================================================
# 适用场景：
#   · 反复 launch / Ctrl+C 后留下半死的栈，占着 /dev/shm 和 DDS 端口；
#   · 多个终端各起了一套，互相抢控制权；
#   · FastDDS 报 "Failed to create segment ... Permission denied"（残留 SHM）。
#
# 与 tools/cleanup_ros_processes.sh 的区别：
#   cleanup_ros_processes.sh  只处理**本工作空间**的栈，保守、可 --keep-newest；
#   本脚本                    **全局**清理，默认只列出、加 -y 才动手。
#
# 默认是 dry-run（只看不杀）。真正执行：
#   ./tools/kill_all_ros.sh -y
#
# ⚠️ 会一并杀掉本机其他 ROS 程序（包括别人的终端里在跑的栈、rviz2、rosbag）。
#    真机上执行前请确认手臂已有人扶住 / 已切安全档。
# =============================================================================
set -uo pipefail

TIMEOUT=5          # SIGINT 后等待优雅退出的秒数
TERM_WAIT=3        # SIGTERM 后等待的秒数
FORCE=0            # 超时后是否 SIGKILL
CLEAN_SHM=1        # 是否清理 /dev/shm 里的 FastDDS 残留
ASSUME_YES=0

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (($#)); do
  case "$1" in
    -y|--yes)     ASSUME_YES=1 ;;
    --timeout)    TIMEOUT="${2:?--timeout 需要秒数}"; shift ;;
    --force)      FORCE=1 ;;
    --no-shm)     CLEAN_SHM=0 ;;
    -h|--help)    usage; exit 0 ;;
    *) printf '✗ 未知参数：%s（--help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

# ---------------------------------------------------------------------------
# 保护自身与祖先链（绝对不杀自己、DSH、当前 shell）
# ---------------------------------------------------------------------------
declare -A PROTECT=()
_p=$$
while [[ -n "$_p" && "$_p" -gt 1 ]]; do
  PROTECT[$_p]=1
  _p=$(ps -o ppid= -p "$_p" 2>/dev/null | tr -d ' ')
done

# ---------------------------------------------------------------------------
# 收集 ROS 进程
# ---------------------------------------------------------------------------
declare -A ROLE_OF=()
collect() {
  ROLE_OF=()
  local pat pid args role
  for pat in \
      '/opt/ros/jazzy/' \
      '_ros2_daemon' \
      'ros2 launch' \
      'ros2 run' \
      'ros2 daemon' \
      'ros2 bag' \
      'rviz2' \
      'lite_ws/install/' \
      'gz sim' 'ign gazebo' 'gazebo'; do
    while read -r pid; do
      [[ -z "$pid" ]] && continue
      [[ -n "${PROTECT[$pid]:-}" ]] && continue
      args=$(ps -o args= -p "$pid" 2>/dev/null) || continue
      [[ "$args" == *"kill_all_ros.sh"* ]] && continue
      case "$args" in
        *"_ros2_daemon"*)      role="ros2-daemon" ;;
        *"ros2 launch"*)       role="launch" ;;
        *"ros2 run"*)          role="ros2-run" ;;
        *"rviz2"*)             role="rviz" ;;
        *"controller_manager"*) role="controller-manager" ;;
        *"spawner"*)           role="spawner" ;;
        *"robot_state_publisher"*) role="rsp" ;;
        *"lite_ws/install/"*)  role="ws-node" ;;
        *"gz sim"*|*gazebo*|*ign*) role="sim" ;;
        *)                     role="ros-node" ;;
      esac
      ROLE_OF[$pid]="$role"
    done < <(pgrep -f -- "$pat" 2>/dev/null)
  done
}

collect
COUNT=${#ROLE_OF[@]}

log()  { printf '\n== %s ==\n' "$*"; }

if (( COUNT == 0 )); then
  log "结果"
  echo "没有发现 ROS 进程。"
  if (( CLEAN_SHM )); then
    shm_count=$(find /dev/shm -maxdepth 1 \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \
      -o -name 'fast_datasharing_*' \) -user "$(id -un)" 2>/dev/null | wc -l)
    (( shm_count > 0 )) && echo "但 /dev/shm 里还有 $shm_count 个本用户残留的 FastDDS 段（可加 -y 清理）。"
  fi
  exit 0
fi

log "发现 $COUNT 个 ROS 进程"
printf '%-7s %-7s %-6s %-18s %s\n' PID PPID STAT 角色 命令
printf '%s\n' '------------------------------------------------------------------------------'
for pid in $(printf '%s\n' "${!ROLE_OF[@]}" | sort -n); do
  args=$(ps -o args= -p "$pid" 2>/dev/null | cut -c1-90) || continue
  stat=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
  ppid=$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d ' ')
  printf '%-7s %-7s %-6s %-18s %s\n' "$pid" "$ppid" "$stat" "${ROLE_OF[$pid]}" "$args"
done

if (( ! ASSUME_YES )); then
  log "dry-run（未做任何操作）"
  echo "确认要清理时执行：./tools/kill_all_ros.sh -y"
  exit 0
fi

# ---------------------------------------------------------------------------
# 1) SIGINT：让 launch / 节点走正常收尾（ros2_control 会先 deactivate）
# ---------------------------------------------------------------------------
log "1/4 SIGINT（最多等 ${TIMEOUT}s 优雅退出）"
for pid in "${!ROLE_OF[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
for ((i = 0; i < TIMEOUT; i++)); do
  sleep 1
  collect
  (( ${#ROLE_OF[@]} == 0 )) && break
done
echo "剩余：${#ROLE_OF[@]} 个"

# ---------------------------------------------------------------------------
# 2) SIGTERM
# ---------------------------------------------------------------------------
if (( ${#ROLE_OF[@]} > 0 )); then
  log "2/4 SIGTERM（最多等 ${TERM_WAIT}s）"
  for pid in "${!ROLE_OF[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for ((i = 0; i < TERM_WAIT; i++)); do
    sleep 1
    collect
    (( ${#ROLE_OF[@]} == 0 )) && break
  done
  echo "剩余：${#ROLE_OF[@]} 个"
fi

# ---------------------------------------------------------------------------
# 3) SIGKILL（仅 --force）
# ---------------------------------------------------------------------------
if (( ${#ROLE_OF[@]} > 0 )); then
  if (( FORCE )); then
    log "3/4 SIGKILL（--force）"
    for pid in "${!ROLE_OF[@]}"; do kill -KILL "$pid" 2>/dev/null || true; done
    sleep 1
    collect
    echo "剩余：${#ROLE_OF[@]} 个"
  else
    log "3/4 仍有残留，未加 --force，不动手"
    echo "如需强杀：./tools/kill_all_ros.sh -y --force（⚠️ 会跳过驱动收尾）"
  fi
fi

# ---------------------------------------------------------------------------
# 4) ros2 daemon + /dev/shm 里的 FastDDS 残留
# ---------------------------------------------------------------------------
log "4/4 收尾"
if command -v ros2 >/dev/null 2>&1; then
  ros2 daemon stop >/dev/null 2>&1 && echo "  ✓ ros2 daemon 已停止" || echo "  · ros2 daemon 未在运行（或已退出）"
fi

if (( CLEAN_SHM )); then
  mapfile -t shm < <(find /dev/shm -maxdepth 1 \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \
    -o -name 'fast_datasharing_*' \) -user "$(id -un)" 2>/dev/null)
  if (( ${#shm[@]} > 0 )); then
    rm -f -- "${shm[@]}" 2>/dev/null
    echo "  ✓ 已清理 ${#shm[@]} 个本用户 FastDDS 共享内存段"
  else
    echo "  · /dev/shm 无本用户残留"
  fi
  others=$(find /dev/shm -maxdepth 1 \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \) \
    ! -user "$(id -un)" 2>/dev/null | wc -l)
  (( others > 0 )) && echo "  ! 还有 $others 个段属于其他用户（多为 root）—— 需 sudo 清理"
fi

# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
collect
log "结果"
if (( ${#ROLE_OF[@]} == 0 )); then
  echo "✓ 已清理干净。"
else
  echo "✗ 仍有 ${#ROLE_OF[@]} 个进程："
  for pid in "${!ROLE_OF[@]}"; do
    ps -o args= -p "$pid" 2>/dev/null | cut -c1-100 | sed 's/^/    /'
  done
  exit 1
fi
