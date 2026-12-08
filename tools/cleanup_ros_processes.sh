#!/usr/bin/env bash
# 查询并清理 lite 工作空间残留的 ROS 进程。
#
# 默认只查询、打印列表，不做任何终止操作。加 --kill 才真正清理。
#
# 处理要点（都是踩过的坑）：
#   * Ctrl-Z 挂起的进程是 T 状态，收不到 SIGTERM —— 必须先 SIGCONT 再 SIGTERM；
#   * 先终止 ros2 launch 父进程，它会带着子节点一起退出，再补刀残留叶子进程；
#   * 被终止的 PID 会在 --timeout 秒后仍存活时升级为 SIGKILL；
#   * 默认只处理本工作空间 lite_ws/install 下的进程，以及 ros2 launch lite_bringup /
#     lite_move_controller 的父进程；不会碰其它工程的 ros2_control_node、rviz2。
#   * --all 时扩到**全机**：所有 /opt/ros、lite_ws/install、ros2 launch/run/daemon、
#     rviz2、gazebo；并顺带停 ros2 daemon、清 /dev/shm 里的 FastDDS 残留段。
#
# 用法：
#   ./tools/cleanup_ros_processes.sh                  # 查询
#   ./tools/cleanup_ros_processes.sh --kill           # 全部清理
#   ./tools/cleanup_ros_processes.sh --keep-newest    # 每类只留最新一套，其余清掉
#   ./tools/cleanup_ros_processes.sh --keep-newest -y # 同上，跳过确认
set -uo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
WORKSPACE=$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)

# 载入 ROS（只是为了 --all 收尾时能调 `ros2 daemon stop`；失败不影响清理）
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
  set -u
fi

DO_KILL=0
KEEP_NEWEST=0
ASSUME_YES=0
DOMAIN_FILTER=""
TIMEOUT=8
USE_LAUNCH_SEEDS=1
SCOPE_ALL=0

usage() {
  cat <<'EOF'
用法: cleanup_ros_processes.sh [选项]

  (默认)            只查询并打印进程列表
  --kill            终止查询到的全部进程
  --keep-newest     每类（bringup / move_controller）只保留最新的一套，其余终止
                    （标定栈不参与"保留"，会被整体清掉）
  -y, --yes         不询问，直接执行
  --domain N        只看 ROS_DOMAIN_ID=N 的进程（读不到环境变量的进程会被跳过）
  --timeout S       SIGTERM 后等待多少秒再 SIGKILL（默认 8）
  --workspace DIR   指定工作空间根目录（默认脚本上一级）
  --no-launch-seeds 只按 lite_ws/install 路径匹配，不按 `ros2 launch lite_*` 包名匹配
  --all, --global   扩到全机：所有 ROS 进程（含别的终端/遗留栈/rviz2/gazebo/ros2 daemon），
                    并在 --kill 后清理本用户 /dev/shm 里的 FastDDS 残留段
  -h, --help        显示本帮助
EOF
}

while (($#)); do
  case "$1" in
    --kill) DO_KILL=1 ;;
    --keep-newest) KEEP_NEWEST=1; DO_KILL=1 ;;
    -y|--yes) ASSUME_YES=1 ;;
    --domain) DOMAIN_FILTER="${2:?--domain 需要一个值}"; shift ;;
    --timeout) TIMEOUT="${2:?--timeout 需要一个值}"; shift ;;
    --workspace) WORKSPACE="${2:?--workspace 需要一个目录}"; shift ;;
    --no-launch-seeds) USE_LAUNCH_SEEDS=0 ;;
    --all|--global) SCOPE_ALL=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

WORKSPACE=${WORKSPACE%/}

# ---------------------------------------------------------------- 收集进程快照
declare -A PPID_OF=() STAT_OF=() AGE_OF=() CMD_OF=()
PIDS=()
while read -r pid ppid stat age args; do
  [[ -z "${pid:-}" ]] && continue
  PPID_OF[$pid]=$ppid
  STAT_OF[$pid]=$stat
  AGE_OF[$pid]=$age
  CMD_OF[$pid]=$args
  PIDS+=("$pid")
done < <(ps -eo pid=,ppid=,stat=,etimes=,args= 2>/dev/null)

# 保护自身、调用它的 shell，以及所有祖先进程
declare -A PROTECT=()
p=$$
while [[ -n "${p:-}" && "$p" != "0" ]]; do
  PROTECT[$p]=1
  p=${PPID_OF[$p]:-}
done
PROTECT[$PPID]=1

domain_of() {
  # 读不到（权限/已退出）时返回 ?，而不是假装是 0
  local d
  d=$({ tr '\0' '\n' < "/proc/$1/environ"; } 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p')
  printf '%s' "${d:-?}"
}

role_of() {
  local c=$1
  case "$c" in
    *"ros2 launch lite_bringup"*)         echo "bringup-launch" ;;
    *"ros2 launch lite_move_controller"*) echo "move-launch" ;;
    *"ros2 launch lite_calibration"*)     echo "calib-launch" ;;
    *"ros2 launch lite_"*)                echo "launch" ;;
    *move_controller_node*)              echo "move-node" ;;
    *lite_ik_node*)                      echo "ik" ;;
    *task_target_adapter*)               echo "adapter" ;;
    *bridge_node*)                       echo "bridge" ;;
    *ros2_control_node*)                 echo "controller-manager" ;;
    *robot_state_publisher*)             echo "rsp" ;;
    *rviz2*)                             echo "rviz" ;;
    *spawner*)                           echo "spawner" ;;
    *)                                   echo "other" ;;
  esac
}

# ---------------------------------------------------------------- 圈定范围
declare -A SEED=()
for pid in "${PIDS[@]}"; do
  [[ -n "${PROTECT[$pid]:-}" ]] && continue
  cmd=${CMD_OF[$pid]}
  [[ "$cmd" == *"cleanup_ros_processes.sh"* ]] && continue
  seed=0
  if ((SCOPE_ALL)); then
    case "$cmd" in
      */opt/ros/jazzy/*|*_ros2_daemon*|*"ros2 launch"*|*"ros2 run"*|*"ros2 daemon"*|\
      *"ros2 bag"*|*rviz2*|*"gz sim"*|*gazebo*) seed=1 ;;
    esac
  fi
  [[ "$cmd" == *"$WORKSPACE/lite_ws/install/"* ]] && seed=1
  # 任意 lite_* 包的 launch 都算种子：lite_bringup / lite_move_controller /
  # lite_calibration …… 它们的子进程（ros2_control_node、robot_state_publisher）
  # 命令行里不带工作空间路径，只能靠父进程把它们带进范围。
  if ((USE_LAUNCH_SEEDS)) && [[ "$cmd" =~ ros2\ launch\ lite_ ]]; then
    seed=1
  fi
  ((seed)) && SEED[$pid]=1
done

declare -A CHILDREN=()
for pid in "${PIDS[@]}"; do
  p=${PPID_OF[$pid]:-0}
  CHILDREN[$p]+=" $pid"
done

expand() {  # 输出给定种子及其全部后代，每行一个 PID
  local -a queue=("$@")
  declare -A seen=()
  local cur child
  while ((${#queue[@]})); do
    cur=${queue[0]}
    queue=("${queue[@]:1}")
    [[ -n "${seen[$cur]:-}" ]] && continue
    seen[$cur]=1
    echo "$cur"
    for child in ${CHILDREN[$cur]:-}; do
      [[ -n "${PROTECT[$child]:-}" ]] && continue
      [[ -n "${seen[$child]:-}" ]] && continue
      queue+=("$child")
    done
  done
}

declare -A SCOPE=()
while read -r pid; do
  [[ -n "$pid" ]] && SCOPE[$pid]=1
done < <(expand "${!SEED[@]}")

# 域过滤
if [[ -n "$DOMAIN_FILTER" ]]; then
  skipped=0
  for pid in "${!SCOPE[@]}"; do
    dom=$(domain_of "$pid")
    if [[ "$dom" == "$DOMAIN_FILTER" ]]; then
      continue
    fi
    [[ "$dom" == "?" ]] && skipped=$((skipped + 1))
    unset "SCOPE[$pid]"
  done
  ((skipped)) && echo "注意: ${skipped} 个进程读不到 ROS_DOMAIN_ID，已跳过" >&2
fi

if ((${#SCOPE[@]} == 0)); then
  if ((SCOPE_ALL)); then
    echo "没有发现任何 ROS 进程（全机范围）"
  else
    echo "没有发现本工作空间的 ROS 进程（工作空间: $WORKSPACE；试试 --all）"
  fi
  exit 0
fi

# ---------------------------------------------------------------- 是否保留最新
declare -A KEEP=()
if ((KEEP_NEWEST)); then
  declare -A newest=()
  for pid in "${!SEED[@]}"; do
    role=$(role_of "${CMD_OF[$pid]}")
    case "$role" in
      bringup-launch|move-launch) ;;
      *) continue ;;
    esac
    cur=${newest[$role]:-}
    if [[ -z "$cur" ]] || ((AGE_OF[$pid] < AGE_OF[$cur])); then
      newest[$role]=$pid
    fi
  done
  keep_seeds=()
  for role in "${!newest[@]}"; do
    keep_seeds+=("${newest[$role]}")
  done
  while read -r pid; do
    [[ -n "$pid" ]] && KEEP[$pid]=1
  done < <(expand "${keep_seeds[@]}")
fi

declare -a KILL=()
for pid in "${!SCOPE[@]}"; do
  [[ -n "${KEEP[$pid]:-}" ]] && continue
  KILL+=("$pid")
done

# ---------------------------------------------------------------- 打印
echo "工作空间: $WORKSPACE"
printf '%-7s %-7s %-4s %-7s %-19s %-6s %s\n' PID PPID STAT AGE 角色 DOMAIN 命令
printf '%.0s-' {1..110}; echo
for pid in $(printf '%s\n' "${!SCOPE[@]}" | sort -n); do
  role=$(role_of "${CMD_OF[$pid]}")
  dom=$(domain_of "$pid")
  cmd=${CMD_OF[$pid]}
  ((${#cmd} > 60)) && cmd="${cmd:0:57}..."
  mark=" "
  [[ -n "${KEEP[$pid]:-}" ]] && mark="+"
  printf '%-6s%-1s %-7s %-4s %-7s %-19s %-6s %s\n' \
    "$pid" "$mark" "${PPID_OF[$pid]:-}" "${STAT_OF[$pid]:-}" \
    "$(printf '%dm%02ds' $((AGE_OF[$pid]/60)) $((AGE_OF[$pid]%60)))" \
    "$role" "$dom" "$cmd"
done
echo
echo "图例: +  = 保留（--keep-newest）；其余为待清理"
echo "合计: 范围内 ${#SCOPE[@]} 个进程，待清理 ${#KILL[@]} 个"

if ((!DO_KILL)); then
  echo
  echo "只是查询。清理请加 --kill 或 --keep-newest（-y 跳过确认）。"
  exit 0
fi

if ((${#KILL[@]} == 0)); then
  echo "没有需要清理的进程。"
  exit 0
fi

if ((!ASSUME_YES)); then
  if [[ -t 0 ]]; then
    read -r -p "确认终止以上 ${#KILL[@]} 个进程？[y/N] " ans
    [[ "$ans" =~ ^[Yy]$ ]] || { echo "已取消。"; exit 1; }
  else
    echo "非交互环境且未加 -y，拒绝执行。" >&2
    exit 1
  fi
fi

alive() {
  local out=() pid st
  for pid in "$@"; do
    [[ -z "$pid" ]] && continue
    kill -0 "$pid" 2>/dev/null || continue
    st=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
    [[ "$st" == Z* ]] && continue   # 僵尸进程杀不掉，等父进程回收
    out+=("$pid")
  done
  printf '%s\n' "${out[@]}"
}

# 先 CONT：T 状态收不到 TERM
for pid in "${KILL[@]}"; do
  kill -CONT "$pid" 2>/dev/null
done

# 先终止 launch 父进程（会带着子节点退出），再补刀其它进程
declare -a KILL_SEEDS=() KILL_REST=()
for pid in "${KILL[@]}"; do
  if [[ -n "${SEED[$pid]:-}" ]]; then KILL_SEEDS+=("$pid"); else KILL_REST+=("$pid"); fi
done

echo
echo "== 发送 SIGTERM =="
for pid in "${KILL_SEEDS[@]:-}"; do
  [[ -z "${pid:-}" ]] && continue
  kill -TERM "$pid" 2>/dev/null && echo "  TERM $pid ($(role_of "${CMD_OF[$pid]}"))"
done
sleep 1
for pid in "${KILL_REST[@]:-}"; do
  [[ -z "${pid:-}" ]] && continue
  kill -TERM "$pid" 2>/dev/null && echo "  TERM $pid ($(role_of "${CMD_OF[$pid]}"))"
done

deadline=$((SECONDS + TIMEOUT))
while ((SECONDS < deadline)); do
  remaining=$(alive "${KILL[@]}")
  [[ -z "$remaining" ]] && break
  sleep 0.5
done

remaining=$(alive "${KILL[@]}")
if [[ -n "$remaining" ]]; then
  echo "== ${TIMEOUT}s 后仍存活，发送 SIGKILL =="
  for pid in $remaining; do
    kill -KILL "$pid" 2>/dev/null && echo "  KILL $pid"
  done
  sleep 0.5
fi

echo
echo "== 清理结果 =="
survivors=()
for pid in "${KILL[@]}"; do
  st=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ')
  [[ -z "$st" ]] && continue          # 已退出
  [[ "$st" == Z* ]] && continue       # 僵尸，等父进程回收，无需再动
  survivors+=("$pid")
done
if ((${#survivors[@]} == 0)); then
  echo "  已全部退出"
else
  echo "  仍有 ${#survivors[@]} 个存活（可重复执行或手动检查）:"
  for pid in "${survivors[@]}"; do
    printf '  %-7s %s\n' "$pid" "$(ps -o args= -p "$pid" 2>/dev/null | cut -c1-70)"
  done
fi
if ((SCOPE_ALL)) && ((DO_KILL)); then
  echo
  echo "== 收尾（--all）=="
  if command -v ros2 >/dev/null 2>&1; then
    if timeout 5 ros2 daemon stop >/dev/null 2>&1; then
      echo "  ✓ ros2 daemon 已停止"
    else
      echo "  · ros2 daemon 未在运行（或已退出）"
    fi
  else
    echo "  · 找不到 ros2（未载入 ROS 环境），跳过 daemon 停止"
  fi

  mapfile -t shm < <(find /dev/shm -maxdepth 1 \( -name 'fastrtps_*' \
    -o -name 'sem.fastrtps_*' -o -name 'fast_datasharing_*' \) \
    -user "$(id -un)" 2>/dev/null)
  if ((${#shm[@]} > 0)); then
    rm -f -- "${shm[@]}" 2>/dev/null
    echo "  ✓ 已清理 ${#shm[@]} 个本用户 FastDDS 共享内存段"
  else
    echo "  · /dev/shm 无本用户残留"
  fi
  others=$(find /dev/shm -maxdepth 1 \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \) \
    ! -user "$(id -un)" 2>/dev/null | wc -l)
  ((others > 0)) && echo "  ! 仍有 $others 个段属于其他用户（多为 root）—— 需 sudo 清理"
fi

echo
echo "  再次不带参数运行本脚本即可确认当前状态。"
