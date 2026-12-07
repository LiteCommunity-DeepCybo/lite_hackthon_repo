#!/usr/bin/env bash
# =============================================================================
# sync_calibration.sh —— 标定文件同步（src → install）；附带电机归零
# =============================================================================
# 两件事可以分别做：
#
# ① 同步（默认）
#    `lite_bringup` 的默认 calibration_file 走 FindPackageShare('lite_calibration')
#    → 解析到 install/ 里的副本；人工维护的标定通常在 src/。本脚本把 src 的
#    版本同步到 install，**不需要重新 colcon build**（下次 build 也会得到同样内容）。
#
# ② 归零（--zero / --zero-check）
#    直连 CAN 发协议类型 6，把电机**当前位置**写成固件机械零点（持久化）。
#    顺序固定为先 can0（左臂）后 can1（右臂），两条总线必须分开调。
#
# 用法：
#   ./tools/sync_calibration.sh                 # src → install（有差异才写，先备份）
#   ./tools/sync_calibration.sh --check         # 只比较，不写；有差异退出 1
#   ./tools/sync_calibration.sh --zero-check    # 只读：打印各电机当前 mechPos
#   ./tools/sync_calibration.sh --zero          # 归零双臂（持久化！要求确认）
#   ./tools/sync_calibration.sh --zero --sync   # 归零后立即写回已有标定（固定夹具流程）
#   ./tools/sync_calibration.sh --zero --yes    # 跳过交互确认
#   ./tools/sync_calibration.sh --zero --force  # 即使 ros2_control_node 在跑也继续
#   ./tools/sync_calibration.sh --dry-run       # 只打印将做什么
#   ./tools/sync_calibration.sh --src A --dest B          # 指定同步路径
#   ./tools/sync_calibration.sh --zero-can0-ids "11 12"   # 指定左臂 CAN ID
#   ./tools/sync_calibration.sh --zero-can1-ids "21 22"   # 指定右臂 CAN ID
#
# 退出码：0 成功/一致；1 有差异或失败；2 用法错误
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

SRC_DEFAULT="$WORKSPACE/lite_ws/src/lite_motor_controller/lite_calibration/config/calibration.yaml"
DEST_DEFAULT="$WORKSPACE/lite_ws/install/lite_calibration/share/lite_calibration/config/calibration.yaml"

SRC="$SRC_DEFAULT"
DEST="$DEST_DEFAULT"
ACTION="sync"          # sync | check | zero | zero-check
DRY_RUN=0
BACKUP=1
ASSUME_YES=0
FORCE=0
DO_SYNC=0          # --zero 后是否立即同步标定文件

# 默认 CAN ID：与 URDF 的映射一致（左臂 11-18，右臂 21-28）
CAN0_IDS=(11 12 13 14 15 16 17 18)
CAN1_IDS=(21 22 23 24 25 26 27 28)

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

fail() { printf '✗ %s\n' "$1" >&2; exit 1; }
warn() { printf '! %s\n' "$1" >&2; }

while (( $# )); do
  case "$1" in
    --check)          ACTION="check" ;;
    --zero)           ACTION="zero" ;;
    --sync)           DO_SYNC=1 ;;
    --zero-check)     ACTION="zero-check" ;;
    --yes)            ASSUME_YES=1 ;;
    --force)          FORCE=1 ;;
    --dry-run)        DRY_RUN=1 ;;
    --no-backup)      BACKUP=0 ;;
    --src)            SRC="${2:?--src 需要路径}"; shift ;;
    --dest)           DEST="${2:?--dest 需要路径}"; shift ;;
    --zero-can0-ids)  read -r -a CAN0_IDS <<< "${2:?--zero-can0-ids 需要 ID 列表}"; shift ;;
    --zero-can1-ids)  read -r -a CAN1_IDS <<< "${2:?--zero-can1-ids 需要 ID 列表}"; shift ;;
    -h|--help)        usage; exit 0 ;;
    *)                printf '✗ 未知参数：%s（用 --help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

if (( DO_SYNC )) && [[ "$ACTION" != "zero" ]]; then
  printf '✗ --sync 只能与 --zero 一起用（当前动作：%s）\n' "$ACTION" >&2
  exit 2
fi

# ---------------------------------------------------------------------------
# 归零
# ---------------------------------------------------------------------------
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

ensure_ros() {
  command -v ros2 >/dev/null 2>&1 || quiet_source /opt/ros/jazzy/setup.bash
  command -v ros2 >/dev/null 2>&1 || fail "找不到 ros2 —— 这台机器还没装 ROS 2 Jazzy"
  quiet_source "$WORKSPACE/lite_ws/install/setup.bash"
  ros2 pkg prefix lite_driver >/dev/null 2>&1 \
    || fail "找不到 lite_driver —— 先跑 ./tools/build.sh 生成 install/"
}

zero_precheck_readout() {
  local iface
  echo "归零前各电机 mechPos（只读，用来确认是否在固定夹具零位）："
  for iface in can0 can1; do
    local -a ids
    if [[ "$iface" == "can0" ]]; then ids=("${CAN0_IDS[@]}"); else ids=("${CAN1_IDS[@]}"); fi
    (( ${#ids[@]} )) || continue
    echo "  --- $iface ---"
    ros2 run lite_driver set_zero "$iface" "${ids[@]}" --check 2>&1 \
      | sed -n '/mechPos/,$p' | sed 's/^/    /' || true
  done
  echo
  echo "  ⚠ 若上面出现远离 0 的读数，说明当前姿态不是这份备份标定所依据的零位；"
  echo "    此时写回备份文件里的 offset 会让整条臂的姿态整体偏移。"
  echo
}

do_zero() {
  ensure_ros

  echo "============================================================"
  echo " 电机归零（写固件机械零点，持久化、断电不丢）"
  echo "   can0（左臂）: ${CAN0_IDS[*]}"
  echo "   can1（右臂）: ${CAN1_IDS[*]}"
  echo "============================================================"

  if [[ "$ACTION" == "zero-check" ]]; then
    echo "   只读模式：仅打印各电机当前 mechPos，不修改任何东西"
  fi

  # 总线争用：ros2_control_node 会 10 Hz 轮询电机，导致写零后回读仍是旧值
  if [[ "$ACTION" == "zero" ]] && (( ! FORCE )) && pgrep -f 'ros2_control_node' >/dev/null 2>&1; then
    fail "检测到 ros2_control_node 仍在运行。

  它会以 10 Hz 轮询电机、与 set_zero 抢同一条 CAN 总线，典型表现是
  「写零帧发出去了，回读却还是旧值」，看起来像归零无效。

  先停掉 bringup（./tools/safe_stop.sh 或 Ctrl-C），或确认无碍后加 --force 继续。"
  fi

  if [[ "$ACTION" == "zero" ]] && (( DO_SYNC )) && (( ! DRY_RUN )); then
    zero_precheck_readout
  fi

  if [[ "$ACTION" == "zero" ]] && (( ! ASSUME_YES )) && (( ! DRY_RUN )); then
    echo
    echo "------------------------------------------------------------"
    if (( DO_SYNC )); then
      echo "  本次为「固定夹具流程」：归零后会立即把已有标定文件写回 install/。"
      echo "  前提是当前姿态正好是该文件所依据的零位；否则姿态会整体偏移。"
    else
      echo "  归零后所有角度读数基准改变，calibration.yaml 的 homing_offset 全部作废。"
    fi
    echo "  请确认当前物理姿态就是你要的机械零点。"
    echo "------------------------------------------------------------"
    local ans=""
    read -r -p "确认无误请输入 yes 回车（其他输入取消）: " ans || ans=""
    [[ "$ans" == "yes" ]] || fail "未确认，已取消归零"
  fi

  local -i rc=0
  local iface
  for iface in can0 can1; do
    local -a ids
    if [[ "$iface" == "can0" ]]; then ids=("${CAN0_IDS[@]}"); else ids=("${CAN1_IDS[@]}"); fi
    (( ${#ids[@]} )) || continue

    echo
    echo "--- $iface: ${ids[*]} ---"
    if (( DRY_RUN )); then
      if [[ "$ACTION" == "zero-check" ]]; then
        echo "   [dry-run] ros2 run lite_driver set_zero $iface ${ids[*]} --check"
      else
        echo "   [dry-run] ros2 run lite_driver set_zero $iface ${ids[*]} --yes"
      fi
      continue
    fi

    local -a cmd=(run lite_driver set_zero "$iface" "${ids[@]}")
    if [[ "$ACTION" == "zero-check" ]]; then
      cmd+=(--check)
    else
      cmd+=(--yes)
    fi

    if ! ros2 "${cmd[@]}"; then
      echo "   ✗ $iface 执行失败"
      rc=1
    fi
  done

  if [[ "$ACTION" == "zero" ]] && (( rc == 0 )) && (( ! DRY_RUN )); then
    echo
    echo "归零完成。固件零点已变，接下来应重新标定："
    echo "  ros2 launch lite_calibration calibrate.launch.py        # 终端 1"
    echo "  ros2 run lite_calibration calibrate \\"
    echo "      --output src/lite_motor_controller/lite_calibration/config/calibration.yaml"
    echo "  ./tools/sync_calibration.sh                             # 同步到 install/"
  fi
  return "$rc"
}


do_sync() {
  # 内含 python heredoc，下面保持原缩进以免破坏其缩进

  # ---------------------------------------------------------------------------
  # 同步
  # ---------------------------------------------------------------------------
  echo "============================================================"
  echo " 同步标定文件 src → install"
  echo "   src : $SRC"
  echo "   dest: $DEST"
  echo "============================================================"

  [[ -f "$SRC" ]] || fail "找不到源标定文件：$SRC"
  [[ -s "$SRC" ]] || fail "源标定文件是空的：$SRC"

  DEST_DIR="$(dirname "$DEST")"
  if [[ ! -d "$DEST_DIR" ]]; then
    fail "install 里没有 lite_calibration（缺 $DEST_DIR）
    先跑一次 ./tools/build.sh 生成 install/，再来同步。"
  fi

  if [[ -L "$DEST" ]]; then
    if [[ "$(readlink -f "$DEST")" == "$(readlink -f "$SRC")" ]]; then
      echo "   两者是同一个文件（colcon --symlink-install），无需同步"
      exit 0
    fi
  fi

  if ! /usr/bin/python3 - "$SRC" <<'PY'
import sys, yaml
p = sys.argv[1]
try:
    data = yaml.safe_load(open(p, encoding='utf-8'))
except Exception as exc:
    print(f'  YAML 解析失败: {exc}', file=sys.stderr); sys.exit(1)
if not isinstance(data, dict) or not data:
    print('  内容不是非空的映射（关节名 → 字段）', file=sys.stderr); sys.exit(1)
for name, spec in data.items():
    if not isinstance(spec, dict):
        print(f'  关节 {name} 的条目不是映射', file=sys.stderr); sys.exit(1)
    if 'id' not in spec:
        print(f'  关节 {name} 缺少 id', file=sys.stderr); sys.exit(1)
    if 'homing_offset' not in spec and 'closed_position' not in spec:
        print(f'  关节 {name} 既没有 homing_offset 也没有 closed_position', file=sys.stderr); sys.exit(1)
print(f'  校验通过：{len(data)} 个关节')
PY
  then
    fail "源标定文件看起来不是合法的 calibration.yaml"
  fi

  SRC_SUM="$(sha256sum "$SRC" | cut -d' ' -f1)"
  if [[ -f "$DEST" ]]; then
    DEST_SUM="$(sha256sum "$DEST" | cut -d' ' -f1)"
  else
    DEST_SUM=""
  fi

  if [[ "$SRC_SUM" == "$DEST_SUM" ]]; then
    echo "   已一致，无需操作（sha256 ${SRC_SUM:0:12}…）"
    exit 0
  fi

  if [[ "$ACTION" == "check" ]]; then
    echo "   有差异："
    echo "     src  ${SRC_SUM:0:12}…  $(stat -c %y "$SRC" | cut -d. -f1)"
    echo "     dest ${DEST_SUM:0:12}…  $([[ -f "$DEST" ]] && stat -c %y "$DEST" | cut -d. -f1 || echo '不存在')"
    exit 1
  fi

  if (( DRY_RUN )); then
    echo "   [dry-run] 将执行："
    if (( BACKUP )) && [[ -f "$DEST" ]]; then
      echo "     cp -a \"$DEST\" \"$DEST.bak.<时间戳>\""
    fi
    echo "     cp -a \"$SRC\" \"$DEST\""
    exit 0
  fi

  if (( BACKUP )) && [[ -f "$DEST" ]]; then
    BAK="$DEST.bak.$(date +%Y%m%d-%H%M%S)"
    cp -a "$DEST" "$BAK"
    echo "   已备份旧文件：$BAK"
  fi

  cp -a "$SRC" "$DEST"

  NEW_SUM="$(sha256sum "$DEST" | cut -d' ' -f1)"
  if [[ "$NEW_SUM" != "$SRC_SUM" ]]; then
    fail "写入后校验不一致（src ${SRC_SUM:0:12}… / dest ${NEW_SUM:0:12}…）"
  fi

  echo "   ✓ 已同步（sha256 ${NEW_SUM:0:12}…，$(stat -c %s "$DEST") 字节）"
  echo
  echo " 重启 bringup 即生效；不需要 colcon build。"
  echo " 注意：下一次 colcon build 会用 src 的版本重新生成 install 副本（内容相同）。"


}

if [[ "$ACTION" == "zero" || "$ACTION" == "zero-check" ]]; then
  do_zero
  rc=$?
  if (( rc == 0 )) && [[ "$ACTION" == "zero" ]] && (( DO_SYNC )); then
    echo
    do_sync || rc=$?
    if (( rc == 0 )); then
      echo
      echo "下一步（验证）：重启 bringup，核对 /joint_states 与实物姿态："
      echo "  ros2 topic echo /joint_states --once"
    fi
  fi
  exit "$rc"
fi

do_sync
exit $?
