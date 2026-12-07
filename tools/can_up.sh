#!/usr/bin/env bash
# =============================================================================
# can_up.sh —— CAN 口检查 / 拉起（can0=左臂, can1=右臂）+ 电机在线扫描
# =============================================================================
# 为什么单独一个脚本：CAN 口**每次重启/重新插拔都会回到 DOWN**，而 DOWN 的表现是
# "RViz 里没有手臂"——ros2_control 在 configure 阶段打不开 SocketCAN，直接 abort，
# 于是 joint_state_broadcaster 根本没起来，/joint_states 没有发布者 → 没有 TF。
# 日志里那行才是线索：
#   [lite_driver]: Interface 'can1' is not up (flags=0x80)
#
# CAN 起来了也不代表电机在总线上，所以检查完之后会再跑一遍 robstride_discover：
#   can0 → 左臂，can1 → 右臂；found: 0 说明没上电 / CANH-CANL 接反 / 没终端电阻。
#
# 用法：
#   tools/can_up.sh                 # 检查 CAN 口 + 扫描电机（不需要 root）
#   sudo tools/can_up.sh apply      # 把 DOWN 的口真正拉起，然后再扫描
#   tools/can_up.sh --no-scan       # 只查 CAN 口，不扫描电机
#
# 环境变量：
#   BITRATE=1000000   波特率（与 URDF 的 baudrate 一致）
#   CAN_L=can0        左臂接口名
#   CAN_R=can1        右臂接口名
#
# 退出码：0 = CAN 口正常且扫描到电机；1 = 有口没起来 / 没扫到电机；2 = 用法错误
# =============================================================================
set -uo pipefail

BITRATE="${BITRATE:-1000000}"          # 与 URDF 的 baudrate 一致
IFACES=("${CAN_L:-can0}" "${CAN_R:-can1}")

mode="check"
scan=1
for arg in "$@"; do
  case "$arg" in
    apply)      mode="apply" ;;
    check|"")   mode="check" ;;
    --no-scan)  scan=0 ;;
    -h|--help)  sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)          echo "✗ 未知参数：$arg（用 --help 看用法）" >&2; exit 2 ;;
  esac
done

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

# 逐个读接口状态，结果写进 UP_IFACES / DOWN_SEEN
probe_ifaces() {
  local quiet=""
  [ "${1:-}" = "quiet" ] && quiet=1
  UP_IFACES=()
  DOWN_SEEN=0
  local i st
  for i in "${IFACES[@]}"; do
    st=$(ip -br link show "$i" 2>/dev/null | awk '{print $2}')
    if [ -z "$st" ]; then
      [ -n "$quiet" ] || echo "  ✗ $i 不存在（USB-CAN 没插？）"
      DOWN_SEEN=1
    elif [ "$st" = "UP" ]; then
      [ -n "$quiet" ] || echo "  ✓ $i 已 UP"
      UP_IFACES+=("$i")
    else
      [ -n "$quiet" ] || echo "  ✗ $i 是 $st"
      DOWN_SEEN=1
    fi
  done
}

probe_ifaces

if [ "$DOWN_SEEN" -eq 0 ]; then
  echo "CAN 口正常（bitrate 应为 $BITRATE）"
elif [ "$mode" = "apply" ]; then
  if [ "$(id -u)" -ne 0 ]; then
    echo "✗ apply 需要 root：sudo $0 apply" >&2
    exit 1
  fi
  echo "拉起 CAN 口"
  for i in "${IFACES[@]}"; do
    # 已 UP 的接口直接 up type can 会报 Device or resource busy，必须先 down
    ip link set "$i" down 2>/dev/null || true
    if ip link set "$i" up type can bitrate "$BITRATE" 2>/dev/null; then
      echo "  ✓ $i 已拉起"
    else
      echo "  ✗ $i 拉起失败"
    fi
  done
  probe_ifaces quiet
  if [ "$DOWN_SEEN" -eq 0 ]; then
    echo "CAN 口就绪（bitrate $BITRATE）：${UP_IFACES[*]}"
  else
    echo "✗ 仍有接口没起来，按 README「1. 打开 CAN」里的手动命令排查"
  fi
else
  echo
  echo "需要拉起（每次开机/插拔后都要做一次）："
  for i in "${IFACES[@]}"; do
    echo "  sudo ip link set $i up type can bitrate $BITRATE"
  done
fi

RC=0
[ "$DOWN_SEEN" -ne 0 ] && RC=1

# ---------------------------------------------------------------------------
# 电机在线扫描：can0 = 左臂，can1 = 右臂
# ---------------------------------------------------------------------------
if [ "$scan" -eq 1 ]; then
  echo
  echo "电机扫描（robstride_discover）"

  if ! command -v ros2 >/dev/null 2>&1; then
    quiet_source /opt/ros/jazzy/setup.bash
  fi
  quiet_source "$WS/lite_ws/install/setup.bash"

  if ! ros2 pkg prefix lite_driver >/dev/null 2>&1; then
    echo "  ! 找不到 lite_driver（先 ./tools/build.sh），跳过扫描"
  else
    for i in "${UP_IFACES[@]:-}"; do
      [ -n "$i" ] || continue
      out="$(timeout 30 ros2 run lite_driver robstride_discover --iface "$i" 2>&1)"
      n="$(printf '%s\n' "$out" | sed -n 's/.*found *: *\([0-9][0-9]*\) actuator.*/\1/p' | head -1)"
      if [ -z "$n" ]; then
        echo "  ✗ $i 扫描失败："
        printf '%s\n' "$out" | tail -4 | sed 's/^/       /'
        RC=1
      elif [ "$n" -eq 0 ]; then
        echo "  ✗ $i 没扫到电机（found: 0）—— 查上电 / CANH-CANL 接反 / 终端电阻"
        RC=1
      else
        ids="$(printf '%s\n' "$out" | sed -n 's/^ *id=\([0-9][0-9]*\) .*/\1/p' | paste -sd, -)"
        echo "  ✓ $i 发现 $n 个电机（id: ${ids:-?}）"
      fi
    done
  fi
fi

exit "$RC"
