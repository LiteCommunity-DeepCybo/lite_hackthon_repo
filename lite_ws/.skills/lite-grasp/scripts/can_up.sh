#!/usr/bin/env bash
# CAN 总线拉起/检查（lite-grasp SKILL §0.-1③ 的手工入口）。
#
# 现场现象（2026-12-07）：USB-CAN 适配器重新枚举后 can0/can1 变回 DOWN，
# 桥拿不到电机 -> stack.up() 报 joints_ready=false、/joint_states 无数据。
# 标准做法（README）：sudo ip link set canN up type can bitrate 1000000
#
# 用法：
#   scripts/can_up.sh            # 检查 + 自动拉起（先 sudo -n，再 pkexec 弹授权框）
#   scripts/can_up.sh --no-bring # 只检查，不动接口
#   LITE_CAN_IFACES="can0 can1" LITE_CAN_BITRATE=1000000 scripts/can_up.sh
set -uo pipefail
_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
WS="${LITE_WS:-$(dirname "$_SELF_DIR")}"
exec /usr/bin/python3 "${WS}/scripts/preflight.py" can "$@"
