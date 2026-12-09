#!/usr/bin/env bash
# 安装后自检（**只读**：不动机械臂、不写标定数据）。
# 用法:  bash <skill>/scripts/doctor.sh
# 目的: 换一台电脑装完之后，跑这一条就能知道"能不能直接用"。
set -uo pipefail

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
SKILL_DIR="$(dirname "$SELF_DIR")"

_find_ws() {
    local d="$1"
    while [ "$d" != "/" ] && [ -n "$d" ]; do
        [ -d "$d/src" ] && [ -d "$d/install" ] && { printf '%s\n' "$d"; return 0; }
        d="$(dirname "$d")"
    done
    return 1
}
WS="${LITE_WS:-$(_find_ws "$SKILL_DIR" || printf '%s\n' "$(dirname "$SKILL_DIR")")}"
PKG="${LITE_GRASP_PKG:-$SKILL_DIR}"
OUT="${LITE_GRASP_OUT:-$WS/grasp_runs}"
CALIB_ROOT="${LITE_CALIB_ROOT:-$HOME/.calib}"

ok=0; bad=0; warn=0
chk() { if eval "$2" >/dev/null 2>&1; then echo "✅ $1"; ok=$((ok+1)); else echo "❌ $1"; bad=$((bad+1)); fi; }
chkw() { if eval "$2" >/dev/null 2>&1; then echo "✅ $1"; ok=$((ok+1)); else echo "⚠️  $1（可选）"; warn=$((warn+1)); fi; }

echo "== 路径 =="
echo "   skill = $SKILL_DIR"
echo "   ws    = $WS"
echo "   out   = $OUT"
echo "   calib = $CALIB_ROOT"

echo "== 依赖 =="
chk "ROS jazzy" "test -f /opt/ros/jazzy/setup.bash"
chk "工作区 install/setup.bash" "test -f '$WS/install/setup.bash'"
chk "python numpy" "python3 -c 'import numpy'"
chk "python opencv" "python3 -c 'import cv2'"
chk "python pinocchio（已 source ROS 时才有）" "bash -c 'source /opt/ros/jazzy/setup.bash; python3 -c \"import pinocchio\"'"
chk "URDF" "test -f '$WS/src/Lite_IK_node/config/model/lite_000_asm.urdf'"
chk "lite_grasp_agent 可导入" "bash -c 'PYTHONPATH=$PKG:\$PYTHONPATH python3 -c \"import lite_grasp_agent\"'"
chk "grab_flow.py 可执行" "test -f '$PKG/scripts/grab_flow.py'"

echo "== 标定数据（§0.5 八项，只读）=="
if bash "$PKG/scripts/preflight.sh" calib --no-gui 2>/dev/null | grep -q '"ok": true'; then
    echo "✅ 标定数据检查通过"
    ok=$((ok+1))
else
    echo "❌ 标定数据检查不通过（跑 preflight.sh calib 看是哪一项）"
    bad=$((bad+1))
fi

echo "== 可选 =="
chkw "CAN can0/can1 存在且 UP" "ip -details link show can0 | grep -q 'state UP'"
chkw "pytest" "python3 -c 'import pytest'"

echo
echo "结论：通过 $ok 项，失败 $bad 项，可选未就绪 $warn 项"
[ "$bad" -eq 0 ] && echo "→ 这台机器可以直接用（先 export ROS_DOMAIN_ID 或让 preflight 弹窗确认 domain）"
[ "$bad" -ne 0 ] && echo "→ 先补齐 ❌ 项；标定相关的看 lite-camera-calibration skill 的 scripts/env.sh"
exit $([ "$bad" -eq 0 ] && echo 0 || echo 5)
