#!/bin/bash
# 只（重）启"唯一发布者运动服务"（不动 bringup / 运控 / 相机）。
# 改了 motion_service.py 之后必须跑这个——运行中的进程用的还是旧代码。
# 用法（板端）：bash scripts/svc.sh
set -o pipefail

# PYTHONPATH 跟着脚本所在 bundle 走，/root/lite_grasp_agent 和
# /root/lite_grasp_agent_bundle_new 两份都能直接用（原先写死 /root/lite_grasp_agent）
BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source /root/lite_ws/install/setup.bash
# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${LITE_GRASP_PKG:-$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/../.." && pwd)}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[svc] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain --fresh)" || { echo "[svc] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
export LITE_GRASP_OUT=${LITE_GRASP_OUT:-/root/grasp_runs}
export PYTHONPATH=${BUNDLE}:${PYTHONPATH:-}
cd /root/lite_ws || exit 1

for p in $(pgrep -f "[l]ite_grasp_agent.motion_service"); do kill -9 "$p" 2>/dev/null; done
sleep 2

# 注意：运动服务是**客户端发布者**，绝不能放进 ros2_shield 的隔离核（CPU 5-7）：
# 它 50 Hz 的 Python 流会和桥/运控抢 CPU，导致"活跃源注入超时 → 桥 SAFE_HOLD
# → 仲裁 IDLE → 双臂泄力"（2026-11-12 实测踩过）。隔离核只留给桥 + 运控。
setsid taskset -c 0,1,2,3 /usr/bin/python3 -m lite_grasp_agent.motion_service \
  > /root/grasp_service.log 2>&1 < /dev/null &

for i in $(seq 1 20); do
  sleep 1
  if ss -ltn 2>/dev/null | grep -q 5599; then
    echo "motion service up (${i}s)"
    break
  fi
done
tail -2 /root/grasp_service.log
