#!/bin/bash
# 端到端跑一次：识别 -> 规划 -> 居中 -> 下探 -> 闭爪 -> 抬升验证 -> 回 demo -> 下垂
# 用法（板端）：bash scripts/run_once.sh [--dry-run] [--keep] [--place] [--y-bias 0.008]
#                [--mode auto|color] [--color red] [--pick largest|nearest|highest|first]
set -o pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source /root/lite_ws/install/setup.bash
export PYTHONPATH="${BUNDLE}:${PYTHONPATH:-}"
: "${ROS_DOMAIN_ID:?请先 export ROS_DOMAIN_ID（不要写死）}"
export LITE_GRASP_OUT=/root/grasp_runs

mkdir -p "${LITE_GRASP_OUT}"
cd "${BUNDLE}" || exit 1
exec ros2-shield /usr/bin/python3 -m lite_grasp_agent.agent --auto "$@"
