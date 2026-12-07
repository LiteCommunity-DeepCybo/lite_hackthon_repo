#!/usr/bin/env bash
# dsh / 其它 MCP 客户端的 stdio 入口：把当前 bundle 的 lite_calib_agent 起成 MCP 服务。
#
#   /root/lite_calib_agent/scripts/agent_mcp.sh
#
# 说明：
#  * ROS 必须在这里 source —— dsh 拉起的进程没有登录 shell 的 ROS 环境；
#  * PYTHONPATH 同时包含本 bundle 与 /root/lite_grasp_agent（复用板模型/运动学/运动服务客户端）；
#  * 不进 ros2-shield：标定只在被调用时干活，绑 CPU 0-4，避免和桥/运控抢 5-7；
#  * 本服务**不会**另起 motion_service，只复用已在跑的 5599（两套栈并存会互相打架）。
set -eo pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/jazzy/setup.bash >&2
source /root/lite_ws/install/setup.bash >&2

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export LITE_CALIB_OUT="${LITE_CALIB_OUT:-/root/grasp_runs/handeye_v2}"
export PYTHONPATH="${BUNDLE}:/root/lite_grasp_agent${PYTHONPATH:+:$PYTHONPATH}"

exec taskset -c 0-4 /usr/bin/python3 -m lite_calib_agent.mcp_server "$@"
