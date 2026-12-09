#!/bin/bash
# 停掉抓取 agent 相关的所有板端进程（bringup / 运控 / 头相机 / 运动服务 / ros2 daemon）
# 用法：bash scripts/down.sh
set -o pipefail

PATTERNS='[g]rasp_server.py|[l]ite_grasp_agent.motion_service|[r]ealsense2|[l]ite_bringup|[m]ove_controller|[g]ripper_node|[l]ite_ik_node|[r]os2_control_node|[l]ite_bridge|[l]ite_driver|[r]obot_state_publisher|[s]pawner|[r]os2-daemon'

echo "== TERM"
for p in $(pgrep -f "$PATTERNS" 2>/dev/null); do kill -TERM "$p" 2>/dev/null; done
sleep 5

echo "== KILL"
for p in $(pgrep -f "$PATTERNS" 2>/dev/null); do kill -9 "$p" 2>/dev/null; done
sleep 2

left=$(pgrep -f "$PATTERNS" 2>/dev/null | wc -l)
echo "剩余进程: $left"
echo "ros2_shield cgroup: $(wc -l < /sys/fs/cgroup/ros2_shield/cgroup.procs 2>/dev/null || echo NA)"
