#!/bin/bash
# 只（重）启头相机：关红外、15 fps（D435i 在板端 USB 带宽紧张，30fps+2×IR 会
# 偶发 "Depth stream start failure"，之后 color/depth 全停）。
set -o pipefail
source /opt/ros/jazzy/setup.bash
source /root/lite_ws/install/setup.bash
# 不设默认域（SKILL §0.-1）：读环境变量；没有就弹窗确认（LITE_ROS_DOMAIN_ID 只是候选）
_PF="${LITE_PREFLIGHT:-${LITE_GRASP_PKG:-$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/../.." && pwd)}/scripts/preflight.sh}"
[ -f "$_PF" ] || { echo "[cam] 缺少 $_PF（SKILL §0.-1）" >&2; exit 4; }
ROS_DOMAIN_ID="$(bash "$_PF" domain --fresh)" || { echo "[cam] domain 未确认（SKILL §0.-1）" >&2; exit 3; }
export ROS_DOMAIN_ID
cd /root/lite_ws || exit 1

for p in $(pgrep -f "[r]ealsense2_camera"); do kill -9 "$p" 2>/dev/null; done
sleep 3

setsid ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  enable_infra1:=false enable_infra2:=false \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 \
  > /root/grasp_cam.log 2>&1 < /dev/null &

sleep 12
echo "--- 进程"; pgrep -af "[r]ealsense2_camera" | head -2
echo "--- color hz"; timeout 8 ros2 topic hz /camera/camera/color/image_raw 2>&1 | tail -2
echo "--- depth hz"; timeout 8 ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw 2>&1 | tail -2
echo "--- 日志尾"; tail -3 /root/grasp_cam.log
