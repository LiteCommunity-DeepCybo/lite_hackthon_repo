#!/bin/bash
# 板端起栈：bringup + 运控 + 头相机 + 运动服务，全部在 ros2-shield（CPU 5-7）里。
# 用法（板端）：bash scripts/up.sh
set -o pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"
WS=/root/lite_ws

source /opt/ros/jazzy/setup.bash
source ${WS}/install/setup.bash
export PYTHONPATH="${BUNDLE}:${PYTHONPATH:-}"
: "${ROS_DOMAIN_ID:?请先 export ROS_DOMAIN_ID（不要写死）}"
export LITE_GRASP_OUT=/root/grasp_runs
cd ${WS} || exit 1

# 幂等保护：已有栈在跑就拒绝启动（两份 ros2_control_node 会让运控接到错误的那份，
# 表现为"切 HOLD 失败：hold_controller 未加载"→ FAULT）
BUSY=$(pgrep -c -f '[r]os2_control_node|[l]ite_bridge|[m]ove_controller' 2>/dev/null || true)
if [ "${BUSY:-0}" -gt 0 ] 2>/dev/null; then
  echo "!! 检测到已在运行的栈（$BUSY 个进程），请先 bash scripts/down.sh" >&2
  exit 2
fi

echo "== 1/4 bringup（can1 左 / can2 右，16 关节）"
setsid ros2-shield ros2 launch lite_bringup lite_bringup.launch.py \
  mode:=arms_grippers controller:=modes control_mode:=mit \
  source_names:=lite_move_controller \
  can_interface_left:=can1 can_interface_right:=can2 \
  > /root/grasp_bringup.log 2>&1 < /dev/null &
sleep 24

echo "== 等待控制器加载（hold/tracking/zero_torque 三者都在）"
for i in $(seq 1 30); do
  if timeout 10 ros2 control list_controllers 2>/dev/null | grep -q hold_controller; then
    echo "  控制器就绪（第 $i 次探测）"
    break
  fi
  sleep 2
done

echo "== 2/4 运控（impedance，joint_speed 见 config/grasp_params.yaml = 0.10）"
setsid ros2-shield ros2 launch lite_move_controller move_controller.launch.py \
  mode:=impedance joint_mode:=arms_grippers gripper_position:=0.040 \
  params_file:="${BUNDLE}/config/grasp_params.yaml" \
  > /root/grasp_move.log 2>&1 < /dev/null &
sleep 20

echo "== 3/4 头相机（RealSense，对齐深度，1280x720x30）"
setsid ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true \
  rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=1280x720x30 \
  > /root/grasp_cam.log 2>&1 < /dev/null &
sleep 8

echo "== 4/4 运动服务（唯一发布者，50 Hz 常驻；taskset 绑 CPU 0-3，不进 ros2-shield）"
setsid taskset -c 0,1,2,3 /usr/bin/python3 -m lite_grasp_agent.motion_service \
  > /root/grasp_service.log 2>&1 < /dev/null &
sleep 6

echo "-- 运动服务日志："
tail -3 /root/grasp_service.log
echo "-- 关节反馈："
timeout 8 ros2 topic echo /joint_states --once --field name 2>/dev/null | tr -d '\n' | head -c 400; echo
echo "== 完成。下一步：bash scripts/run_once.sh"
