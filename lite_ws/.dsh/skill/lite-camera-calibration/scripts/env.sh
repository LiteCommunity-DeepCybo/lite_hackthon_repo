#!/usr/bin/env bash
# 本机标定环境自检（只读，不动机械臂、不改文件）。
# 用法: bash scripts/env.sh
set -uo pipefail

BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"
if [ -z "${LITE_WS:-}" ]; then
  _d="$BUNDLE"
  while [ "$_d" != "/" ]; do
    if [ -d "$_d/src" ] && [ -d "$_d/install" ]; then WS="$_d"; break; fi
    _d="$(dirname "$_d")"
  done
  WS="${WS:-$HOME/lite_ws}"
fi
CALIB_ROOT="${LITE_CALIB_ROOT:-$HOME/.calib}"
ok=0; bad=0
chk() { if eval "$2" >/dev/null 2>&1; then echo "✅ $1"; ok=$((ok+1)); else echo "❌ $1"; bad=$((bad+1)); fi; }

echo "== 系统 =="
if grep -qi microsoft /proc/version 2>/dev/null; then
  echo "   工作台: WSL（YUV 可能不可用；确认 USB/IP 链路）"
else
  echo "   工作台: 纯 Linux（标定用 YUV 1280x720）"
fi
chk "ROS jazzy"            "test -f /opt/ros/jazzy/setup.bash"
chk "工作区 install"       "test -f $WS/install/setup.bash"
chk "pinocchio 可导入"     "python3 -c 'import pinocchio'"
chk "opencv 可导入"        "python3 -c 'import cv2'"
if [ -n "${ROS_DOMAIN_ID:-}" ]; then
  echo "   ROS_DOMAIN_ID=$ROS_DOMAIN_ID（来自环境）"
else
  echo "   ROS_DOMAIN_ID 未设置：world_calib/head_depth_imu/agent_mcp 运行时会弹窗确认"
  echo "   → 手动确认：bash $WS/scripts/preflight.sh domain --fresh"
fi

echo
echo "== CAN =="
for c in can0 can1 can2 can3; do
  if ip -br link show "$c" 2>/dev/null | grep -q "UP"; then
    echo "   ✅ $c UP"; ok=$((ok+1))
  else
    echo "   ⚠️  $c 未 UP（root: ip link set $c up type can bitrate <bps>）"
  fi
done

echo
echo "== 相机 =="
echo "   video 节点:"
for v in /sys/class/video4linux/video*; do
  [ -e "$v" ] || continue
  printf "     %-8s %s\n" "$(basename "$v")" "$(cat "$v/name" 2>/dev/null)"
done
echo "   腕相机 by-path:"
ls /dev/v4l/by-path/*video-index0 2>/dev/null | sed 's/^/     /'
echo "   ⚠️  左右归属用“只动一条臂，看哪台整幅画面在动”判定，不要写死 /dev/videoN。"

echo
echo "== 文件 =="
chk "板模型 board.json"     "test -f ${LITE_CALIB_BOARD:-$CALIB_ROOT/board.json}"
GP="${LITE_GRASP_PKG:-$WS/.dsh/skills/lite-grasp}"
chk "外参 handeye.json"     "test -f ${LITE_CALIB_JSON:-$GP/config/wrist_camera_handeye.json}"
chk "URDF"                  "test -f ${LITE_URDF:-$WS/src/Lite_IK_node/config/model/lite_000_asm.urdf}"
chk "手眼代码包"           "test -d $BUNDLE/lite_calib_agent"

echo
echo "== 栈 =="
if (exec 3<>/dev/tcp/127.0.0.1/5599) 2>/dev/null; then echo "   ✅ motion service 5599"; ok=$((ok+1)); else echo "   ⚠️  motion service 未起"; fi
if pgrep -f 'realsense2_camer[a]_node' >/dev/null; then echo "   ✅ realsense 在跑"; else echo "   ⚠️  realsense 未起（world/头相机验证需要）"; fi
if pgrep -f 'move_controller_nod[e]' >/dev/null; then echo "   ✅ move_controller 在跑"; else echo "   ⚠️  move_controller 未起（手眼采集需要）"; fi

echo
echo "== 目录约定 =="
echo "   标定数据根目录: $CALIB_ROOT（所有标定数据只放这里）"
echo "   本次标定目录: ${LITE_CALIB_OUT:-$CALIB_ROOT/dsh_calib_<N>}"
if compgen -G "$CALIB_ROOT/dsh_calib_*/final_extrinsics.json" >/dev/null; then
  echo "   ✅ 已有标定存档: $(ls -dt $CALIB_ROOT/dsh_calib_*/final_extrinsics.json | head -1)"
else
  echo "   ⚠️  $CALIB_ROOT 下暂无 final_extrinsics.json（首次标定正常）"
fi
if [ -d "$CALIB_ROOT/current" ]; then
  echo "   ✅ 已部署快照: $CALIB_ROOT/current"
fi
echo "   （每次标定新建 ~/.calib/dsh_calib_x；每个位姿存 head/left/right 照片；结束 demo→hang→停栈→snapshot）"
echo
echo "==== 自检结束：必查通过 $ok 项，失败 $bad 项 ===="
