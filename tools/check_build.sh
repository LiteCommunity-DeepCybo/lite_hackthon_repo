#!/usr/bin/env bash
# =============================================================================
# check_build.sh —— 构建结果自检（build.sh 之后跑）
# =============================================================================
# 检查「编出来的东西是不是真的能用」：
#   ① 16 个包都进了 lite_ws/install/
#   ② 关键库与可执行文件都在
#   ③ 动态依赖没有 not found；pinocchio 解析到 third_party 4.0.0 或系统 4.1.0 都算通过
#   ④ 插件 XML 与消息/服务接口可用
#   ⑤ Python 包可导入，launch 参数可列举
#
# 用法：
#     ./tools/check_build.sh
# =============================================================================
set -uo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_SETUP=/opt/ros/jazzy/setup.bash
INSTALL="${WORKSPACE}/lite_ws/install"

FAIL=0
ok()   { printf '  ✓ %s\n' "$*"; }
bad()  { printf '  ✗ %s\n' "$*"; FAIL=$((FAIL + 1)); }
warn() { printf '  ! %s\n' "$*"; }

quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

echo "============================================================"
echo " 构建结果自检"
echo " 工作空间：$WORKSPACE"
echo "============================================================"

if [[ ! -f "$INSTALL/setup.bash" ]]; then
  echo
  echo "✗ 没有 lite_ws/install/setup.bash —— 先跑 ./tools/build.sh" >&2
  exit 1
fi

quiet_source "$ROS_SETUP"
quiet_source "$INSTALL/setup.bash"

# ros2 launch 会往 ~/.ros/log 写日志；HOME 可能不可写（容器/沙箱），统一改到临时目录
if [[ -z "${ROS_LOG_DIR:-}" ]]; then
  ROSDIR="$(mktemp -d)"
  export ROS_LOG_DIR="$ROSDIR"
  trap 'rm -rf "$ROSDIR"' EXIT
fi

PKGS="lite_bridge lite_bringup lite_calibration lite_controller lite_description lite_driver \
lite_frame_service lite_ik_node lite_mcp_server lite_move_controller lite_moveit2 \
lite_realsense lite_vision_interfaces move_msgs robstride_msgs usb_cam"

# 需要检查的库（相对 lite_ws/install/）
LIBS="
lite_controller/lib/liblite_controller.so
lite_driver/lib/liblite_driver.so
lite_ik_node/lib/liblite_ik_node_kinematics.so
lite_ik_node/lib/liblite_ik_node_runtime.so
lite_move_controller/lib/libmove_controller_node_runtime.so
lite_move_controller/lib/libgripper_node_runtime.so
lite_move_controller/lib/libmove_shape_source_runtime.so
"
# 需要检查的可执行文件（相对 lite_ws/install/）
BINS="
lite_ik_node/lib/lite_ik_node/lite_ik_node
lite_driver/lib/lite_driver/robstride_discover
lite_driver/lib/lite_driver/set_zero
lite_driver/lib/lite_driver/robstride_ping
lite_move_controller/lib/lite_move_controller/move_controller_node
lite_move_controller/lib/lite_move_controller/gripper_node
lite_move_controller/lib/lite_move_controller/move_shape_source
"

# ---------------------------------------------------------------------------
# 1) 包目录
# ---------------------------------------------------------------------------
echo
echo "[1/5] 包是否都构建出来了"
MISS=""
for p in $PKGS; do
  [[ -d "$INSTALL/$p" ]] || MISS="$MISS $p"
done
if [[ -z "$MISS" ]]; then
  ok "16 个包全部在 lite_ws/install/ 下"
else
  bad "lite_ws/install 下缺少:$MISS（先跑 ./tools/build.sh）"
fi

# ---------------------------------------------------------------------------
# 2) 关键产物
# ---------------------------------------------------------------------------
echo
echo "[2/5] 关键库与可执行文件"
for rel in $LIBS; do
  [[ -f "$INSTALL/$rel" ]] && ok "$rel" || bad "缺 $rel"
done
for rel in $BINS; do
  [[ -f "$INSTALL/$rel" ]] || { bad "缺 $rel"; continue; }
  [[ -x "$INSTALL/$rel" ]] && ok "$rel（可执行）" || bad "$rel 没有执行权限"
done

# ---------------------------------------------------------------------------
# 3) 动态依赖 + pinocchio 版本
# ---------------------------------------------------------------------------
echo
echo "[3/5] 动态依赖"
for rel in $LIBS; do
  f="$INSTALL/$rel"
  [[ -f "$f" ]] || continue
  if ldd "$f" 2>/dev/null | grep -q "not found"; then
    bad "$(basename "$f") 有未解析依赖："
    ldd "$f" 2>/dev/null | grep "not found" | sed 's/^/       /'
  else
    ok "$(basename "$f") 依赖完整"
  fi
done

for rel in lite_move_controller/lib/libmove_controller_node_runtime.so lite_controller/lib/liblite_controller.so; do
  f="$INSTALL/$rel"
  [[ -f "$f" ]] || continue
  LINE="$(ldd "$f" 2>/dev/null | grep libpinocchio_default || true)"
  RESOLVED="$(printf '%s\n' "$LINE" | sed -n 's/.*=> \([^ ]*\) .*/\1/p' | head -1)"
  REAL="$(readlink -f "$RESOLVED" 2>/dev/null || true)"
  case "$REAL" in
    *pinocchio-4.0.0*)            ok "$(basename "$f") → pinocchio 4.0.0（third_party 兼容层）" ;;
    */libpinocchio_default.so.4.1.0) ok "$(basename "$f") → pinocchio 4.1.0（系统）" ;;
    "")                           bad "$(basename "$f") 没解析到 libpinocchio_default（ldd: ${LINE:-无}）" ;;
    *)                            bad "$(basename "$f") 的 pinocchio 指向 $REAL" ;;
  esac
done

if [[ -f "$INSTALL/lite_controller/lib/liblite_controller.so" ]]; then
  LINE="$(ldd "$INSTALL/lite_controller/lib/liblite_controller.so" 2>/dev/null | grep yaml-cpp || true)"
  case "$LINE" in
    *libyaml-cpp.so.0.8*) ok "yaml-cpp 0.8" ;;
    "")                   bad "liblite_controller.so 没有链接 yaml-cpp" ;;
    *)                    bad "链接到了非 0.8 的 yaml-cpp：$LINE" ;;
  esac
fi

# ---------------------------------------------------------------------------
# 4) 插件与接口
# ---------------------------------------------------------------------------
echo
echo "[4/5] 插件与接口"
for xml in lite_controller/share/lite_controller/lite_controller_plugin.xml \
           lite_driver/share/lite_driver/lite_driver_plugin.xml; do
  [[ -f "$INSTALL/$xml" ]] && ok "$(basename "$xml")" || bad "缺 $xml"
done

if out="$(ros2 interface show move_msgs/msg/MoveTargetArray 2>&1)" && [[ -n "$out" ]]; then
  ok "move_msgs/msg/MoveTargetArray 可查看"
else
  bad "ros2 interface show move_msgs/msg/MoveTargetArray 失败：$out"
fi
if out="$(ros2 interface show robstride_msgs/srv/SetMode 2>&1)" && [[ -n "$out" ]]; then
  ok "robstride_msgs/srv/SetMode 可查看"
else
  bad "ros2 interface show robstride_msgs/srv/SetMode 失败：$out"
fi

# ---------------------------------------------------------------------------
# 5) Python 与 launch
# ---------------------------------------------------------------------------
echo
echo "[5/5] Python 与 launch"
if /usr/bin/python3 -c "import lite_calibration" >/dev/null 2>&1; then
  ok "lite_calibration 可导入"
else
  bad "python3 -c 'import lite_calibration' 失败"
fi

for launch_spec in "lite_move_controller move_controller.launch.py" \
                   "lite_bringup lite_bringup.launch.py"; do
  set -- $launch_spec
  if out="$(timeout 60 ros2 launch "$1" "$2" --show-args 2>&1)"; then
    ok "ros2 launch $1 $2 --show-args"
  else
    bad "ros2 launch $1 $2 --show-args 失败：$(printf '%s' "$out" | tail -2 | tr '\n' ' ')"
  fi
done

# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
echo
echo "============================================================"
if [[ "$FAIL" -eq 0 ]]; then
  echo " ✓ 构建自检全部通过"
  echo
  echo " 下一步："
  if [[ -f "$WORKSPACE/tools/domain.env" || -n "${ROS_DOMAIN_ID:-}" ]]; then
    echo "     ./tools/select_domain.sh     # 只需一次：选本组 DDS 域号（已选过可跳过）"
  else
    echo "     ./tools/select_domain.sh     # 先选本组 DDS 域号（10 个组），只需一次"
  fi
  echo "     source tools/env.sh          # 每个新终端：DDS 域 / ROS_HOME / install 一次配好"
  echo "     ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true \\"
  echo "       start_rviz:=false mode:=arms_grippers controller:=modes \\"
  echo "       control_mode:=mit source_names:=lite_move_controller"
  exit 0
else
  echo " ✗ 有 $FAIL 项未通过（先跑 ./tools/build.sh，必要时 ./tools/build.sh --clean）"
  exit 1
fi
