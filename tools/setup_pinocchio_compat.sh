#!/usr/bin/env bash
# 修复 lite_community 预编译库与 pinocchio 4.1.0 的 SONAME 不匹配问题。
#
# 背景：本工作空间的预编译二进制（move_controller_node、liblite_controller.so）
# 链接时使用 libpinocchio_*.so.4.0.0，但 ROS Jazzy 源里的 ros-jazzy-pinocchio
# 已升级到 4.1.0（SONAME 变为 .so.4.1.0），两者不兼容 —— 导致：
#   * move_controller_node 启动即退出（exit code 127，缺 libpinocchio_parsers.so.4.0.0）
#   * controller_manager 加载 zero_torque/hold/tracking 控制器失败
#   * 示例脚本报 “/lite_move_controller/get_status 不可用”
#
# 做法：从 ROS 快照仓库取回对应的 4.0.0 包，解包到 third_party/，再把 4.0.0 的
# SONAME 软链到使用它的包的 lib 目录。这些目录本来就在 colcon 生成的
# LD_LIBRARY_PATH 中，因此不需要改任何环境变量。
#
# 用法：  ./tools/setup_pinocchio_compat.sh
# 重复执行安全。colcon 重新编译后若软链丢失，再执行一次即可。
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
WS="$WORKSPACE/lite_ws"
DEB_VERSION="4.0.0-2noble.20260604.104112"
DEB_NAME="ros-jazzy-pinocchio_${DEB_VERSION}_amd64.deb"
SNAPSHOT_URL="http://snapshots.ros.org/jazzy/2026-06-18/ubuntu/pool/main/r/ros-jazzy-pinocchio/${DEB_NAME}"
PREFIX="${WORKSPACE}/third_party/pinocchio-4.0.0"
LIBDIR="${PREFIX}/opt/ros/jazzy/lib/x86_64-linux-gnu"

# 载入 ROS 环境，供下载后的 ldd 校验使用（ROS 的 setup.bash 与 set -u 不兼容）
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}
quiet_source /opt/ros/jazzy/setup.bash
quiet_source "${WS}/install/setup.bash"

echo "工作空间: ${WORKSPACE}"

if [[ ! -f "${LIBDIR}/libpinocchio_default.so.4.0.0" ]]; then
  echo "== 下载 pinocchio ${DEB_VERSION} =="
  mkdir -p "${PREFIX}"
  tmpdir=$(mktemp -d)
  trap 'rm -rf "${tmpdir}"' EXIT
  curl -fL --retry 3 -o "${tmpdir}/${DEB_NAME}" "${SNAPSHOT_URL}"
  dpkg-deb -x "${tmpdir}/${DEB_NAME}" "${PREFIX}"
else
  echo "== 已有 pinocchio 4.0.0，跳过下载 =="
fi

echo "== 建立 SONAME 软链 =="
for pkg in lite_move_controller lite_controller; do
  lib="${WS}/install/${pkg}/lib"
  if [[ ! -d "${lib}" ]]; then
    echo "   跳过（未安装）: ${lib}"
    continue
  fi
  for comp in default parsers collision visualizers; do
    target="${LIBDIR}/libpinocchio_${comp}.so.4.0.0"
    [[ -f "${target}" ]] || continue
    ln -sfn "${target}" "${lib}/libpinocchio_${comp}.so.4.0.0"
  done
  echo "   ${lib} 完成"
done

echo "== 校验 =="
missing=0
targets=(
  "${WS}/install/lite_move_controller/lib/lite_move_controller/move_controller_node"
  "${WS}/install/lite_controller/lib/liblite_controller.so"
)
for bin in "${targets[@]}"; do
  [[ -f "${bin}" ]] || continue
  bad=$(ldd "${bin}" 2>/dev/null | grep "not found" || true)
  if [[ -n "${bad}" ]]; then
    echo "   ✗ ${bin}"
    echo "${bad}" | sed 's/^/       /'
    missing=1
  else
    echo "   ✓ $(basename "${bin}")"
  fi
done

if [[ ${missing} -ne 0 ]]; then
  echo "   ! 仍有缺失依赖，请确认已 source lite_ws/install/setup.bash 后重试"
  exit 1
fi

echo
echo "完成。请重新启动 bringup 与 move_controller，再运行示例。"
