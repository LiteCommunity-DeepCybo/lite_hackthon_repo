#!/usr/bin/env bash
# 在 Ubuntu 24.04 上离线跑安装脚本。只操作临时源，不需要 ROS 或 sudo 权限。
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
export PATH="$tmp/bin:$PATH" APT_SOURCES="$tmp/ubuntu.sources" ROS_HOME="$tmp/ros"
export ROS_SETUP="$tmp/setup.bash" TRACE="$tmp/trace"
unset UBUNTU_MIRROR ROS_MIRROR
mkdir -p "$tmp/bin" "$ROS_HOME/rosdep/sources.cache"
touch "$ROS_HOME/rosdep/sources.cache/index"
echo 'export ROS_DISTRO=jazzy' > "$ROS_SETUP"
cat > "$tmp/bin/sudo" <<'SH'
#!/bin/bash
exec "$@"
SH
cat > "$tmp/bin/apt-get" <<'SH'
#!/bin/bash
set -eu
echo "apt-get $*" >> "$TRACE"
[[ "$1" == update ]] || exit 0
# 模拟原问题：非严格模式就算下载失败也会返回 0。
[[ " $* " == *" --error-on=any "* ]] || exit 0
for arg in "$@"; do
  case "$arg" in
    Dir::Etc::sourcelist=*)
      file="${arg#*=}"
      [[ "$file" == /etc/* ]] && exit 0
      grep '^URIs:' "$file" >> "$TRACE"
      [[ " $* " == *" APT::Get::List-Cleanup=false "* ]] || exit 100
      [[ "${OFFLINE:-0}" == 0 ]] || exit 100
      grep -Eq 'bad.invalid|ustc.edu.cn' "$file" && exit 100
      ;;
  esac
done
exit 0
SH
cat > "$tmp/bin/apt-cache" <<'SH'
#!/bin/bash
for arg in "$@"; do
  case "$arg" in
    Dir::Etc::sourcelist=*)
      # 模拟更新成功但缺少 universe 索引；中科大保留旧缓存。
      grep -q 'aliyun.com' "${arg#*=}" || echo "librange-v3-dev | 0.12.0-1 | noble/universe"
      ;;
  esac
done
SH
cat > "$tmp/bin/rosdep" <<'SH'
#!/bin/bash
echo "rosdep $*" >> "$TRACE"
[[ " $* " != *" -r "* ]] || exit 1
[[ "${UNRESOLVED:-0}" == 0 ]] || exit 1
if [[ "${FAIL_ONCE:-0}" == 1 && ! -e "$TRACE.failed" ]]; then
  touch "$TRACE.failed"
  exit 1
fi
SH
chmod +x "$tmp"/bin/*
run_install() {
  : > "$TRACE"
  ./tools/install_deps.sh --install-ros --skip-checksum "$@" > "$tmp/log" 2>&1 || {
    cat "$tmp/log"
    return 1
  }
}
echo 'URIs: https://bad.invalid/ubuntu/' > "$tmp/original"
cp "$tmp/original" "$APT_SOURCES"
run_install --dry-run
if grep -q 'apt-get update' "$TRACE"; then exit 1; fi
cmp "$APT_SOURCES" "$tmp/original"

if OFFLINE=1 run_install > /dev/null; then exit 1; fi
cmp "$APT_SOURCES" "$tmp/original"
[[ ! -e "$APT_SOURCES.bak" ]]
grep -q '没有可用的 Ubuntu 镜像' "$tmp/log"

run_install
cmp "$tmp/original" "$APT_SOURCES.bak"
grep -q 'mirrors.tuna.tsinghua.edu.cn' "$APT_SOURCES"
grep -q 'rosdep install .*--ignore-src' "$TRACE"
# 二次运行保留可用源。模拟一次安装失败，必须重新验证索引才重试。
FAIL_ONCE=1 run_install
[[ $(grep -c '^URIs:' "$TRACE") == 2 ]]
[[ $(grep -c '^rosdep install .* -y$' "$TRACE") == 2 ]]
grep -q '^rosdep check ' "$TRACE"
grep -q '保留原配置' "$tmp/log"

if UNRESOLVED=1 run_install > /dev/null; then exit 1; fi
grep -q 'rosdep 依赖解析失败' "$tmp/log"
[[ $(grep -c '^URIs:' "$TRACE") == 1 ]]

UBUNTU_MIRROR=https://custom.invalid/ubuntu/ run_install
grep -q 'custom.invalid' "$APT_SOURCES"
cmp "$tmp/original" "$APT_SOURCES.bak"
echo '安装脚本离线测试通过'
