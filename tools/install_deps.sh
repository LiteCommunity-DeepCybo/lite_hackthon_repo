#!/usr/bin/env bash
# =============================================================================
# install_deps.sh —— 装齐本工作区构建与运行所需的依赖
# =============================================================================
# 按顺序做四件事：
#   1. 校验归档完整性   sha256sum -c SHA256SUMS --quiet
#   2. 载入 ROS 2 Jazzy  source /opt/ros/jazzy/setup.bash
#   3. 安装 ROS 依赖     rosdep install --from-paths lite_ws/src --ignore-src -y
#   4. 补 rosdep 管不到的 apt 包（清单见下面 EXTRA_PKGS）
#
# 第 4 步显式安装以下组件：
#   · 编译链：build-essential / cmake / git
#   · 配 CAN 与看总线：iproute2（ip）/ can-utils（candump）
#   · RealSense 相机栈：ros-jazzy-realsense2-camera / camera-info-manager /
#     image-transport-plugins，以及 v4l-utils / ffmpeg / python3-pydantic
#   · MoveIt 组件：planners / ros-move-group / simple-controller-manager /
#     configs-utils / ros-visualization / setup-assistant
# 部分组件也由 package.xml 声明，显式安装可覆盖未声明的工具和插件。
#
# 用法：
#   ./tools/install_deps.sh                  # 正常安装
#   ./tools/install_deps.sh --install-ros    # 自愈：缺 ROS 装 ROS、缺 rosdep 补命令、缺数据库做 init/update，
#                                            # 并在 apt 失败时自动刷新索引重试一次
#   ./tools/install_deps.sh --preflight      # 只读预检：报告缺什么、要下多大，不改系统
#   ./tools/install_deps.sh --dry-run        # 只打印将执行的动作，不改系统
#   ./tools/install_deps.sh --skip-checksum  # 跳过第 1 步（改动过归档文件时用）
#
# 装完的下一步：
#   ./tools/build.sh
#   ./tools/setup_pinocchio_compat.sh
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
EXTRA_PKGS=(
  # 编译链与 CAN 工具
  build-essential cmake git iproute2 can-utils
  # RealSense / 相机
  ros-jazzy-realsense2-camera
  ros-jazzy-camera-info-manager
  ros-jazzy-image-transport-plugins
  v4l-utils ffmpeg python3-pydantic
  # MoveIt 组件
  ros-jazzy-moveit-planners
  ros-jazzy-moveit-ros-move-group
  ros-jazzy-moveit-simple-controller-manager
  ros-jazzy-moveit-configs-utils
  ros-jazzy-moveit-ros-visualization
  ros-jazzy-moveit-setup-assistant
)

DRY_RUN=0
SKIP_CHECKSUM=0
INSTALL_ROS=0
PREFLIGHT=0
ROS_MIRROR="${ROS_MIRROR:-}"
UBUNTU_MIRROR="${UBUNTU_MIRROR:-}"
APT_SOURCES="${APT_SOURCES:-/etc/apt/sources.list.d/ubuntu.sources}"
# 名称 | Ubuntu 源 | 新装 ROS 时的默认源
MIRROR_CANDIDATES=(
  "中科大|https://mirrors.ustc.edu.cn/ubuntu/|https://mirrors.ustc.edu.cn/ros2/ubuntu"
  "阿里云|https://mirrors.aliyun.com/ubuntu/|https://mirrors.aliyun.com/ros2/ubuntu"
  "清华|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu"
  "官方|https://archive.ubuntu.com/ubuntu/|http://packages.ros.org/ros2/ubuntu"
)

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

for arg in "$@"; do
  case "$arg" in
    --dry-run)        DRY_RUN=1 ;;
    --install-ros)    INSTALL_ROS=1 ;;
    --preflight)      PREFLIGHT=1 ;;
    --skip-checksum)  SKIP_CHECKSUM=1 ;;
    -h|--help)        usage; exit 0 ;;
    *) echo "✗ 未知参数：$arg（用 --help 看用法）" >&2; exit 2 ;;
  esac
done

section() { printf '\n== %s ==\n' "$1"; }
info()    { printf '   %s\n' "$1"; }
fail()    { printf '✗ %s\n' "$1" >&2; exit 1; }

# ROS 的 setup.bash 与 set -u 不兼容，静默加载
quiet_source() {
  set +u
  # shellcheck disable=SC1090
  [[ -f "$1" ]] && source "$1" >/dev/null 2>&1
  set -u
}

# ---------------------------------------------------------------------------
# ROS 2 Jazzy 的安装 / 指引（新机器上常常还没有）
# ---------------------------------------------------------------------------
ros_help() {
  cat >&2 <<EOM
✗ 这台机器上没有 ROS 2 Jazzy（找不到 $ROS_SETUP）。

  两种装法，任选其一：

  A. 让本脚本装（需要 root + 网络，约 1.5 GB）：
       ./tools/install_deps.sh --install-ros

  B. 自己装（仅 Ubuntu 24.04 noble 有二进制包，可通过 ROS_MIRROR 指定镜像）：
       sudo apt update && sudo apt install -y curl gnupg
       sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \\
         -o /usr/share/keyrings/ros-archive-keyring.gpg
       echo "deb [arch=\$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] ${ROS_MIRROR:-https://mirrors.ustc.edu.cn/ros2/ubuntu} noble main" \\
         | sudo tee /etc/apt/sources.list.d/ros2.list
       sudo apt update
       sudo apt install -y ros-jazzy-desktop ros-dev-tools
       sudo rosdep init && rosdep update

  换个镜像可设 ROS_MIRROR，例如 ROS_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu
  或官方源 ROS_MIRROR=https://packages.ros.org/ros2/ubuntu
EOM
}

install_ros() {
  local codename list=/etc/apt/sources.list.d/ros2.list
  codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}")"
  if [[ "$codename" != "noble" ]]; then
    fail "ROS 2 Jazzy 只有 noble(24.04) 的二进制包，当前系统是 ${codename:-未知} —— 请换 Ubuntu 24.04，或自行源码编译 ROS"
  fi

  if (( DRY_RUN )); then
    section "0/4 安装 ROS 2 Jazzy（dry-run）"
    info "将添加源：$ROS_MIRROR noble main"
    info "将执行：apt-get update && apt-get install ros-jazzy-desktop ros-dev-tools"
    info "将执行：rosdep init（缺省时）&& rosdep update"
    info "dry-run 到此结束：没有 ROS 时后续 3 步无从模拟，跳过"
    exit 0
  fi

  section "0/4 安装 ROS 2 Jazzy（$ROS_MIRROR）"
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y curl gnupg
  if [[ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]]; then
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      | $SUDO tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
  fi
  if ! grep -Fqs -- "$ROS_MIRROR" "$list" 2>/dev/null; then
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] $ROS_MIRROR noble main" \
      | $SUDO tee "$list" >/dev/null
  fi
  apt_update "$list" || fail "ROS 索引更新失败，请检查 $ROS_MIRROR"
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y ros-jazzy-desktop ros-dev-tools \
    || fail "ROS 2 Jazzy 安装失败 —— 检查网络与 $ROS_MIRROR 是否可访问"
  quiet_source "$ROS_SETUP"
  [[ -n "${ROS_DISTRO:-}" ]] || fail "装完了但 $ROS_SETUP 仍不可用"
  if [[ ! -d /etc/ros/rosdep/sources.list.d ]]; then
    $SUDO rosdep init || true
  fi
  rosdep update || fail "rosdep update 失败 —— 检查网络"
  info "ROS 2 Jazzy 已就绪（ROS_DISTRO=$ROS_DISTRO）"
}

# ---------------------------------------------------------------------------
# 预检：只读，报告缺什么、要下多大；不改系统
# ---------------------------------------------------------------------------
warn() { printf '   ! %s\n' "$1"; }

preflight() {
  local -i rc=0 have_ros=0
  local -a pkgs=() missing=() packages=()
  local p keys resolved

  section "预检（只读，不安装任何东西）"

  # --- 系统 ---
  if [[ -f /etc/os-release ]]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    info "系统    : ${PRETTY_NAME:-未知} / $(dpkg --print-architecture 2>/dev/null || echo '?')"
    if [[ "${ID:-}" != "ubuntu" ]]; then
      warn "不是 Ubuntu（ID=${ID:-?}）—— 本包只支持 Ubuntu 24.04"
      rc=1
    elif [[ "${VERSION_ID:-}" != "24.04" ]]; then
      warn "Ubuntu ${VERSION_ID:-?} —— 需要 24.04 (noble) 才有 Jazzy 二进制包"
      rc=1
    fi
  else
    warn "找不到 /etc/os-release，无法判断发行版"
    rc=1
  fi

  # --- 路径 / locale ---
  if printf '%s' "$WORKSPACE" | LC_ALL=C grep -qP '[^\x00-\x7F]' 2>/dev/null; then
    warn "路径含非 ASCII 字符：$WORKSPACE"
    info "        rosidl 处理不了，构建会失败；建议 mv 到 ~/lite-community"
    rc=1
  else
    info "路径    : $WORKSPACE（纯 ASCII）"
  fi
  info "locale  : $(locale 2>/dev/null | awk -F= '/^LANG=/{print $2; exit}')"
  if [[ -f "$APT_SOURCES" ]]; then
    info "Ubuntu 源: $(awk '/^URIs:/ {print $2}' "$APT_SOURCES" | paste -sd ' ')"
  else
    warn "找不到 $APT_SOURCES"
  fi

  # --- ROS / rosdep / 权限 ---
  if [[ -f "$ROS_SETUP" ]]; then
    quiet_source "$ROS_SETUP"
    info "ROS     : 已安装（ROS_DISTRO=${ROS_DISTRO:-?}）"
    have_ros=1
  else
    info "ROS     : 未安装 —— 将先装 ros-jazzy-desktop + ros-dev-tools（约 1.5 GB）"
  fi
  if command -v rosdep >/dev/null 2>&1; then
    if rosdep_ready; then
      info "rosdep  : 可用（数据库已初始化）"
    else
      info "rosdep  : 可用，但数据库未初始化 —— 会先跑 sudo rosdep init && rosdep update"
    fi
  else
    info "rosdep  : 不可用（随 ROS 一起装）"
  fi
  if [[ "$(id -u)" -eq 0 ]]; then
    info "权限    : root"
  elif sudo -n true 2>/dev/null; then
    info "权限    : sudo 免密"
  else
    info "权限    : 需要输入 sudo 密码"
  fi

  # --- 归档完整性 ---
  if (( SKIP_CHECKSUM )); then
    info "归档    : 已跳过校验（--skip-checksum）"
  elif sha256sum -c SHA256SUMS --quiet >/dev/null 2>&1; then
    info "归档    : SHA256SUMS 校验通过"
  else
    warn "归档校验失败 —— 解压不完整或被改动"
    rc=1
  fi

  # --- apt 索引 ---
  if ! has_ubuntu_index "$APT_SOURCES"; then
    warn "Ubuntu universe 索引中找不到 librange-v3-dev（pick_ik 需要），请检查软件源和网络"
    rc=1
  fi

  # --- pinocchio 兼容层 ---
  if [[ -f "$WORKSPACE/third_party/pinocchio-4.0.0/opt/ros/jazzy/lib/x86_64-linux-gnu/libpinocchio_default.so.4.0.0" ]]; then
    info "pinocchio: third_party 里的 4.0.0 已就位"
  else
    warn "third_party/pinocchio-4.0.0 缺失 —— 预编译库会 exit 127"
    rc=1
  fi

  # --- 依赖差异 ---
  if (( have_ros )) && command -v rosdep >/dev/null 2>&1 && rosdep_ready; then
    local -a key_list=()
    keys="$(rosdep keys --from-paths lite_ws/src --ignore-src)" || fail "读取工作区依赖失败"
    if [[ -n "$keys" ]]; then
      mapfile -t key_list <<< "$keys"
      resolved="$(rosdep resolve "${key_list[@]}")" || fail "rosdep 存在未解析的依赖（见上方输出）"
      # 一条 apt 规则可能返回多个包，忽略 #apt、#ROSDEP 等标题。
      while read -r line; do
        [[ -z "$line" || "$line" == \#* ]] && continue
        read -ra packages <<< "$line"
        pkgs+=("${packages[@]}")
      done <<< "$resolved"
    fi
    pkgs+=("${EXTRA_PKGS[@]}")

    local -a uniq=()
    while read -r p; do
      [[ -n "$p" ]] && uniq+=("$p")
    done < <(printf '%s\n' "${pkgs[@]}" | sort -u)
    pkgs=("${uniq[@]}")

    for p in "${pkgs[@]}"; do
      if ! dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'install ok installed'; then
        missing+=("$p")
      fi
    done

    info ""
    if (( ${#missing[@]} == 0 )); then
      info "依赖    : 未发现缺失的直接依赖"
    else
      local n_ros=0 n_other=0
      for p in "${missing[@]}"; do
        [[ "$p" == ros-jazzy-* ]] && n_ros=$((n_ros + 1)) || n_other=$((n_other + 1))
      done
      info "依赖    : 缺 ${#missing[@]} 个直接依赖（ROS 包 $n_ros / Ubuntu 包 $n_other）"

      local sim n_new n_upg uris n_dl size_h
      if sim="$(LC_ALL=C apt-get -s install -y "${missing[@]}" 2>&1)"; then
        n_new=$(printf '%s\n' "$sim" | sed -n 's/.* \([0-9][0-9]*\) newly installed.*/\1/p' | head -1)
        n_upg=$(printf '%s\n' "$sim" | sed -n 's/^\([0-9][0-9]*\) upgraded,.*/\1/p' | head -1)
        uris="$(LC_ALL=C apt-get --print-uris -y install "${missing[@]}" 2>/dev/null || true)"
        n_dl=$(printf '%s\n' "$uris" | grep -c "^'" || true)
        size_h=$(printf '%s\n' "$uris" | awk '/^\047/{s+=$3} END{ if (s>0) printf "%.1f MB", s/1048576 }')
        info "          连带新装 ${n_new:-?} 个、升级 ${n_upg:-?} 个；需下载 ${n_dl:-?} 个包，约 ${size_h:-未知}"
        info "          缺的前几个：$(printf '%s ' "${missing[@]:0:5}")"
      else
        warn "apt 模拟失败（索引缺失或解析不到包），无法估算体积"
        printf '%s\n' "$sim" | tail -2 | sed 's/^/       /'
      fi
      rc=1
    fi
  else
    info ""
    info "依赖    : 无法精确计算（ROS 或 rosdep 未就绪）—— 先跑 --install-ros 再预检"
    rc=1
  fi

  # --- 硬件（仅提示） ---
  local ncan
  ncan=$(ip -br link 2>/dev/null | grep -c '^can' || true)
  if (( ncan == 0 )); then
    warn "没有 canX 接口（没插 USB-CAN 时正常，真机才需要）"
  else
    info "硬件    : 发现 $ncan 个 canX 接口"
  fi
  if command -v lsusb >/dev/null 2>&1 && lsusb 2>/dev/null | grep -qi '8086'; then
    info "硬件    : 检测到 Intel 设备（可能是 RealSense）"
  fi

  # --- 结论 ---
  echo
  if (( rc == 0 )); then
    info "结论：依赖齐全，无需安装。"
  else
    info "结论：有缺失或环境问题（见上面的 ! 行）。"
    info "      安装依赖：./tools/install_deps.sh"
    (( have_ros )) || info "      先装 ROS：./tools/install_deps.sh --install-ros"
  fi
  return "$rc"
}

# ---------------------------------------------------------------------------
# rosdep 数据库：未初始化时就地补上（--install-ros）或给出明确指引
# ---------------------------------------------------------------------------
rosdep_ready() {
  # rosdep 的缓存目录是 <ROS_HOME 或 ~/.ros>/rosdep/sources.cache/（里面是 pickle + index）
  local base="${ROS_HOME:-$HOME/.ros}"
  [[ -f "$base/rosdep/sources.cache/index" ]]
}

ensure_rosdep() {
  # 1) rosdep 命令本身（最小安装的 ROS 可能没有）
  if ! command -v rosdep >/dev/null 2>&1; then
    if (( INSTALL_ROS )) && (( ! DRY_RUN )); then
      info "缺少 rosdep 命令，尝试安装 python3-rosdep"
      $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y python3-rosdep \
        || fail "安装 python3-rosdep 失败 —— 检查 apt 源与网络"
      command -v rosdep >/dev/null 2>&1 || fail "装完 python3-rosdep 仍找不到 rosdep 命令"
    else
      fail "找不到 rosdep —— 它随 ROS 一起安装（python3-rosdep）；加 --install-ros 可让本脚本补上"
    fi
  fi

  # 2) 数据库
  if rosdep_ready; then
    info "rosdep 数据库：已就绪"
    return 0
  fi

  if (( DRY_RUN )); then
    info "rosdep 数据库：未初始化（dry-run 不处理）"
    info "          真跑时会执行：sudo rosdep init（若缺）&& rosdep update"
    info "dry-run 到此结束：rosdep 未初始化，后续依赖解析无从模拟"
    exit 0
  fi

  if (( ! INSTALL_ROS )); then
    fail "rosdep 数据库尚未初始化。先执行：

    sudo rosdep init && rosdep update

  或者加 --install-ros 让本脚本初始化（需要 root + 网络）。"
  fi

  echo
  echo "== 初始化 rosdep 数据库 =="
  if [[ -d /etc/ros/rosdep/sources.list.d ]]; then
    info "已存在 /etc/ros/rosdep/sources.list.d，跳过 rosdep init"
  else
    info "执行 sudo rosdep init"
    if ! $SUDO rosdep init; then
      info "rosdep init 返回非零（若提示已初始化可忽略），继续尝试 update"
    fi
  fi

  info "执行 rosdep update（下载 rosdep 索引，需要网络）"
  if ! rosdep update; then
    fail "rosdep update 失败。常见原因：
  · 网络 / 代理不通
  · ~/.ros 属主不对（曾用 sudo 跑过 rosdep）→ sudo chown -R \$USER \$HOME/.ros
  处理后可手动重试：sudo rosdep init && rosdep update"
  fi
  if ! rosdep resolve std_msgs >/dev/null 2>&1; then
    fail "rosdep 数据库仍不可用（rosdep resolve std_msgs 失败）—— 检查 ${ROS_HOME:-$HOME/.ros}/rosdep"
  fi
  info "rosdep 数据库：已就绪"
}

# ---------------------------------------------------------------------------
# 只更新指定源。保留其他源的索引，避免无关第三方源影响 Ubuntu 镜像判断。
# ---------------------------------------------------------------------------
apt_update() {
  local -a opts=()
  if [[ -n "${1:-}" ]]; then
    opts=(-o "Dir::Etc::sourcelist=$1" -o Dir::Etc::sourceparts=-
          -o APT::Get::List-Cleanup=false)
  fi
  # 默认模式即使所有 InRelease 下载失败，也可能只给警告并返回 0。
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get update -qq --error-on=any \
    -o Acquire::Retries=1 -o Acquire::https::Timeout=15 -o Acquire::http::Timeout=15 "${opts[@]}"
}

has_ubuntu_index() {
  # madison 只列仓库版本，避免把 dpkg 中已安装的版本当作可用索引。
  [[ -s "$1" ]] && apt-cache -o "Dir::Etc::sourcelist=$1" -o Dir::Etc::sourceparts=- \
    madison librange-v3-dev | grep -F 'librange-v3-dev' >/dev/null
}

activate_ubuntu_source() {
  local staged
  if [[ -f "$APT_SOURCES" && ! -e "$APT_SOURCES.bak" ]]; then
    $SUDO cp -a "$APT_SOURCES" "$APT_SOURCES.bak" || fail "备份 $APT_SOURCES 失败，未切换源"
    info "已备份原源：$APT_SOURCES.bak"
  fi
  # 在同一目录完成写入后再原子替换，写入失败时保留原文件。
  staged="$($SUDO mktemp "$APT_SOURCES.XXXXXXXX")" || fail "无法创建临时源文件"
  if ! $SUDO install -m 0644 "$1" "$staged" || ! $SUDO mv -f "$staged" "$APT_SOURCES"; then
    $SUDO rm -f "$staged"
    fail "无法启用 $APT_SOURCES"
  fi
}

ensure_ubuntu_source() {
  local entry name ubuntu ros
  local -a candidates=("${MIRROR_CANDIDATES[@]}")
  if [[ -n "$UBUNTU_MIRROR" ]]; then
    [[ "$UBUNTU_MIRROR" =~ ^https?://[^[:space:]\|]+$ ]] || fail "UBUNTU_MIRROR 需要单个 HTTP(S) 地址"
    candidates=("指定镜像|$UBUNTU_MIRROR|" "${candidates[@]}")
  elif [[ -f "$APT_SOURCES" ]]; then
    info "检查当前 Ubuntu 源：$APT_SOURCES"
    if apt_update "$APT_SOURCES" && has_ubuntu_index "$APT_SOURCES"; then
      info "当前 Ubuntu 源可用，保留原配置"
      return 0
    fi
    warn "当前源更新失败或缺少 universe 索引，尝试其他镜像"
  fi

  # 候选文件不放进 sources.list.d，验证失败或中断时不会污染系统配置。
  candidate_file="$(mktemp --suffix=.sources)"
  trap 'rm -f "$candidate_file"' EXIT
  for entry in "${candidates[@]}"; do
    IFS='|' read -r name ubuntu ros <<<"$entry"
    info "尝试镜像：$name（$ubuntu）"
    printf '%s\n' 'Types: deb' "URIs: $ubuntu" \
      'Suites: noble noble-updates noble-security' \
      'Components: main restricted universe multiverse' \
      'Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg' > "$candidate_file"
    if apt_update "$candidate_file" && has_ubuntu_index "$candidate_file"; then
      activate_ubuntu_source "$candidate_file"
      ROS_MIRROR="${ROS_MIRROR:-$ros}"
      info "已验证 Ubuntu 索引并切换到：$name"
      rm -f "$candidate_file"
      trap - EXIT
      return 0
    fi
    warn "$name 更新失败或缺少 librange-v3-dev，继续尝试"
  done
  fail "没有可用的 Ubuntu 镜像，未改写 $APT_SOURCES。请检查网络、代理及上方 APT 错误"
}

refresh_indexes() {
  local list
  ensure_ubuntu_source
  # 新装 ROS 的分支会在添加源之后单独更新。
  [[ -f "$ROS_SETUP" ]] || return 0
  for list in /etc/apt/sources.list.d/ros2.{sources,list}; do
    if [[ -f "$list" ]]; then
      apt_update "$list" || fail "ROS 索引更新失败，请检查 $list 和网络"
      return 0
    fi
  done
  # 非标准 ROS 源路径时交给 APT 读取系统配置。
  apt_update || fail "APT 索引更新失败，请检查上方报错及 ROS 软件源"
}

# ---------------------------------------------------------------------------
# 前置检查
# ---------------------------------------------------------------------------
section "前置检查"
cd "$WORKSPACE"
info "工作空间：$WORKSPACE"

SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
  command -v sudo >/dev/null 2>&1 || fail "需要 root 权限安装软件包，但本机没有 sudo"
  SUDO="sudo"
fi
(( DRY_RUN )) && SUDO=""

if (( PREFLIGHT )); then
  preflight
  exit $?
fi
if [[ ! -f "$ROS_SETUP" ]] && (( ! INSTALL_ROS )); then
  ros_help
  exit 1
fi

command -v sha256sum >/dev/null 2>&1 || fail "找不到 sha256sum（coreutils 缺失？）"

info "ROS 环境：$ROS_SETUP"
info "特权命令：${SUDO:-（无需 sudo）}"
(( DRY_RUN )) && info "模式：--dry-run（只打印，不实际安装）"

# ---------------------------------------------------------------------------
# 1) 归档完整性
# ---------------------------------------------------------------------------
section "1/4 校验归档 (SHA256SUMS)"
if (( SKIP_CHECKSUM )); then
  info "已按 --skip-checksum 跳过"
else
  if sha256sum -c SHA256SUMS --quiet; then
    info "全部文件与清单一致"
  else
    fail "归档校验失败（见上方输出）—— 文件被改动或缺失；确认无误可加 --skip-checksum"
  fi
fi

# ---------------------------------------------------------------------------
# 校验通过后再进行系统变更，避免在其他发行版写入 noble 源。
if (( DRY_RUN )); then
  info "演练模式：跳过镜像验证和系统源变更"
else
  ( . /etc/os-release && [[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]] ) \
    || fail "自动配置软件源仅支持 Ubuntu 24.04"
  refresh_indexes
fi
if [[ ! -f "$ROS_SETUP" ]]; then
  ROS_MIRROR="${ROS_MIRROR:-https://mirrors.ustc.edu.cn/ros2/ubuntu}"
  install_ros
fi

# ---------------------------------------------------------------------------
# 2) ROS 环境
# ---------------------------------------------------------------------------
section "2/4 载入 ROS 2 Jazzy"
quiet_source "$ROS_SETUP"
[[ -n "${ROS_DISTRO:-}" ]] || fail "加载 $ROS_SETUP 后 ROS_DISTRO 仍为空"
info "ROS_DISTRO=$ROS_DISTRO"

ensure_rosdep

# ---------------------------------------------------------------------------
# 3) ROS 依赖
# ---------------------------------------------------------------------------
section "3/4 rosdep install"
ROSDEP_ARGS=(install --from-paths lite_ws/src --ignore-src -y)
(( DRY_RUN )) && ROSDEP_ARGS+=(-s)

if ! rosdep "${ROSDEP_ARGS[@]}"; then
  if (( INSTALL_ROS )) && (( ! DRY_RUN )); then
    # 未知依赖键不会因刷新 APT 而恢复，先确认解析本身能通过。
    rosdep "${ROSDEP_ARGS[@]}" -s >/dev/null || fail "rosdep 依赖解析失败，请检查 package.xml 和 rosdep 数据库"
    echo
    info "rosdep install 失败，刷新 apt 索引后重试一次……"
    refresh_indexes
    rosdep "${ROSDEP_ARGS[@]}" || fail "rosdep install 仍然失败（原因见上方输出）"
  else
    fail "rosdep 执行失败 —— 可先 sudo apt-get update 再重试；若提示数据库未初始化，先跑 sudo rosdep init && rosdep update"
  fi
fi
info "rosdep 处理完毕"

# ---------------------------------------------------------------------------
# 4) 非 ROS 依赖
# ---------------------------------------------------------------------------
section "4/4 补充依赖（相机栈 + MoveIt + 工具）"
APT_ARGS=(install -y "${EXTRA_PKGS[@]}")
(( DRY_RUN )) && APT_ARGS=(install -s "${EXTRA_PKGS[@]}")
info "包：${EXTRA_PKGS[*]}"

if ! $SUDO env DEBIAN_FRONTEND=noninteractive apt-get "${APT_ARGS[@]}"; then
  if (( INSTALL_ROS )) && (( ! DRY_RUN )); then
    echo
    info "apt-get 失败，刷新索引后重试一次……"
    refresh_indexes
    $SUDO env DEBIAN_FRONTEND=noninteractive apt-get "${APT_ARGS[@]}" \
      || fail "apt-get 安装仍然失败（原因见上方输出）"
  else
    fail "apt-get 安装失败 —— 若是索引过期，先跑：${SUDO:-} apt-get update；若是 sudo 需要终端，请在交互终端里执行本脚本"
  fi
fi

# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------
if (( DRY_RUN )); then
  info "模拟完成，未安装软件包"
  exit 0
fi
rosdep check --from-paths lite_ws/src --ignore-src || fail "工作区仍有未满足的依赖（见上方输出）"
section "完成"
info "依赖已就绪。下一步："
info "  ./tools/check_deps.sh      # 依赖自检"
info "  ./tools/build.sh           # colcon build + pinocchio 兼容层"
info "  ./tools/check_build.sh     # 构建结果自检"
info "  ./tools/select_domain.sh   # 只需一次：选本组 DDS 域号（10 个组）"
