#!/usr/bin/env bash
# =============================================================================
# switch_apt_source.sh —— 测速选最快的 Ubuntu 镜像，替换系统 apt 源
# =============================================================================
# 默认**只测速、只打印**，不改任何文件。加 --apply 才真正写入。
#
# 做的事：
#   1. 对候选镜像各下一小段 noble 的 Release 文件，记下载速度；
#   2. 选最快的那个；
#   3. --apply 时把它写进 /etc/apt/sources.list.d/ubuntu.sources（deb822 格式），
#      写前备份为 ubuntu.sources.bak.<时间戳>，随后 apt-get update；
#   4. 可选 --ros：同时把 /etc/apt/sources.list.d/ros2.list 指向同一镜像的
#      ros2/ubuntu（该镜像没有 ros2 时自动跳过并提示）。
#
# 用法：
#   ./tools/switch_apt_source.sh                 # 只测速 + 打印结果
#   sudo ./tools/switch_apt_source.sh --apply    # 测速并替换系统源
#   sudo ./tools/switch_apt_source.sh --apply --ros   # 顺带换 ROS 源
#   ./tools/switch_apt_source.sh --list          # 只看候选列表
# =============================================================================
set -uo pipefail

SOURCES_DEB822=/etc/apt/sources.list.d/ubuntu.sources
SOURCES_LIST=/etc/apt/sources.list
ROS_LIST=/etc/apt/sources.list.d/ros2.list

APPLY=0
DO_ROS=0
LIST_ONLY=0
QUIET=0
PROBE_SECONDS=6

# 名称|Ubuntu 源|ROS 源（没有 ROS 镜像的写 -）
MIRRORS=(
  "中科大(ustc)|https://mirrors.ustc.edu.cn/ubuntu/|https://mirrors.ustc.edu.cn/ros2/ubuntu"
  "清华(tuna)|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu"
  "阿里云(aliyun)|https://mirrors.aliyun.com/ubuntu/|https://mirrors.aliyun.com/ros2/ubuntu"
  "华为云(huawei)|https://mirrors.huaweicloud.com/ubuntu/|https://mirrors.huaweicloud.com/ros2/ubuntu"
  "官方(official)|http://archive.ubuntu.com/ubuntu/|-"
)

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (($#)); do
  case "$1" in
    --apply)   APPLY=1 ;;
    --ros)     DO_ROS=1 ;;
    --list)    LIST_ONLY=1 ;;
    --quiet)   QUIET=1 ;;
    --probe-seconds) PROBE_SECONDS="${2:?需要秒数}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) printf '✗ 未知参数：%s（--help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

if (( LIST_ONLY )); then
  printf '%-16s %-46s %s\n' 名称 Ubuntu源 ROS源
  printf '%s\n' '------------------------------------------------------------------------------'
  for m in "${MIRRORS[@]}"; do
    IFS='|' read -r name ubuntu ros <<<"$m"
    printf '%-16s %-46s %s\n' "$name" "$ubuntu" "$ros"
  done
  exit 0
fi

command -v curl >/dev/null 2>&1 || { echo "✗ 需要 curl" >&2; exit 1; }

echo "== 测速（每项最多 ${PROBE_SECONDS}s）=="
printf '%-16s %12s  %s\n' 镜像 速度 源
printf '%s\n' '------------------------------------------------------------------------------'

best_name=""; best_speed=0; best_ubuntu=""; best_ros=""; best_line=""

for m in "${MIRRORS[@]}"; do
  IFS='|' read -r name ubuntu ros <<<"$m"
  # 取 noble Release 的前 512 KB，足够反映带宽/延迟
  speed=$(curl -sL -o /dev/null --max-time "$PROBE_SECONDS" -r 0-524287 \
            -w '%{speed_download}' "${ubuntu}dists/noble/Release" 2>/dev/null || echo 0)
  # curl 失败时 speed 可能是 000；统一转整数比较
  speed_int=${speed%%.*}
  [[ "$speed_int" =~ ^[0-9]+$ ]] || speed_int=0

  if (( speed_int > 0 )); then
    printf '%-16s %9.1f KB/s  %s\n' "$name" "$(awk -v s="$speed_int" 'BEGIN{print s/1024}')" "$ubuntu"
  else
    printf '%-16s %12s  %s\n' "$name" "不可用" "$ubuntu"
  fi

  if (( speed_int > best_speed )); then
    best_speed=$speed_int; best_name="$name"; best_ubuntu="$ubuntu"; best_ros="$ros"
  fi
done

echo
if (( best_speed <= 0 )); then
  echo "✗ 所有候选都不可用（检查网络/代理）。未做任何修改。" >&2
  exit 1
fi

echo "最快：$best_name（$best_ubuntu，$(awk -v s="$best_speed" 'BEGIN{printf "%.1f", s/1024}') KB/s）"

if (( ! APPLY )); then
  echo
  echo "== dry-run（未修改任何文件）=="
  echo "确认替换系统源：sudo $0 --apply$([ "$DO_ROS" = 1 ] && echo ' --ros')"
  exit 0
fi

if (( EUID != 0 )); then
  echo "✗ --apply 需要 root：sudo $0 --apply" >&2
  exit 1
fi

write_ubuntu_sources() {
  local file="$1" base="$2"
  local security="$base"
  [[ "$base" == *"archive.ubuntu.com"* ]] && security="http://security.ubuntu.com/ubuntu/"
  cat > "$file" <<EOF
# 由 tools/switch_apt_source.sh 生成（$(date '+%F %T')，镜像：$best_name）
Types: deb
URIs: $base
Suites: noble noble-updates noble-backports
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg

Types: deb
URIs: $security
Suites: noble-security
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
}

if [[ -f "$SOURCES_DEB822" ]]; then
  backup="$SOURCES_DEB822.bak.$(date +%Y%m%d-%H%M%S)"
  cp -a "$SOURCES_DEB822" "$backup" || { echo "✗ 备份失败：$backup" >&2; exit 1; }
  write_ubuntu_sources "$SOURCES_DEB822" "$best_ubuntu"
  echo "✓ 已写入 $SOURCES_DEB822（备份：$backup）"
elif [[ -f "$SOURCES_LIST" ]]; then
  backup="$SOURCES_LIST.bak.$(date +%Y%m%d-%H%M%S)"
  cp -a "$SOURCES_LIST" "$backup" || { echo "✗ 备份失败：$backup" >&2; exit 1; }
  {
    echo "# 由 tools/switch_apt_source.sh 生成（$(date '+%F %T')，镜像：$best_name）"
    echo "deb $best_ubuntu noble main restricted universe multiverse"
    echo "deb $best_ubuntu noble-updates main restricted universe multiverse"
    echo "deb $best_ubuntu noble-backports main restricted universe multiverse"
    if [[ "$best_ubuntu" == *"archive.ubuntu.com"* ]]; then
      echo "deb http://security.ubuntu.com/ubuntu/ noble-security main restricted universe multiverse"
    else
      echo "deb $best_ubuntu noble-security main restricted universe multiverse"
    fi
  } > "$SOURCES_LIST"
  echo "✓ 已写入 $SOURCES_LIST（备份：$backup）"
else
  echo "✗ 找不到 $SOURCES_DEB822 或 $SOURCES_LIST，放弃" >&2
  exit 1
fi

# 可选：ROS 源
if (( DO_ROS )); then
  if [[ "$best_ros" == "-" ]]; then
    echo "· $best_name 没有 ROS2 镜像，跳过 ros2.list"
  elif [[ -f "$ROS_LIST" ]]; then
    ros_backup="$ROS_LIST.bak.$(date +%Y%m%d-%H%M%S)"
    cp -a "$ROS_LIST" "$ros_backup" || true
    keyring=/usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=$keyring] $best_ros noble main" > "$ROS_LIST"
    echo "✓ 已写入 $ROS_LIST（备份：$ros_backup）"
  else
    echo "· 没有 $ROS_LIST（ROS 未安装），跳过"
  fi
fi

echo
echo "== apt-get update =="
apt-get update -q || echo "! apt-get update 失败，检查源是否可访问；可用备份回滚"

echo
echo "完成。回滚：把 /etc/apt/sources.list.d/ubuntu.sources.bak.* 复制回去。"
