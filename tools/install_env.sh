#!/usr/bin/env bash
# =============================================================================
# install_env.sh —— 把 tools/env.sh 写进 shell 启动文件，新终端自动生效
# =============================================================================
# 作用：往 ~/.bashrc（或 --file 指定文件）追加一段带标记的代码，内容等价于：
#
#     source <仓库>/tools/env.sh
#
# 之后每开一个新终端就自动配好 ROS_DOMAIN_ID / ROS_HOME / install 环境，
# 不需要再手动敲 `source tools/env.sh`。
#
# 特点：
#   · 幂等 —— 重复执行只会更新那一段，不会重复追加（靠 >>> / <<< 标记定位）；
#   · 可撤销 —— `--remove` 删掉那一段，恢复原状；
#   · 失败不致命 —— env.sh 出错（比如还没选 DDS 域号）只忽略，不会让 shell 起不来；
#   · 写前备份 —— 修改前复制一份 <file>.bak.<时间戳>。
#
# 用法：
#   ./tools/install_env.sh                # 写入 ~/.bashrc
#   ./tools/install_env.sh --file ~/.zshrc
#   ./tools/install_env.sh --remove       # 撤销
#   ./tools/install_env.sh --dry-run      # 只打印将要写入的内容
# =============================================================================
set -uo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
WORKSPACE=$(cd "$(dirname "$SCRIPT_PATH")/.." && pwd)

MARK_BEGIN="# >>> lite_ws env (tools/install_env.sh) >>>"
MARK_END="# <<< lite_ws env <<<"

TARGET="${HOME}/.bashrc"
REMOVE=0
DRY=0

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

while (( $# )); do
  case "$1" in
    --file)    TARGET="${2:?--file 需要路径}"; shift ;;
    --remove)  REMOVE=1 ;;
    --dry-run) DRY=1 ;;
    -h|--help) usage; exit 0 ;;
    *) printf '✗ 未知参数：%s（--help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

[[ -f "$WORKSPACE/tools/env.sh" ]] || { echo "✗ 找不到 $WORKSPACE/tools/env.sh" >&2; exit 1; }

block() {
  cat <<EOF
$MARK_BEGIN
# 由 tools/install_env.sh 生成；撤销请执行 ./tools/install_env.sh --remove
if [ -f "$WORKSPACE/tools/env.sh" ]; then
  . "$WORKSPACE/tools/env.sh" >/dev/null 2>&1 || true
fi
$MARK_END
EOF
}

echo "  仓库   : $WORKSPACE"
echo "  目标   : $TARGET"
echo "  env.sh : $WORKSPACE/tools/env.sh"
echo

if (( DRY )); then
  echo "== dry-run：将写入以下内容（未修改文件）=="
  block
  exit 0
fi

# 目标文件不存在就创建（并确保父目录存在）
if [[ ! -e "$TARGET" ]]; then
  echo "  目标文件不存在，将创建：$TARGET"
  mkdir -p "$(dirname "$TARGET")"
fi

# 备份
cp -a "$TARGET" "$TARGET.bak.$(date +%Y%m%d-%H%M%S)" 2>/dev/null || true

tmp=$(mktemp)
if (( REMOVE )); then
  awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
    $0 == b {skip=1; next}
    $0 == e {skip=0; next}
    !skip {print}
  ' "$TARGET" > "$tmp"
  if cmp -s "$TARGET" "$tmp"; then
    echo "  · 没有找到由本脚本写入的配置段，文件未改动"
    rm -f "$tmp"
    exit 0
  fi
  mv "$tmp" "$TARGET"
  echo "✓ 已从 $TARGET 移除 lite_ws 环境段"
  echo "  新开终端即恢复原状（当前终端可执行 unset LITE_WS LITE_REPO ROS_DOMAIN_ID 等自行清理）"
  exit 0
fi

# 已存在：先删旧段，再在末尾追加新段
awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
  $0 == b {skip=1; next}
  $0 == e {skip=0; next}
  !skip {print}
' "$TARGET" > "$tmp"

# 保证旧文件末尾有换行，避免拼接后粘在一行
if [[ -s "$tmp" && -n "$(tail -c1 "$tmp")" ]]; then
  printf '\n' >> "$tmp"
fi

block >> "$tmp"
mv "$tmp" "$TARGET"

echo "✓ 已写入 $TARGET"
echo
echo "生效方式："
echo "  · 新开一个终端，或"
echo "  · 当前终端执行：source $TARGET"
echo
echo "验证："
echo "  env | grep -E 'LITE_WS|ROS_DOMAIN_ID|ROS_HOME'"
echo
echo "撤销：./tools/install_env.sh --remove"
