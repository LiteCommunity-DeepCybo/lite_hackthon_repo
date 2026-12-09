#!/usr/bin/env bash
# 把 lite-camera-calibration 安装到 DSH 的技能扫描根，使其出现在 skill 目录里。
#
# DSH 的文件系统 skill provider 只认：
#   <根>/<name>/SKILL.md   或   <根>/<name>.md
# 且不会递归查找 **/SKILL.md。本包已按这个结构组织（SKILL.md 在包根）。
#
# 用法：
#   ./install.sh                 # 直接复制到 <ws>/.dsh/skills/lite-camera-calibration（默认）
#   ./install.sh --agents        # 改为 <ws>/.agents/skills/lite-camera-calibration
#   ./install.sh --user          # 改为 ~/.dsh/skills/lite-camera-calibration
#   ./install.sh --root DIR      # 改为 DIR/lite-camera-calibration
#   ./install.sh --copy          # 同默认（显式写出来）
#   ./install.sh --link          # 用软链代替复制（跟随源码）
#   ./install.sh --force         # 目标已存在真实目录时，移到 .bak.<时间戳> 再装
#   ./install.sh --clean-user    # 顺手移除旧的用户级 ~/.dsh/skills/lite-camera-calibration
#   ./install.sh --uninstall     # 移除安装
set -euo pipefail

NAME="lite-camera-calibration"
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
[ -f "$HERE/SKILL.md" ] || { echo "错误：$HERE 下没有 SKILL.md，不是技能包根目录" >&2; exit 2; }

if [ -z "${LITE_WS:-}" ]; then
  _d="$HERE"
  while [ "$_d" != "/" ]; do
    if [ -d "$_d/src" ] && [ -d "$_d/install" ]; then WS="$_d"; break; fi
    _d="$(dirname "$_d")"
  done
  [ -n "${WS:-}" ] || WS="$(cd "$HERE/../.." 2>/dev/null && pwd || true)"
fi
# 调方可能直接 export LITE_WS（安装脚本自己也可以用 --ws 之外的方式指定）：
# 只写 `if [ -z "$LITE_WS" ]` 会让 WS 在有环境变量时**完全未赋值**，后面 `set -u` 直接炸。
[ -n "${LITE_WS:-}" ] && WS="$LITE_WS"

MODE="copy"          # copy（默认，直接安装） | link
SCOPE="project-dsh"  # project-dsh | project-agents | user | custom
ROOT=""
FORCE=0
UNINSTALL=0
CLEAN_USER=0

while [ $# -gt 0 ]; do
  case "$1" in
    --root)        SCOPE="custom"; ROOT="${2:?--root 需要目录}"; shift 2 ;;
    --agents)      SCOPE="project-agents"; shift ;;
    --user)        SCOPE="user"; shift ;;
    --copy)        MODE="copy"; shift ;;
    --link)        MODE="link"; shift ;;
    --force)       FORCE=1; shift ;;
    --clean-user)  CLEAN_USER=1; shift ;;
    --uninstall)   UNINSTALL=1; shift ;;
    -h|--help)     sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "未知参数：$1（--help 看用法）" >&2; exit 2 ;;
  esac
done

if [ "$SCOPE" = "user" ]; then
  DEST="${DSH_HOME:-$HOME/.dsh}/skills/$NAME"
elif [ "$SCOPE" = "project-agents" ]; then
  [ -n "$WS" ] || { echo "错误：定位不到工程根，请设 LITE_WS" >&2; exit 2; }
  DEST="$WS/.agents/skills/$NAME"
elif [ "$SCOPE" = "custom" ]; then
  DEST="$ROOT/$NAME"
else
  [ -n "$WS" ] || { echo "错误：定位不到工程根，请设 LITE_WS" >&2; exit 2; }
  DEST="$WS/.dsh/skills/$NAME"
fi

clean_user() {
  local old="${DSH_HOME:-$HOME/.dsh}/skills/$NAME"
  if [ -L "$old" ] && [ "$(readlink -f "$old")" = "$HERE" ]; then
    rm -f "$old"; echo "已移除旧的用户级软链：$old"
  fi
}

if [ "$UNINSTALL" = "1" ]; then
  if [ -L "$DEST" ]; then
    rm -f "$DEST"; echo "已移除软链：$DEST"
  elif [ -d "$DEST" ] && grep -qE "^name:[[:space:]]*$NAME[[:space:]]*$" "$DEST/SKILL.md" 2>/dev/null; then
    rm -rf "$DEST"; echo "已移除目录：$DEST"
  elif [ -e "$DEST" ]; then
    echo "拒绝：$DEST 存在但不是 $NAME 技能包；请手动检查" >&2; exit 3
  else
    echo "没有安装：$DEST"
  fi
  exit 0
fi

[ "$CLEAN_USER" = "1" ] && clean_user

mkdir -p "$(dirname "$DEST")"

# 目标已存在：软链直接替换；真实目录默认拒绝
if [ -e "$DEST" ] && [ ! -L "$DEST" ]; then
  # 旧安装副本（frontmatter name 相同）直接替换；别的目录才需要 --force
  if grep -qE "^name:[[:space:]]*$NAME[[:space:]]*$" "$DEST/SKILL.md" 2>/dev/null; then
    rm -rf "$DEST"
  elif [ "$FORCE" != "1" ]; then
    echo "拒绝：$DEST 已存在且不是本技能；加 --force 会先移到 .bak.<时间戳>" >&2
    exit 3
  else
    mv "$DEST" "$DEST.bak.$(date +%Y%m%d_%H%M%S)"
  fi
fi

if [ "$MODE" = "link" ]; then
  ln -sfn "$HERE" "$DEST"
else
  rm -rf "$DEST"
  mkdir -p "$DEST"
  cp -a "$HERE/." "$DEST/"
  find "$DEST" -type d -name '__pycache__' -prune -exec rm -rf {} + 2>/dev/null || true
  find "$DEST" -type d -name '.pytest_cache' -prune -exec rm -rf {} + 2>/dev/null || true
  rm -rf "$DEST/references/archive"
  find "$DEST" -type f -name '*.bak.*' -delete
fi

[ -f "$DEST/SKILL.md" ] || { echo "安装失败：$DEST/SKILL.md 不存在" >&2; exit 4; }
if ! grep -qE "^name:[[:space:]]*$NAME[[:space:]]*$" "$DEST/SKILL.md"; then
  echo "安装失败：$DEST/SKILL.md 的 frontmatter name 不是 $NAME" >&2; exit 4
fi

echo "已安装（$MODE）：$DEST"
[ "$MODE" = "link" ] && echo "  -> $HERE"
echo "  SKILL.md: $DEST/SKILL.md"
echo "下一步：DSH 会在目录刷新时发现它。若列表里没有，确认 DSH 进程 cwd 是工程根（$WS），"
echo "或改用 --user / --agents 换一个扫描根。"
