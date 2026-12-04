#!/usr/bin/env bash
# =============================================================================
# sync_calibration.sh —— 把源码里的标定文件同步到 install（运行时真正读取的那份）
# =============================================================================
# 背景：`lite_bringup` 的默认 calibration_file 走 FindPackageShare('lite_calibration')
#       → 解析到 **install/** 里的副本；而人工维护的标定通常放在 **src/**。
#       两份不同步时，驱动会拿旧标定跑（表现为姿态/夹爪对不上）。
#
#       `ros2 run lite_calibration calibrate` 写盘时会自动同步一次；
#       本脚本用于「手工拷贝/替换标定文件后，不想重新 colcon build」的场景。
#
# 用法：
#   ./tools/sync_calibration.sh                 # src → install（有差异才写，先备份）
#   ./tools/sync_calibration.sh --check         # 只比较，不写；有差异退出 1
#   ./tools/sync_calibration.sh --dry-run       # 只打印将做什么
#   ./tools/sync_calibration.sh --src A --dest B  # 指定路径（测试/特殊布局用）
#   ./tools/sync_calibration.sh --no-backup     # 覆盖前不备份（不推荐）
#
# 退出码：0 成功/一致；1 有差异或失败；2 用法错误
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

SRC_DEFAULT="$WORKSPACE/src/lite_motor_controller/lite_calibration/config/calibration.yaml"
DEST_DEFAULT="$WORKSPACE/install/lite_calibration/share/lite_calibration/config/calibration.yaml"

SRC="$SRC_DEFAULT"
DEST="$DEST_DEFAULT"
MODE="sync"          # sync | check
DRY_RUN=0
BACKUP=1

usage() {
  awk 'NR == 1 { next } /^[^#]/ { exit } !/^# =+$/ { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

fail() { printf '✗ %s\n' "$1" >&2; exit 1; }

while (( $# )); do
  case "$1" in
    --check)     MODE="check" ;;
    --dry-run)   DRY_RUN=1 ;;
    --no-backup) BACKUP=0 ;;
    --src)       SRC="${2:?--src 需要路径}"; shift ;;
    --dest)      DEST="${2:?--dest 需要路径}"; shift ;;
    -h|--help)   usage; exit 0 ;;
    *)           printf '✗ 未知参数：%s（用 --help 看用法）\n' "$1" >&2; exit 2 ;;
  esac
  shift
done

echo "============================================================"
echo " 同步标定文件 src → install"
echo "   src : $SRC"
echo "   dest: $DEST"
echo "============================================================"

# --- 源文件检查 -------------------------------------------------------------
[[ -f "$SRC" ]] || fail "找不到源标定文件：$SRC"
[[ -s "$SRC" ]] || fail "源标定文件是空的：$SRC"

# --- 目标目录检查 -----------------------------------------------------------
DEST_DIR="$(dirname "$DEST")"
if [[ ! -d "$DEST_DIR" ]]; then
  fail "install 里没有 lite_calibration（缺 $DEST_DIR）
  先跑一次 ./tools/build.sh 生成 install/，再来同步。"
fi

# --- symlink-install：两份本来就是同一个文件 --------------------------------
if [[ -L "$DEST" ]]; then
  if [[ "$(readlink -f "$DEST")" == "$(readlink -f "$SRC")" ]]; then
    echo "   两者是同一个文件（colcon --symlink-install），无需同步"
    exit 0
  fi
fi

# --- 内容校验：必须是「关节名 → 字段」的映射 ---------------------------------
if ! /usr/bin/python3 - "$SRC" <<'PY'
import sys, yaml
p = sys.argv[1]
try:
    data = yaml.safe_load(open(p, encoding='utf-8'))
except Exception as exc:
    print(f'  YAML 解析失败: {exc}', file=sys.stderr); sys.exit(1)
if not isinstance(data, dict) or not data:
    print('  内容不是非空的映射（关节名 → 字段）', file=sys.stderr); sys.exit(1)
for name, spec in data.items():
    if not isinstance(spec, dict):
        print(f'  关节 {name} 的条目不是映射', file=sys.stderr); sys.exit(1)
    if 'id' not in spec:
        print(f'  关节 {name} 缺少 id', file=sys.stderr); sys.exit(1)
    if 'homing_offset' not in spec and 'closed_position' not in spec:
        print(f'  关节 {name} 既没有 homing_offset 也没有 closed_position', file=sys.stderr); sys.exit(1)
print(f'  校验通过：{len(data)} 个关节')
PY
then
  fail "源标定文件看起来不是合法的 calibration.yaml"
fi

# --- 比较 --------------------------------------------------------------------
SRC_SUM="$(sha256sum "$SRC" | cut -d' ' -f1)"
if [[ -f "$DEST" ]]; then
  DEST_SUM="$(sha256sum "$DEST" | cut -d' ' -f1)"
else
  DEST_SUM=""
fi

if [[ "$SRC_SUM" == "$DEST_SUM" ]]; then
  echo "   已一致，无需操作（sha256 ${SRC_SUM:0:12}…）"
  exit 0
fi

if [[ "$MODE" == "check" ]]; then
  echo "   有差异："
  echo "     src  ${SRC_SUM:0:12}…  $(stat -c %y "$SRC" | cut -d. -f1)"
  echo "     dest ${DEST_SUM:0:12}…  $([[ -f "$DEST" ]] && stat -c %y "$DEST" | cut -d. -f1 || echo '不存在')"
  exit 1
fi

# --- 写入 --------------------------------------------------------------------
if (( DRY_RUN )); then
  echo "   [dry-run] 将执行："
  if (( BACKUP )) && [[ -f "$DEST" ]]; then
    echo "     cp -a \"$DEST\" \"$DEST.bak.<时间戳>\""
  fi
  echo "     cp -a \"$SRC\" \"$DEST\""
  exit 0
fi

if (( BACKUP )) && [[ -f "$DEST" ]]; then
  BAK="$DEST.bak.$(date +%Y%m%d-%H%M%S)"
  cp -a "$DEST" "$BAK"
  echo "   已备份旧文件：$BAK"
fi

cp -a "$SRC" "$DEST"

# --- 复核 --------------------------------------------------------------------
NEW_SUM="$(sha256sum "$DEST" | cut -d' ' -f1)"
if [[ "$NEW_SUM" != "$SRC_SUM" ]]; then
  fail "写入后校验不一致（src ${SRC_SUM:0:12}… / dest ${NEW_SUM:0:12}…）"
fi

echo "   ✓ 已同步（sha256 ${NEW_SUM:0:12}…，$(stat -c %s "$DEST") 字节）"
echo
echo " 重启 bringup 即生效；不需要 colcon build。"
echo " 注意：下一次 colcon build 会用 src 的版本重新生成 install 副本（内容相同）。"
