#!/usr/bin/env bash
# =============================================================================
# select_domain.sh —— 选本组的 DDS 域号（10 个组，每组一个域）
# =============================================================================
# 为什么需要它：多组共用同一网络时，如果都用默认域 0，会出现
# 「看到别人的 /joint_states」「标定混入另一台机器人的关节角」
# 「RViz 收到别人的 /robot_description 而报找不到网格」。
#
# 约定（要改就改下面 GROUP_DOMAINS 一行，这一处即可）：
#     组 1 → 11    组 2 → 12   …   组 9 → 19    组 10 → 20
#
# 用法：
#     ./tools/select_domain.sh          # 交互：输入组号或直接输入域号
#     ./tools/select_domain.sh 3        # 直接指定组 3
#     ./tools/select_domain.sh 37       # 直接指定域号 37
#     ./tools/select_domain.sh --no-env 3   # 只写 domain.env，不改 ~/.bashrc
#     ./tools/select_domain.sh --remove-env # 撤销 ~/.bashrc 里的那段
#
# 结果写进 tools/domain.env，之后 tools/env.sh 会自动读取。
# 同时把 `source tools/env.sh` 写进 ~/.bashrc（带标记、幂等），之后**新终端自动生效**，
# 不需要再手动 source（原 install_env 的职责已并入本脚本）。
#
# 组内人数不限：同组所有人写同一个域号即可。
# =============================================================================
set -uo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILE="$DIR/domain.env"

# ~/.bashrc 里的环境段（原 install_env.sh 的职责，合并到这里）
ENV_SH="$DIR/env.sh"
BASHRC="${BASHRC:-$HOME/.bashrc}"
MARK_BEGIN="# >>> lite_ws env (tools/select_domain.sh) >>>"
MARK_END="# <<< lite_ws env <<<"

strip_env_block() {  # $1=src $2=dst
  awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
    $0 == b {skip=1; next}
    $0 == e {skip=0; next}
    !skip {print}
  ' "$1" > "$2"
}

remove_env_block() {
  if [[ ! -f "$BASHRC" ]]; then
    echo "  · $BASHRC 不存在，无需撤销"
    return 0
  fi
  local tmp; tmp=$(mktemp)
  strip_env_block "$BASHRC" "$tmp"
  if cmp -s "$BASHRC" "$tmp"; then
    echo "  · $BASHRC 里没有本脚本写入的配置段"
  else
    cp -a "$BASHRC" "$BASHRC.bak.$(date +%Y%m%d-%H%M%S)" 2>/dev/null || true
    mv "$tmp" "$BASHRC"
    echo "  ✓ 已从 $BASHRC 移除 lite_ws 环境段"
  fi
  rm -f "$tmp"
}

# 组号 → 域号（索引 0 是组 1）
GROUP_DOMAINS=(11 12 13 14 15 16 17 18 19 20)
GROUP_COUNT=${#GROUP_DOMAINS[@]}

domain_of_group() {
  local g="$1"
  case "$g" in ''|*[!0-9]*) return 1 ;; esac
  (( g >= 1 && g <= GROUP_COUNT )) || return 1
  echo "${GROUP_DOMAINS[$((g - 1))]}"
}

valid_domain() {  # 0~101 是 ROS 2 允许的常规范围
  case "$1" in ''|*[!0-9]*) return 1 ;; esac
  (( $1 >= 0 && $1 <= 101 ))
}

echo "============================================================"
echo " 选择本组的 ROS 2 DDS 域号"
echo "============================================================"
for (( i = 0; i < GROUP_COUNT; i += 5 )); do
  line=""
  for (( j = i; j < i + 5 && j < GROUP_COUNT; j++ )); do
    line+="   组 $((j + 1)) → 域 ${GROUP_DOMAINS[$j]}"
  done
  echo "$line"
done
echo
echo " 同一组的**所有人**用同一个域；不同组必须不同。"
echo " 如果本组另有约定，也可以直接输入任意 0~101 的域号。"
echo "============================================================"

INSTALL_ENV=1
REMOVE_ENV=0
ans=""
for a in "$@"; do
  case "$a" in
    --no-env)      INSTALL_ENV=0 ;;
    --remove-env)  REMOVE_ENV=1 ;;
    -h|--help)     sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)             ans="$a" ;;
  esac
done

if (( REMOVE_ENV )); then
  remove_env_block
  exit 0
fi
if [[ -z "$ans" ]]; then
  printf '请输入 组号(1-%d) 或 域号(0-101)：' "$GROUP_COUNT"
  read -r ans
fi

ans="$(echo "$ans" | tr -d '[:space:]')"
if [[ -z "$ans" ]]; then
  echo "✗ 没有输入，已取消" >&2
  exit 1
fi

if domain="$(domain_of_group "$ans")"; then
  echo "  → 你选的是 组 $ans，对应域号 $domain"
elif valid_domain "$ans"; then
  domain="$ans"
  echo "  → 直接使用域号 $domain"
else
  echo "✗ '$ans' 既不是组号(1-$GROUP_COUNT)，也不是合法域号(0-101)" >&2
  exit 1
fi

cat > "$FILE" <<EOM
# 由 tools/select_domain.sh 生成，可手工编辑。
# 组内所有人应保持同一个值；不同组必须不同。
export ROS_DOMAIN_ID=$domain
EOM

echo
echo "✓ 已写入 $FILE"
echo "  当前域号：$domain"

# ---------------------------------------------------------------------------
# 把 source tools/env.sh 写进 ~/.bashrc
# ---------------------------------------------------------------------------
env_block() {
  cat <<EOF
$MARK_BEGIN
# 由 tools/select_domain.sh 生成；撤销请执行 ./tools/select_domain.sh --remove-env
if [ -f "$ENV_SH" ]; then
  . "$ENV_SH" >/dev/null 2>&1 || true
fi
$MARK_END
EOF
}

if (( INSTALL_ENV )); then
  if [[ -f "$BASHRC" ]] && grep -qF "$MARK_BEGIN" "$BASHRC"; then
    echo
    echo "  ✓ ~/.bashrc 已配置过（$BASHRC），新终端会自动生效"
  else
    if [[ -e "$BASHRC" ]]; then
      cp -a "$BASHRC" "$BASHRC.bak.$(date +%Y%m%d-%H%M%S)" 2>/dev/null || true
    else
      mkdir -p "$(dirname "$BASHRC")" 2>/dev/null || true
    fi
    if [[ -w "$(dirname "$BASHRC")" || -w "$BASHRC" ]]; then
      tmp=$(mktemp)
      [[ -f "$BASHRC" ]] && strip_env_block "$BASHRC" "$tmp" || : > "$tmp"
      [[ -s "$tmp" && -n "$(tail -c1 "$tmp")" ]] && printf '\n' >> "$tmp"
      env_block >> "$tmp"
      mv "$tmp" "$BASHRC"
      echo
      echo "  ✓ 已写入 $BASHRC（新终端自动生效；撤销：./tools/select_domain.sh --remove-env）"
    else
      echo
      echo "  ! 无法写入 $BASHRC（权限不足），请手动把下面一行加进去：" >&2
      echo "      source $ENV_SH" >&2
    fi
  fi
fi

echo
echo "  让当前终端也生效："
echo "      source tools/env.sh"
