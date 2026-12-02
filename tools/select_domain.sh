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
#
# 结果写进 tools/domain.env，之后 tools/env.sh 会自动读取。
# 组内人数不限：同组所有人写同一个域号即可。
# =============================================================================
set -uo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILE="$DIR/domain.env"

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

ans="${1:-}"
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
echo
echo "  让当前终端也生效（新终端会自动读取）："
echo "      source tools/env.sh"
