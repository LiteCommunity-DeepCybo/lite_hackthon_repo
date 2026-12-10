#!/usr/bin/env bash
# =============================================================================
# gen_sha256sums.sh —— 重新生成 SHA256SUMS（交付完整性清单）
# =============================================================================
# 覆盖范围（交付包里应该存在的全部内容）：
#   README.md  version.json  DELIVERY.md  delivery.json  DEPENDENCIES.md  LICENSE
#   lite_ws/src/**  lite_ws/.dsh/skills/**  third_party/**  tools/**
#
# 不覆盖（本机产物 / 每台机器不同）：
#   build/  install/  log/  roslog/          —— colcon 与运行期产物
#   tools/domain.env                        —— 本机选的 DDS 组号，换机器就变
#   __pycache__/  .pytest_cache/  *.pyc  嵌套 .git/  —— 缓存 / 子仓库元数据
#
# 用法：
#   ./tools/gen_sha256sums.sh          # 原地重写 SHA256SUMS
#   ./tools/gen_sha256sums.sh -c       # 只复核现有清单，不改文件
# =============================================================================
set -euo pipefail

WORKSPACE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$WORKSPACE"

if [[ "${1:-}" == "-c" ]]; then
  sha256sum -c SHA256SUMS --quiet
  echo "✓ SHA256SUMS 校验通过（$(wc -l < SHA256SUMS) 条）"
  exit 0
fi

tmp="$(mktemp)"
raw="$(mktemp)"
ign="$(mktemp)"
trap 'rm -f "$tmp" "$raw" "$ign"' EXIT

{
  printf '%s\n' README.md version.json DELIVERY.md delivery.json DEPENDENCIES.md LICENSE
  find lite_ws/src lite_ws/.dsh/skills third_party tools -type f \
    ! -path 'tools/domain.env' \
    ! -path '*/__pycache__/*' \
    ! -path '*/.git/*' \
    ! -path '*/.pytest_cache/*' \
    ! -name '*.pyc'
} > "$raw"

# 排除被 git 忽略的本地文件（skill 自己的 .gitignore：vision.env.local、*handeye*.json、
# *_wrist.yaml、*.bak、grasp_runs/ 等），避免清单与 git 跟踪文件不一致。
if git -C "$WORKSPACE" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  git -C "$WORKSPACE" ls-files -o -i --exclude-standard > "$ign" 2>/dev/null || true
  grep -vFxf "$ign" "$raw" > "$tmp" || true
else
  cp "$raw" "$tmp"
fi

LC_ALL=C sort -o "$tmp" "$tmp"
xargs -d '\n' sha256sum < "$tmp" > SHA256SUMS

echo "✓ 已重写 $WORKSPACE/SHA256SUMS（$(wc -l < SHA256SUMS) 条）"
