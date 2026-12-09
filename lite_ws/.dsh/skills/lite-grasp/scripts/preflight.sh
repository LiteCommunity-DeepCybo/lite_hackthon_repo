#!/usr/bin/env bash
# 开工闸门入口（SKILL §0.-1）：domain 人工确认 + 标定数据检查（§0.5）。
# 实现见同目录 preflight.py；本文件只是薄封装，保证 `bash <skill>/scripts/preflight.sh ...` 可用。
# 用法：scripts/preflight.sh domain|calib|ensure|check|status [--no-gui] [--domain N]
set -uo pipefail
_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
# preflight.py 与本脚本同目录（脚本随 skill 包，不在 <ws>/scripts）。
exec /usr/bin/python3 "${_SELF_DIR}/preflight.py" "$@"
