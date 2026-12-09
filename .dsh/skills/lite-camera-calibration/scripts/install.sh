#!/bin/bash
# 把 bundle 装到板端并自检（本地执行）
#   bash scripts/install.sh                 # root@rdkx5-1 -> /root/lite_calib_agent
#   bash scripts/install.sh root@192.168.110.42
set -euo pipefail

HOST="${1:-root@rdkx5-1}"
BUNDLE="$(cd "$(dirname "$0")/.." && pwd)"
# 安装目标可用 LITE_CALIB_PKG / DEST 覆盖；默认沿用板端 /root（不是唯一正确位置）
DEST="${LITE_CALIB_PKG:-${DEST:-/root/lite_calib_agent}}"

echo "== 1/3 拷贝 ${BUNDLE} -> ${HOST}:${DEST}"
ssh "$HOST" "mkdir -p ${DEST}"
rsync -a --delete --exclude __pycache__ --exclude '*.bak.*' "${BUNDLE}/" "${HOST}:${DEST}/"

echo "== 2/3 板端语法检查 + MCP 协议自检（不需要 ROS、不动机械臂）"
ssh "$HOST" "cd ${DEST} && chmod +x scripts/*.sh && /usr/bin/python3 -m py_compile lite_calib_agent/*.py scripts/calib_store.py test/*.py && \
  PYTHONPATH=${DEST} LITE_CALIB_OUT=\$HOME/.calib/raw /usr/bin/python3 test/test_mcp_protocol.py | tail -6"

echo "== 3/3 完成。下一步："
cat <<EOF

  手动跑一次环境自检（等价于 MCP 的 calib_env_check）：
    PYTHONPATH=${DEST}:${LITE_GRASP_PKG:-$WS/.dsh/skills/lite-grasp} \\
      bash ${DEST}/scripts/agent_mcp.sh   # 交互式 stdio，一般不用手敲

  注册给 dsh（profiles/robot-web/cordis.patch.yml 里加一段）：
    - insert:
        - id: mcp-lite-calib
          name: '@deepseek-ai/dsh-mcp-client'
          config:
            serverName: lite_calib
            transport: {type: stdio}
            command: ${DEST}/scripts/agent_mcp.sh
            env: {LITE_CALIB_OUT: ${HOME}/.calib/raw}
            toolCallTimeoutMs: 1800000
            failOnStartupError: false
            reconnect: {enabled: true}

  域：**不写死**；agent_mcp.sh 调 <workspace>/scripts/preflight.sh 确认（无显式值就弹窗）。

  标定四步（在 dsh 里）：
    calib_env_check -> calib_capture(confirm_motion=true) -> calib_solve / calib_verify
    -> calib_apply(先 dry-run，确认后 confirm_apply=true)
EOF
