#!/bin/bash
# 把整个 skill（包 + config + scripts + test）装到板端并做一次自检（本地执行）
# 用法：
#   bash scripts/install.sh                    # 默认 root@rdkx5-1 -> /root/lite_grasp_agent
#   bash scripts/install.sh root@192.168.110.42
set -euo pipefail

HOST="${1:-root@rdkx5-1}"
SKILL="$(cd "$(dirname "$0")/.." && pwd)"       # lite_grasp_skill（skill 根）
# 安装目标可用 LITE_GRASP_PKG / DEST 覆盖；默认沿用板端 /root（不是唯一正确位置）
DEST="${LITE_GRASP_PKG:-${DEST:-/root/lite_grasp_agent}}"

echo "== 1/3 拷贝 ${SKILL} -> ${HOST}:${DEST}"
ssh "$HOST" "rm -rf ${DEST} && mkdir -p ${DEST}"
scp -qr "${SKILL}/." "${HOST}:${DEST}/"

echo "== 2/3 板端语法检查 + MCP 协议自检（不需要 ROS）"
ssh "$HOST" "cd ${DEST} && python3 -m py_compile lite_grasp_agent/*.py test/*.py && \
  PYTHONPATH=${DEST} LITE_GRASP_NO_SPAWN=1 python3 test/test_mcp_protocol.py | tail -5"

echo "== 3/3 完成。板端下一步："
cat <<EOF

  # 运行时入口（工作区为准；skill 内 scripts/run_grab_flow.sh 是薄封装）：
  #   <workspace>/scripts/run_grab_flow.sh up|detect|plan|demo|tri|pre|grasp|place|down
  # 或直接用库：
  #   PYTHONPATH=${DEST} python3 -c "import lite_grasp_agent.stack as S; print(S.up())"

  注册给 dsh / 其它 MCP 客户端：
  {
    "mcpServers": {
      "lite-grasp": {
        "command": "ros2-shield",
        "args": ["python3", "-m", "lite_grasp_agent.mcp_server"],
        "env": {"PYTHONPATH": "${DEST}", "LITE_GRASP_OUT": "/root/grasp_runs"}
      }
    }
  }
  或 HTTP： ros2-shield python3 -m lite_grasp_agent.mcp_server --http 8765
  注意：**不要在这里写死 ROS_DOMAIN_ID**；由 scripts/agent_mcp.sh 调
  <workspace>/scripts/preflight.sh 确认（没有显式环境变量就弹窗），见 SKILL §0.-1。
EOF
