"""子进程探针：打印工具面（供 test_tool_split 在两种 env 下对比）。"""
import json

from lite_grasp_agent import mcp_server as m

vis = m.visible_tools()
print(json.dumps({
    "names": [t["name"] for t in vis],
    "motion_descs": {t["name"]: t["description"][:30] for t in vis
                     if t["name"] in m.MOTION_PRIMITIVES},
    "by_name": [n for n in m.MOTION_PRIMITIVES if n in m.BY_NAME],
    "count": len(vis),
}))
