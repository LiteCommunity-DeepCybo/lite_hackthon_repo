"""路径推导：skill 可能被安装到任意目录，**不要假设家目录**。

优先级：环境变量 > 就地推导 > 板端历史默认（`/root/lite_ws` 软链）。

- `LITE_WS`            工作区根（含 `src/`、`scripts/`）
- `LITE_GRASP_PKG`    本包根（`lite_grasp_agent` 的上一级）
- `LITE_GRASP_OUT`    图/JSON 输出根，默认 `<ws>/grasp_runs`
- `LITE_FLOW_STATE`   `.grab_state.json` 路径，默认 `<ws>/.grab_state.json`
- `LITE_URDF`         机器人 URDF，默认 `<ws>/src/Lite_IK_node/config/model/lite_000_asm.urdf`
"""
from __future__ import annotations

import os
from pathlib import Path

# 板端历史默认：仅当环境变量与就地推导都不成立时才用（/root/lite_ws 通常是指向真工作区的软链）
LEGACY_WS = Path("/root/lite_ws")


def pkg_dir() -> Path:
    """本包根（`lite_grasp_agent/` 的上一级）。"""
    return Path(__file__).resolve().parent.parent


def ws_dir() -> Path:
    """工作区根：`LITE_WS` > 从本包位置向上找含 `src/`+`install/` 的目录 > 历史默认。"""
    v = os.environ.get("LITE_WS")
    if v:
        return Path(v).expanduser()
    for parent in (pkg_dir(), *pkg_dir().parents):
        if (parent / "src").is_dir() and (parent / "install").is_dir():
            return parent
    return LEGACY_WS


def out_dir() -> Path:
    """图/JSON 输出根。"""
    v = os.environ.get("LITE_GRASP_OUT")
    return Path(v).expanduser() if v else ws_dir() / "grasp_runs"


def state_path() -> Path:
    """`.grab_state.json`：`LITE_FLOW_STATE` 优先。"""
    v = os.environ.get("LITE_FLOW_STATE")
    return Path(v).expanduser() if v else ws_dir() / ".grab_state.json"


URDF_REL_CANDIDATES = (
    # 旧布局：Lite_IK_node 独立包
    "src/Lite_IK_node/config/model/lite_000_asm.urdf",
    # 新布局：Lite_IK_node 收进 lite_move_controller/lite_ik_node（小写包名）
    "src/lite_move_controller/lite_ik_node/config/model/lite_000_asm.urdf",
)


def urdf_path() -> str:
    """URDF：`LITE_URDF` > 候选路径（存在才用）> `src/**` 按文件名兜底 > 历史默认。

    URDF 的交付位置会随版本变化，这里**不锁死单一布局**：§0.5 的标定检查
    （#5/#6）依赖它，写死一条会把已标定的机器判成未标定（INC-33）。
    """
    v = os.environ.get("LITE_URDF")
    if v:
        return str(Path(v).expanduser())
    for rel in URDF_REL_CANDIDATES:
        cand = ws_dir() / rel
        if cand.exists():
            return str(cand)
    for hit in sorted((ws_dir() / "src").glob("**/lite_000_asm.urdf")):
        return str(hit)
    return str(LEGACY_WS / URDF_REL_CANDIDATES[0])


def mesh_dir() -> Path:
    """指爪 mesh 目录：`<ws>/install/lite_description/share/lite_description/meshes`。"""
    cand = ws_dir() / "install/lite_description/share/lite_description/meshes"
    if cand.is_dir():
        return cand
    return LEGACY_WS / "install/lite_description/share/lite_description/meshes"


def ws_file(name: str) -> str:
    """工作区根下的文件（`last_grasp.json` 这类）。"""
    return str(ws_dir() / name)
