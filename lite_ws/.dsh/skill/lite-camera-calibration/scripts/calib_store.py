#!/usr/bin/env python3
"""标定数据仓库：所有标定数据只落 ~/.calib，二次标定历史自动 .bak。

目录约定：
    ~/.calib/
      dsh_calib_1/            每次标定一个目录（照片 + result/world/head 结果）
      dsh_calib_2/            ...
      current/                最近一次“已部署”快照（deployed/ + run/）
      current.bak.<时间戳>/   上次快照，二次标定前自动改名
      INDEX.md                跨次索引
      raw/                    MCP 手眼原始观测默认目录

用法：
    python3 scripts/calib_store.py new-run --kind world
    python3 scripts/calib_store.py snapshot --run ~/.calib/dsh_calib_1
    python3 scripts/calib_store.py root
"""
from __future__ import annotations

import argparse
import os
import shutil
import time
from pathlib import Path

ROOT = Path(os.environ.get("LITE_CALIB_ROOT", "~/.calib")).expanduser()

DEPLOYED = [
    "src/Lite_IK_node/config/model/lite_000_asm.urdf",
    "src/lite_motor_controller/lite_description/urdf/lite.urdf.xacro",
    ".dsh/skills/lite-grasp/config/wrist_camera_handeye.json",
    ".dsh/skills/lite-grasp/lite_grasp_agent/perception.py",
]
RESULTS = [
    "final_extrinsics.json", "world_calib_summary.json", "head_depth_imu.json",
    "result.json", "solved.json", "head_calibration.json", "REPORT.md", "README.md",
]


def ts() -> str:
    return time.strftime("%Y%m%d_%H%M%S")


def ensure_root() -> Path:
    ROOT.mkdir(parents=True, exist_ok=True)
    return ROOT


def backup(path: Path) -> Path | None:
    """把已存在的 path 改名为 <name>.bak.<时间戳>，返回新路径。"""
    if not path.exists():
        return None
    dst = path.with_name(f"{path.name}.bak.{ts()}")
    path.rename(dst)
    return dst


def new_run(kind: str = "calib") -> Path:
    """新建 ~/.calib/dsh_calib_<N>；先把 current 备份为 .bak。"""
    ensure_root()
    backup(ROOT / "current")
    n = 1
    while (ROOT / f"dsh_calib_{n}").exists():
        n += 1
    run = ROOT / f"dsh_calib_{n}"
    run.mkdir()
    (run / "README.md").write_text(
        f"# 标定 {run.name}\n\n- 类型: {kind}\n- 创建: {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
        f"- 数据目录: `{run}`\n\n> 所有标定数据只存 `~/.calib`；二次标定旧数据自动 `.bak`。\n",
        encoding="utf-8")
    return run


def snapshot(run: Path, workspace: Path) -> Path:
    """把已部署文件 + 本次结果复制到 ~/.calib/current；旧 current 先 .bak。"""
    ensure_root()
    run = Path(run).expanduser()
    workspace = Path(workspace).expanduser()
    backup(ROOT / "current")
    cur = ROOT / "current"
    cur.mkdir()

    dep = cur / "deployed"
    for rel in DEPLOYED:
        src = workspace / rel
        if not src.exists():
            continue
        dst = dep / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)

    res = cur / "run"
    res.mkdir()
    for name in RESULTS:
        src = run / name
        if src.exists():
            shutil.copy2(src, res / name)
    (cur / "SOURCE.txt").write_text(f"run={run}\nworkspace={workspace}\ntime={ts()}\n",
                                    encoding="utf-8")

    index = ROOT / "INDEX.md"
    line = f"| {time.strftime('%Y-%m-%d %H:%M')} | {run.name} | {run} | snapshot |\n"
    if not index.exists():
        index.write_text("# 标定索引（~/.calib）\n\n| 时间 | 运行 | 目录 | 操作 |\n|---|---|---|---|\n",
                         encoding="utf-8")
    with index.open("a", encoding="utf-8") as fh:
        fh.write(line)
    return cur


def main() -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("new-run")
    p.add_argument("--kind", default="calib")
    p = sub.add_parser("snapshot")
    p.add_argument("--run", required=True)
    p.add_argument("--workspace", default=os.environ.get("LITE_WS") or _ws_from_here())
    sub.add_parser("root")
    args = ap.parse_args()

    if args.cmd == "root":
        print(ensure_root())
    elif args.cmd == "new-run":
        print(new_run(args.kind))
    elif args.cmd == "snapshot":
        print(snapshot(Path(args.run), Path(args.workspace)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
