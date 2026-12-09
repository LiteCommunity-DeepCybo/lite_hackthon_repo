#!/usr/bin/env python3
"""收工记账回归：`_note_arm` 必须**跨进程累加**，不能把文件覆写成只剩本进程的臂。

2026-11-27 现场：一轮里左臂抓放绿瓶、右臂抓放白瓶，最后几条右臂指令把
`$LITE_GRASP_OUT/.used_arms` 覆写成 "right" → `down` 只 park 右臂，
**左臂停在 demo 高位直接 ZERO_TORQUE，脱力掉下来**（用户当场看到）。
根因：`with open(path, "w") as f: f.write(... | _load_used())`
—— 打开即截断，随后 `_load_used()` 读到空文件。

用子进程跑：`_USED_ARMS` 与 `_USED_ARMS_FILE` 都是模块级，同一进程测不出来。
"""
import json
import os
import shlex
import subprocess

PKG = os.environ.get("LITE_GRASP_PKG", "/root/lite_grasp_agent")
WS = os.environ.get("LITE_WS", "/root/lite_ws")


def _run(code, out_dir):
    """在独立进程里跑一小段 python，返回它打印的 JSON。"""
    env = dict(os.environ)
    env["LITE_GRASP_OUT"] = out_dir
    env["PYTHONPATH"] = f"{PKG}:{env.get('PYTHONPATH', '')}"
    cmd = ("source /opt/ros/jazzy/setup.bash >/dev/null; "
           f"source {WS}/install/setup.bash >/dev/null; "
           f"/usr/bin/python3 -c {shlex.quote(code)}")
    r = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True,
                       env=env, timeout=240)
    assert r.returncode == 0, (r.stdout[-800:], r.stderr[-900:])
    return json.loads(r.stdout.strip().splitlines()[-1])


def test_note_arm_merges_across_processes(tmp_path):
    out = str(tmp_path)
    _run("import lite_grasp_agent.pipeline as P; P._note_arm('left'); print('{}')", out)
    d = _run("import json, lite_grasp_agent.pipeline as P; "
             "P._note_arm('right'); print(json.dumps(P.used_arms()))", out)
    assert d == ["left", "right"], f"后一条臂的指令把前一条覆写掉了：{d}"


def test_reset_clears_file(tmp_path):
    out = str(tmp_path)
    _run("import lite_grasp_agent.pipeline as P; P._note_arm('left'); print('{}')", out)
    d = _run("import json, lite_grasp_agent.pipeline as P; "
             "P.reset_used_arms(); print(json.dumps(P.used_arms()))", out)
    assert d == [], d
