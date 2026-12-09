"""calib_apply：把解出的外参/内参写回 URDF 与 wrist_camera_handeye.json。

**默认 dry-run**：只打印"现值 → 新值"，不落盘。要真写必须再带 `confirm_apply=true`。

写盘前自动备份（`*.bak.<时间戳>`），并保持 URDF 其它关节/字段逐字节不变
（只替换 `*_wrist_camera_joint` 的 `<origin xyz rpy>`）。
"""
from __future__ import annotations

import re
import shutil
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from . import core


def _urdf_path(args):
    if args.get("urdf"):
        return str(args["urdf"])
    import importlib
    return importlib.import_module("lite_grasp_agent.perception").URDF


def read_urdf_joints(path=None):
    """读 URDF 里 head / 左右腕相机关节的 origin（只读，不改）。"""
    path = path or _urdf_path({})
    root = ET.parse(path).getroot()
    out = {}
    for j in root.findall("joint"):
        name = j.get("name") or ""
        if "camera" not in name:
            continue
        o = j.find("origin")
        if o is None:
            continue
        out[name] = {"xyz": [float(v) for v in o.get("xyz", "0 0 0").split()],
                     "rpy": [float(v) for v in o.get("rpy", "0 0 0").split()]}
    return out


def patch_urdf_text(text, joint, xyz, rpy):
    """只替换指定 joint 块里的 `<origin xyz=... rpy=... />`，返回 (新文本, 旧值)。"""
    key = f'<joint name="{joint}"'
    start = text.find(key)
    if start < 0:
        raise KeyError(f"URDF 里找不到 joint {joint}")
    end = text.find("</joint>", start)
    if end < 0:
        raise ValueError(f"joint {joint} 块不完整")
    block = text[start:end]
    # 属性顺序不固定（本机 URDF 是 rpy 在前），两种都要能改
    m = re.search(r'<origin\b[^>]*?/>', block)
    if m is None:
        raise ValueError(f"joint {joint} 没有 <origin ... />")
    mx = re.search(r'xyz="([^"]*)"', m.group(0))
    mr = re.search(r'rpy="([^"]*)"', m.group(0))
    if mx is None or mr is None:
        raise ValueError(f"joint {joint} 的 <origin> 缺少 xyz 或 rpy")
    old = {"xyz": [float(v) for v in mx.group(1).split()],
           "rpy": [float(v) for v in mr.group(1).split()]}
    new_origin = ('<origin xyz="%.10f %.10f %.10f" rpy="%.10f %.10f %.10f" />'
                  % (xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]))
    new_block = block[:m.start()] + new_origin + block[m.end():]
    return text[:start] + new_block + text[end:], old


def _extrinsic_from(rec):
    """从 solved.json / final.json 的臂记录里取 T_wrist_cam。"""
    if "X" in rec:
        return np.array(rec["X"], float)
    methods = rec.get("methods") or {}
    best = rec.get("best_method")
    if best and best in methods and "X" in methods[best]:
        return np.array(methods[best]["X"], float)
    for m in methods.values():
        if isinstance(m, dict) and "X" in m:
            return np.array(m["X"], float)
    raise KeyError("记录里没有 X（外参）")


def _resolve_source(args):
    """找一份带 X 的结果：solved.json > result.json > final.json。"""
    if args.get("source"):
        return Path(args["source"])
    for name in ("solved.json", "result.json", "final.json"):
        p = core.OUT / name
        if p.exists():
            return p
    raise FileNotFoundError(f"{core.OUT} 下没有 solved.json / result.json / final.json")


def _pick(d, key):
    """兼容两种落盘结构：{"result":{arm:..}} 和 {arm:..}（final.json）。"""
    return d.get(key) if key in d else (d.get("result") or {}).get(key)


def run(args):
    dry_run = bool(args.get("dry_run", True)) and not args.get("confirm_apply")
    arms = list(args.get("arms") or ["left", "right"])
    src = _resolve_source(args)
    d = core.load_json(src)
    urdf_path = _urdf_path(args)
    joints = read_urdf_joints(urdf_path)

    apply_urdf = bool(args.get("write_urdf", True))
    apply_json = bool(args.get("write_json", True))
    want_intr = bool(args.get("write_intrinsics", True))

    plan, missing = {}, []
    for arm in arms:
        rec = _pick(d, arm)
        if not rec or rec.get("ok") is False:
            missing.append(arm)
            continue
        X = _extrinsic_from(rec)
        rpy = core.calib().R_to_rpy(X[:3, :3])
        jname = f"{arm}_wrist_camera_joint"
        item = {"xyz_m": X[:3, 3].round(8).tolist(),
                "rpy_rad": rpy.round(10).tolist(),
                "rpy_deg": np.degrees(rpy).round(3).tolist(),
                "urdf_joint": jname,
                "urdf_now": joints.get(jname),
                "method": rec.get("best_method") or args.get("method") or "solved"}
        if want_intr and rec.get("K"):
            K = np.array(rec["K"], float)
            item["intrinsics"] = {"fx": round(float(K[0, 0]), 3), "fy": round(float(K[1, 1]), 3),
                                  "cx": round(float(K[0, 2]), 3), "cy": round(float(K[1, 2]), 3),
                                  "D": [round(float(v), 6) for v in np.array(rec["D"]).flatten()],
                                  "rms_px": round(float(rec["calib_rms_px"]), 3)
                                  if rec.get("calib_rms_px") else None}
        plan[arm] = item

    out = {"ok": not missing, "dry_run": dry_run, "source": str(src),
           "urdf": urdf_path, "handeye_json": core.HAND_EYE_JSON, "plan": plan}
    if missing:
        out["missing_arms"] = missing
        out["error"] = f"{missing} 没有可用结果（先 calib_solve 出一个 best_method）"

    if dry_run:
        out["hint"] = ("dry-run：确认无误后带 confirm_apply=true 再调一次才会落盘（" \
                       "会先备份 URDF 与 wrist_camera_handeye.json，写完后需重跑运控/IK 才生效）")
        return out

    stamp = time.strftime("%Y%m%d_%H%M%S")
    written = []
    if apply_urdf and plan:
        text = Path(urdf_path).read_text(encoding="utf-8")
        for arm, item in plan.items():
            text, old = patch_urdf_text(text, item["urdf_joint"],
                                        item["xyz_m"], item["rpy_rad"])
            item["urdf_old"] = old
        bak = f"{urdf_path}.bak.{stamp}"
        shutil.copy2(urdf_path, bak)
        Path(urdf_path).write_text(text, encoding="utf-8")
        written.append({"urdf": urdf_path, "backup": bak})

    if apply_json and plan:
        cfg = core.load_json(core.HAND_EYE_JSON) if Path(core.HAND_EYE_JSON).exists() else {}
        for arm, item in plan.items():
            rec = _pick(d, arm)
            X = _extrinsic_from(rec)
            node = cfg.setdefault(arm, {})
            node["frame"] = f"{arm}_wrist_pitch_link -> {arm}_wrist_camera_link"
            node["translation_m"] = [round(float(v), 10) for v in X[:3, 3]]
            node["quaternion_xyzw"] = [round(float(v), 10) for v in core.quat_from_R(X[:3, :3])]
            node["rpy_rad"] = item["rpy_rad"]
            if "intrinsics" in item:
                it = item["intrinsics"]
                node["intrinsics"] = {"fx": it["fx"], "fy": it["fy"], "cx": it["cx"],
                                      "cy": it["cy"], "D": it["D"],
                                      "resolution": [core.W, core.H],
                                      "rms_px": it["rms_px"]}
            sp = (rec.get("methods", {}).get(item["method"], {}) or {}).get("spread_mm")
            if sp:
                node["board_spread_mm"] = sp
        cfg["_note"] = (f"腕相机外参 T(wrist_pitch_link -> 相机光学系)。{stamp} 由 lite_calib_agent 写入"
                        f"（源 {src.name}，方法 {plan and {a: i['method'] for a, i in plan.items()}}）。"
                        " 备份见同目录 *.bak.<时间戳>。")
        bak = f"{core.HAND_EYE_JSON}.bak.{stamp}"
        if Path(core.HAND_EYE_JSON).exists():
            shutil.copy2(core.HAND_EYE_JSON, bak)
        core.save_json(core.HAND_EYE_JSON, cfg)
        written.append({"json": core.HAND_EYE_JSON, "backup": bak})

    out["written"] = written
    out["next"] = ("重启运控/IK（或用 URDF 热加载）后新外参才生效；"
                   "接着跑 calib_verify 做头相机投影验证")
    return out
