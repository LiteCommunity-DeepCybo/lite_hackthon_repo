"""calib_env_check：标定前置条件只读自检（不动机器人、不开相机）。

回答一个问题：**现在能不能给腕相机重标**——板模型、URDF、现用外参、
两只腕相机的设备节点、运动服务、ROS/pinocchio 环境，缺哪一项直接点名。
"""
from __future__ import annotations

import os
import time
from pathlib import Path

import numpy as np


def _item(name, ok, detail, **kw):
    d = {"name": name, "ok": bool(ok), "detail": detail}
    d.update(kw)
    return d


def _mtime(p):
    try:
        return time.strftime("%m-%d %H:%M", time.localtime(Path(p).stat().st_mtime))
    except OSError:
        return None


def run(args):
    from . import apply as ap
    from . import core

    probe = bool(args.get("probe_cameras", False))
    checks = []

    # 1. 文件与环境 ------------------------------------------------------
    checks.append(_item("board.json", Path(core.BOARD_JSON).exists(),
                        core.BOARD_JSON, mtime=_mtime(core.BOARD_JSON)))
    urdf = None
    try:
        urdf = ap._urdf_path({})
        checks.append(_item("URDF", Path(urdf).exists(), urdf, mtime=_mtime(urdf)))
    except Exception as exc:  # noqa: BLE001
        checks.append(_item("URDF", False, f"{type(exc).__name__}: {exc}"))
    hej = Path(core.HAND_EYE_JSON)
    checks.append(_item("wrist_camera_handeye.json", hej.exists(), str(hej),
                        mtime=_mtime(hej)))
    # 域不写死：只要求已由用户确认（preflight.json），并与当前环境一致
    _dom = os.environ.get("ROS_DOMAIN_ID")
    from lite_grasp_agent import paths as _gpaths
    _pf = Path(os.environ.get("LITE_GRASP_OUT") or str(_gpaths.out_dir())) / "preflight.json"
    _pf_dom = None
    try:
        import json as _json
        _pf_dom = str(_json.load(open(_pf)).get("domain"))
    except Exception:  # noqa: BLE001
        pass
    checks.append(_item("ROS_DOMAIN_ID", bool(_dom) and (not _pf_dom or _dom == _pf_dom),
                        f"={_dom}（preflight={_pf_dom or '无'}；不设默认域）"))
    try:
        import pinocchio  # noqa: F401
        checks.append(_item("pinocchio", True, "可导入（说明 ROS 已 source）"))
    except Exception as exc:  # noqa: BLE001
        checks.append(_item("pinocchio", False,
                            f"导入失败 {type(exc).__name__}: {exc} → 先 source /opt/ros/jazzy"))

    # 2. 板模型 ----------------------------------------------------------
    board_info = None
    try:
        brd = core.board()
        board_info = {"kind": brd.kind, "marker_mm": float(brd.marker_m * 1000),
                      "pitch_mm": float(brd.pitch_m * 1000), "ydown": bool(brd.ydown),
                      "n_markers": int(len(brd.layout)),
                      "corner_radius_mm": float(brd.corner_m * 1000) if brd.corner_m else None,
                      "dict": int(brd.dict_id)}
        checks.append(_item("板模型", True, board_info))
    except Exception as exc:  # noqa: BLE001
        checks.append(_item("板模型", False, f"{type(exc).__name__}: {exc}"))

    # 3. URDF 现用外参 ---------------------------------------------------
    joints = {}
    try:
        joints = ap.read_urdf_joints(urdf)
        hj = joints.get("head_camera_joint")
        checks.append(_item("head_camera_joint", bool(hj),
                            hj or "缺失（头相机外参是验证基准，不能动）"))
        for arm in ("left", "right"):
            j = joints.get(f"{arm}_wrist_camera_joint")
            checks.append(_item(f"{arm}_wrist_camera_joint", bool(j), j or "缺失"))
    except Exception as exc:  # noqa: BLE001
        checks.append(_item("URDF 解析", False, f"{type(exc).__name__}: {exc}"))

    # 4. 现用外参文件 ----------------------------------------------------
    cfg = {}
    if hej.exists():
        try:
            cfg = core.load_json(hej)
            for arm in ("left", "right"):
                node = cfg.get(arm) or {}
                intr = node.get("intrinsics") or {}
                checks.append(_item(f"{arm} 现用外参", bool(node.get("translation_m")),
                                    {"xyz_m": node.get("translation_m"),
                                     "rpy_rad": node.get("rpy_rad"),
                                     "fx": intr.get("fx"), "rms_px": intr.get("rms_px"),
                                     "spread_mm": (node.get("board_spread_mm") or {}).get("median")}))
        except Exception as exc:  # noqa: BLE001
            checks.append(_item("现用外参解析", False, f"{type(exc).__name__}: {exc}"))

    # 5. 腕相机设备节点 --------------------------------------------------
    try:
        perc = core.perception()
        # 设备不在代码里写死：env LITE_WRIST_LEFT/RIGHT 或 ~/.calib/cameras.json
        devs = {}
        for _arm in ("left", "right"):
            try:
                devs[_arm] = perc.wrist_device(_arm)
            except Exception as exc:  # noqa: BLE001
                checks.append(_item(f"{_arm} 腕相机", False,
                                    f"未配置：{exc}"))
        state = "不强制，看机械臂姿态；覆盖不足时采到的视角会被自动跳过"
        for arm, dev in devs.items():
            ok = Path(dev).exists()
            detail = {"dev": dev, "exists": ok, "note": state}
            if ok and probe:
                img = core.grab(dev, n=6)
                detail["probe"] = (f"{img.shape[1]}x{img.shape[0]}" if img is not None
                                   else "开流失败")
            checks.append(_item(f"{arm} 腕相机", ok, detail))
    except Exception as exc:  # noqa: BLE001
        checks.append(_item("腕相机", False, f"{type(exc).__name__}: {exc}"))

    # 6. 运动服务 --------------------------------------------------------
    st = core.stack_state()
    ok_stack = bool(st.get("service")) and st.get("robot", {}).get("state") == "RUNNING"
    checks.append(_item("运动服务 5599", ok_stack,
                        {"service": st.get("service"), "robot": st.get("robot", {}).get("state"),
                         "hint": "没起就 grasp_stack_up / grasp_service_start"} if not ok_stack
                        else {"service": True, "robot": st["robot"]["state"]}))

    # 7. 已有观测/结果 ---------------------------------------------------
    core.OUT.mkdir(parents=True, exist_ok=True)
    arts = {}
    for name in ("result.json", "solved.json", "final.json", "head_board.jpg"):
        p = core.OUT / name
        arts[name] = _mtime(p) if p.exists() else None
    checks.append(_item("标定产物", True, {"dir": str(core.OUT), "files": arts,
                                           "note": "result.json 在=可离线重解；不在=要先 calib_capture"}))

    must = [c for c in checks if c["name"] in
            ("board.json", "URDF", "板模型", "head_camera_joint", "pinocchio")]
    ok = all(c["ok"] for c in must)
    return {"ok": ok, "checks": checks,
            "verdict": "可以开始标定（calib_capture 需要双臂上电 + 运动服务 RUNNING）" if ok
                       else "有必检项未通过，见 checks 里 ok=false 的条目",
            "tip": "真采图前先确认：双臂上电、桌面清空、标定板摆稳且头相机能看到板"}
