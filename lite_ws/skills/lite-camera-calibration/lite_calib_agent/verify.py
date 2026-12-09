"""calib_verify：拿**头相机**当独立基准，验证腕相机外参的投影误差。

做法（与 verify_he.py 同口径）：
  1. 头相机（URDF 外参）看板 → 每个 marker 中心的世界坐标 PW；
  2. 腕臂回到已采的若干姿态，采腕相机图，取同一批 marker 的像素中心；
  3. 用待验证的 X（T_wrist_cam）把 PW 投到腕相机像素，算误差中位数。

对比三套外参：`new`（calib 结果）、`urdf`（当前 URDF 关节 origin）、
`json`（当前 wrist_camera_handeye.json）。

⚠️ 会驱动机械臂（回到已采姿态），必须带 confirm_motion=true。
⚠️ 不提供"最小二乘精修外参"——那会为了贴实测而破坏几何自洽（SKILL 规则）。
"""
from __future__ import annotations

import time

import cv2
import numpy as np

from . import apply as ap
from . import core


def _project(Pw, X, Twr, K, D):
    Tcw = np.linalg.inv(Twr @ X)
    pc = (Tcw @ np.r_[Pw, 1.0])[:3]
    if pc[2] <= 0:
        return None
    uv, _ = cv2.projectPoints(pc.reshape(1, 1, 3).astype(np.float64),
                              np.zeros(3), np.zeros(3), K, D)
    return uv.reshape(2)


def _variants(arm, X_new, joints, cfg):
    """返回 {name: X}：new / urdf / json 三套。"""
    out = {"new": X_new}
    j = joints.get(f"{arm}_wrist_camera_joint")
    if j:
        out["urdf"] = core.T_of(core.calib().rpy_to_R(j["rpy"]), j["xyz"])
    node = (cfg or {}).get(arm)
    if node and node.get("translation_m") and node.get("rpy_rad"):
        out["json"] = core.T_of(core.calib().rpy_to_R(node["rpy_rad"]),
                                node["translation_m"])
    return out


def run(args):
    arms = list(args.get("arms") or ["left", "right"])
    if not args.get("confirm_motion"):
        return {"ok": False, "error": "会驱动机械臂回到已采姿态，必须带 confirm_motion=true"}
    pose_idx = args.get("poses") or [0, 3, 5, 8, 11]
    src = ap._resolve_source(args)
    d = core.load_json(src)

    brd = core.board()
    st = core.ensure_stack()
    if st.get("state") != "RUNNING":
        return {"ok": False, "error": f"运动服务不在 RUNNING（{st.get('state')}）", "stack": st}

    # 观测来源：result.json（含每姿态 q 与视图）优先，其次 solved.json 里没有 q 就用 result.json
    res_views = None
    for cand in (core.OUT / "result.json",):
        if cand.exists():
            res_views = core.load_json(cand).get("views", {})
            break
    if not res_views:
        return {"ok": False, "error": f"{core.OUT}/result.json 不存在或没有 views，先 calib_capture"}

    joints = ap.read_urdf_joints()
    from pathlib import Path
    cfg = core.load_json(core.HAND_EYE_JSON) if Path(core.HAND_EYE_JSON).exists() else {}

    head_Twb, head_info = core.head_board_pose(brd, save_jpg=core.OUT / "verify_head.jpg")
    core.log(f"头相机板: {head_info['n_markers']} markers rms={head_info['rms_px']:.2f}px")

    PW = {}
    for mid in head_info["ids"]:
        c = np.asarray(brd.center_of(mid), float)
        PW[mid] = (head_Twb @ np.array([c[0], c[1], 0.0, 1.0]))[:3]

    p = core.pipeline()
    out, q0 = {}, core.q_now(tuple(arms))
    try:
        for arm in arms:
            rec = ap._pick(d, arm)
            if not rec:
                out[arm] = {"ok": False, "error": "结果文件里没有该臂"}
                continue
            try:
                X_new = ap._extrinsic_from(rec)
            except KeyError as exc:
                out[arm] = {"ok": False, "error": str(exc)}
                continue
            K = np.array(rec["K"], float) if rec.get("K") else core.perception().wrist_K()
            D = np.array(rec["D"], float).flatten() if rec.get("D") else core.perception().wrist_D(arm)
            variants = _variants(arm, X_new, joints, cfg)
            kin = core.perception().Kin(arm=arm)
            dev = core.dev_for(arm)

            obs, per_pose = [], []
            for idx in pose_idx:
                v = next((x for x in res_views.get(arm, []) if x.get("i") == idx), None)
                if v is None:
                    continue
                try:
                    p.call({"cmd": "goto", "arm": arm, "q": [float(x) for x in v["q"]],
                            "tol": 0.04, "timeout": 60})
                except Exception as exc:  # noqa: BLE001
                    per_pose.append({"pose": idx, "error": f"goto: {exc}"})
                    continue
                time.sleep(0.4)
                im = core.grab(dev)
                if im is None:
                    per_pose.append({"pose": idx, "error": "取图失败"})
                    continue
                cc, ii = core.calib().detect(im, brd)
                common = [int(m) for m in ii if int(m) in PW]
                if len(common) < 8:
                    per_pose.append({"pose": idx, "n_common": len(common), "skip": True})
                    continue
                by = {int(k): c.reshape(4, 2).mean(axis=0) for c, k in zip(cc, ii)}
                tw, Rw = kin.fk([float(x) for x in p.state()[arm]],
                                f"{arm}_wrist_pitch_link")
                Twr = core.T_of(Rw, tw)
                row = {"pose": idx, "n_common": len(common)}
                for name, X in variants.items():
                    errs = []
                    for m in common:
                        uv = _project(PW[m], X, Twr, K, D)
                        if uv is not None:
                            errs.append(float(np.linalg.norm(uv - by[m])))
                    if errs:
                        row[name] = round(float(np.median(errs)), 1)
                per_pose.append(row)
                for m in common:
                    obs.append((PW[m], by[m], Twr))
                core.log(f"  {arm} 位姿{idx}: {row}")

            rec_out = {"ok": bool(obs), "n_obs": len(obs), "per_pose": per_pose}
            for name, X in variants.items():
                errs = []
                for Pw, uv, Twr in obs:
                    uvp = _project(Pw, X, Twr, K, D)
                    if uvp is not None:
                        errs.append(float(np.linalg.norm(uvp - uv)))
                if errs:
                    e = np.array(errs)
                    rec_out[name] = {"median_px": round(float(np.median(e)), 1),
                                     "p90_px": round(float(np.percentile(e, 90)), 1),
                                     "max_px": round(float(e.max()), 1)}
            out[arm] = rec_out
    finally:
        restore = core.restore(q0)

    return {"ok": any(v.get("ok") for v in out.values()) if out else False,
            "source": str(src), "head": {"n_markers": head_info["n_markers"],
                                          "rms_px": head_info["rms_px"]},
            "arms": out, "restore": restore,
            "judge": "median_px 越小越好；new 应不差于 urdf/json，且三者在同一量级（十几~几十 px）"}
