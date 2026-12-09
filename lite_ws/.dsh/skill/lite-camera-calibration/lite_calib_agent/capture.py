"""calib_capture：控臂扫 16 个姿态 → 采腕相机图 → 解内参（顺带 5 算法手眼）。

一次采完，观测全部落盘 `result.json`（含每视角 obj/ipts/q），之后换算法、扫 fx
都不用再动机器人 —— 这是 handeye_v2 的关键设计。
"""
from __future__ import annotations

import time

import cv2
import numpy as np

from . import core


def run(args):
    arms = list(args.get("arms") or ["right"])
    bad = [a for a in arms if a not in ("left", "right")]
    if bad:
        return {"ok": False, "error": f"未知 arm: {bad}（只认 left/right）"}
    if not args.get("confirm_motion"):
        return {"ok": False, "error": "会连续驱动机械臂，必须带 confirm_motion=true。"
                                     "先在 UI 里确认双臂已上电、周围无人、桌面无遮挡。"}
    min_views = int(args.get("min_views", core.MIN_VIEWS))
    save_images = bool(args.get("save_images", True))
    delta_settle = float(args.get("settle_s", 0.35))
    goto_timeout = float(args.get("goto_timeout_s", 60))

    out = core.OUT
    out.mkdir(parents=True, exist_ok=True)

    brd = core.board()
    st = core.ensure_stack()
    if st.get("state") != "RUNNING":
        return {"ok": False, "error": f"运动服务不在 RUNNING（{st.get('state')}），先起栈",
                "stack": st}

    q0 = core.q_now(tuple(arms))
    core.save_json(out / "q_restore.json", q0)
    core.log(f"起始姿态 {q0}")

    head_Twb, head_info = core.head_board_pose(brd, save_jpg=out / "head_board.jpg")
    core.log(f"头相机板: {head_info['n_markers']} markers rms={head_info['rms_px']:.2f}px "
             f"t={np.round(head_Twb[:3, 3], 4)}")

    res, allviews = {}, {}
    p = core.pipeline()
    for arm in arms:
        kin = core.perception().Kin(arm=arm)
        dev = core.dev_for(arm)
        views = []
        core.log(f"\n===== {arm}  {dev}")
        for i, (tag, q) in enumerate(core.poses(arm)):
            try:
                p.call({"cmd": "goto", "arm": arm, "q": [float(v) for v in q],
                        "tol": 0.04, "timeout": goto_timeout})
            except Exception as exc:  # noqa: BLE001
                core.log(f"  #{i:02d} {tag:10s} goto 失败 {exc}")
                continue
            time.sleep(delta_settle)
            im = core.grab(dev)
            if im is None:
                core.log(f"  #{i:02d} {tag:10s} 取图失败")
                continue
            cc, ii = core.calib().detect(im, brd)
            if len(ii) < 10:
                core.log(f"  #{i:02d} {tag:10s} markers={len(ii):2d} 少，跳过")
                continue
            obj, _cents, used = brd.object_points(ii)
            by = {int(k): c.reshape(4, 2) for c, k in zip(cc, ii)}
            ipts = np.vstack([by[k] for k in used])
            span = ipts.max(axis=0) - ipts.min(axis=0)
            cov = float(np.mean(span / np.array([im.shape[1], im.shape[0]])))
            if save_images:
                cv2.imwrite(str(out / f"{arm}_{i:02d}.jpg"), im)
            views.append({"i": i, "tag": tag,
                          "q": [float(v) for v in p.state()[arm]],
                          "obj": obj, "ipts": ipts, "n": len(used), "cov": round(cov, 2)})
            core.log(f"  #{i:02d} {tag:10s} markers={len(used):2d} 覆盖率={cov:.2f}")

        if len(views) < min_views:
            res[arm] = {"ok": False, "error": f"视角只有 {len(views)} < {min_views}"}
            continue

        K, D, rms = core.solve_intrinsics(views)          # 焦距自由
        core.log(f"  内参 rms={rms:.3f} px  fx={K[0, 0]:.2f} fy={K[1, 1]:.2f} "
                 f"cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}")
        core.save_json(out / f"{arm}_intr_{core.W}x{core.H}.json",
                       {"K": K.tolist(), "D": D.flatten().tolist(), "rms_px": rms})

        Rg, tg, Rc, tc, pnp = core.view_observations(views, arm, K, D)
        if len(Rg) < min_views:
            res[arm] = {"ok": False, "error": f"可用观测只有 {len(Rg)} 组"}
            continue
        core.log(f"  PnP rms 中位 {np.median(pnp):.2f} px  max {max(pnp):.2f} px")

        methods = core.handeye_methods(Rg, tg, Rc, tc, head_Twb)
        for name, m in methods.items():
            if "error" in m:
                core.log(f"  {name:10s} 失败 {m['error']}")
                continue
            dh = m.get("delta_head_mm", {})
            core.log(f"  {name:10s} xyz={np.round(m['xyz_m'], 4)} "
                     f"散布中位 {m['spread_mm']['median']:5.1f} mm  头机δ|{dh.get('norm', 0):5.1f}| mm")

        rec = core.summarize_arm(views, rms, K, D, pnp, methods)
        rec["ok"] = True
        res[arm] = rec
        allviews[arm] = [{k: (v[k].tolist() if isinstance(v[k], np.ndarray) else v[k])
                          for k in ("i", "tag", "q", "n", "cov", "obj", "ipts",
                                    "pnp_rms") if k in v} for v in views]

    payload = {"head_Twb_urdf": head_Twb.tolist(), "head_info": head_info,
               "board_json": core.BOARD_JSON, "resolution": [core.W, core.H],
               "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
               "result": res, "views": allviews}
    core.save_json(out / "result.json", payload)
    core.log(f"\n观测已落盘 {out / 'result.json'}")

    restore = core.restore(q0)
    core.log(f"复位 {restore}")

    return {"ok": all(bool(r.get("ok")) for r in res.values()) if res else False,
            "result_json": str(out / "result.json"),
            "head": {k: (float(v) if isinstance(v, float) else v)
                     for k, v in head_info.items() if k != "ids"},
            "arms": res, "restore": restore,
            "next": "calib_solve 可用同一批观测换算法/扫 fx；calib_verify 用头相机验证"}
