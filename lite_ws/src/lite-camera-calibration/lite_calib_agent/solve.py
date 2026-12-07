"""calib_solve：用已采的观测离线重解（换算法 / 固定或扫 fx），**不动机械臂**。

输入 `result.json`（calib_capture 产出，含每视角的板坐标、像素、关节值）。
输出 `solved.json`，结构与本 agent 其它工具一致。
"""
from __future__ import annotations

import time

import numpy as np

from . import core


def _load(args):
    path = args.get("result_json") or str(core.OUT / "result.json")
    d = core.load_json(path)
    if "views" not in d or not d["views"]:
        raise FileNotFoundError(f"{path} 里没有 views —— 先跑 calib_capture")
    return path, d


def _solve_one(views, arm, fx, head_Twb):
    K, D, rms = core.solve_intrinsics(views, fx=fx)
    Rg, tg, Rc, tc, pnp = core.view_observations(views, arm, K, D)
    if len(Rg) < core.MIN_VIEWS:
        return {"ok": False, "error": f"可用观测只有 {len(Rg)} 组"}
    methods = core.handeye_methods(Rg, tg, Rc, tc, head_Twb)
    rec = core.summarize_arm(views, rms, K, D, pnp, methods)
    rec["ok"] = True
    return rec


def _sweep(views, arm, head_Twb, fx_list):
    """固定主点、扫 fx：看板位置散布与"与头相机的差"怎么变。

    判据（都不需要外部基准）：
      spread  单臂内板在世界中的位置散布 —— 手眼自洽，应随 fx 正确而最小
      dHead   与头相机（URDF 外参）算出的板位置差
    """
    rows = []
    for fx in fx_list:
        try:
            rec = _solve_one(views, arm, fx, head_Twb)
        except Exception as exc:  # noqa: BLE001
            rows.append({"fx": fx, "error": f"{type(exc).__name__}: {exc}"})
            continue
        if not rec.get("ok"):
            rows.append({"fx": fx, "error": rec.get("error")})
            continue
        m = rec["methods"].get("TSAI", {})
        rows.append({"fx": fx,
                     "calib_rms_px": round(rec["calib_rms_px"], 3),
                     "pnp_median_px": round(rec["pnp_rms_median_px"], 2)
                     if rec["pnp_rms_median_px"] else None,
                     "spread_median_mm": round(m.get("spread_mm", {}).get("median", float("nan")), 1),
                     "delta_head_mm": round(m.get("delta_head_mm", {}).get("norm", float("nan")), 1)})
    return rows


def run(args):
    arms = list(args.get("arms") or ["right"])
    fx = args.get("fx")
    fx = float(fx) if fx else None
    sweep = bool(args.get("sweep", False))
    sweep_pct = float(args.get("sweep_pct", 8.0))

    path, d = _load(args)
    head_Twb = np.array(d["head_Twb_urdf"]) if d.get("head_Twb_urdf") else None
    base_fx = float(args.get("sweep_center") or fx or 530.0)

    out = {}
    for arm in arms:
        views = d["views"].get(arm)
        if not views:
            out[arm] = {"ok": False, "error": "没有该臂的观测"}
            continue
        rec = _solve_one(views, arm, fx, head_Twb)
        rec["free_run_rms_px"] = None
        if fx:                                          # 同时给"焦距自由"的对照
            try:
                free = _solve_one(views, arm, None, head_Twb)
                rec["free_run_rms_px"] = round(free["calib_rms_px"], 3)
            except Exception:  # noqa: BLE001
                pass
        if sweep:
            lo, hi = base_fx * (1 - sweep_pct / 100.0), base_fx * (1 + sweep_pct / 100.0)
            grid = list(np.round(np.arange(lo, hi + 1e-6, base_fx * 0.02), 2))
            rec["fx_sweep"] = _sweep(views, arm, head_Twb, [float(v) for v in grid])
        out[arm] = rec

    payload = {"solved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
               "source": path, "fx": fx, "sweep": sweep,
               "head_Twb_urdf": d.get("head_Twb_urdf"), "result": out}
    dst = args.get("out_json") or str(core.OUT / "solved.json")
    core.save_json(dst, payload)
    return {"ok": all(bool(r.get("ok")) for r in out.values()) if out else False,
            "source": path, "solved_json": dst, "fx": fx, "arms": out,
            "note": "fx 为空=焦距自由；给 fx 则固定焦距、主点取像素中心（与 530/639.5/359.5 同口径）"}
