#!/usr/bin/env python3
"""高层 agent：一句话完成"抓桌面泡沫"。

用法（板端，运动都在 ros2-shield 里）：

    ros2-shield python3 -m lite_grasp_agent.agent --auto              # 识别→抓→回demo→下垂
    ros2-shield python3 -m lite_grasp_agent.agent --auto --keep       # 抓住后保持（不回demo）
    ros2-shield python3 -m lite_grasp_agent.agent --dry-run           # 只识别+规划，不动
    ros2-shield python3 -m lite_grasp_agent.agent --tilt 50 --y-bias 0.008

流程（与人工操作一致）：
  1. 头相机识别泡沫 → 世界中心 / 顶面高度 / 开口轴
  2. 启动唯一发布者运动服务（若未启动），enable + 授权 TRACKING
  3. 开爪 → 回 demo → 到 pre（tilt 50°，z_top+0.10）
  4. 腕相机闭环居中（抬起-横移-落下，|lateral| < 8 mm）
  5. 受保护下探（20 mm/步，位姿残差 >15 mm 即停）
  6. 闭爪（开度判断：空夹≈0.1 mm，夹住≈43 mm）→ 抬升 8 cm
  7. 成功则回 demo，可选轻放 + 下垂
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from . import pipeline as P
from .mcp_server import OUT_ROOT, ensure_service
from .perception import HeadCam
from . import targets as TGT


def run_once(tilt=50.0, pre_dz=0.10, y_bias=0.0, dry_run=False, keep=False,
             place=False, roi=None, mode="auto", color=None,
             pick="largest", hint_xy=None, semantic=False, target_class=None,
             shape_hint=None):
    if roi is None:
        roi = (300, 490, 280, 470)      # 640x480 基准
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = OUT_ROOT / f"run_{stamp}"
    outdir.mkdir(parents=True, exist_ok=True)
    report = {"outdir": str(outdir), "tilt": tilt, "y_bias": y_bias}
    # 先回 demo 并开爪：否则上一次失败后手臂还停在目标上方，会挡住头相机、
    # 把自己（细长、较高）识别成目标
    if not dry_run:
        report["service"] = ensure_service()
        try:
            P.start()
            # 夹爪自检（事故后必做）：确认能按归一化开度张开、
            # 且力反馈闭爪能停住。不自检就抓 = 拿 3D 打印件当保险丝。
            gp = P.gripper_precheck(arm="right")
            report["gripper_precheck"] = gp
            print("夹爪自检:", "OK" if gp["ok"] else f"FAIL {gp['reasons']}")
            if not gp.get("ok"):
                report["ok"] = False
                report["reason"] = f"夹爪自检未通过：{gp['reasons']}"
                (outdir / "report.json").write_text(
                    json.dumps(report, ensure_ascii=False, indent=2))
                print("[agent] 中止：夹爪自检未通过，不执行抓取")
                return report
            report["open"] = P.open_gripper()
            report["demo"] = P.call({"cmd": "goto", "arm": "right", "q": P.QDEMO,
                                     "tol": 0.035, "timeout": 70})
            print("demo:", {k: report["demo"][k] for k in ("converged", "error", "stable")})
        except Exception as exc:  # noqa: BLE001
            report["service_error"] = str(exc)

    cam = HeadCam()
    try:
        color_img, depth, K = cam.grab()
    finally:
        cam.close()
    det = TGT.detect_targets(color_img, depth, K, roi=roi,
                             color_spec=(color if mode == "color" else None),
                             save_to=outdir / "01_head.jpg")
    report["detect"] = {k: det.get(k) for k in ("ok", "table", "n_candidates", "reason")}
    if not det.get("ok"):
        report["ok"] = False
        (outdir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
        print("[agent] no target:", det.get("reason"))
        return report
    if semantic:
        from . import dsh_vision as VIS
        report["semantic"] = VIS.label_candidates(color_img, det["candidates"])
        print("semantic:", json.dumps(report["semantic"], ensure_ascii=False))
    pick_res = TGT.pick_candidate(det["candidates"], pick, hint_xy=hint_xy,
                                  shape_hint=shape_hint, label_hint=target_class)
    if not pick_res.get("ok"):
        report["ok"] = False
        report["reason"] = pick_res.get("reason")
        (outdir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
        print("[agent] pick failed:", pick_res.get("reason"))
        return report
    chosen = pick_res["chosen"]
    target = chosen
    report["target"] = target
    report["candidates"] = det["candidates"]
    report["graspable"] = TGT.check_graspable(target)
    print("target:", json.dumps(target, ensure_ascii=False))
    print("graspable:", json.dumps(report["graspable"], ensure_ascii=False))
    if dry_run:
        report["plan"] = P.plan(target, tilt, pre_dz, y_bias)
        (outdir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
        return report
    report["service"] = ensure_service()
    report["grasp"] = P.grasp(target, img_dir=str(outdir), tilt_deg=tilt,
                              pre_dz=pre_dz, y_bias=y_bias)
    ok = bool(report["grasp"].get("ok"))
    if ok and not keep:
        if place:
            report["place"] = place_foam()
        report["home"] = P.home(hang=True)
    elif ok and keep:
        report["home"] = P.home(hang=False)
    (outdir / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"[agent] {'SUCCESS' if ok else 'FAILED'}: {outdir}/report.json")
    return report


def finish(park_arms=True, teardown=False):
    """收尾：demo → 双手**缓慢**下垂 →（可选）断开整栈。**绝不直接脱力。**

    `stack.down()` 直接杀运控时，两臂从 demo 高度瞬间脱力砸下
    （右臂 j2 1.05→1.52、j4 1.81→0.21）。所以断栈前先 park 到"卸力后本来也在"的
    低位，之后再断开就不会掉。
    """
    from . import stack as ST

    rep = {}
    if park_arms:
        try:
            rep["park"] = ST.park()
        except Exception as exc:  # noqa: BLE001
            rep["park"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    if teardown:
        rep["down"] = ST.down(park_first=False)   # 已经 park 过，别再来一遍
    return rep


def place_foam(drop=0.10):
    """夹着物体时：下降 drop 后开爪，再抬 5 cm。"""
    lo = P.move_relative([0, 0, -drop], 3.0, "place_lower")
    op = P.open_gripper(0.92)
    up = P.move_relative([0, 0, 0.05], 2.0, "place_lift")
    return {"lower": lo, "release": op, "lift": up}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--auto", action="store_true", help="识别后直接执行完整抓取")
    ap.add_argument("--dry-run", action="store_true", help="只识别 + 规划，不动机器人")
    ap.add_argument("--keep", action="store_true", help="成功后不回 demo")
    ap.add_argument("--place", action="store_true", help="成功后轻放并下垂")
    ap.add_argument("--tilt", type=float, default=50.0)
    ap.add_argument("--pre-dz", type=float, default=0.10)
    ap.add_argument("--y-bias", type=float, default=0.0,
                    help="接近点沿 +y 偏（米）：目标偏远时用 0.008~0.012 换垂直行程")
    ap.add_argument("--mode", default="auto", choices=["auto", "color"],
                    help="auto=桌面上任意物体；color=按颜色筛（配合 --color）")
    ap.add_argument("--color", default=None, help="red/green/blue/... 或 HSV 区间")
    ap.add_argument("--pick", default="largest", choices=["largest", "nearest", "highest", "first"])
    ap.add_argument("--roi", default=None,
                    help="识别 ROI，x0,x1,y0,y1（640x480 基准）；不给则用默认")
    ap.add_argument("--semantic", action="store_true",
                    help="调 dsh/多模态 API 给候选打语义标签（失败自动回退几何）")
    ap.add_argument("--class", dest="target_class", default=None,
                    help="按语义类别筛：cola_bottle / foam_block，或口语 bottle/瓶/泡沫")
    ap.add_argument("--shape", dest="shape_hint", default=None,
                    help="按形状筛：block/slab/plate/cylinder/tall_cylinder")
    ap.add_argument("--check-gripper", action="store_true",
                    help="只做夹爪自检（归一化张开 + 力反馈闭爪），不识别不抓取")
    ap.add_argument("--arm", default="right", choices=["right", "left"])
    ap.add_argument("--park", action="store_true",
                    help="结束后 demo→双手缓慢下垂（不卸力矩）")
    ap.add_argument("--teardown", action="store_true",
                    help="park 之后断开整栈（先下垂再断，避免脱力砸下）")
    a = ap.parse_args()
    if a.check_gripper:
        ensure_service()
        P.start()
        gp = P.gripper_precheck(arm=a.arm)
        print(json.dumps(gp, ensure_ascii=False, indent=2, default=str))
        return 0 if gp.get("ok") else 2
    roi = a.roi
    if roi is not None:
        try:
            roi = tuple(float(v) for v in roi.split(","))
            assert len(roi) == 4
        except Exception:
            ap.error("--roi 需要 4 个数：x0,x1,y0,y1（640x480 基准）")
    rep = run_once(a.tilt, a.pre_dz, a.y_bias, a.dry_run, a.keep, a.place,
                   roi=roi, mode=a.mode, color=a.color, pick=a.pick,
                   semantic=a.semantic, target_class=a.target_class,
                   shape_hint=a.shape_hint)
    if a.park or a.teardown:
        fin = finish(park_arms=True, teardown=a.teardown)
        rep["finish"] = fin
        pk = fin.get("park") or {}
        print("[agent] 收尾 park: ok=%s state=%s 爪=%.1f mm"
              % (pk.get("ok"), pk.get("state"), pk.get("gripper_mm") or -1))
        for arm, info in (pk.get("arms") or {}).items():
            print("   %s: demo=%s hang=%s" % (arm, info.get("demo"), info.get("hang")))
        if a.teardown:
            dn = fin.get("down") or {}
            print("[agent] 断栈: ok=%s killed=%s left=%s"
                  % (dn.get("ok"), dn.get("killed"), dn.get("left")))
    if a.dry_run:
        print(json.dumps(rep, ensure_ascii=False, indent=2)[:1500])
    return 0 if (a.dry_run or rep.get("grasp", {}).get("ok")) else 2


if __name__ == "__main__":
    sys.exit(main())
