#!/usr/bin/python3
"""标准抓取流程 v3 —— **固定脚本，不要再让模型即兴生成**。

流程（顺序不许改，对应 AGENTS.md §9）：

  ① detect     头相机识别：冻结一帧 -> dsh 给 bbox -> 板端算 3D（xy 只是初值）
  ② plan       **只选臂**（pick_arm_for_demo）：只比 pre 位 IK 可达性，不判侧/顶
  ③ demo       只把**选中的那条臂**送到观察位（另一条不许动）
  ④ tri        demo 位三角化：dsh 给腕图 uv -> 双视角求交 -> 用实测 xy 覆盖 target
               **并在之后自动重判侧/顶**（④'，用校正过的 xy）
  ⑤ pre        用校正后的 target 走到 pre（+ 末端 DA 探针）
  ⑥+⑦ grasp    pre 位修正 -> 下探 -> 合爪 -> 抬升验证（+ 居中后 DA 探针）
               （修正与下探必须同一次调用：重新回 pre 会撤销修正）
  ⑧ down       收工：只 park 用过的臂；带着物体直接卸力、不放回

**末端 DA 探针**：纯观察，不参与任何判定。默认常开，每次在"到 pre"和"居中之后"
各跑一次，输出 RGB+深度上下拼接图（da_<tag>_view.jpg），路径在 report.da_probes。
`LITE_DA_PROBE=0` 可关。

用法（每一步一条命令，状态存 <ws>/.grab_state.json）：

  grab_flow.py up                              # 起栈（含控制器加载等待）
  grab_flow.py detect <tag>                    # 输出冻结帧路径（给 dsh 看）
  grab_flow.py detect <tag> '[x0,y0,x1,y1]'    # 框内算 3D，写 state
  grab_flow.py plan                            # ② 只选臂
  grab_flow.py demo                            # ③ 选中臂 -> 观察位 + 腕图
  grab_flow.py tri '[u,v]' [B_mm] [--patch N]  # ④ 双视角水平三角化（B 默认 60；patch 默认自动）+ ④' 重判侧/顶
  grab_flow.py pre                             # ⑤ 到 pre + 腕图 + DA
  grab_flow.py grasp '[u,v]'                   # ⑥⑦ 修正+下探+合爪+抬升 + DA
  grab_flow.py down                            # ⑧ 收工（只 park 用过的臂）
  grab_flow.py retreat                         # 失败后唯一允许的收手：竖直退到 SAFE z → demo

  辅助（纯观察，不动机器人）：
  grab_flow.py da '[u,v]'                      # 当前位姿跑一次 DA，出拼图
  grab_flow.py da_sweep '[u,v]' '[0,-0.02,-0.04,-0.06]'   # 逐档下降各跑一次

环境：由 scripts/run_grab_flow.sh 负责 source ROS 与 PYTHONPATH。
"""
import json
import os
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_WS = os.environ.get("LITE_WS") or os.path.dirname(_HERE)
sys.path.insert(0, os.environ.get("LITE_GRASP_PKG")
                or os.path.join(_WS, ".dsh", "skills", "lite-grasp")
)
import lite_grasp_agent.pipeline as P          # noqa: E402
import lite_grasp_agent.stack as STK           # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flow_gate                                # noqa: E402
import place_offset                             # noqa: E402

STATE = os.environ.get("LITE_FLOW_STATE") or os.path.join(_WS, ".grab_state.json")
OUT = os.environ.get("LITE_GRASP_OUT") or os.path.join(_WS, "grasp_runs")


def ws_file(name):
    return os.path.join(_WS, name)
G = flow_gate.Gate(STATE, OUT)


def archive_prev_session():
    """起栈时把**上一轮会话遗留的文件**归档，避免旧数据当新读数。

    `last_grasp.json` 是 12-07 的、`.grab_state.json` 是上一轮 10:19 的，
    新会话读到会把旧目标/旧判据当现场证据（SKILL §0.1）。归档到
    `grasp_runs/archive/<时间戳>/`（**根目录下**，不放进当前 session，避免下一轮 agent
    在自己的 session 里又读到旧文件），不删除，便于回溯。
    """
    import glob
    import shutil
    ts = time.strftime("%Y%m%d_%H%M%S")
    root = os.environ.get("LITE_GRASP_ROOT") or os.path.join(_WS, "grasp_runs")
    dst = os.path.join(root, "archive", ts)
    os.makedirs(dst, exist_ok=True)
    moved = []
    for p in sorted(glob.glob(ws_file("last_*.json"))):
        try:
            shutil.move(p, dst)
            moved.append(os.path.basename(p))
        except Exception:  # noqa: BLE001
            pass
    for name in (".used_arms",):
        p = os.path.join(OUT, name)
        if os.path.exists(p):
            try:
                shutil.move(p, dst)
                moved.append(name)
            except Exception:  # noqa: BLE001
                pass
    stf = ws_file(".grab_state.json")
    if os.path.exists(stf):
        try:
            shutil.copy2(stf, dst)
            moved.append(".grab_state.json")
        except Exception:  # noqa: BLE001
            pass
    return {"dir": dst, "files": moved}


def j(x, n=4000):
    print(json.dumps(x, ensure_ascii=False, default=str)[:n], flush=True)


def finish(phase, ok, st, **extra):
    """记录本步判据 + 算下一步白名单 + 落盘 + 写 trace（SKILL §1 的机械闸门）。"""
    f = G.record(phase, bool(ok), st, **extra)
    save(st)
    return f


def next_allowed(st):
    return G.summary(st)["next_allowed"]



def load():
    try:
        with open(STATE) as f:
            return json.load(f)
    except Exception:  # noqa: BLE001
        return {}


def save(st):
    with open(STATE, "w") as f:
        json.dump(st, f, ensure_ascii=False, default=str)



def da_probe(uv, arm="right", img_dir=None):
    """在**当前位姿**跑 Depth-Anything，回答"末端深度能不能依赖 DA"。

    做法：取腕图 -> DA 推理（252x448 相对深度）-> 在 `uv` 周围取窗，和纸箱区域比，
    再把 DA 的**相对差**和**几何真值差**（目标顶面 vs 纸箱面）摆在一起。
    DA 是相对深度、无绝对尺度，所以只看"能不能把目标从台面里分出来"。
    """
    import subprocess
    import tempfile

    import cv2
    import numpy as np
    fr = P.wrist_freeze(img_dir, "da", arm=arm)
    if not fr.get("img") is not None:
        return {"ok": False, "reason": "取图失败"}
    out = tempfile.mkdtemp(prefix="da_flow_")
    r = subprocess.run([P.DA_EXEC, "infer", "--model_file", P.DA_MODEL,
                        "--input_file", fr["image"], "--enable_dump", "true"],
                       cwd=out, capture_output=True, text=True, timeout=120)
    f = os.path.join(out, "model_infer_output_0_depth.bin")
    if not os.path.exists(f):
        return {"ok": False, "reason": "DA 无输出", "rc": r.returncode}
    d = np.fromfile(f, dtype=np.float32).reshape(252, 448)
    S = 448.0 / 1280.0
    dn = (d - d.min()) / (d.max() - d.min() + 1e-9)
    col = cv2.applyColorMap((dn * 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
    col = cv2.resize(col, (1280, 720), interpolation=cv2.INTER_NEAREST)
    both = np.vstack([cv2.resize(fr["img"], (1280, 720)), col])
    png = os.path.join(img_dir or "/tmp", "da_probe.jpg")
    cv2.imwrite(png, both)

    def win(u, v, half=40):
        u0, u1 = max(0, int((u - half) * S)), min(447, int((u + half) * S))
        v0, v1 = max(0, int((v - half) * S)), min(251, int((v + half) * S))
        return d[v0:v1, u0:u1]

    res = {"ok": True, "image": png, "depth_min": round(float(d.min()), 3),
           "depth_max": round(float(d.max()), 3)}
    if uv:
        tgt = win(uv[0], uv[1])
        res["target_win"] = {"mean": round(float(tgt.mean()), 3),
                             "std": round(float(tgt.std()), 3)}
        # 参考：同图左下纸箱区（固定），以及画面中心
        ref = win(420, 620, 60)
        res["box_win"] = {"mean": round(float(ref.mean()), 3),
                          "std": round(float(ref.std()), 3)}
        res["da_diff"] = round(float(tgt.mean() - ref.mean()), 3)
        res["da_snr"] = round(float((tgt.mean() - ref.mean()) / (ref.std() + 1e-9)), 2)
    return res


def _park_points():
    """两条臂各自 park 到 hang 后的占位点（tip / 夹爪中部 / 腕相机），给选臂做净空用。

    见 SKILL §2.2 / INCIDENTS INC-24：选臂时必须知道"另一条臂退开以后在哪"，
    否则对侧抓取的 pre 可能正好落在它旁边。
    """
    out = {}
    for a in ("left", "right"):
        try:
            k = P.Kin(arm=a)
            q = np.asarray(STK.HANG[a], float)
            p_tip = np.asarray(k.fk(q)[0], float)
            p_cam = np.asarray(k.fk(q, f"{a}_wrist_camera_link")[0], float)
            v = p_cam - p_tip
            n = float(np.linalg.norm(v)) or 1.0
            p_mid = p_tip + v / n * min(0.08, n)
            out[a] = [p_tip.tolist(), p_mid.tolist(), p_cam.tolist()]
        except Exception:  # noqa: BLE001
            out[a] = []
    return out


def main():
    if len(sys.argv) < 2:
        j({"error": "用法见文件头 docstring"})
        return
    ph = sys.argv[1]
    st = load()

    # ---- 流程闸门（SKILL §1/§3 的机械版）：不合法就拒绝，不给"先试一下"的空间 ----
    try:
        G.require(ph, st)
    except flow_gate.GateRefused as exc:
        j(exc.as_dict())
        sys.exit(flow_gate.EXIT_REFUSED)

    # ⓪ 起栈（流程前置）
    if ph == "up":
        r = STK.up()
        ok = bool(r.get("ok"))
        arch = None
        if ok:                       # 起栈 = 新会话：本轮目标/臂/方式全部作废
            for k in ("target", "arm", "strategy", "replan", "grasp_ok"):
                st.pop(k, None)
            arch = archive_prev_session()
        finish("up", ok, st, joints_ready=r.get("joints_ready"),
               camera_ready=r.get("camera_ready"), archived=arch)
        j({"ok": r.get("ok"), "joints_ready": r.get("joints_ready"),
           "camera_ready": r.get("camera_ready"), "port": r.get("motion_service_port"),
           "archived": arch, "next_allowed": next_allowed(st)})

    # 末端修正前的 DA 深度探针（测"深度能不能依赖 Depth-Anything"）
    elif ph == "da":
        uv = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
        arm = st.get("arm") or "right"
        run = os.path.join(OUT, "flow_da")
        os.makedirs(run, exist_ok=True)
        j(da_probe(uv, arm, run))

    # ① 头相机识别
    elif ph == "detect":
        tag = sys.argv[2]
        d = os.path.join(OUT, "dsh_detect")
        os.makedirs(d, exist_ok=True)
        bbox = json.loads(sys.argv[3]) if len(sys.argv) > 3 else None
        r = P.detect_target_dsh(img_dir=d, tag=tag, bbox=bbox)
        if bbox:
            st["target"] = r
            finish("detect", bool(r.get("ok")), st, tag=tag, bbox=bbox,
                   n_clusters=r.get("n_clusters"), center_world=r.get("center_world"),
                   z_top=r.get("z_top"), height_m=r.get("height_m"))
            j({"ok": r.get("ok"), "center_world": r.get("center_world"),
               "z_top": r.get("z_top"), "height_m": r.get("height_m"),
               "xy_source": "head_camera(仅初值)",
               "next_allowed": next_allowed(st)})
        else:
            j(r)

    # ② 规划（不动臂）
    elif ph == "plan":
        arm = sys.argv[2] if len(sys.argv) > 2 else None
        prefer = sys.argv[3] if len(sys.argv) > 3 else None
        # ② 只选臂（方式留到 ④ 三角化之后）
        r = P.pick_arm_for_demo(st["target"])
        if (r or {}).get("arm"):
            st["arm"] = r["arm"]
            st["strategy"] = None
        finish("plan", bool((r or {}).get("arm")), st, arm=(r or {}).get("arm"))
        j(r)
        j({"next_allowed": next_allowed(st)})

    # ③ 选中臂 -> demo
    elif ph == "demo":
        arm = st.get("arm") or "right"
        # 必须先 ensure_running：栈刚起时运控在 DWELL，home() 会被**静默拒绝**
        # （返回 ok=true 但 converged=false、error≈1.6，臂一步没动，拍到的图就废了）
        P.ensure_running()
        rep = P.home(hang=False, arms=(arm,))
        d = rep.get("goto_demo", {}).get(arm) or {}
        j({"arm": arm, "demo": d})
        # 观察位只要求"稳定在位"：阻抗控制下静态下垂会让 converged 经常为 false
        # （实测 error 0.058 rad≈3.3°、stable 0.006），差 3° 不影响取景。
        _err = float(d.get("error") or 9.0)
        _stab = float(d.get("stable") or 9.0)
        if not d.get("converged") and not (_err < 0.08 and _stab < 0.015):
            finish("demo", False, st, error=_err, stable=_stab,
                   reason="demo 未收敛且偏移过大")
            j({"error": "demo 未收敛且偏移过大，腕图不可用", "detail": d,
               "next_allowed": next_allowed(st)})
            return
        if not d.get("converged"):
            j({"warn": "demo 未严格收敛（阻抗静态下垂），已按稳定位继续", "error_rad": _err})
        # demo 命令只 home，不碰夹爪；新会话到这里可能还是上一轮的闭合状态。
        # 按 SKILL §2.4"到 demo 应完全张开"，这里做一次 close→open 规程并检查**实际位移**：
        # 只看 opening_mm 会被卡死的编码器骗（现场 86.73 一直不变、夹爪根本没动）。
        cyc = P.gripper_cycle(u=0.90, arm=arm)
        _cm = cyc.get("closed_mm")
        _gm = cyc.get("opened_mm")
        try:
            _cm = float(_cm or 0.0); _gm = float(_gm or 0.0)
        except (TypeError, ValueError):
            _cm, _gm = 0.0, 0.0
        _moved = abs(_gm - _cm)
        if not cyc.get("ok") or _gm < 60.0 or _moved < 20.0:
            finish("demo", False, st, error=_err, stable=_stab,
                   gripper_mm=round(_gm, 1), closed_mm=round(_cm, 1),
                   reason=(f"夹爪无响应/未张开（closed={_cm:.1f} → opened={_gm:.1f}，"
                           f"位移 {_moved:.1f} mm < 20 mm）"))
            j({"error": "demo 位夹爪无响应（开合位移不足），禁止进入 tri/pre；检查夹爪线/供电",
               "gripper_mm": round(_gm, 1), "closed_mm": round(_cm, 1),
               "moved_mm": round(_moved, 1), "next_allowed": next_allowed(st)})
            return
        run = os.path.join(OUT, "flow_demo")
        os.makedirs(run, exist_ok=True)
        fr = P.wrist_freeze(run, "demo", arm=arm)
        st["demo_arm"] = arm          # 记录已 demo 的臂，pre 前校验
        finish("demo", True, st, error=_err, stable=_stab,
               converged=bool(d.get("converged")), gripper_mm=round(_gm, 1))
        j({"image": fr.get("image"), "gripper_mm": round(_gm, 1),
           "gripper_px": P.gripper_center_px(fr.get("img")),
           "next_allowed": next_allowed(st)})

    # ④ demo 位三角化（**只校正 xy**）+ 校正 target.xy
    elif ph == "tri":
        uv = json.loads(sys.argv[2])
        arm = st.get("arm") or "right"
        run = os.path.join(OUT, "flow_tri")
        os.makedirs(run, exist_ok=True)
        rest = sys.argv[3:]
        base, patch, steps, mask = 60.0, None, 6, None
        i = 0
        while i < len(rest):
            a = rest[i]
            if a == "--patch" and i + 1 < len(rest):
                patch = int(float(rest[i + 1]))
                i += 2
                continue
            if a == "--steps" and i + 1 < len(rest):
                steps = int(float(rest[i + 1]))
                i += 2
                continue
            if a == "--mask" and i + 1 < len(rest):
                # dsh 给的目标轮廓（多边形点列）或 bbox 两个角点，JSON
                try:
                    mask = json.loads(rest[i + 1])
                except Exception:  # noqa: BLE001
                    mask = None
                i += 2
                continue
            if not a.startswith("--"):
                try:
                    base = float(a)
                except ValueError:
                    pass
            i += 1
        hz0 = (st.get("target") or {}).get("z_top")
        r = P.refine_target_by_tri(st["target"], uv, arm=arm, img_dir=run, tag="tri",
                                   baseline_mm=base, patch=patch, steps=steps,
                                   mask=mask)
        tri = r.get("tri") or {}
        gap = tri.get("ray_gap_mm")
        ms = tri.get("match_score") or {}
        match_min = min([float(v) for k, v in ms.items() if k != "A"] or [0.0])
        try:
            gap_ok = gap is not None and float(gap) <= 20.0
        except (TypeError, ValueError):
            gap_ok = False
        # ④ 的硬判据（SKILL §2.6）：两射线互差 ≤20 mm、match_score ≥0.5。
        # 不过就不许覆盖 target（旧代码这里 ok 就写，等于拿垃圾 xy 去 ⑤）。
        # ④ 除 20 mm / 0.5 之外的两条判据（SKILL §2.6）：
        #   · 角点跟踪数 ≥8：太少说明 ROI 内没有可跟的特征；
        #   · 三角化深度与头相机粗距离一致（depth_check_ok，门限见 LITE_TRI_DEPTH_TOL_MM）。
        _nf = tri.get("n_features")
        feat_ok = (_nf is None) or (int(_nf) >= 8)
        depth_ok = tri.get("depth_check_ok") is not False
        gate_ok = (bool(r.get("ok")) and gap_ok and match_min >= 0.5
                   and feat_ok and depth_ok)
        if gate_ok:
            st["target"] = r["target"]
            # 用户要求：**三角化之后再判侧/顶**
            # 理由：可达性/饱和度高度依赖 xy，头相机 xy 偏 5 cm 时判出来的方式不可信。
            # 臂保持已选的（另一条没去 demo），只重定 侧抓/顶抓。
            try:
                # tri 后重判必须**同时重选臂**，不能把 arm 锁死在 plan 的臂上
                # （否则同侧臂不可行时，永远看不到另一侧的可行解）。同侧优先在 choose 内部。
                rp = P.choose_arm_strategy(st["target"], avoid=_park_points())
                if (rp or {}).get("best"):
                    st["arm"] = rp["best"]["arm"]
                    st["strategy"] = rp["best"]["strategy"]
                    st["replan"] = {"ok": True, "best": rp["best"],
                                    "options": rp.get("options")}
                else:
                    st["replan"] = {"ok": False, "options": (rp or {}).get("options")}
            except Exception as exc:  # noqa: BLE001
                st["replan"] = {"error": f"{type(exc).__name__}: {exc}"}
        finish("tri", gate_ok, st, ray_gap_mm=gap, match_min=round(match_min, 3),
               patch_px=tri.get("patch_px"), patch_source=tri.get("patch_source"),
               shift_mm=r.get("shift_mm"), dz_mm=r.get("dz_mm"),
               gate_bad=(None if gate_ok else
                         {"ray_gap_mm": gap, "match_min": round(match_min, 3),
                          "ok": bool(r.get("ok"))}))
        j({"ok": r.get("ok"), "gate_ok": gate_ok,
           "shift_mm": r.get("shift_mm"), "tri_xy": r.get("tri_xy"),
           "dz_mm": r.get("dz_mm"), "z_source": "head_camera",
           "ray_gap_mm": gap, "match_min": round(match_min, 3),
           "method": tri.get("method"), "n_features": tri.get("n_features"),
           "mask_source": tri.get("mask_source"), "polygon": tri.get("polygon"),
           "detector": tri.get("detector"), "n_views": tri.get("n_views"),
           "depth_mm": tri.get("depth_mm"), "depth_prior_mm": tri.get("depth_prior_mm"),
           "depth_check_mm": tri.get("depth_check_mm"),
           "depth_check_ok": tri.get("depth_check_ok"),
           "affine_reproj_px": tri.get("affine_reproj_px"),
           "patch_px": tri.get("patch_px"), "patch_source": tri.get("patch_source"),
           "marked": r.get("marked") or tri.get("marked"),
           "hz": hz0, "baseline": base, "next_allowed": next_allowed(st)})
        if not gate_ok:
            j({"warn": "④ tri 门限不过（ray_gap>20 mm 或 match<0.5）："
                       "target 未覆盖，不能进 ⑤ pre；只允许重拍 tri / retreat / down"})
        j(r)
        if st.get("replan"):
            j({"replan_after_tri": st["replan"]})

    # ⑤ 用校正后的 target 到 pre
    elif ph == "pre":
        if "target" not in st:
            finish("pre", False, st, reason="no target")
            j({"error": "没有 target：本会话必须先按 ① detect 重建目标（不要复用旧状态）",
               "next_allowed": next_allowed(st)})
            return
        t = st["target"]
        arm = st.get("arm") or "auto"
        # ---- 对侧抓取前先让**空闲臂** park 到 hang（SKILL §2.2 / INCIDENTS INC-24）----
        # 空闲臂停在 demo（工作区中部）时，对侧 pre 可能与它只差几厘米；侧抓下探被它顶住
        # 会被误判成"接触"。所以先在选中臂出发前把另一条臂退开。
        if arm in ("left", "right"):
            _other = "right" if arm == "left" else "left"
            try:
                _tx = float((t.get("center_world") or [0.0])[0])
                _cross = ((arm == "left" and _tx < -0.02) or
                          (arm == "right" and _tx > 0.02))
                if _cross:
                    _kp = P.Kin(arm=_other)
                    _qp = np.asarray(P.state()[_other], float)
                    _tp = np.asarray(_kp.fk(_qp)[0], float)
                    _hp = np.asarray(_kp.fk(np.asarray(STK.HANG[_other], float))[0], float)
                    if float(np.linalg.norm(_tp - _hp)) > 0.02:
                        _pr = STK.park(arms=(_other,))
                        j({"park_idle_arm": {"arm": _other, "ok": _pr.get("ok"),
                                             "why": "对侧抓取，先让空闲臂退到 hang"}})
            except Exception as exc:  # noqa: BLE001
                j({"park_idle_arm": {"arm": _other, "ok": False,
                                     "error": f"{type(exc).__name__}: {exc}"}})
        # 事故修复：tri 换臂后，新臂可能从没 demo 过（还停在 hang），
        # 若直接 home_before=False 从 hang jpath 到 pre 会扫桌子。必须先 demo 新臂。
        if arm in ("left", "right") and st.get("demo_arm") != arm:
            P.ensure_running()
            _hd = P.home(hang=False, arms=(arm,))
            _dd = (_hd.get("goto_demo") or {}).get(arm) or {}
            st["demo_arm"] = arm
            j({"pre_demo": {"arm": arm, "ok": _dd.get("ok"),
                            "converged": _dd.get("converged"),
                            "error": _dd.get("error")}})
            if not _dd.get("ok"):
                finish("pre", False, st, reason=f"pre 前 demo {arm} 失败")
                j({"ok": False, "reason": f"pre 前 demo {arm} 失败，禁止进 pre",
                   "next_allowed": next_allowed(st)})
                return
        run = os.path.join(OUT, "flow_pre")
        os.makedirs(run, exist_ok=True)
        r = P.grasp(t, img_dir=run, prefer=st.get("strategy") or "auto",
                    arm=arm, stop_at_pre=True,
                    vision="none", home_before=False)
        json.dump(r, open(ws_file("last_pre.json"), "w"), ensure_ascii=False, default=str)
        pre = r.get("pre") or {}
        # runner 的 pre 字典键是 `err`（move_pre 返回值），
        # 旧代码只读 `err_m`（另一条 grasp_execute 路径的键）→ 永远 err=None、
        # ok=false。判据不变（≤20 mm），只是两种键名都认。
        err = pre.get("err_m")
        if err is None:
            err = pre.get("err")
        steps = ((st.get("flow") or {}).get("steps") or {})
        # ④ 只认 tri（双视角 60 mm）；tri2 人工 uv 已从流程移除。
        tri_ok = bool((steps.get("tri") or {}).get("ok"))
        xy_tri = (st.get("target") or {}).get("xy_source") == "triangulate"
        try:
            err_ok = err is not None and float(err) <= 0.020
        except (TypeError, ValueError):
            err_ok = False
        ok = bool(r.get("ok")) and tri_ok and xy_tri and err_ok
        finish("pre", ok, st, err_m=err, tri_gate=tri_ok, xy_source=t.get("xy_source"),
               route=r.get("route"))
        j({"ok": ok, "runner_ok": r.get("ok"), "route": r.get("route"),
           "tri_gate": tri_ok, "xy_source": t.get("xy_source"), "err_m": err,
           "plan": r.get("plan"), "pre": r.get("pre"), "image": r.get("image"),
           "next_allowed": next_allowed(st),
           "da_probes": [{"tag": d.get("tag"), "view": d.get("view")}
                         for d in (r.get("da_probes") or [])]}, 3000)

    # ⑥+⑦ pre 位修正 -> 下探 -> 合爪 -> 抬升
    elif ph == "grasp":
        if "target" not in st:
            finish("grasp", False, st, reason="no target")
            j({"error": "没有 target：本会话必须先按 ① detect 重建目标（不要复用旧状态）",
               "next_allowed": next_allowed(st)})
            return
        uv = json.loads(sys.argv[2])
        t = st["target"]
        run = os.path.join(OUT, "flow_grasp")
        os.makedirs(run, exist_ok=True)
        vision = "cloud"
        if "--vision" in sys.argv:
            vision = sys.argv[sys.argv.index("--vision") + 1]
        # 用户要求：侧抓不再走 pipeline 的 move_relative 居中（D2），
        # 直接用 side_grasp.py（全 jpath：pre/居中/descend_with_contact/close/lift）。
        if (st.get("strategy") == "side"):
            import subprocess
            _sp = os.path.join(os.path.dirname(os.path.abspath(__file__)), "side_grasp.py")
            _env = dict(os.environ)
            _env["LITE_GRASP_OUT"] = OUT
            _env["LITE_GRASP_PKG"] = os.environ.get("LITE_GRASP_PKG", "")
            try:
                _t0 = time.time()
                _args = [sys.executable, _sp, "run", "--from-flow"]
                # 把 dsh 给的 uv 透传给 side_grasp.py 的 **uv 模式**（argv[3]）：
                # 该模式不做颜色分割，用腕图单点 + 已知 z_top 求世界点，之后用 FK 复算 lateral。
                # 颜色表只在没有 uv 时才走（见 side_grasp.py 的 legacy 分支）。
                _args += [json.dumps([float(uv[0]), float(uv[1])])]
                if "--exclude" in sys.argv:      # dsh 看图圈出的夹爪本体框（SKILL §2.4）
                    _ei = sys.argv.index("--exclude")
                    if _ei + 1 < len(sys.argv):
                        _args += ["--exclude", sys.argv[_ei + 1]]
                _pr = subprocess.run(_args, capture_output=True,
                                     text=True, timeout=300, env=_env)
                # 优先读 side_grasp 落盘的完整报告，stdout 只作兜底。
                # 旧实现只解析 stdout 的最后一行，而 side_grasp 退出时会 SIGABRT、
                # 报告又被 [:3000] 截断 → 一次物理成功的抓取被判 ok=false。
                _rp = os.path.join(OUT, "flow_side", "last_report.json")
                r = {}
                if os.path.exists(_rp) and os.path.getmtime(_rp) >= _t0 - 1.0:
                    try:
                        with open(_rp, encoding="utf-8") as _fh:
                            r = json.load(_fh)
                    except Exception:  # noqa: BLE001
                        r = {}
                    r["report_from"] = "file"
                if not r:
                    _lines = [ln for ln in (_pr.stdout or "").splitlines() if ln.strip().startswith("{")]
                    r = json.loads(_lines[-1]) if _lines else {}
                    r["report_from"] = "stdout"
                r["runner"] = "side_grasp.py"
                r["runner_returncode"] = _pr.returncode
                # side_grasp 的字段名与流程打印字段对齐，避免 arm/pre/center 全 null。
                r.setdefault("arm", st.get("arm"))
                r.setdefault("pre", r.get("plan"))
                r.setdefault("center", r.get("centered"))
                r.setdefault("descend", r.get("descend_contact"))
                r.setdefault("grasp", r.get("close"))
                r.setdefault("lift", r.get("lifts"))
            except Exception as exc:  # noqa: BLE001
                r = {"ok": False, "reason": f"side_grasp.py 调用失败：{type(exc).__name__}: {exc}"}
        else:
            r = P.grasp(t, img_dir=run, prefer=st.get("strategy") or "auto",
                        arm=st.get("arm") or "auto", vision=vision, uv_hint=uv,
                        home_before=False)
        json.dump(r, open(ws_file("last_grasp.json"), "w"), ensure_ascii=False, default=str)
        ok = bool(r.get("ok"))
        st["grasp_ok"] = ok
        finish("grasp", ok, st, held_mm=r.get("held_mm"), reason=r.get("reason"),
               arm=r.get("arm"), route=r.get("route"))
        j({"ok": ok, "reason": r.get("reason"),
           "arm": r.get("arm"), "pre": r.get("pre"), "center": r.get("center"),
           "descend": r.get("descend"), "grasp": r.get("grasp"),
           "held_mm": r.get("held_mm"), "lift": r.get("lift"),
           "next_allowed": next_allowed(st),
           "da_probes": [{"tag": d.get("tag"), "ok": d.get("ok"),
                          "view": d.get("view")} for d in (r.get("da_probes") or [])]}, 4000)

    # ⑧ 收工：只 park 用过的臂，两条都卸力
    elif ph == "da_sweep":
        # 从当前位姿（pre）按 dz 逐级下降，每个位姿跑一次 DA，输出合成图 + 分离度
        import cv2
        uv = json.loads(sys.argv[2]) if len(sys.argv) > 2 else None
        arm = st.get("arm") or "right"
        steps = json.loads(sys.argv[3]) if len(sys.argv) > 3 else [0.0, -0.02, -0.04, -0.06]
        run = os.path.join(OUT, "flow_dasweep")
        os.makedirs(run, exist_ok=True)
        out = []
        z_top = float(st["target"]["z_top"])
        moved = 0.0
        for i, dz in enumerate(steps):
            if i > 0:
                d = float(dz) - float(steps[i - 1])
                P._jpath_move([0, 0, d], 2.0, f"dasw_{i}", arm=arm)
                moved += d
                time.sleep(1.0)
            tip = P.Kin(arm=arm).fk(np.asarray(P.state()[arm], float))[0]
            r = P._da_probe(f"sw{i}", arm, run, uv=uv)
            r["tip_z"] = round(float(tip[2]), 4)
            r["above_top_mm"] = round((float(tip[2]) - 0.0073 - z_top) * 1000, 1)
            out.append(r)
        if abs(moved) > 1e-6:
            P._jpath_move([0, 0, -moved], 2.5, "dasw_back", arm=arm)
        j({"sweep": out, "z_top": z_top})
    # ⑧ 投放（补进流程：原来 §9 到 ⑦ 就结束，投放只能临时拼脚本，
    #     流程外操作正是事故土壤）
    elif ph == "place":
        arg = sys.argv[2] if len(sys.argv) > 2 else None
        if not arg:
            finish("place", False, st, reason="missing arg")
            j({"error": "用法: place '<container_json>' [ext_y] [rim_z] [--dry]  或 "
                        "place '[x0,y0,x1,y1]' [ext_y] [rim_z] [--dry]（像素框会先量容器）",
               "next_allowed": next_allowed(st)})
            return
        try:
            cont = json.loads(arg)
        except Exception as exc:  # noqa: BLE001
            finish("place", False, st, reason="bad json")
            j({"error": f"参数不是合法 JSON：{exc}", "next_allowed": next_allowed(st)})
            return
        dry = "--dry" in sys.argv
        allow_drop = "--drop" in sys.argv          # 允许 15 cm 直接投放，不要求精确入盒
        if isinstance(cont, list):                      # 像素框 → 先量容器
            m = P.measure_region(cont, drop_offset=0.06)
            if not m.get("ok"):
                if dry:                                 # dry 只回判据，绝不记流程步
                    j({"ok": False, "stage": "measure_region", "dry": True, "detail": m,
                       "next_allowed": next_allowed(st)})
                    return
                finish("place", False, st, stage="measure_region")
                j({"ok": False, "stage": "measure_region", "detail": m,
                   "next_allowed": next_allowed(st)})
                return
            j({"measured": {k: m.get(k) for k in ("center", "extent", "z", "warning")}})
            if m.get("warning"):                        # 框太小 → dry 不记；--drop 允许按框中心投放
                if dry:
                    j({"ok": False, "stage": "measure_region", "dry": True,
                       "reason": m["warning"], "next_allowed": next_allowed(st)})
                    return
                if not allow_drop:
                    finish("place", False, st, reason=m["warning"])
                    j({"ok": False, "stage": "measure_region", "reason": m["warning"],
                       "hint": "重新框整块盒内底（避开盒壁/垫块）再试；或加 --drop 直接从盒口上方投放",
                       "next_allowed": next_allowed(st)})
                    return
                j({"drop": True, "warning": m["warning"],
                   "note": "按框中心从盒口上方约 15 cm 投放，不要求精确入盒"})
            cont = m["container"]
        nums = [a for a in sys.argv[3:] if not a.startswith("--")]
        ext = float(nums[0]) if len(nums) > 0 else 0.04
        rim = float(nums[1]) if len(nums) > 1 else None
        arm = st.get("arm") or "auto"
        r = P.place(cont, arm=arm, dry_run=dry, mode="throw",
                    obj_extent_y=ext, rim_z=rim)
        json.dump(r, open(ws_file("last_place_run.json"), "w"),
                  ensure_ascii=False, default=str)
        if dry:                       # dry 不动臂：只回判据，不记流程步
            j({"ok": r.get("ok"), "reason": r.get("reason"), "arm": arm, "dry": True,
               "plan": r.get("plan"), "held_before": r.get("held_before"),
               "next_allowed": next_allowed(st)}, 3000)
            return
        ok = bool(r.get("ok"))
        finish("place", ok, st, arm=arm, drop_xy=r.get("drop_xy"),
               inside_frac=r.get("inside_frac"))
        j({"ok": ok, "reason": r.get("reason"), "arm": arm, "dry": False,
           "plan": r.get("plan"), "held_before": r.get("held_before"),
           "steps": r.get("steps"), "next_allowed": next_allowed(st)}, 3000)

    # ⑧' 摞到方块上（流程内 place-on-block：接触下探 → 低力松爪 → 抬起）
    elif ph == "place_block":
        if len(sys.argv) < 4:
            j({"error": "用法: place_block '{\"x\":..,\"y\":..}' <下层顶面z> "
                        "[--dry] [--hover 0.05]"})
            return
        arg = sys.argv[2]
        z_base = float(sys.argv[3])
        dry = "--dry" in sys.argv
        hover = 0.05
        if "--hover" in sys.argv:
            hover = float(sys.argv[sys.argv.index("--hover") + 1])
        # 释放间隙可调。传负值（如 --gap -0.008）就是“接触优先”投放：
        # 命令终点压到名义顶面以下，靠接触反馈停手 + 代码自带的 8 mm 回退，
        # 让释放高度不再依赖头相机 z 估计（头相机台面拟合实测抖 ±8 mm）。
        gap = 0.004
        if "--gap" in sys.argv:
            gap = float(sys.argv[sys.argv.index("--gap") + 1])
        g = {}
        try:
            g = json.load(open(ws_file("last_grasp.json")))
        except Exception:  # noqa: BLE001
            pass
        # 用户裁决：顶抓写 grasp_check、侧抓（side_grasp.py）写 descend_check，
        # 两者收敛到 SKILL 的同一条公式 offset = height − (z_top − tip_z)（见 place_offset.py）。
        # 只认本轮实测；缺字段就失败，不做常量顶替。
        pe = place_offset.place_offset(st, g)
        if not pe["ok"]:
            # `--dry` 是只读演习：绝不允许因为 dry 失败就把流程锁到 retreat/down。
            if not dry:
                finish("place_block", False, st, reason="缺少实测 offset")
            j({"ok": False, "reason": pe.get("reason") or "缺少实测 offset",
               "offset_source": pe.get("source"),
               "tip_z": pe.get("tip_z"), "z_top": pe.get("z_top"),
               "height_m": pe.get("height_m"),
               "next_allowed": next_allowed(st)})
            return
        offset = float(pe["offset_m"])
        xy = json.loads(arg)
        hover_only = "--hover-only" in sys.argv
        r = P.place_on_block([float(xy["x"]), float(xy["y"])], z_base, offset,
                             arm=st.get("arm") or "left", dry_run=dry,
                             hover_m=hover, gap_m=gap, hover_only=hover_only)
        ok = bool(r.get("ok"))
        # dry（演习）与 hover-only（只悬停、未投放）都**不写流程状态**
        if not (dry or "--hover-only" in sys.argv):
            finish("place_block", ok, st, reason=r.get("reason"),
                   held_before_mm=r.get("held_before_mm"),
                   held_after_mm=r.get("held_after_mm"),
                   offset_m=r.get("offset_m"), base_xy=xy, z_base=z_base,
                   hover_m=hover, gap_m=gap, lifted_tip=r.get("lifted_tip"),
                   offset_source=pe.get("source"))
        j({k: r.get(k) for k in ("ok", "reason", "held_before_mm", "held_after_mm",
                                 "offset_m", "gap_mm", "base_xy", "z_base", "steps",
                                 "lifted_tip", "release", "clear", "demo", "demo_error",
                                 "demo_tip")}, 4000)
        j({"offset_source": pe.get("source"), "offset_m": round(offset, 4),
           "height_m": pe.get("height_m"), "tip_z": pe.get("tip_z"),
           "z_top": pe.get("z_top")}, 2500)
        j({"next_allowed": next_allowed(st)})

    # §0.4 失败即退：竖直退到 SAFE_TRAVEL_Z 并校验后才回 demo（禁止低位直接 goto）
    elif ph == "retreat":
        arm = st.get("arm") or "right"
        r = P.retreat_safe(arm)
        ok = bool(r.get("ok"))
        after = r.get("after") or []
        finish("retreat", ok, st, arm=arm,
               tip_z=(after[2] if len(after) > 2 else None))
        j(r)
        j({"next_allowed": next_allowed(st)})

    elif ph == "down":
        ua = tuple(P.used_arms())
        d = STK.down(arms=ua) if ua else STK.down()
        finish("down", bool(d.get("ok")), st,
               used_arms=list(ua) if ua else None,
               unloaded_verified=d.get("unloaded_verified"))
        j({"used_arms": ua, "down": d, "next_allowed": next_allowed(st)}, 6000)

    else:
        j({"error": f"未知步骤 {ph}"})
        sys.exit(2)


if __name__ == "__main__":
    main()
