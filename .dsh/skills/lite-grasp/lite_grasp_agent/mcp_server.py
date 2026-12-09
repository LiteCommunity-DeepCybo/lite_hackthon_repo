#!/usr/bin/env python3
"""MCP 工具服务：把"识别 → 规划 → 连续控制 → 夹取"整条链路注册成标准工具。

用法（stdio MCP，任何 MCP 客户端 / dsh 都可调用）：

    ros2-shield python3 -m lite_grasp_agent.mcp_server

工具列表（`tools/list` 自带 JSON Schema）：

| 工具 | 作用 |
|---|---|
| `grasp_stack_up` / `grasp_stack_status` / `grasp_stack_down` | 一整套栈的起/查/停（bringup+运控+相机+运动服务） |
| `grasp_env` | 环境自检：运动服务是否在跑，控制器/桥/夹爪状态 |
| `grasp_service_start` | 拉起（或复用）唯一发布者运动服务，并 enable+授权 |
| `grasp_target` | 头相机识别泡沫 → 世界坐标 / 顶面高度 / 开口轴 |
| `grasp_plan` | 由目标算 pre 位姿 + `ik_query` 可达性预查（不动） |
| `grasp_move_pose` | 绝对位姿移动（50 Hz smoothstep+slerp 流式） |
| `grasp_move_relative` | 世界系相对移动（dx,dy,dz） |
| `grasp_move_joint` | 单目标关节移动（demo / 预摆位） |
| `grasp_measure_wrist` | 腕相机测"目标相对夹爪"的横向/前后偏移（双帧一致） |
| `grasp_center` | 抬起→横移→落下 的闭环居中 |
| `grasp_descend` | 受保护下探（(20 mm/步，残差超限即停） |
| `grasp_gripper` | 开/合夹爪，返回开度并判断是否夹到东西 |
| `grasp_execute` | **一键完整流水线**（识别结果→夹取→抬升验证） |
| `grasp_home` | 回 demo，可选下垂（disable→HOLD→ZERO_TORQUE） |
| `grasp_diagnose_motion` | 抽搐/卸力四阶段定量自检 |
| `grasp_finger_geometry` | 用官方网格核对指尖实际最低点（排查"差几厘米"） |
| `grasp_selftest` | **规则自检**（不动臂）：容器内目标拒绝/投放窗口/抓取深度/直线连续性 |
| `grasp_plan_path` | **A+B 路径规划**（不动）：直线逐点 IK + 关节连续性，输出分段表/差多少 |
| `grasp_exec_path` | **A+B 执行**：规划通过才动，分段执行 + 失败即停 |

所有动作都只经过项目 API：`/lite_move_controller/task_target`（TARGET_JOINTS /
TARGET_POSE）、`/gripper/command`、以及 `/lite_move_controller/{enable,disable,clear_fault}`、
`/lite_bridge/{set_active_source,set_mode}`——不触碰任何电机底层帧。
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import time
import traceback
from pathlib import Path

import importlib


class _Lazy:
    """延迟导入：即使 ROS/pinocchio 没 source，`tools/list` 也能用。"""

    def __init__(self, module):
        self._name = module
        self._mod = None

    def __getattr__(self, item):
        if self._mod is None:
            self._mod = importlib.import_module(self._name, __package__)
        return getattr(self._mod, item)


P = _Lazy(".pipeline")
PERC = _Lazy(".perception")
STK = _Lazy(".stack")
# 这个进程有没有拉起过栈。用来区分"本次会话没动过臂"和
# "进程重启过、不知道动没动"——前者收工可以不 park，后者要保守两条都 park。
_STACK_UP_BY_US = False
TGT = _Lazy(".targets")
VIS = _Lazy(".dsh_vision")

SERVER_NAME = "lite-grasp-agent"
SERVER_VERSION = "1.0.0"
from . import paths as _paths

OUT_ROOT = _paths.out_dir()


# ---------------------------------------------------------------- 运动服务生命周期
PORT = 5599          # 与 motion_service.PORT 保持一致


def service_up(port=None, timeout=0.3):
    port = PORT if port is None else port
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=timeout):
            return True
    except OSError:
        return False


def ensure_service(start_it=True, wait=12.0):
    if service_up():
        return {"running": True, "started": False}
    if not start_it:
        return {"running": False, "started": False,
                "hint": "grasp_service_start 可拉起（cpu_layout 自适应绑 motion 核，不进 ros2-shield）"}
    if os.environ.get("LITE_GRASP_NO_SPAWN"):
        return {"running": False, "started": False, "error": "spawn disabled by env"}
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    log = OUT_ROOT / "motion_service.log"
    logf = open(log, "wb")
    try:
        # 运动服务**不能**进 control 核（bridge/运控）：50 Hz 流会和桥/运控抢核，
        # 引发"活跃源注入超时 → 桥 SAFE_HOLD → 仲裁 IDLE → 双臂泄力"（实测）。
        try:
            from . import cpu_layout
            _motion = os.environ.get("LITE_MOTION_TASKSET") or \
                cpu_layout.detect().get("motion") or "0"
        except Exception:                           # noqa: BLE001
            _motion = os.environ.get("LITE_MOTION_TASKSET") or "0"
        subprocess.Popen(["/usr/bin/taskset", "-c", _motion,
                          sys.executable, "-m", "lite_grasp_agent.motion_service"],
                         stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                         start_new_session=True)
    except FileNotFoundError as exc:
        return {"running": False, "started": False, "error": f"cannot spawn: {exc}"}
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait:
        if service_up():
            return {"running": True, "started": True, "log": str(log)}
        time.sleep(0.2)
    return {"running": False, "started": True, "log": str(log),
            "error": "motion service did not open port in time"}


# ---------------------------------------------------------------- 工具实现
def t_stack_up(args):
    global _STACK_UP_BY_US
    r = STK.up(restart=bool(args.get("restart", False)))
    # 每次拉起栈 = 一个新会话：清空"动过的臂"，否则上一轮用过的臂会被一直记着，
    # 之后哪怕只拍张照片，收工也会把那条臂抬起来再放下（用户指出）。
    try:
        P.reset_used_arms()
        _STACK_UP_BY_US = True
    except Exception:  # noqa: BLE001
        pass
    return r


def t_stack_down(_args):
    """收工。**只 park 本次真正动过的臂**。

    三种情况：
      * 本进程拉起过栈、且全程没发过运动指令 → **完全不 park**（没有理由抬臂；
        臂就在 up 时的位置，本来就低，直接卸力）；
      * 记录里有臂 → 只 park 那几条；
      * 不知道（进程重启过、记录是空的）→ 保守起见两条臂都 park。
    """
    global _STACK_UP_BY_US
    arms = None
    skip_park = False
    try:
        ua = P.used_arms()
        if ua:
            arms = tuple(ua)
        elif _STACK_UP_BY_US:
            skip_park = True
    except Exception:  # noqa: BLE001
        arms = None
    try:
        if skip_park:
            rep = STK.down(park_first=False)
        elif arms:
            rep = STK.down(arms=arms)
        else:
            rep = STK.down()
    finally:
        try:
            P.reset_used_arms()
        except Exception:  # noqa: BLE001
            pass
        _STACK_UP_BY_US = False
    return rep


def t_stack_status(_args):
    return STK.status()


_SELFTEST = {"ran": False, "ok": None, "detail": []}


def run_selftest():
    """跑规则自检（纯函数、不动臂）。四次失败的固化断言。"""
    from . import selftest as ST
    detail, bad = [], 0
    for fn in ST.CHECKS:
        try:
            detail.append({"check": fn.__name__, "ok": True, "detail": fn()})
        except AssertionError as exc:
            bad += 1
            detail.append({"check": fn.__name__, "ok": False, "detail": str(exc)})
    _SELFTEST.update({"ran": True, "ok": bad == 0, "detail": detail})
    return _SELFTEST


def t_selftest(_args):
    return run_selftest()


def t_env(_args):
    up = ensure_service(start_it=False)
    out = {"motion_service": up}
    if up.get("running"):
        out["robot"] = P.state()
    out["out_root"] = str(OUT_ROOT)
    if not _SELFTEST["ran"]:
        run_selftest()
    out["selftest"] = {"ok": _SELFTEST["ok"],
                       "failed": [d["check"] for d in _SELFTEST["detail"] if not d["ok"]]}
    return out


def t_service_start(_args):
    return {"service": ensure_service(True), "robot": P.start()}


def t_target(args):
    """目标检测。**默认 source="dsh"：云端（dsh）给像素框，板端只做几何**。

    source="dsh"：
      * 不带 bbox ⇒ 冻结一帧头相机图并返回 image/shape，等 dsh 看图给框；
      * 带 bbox   ⇒ 复用同一张冻结帧算 3D，返回 target 可直接喂 grasp_plan/execute。
    source="board"：旧的板端点云检测（detect_targets / 颜色阈值），保留兼容。
    """
    source = args.get("source", "dsh")
    if source == "dsh":
        tag = args.get("tag", "dsh")
        d = OUT_ROOT / "dsh_detect"
        d.mkdir(parents=True, exist_ok=True)
        spec = args.get("bbox")
        bbox = [float(v) for v in spec] if spec else None
        poly = args.get("polygon")
        return P.detect_target_dsh(
            img_dir=str(d), tag=tag, bbox=bbox,
            polygon=[[float(a), float(b)] for a, b in poly] if poly else None,
            label=args.get("label"),
            roi=args.get("roi"), min_points=int(args.get("min_points", 60)),
            save_to=str(d / f"{tag}_geom.jpg") if args.get("save", True) else None)

    mode = args.get("mode", "auto")          # auto | color | gray | manual
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    tag = args.get("tag", "target")
    save = OUT_ROOT / f"{tag}.jpg" if args.get("save", True) else None
    roi = list(args.get("roi", [120, 560, 120, 440]))
    if mode == "manual":
        b = args.get("bbox")
        if not b:
            return {"ok": False, "error": "mode=manual 需要 bbox=[x0,y0,x1,y1]"}
        roi = [b[0], b[2], b[1], b[3]]

    cam = PERC.HeadCam()
    try:
        color, depth, K = cam.grab()
    finally:
        cam.close()

    if mode == "gray":                       # 兼容旧的灰色泡沫检测
        res = PERC.detect_foam_head(color, depth, K, roi=tuple(roi),
                                    vmin=args.get("vmin", 30), smax=args.get("smax", 85),
                                    vmax=args.get("vmax", 115),
                                    min_area=args.get("min_area", 400), save_to=save)
        res["mode"] = "gray"
        res["target"] = {k: res[k] for k in ("center_world", "z_top", "opening_axis_xy",
                                             "yaw_opening_rad")}
        return res

    color_spec = args.get("color") if mode == "color" else None
    res = TGT.detect_targets(color, depth, K, roi=tuple(roi),
                             min_height=args.get("min_height", TGT.MIN_HEIGHT_M),
                             cell=args.get("cell", 0.015),
                             min_points=args.get("min_points", 80),
                             color_spec=color_spec,
                             max_footprint=args.get("max_footprint", TGT.MAX_FOOTPRINT_M2),
                             save_to=save)
    res["mode"] = mode
    res["roi"] = roi
    if not res.get("ok"):
        return res
    # **排除容器内部的目标**（事故：盒内衬上的物体被当成盒外散船，
    # 抓不到还退回 top 模式，把旁边真目标扫下桌）。exclude_boxes = [[x0,x1,y0,y1,rim_z],...]
    boxes = args.get("exclude_boxes")
    if boxes:
        kept, dropped = [], []
        for c in res["candidates"]:
            hit = P.in_any_container(c, boxes)
            if hit:
                c["inside_container"] = True
                dropped.append({"center_world": c.get("center_world"),
                                "z_top": c.get("z_top"), "hit_container": hit})
            else:
                kept.append(c)
        res["excluded_inside_container"] = dropped
        res["candidates"] = kept
        if not kept:
            res["ok"] = False
            res["reason"] = ("所有候选都落在 exclude_boxes 容器内，已全部排除；"
                             "请换 ROI，或先把容器里的东西取出来再抓")
            return res
    # 可选：把"这是什么"外包给 dsh/多模态 API（失败自动回退几何）
    if args.get("semantic"):
        res["semantic"] = VIS.label_candidates(color, res["candidates"],
                                              timeout=args.get("vision_timeout"))
    pick = TGT.pick_candidate(res["candidates"], args.get("pick", "largest"),
                              hint_xy=args.get("hint_xy"),
                              shape_hint=args.get("shape"),
                              label_hint=args.get("class"))
    chosen = pick.get("chosen")
    res["pick"] = {"strategy": pick.get("strategy"), "index": res["candidates"].index(chosen)}
    res["target"] = chosen
    res["graspable"] = TGT.check_graspable(chosen,
                                           opening_mm=args.get("opening_mm", 83.0))
    # 便捷字段：调用方可以直接把 res 当 target 传给 grasp_plan / grasp_execute
    for k in ("center_world", "z_top", "opening_axis_xy", "yaw_opening_rad",
              "height_m", "extent_short_m", "extent_long_m", "footprint_m2", "z_table"):
        res[k] = chosen[k]
    return res


def t_classify(args):
    """只做识别 + 语义标注（不动机械臂）：用于"这是什么/桌上有哪些物体"。"""
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    tag = args.get("tag", "classify")
    cam = PERC.HeadCam()
    try:
        color, depth, K = cam.grab()
    finally:
        cam.close()
    roi = list(args.get("roi", [120, 560, 120, 440]))
    res = TGT.detect_targets(color, depth, K, roi=tuple(roi),
                             min_height=args.get("min_height", TGT.MIN_HEIGHT_M),
                             color_spec=(args.get("color") if args.get("mode") == "color" else None),
                             save_to=OUT_ROOT / f"{tag}.jpg")
    if not res.get("ok"):
        return res
    sem = VIS.label_candidates(color, res["candidates"],
                               timeout=args.get("vision_timeout"))
    res["semantic"] = sem
    # 语义标注是可选的"锦上添花"，不作为任何默认路径的判据：
    # config/vision.env 里的模型是纯文本模型（看不了图）时，结果会是 unknown，
    # 这时候明确告诉调用方"请自己看图给框"，而不是让人误以为识别成功。
    _labels = {c.get("class_label") for c in (sem.get("candidates") or [])} if sem else set()
    if not _labels or _labels <= {None, "unknown"}:
        res["semantic_hint"] = (
            "语义标签不可用：config/vision.env 里配的模型看不了图。"
            "请 dsh 自己看图，再用 grasp_target(source='dsh', bbox=[...]) 给框。")
    for c in res["candidates"]:
        c["graspable"] = TGT.check_graspable(c, opening_mm=args.get("opening_mm", 83.0))
    res["summary"] = [{"index": i, "label": c.get("class_label"),
                       "shape": c.get("shape"), "height_mm": round(c["height_m"] * 1000, 1),
                       "short_mm": round(c["extent_short_m"] * 1000, 1),
                       "graspable": c["graspable"]["ok"]}
                      for i, c in enumerate(res["candidates"])]
    return res


def t_plan(args):
    target = args.get("target")
    if not target:
        return {"ok": False, "error": "需要 target（先调 grasp_target）"}
    # B4：`tilt_deg` 默认必须是 None，否则永远只扫 50° 这一个候选，
    # `plan()` 内部的 40/50/60/70 枚举形同虚设（实测：本可 0.0173 的姿态被 0.0329 顶掉）。
    # B3：`arm` 之前没传，`plan()` 内部恒用 right，`grasp_plan` 的 arm 参数是摆设。
    out = P.plan(target, tilt_deg=args.get("tilt_deg"),
                 pre_dz=args.get("pre_dz", P.PRE_DZ),
                 y_bias=args.get("y_bias", 0.0),
                 pre_x_bias=args.get("pre_x_bias", 0.0),
                 arm=args.get("arm"))
    try:
        out["arm_choice"] = P.choose_arm(target, prefer=args.get("arm"))
        out["side_plan"] = P._side_grasp_solutions(target, out["arm_choice"]["arm"])[:1] \
            if out["arm_choice"].get("arm") else []
        if out["side_plan"]:
            sp = out["side_plan"][0]
            out["side_plan"] = {k: sp[k] for k in ("arm", "tilt_deg", "sign", "margin",
                                                   "grasp_tip_z")}
    except Exception as exc:  # noqa: BLE001
        out["arm_choice"] = {"error": f"{type(exc).__name__}: {exc}"}
    return out


def t_move_pose(args):
    ensure_service()
    return P.call({"cmd": "pose", "p": args["p"], "quat": args["quat"],
                   "dur": args.get("dur", 4.0), "label": args.get("label", "tool"),
                   "arm": args.get("arm", "right")})


def t_move_relative(args):
    ensure_service()
    return P.move_relative([args.get("dx", 0.0), args.get("dy", 0.0), args.get("dz", 0.0)],
                           dur=args.get("dur", 2.5), label=args.get("label", "rel"),
                           arm=args.get("arm", "right"))


def t_move_joint(args):
    ensure_service()
    return P.call({"cmd": "goto", "arm": args.get("arm", "right"), "q": args["q"],
                   "tol": args.get("tol", 0.035), "timeout": args.get("timeout", 70.0)})


def t_measure_wrist(args):
    """量目标相对夹爪的横向偏移。**默认通用**：由 dsh 给 uv；旧灰泡沫检测器需显式选。"""
    uv = args.get("uv")
    if uv:
        return P.measure2_cloud(str(OUT_ROOT), args.get("tag", "wrist"),
                                z_plane=args["z_plane"], arm=args.get("arm", "right"),
                                pre_answer={"uv": [float(uv[0]), float(uv[1])]})
    if args.get("detector") == "gray_foam":
        return P.measure2(str(OUT_ROOT), args.get("tag", "wrist"),
                          z_plane=args["z_plane"],
                          roi=tuple(args.get("roi", [60, 600, 160, 470])))
    return {"ok": False,
            "error": "需要 uv=[u,v]（dsh 看腕图给出的目标中心像素）。旧的灰色泡沫检测器已"
                     "降级为遗留路径，只在显式 detector='gray_foam' 时使用。"}


def t_center(args):
    """横向居中。**默认通用**：由 dsh 看图给出 uv；旧的灰泡沫检测器需显式选。"""
    uv = args.get("uv")
    if uv:
        return P.center_lateral_cloud(args["z_plane"], str(OUT_ROOT),
                                      tol_mm=args.get("tol_mm", 8.0),
                                      iters=args.get("iters", 3),
                                      arm=args.get("arm", "right"),
                                      pre_answer={"uv": [float(uv[0]), float(uv[1])]})
    if args.get("detector") == "gray_foam":
        return P.center_lateral(args["z_plane"], str(OUT_ROOT),
                                tol_mm=args.get("tol_mm", 8.0),
                                iters=args.get("iters", 3))
    return {"ok": False,
            "error": "需要 uv=[u,v]（dsh 看腕图给出的目标中心像素）。旧的灰色泡沫检测器已"
                     "降级为遗留路径，只在显式 detector='gray_foam' 时使用。"}


def t_descend(args):
    return P.descend(args["z_plane"], str(OUT_ROOT),
                     step=args.get("step", 0.02), max_steps=args.get("max_steps", 8),
                     lat_tol_mm=args.get("lat_tol_mm", P.LAT_TOL_MM))


def t_gripper(args):
    ensure_service()
    if args.get("open", False):
        return P.open_gripper(args.get("u", 0.88))
    return P.close_gripper(step=args.get("step", 0.02),
                           force_thr=args.get("force_thr", args.get("max_effort")))


def t_execute(args):
    target = args.get("target")
    if not target:
        return {"ok": False, "error": "需要 target（先调 grasp_target）"}
    ensure_service()
    return P.grasp(target, img_dir=str(OUT_ROOT / f"run_{int(time.time())}"),
                   tilt_deg=args.get("tilt_deg"),   # B4: None 才让 plan 自己扫
                   pre_dz=args.get("pre_dz", P.PRE_DZ),
                   y_bias=args.get("y_bias", 0.0),
                   dry_run=args.get("dry_run", False),
                   lat_tol_mm=args.get("lat_tol_mm", P.LAT_TOL_MM),
                   arm=args.get("arm", "auto"),
                   min_margin=args.get("min_margin", 0.02),
                   max_pos_err=args.get("max_pos_err", 0.008),
                   containers=args.get("containers"),
                   vision=args.get("vision", "none"),
                   uv_hint=args.get("uv"),
                   prefer=args.get("prefer", "auto"),
                   stop_at_pre=bool(args.get("stop_at_pre", False)),
                   home_before=bool(args.get("home_before", True)))


def t_servo_look(args):
    """图像闭环第①步：回 demo 拍腕图，交给 dsh 指出目标像素。"""
    ensure_service()
    d = OUT_ROOT / f"servo_{int(time.time())}"
    d.mkdir(parents=True, exist_ok=True)
    return P.servo_look(arm=args.get("arm", "left"), img_dir=str(d),
                        tag=args.get("tag", "servo"),
                        to_demo=args.get("to_demo", True))


def t_triangulate(args):
    """双视角三角定位（机械臂造基线，不依赖外参平移）。"""
    uv = args.get("uv")
    if not uv:
        return {"ok": False, "error": "需要 uv=[u,v]（dsh 看腕图给出的目标中心像素）"}
    ensure_service()
    d = OUT_ROOT / f"tri_{int(time.time())}"
    d.mkdir(parents=True, exist_ok=True)
    return P.triangulate_target([float(uv[0]), float(uv[1])], arm=args.get("arm", "left"),
                                baseline_mm=float(args.get("baseline_mm", 60.0)),
                                img_dir=str(d), tag=args.get("tag", "tri"))


def t_probe_z(args):
    """移到 (x,y) 上方 + 接触下探量顶面高度（三自由度分工里的高度环）。"""
    ensure_service()
    return P.probe_z(float(args["x"]), float(args["y"]), arm=args.get("arm", "left"),
                     z_start=float(args.get("z_start", 0.62)),
                     step_mm=float(args.get("step_mm", 5.0)),
                     max_steps=int(args.get("max_steps", 14)))


def t_contact(args):
    """接触下探：走到碰到东西为止，给出目标顶面高度（高度兜底，不依赖标定）。"""
    ensure_service()
    return P.descend_until_contact(arm=args.get("arm", "left"),
                                   step_mm=float(args.get("step_mm", 6.0)),
                                   max_steps=int(args.get("max_steps", 12)))


def t_servo_dino(args):
    """DINO 图像伺服（板端 BPU 跟踪，不依赖标定/模板匹配）。"""
    aim = args.get("aim_px")
    if not aim:
        return {"ok": False, "error": "需要 aim_px=[u,v]（先调 grasp_servo_look 取夹爪中轴像素）"}
    ensure_service()
    tuv = args.get("target_uv")
    return P.servo_dino(arm=args.get("arm", "left"), aim_px=[float(aim[0]), float(aim[1])],
                        target_uv=([float(tuv[0]), float(tuv[1])] if tuv else None),
                        iters=int(args.get("iters", 4)),
                        probe_mm=float(args.get("probe_mm", 0.03)),
                        damping=float(args.get("damping", 0.6)),
                        tol_px=float(args.get("tol_px", 15.0)))


def t_servo_move(args):
    """图像闭环第②步：自校准把目标像素推到夹爪中轴上（不依赖任何标定）。"""
    uv = args.get("uv")
    if not uv:
        return {"ok": False, "error": "需要 uv=[u,v]（dsh 看腕图给出的目标中心像素）"}
    ensure_service()
    d = OUT_ROOT / "servo_loop"
    d.mkdir(parents=True, exist_ok=True)
    return P.servo_move([float(uv[0]), float(uv[1])], arm=args.get("arm", "left"),
                        img_dir=str(d), tag=args.get("tag", "servo"),
                        probe_mm=float(args.get("probe_mm", 0.02)),
                        max_mm=float(args.get("max_mm", 0.12)))


def t_wrist_refine(args):
    """两步：腕相机远位观测 → 修正目标 xy。不带 uv 时只回 demo 并冻结腕图。"""
    target = args.get("target")
    if not target:
        return {"ok": False, "error": "需要 target（先调 grasp_target）"}
    ensure_service()
    d = OUT_ROOT / "wrist_refine"
    d.mkdir(parents=True, exist_ok=True)
    uv = args.get("uv")
    return P.refine_target_wrist(
        target, arm=args.get("arm", "auto"), img_dir=str(d),
        tag=args.get("tag", "wref"),
        uv=[float(v) for v in uv] if uv else None,
        z_plane=args.get("z_plane"), max_shift=float(args.get("max_shift", 0.03)))


def t_look_wrist(args):
    """两步抓取的第①步：移到目标正上方并冻结腕图，交给 dsh 看。"""
    target = args.get("target")
    if not target:
        return {"ok": False, "error": "需要 target（先调 grasp_target）"}
    ensure_service()
    d = OUT_ROOT / f"look_{int(time.time())}"
    d.mkdir(parents=True, exist_ok=True)
    return P.look_wrist(target, arm=args.get("arm", "auto"),
                        img_dir=str(d), tag=args.get("tag", "wrist"),
                        tilt_deg=args.get("tilt_deg"))


def t_measure_region(args):
    b = args.get("bbox")
    if not b:
        return {"ok": False, "error": "需要 bbox=[x0,y0,x1,y1]（像素，1280x720 口径）"}
    return P.measure_region(b, drop_offset=float(args.get("drop_offset", 0.10)))


def t_reach(args):
    """容器可达性探测（网格 IK，不动臂）。"""
    c = args.get("container")
    if not c:
        return {"ok": False, "error": "需要 container：{center:[x,y],extent:[sx,sy],z:0.58} 或 {bbox_xy:[x0,x1,y0,y1],z:...}"}
    arm = args.get("arm", "auto")
    arms = [arm] if arm in ("left", "right") else ["left", "right"]
    out = {"arm": arm}
    for a in arms:
        out[a] = P.probe_reachable(c, a, z=args.get("z"), n=int(args.get("n", 3)))
    feas = {a: out[a]["best"]["margin"] for a in arms if out[a].get("best")}
    out["ok"] = bool(feas)
    out["best_arm"] = max(feas, key=feas.get) if feas else None
    if not feas:
        out["suggest"] = out[arms[0]].get("suggest")
    return out


def t_place(args):
    """把当前夹着的东西放进容器（可达落点 + 高位路径）。"""
    c = args.get("container")
    if not c:
        return {"ok": False, "error": "需要 container"}
    ensure_service()
    return P.place(c, arm=args.get("arm", "auto"),
                   dry_run=args.get("dry_run", False),
                   mode=args.get("mode", "throw"),
                   obj_extent_y=float(args.get("obj_extent_y", 0.08)),
                   rim_z=args.get("rim_z"))


def t_home(args):
    """回 demo。**默认不卸力**（hang=False）。

    B5：原来默认 `hang=True`，会 disable→HOLD→ZERO_TORQUE，而 watchdog
    随即把模式自愈回 TRACKING —— 结果是"臂在下垂姿态重新带力矩"，demo 位姿丢了，
    后续 `home` 还会因为运控掉回 DWELL 而看起来"没动"。要卸力请显式 `hang=true`，
    但**收工一律用 `grasp_stack_down`**，不要用这个。
    """
    ensure_service()
    return P.home(hang=bool(args.get("hang", False)))


def t_diagnose(args):
    ensure_service()
    return P.diagnose_motion(str(OUT_ROOT / "diag") if args.get("save", True) else None)


def t_finger(args):
    st = P.state()
    return PERC.finger_mesh_world(st["right"], PERC.Kin())


# ---------------------------------------------------------------- 注册表

# ---------------------------------------------------------------- A+B 路径规划
def _path_args(args):
    """把 MCP 参数整理成 planner 需要的形式。"""
    pick_xy = args.get("pick_xy")
    place_xy = args.get("place_xy")
    if not pick_xy or not place_xy:
        raise ValueError("需要 pick_xy / place_xy")
    z_top = float(args["z_pick_top"])
    height = float(args.get("height_m", 0.04))
    table_z = float(args.get("table_z", 0.4425))
    arm = args.get("arm", "auto")
    target = {"center_world": [float(pick_xy[0]), float(pick_xy[1]), z_top],
              "z_top": z_top, "height_m": height, "z_table": table_z}
    return arm, target, [float(pick_xy[0]), float(pick_xy[1])], \
        [float(place_xy[0]), float(place_xy[1])], z_top, height, table_z


def _path_rot(args, arm, target):
    """选路径姿态：显式给了 tilt/sign 就用它，否则用该臂最可行的侧抓解。"""
    from .pipeline import _side_grasp_solutions, choose_arm, make_orientation
    sel = None
    if arm not in ("left", "right"):
        sel = choose_arm(target)
        arm = sel.get("arm") or "right"
    if args.get("tilt_deg") is not None and args.get("sign") is not None:
        R, _, _ = make_orientation([1.0, 0.0], float(args["tilt_deg"]), int(args["sign"]))
        return arm, R, {"tilt": float(args["tilt_deg"]), "sign": int(args["sign"]),
                        "source": "explicit"}, sel
    sols = _side_grasp_solutions(target, arm)
    if not sols:
        return arm, None, None, sel
    s = sols[0]
    return arm, s["R"], {"tilt": s["tilt_deg"], "sign": s["sign"],
                         "margin": s["margin"], "source": "side_solutions"}, sel


def _plan_path(args):
    from . import planner as PL
    arm, target, pick_xy, place_xy, z_top, height, table_z = _path_args(args)
    arm, R, rot, sel = _path_rot(args, arm, target)
    if R is None:
        return None, {"ok": False, "arm": arm, "auto_arm": sel,
                      "reason": f"{arm} 臂没有可行的侧抓姿态（换臂或换 tilt/sign）"}
    plan = PL.plan_pick_place(arm, R, pick_xy, z_top, place_xy,
                              float(args["z_place_floor"]), table_z=table_z,
                              height_m=height, box_rim=args.get("box_rim"),
                              pre_dz=float(args.get("pre_dz", 0.09)),
                              lift_dz=float(args.get("lift_dz", 0.05)),
                              z_drop=args.get("z_drop"),
                              drop_only=bool(args.get("drop_only", False)))
    plan["rot"] = rot
    plan["auto_arm"] = sel
    return plan, None


def t_plan_path(args):
    """A+B：只规划不动臂，返回分段表（哪段不可达、差多少）。"""
    t0 = time.time()
    plan, err = _plan_path(args)
    if err:
        return err
    out = {"ok": plan["ok"], "arm": plan["arm"], "rot": plan.get("rot"),
           "plan": plan.get("plan"), "segments": plan.get("segments"),
           "notes": plan.get("notes"), "failed_segment": plan.get("failed_segment"),
           "short_mm": plan.get("short_mm"), "reason": plan.get("reason"),
           "auto_arm": plan.get("auto_arm"), "elapsed_s": round(time.time() - t0, 2)}
    if not plan["ok"] and args.get("auto_drop", False):
        from . import planner as PL
        d = PL.plan_place_drop(plan["arm"], args["place_xy"],
                               float(args["z_place_floor"]),
                               container_y=args.get("container_y"),
                               obj_extent_y=args.get("obj_extent_y"),
                               min_overlap=float(args.get("min_overlap", 0.10)))
        out["drop_fallback"] = {k: d.get(k) for k in
                                ("ok", "release_z", "drop_mm", "y_retreat_mm",
                                 "place_xy_used", "reached_container_bottom",
                                 "orientation", "release_window", "overlap_frac")}
    return out


def t_exec_path(args):
    """A+B：先规划再执行（规划不通过就一步不动）。"""
    from . import planner as PL
    plan, err = _plan_path(args)
    if err:
        return err
    if not plan.get("ok"):
        return {"ok": False, "stage": "plan", "arm": plan["arm"],
                "segments": plan.get("segments"), "failed_segment": plan.get("failed_segment"),
                "short_mm": plan.get("short_mm"), "reason": plan.get("reason")}
    rep = PL.run_pick_place(plan, plan["arm"])
    return {"ok": rep.get("ok"), "stage": "exec", "arm": plan["arm"],
            "steps": rep.get("steps"), "close": rep.get("close"),
            "held_mm": rep.get("held_mm"), "release": rep.get("release"),
            "failed_segment": rep.get("failed_segment"), "reason": rep.get("reason")}


TOOLS = [
    {"name": "grasp_stack_up",
     "description": "起整套栈（bringup + 运控 + 头相机 + 运动服务，全在 ros2-shield），约 60 s，含就绪检查",
     "inputSchema": {"type": "object", "properties": {
         "restart": {"type": "boolean", "description": "true=先不管是否在跑都重新拉起"}}},
     "handler": t_stack_up},
    {"name": "grasp_stack_status",
     "description": "栈状态：运动服务端口、16 关节是否新鲜、头相机话题是否在",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_stack_status},
    {"name": "grasp_stack_down",
     "description": "收工（每次对话结束都该调用，无论任务成败）：demo → 放下双臂 → 停运控/运动服务 "
                    "→ 对桥发 disable + ZERO_TORQUE 并校验 mode_name=ZERO_TORQUE → 断 bringup/相机。"
                    "返回 unloaded_verified=true 才表示真的卸力了。",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_stack_down},
    {"name": "grasp_env", "description": "环境自检：运动服务/控制器/桥/夹爪状态",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_env},
    {"name": "grasp_service_start",
     "description": "拉起唯一发布者运动服务（cpu_layout 自适应绑 motion 核，不进 control 核），并 enable+授权 TRACKING",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_service_start},
    {"name": "grasp_target",
     "description": "目标检测。**默认 source=dsh：云端给像素框，板端只做几何**。"
                    "source=dsh 且不带 bbox 时：冻结一帧头相机图并返回 image/shape，"
                    "等 dsh 看图给出 bbox；带 bbox 时：复用同一张冻结帧算 3D 并返回 target。"
                    "source=board 为旧的板端点云检测（拟合桌面→取离面簇→候选列表）。",
     "inputSchema": {"type": "object", "properties": {
         "source": {"type": "string", "enum": ["dsh", "board"],
                    "description": "dsh=云端给像素框、板端只做几何（默认）；board=旧的板端点云检测"},
         "bbox": {"type": "array", "items": {"type": "number"},
                  "description": "source=dsh 时 dsh 给的像素框 [x0,y0,x1,y1]（按冻结帧分辨率）"},
         "polygon": {"type": "array", "description": "可选：dsh 给的多边形，几何更紧"},
         "label": {"type": "string", "description": "dsh 给的语义标签，仅记录"},
         "exclude_boxes": {"type": "array",
                           "description": "容器 footprint 列表 [[x0,x1,y0,y1,rim_z],...]（米）；"
                                          "落在其中的候选会被排除（防误抓盒内物件）",
                           "items": {"type": "array", "items": {"type": "number"}}},
         "mode": {"type": "string", "enum": ["auto", "color", "gray", "manual"],
                  "description": "auto=任意物体（默认，通用）；color=按颜色筛；manual=用 bbox；"
                  "gray=遗留的灰泡沫检测器（仅回归测试）"},
         "color": {"type": "string",
                   "description": "颜色预设 red/orange/yellow/green/cyan/blue/purple/black/gray/white，或 [[h0,s0,v0,h1,s1,v1],...]"},
         "pick": {"type": "string", "enum": ["largest", "nearest", "highest", "first"],
                  "description": "多目标时怎么挑；nearest 需要 hint_xy"},
         "semantic": {"type": "boolean",
                      "description": "true=调 dsh/多模态 API 给候选打语义标签（失败自动回退几何）"},
         "class": {"type": "string",
                   "description": "按语义类别筛，如 cola_bottle / foam_block；也可用口语 bottle/瓶/泡沫"},
         "shape": {"type": "string",
                   "description": "按形状筛：block/slab/plate/cylinder/tall_cylinder"},
         "vision_timeout": {"type": "number"},
         "hint_xy": {"type": "array", "items": {"type": "number"},
                     "description": "[x,y] 世界坐标提示（nearest 用）"},
         "bbox": {"type": "array", "items": {"type": "integer"},
                  "description": "mode=manual 时的像素框 [x0,y0,x1,y1]"},
         "roi": {"type": "array", "items": {"type": "integer"},
                 "description": "[x0,x1,y0,y1] 像素 ROI，默认 [120,560,120,440]（覆盖整幅可达区；旧的 [300,490,280,470] 会漏掉左半幅）"},
         "min_height": {"type": "number", "description": "高出桌面多少算物体（默认 0.008 m）"},
         "cell": {"type": "number", "description": "聚类网格边长（默认 0.015 m）"},
         "min_points": {"type": "integer"}, "max_footprint": {"type": "number"},
         "opening_mm": {"type": "number", "description": "夹爪最大开度，用于可抓性判断（默认 83）"},
         "vmin": {"type": "integer"}, "smax": {"type": "integer"}, "vmax": {"type": "integer"},
         "min_area": {"type": "integer"}, "tag": {"type": "string"},
         "save": {"type": "boolean"}}},
     "handler": t_target},
    {"name": "grasp_classify",
     "description": "只识别不动：桌面物体清单 + 可选的语义标签（调 dsh/多模态 API；失败回退几何）"
                    "+ 每个物体的可抓性",
     "inputSchema": {"type": "object", "properties": {
         "mode": {"type": "string", "enum": ["auto", "color"]},
         "color": {"type": "string"}, "roi": {"type": "array", "items": {"type": "integer"}},
         "min_height": {"type": "number"}, "opening_mm": {"type": "number"},
         "vision_timeout": {"type": "number", "description": "调用视觉 API 的超时秒数（默认 8）"},
         "tag": {"type": "string"}}},
     "handler": t_classify},
    {"name": "grasp_plan",
     "description": "由目标算 pre/grasp（按物体高度定 pre 高度与抓取深度）+ ik_query 预查 + 可抓性判断（不动机器人）",
     "inputSchema": {"type": "object", "properties": {
         "target": {"type": "object"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"],
                 "description": "auto=按目标位置和 IK 可行性自动选臂（默认）；也可强制 left/right"},
         "tilt_deg": {"type": "number"},
         "pre_dz": {"type": "number"}, "y_bias": {"type": "number"},
         "pre_x_bias": {"type": "number"}},
         "required": ["target"]},
     "handler": t_plan},
    {"name": "grasp_move_pose",
     "description": "绝对位姿移动（50 Hz smoothstep+slerp 流式，单目标一段）",
     "inputSchema": {"type": "object", "properties": {
         "p": {"type": "array", "items": {"type": "number"}},
         "quat": {"type": "array", "items": {"type": "number"}},
         "dur": {"type": "number"}, "label": {"type": "string"},
         "arm": {"type": "string", "enum": ["left", "right"],
                 "description": "哪条臂走这条位姿流（默认 right）；另一条臂保持关节锚定"}},
         "required": ["p", "quat"]},
     "handler": t_move_pose},
    {"name": "grasp_move_relative",
     "description": "世界系相对移动 dx,dy,dz（米）",
     "inputSchema": {"type": "object", "properties": {
         "dx": {"type": "number"}, "dy": {"type": "number"}, "dz": {"type": "number"},
         "dur": {"type": "number"},
         "arm": {"type": "string", "enum": ["left", "right"]}}},
     "handler": t_move_relative},
    {"name": "grasp_move_joint",
     "description": "单目标关节移动（7 关节，用于 demo/预摆位）",
     "inputSchema": {"type": "object", "properties": {
         "q": {"type": "array", "items": {"type": "number"}},
         "arm": {"type": "string"}, "tol": {"type": "number"}},
         "required": ["q"]},
     "handler": t_move_joint},
    {"name": "grasp_measure_wrist",
     "description": "腕相机测目标相对夹爪的横向偏移（双帧一致判据）。"
                    "**通用用法：传 uv=[u,v]**；不传会报错，旧灰色泡沫检测器需显式 "
                    "detector='gray_foam'（遗留）",
     "inputSchema": {"type": "object", "properties": {
         "z_plane": {"type": "number", "description": "目标顶面世界 z（来自 grasp_target）"},
         "tag": {"type": "string"}, "roi": {"type": "array", "items": {"type": "integer"}},
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "dsh 看腕图给出的目标中心像素 [u,v]（通用用法）"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "detector": {"type": "string", "enum": ["gray_foam"],
                      "description": "仅回归测试：显式选遗留的灰泡沫检测器"}},
         "required": ["z_plane"]},
     "handler": t_measure_wrist},
    {"name": "grasp_center",
     "description": "闭环居中：抬起 3 cm → 横移 → 落下，反复到 |lateral| < 8 mm。"
                    "**通用用法：传 uv=[u,v]（dsh 看腕图给出的目标中心像素）**；"
                    "不传 uv 会报错，旧的灰色泡沫检测器需显式 detector='gray_foam'（遗留）",
     "inputSchema": {"type": "object", "properties": {
         "z_plane": {"type": "number"}, "tol_mm": {"type": "number"},
         "iters": {"type": "integer"},
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "dsh 看腕图给出的目标中心像素 [u,v]（通用用法）"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "detector": {"type": "string", "enum": ["gray_foam"],
                      "description": "仅回归测试：显式选遗留的灰泡沫检测器"}},
         "required": ["z_plane"]},
     "handler": t_center},
    {"name": "grasp_descend",
     "description": "受保护竖直下探：20 mm/步，位姿残差 >15 mm 即到可达极限",
     "inputSchema": {"type": "object", "properties": {
         "z_plane": {"type": "number"}, "step": {"type": "number"},
         "max_steps": {"type": "integer"}, "lat_tol_mm": {"type": "number"}},
         "required": ["z_plane"]},
     "handler": t_descend},
    {"name": "grasp_gripper",
     "description": "开/合夹爪；返回开度，并根据开度判断是否夹到物体（空夹≈0.1 mm）",
     "inputSchema": {"type": "object", "properties": {
         "open": {"type": "boolean"}, "u": {"type": "number"},
         "step": {"type": "number"}, "max_effort": {"type": "number"}}},
     "handler": t_gripper},
    {"name": "grasp_servo_look",
     "description": "图像闭环第①步（**不依赖任何标定**）：回 demo 拍一帧腕图，返回 image + "
                    "夹爪中轴像素（自动检粉色两指）+ 当前 tip。之后由 dsh 看图给出**目标中心像素** "
                    "uv=[u,v]，再调 grasp_servo_move。目标可以是任何东西，不做类型判断。",
     "inputSchema": {"type": "object", "properties": {
         "arm": {"type": "string", "enum": ["left", "right"]},
         "tag": {"type": "string"},
         "to_demo": {"type": "boolean"}},
         "required": []},
     "handler": t_servo_look},
    {"name": "grasp_triangulate",
     "description": "**双视角三角定位**（不依赖外参平移）：回 demo 拍一张、横移 baseline 再拍一张，"
                    "模板匹配自动对应目标，两条射线求交点 → 目标 3D 世界坐标 + 深度。"
                    "基线 60mm / Z≈250mm 时 1 px 视差 ≈ 2 mm 深度。",
     "inputSchema": {"type": "object", "properties": {
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "dsh 看腕图给的目标中心像素 [u,v]（A 视角）"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "baseline_mm": {"type": "number", "description": "基线长度，默认 60 mm"},
         "tag": {"type": "string"}},
         "required": ["uv"]},
     "handler": t_triangulate},
    {"name": "grasp_contact",
     "description": "**接触下探**（高度兜底，完全不依赖标定）：每步 6 mm 往下走，碰到东西"
                    "（位姿残差跳起）就退 3 mm 并返回当前 z 作为目标顶面高度。",
     "inputSchema": {"type": "object", "properties": {
         "arm": {"type": "string", "enum": ["left", "right"]},
         "step_mm": {"type": "number"}, "max_steps": {"type": "integer"}},
         "required": []},
     "handler": t_contact},
    {"name": "grasp_probe_z",
     "description": "**高度环**（不依赖任何标定）：把臂移到 (x,y) 上方，然后每步 5mm 往下走，"
                    "碰到东西（位姿残差跳起）就退 3mm 并返回顶面高度。x 一般用 DINO 闭环后的 "
                    "tip.x，y 用 grasp_triangulate 的 world[1]。",
     "inputSchema": {"type": "object", "properties": {
         "x": {"type": "number"}, "y": {"type": "number"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "z_start": {"type": "number", "description": "起始高度，默认 0.62"},
         "step_mm": {"type": "number"}, "max_steps": {"type": "integer"}},
         "required": ["x", "y"]},
     "handler": t_probe_z},
    {"name": "grasp_servo_dino",
     "description": "**DINO 图像伺服**（板端 BPU DINOv3 跟踪，不依赖标定、不依赖模板匹配）："
                    "把目标像素推到夹爪中轴。比 grasp_servo_move 鲁棒（语义特征不会漂到背景），"
                    "精度约 8~16 px。⚠️ 它会独占腕相机，所以 aim_px 必须提前用 "
                    "grasp_servo_look 取好。",
     "inputSchema": {"type": "object", "properties": {
         "aim_px": {"type": "array", "items": {"type": "number"},
                    "description": "夹爪中轴像素 [u,v]（grasp_servo_look 返回的 u_aim/v_aim）"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "target_uv": {"type": "array", "items": {"type": "number"},
                       "description": "目标中心像素 [u,v]（腕图）；给了就自动把 DINO 的 query "
                                      "重锁到这个格，不依赖 yaml 里写死的 query"},
         "iters": {"type": "integer", "description": "迭代上限，默认 4"},
         "probe_mm": {"type": "number", "description": "探测位移，默认 0.03 m"},
         "damping": {"type": "number", "description": "步长阻尼，默认 0.6"},
         "tol_px": {"type": "number", "description": "收敛判据，默认 15 px"}},
         "required": ["aim_px"]},
     "handler": t_servo_dino},
    {"name": "grasp_servo_move",
     "description": "图像闭环第②步（**不依赖任何标定**）：现场测雅可比（沿世界 x/y 各走 "
                    "probe_mm，看夹爪像素怎么动），再把目标像素推到夹爪中轴上。返回新 image、"
                    "残差像素、converged、以及当前 tip（其 xy 可直接作为抓取目标）。",
     "inputSchema": {"type": "object", "properties": {
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "dsh 给的目标中心像素 [u,v]"},
         "arm": {"type": "string", "enum": ["left", "right"]},
         "tag": {"type": "string"},
         "probe_mm": {"type": "number", "description": "探测位移，默认 0.02 m"},
         "max_mm": {"type": "number", "description": "单次最大移动，默认 0.12 m"}},
         "required": ["uv"]},
     "handler": t_servo_move},
    {"name": "grasp_wrist_refine",
     "description": "两步：**腕相机远位观测**修正目标 xy（推荐路线）。"
                    "不带 uv ⇒ 回 demo 冻结一帧腕图返回给 dsh 看；带 uv ⇒ 板端求 pixel→world，"
                    "返回 center_world 已被修正的 target，可直接喂 grasp_execute。"
                    "腕相机在 demo 位能看全工作区，贴到目标正上方反而看不见，所以修正在远位做。"
                    "腕-头两个来源的 xy 差 > max_shift 会拒绝采用。",
     "inputSchema": {"type": "object", "properties": {
         "target": {"type": "object"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"]},
         "tag": {"type": "string"},
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "dsh 给的目标中心像素 [u,v]（按腕图分辨率）"},
         "z_plane": {"type": "number"},
         "max_shift": {"type": "number", "description": "腕-头 xy 允许差，默认 0.03 m"}},
         "required": ["target"]},
     "handler": t_wrist_refine},
    {"name": "grasp_wrist_look",
     "description": "两步抓取第①步：把臂移到目标正上方、冻结一帧**腕相机**图返回给 dsh 看。"
                    "dsh 给出目标中心像素 uv=[u,v] 后，再调 grasp_execute(vision=\"cloud\", uv=[u,v])。"
                    "用途：板端腕图检测器只认灰色泡沫（低亮低饱和阈值），换目标就失效，"
                    "所以\"找像素\"交给 dsh、\"像素→世界\"仍由板端算。",
     "inputSchema": {"type": "object", "properties": {
         "target": {"type": "object"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"]},
         "tag": {"type": "string"},
         "tilt_deg": {"type": "number"}},
         "required": ["target"]},
     "handler": t_look_wrist},
    {"name": "grasp_execute",
     "description": "一键完整流水线（任意物体）：demo → pre → 下探到规划深度 → 闭爪 → 抬升验证。"
                    "vision=\"cloud\" 时横向居中改用外部给的 uv（配合 grasp_wrist_look 两步走），"
                    "此时不做板端腕图量测，闭爪门控由 FK 位置保证。"
                    "⚠️ 目标必须**在容器外**：落在 containers（[x0,x1,y0,y1,rim_z] 列表）里的目标"
                    "会被直接拒绝（事故：抓盒内衬上的物体 → 退回 top 模式盲扫 → "
                    "把旁边真目标扫下桌）。",
     "inputSchema": {"type": "object", "properties": {
         "containers": {"type": "array",
                        "description": "容器 footprint 列表 [[x0,x1,y0,y1,rim_z],...]；"
                                       "目标落在其中会被直接拒绝",
                        "items": {"type": "array", "items": {"type": "number"}}},
         "target": {"type": "object"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"],
                 "description": "auto=按目标位置和 IK 可行性自动选臂（默认）；也可强制 left/right"},
         "tilt_deg": {"type": "number"},
         "pre_dz": {"type": "number"}, "y_bias": {"type": "number"},
         "lat_tol_mm": {"type": "number"}, "dry_run": {"type": "boolean"},
         "prefer": {"type": "string", "enum": ["auto", "top", "side"],
                    "description": "**默认 auto**：按目标形状自动选抓取方式（高圆柱→侧抓，"
                                   "块/板→顶抓）。抓取方式是技能，与用哪条臂无关。"
                                   "top=强制顶抓，side=强制侧抓"},
         "home_before": {"type": "boolean",
                         "description": "默认 true（抓取前回 demo 当干净起点）。"
                                        "两步流程的第二步传 false 可省 ~20 s，"
                                        "直接在 pre 位做居中+下探"},
         "stop_at_pre": {"type": "boolean",
                         "description": "true=只走到 pre 位、拍一张腕图就停（用于取 uv 做近距离修正）"},
         "vision": {"type": "string", "enum": ["none", "cloud", "board"],
                    "description": "**默认 none**（不做视觉居中，目标 xy 由 grasp_servo_move / "
                                   "grasp_wrist_refine 修正过，通用）；"
                                   "cloud=dsh 给 uv 后按图像修正（通用）；"
                                   "board=遗留的灰色泡沫检测器，**只认灰色泡沫**，仅回归测试用"},
         "uv": {"type": "array", "items": {"type": "number"},
                "description": "vision=cloud 时 dsh 给的目标中心像素 [u,v]"}},
         "required": ["target"]},
     "handler": t_execute},
    {"name": "grasp_measure_region",
     "description": "像素框 → 世界容器参数（不动臂）：把框内的桌面/容器底面反投影，返回 "
                    "container={center,extent,z}，可直接喂 grasp_reach / grasp_place。"
                    "透明托盘这类检测不出来的容器，用它人工框一下就行。",
     "inputSchema": {"type": "object", "properties": {
         "bbox": {"type": "array", "items": {"type": "integer"}, "description": "[x0,y0,x1,y1] 像素（1280x720）"},
         "drop_offset": {"type": "number", "description": "投放高度相对底面的抬高，默认 0.10 m"}},
         "required": ["bbox"]},
     "handler": t_measure_region},

    {"name": "grasp_reach",
     "description": "容器可达性探测（**不动臂**）：在容器可见内部按 n×n 网格做 IK，返回可达子区、"
                    "最佳落点/余量、可达 y 范围；整片不可达时给出\"往机器人方向挪多少\"的量化建议。"
                    "一次只测中心点就下结论是不可靠的（教训）。",
     "inputSchema": {"type": "object", "properties": {
         "container": {"type": "object", "description": "{center:[x,y],extent:[sx,sy],z:投放高度} 或 {bbox_xy:[x0,x1,y0,y1],z:...}"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"], "description": "默认 auto=两臂都探"},
         "z": {"type": "number", "description": "投放高度（米），默认取 container.z 或 0.58"},
         "n": {"type": "integer", "description": "网格边长，默认 3（3×3）"}},
         "required": ["container"]},
     "handler": t_reach},

    {"name": "grasp_place",
     "description": "把**当前夹着的东西**放进容器。默认 mode=\"throw\"（扔进去）：沿 -y 找"
                    "\"物体越过盒内前壁最深\"的可达点，按**物体落在盒口内的比例**打分，不要求指尖进入容器内部；"
                    "mode=\"center\" 为旧行为（probe_reachable 按 margin 取容器内部可达点）。"
                    "然后走 竖直抬到 z_high → 高位横移 → 下到 z_drop → 松手 → 抬回 → 回 demo。"
                    "容器可用 grasp_measure_region 从像素框量出；rim_z 是盒口沿高度（给准了越沿比例才准）。"
                    "手里没夹东西会直接拒绝。dry_run=true 只出方案不动。",
     "inputSchema": {"type": "object", "properties": {
         "container": {"type": "object"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"]},
         "mode": {"type": "string", "enum": ["throw", "center"],
                  "description": "throw=按越沿比例扔进去（默认）；center=旧的容器内部可达点"},
         "obj_extent_y": {"type": "number", "description": "物体沿 y 的边长（米），算越沿比例用，默认 0.08"},
         "rim_z": {"type": "number", "description": "盒口沿高度（米）；不给就按 container.z-0.055 估"},
         "dry_run": {"type": "boolean"}},
         "required": ["container"]},
     "handler": t_place},

    {"name": "grasp_home",
     "description": "回 demo 位姿。**默认 hang=false（保持力矩）**；hang=true 才会 disable→HOLD→ZERO_TORQUE，但 watchdog 会把模式自愈回 TRACKING，臂会在下垂姿态重新带力矩——收工请用 grasp_stack_down，不要用这个。"
                    "⚠️ hang=true **不等于收工**：motion_service 的 watchdog 会立刻把模式自愈回 "
                    "TRACKING，卸力会反弹；收工请用 grasp_stack_down。",
     "inputSchema": {"type": "object", "properties": {"hang": {"type": "boolean"}}},
     "handler": t_home},
    {"name": "grasp_diagnose_motion",
     "description": "抽搐/卸力四阶段定量自检（保持漂移 / 阶跃峰值速度 / 断流下垂）",
     "inputSchema": {"type": "object", "properties": {"save": {"type": "boolean"}}},
     "handler": t_diagnose},
    {"name": "grasp_plan_path",
     "description": "A+B 路径规划（**不动臂**）：起终点直线逐点 IK + 关节连续性校验，"
                    "输出 approach/descend/lift/transfer/lower/retreat 分段表；"
                    "不可达时给出是哪一段、差多少 mm、边界在哪。"
                    "容器够不着时传 auto_drop=true + container_y=[y_far,y_near] + obj_extent_y，"
                    "会按**物体悬垂量**算出可投窗口（而不是固定退让 3 cm）。",
     "inputSchema": {"type": "object", "properties": {
         "container_y": {"type": "array", "items": {"type": "number"},
                         "description": "[y_far, y_near] 容器内部沿 y 两端（y_near 是靠机器人一侧的内缘）"},
         "obj_extent_y": {"type": "number",
                          "description": "物体沿 y 的边长（米）：用于按悬垂量算投放窗口"},
         "min_overlap": {"type": "number",
                         "description": "物体与容器的 y 向最小重叠比例（默认 0.10；实测 0.13 仍可进盒）"},
         "pick_xy": {"type": "array", "items": {"type": "number"},
                     "description": "抓取点世界 xy（米）"},
         "z_pick_top": {"type": "number", "description": "物体顶面世界 z"},
         "height_m": {"type": "number", "description": "物体高度（米，默认 0.04）"},
         "place_xy": {"type": "array", "items": {"type": "number"},
                      "description": "放置点世界 xy（米）"},
         "z_place_floor": {"type": "number", "description": "容器底面世界 z"},
         "box_rim": {"type": "number", "description": "容器口沿 z（可选，算安全高度）"},
         "table_z": {"type": "number", "description": "台面 z（默认 0.4425）"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"]},
         "tilt_deg": {"type": "number", "description": "强制倾角（配合 sign）"},
         "sign": {"type": "integer", "description": "强制方向 -1/1"},
         "drop_only": {"type": "boolean", "description": "手里已夹着东西，只规划放置段"},
         "z_drop": {"type": "number", "description": "强制只下到该 z 就松手"},
         "auto_drop": {"type": "boolean",
                       "description": "主路径不可达时附带降级投放方案（较慢，默认 false）"}},
      "required": ["pick_xy", "z_pick_top", "place_xy", "z_place_floor"]},
     "handler": t_plan_path},
    {"name": "grasp_exec_path",
     "description": "A+B 执行：先规划（不通过则一步不动），再按分段走位并在 descend 后合爪、"
                    "lower 后松爪；任一段失败立即停并报告第几段。"
                    "⚠️ 精细投放请用它，**不要用 grasp_move_pose 的笛卡尔流做投放**："
                    "实测同一条 pose 指令在同一位置三次给出三个不同落点（发散）。",
     "inputSchema": {"type": "object", "properties": {
         "container_y": {"type": "array", "items": {"type": "number"},
                         "description": "[y_far, y_near] 容器内部沿 y 两端（y_near 是靠机器人一侧的内缘）"},
         "obj_extent_y": {"type": "number",
                          "description": "物体沿 y 的边长（米）：用于按悬垂量算投放窗口"},
         "min_overlap": {"type": "number",
                         "description": "物体与容器的 y 向最小重叠比例（默认 0.10；实测 0.13 仍可进盒）"},
         "pick_xy": {"type": "array", "items": {"type": "number"}},
         "z_pick_top": {"type": "number"},
         "height_m": {"type": "number"},
         "place_xy": {"type": "array", "items": {"type": "number"}},
         "z_place_floor": {"type": "number"},
         "box_rim": {"type": "number"},
         "table_z": {"type": "number"},
         "arm": {"type": "string", "enum": ["auto", "left", "right"]},
         "tilt_deg": {"type": "number"}, "sign": {"type": "integer"},
         "drop_only": {"type": "boolean"}, "z_drop": {"type": "number"}},
      "required": ["pick_xy", "z_pick_top", "place_xy", "z_place_floor"]},
     "handler": t_exec_path},
    {"name": "grasp_selftest",
     "description": "规则自检（纯函数、不动臂）：容器内目标拒绝 / 投放窗口按悬垂量 / "
                    "抓取深度按物体高度 / 笛卡尔直线连续性。对应 四次真实失败，"
                    "任何会话改动这些逻辑后都应先跑它",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_selftest},
    {"name": "grasp_finger_geometry",
     "description": "用官方指骨网格核对指尖实际最低点（排查还差几厘米的问题）",
     "inputSchema": {"type": "object", "properties": {}}, "handler": t_finger},
]
# ---------------------------------------------------------------- 工具面拆分
# 运动**原语**（位姿/相对移动/关节移动/夹爪）应由 `lite_mcp_server`
# 提供（`mcp__lite_motion__*`）。lite_grasp 的定位是 **skill 层**：检测 / 规划 /
# 复合抓取 / 投放 / 栈管理，不再对外暴露裸运动接口。
#
# 为了不打断既有会话与 AGENTS 里的命令示例：
#   · 默认：仍注册这 4 个工具，但描述打上迁移前缀，调用返回里带 deprecated 提示；
#   · `LITE_GRASP_HIDE_MOTION=1`：彻底不注册 —— 真正拆分后的形态。
# 注意 skill 内部的 `pipeline.move_relative()` 等 python 函数**不受影响**
# （tri 的基线横移、center 的循环都靠它们）。
MOTION_PRIMITIVES = ("grasp_move_pose", "grasp_move_relative",
                     "grasp_move_joint", "grasp_gripper")
_MOTION_SUFFIX = ("（运动原语已迁到 lite_mcp_server：位姿→move_pose_linear/"
                  "move_pose_global，关节→move_joints_linear，夹爪→set_gripper；"
                  "本工具仅为兼容保留）")


def _hide_motion() -> bool:
    return (os.environ.get("LITE_GRASP_HIDE_MOTION") or "").strip().lower() in (
        "1", "true", "yes", "on")


def visible_tools():
    """对外可见的工具列表（按 LITE_GRASP_HIDE_MOTION 决定是否隐藏运动原语）。"""
    hide = _hide_motion()
    out = []
    for t in TOOLS:
        if hide and t["name"] in MOTION_PRIMITIVES:
            continue
        if t["name"] in MOTION_PRIMITIVES and _MOTION_SUFFIX not in (t["description"] or ""):
            t = dict(t)
            t["description"] = "[已迁移] " + t["description"] + _MOTION_SUFFIX
        out.append(t)
    return out


BY_NAME = {t["name"]: t for t in TOOLS}


# ---------------------------------------------------------------- MCP / JSON-RPC
_WIRE = {"mode": None}   # "jsonl" = MCP 官方 stdio（按行分隔）; "lsp" = Content-Length 分帧


def _send(obj):
    """按客户端用过的分帧方式回包（dsh 用 jsonl，老客户端用 Content-Length）。"""
    data = json.dumps(obj, ensure_ascii=False)
    if _WIRE["mode"] == "jsonl":
        sys.stdout.write(data + "\n")
    else:
        sys.stdout.write(f"Content-Length: {len(data.encode())}\r\n\r\n{data}")
    sys.stdout.flush()


def _read_message(stream):
    """两种分帧都吃：首字节是 `{` 就是按行分隔的 JSON-RPC（MCP stdio 官方帧），
    否则按 `Content-Length: N` 头块读 LSP 式消息。"""
    while True:
        line = stream.readline()
        if not line:
            return None
        s = line.strip()
        if not s:
            continue
        if s.startswith(b"{"):
            _WIRE["mode"] = "jsonl"
            return json.loads(s.decode())
        _WIRE["mode"] = "lsp"
        headers = {}
        while s:
            if b":" in s:
                k, v = s.split(b":", 1)
                headers[k.strip().lower()] = v.strip()
            line = stream.readline()
            if not line:
                return None
            s = line.strip()
        n = int(headers.get(b"content-length", b"0"))
        if n <= 0:
            return None
        return json.loads(stream.read(n).decode())


def _tool_result(payload, is_error=False):
    text = json.dumps(payload, ensure_ascii=False, default=str)
    return {"content": [{"type": "text", "text": text}], "isError": bool(is_error)}


def handle(msg):
    method = msg.get("method")
    mid = msg.get("id")
    if method == "initialize":
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "protocolVersion": msg.get("params", {}).get("protocolVersion", "2024-11-05"),
            "capabilities": {"tools": {"listChanged": False}},
            "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION}}}
    if method and str(method).startswith("notifications/"):
        return None          # 通知不需要回包（回包反而会让客户端报协议错）
    if method == "server/discover":
        # 新版 MCP 草案的版本协商探测。dsh 0.2.x 一上来就发这个，
        # 我们先回一个老版本的能力声明，客户端据此回落到 legacy `initialize` 握手。
        # 结构里缺 supportedVersions 之类的 modern 字段也没关系：客户端解析不过就回落。
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "protocolVersion": "",
            "capabilities": {"tools": {"listChanged": False}},
            "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION}}}
    if method == "ping":
        return {"jsonrpc": "2.0", "id": mid, "result": {}}
    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": mid, "result": {
            "tools": [{"name": t["name"], "description": t["description"],
                       "inputSchema": t["inputSchema"]} for t in visible_tools()]}}
    if method == "tools/call":
        params = msg.get("params", {})
        name = params.get("name")
        args = params.get("arguments", {}) or {}
        tool = BY_NAME.get(name)
        if name in MOTION_PRIMITIVES and _hide_motion():
            return {"jsonrpc": "2.0", "id": mid, "result": _tool_result(
                {"ok": False,
                 "error": f"{name} 已从 lite_grasp 移除（工具面拆分）：运动原语现在由 "
                          "lite_mcp_server 提供（mcp__lite_motion__move_joints_linear / "
                          "move_pose_linear / set_gripper）。需要旧行为请去掉 "
                          "LITE_GRASP_HIDE_MOTION=1 重启本服务。"}, True)}
        if not tool:
            return {"jsonrpc": "2.0", "id": mid,
                    "result": _tool_result({"ok": False, "error": f"unknown tool {name}"}, True)}
        try:
            res = tool["handler"](args)
            if name in MOTION_PRIMITIVES and isinstance(res, dict):
                res.setdefault("deprecated", _MOTION_SUFFIX)
            return {"jsonrpc": "2.0", "id": mid, "result": _tool_result(res)}
        except Exception as exc:  # noqa: BLE001
            return {"jsonrpc": "2.0", "id": mid, "result": _tool_result(
                {"ok": False, "error": f"{type(exc).__name__}: {exc}",
                 "trace": traceback.format_exc().splitlines()[-6:]}, True)}
    if method in ("shutdown",):
        return {"jsonrpc": "2.0", "id": mid, "result": {}}
    return {"jsonrpc": "2.0", "id": mid,
            "error": {"code": -32601, "message": f"method not found: {method}"}}


def main():
    """同时支持两种接法：
    * `--stdio`（默认）：MCP。自动识别两种帧——按行分隔的 JSON（dsh/MCP 官方 stdio）
      和 `Content-Length: N` 分帧（老客户端/LSP 风格），回包沿用对方用过的那种。
    * `--http PORT`：给不方便用 stdio 的客户端做一层薄 HTTP 包装（POST JSON-RPC）。
    """
    if "--http" in sys.argv:
        from http.server import BaseHTTPRequestHandler, HTTPServer
        port = int(sys.argv[sys.argv.index("--http") + 1])
        OUT_ROOT.mkdir(parents=True, exist_ok=True)

        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                n = int(self.headers.get("Content-Length", 0))
                msg = json.loads(self.rfile.read(n).decode())
                rep = handle(msg)
                body = json.dumps(rep or {}, ensure_ascii=False).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass

        print(f"[{SERVER_NAME}] http json-rpc on 127.0.0.1:{port}", flush=True)
        HTTPServer(("127.0.0.1", port), H).serve_forever()
        return

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    res = run_selftest()
    if res["ok"]:
        print(f"[{SERVER_NAME}] selftest 4/4 PASS", flush=True)
    else:
        bad = [d["check"] for d in res["detail"] if not d["ok"]]
        print(f"[{SERVER_NAME}] !!! selftest FAILED: {bad} —— 相关护栏可能被改坏，"
              f"先跑 grasp_selftest 看细节", flush=True)
    ensure_service(start_it=True)
    stream = sys.stdin.buffer
    while True:
        msg = _read_message(stream)
        if msg is None:
            break
        rep = handle(msg)
        if rep is not None:
            _send(rep)


if __name__ == "__main__":
    main()
