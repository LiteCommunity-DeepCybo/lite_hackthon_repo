"""标定公共件：板模型 / 姿态表 / 取图 / 栈状态 / 头相机板位姿 / 手眼数学。

只用 `lite_grasp_agent` 里已经收敛的东西，不重复实现板模型与运动学：

    calib.Board           板模型（diamond 42.5/30，corner_radius_mm + corner_quad）
    calib.detect          ArUco 检测（SUBPIX 精化）
    perception.Kin        FK / IK（左臂 tip 已修过，不需要覆盖）
    perception.grab_head  头相机 D435i color
    perception.head_extrinsics  URDF 的 head_camera_joint + 光心偏移
    pipeline.call         运动服务 RPC（goto / start / enable）
"""
from __future__ import annotations

import importlib
import json
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np

OUT = Path(os.environ.get("LITE_CALIB_OUT", "~/.calib/raw")).expanduser()
OUT.mkdir(parents=True, exist_ok=True)
BOARD_JSON = os.environ.get("LITE_CALIB_BOARD", os.path.expanduser("~/.calib/board.json"))
# 2026-12-08：路径从抓取包的 paths 推导（skill 可能装到任意目录）
from lite_grasp_agent import paths as _gpaths
_WS = os.environ.get("LITE_WS") or str(_gpaths.ws_dir())
_HAND_EYE_DEFAULT = os.path.join(
    os.environ.get("LITE_GRASP_PKG", os.path.join(_WS, ".dsh/skills/lite-grasp")),
    "config/wrist_camera_handeye.json")
HAND_EYE_JSON = os.environ.get("LITE_CALIB_JSON", _HAND_EYE_DEFAULT)

W, H = 1280, 720            # 腕相机约定分辨率，与 K_WRIST 一致
MIN_VIEWS = 6               # 少于这个视角不出结果
MOTION_SERVICE_PORT = 5599

# 左臂 demo 与 pipeline.QDEMO 是镜像关系（第 2/4/6 关节反向）
LEFT_DEMO = [0.4415, -1.0514, 0.0925, -1.8148, 0.4634, 0.1796, -0.0219]

METHODS = [("TSAI", cv2.CALIB_HAND_EYE_TSAI),
           ("PARK", cv2.CALIB_HAND_EYE_PARK),
           ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
           ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
           ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS)]


def log(*a):
    print(*a, flush=True)


# ---------------------------------------------------------------- 延迟导入
def _lib(name):
    return importlib.import_module("lite_grasp_agent." + name)


def pipeline():
    return _lib("pipeline")


def perception():
    return _lib("perception")


def calib():
    return _lib("calib")


# ---------------------------------------------------------------- 小工具
def T_of(R, t):
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, float)
    T[:3, 3] = np.asarray(t, float).reshape(3)
    return T


def avg_T(Ts):
    """位姿平均：平移取均值，旋转 SVD 正交化。"""
    Ts = [np.asarray(T, float) for T in Ts]
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    Rm = np.mean([T[:3, :3] for T in Ts], axis=0)
    U, _, Vt = np.linalg.svd(Rm)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return T_of(R, t)


def board():
    return calib().Board(BOARD_JSON)


def dev_for(arm):
    """腕相机设备：由抓取包 perception.wrist_device() 解析（env / ~/.calib/cameras.json）。"""
    return perception().wrist_device(arm)


def grab(dev, n=12, size=(W, H)):
    """抓一帧腕相机（原生 Linux 走 YUYV 1280x720），丢前 n-1 帧等自动曝光稳定。

    2026-12-04：工作台换成原生 Linux（不再经 USB/IP/WSL），YUYV 1280x720x30
    可正常取流（USB3 55 MB/s 足够），不必再退回 MJPG。仍保留 LITE_CAM_FOURCC
    环境变量作为回退开关（MJPG）。
    """
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    fourcc = os.environ.get("LITE_CAM_FOURCC", "YUYV")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    cap.set(cv2.CAP_PROP_FPS, 30)
    img = None
    for _ in range(n):
        ok, f = cap.read()
        if ok and f is not None:
            img = f
    cap.release()
    return img


def poses(arm):
    """单臂 16 个采集姿态：1 个 demo + 12 个单关节 ±+ 3 个双关节联动。

    相对 demo 的偏移在 ±0.22~0.55 rad，保证腕相机能大面积看到板、又不撞台面。
    """
    base = list(LEFT_DEMO if arm == "left" else pipeline().QDEMO)
    sgn = 1 if arm == "left" else -1
    out = [("base", list(base))]
    for idx, d in ((0, 0.30), (0, -0.30), (1, 0.22), (1, -0.22), (3, 0.30), (3, -0.30),
                   (4, 0.50), (4, -0.50), (5, 0.55), (5, -0.55), (6, 0.45), (6, -0.45)):
        q = list(base)
        q[idx] += d * sgn
        out.append((f"q{idx + 1}{d:+.2f}", q))
    for a, b, da, db in ((0, 4, 0.20, 0.40), (1, 5, 0.15, 0.40), (3, 6, 0.22, 0.35)):
        q = list(base)
        q[a] += da * sgn
        q[b] += db * sgn
        out.append((f"q{a + 1}+q{b + 1}", q))
    return out


# ---------------------------------------------------------------- 栈 / 姿态
def stack_state():
    """运动服务在不在；在就顺便问一次机器人状态（只读）。"""
    import socket
    try:
        with socket.create_connection(("127.0.0.1", MOTION_SERVICE_PORT), timeout=0.3):
            pass
    except OSError:
        return {"service": False}
    try:
        return {"service": True, "robot": pipeline().state()}
    except Exception as exc:  # noqa: BLE001
        return {"service": True, "error": f"{type(exc).__name__}: {exc}"}


def ensure_stack():
    """保证运动服务 RUNNING。没起就 start（不会再 spawn 第二个服务）。"""
    p = pipeline()
    st = p.start()
    if st.get("state") != "RUNNING":
        st = p.recover()
    return st


def q_now(arms=("left", "right")):
    p = pipeline()
    s = p.state()
    return {a: [float(v) for v in s[a]] for a in arms}


def restore(q0):
    """把两臂回到开跑前的关节值。"""
    out = {}
    for arm, q in q0.items():
        try:
            pipeline().call({"cmd": "goto", "arm": arm, "q": [float(v) for v in q],
                             "tol": 0.04, "timeout": 60})
            out[arm] = "ok"
        except Exception as exc:  # noqa: BLE001
            out[arm] = f"{type(exc).__name__}: {exc}"
    return out


# ---------------------------------------------------------------- 头相机看板
def head_board_pose(brd=None, save_jpg=None):
    """头相机看板 → 板的 world 位姿（R, t），作为与腕相机外参无关的独立参考。"""
    brd = brd or board()
    Rwh, twh = perception().head_extrinsics()
    him, _hd, Kh = perception().grab_head()
    if him is None:
        raise RuntimeError("头相机取图失败")
    if save_jpg:
        cv2.imwrite(str(save_jpg), him)
    hc, hi = calib().detect(him, brd)
    hp = calib().solve_board_pose(brd, hc, hi, Kh, np.zeros(5))
    if hp is None:
        raise RuntimeError(f"头相机没解出板位姿（markers={len(hi)}）")
    R = Rwh @ hp["R"]
    t = Rwh @ hp["t"] + twh
    return T_of(R, t), {"n_markers": hp["n_markers"], "rms_px": float(hp["rms_px"]),
                        "ids": [int(i) for i in hp["ids"]]}


# ---------------------------------------------------------------- 内参 / 手眼
def solve_intrinsics(views, fx=None, cx=None, cy=None, fix_principal=True):
    """view 列表 → (K, D, rms)。

    fx=None 时焦距自由（经典 calibrateCamera）；给了 fx 则固定焦距、主点默认取
    像素中心 —— 与最终收敛的 530/639.5/359.5 一致（fx 扫掠在 ±5% 内很平）。
    """
    obj_all = [np.asarray(v["obj"], np.float32).reshape(-1, 1, 3) for v in views]
    img_all = [np.asarray(v["ipts"], np.float32).reshape(-1, 1, 2) for v in views]
    flags = cv2.CALIB_FIX_K3
    guess = None
    if fx:
        cx = (W - 1) / 2.0 if cx is None else float(cx)
        cy = (H - 1) / 2.0 if cy is None else float(cy)
        guess = np.array([[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]])
        flags |= cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
        if fix_principal:
            flags |= cv2.CALIB_FIX_PRINCIPAL_POINT
    rms, K, D, _, _ = cv2.calibrateCamera(obj_all, img_all, (W, H), guess, None, flags=flags)
    return K, D, float(rms)


def view_observations(views, arm, K, D):
    """每个视角：FK 得 T_world_wrist，PnP 得 T_cam_board。返回 (Rg, tg, Rc, tc, pnp)。"""
    kin = perception().Kin(arm=arm)
    Rg, tg, Rc, tc, pnp = [], [], [], [], []
    for v in views:
        tw, Rw = kin.fk(v["q"], f"{arm}_wrist_pitch_link")
        obj = np.ascontiguousarray(v["obj"], np.float64)
        ipts = np.ascontiguousarray(v["ipts"], np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, ipts, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        pr, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        v["pnp_rms"] = float(np.sqrt(np.mean(np.sum(
            (pr.reshape(-1, 2) - ipts) ** 2, axis=1))))
        pnp.append(v["pnp_rms"])
        Rg.append(np.asarray(Rw, float))
        tg.append(np.asarray(tw, float).reshape(3, 1))
        Rc.append(cv2.Rodrigues(rvec)[0])
        tc.append(tvec.reshape(3, 1))
    return Rg, tg, Rc, tc, pnp


def handeye_methods(Rg, tg, Rc, tc, head_Twb=None):
    """5 种算法各解一次，返回 {name: {X, xyz, rpy_deg, spread_mm, delta_head_mm}}。

    X = T_wrist_cam（= URDF 里 *_wrist_camera_joint 的 origin），
    T_world_board = T_world_wrist @ X @ T_cam_board，**不加 inv**。
    """
    out = {}
    for name, mid in METHODS:
        try:
            Rx, tx = cv2.calibrateHandEye(Rg, tg, Rc, tc, method=mid)
        except Exception as exc:  # noqa: BLE001
            out[name] = {"error": f"{type(exc).__name__}: {exc}"}
            continue
        X = T_of(Rx, tx)
        Twb = [T_of(Rw, tw.reshape(3)) @ X @ T_of(Rcb, tcb.reshape(3))
               for Rw, tw, Rcb, tcb in zip(Rg, tg, Rc, tc)]
        Tavg = avg_T(Twb)
        dev = np.array([np.linalg.norm(T[:3, 3] - Tavg[:3, 3]) for T in Twb]) * 1000
        rec = {"X": X.tolist(),
               "xyz_m": X[:3, 3].round(6).tolist(),
               "rpy_deg": np.degrees(calib().R_to_rpy(X[:3, :3])).round(3).tolist(),
               "board_t": Tavg[:3, 3].round(4).tolist(),
               "spread_mm": {"median": float(np.median(dev)), "max": float(dev.max())}}
        if head_Twb is not None:
            d = (Tavg[:3, 3] - head_Twb[:3, 3]) * 1000
            rec["delta_head_mm"] = {"vec": d.round(1).tolist(),
                                    "norm": float(np.linalg.norm(d))}
        out[name] = rec
    return out


def summarize_arm(views, rms, K, D, pnp, methods):
    scored = [(n, m) for n, m in methods.items() if "spread_mm" in m]
    best = None
    if scored:
        best = min(scored, key=lambda kv: kv[1]["spread_mm"]["median"]
                   + kv[1].get("delta_head_mm", {}).get("norm", 0.0))[0]
    return {"views": len(views), "calib_rms_px": rms,
            "K": np.asarray(K).tolist(), "D": np.asarray(D).flatten().tolist(),
            "pnp_rms_median_px": float(np.median(pnp)) if pnp else None,
            "methods": methods, "best_method": best}


# ---------------------------------------------------------------- 文件读写
def load_json(path):
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def save_json(path, obj):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(obj, fh, indent=2, ensure_ascii=False)
    return str(path)


def quat_from_R(R):
    """旋转矩阵 → 四元数 (x, y, z, w)，与 wrist_camera_handeye.json 的键顺序一致。"""
    R = np.asarray(R, float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return [x, y, z, w]
