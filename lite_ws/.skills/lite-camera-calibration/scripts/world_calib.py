"""world 标定：用头相机 + 左右腕相机同时看同一块板，标定头相机 world 位姿。

流程（铁律）：
  - 每个板位姿用 zenity 弹窗指导用户移动，点确定后**再等 15 s** 才拍；
  - 三台相机各存一张照片到 ~/.calib/dsh_calib_x/；
  - 板的世界位姿在公式中抵消，不需要已知板位姿；
  - 逐位姿增量写 world_calib.json。
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

_SKILL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import domain_env
domain_env.ensure_domain()
import calib_store
BUNDLE = os.environ.get("LITE_CALIB_BUNDLE", str(_SKILL))
sys.path.insert(0, BUNDLE)
_SKILL_DIR = __import__("pathlib").Path(__file__).resolve().parents[1]
sys.path.insert(0, os.environ.get("LITE_GRASP_AGENT",
                os.environ.get("LITE_GRASP_PKG", str(_SKILL_DIR.parent / "lite_grasp_skill"))))

from lite_calib_agent import core  # noqa: E402
from lite_grasp_agent import calib, perception  # noqa: E402

_out = os.environ.get("LITE_WORLD_OUT", "").strip()
if _out:
    OUT = Path(_out).expanduser()
    if OUT.exists() and any(OUT.iterdir()):
        calib_store.backup(OUT)   # 复用同一目录时，旧数据先变 .bak
    OUT.mkdir(parents=True, exist_ok=True)
else:
    OUT = calib_store.new_run("world")
SETTLE_S = 15.0
MIN_MARKERS = 16
# 腕相机低于这个数就“没看全”，先自己调臂；调完还低才麻烦用户挪板
WRIST_FULL_MARKERS = 30
# 自调候选（core.poses 下标）：base / q2- / q1+q5 / q2+ / q5-
WRIST_POSE_CANDS = (0, 4, 13, 3, 8)

STEPS = [
    ("第 1 个位姿：初始位姿", "把板放在桌面中央，正面朝向头相机；三台相机都能看到整块板。"),
    ("第 2 个位姿：向左平移", "把板朝机器人左侧平移约 10 cm，仍然正面朝向头相机，不要移出腕相机画面。"),
    ("第 3 个位姿：向右平移", "把板朝机器人右侧平移约 10 cm（回到中间再往右），不要移出腕相机画面。"),
    ("第 4 个位姿：上沿抬起", "把板上沿抬起约 15°（板面更朝向头相机），位置回到中间。"),
    ("第 5 个位姿：下沿抬起", "把板下沿抬起约 15°（板面更朝向腕相机），位置回到中间。"),
    ("第 6 个位姿：绕竖直轴右转", "把板绕竖直轴右转约 30°，保持整块板在三台相机画面内。"),
    ("第 7 个位姿：绕竖直轴左转", "把板绕竖直轴左转约 30°（回中后再左转），保持整块板在三台相机画面内。"),
    ("第 8 个位姿：靠近头相机", "把板整体向头相机方向平移约 8 cm（不要超出腕相机视野）。"),
    ("第 9 个位姿：远离头相机", "把板整体远离头相机约 8 cm，回中并稍微下压。"),
    ("第 10 个位姿：右下倾斜", "把板右下角抬起约 15°（绕板面法向滚转），保持三台相机都能看到整块板。"),
]


def popup(text: str, title: str = "World 标定", ok: str = "放好了，开始拍") -> bool:
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    r = subprocess.run(
        ["zenity", "--info", "--title", title, "--text", text,
         "--width=600", "--ok-label", ok],
        env=env,
    )
    return r.returncode == 0


def warn(text: str, title: str = "World 标定") -> None:
    popup(text, title=title, ok="知道了")


def state() -> dict:
    s = socket.create_connection(("127.0.0.1", 5599), timeout=3)
    s.sendall(b'{"cmd":"state"}\n')
    b = b""
    while not b.endswith(b"\n"):
        c = s.recv(65536)
        if not c:
            break
        b += c
    return json.loads(b.decode())


def T_of(R, t):
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, float)
    T[:3, 3] = np.asarray(t, float).reshape(3)
    return T


def avg_T(Ts):
    Ts = [np.asarray(T, float) for T in Ts]
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    Rm = np.mean([T[:3, :3] for T in Ts], axis=0)
    U, _, Vt = np.linalg.svd(Rm)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return T_of(R, t)


def board_pose(img, brd, K, D):
    if img is None:
        return None, 0, None
    cc, ii = calib.detect(img, brd)
    if len(ii) < MIN_MARKERS:
        return None, len(ii), None
    obj, _, used = brd.object_points(ii)
    by = {int(k): c.reshape(4, 2) for c, k in zip(cc, ii)}
    ipts = np.vstack([by[k] for k in used]).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, ipts, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None, len(ii), None
    pr, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    rms = float(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - ipts) ** 2, axis=1))))
    if rms > 5.0:
        return None, len(ii), rms
    return T_of(cv2.Rodrigues(rvec)[0], tvec.ravel()), len(ii), rms


def choose_step(i, title, detail):
    """返回 True=新位姿(等15s)，False=同一位姿(直接拍)，None=退出。"""
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    txt = (f"{title}\n\n{detail}\n\n"
           f"位姿变了选第一项（等 {SETTLE_S:.0f} s 再拍）；\n"
           f"位姿没变、只是重拍，选第二项（立即拍）。")
    r = subprocess.run(
        ["zenity", "--list", "--radiolist", "--title", f"World 标定 {i + 1}/{len(STEPS)}",
         "--text", txt, "--column", "", "--column", "选择",
         "TRUE", "新位姿（等 15 s）",
         "FALSE", "同一位姿（直接拍）",
         "FALSE", "退出"],
        capture_output=True, text=True, env=env,
    )
    if r.returncode != 0:
        return None
    out = (r.stdout or "").strip()
    if "同一位姿" in out:
        return False
    if "新位姿" in out:
        return True
    return None


def grab_head_fresh(cam, timeout=15.0):
    """清空上一帧再等新帧：HeadCam 的字段是回调缓存的，连续调用会拿到旧帧。"""
    cam.color = cam.depth = cam.info = None
    end = time.time() + timeout
    while time.time() < end:
        cam._rclpy.spin_once(cam.node, timeout_sec=0.1)
        if cam.color is not None and cam.depth is not None and cam.info is not None:
            return cam.color, cam.depth, np.asarray(cam.info.k, float).reshape(3, 3)
    return None, None, None


def grab_wrist(dev):
    for _ in range(3):
        im = core.grab(dev, n=8)
        if im is not None:
            return im
        time.sleep(0.5)
    return None


def pick_arm_pose(arm, dev, brd, K, D, idxs=WRIST_POSE_CANDS, eval_settle=3.0):
    """**腕相机没看全时先自己调臂**（不动板、不动头相机）。

    在 core.poses() 的预定义姿态里挑 marker 最多的那个：评估图只用来数 marker，
    所以等 eval_settle 就够；选定后按铁律停 SETTLE_S 再拍**用于标定的那张**。
    返回 {"n","q","img","tag"}；n 是最终姿态的 marker 数。
    """
    p = core.pipeline()
    cands = core.poses(arm)
    best = {"n": -1, "q": None, "img": None, "tag": None}
    for i in idxs:
        if i >= len(cands):
            continue
        tag, qq = cands[i]
        try:
            p.call({"cmd": "goto", "arm": arm, "q": [float(v) for v in qq],
                    "tol": 0.04, "timeout": 60})
        except Exception as exc:  # noqa: BLE001
            print(f"      {arm} 候选 {tag} goto 失败 {exc}", flush=True)
            continue
        time.sleep(eval_settle)
        img = grab_wrist(dev)
        n = len(calib.detect(img, brd)[1]) if img is not None else 0
        print(f"      {arm} 候选 {tag}: markers={n}", flush=True)
        if n > best["n"]:
            best = {"n": n, "q": list(qq), "img": img, "tag": tag}
        if n >= 48:
            break
    if best["q"] is not None:
        p.call({"cmd": "goto", "arm": arm, "q": [float(v) for v in best["q"]],
                "tol": 0.04, "timeout": 60})
        time.sleep(SETTLE_S)          # 铁律：用于标定的那张图，位姿稳定后再拍
        img = grab_wrist(dev)
        if img is not None:
            best["img"] = img
            best["n"] = len(calib.detect(img, brd)[1])
        print(f"    {arm} 自调选中 {best['tag']}，最终 markers={best['n']}", flush=True)
    return best


def main():
    brd = core.board()
    cfg = json.load(open(os.path.join(os.environ.get("LITE_GRASP_PKG", str(_SKILL_DIR.parent / "lite_grasp_skill")), "config/wrist_camera_handeye.json")))
    X = {}
    K = {}
    D = {}
    for arm in ("left", "right"):
        node = cfg[arm]
        X[arm] = T_of(calib.rpy_to_R(node["rpy_rad"]), node["translation_m"])
        it = node["intrinsics"]
        K[arm] = np.array([[it["fx"], 0, it["cx"]],
                           [0, it["fy"], it["cy"]],
                           [0, 0, 1]], float)
        D[arm] = np.array(node["intrinsics"]["D"], float).flatten()

    head = perception.HeadCam()
    kin = {a: perception.Kin(arm=a) for a in ("left", "right")}
    dev = {a: core.dev_for(a) for a in ("left", "right")}
    for a, d in dev.items():
        if not Path(d).exists():
            raise SystemExit(f"{a} 腕相机设备不存在: {d}（设置 LITE_WRIST_LEFT/RIGHT 或检查 by-path）")
        print(f"{a} wrist: {d}", flush=True)

    # 2026-12-07：world 标定要求**腕相机也看得到桌面**——双臂必须先到观察位（demo）。
    # 停在 HANG 时腕相机朝下/朝外，三路里两路拍不到板，第一次弹窗就会白拍。
    st = core.ensure_stack()
    if st.get("state") != "RUNNING":
        raise SystemExit(f"运动服务不在 RUNNING（{st.get('state')}），先起栈")
    _p = core.pipeline()
    _dem = _p.home(hang=False, arms=("left", "right"))
    print(f"双臂已到观察位(demo): " +
          json.dumps({a: (v or {}).get('converged') for a, v in
                      (_dem.get('goto_demo') or {}).items()}, ensure_ascii=False), flush=True)
    time.sleep(3.0)

    # 头相机 world 位姿（URDF）
    Rh, th = perception.head_extrinsics()
    T_world_head_urdf = T_of(Rh, th)

    placements = []
    for i, (title, detail) in enumerate(STEPS):
        while True:
            choice = choose_step(i, title, detail)
            if choice is None:
                print("用户取消，退出", flush=True)
                return 1
            if choice:
                time.sleep(SETTLE_S)

            st = state()
            q = {"left": st["left"], "right": st["right"]}
            himg, hdepth, hK = grab_head_fresh(head)
            imgs = {a: grab_wrist(dev[a]) for a in ("left", "right")}
            if himg is None or any(imgs[a] is None for a in imgs):
                warn("有一台相机没取到图，请检查后重试。")
                continue

            # 2026-12-07：腕相机没看全 → **先自己调臂**（腕相机挂在臂上，调臂比让用户挪板快）
            for a in ("left", "right"):
                n_a = len(calib.detect(imgs[a], brd)[1])
                if n_a < WRIST_FULL_MARKERS:
                    got = pick_arm_pose(a, dev[a], brd, K[a], D[a])
                    if got.get("img") is not None and got["n"] > n_a:
                        imgs[a] = got["img"]
                        st = state()
                        q[a] = st[a]

            for a in ("left", "right"):
                cv2.imwrite(str(OUT / f"{a}_{i:02d}.jpg"), imgs[a])
            cv2.imwrite(str(OUT / f"head_{i:02d}.jpg"), himg)
            np.save(OUT / f"head_K_{i:02d}.npy", np.asarray(hK))

            Thb, nh, rh = board_pose(himg, brd, np.asarray(hK), np.zeros(5))
            Tlb, nl, rl = board_pose(imgs["left"], brd, K["left"], D["left"])
            Trb, nr, rr = board_pose(imgs["right"], brd, K["right"], D["right"])
            if Thb is None or Tlb is None or Trb is None:
                warn(f"这个位姿有相机没看全：\n头 {nh} / 左 {nl} / 右 {nr} 个 marker。\n"
                     f"请微调板的位置/角度（保证三台相机都看到整块板）后重拍。")
                continue

            # 腕相机 world 位姿 = FK @ X
            T_wl = {}
            for a in ("left", "right"):
                tw, Rw = kin[a].fk(q[a], f"{a}_wrist_pitch_link")
                T_wl[a] = T_of(Rw, tw) @ X[a]

            pts = [(T_world_head_urdf @ Thb)[:3, 3],
                   (T_wl["left"] @ Tlb)[:3, 3],
                   (T_wl["right"] @ Trb)[:3, 3]]
            gap = max(np.linalg.norm(pts[i] - pts[j])
                      for i in range(3) for j in range(i + 1, 3))
            if gap > 0.12:
                warn(f"三条链算出的板位置差 {gap*1000:.0f} mm（>120 mm），\n"
                     f"通常是板正对相机导致平面 PnP 取到双解的错误一支。\n"
                     f"请把板稍微倾斜/转一点，再拍一次。")
                continue

            ThL = T_wl["left"] @ Tlb @ np.linalg.inv(Thb)
            ThR = T_wl["right"] @ Trb @ np.linalg.inv(Thb)
            board_world = {
                "head": (T_world_head_urdf @ Thb)[:3, 3].round(6).tolist(),
                "left": (T_wl["left"] @ Tlb)[:3, 3].round(6).tolist(),
                "right": (T_wl["right"] @ Trb)[:3, 3].round(6).tolist(),
            }
            rec = {
                "i": i, "title": title,
                "markers": {"head": nh, "left": nl, "right": nr},
                "pnp_rms_px": {"head": rh, "left": rl, "right": rr},
                "T_world_head_left": ThL.round(9).tolist(),
                "T_world_head_right": ThR.round(9).tolist(),
                "board_world": board_world,
                "q": q,
                "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            placements.append(rec)
            payload = {"out": str(OUT), "board_json": core.BOARD_JSON,
                       "settle_s": SETTLE_S, "placements": placements,
                       "T_world_head_urdf": T_world_head_urdf.round(9).tolist()}
            core.save_json(OUT / "world_calib.json", payload)
            print(f"[{i}] ok markers {nh}/{nl}/{nr} rms {rh:.2f}/{rl:.2f}/{rr:.2f} "
                  f"head_from_left t={ThL[:3,3].round(4)}", flush=True)
            break

    # 汇总
    for key in ("T_world_head_left", "T_world_head_right"):
        Ts = [np.array(p[key], float) for p in placements]
        Ta = avg_T(Ts)
        dt = np.array([np.linalg.norm(T[:3, 3] - Ta[:3, 3]) for T in Ts])
        print(f"{key}: t={Ta[:3,3].round(4)} std={dt.std()*1000:.2f} mm "
              f"max={dt.max()*1000:.2f} mm", flush=True)

    # 两臂合并
    Ts = [np.array(p[k], float) for p in placements for k in
          ("T_world_head_left", "T_world_head_right")]
    Ta = avg_T(Ts)
    d_urdf = np.linalg.norm(Ta[:3, 3] - T_world_head_urdf[:3, 3])
    payload["summary"] = {
        "T_world_head_avg": Ta.round(9).tolist(),
        "delta_vs_urdf_mm": float(d_urdf * 1000),
        "n_samples": len(Ts),
    }
    core.save_json(OUT / "world_calib.json", payload)
    print(f"avg T_world_head t={Ta[:3,3].round(4)}  vs URDF {d_urdf*1000:.1f} mm", flush=True)
    head.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
