#!/usr/bin/env python3
"""D435i 深度 + IMU 校验：地面平面 + 重力，判定头部安装朝向/高度。

用法（先弹窗确认，再取图）：
    source /opt/ros/jazzy/setup.bash; source <ws>/install/setup.bash
    export ROS_DOMAIN_ID=<本机值；未设置会弹窗确认>
    python3 scripts/head_depth_imu.py [--out head_imu.json]

IMU 的 IIO scan_elements 常只允许 root；读不到 accel 时用 root 跑驱动或加 udev 规则。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import cv2

_SKILL_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, os.environ.get("LITE_GRASP_PKG", str(_SKILL_DIR.parent / "lite_grasp_skill")))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import domain_env  # noqa: E402
import calib_store  # noqa: E402

CAD_URDF = os.environ.get("LITE_CAD_URDF",
                          str(Path(__file__).resolve().parents[3] / "lite_description"
                              / "lite_000_asm20261117.urdf"))
# D435i RGB 光心相对支架 link（+Z 光轴）：x=-32.5, y=57.3, z=44.4 mm
RGB_OFFSET = np.array([-0.0325, 0.0573, 0.0444])


def ask() -> bool:
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0")
    txt = ("即将用头相机（RealSense）取一帧深度 + 3~5 s IMU，\n"
           "用于头部安装校验。\n\n"
           "请确保：相机静止、地面在视野内、前方没有遮挡。\n"
           "点“开始”才取图；点“取消”完全不拍。")
    r = subprocess.run(["zenity", "--question", "--title", "深度+IMU 校验",
                        "--text", txt, "--width=560",
                        "--ok-label", "开始", "--cancel-label", "取消"], env=env)
    return r.returncode == 0


def fit_plane(pts, thresh, iters=1200):
    best = (-1, None, None)
    rng = np.random.default_rng(0)
    n = len(pts)
    for _ in range(iters):
        i = rng.choice(n, 3, replace=False)
        p0, p1, p2 = pts[i]
        nrm = np.cross(p1 - p0, p2 - p0)
        ln = np.linalg.norm(nrm)
        if ln < 1e-9:
            continue
        nrm /= ln
        d = -nrm @ p0
        cnt = int((np.abs(pts @ nrm + d) < thresh).sum())
        if cnt > best[0]:
            best = (cnt, nrm, d)
    cnt, nrm, d = best
    if nrm is None:
        return None
    inl = np.abs(pts @ nrm + d) < thresh
    q = pts[inl]
    c = q.mean(0)
    _, _, vt = np.linalg.svd(q - c, full_matrices=False)
    nrm = vt[-1]
    d = -nrm @ c
    if nrm @ c > 0:
        nrm, d = -nrm, -d
    return {"n": nrm, "d": d, "count": int(inl.sum()), "total": len(pts),
            "rms": float(np.sqrt(np.mean((q @ nrm + d) ** 2)))}


def grab_accel(seconds=4.0):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = Node("head_imu_probe")
    buf = []
    node.create_subscription(Imu, "/camera/camera/accel/sample",
                             lambda m: buf.append([m.linear_acceleration.x,
                                                   m.linear_acceleration.y,
                                                   m.linear_acceleration.z]),
                             qos_profile_sensor_data)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return np.array(buf) if buf else None


def grab_accel_iio(seconds=4.0, hz=10.0):
    """内核 IIO sysfs 兜底读 accel（单位换算成 m/s²）。

    为什么需要：本机 realsense **不开 accel/gyro**（HID/IIO 的 scan_elements 会卡住取流，
    见 stack.py / perception.restart_head_camera 的注释），所以 `/camera/camera/accel/sample`
    根本不存在。D435i 的加速度计由内核 iio 驱动暴露在
    `/sys/bus/iio/devices/iio:device*/in_accel_*`，这些 sysfs 属性普通用户可读，
    不需要 root，也不用开 ROS 话题。
    """
    import glob

    cands = []
    for d in sorted(glob.glob("/sys/bus/iio/devices/iio:device*")):
        try:
            if open(os.path.join(d, "name")).read().strip().startswith("accel"):
                cands.append(Path(d))
        except OSError:
            continue
    if not cands:
        return None
    div = cands[0]
    try:
        scale = float((div / "in_accel_scale").read_text().strip())
        axes = [div / f"in_accel_{a}_raw" for a in "xyz"]
    except OSError:
        return None
    out, n = [], max(1, int(seconds * hz))
    for _ in range(n):
        try:
            out.append([float(p.read_text().strip()) * scale for p in axes])
        except OSError:
            return None
        time.sleep(1.0 / hz)
    return np.array(out) if out else None


def rpy_to_R(r, p, y):
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def cand_from_urdf(path, offset=None):
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    for j in root.findall("joint"):
        if j.get("name") != "head_camera_joint":
            continue
        o = j.find("origin")
        xyz = np.array([float(v) for v in o.get("xyz", "0 0 0").split()])
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        R = rpy_to_R(*rpy)
        t = xyz + (R @ offset if offset is not None else 0)
        return R, t
    raise RuntimeError("head_camera_joint not found")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-ask", action="store_true")
    args = ap.parse_args()
    domain_env.ensure_domain()
    from lite_grasp_agent import perception  # noqa: E402
    if not args.no_ask and not ask():
        print("用户取消，未取图")
        return 2

    if args.out:
        out_path = Path(args.out).expanduser()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        run = out_path.parent
    else:
        run = calib_store.new_run("head")
        out_path = run / "head_depth_imu.json"

    time.sleep(15.0)  # 铁律 1：静止 15 s
    img, depth, K = perception.grab_head()
    if depth is None:
        print("头相机深度取不到")
        return 1
    cv2.imwrite(str(run / "head_check.jpg"), img)

    step = 4
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(0, w, step), np.arange(0, h, step))
    z = depth[::step, ::step].astype(np.float64) / 1000.0
    m = (z > 0.3) & (z < 3.0)
    u, v, z = u[m], v[m], z[m]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    pts = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], 1)
    thresh = max(0.008, 0.012 * float(np.median(z)))
    pl = fit_plane(pts, thresh)
    if pl is None:
        print("地面拟合失败")
        return 1

    acc = grab_accel()
    acc_src = "ros:/camera/camera/accel/sample"
    if acc is None:
        print("ROS accel 话题没有数据，改读内核 IIO sysfs …")
        acc = grab_accel_iio()
        acc_src = "iio-sysfs"
    if acc is None:
        print("没收到 accel（ROS 话题与 IIO sysfs 都失败；见 SKILL §6.4 / 常见问题）")
        return 1
    a = acc.mean(0)
    raw_a = a.copy()
    # 2026-12-07 实测：内核 IIO 暴露的是 D435i IMU 芯片原始轴，X/Z 与相机光学系反向
    # （等价于绕 Y 转 180°）。不修正的话 angle(accel, 地面法向) 会算出 110°，
    # 看起来像"头相机装歪了"，其实是坐标系问题。修正后实测 1.9°。
    if acc_src == "iio-sysfs":
        a = np.diag([-1.0, 1.0, -1.0]) @ a
    an = a / np.linalg.norm(a)

    out = {"floor": {"normal_cam": pl["n"].tolist(), "d_m": pl["d"],
                     "height_m": abs(pl["d"]), "inliers": pl["count"],
                     "total": pl["total"], "rms_mm": pl["rms"] * 1000,
                     "thresh_mm": thresh * 1000},
           "accel": {"source": acc_src, "mean": a.tolist(),
                     "raw_mean": raw_a.tolist() if acc_src == "iio-sysfs" else None,
                     "frame_fix": "diag(-1,1,-1)（IIO 原始轴 → 相机系）" if acc_src == "iio-sysfs" else None,
                     "norm": float(np.linalg.norm(a)), "n": len(acc)},
           "angle_accel_floor_deg": float(np.degrees(np.arccos(
               np.clip(an @ pl["n"], -1, 1))))}
    print(f"地面: {pl['count']}/{pl['total']} inliers rms {pl['rms']*1000:.2f} mm, "
          f"相机离地 {abs(pl['d'])*1000:.1f} mm")
    print(f"accel({acc_src}): {np.round(a,3)} |a|={np.linalg.norm(a):.3f} n={len(acc)}")
    print(f"angle(accel, floor normal) = {out['angle_accel_floor_deg']:.2f} deg")

    cands = {}
    try:
        R, t = perception.head_extrinsics()
        cands["current"] = (R, t)
    except Exception as exc:  # noqa: BLE001
        print("current head_extrinsics 失败", exc)
    try:
        cands["cad+rgb"] = cand_from_urdf(CAD_URDF, RGB_OFFSET)
    except Exception as exc:  # noqa: BLE001
        print("CAD 候选失败", exc)

    for name, (R, t) in cands.items():
        up = R.T @ np.array([0, 0, 1.0])
        ang = math.degrees(math.acos(np.clip(up @ an, -1, 1)))
        nw = R @ pl["n"]
        dw = pl["d"] - nw @ t
        zfloor = -dw / nw[2]
        out[name] = {"t": t.round(6).tolist(), "up_cam": up.round(6).tolist(),
                     "angle_to_accel_deg": round(ang, 2),
                     "normal_world": nw.round(4).tolist(),
                     "floor_world_z_m": round(float(zfloor), 4)}
        print(f"{name:8s} angle_to_accel={ang:5.2f} deg  t={np.round(t,4)}  "
              f"world floor z={zfloor*1000:.0f} mm")

    json.dump(out, open(out_path, "w"), indent=1)
    print("saved", out_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
