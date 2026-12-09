#!/usr/bin/env python3
"""把"手臂到哪了、夹爪什么姿态"画到头相机图上（无 GUI 版的 rviz）。

板子是 headless，开不了 rviz2；但姿态完全可以从 `/joint_states` + URDF 正解得到，
再把关键点/轴投影到头相机 RGB 图上，存成 png —— 图上能直接看出：
  * 手臂各关节在哪（骨架）
  * 夹爪开口轴是否水平（两指尖是否等高）→ 这正是"一侧指在目标上面"的判据
  * 接近轴指向（红）
  * 指尖与目标中心/边框的相对位置

用法（板端）：
    python3 -m lite_grasp_agent.overlay --out /root/grasp_runs/pose.png
    python3 -m lite_grasp_agent.overlay --out pose.png --target center.json  # 叠加目标框
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .perception import Kin, grab_head, head_extrinsics, K_WRIST  # noqa: F401

# 右臂的链（用于画骨架）
CHAIN = ["right_shoulder_pitch_link", "right_shoulder_roll_link", "right_shoulder_yaw_link",
         "right_elbow_pitch_link", "right_wrist_yaw_link", "right_wrist_roll_link",
         "right_wrist_pitch_link", "right_gripper_tip_middle_link"]
GAP = 0.083          # 两指全开间距


def _project(points_w, K, Rwc, twc, size):
    """世界点 → 像素；返回 (u, v, depth)，depth<=0 表示在相机后面。"""
    h, w = size
    pc = (Rwc.T @ (np.asarray(points_w).T - twc.reshape(3, 1))).T   # world -> camera
    z = pc[:, 2]
    safe = np.where(np.abs(z) < 1e-6, 1e-6, z)
    u = K[0, 0] * pc[:, 0] / safe + K[0, 2]
    v = K[1, 1] * pc[:, 1] / safe + K[1, 2]
    return np.column_stack([u, v]), z


def render(qr, image=None, K=None, targets=None, out=None, title_extra=""):
    """画一帧：手臂骨架 + 夹爪三轴 + 指尖 + 目标框。返回 (out_path, info)。"""
    import cv2

    if image is None or K is None:
        img, _depth, Kc = grab_head()
        image = img if image is None else image
        K = Kc
    img = image.copy()
    h, w = img.shape[:2]
    kin = Kin()
    Rwc, twc = head_extrinsics()

    pts, names = [], []
    for f in CHAIN:
        try:
            p, _ = kin.fk(qr, f)
        except Exception:  # noqa: BLE001
            continue
        pts.append(p)
        names.append(f.replace("right_", "").replace("_link", ""))
    tip, R_tip = kin.fk(qr)
    open_x = R_tip[:, 0]
    approach = R_tip[:, 2]
    left_tip = tip + open_x * (GAP / 2)
    right_tip = tip - open_x * (GAP / 2)

    all_pts = np.array(pts + [left_tip, right_tip, tip + approach * 0.08])
    uv, z = _project(all_pts, K, Rwc, twc, (h, w))
    n = len(pts)

    for i in range(n - 1):
        if z[i] > 0 and z[i + 1] > 0:
            cv2.line(img, tuple(np.int32(uv[i])), tuple(np.int32(uv[i + 1])), (255, 128, 0), 2)
    for i in range(n):
        if z[i] > 0:
            cv2.circle(img, tuple(np.int32(uv[i])), 3, (255, 128, 0), -1)
            cv2.putText(img, names[i][:12], tuple(np.int32(uv[i] + [4, -4])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 200, 0), 1)

    # 开口轴（绿）+ 两指尖（白圈）：等高与否一眼能看出
    iu_l, iu_r = uv[n], uv[n + 1]
    if z[n] > 0 and z[n + 1] > 0:
        cv2.line(img, tuple(np.int32(iu_l)), tuple(np.int32(iu_r)), (0, 255, 0), 2)
        cv2.circle(img, tuple(np.int32(iu_l)), 7, (255, 255, 255), 2)
        cv2.circle(img, tuple(np.int32(iu_r)), 7, (255, 255, 255), 2)
    # 接近轴（红）
    if z[n + 2] > 0:
        cv2.arrowedLine(img, tuple(np.int32(uv[n - 1])), tuple(np.int32(uv[n + 2])),
                        (0, 0, 255), 2, tipLength=0.25)

    info = {"tip_world": [round(float(v), 4) for v in tip],
            "opening_axis": [round(float(v), 4) for v in open_x],
            "approach": [round(float(v), 4) for v in approach],
            "pad_height_diff_mm": round(abs(float(open_x[2])) * GAP * 1000, 2),
            "tip_px": [int(round(uv[n - 1][0])), int(round(uv[n - 1][1]))] if z[n - 1] > 0 else None}

    # 目标框（可选）
    if targets:
        for i, t in enumerate(targets if isinstance(targets, list) else [targets]):
            b = t.get("bbox_px")
            if b:
                x0, y0, bw, bh = [int(v) for v in b]
                cv2.rectangle(img, (x0, y0), (x0 + bw, y0 + bh), (0, 0, 255), 1)
                cv2.putText(img, f"obj{i}", (x0, max(12, y0 - 3)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)

    txt = (f"tip=({tip[0]:.3f},{tip[1]:.3f},{tip[2]:.3f})  "
           f"pad_dz={info['pad_height_diff_mm']:.1f}mm  "
           f"approach_z={approach[2]:+.2f} {title_extra}")
    cv2.putText(img, txt, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)

    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), img)
        info["out"] = str(out)
    return info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/root/grasp_runs/pose.png")
    ap.add_argument("--target", default=None, help="目标 json（含 bbox_px）")
    ap.add_argument("--q", default=None, help="直接给 7 个关节角（默认从运动服务读当前实测）")
    a = ap.parse_args()
    if a.q:
        qr = json.loads(a.q)
    else:
        from . import pipeline as P
        st = P.state()
        qr = st["right"]
    tg = None
    if a.target:
        tg = json.loads(Path(a.target).read_text())
    info = render(qr, targets=tg, out=a.out)
    print(json.dumps(info, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
