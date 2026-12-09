#!/usr/bin/python3
"""把“指尖连线中心”换算成工具系横向偏移（纯函数，不碰 ROS / 不动臂）。

用户要求：侧抓居中的**瞄准点**从“爪体包围盒中心”改成“两指尖连线中心”。

`perception.gripper_center_px()` 返回两个不同的点：
    u/v         = 粉色爪体包围盒中心（爪体在这里，等价于 URDF 的 TCP/tip）
    u_aim/v_aim = 两指尖所在的线（包围盒上边缘）—— 夹爪伸下去真正夹到的位置

侧抓居中原本是相对 `Kin.fk()` 的 tip（= TCP，落在爪体中心），所以闭环总是停在
“tip 与指尖线”的固定几何差上（现场两块方块两次都停在 7.5 mm）。这里把这段几何差
用**姿态 + 标定内参 + 夹爪自身像素**算出来，没有任何可调常数：

    指尖线相对 tip 的像素差：du_px = u_aim − u_tip_px
    相机系横向位移：        dx_cam = du_px · z_tip / fx
    工具系 x 分量：         d_x = dx_cam · (R_tipᵀ · R_cam · e_x)_x
    真正的横向偏差：        lateral = lateral_wrt_tip − d_x

其中 `u_tip_px` 是把 tip 点投影到腕相机得到的像素，`e_x=(1,0,0)`。
"""
from __future__ import annotations

import numpy as np


def finger_line_offset(p_tip, R_tip, p_cam, R_cam, K, u_aim):
    """返回指尖连线中心相对 tip 的工具系 x 偏移（米）。

    参数
        p_tip, R_tip : FK 的 tip 位姿（世界系）
        p_cam, R_cam : FK 的腕相机位姿（世界系），列向量 = 相机轴在世界系的表示
        K            : 3×3 内参（只用 fx=K[0,0], cx=K[0,2]）
        u_aim        : 两指尖连线中心的像素 u
    返回 {"ok", "d_x_m", "dx_cam_m", "du_px", "u_tip_px", "z_m", "reason"}
    """
    out = {"ok": False, "d_x_m": None, "dx_cam_m": None, "du_px": None,
           "u_tip_px": None, "z_m": None, "reason": None}
    try:
        K = np.asarray(K, float)
        fx = float(K[0, 0])
        cx = float(K[0, 2])
        p_tip = np.asarray(p_tip, float).reshape(3)
        R_tip = np.asarray(R_tip, float).reshape(3, 3)
        p_cam = np.asarray(p_cam, float).reshape(3)
        R_cam = np.asarray(R_cam, float).reshape(3, 3)
        u_aim = float(u_aim)
    except (TypeError, ValueError) as exc:
        out["reason"] = f"入参无法解析：{exc}"
        return out
    if abs(fx) < 1e-9:
        out["reason"] = f"fx 异常（{fx}）"
        return out
    if not np.all(np.isfinite([u_aim, fx, cx])) or not np.all(np.isfinite(p_tip)):
        out["reason"] = "入参含 NaN/Inf"
        return out
    # tip 在相机系的位置（Z 向前为正）
    pc = R_cam.T @ (p_tip - p_cam)
    z = float(pc[2])
    out["z_m"] = z
    if z <= 1e-3:
        out["reason"] = f"tip 落在相机后方或贴着光心（z={z:.4f} m）"
        return out
    u_tip = fx * float(pc[0]) / z + cx
    du = u_aim - u_tip
    dx_cam = du * z / fx                    # 相机 x 方向的米数
    x_cam_in_tool = R_tip.T @ R_cam[:, 0]   # 相机 x 轴在工具系
    d_x = dx_cam * float(x_cam_in_tool[0])
    out.update({"ok": True, "d_x_m": float(d_x), "dx_cam_m": float(dx_cam),
                "du_px": float(du), "u_tip_px": float(u_tip)})
    return out


def lateral_wrt_finger_line(lateral_wrt_tip_mm, d_x_m):
    """lateral_wrt_tip 减去指尖线偏移 → 相对**指尖连线中心**的横向偏差（mm）。"""
    return float(lateral_wrt_tip_mm) - float(d_x_m) * 1000.0
