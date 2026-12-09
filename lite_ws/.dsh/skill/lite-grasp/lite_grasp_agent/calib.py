"""ArUco 标定板工具：板模型、检测、位姿解算、手眼标定。

板模型不假设生成器，直接从"深度 + 角点"量出物理尺寸：
  marker_mm  单块 marker 边长
  pitch_mm   相邻格点中心距（= marker 边长 + 间隙）
  layout     {id: (col, row)}  —— 板坐标系：原点=格点(0,0)的 marker 中心，
             x 沿 +col，y 沿 +row，z 为板法向（朝相机侧）
"""
from __future__ import annotations

import json
import math
import os

import numpy as np
import cv2

from . import paths as _paths

BOARD_JSON_DEFAULT = str(_paths.out_dir() / "board.json")


# --------------------------------------------------------------------- 板模型
class Board:
    def __init__(self, path=BOARD_JSON_DEFAULT):
        d = json.load(open(path))
        self.dict_id = int(d.get("dict", cv2.aruco.DICT_5X5_100))
        self.marker_m = float(d["marker_mm"]) / 1000.0
        # 两种板：等间距 ArUco 网格（pitch_mm）或 ChArUco（square_mm，格边长）
        self.kind = d.get("kind", "grid")
        self.pitch_m = float(d.get("pitch_mm", d.get("square_mm", 0.03))) / 1000.0
        self.square_m = float(d.get("square_mm", self.pitch_m * 1000)) / 1000.0
        self.ydown = bool(d.get("ydown", True))
        self.layout = {int(k): tuple(v) for k, v in d["layout"].items()}
        # 斜放 （diamond）板：角点不在 ±half 方形上，而是沿格矢方向、半径 corner_radius_mm
        # corner_quad 给出 cv2.aruco 角点顺序下的单位方向（已含镜像），乘 corner_radius_mm
        self.corner_m = (float(d["corner_radius_mm"]) / 1000.0) if "corner_radius_mm" in d else None
        self.corner_quad = d.get("corner_quad")
        self.raw = d

    # marker 中心的板坐标
    def center_of(self, mid):
        c, r = self.layout[mid]
        return np.array([c * self.pitch_m, r * self.pitch_m, 0.0])

    def object_points(self, ids):
        """返回 (N*4, 3) 的角点板坐标 + (N,3) 的 marker 中心。

        角点顺序与 cv2.aruco 返回一致（TL,TR,BR,BL；板坐标里 y 是否向下由
        board.json 的 ydown 决定，ChArUco 实测为 ydown=False）。
        """
        half = self.marker_m / 2.0
        ydown = self.ydown
        quads, cents, used = [], [], []
        for mid in ids:
            mid = int(mid)
            if mid not in self.layout:
                continue
            c = self.center_of(mid)
            if self.corner_quad is not None and self.corner_m is not None:
                quad = [[dx * self.corner_m, dy * self.corner_m] for dx, dy in self.corner_quad]
            elif ydown:
                quad = [[-half, -half], [half, -half], [half, half], [-half, half]]
            else:
                quad = [[-half, half], [half, half], [half, -half], [-half, -half]]
            quads.append(np.array([[c[0] + dx, c[1] + dy, 0.0] for dx, dy in quad]))
            cents.append(c)
            used.append(mid)
        if not quads:
            return np.zeros((0, 3)), np.zeros((0, 3)), []
        return np.vstack(quads).astype(np.float64), np.array(cents), used


# --------------------------------------------------------------------- 检测
def make_params(refine=True):
    D = cv2.aruco
    p = (D.DetectorParameters_create() if hasattr(D, "DetectorParameters_create")
         else D.DetectorParameters())
    if refine:
        p.cornerRefinementMethod = D.CORNER_REFINE_SUBPIX
    return p


def detect(gray_or_bgr, board: Board, params=None):
    img = gray_or_bgr
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    d = cv2.aruco.getPredefinedDictionary(board.dict_id)
    corners, ids, _ = cv2.aruco.detectMarkers(img, d, parameters=params or make_params())
    if ids is None:
        return np.zeros((0, 1, 4, 2), np.float32), []
    return corners, [int(i) for i in ids.flatten()]


# --------------------------------------------------------------------- 位姿
def solve_board_pose(board: Board, corners, ids, K, D):
    """板在相机系里的位姿 (R, t) + 重投影 rms（像素）。"""
    obj, _, used = board.object_points(ids)
    if len(used) < 3:
        return None
    by_id = {int(i): c.reshape(4, 2) for c, i in zip(corners, ids)}
    img_pts = np.vstack([by_id[i] for i in used]).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img_pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_pts) ** 2, axis=1))))
    R, _ = cv2.Rodrigues(rvec)
    return {"R": R, "t": tvec.reshape(3), "rms_px": rms,
            "n_markers": len(used), "ids": used}


# --------------------------------------------------------------------- 手眼
def handeye_base(R_wrist_i, t_wrist_i, R_cam_board_i, t_cam_board_i, method=None):
    """cv2.calibrateHandEye：求相机在腕关节坐标系里的位姿 (R, t)。

    输入：每个位姿 i 的 T_world_wrist（基座→腕）与 T_cam_board（相机→板）。
    返回 R_cam2wrist, t_cam2wrist：相机坐标系在腕坐标系中的表达，
    即 URDF 里 *_wrist_camera_joint 的 xyz/rpy。
    """
    D = cv2
    m = method if method is not None else getattr(D, "CALIB_HAND_EYE_TSAI", 0)
    Rg = [np.asarray(r, float) for r in R_wrist_i]
    tg = [np.asarray(t, float).reshape(3, 1) for t in t_wrist_i]
    Rc = [np.asarray(r, float) for r in R_cam_board_i]
    tc = [np.asarray(t, float).reshape(3, 1) for t in t_cam_board_i]
    R, t = D.calibrateHandEye(Rg, tg, Rc, tc, method=m)
    return np.asarray(R), np.asarray(t).reshape(3)


# --------------------------------------------------------------------- 与 URDF 互转
def R_to_rpy(R):
    """旋转矩阵 → URDF 约定 rpy（固定轴 XYZ，即 R = Rz*Ry*Rx）。"""
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-9:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    return np.array([rx, ry, rz])


def rpy_to_R(rpy):
    rx, ry, rz = [float(v) for v in rpy]
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx
