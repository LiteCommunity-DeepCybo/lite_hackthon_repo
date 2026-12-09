#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
从本机 Lite 双臂 URDF 生成 RoboTwin 2.0 embodiment 资产包。

产出（默认 /root/lite_ws/robotwin_lite/lite-arm/）：
    config.yml                 RoboTwin embodiment 配置
    curobo_left_tmp.yml        左臂 cuRobo 规划配置模板
    curobo_right_tmp.yml       右臂 cuRobo 规划配置模板
    collision.yml              碰撞球近似（两臂 + 躯干 + 相机）
    urdf/lite_000_asm.urdf     mesh 路径改成相对路径、惯性参数换成合理估计
    urdf/meshes/*.stl          URDF 引用的全部 mesh
    srdf/lite_arm.srdf         mplib / MoveIt 语义信息

必须用系统 python（有 numpy / pinocchio / yaml）：
    /usr/bin/python3 scripts/gen_robotwin_embodiment.py

设计原则（重要）：
  * 所有从 URDF 能确定推出的量（link/joint 名、碰撞球、arm_joints、夹爪映射、
    delta_matrix 的理论值）都实算，不猜。
  * 需要在 RoboTwin 仿真里标定的量（global_trans_matrix、robot_pose 的最终值）
    给理论初值并在 README 里标红，不假装已验证。
"""
import os
import re
import json
import struct
import shutil
import argparse
import xml.etree.ElementTree as ET
from collections import OrderedDict

import numpy as np

# --------------------------------------------------------------------------------------
# 输入源
# --------------------------------------------------------------------------------------
URDF_SRC = "/root/lite_ws/lite_description20261120/lite_description20261117/lite_000_asm20261117.urdf"
MESH_DIRS = [
    "/root/lite_ws/src/lite_motor_controller/lite_description/meshes",   # 大小臂 visual .stl
    "/root/lite_ws/lite_description20261120/lite_description20261117/meshes",  # 头相机/腕相机/指头/world_root
]

ROBOT_NAME = "lite-arm"
EMBODIMENT_PATH_PREFIX = "${ASSETS_PATH}/assets/embodiments/lite-arm"

# --------------------------------------------------------------------------------------
# 机器人结构（由 URDF 校验后填入，见下方 build 时的断言）
# --------------------------------------------------------------------------------------
ARMS = {
    "left": {
        "joints": ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
                   "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"],
        "links": ["left_shoulder_pitch_link", "left_shoulder_roll_link", "left_shoulder_yaw_link",
                  "left_elbow_pitch_link", "left_wrist_yaw_motor_link", "left_wrist_roll_link",
                  "left_wrist_pitch_link"],
        "ee_link": "left_gripper_tip_middle_link",
        "ee_joint": "left_gripper_tip_middle_joint",
        "gripper": "left_gripper",
        "gripper_mimic": "left_gripper_passive_joint",
        "finger_links": ["left_gripper_finger_left_link", "left_gripper_finger_right_link"],
        "camera_link": "left_wrist_camera_link",
        # 观察位（AGENTS.md §9.1 实测净空验证过）
        # 实际观察位（lite_grasp_agent/pipeline.LEFT_QDEMO，实机确认）
        "homestate": [0.608, -0.5397, -0.1657, -2.0106, 0.8944, -0.0419, 0.0052],
    },
    "right": {
        "joints": ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
                   "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"],
        "links": ["right_shoulder_pitch_link", "right_shoulder_roll_link", "right_shoulder_yaw_link",
                  "right_elbow_pitch_link", "right_wrist_yaw_motor_link",
                  "right_wrist_roll_motor_link", "right_wrist_pitch_link"],
        "ee_link": "right_gripper_tip_middle_link",
        "ee_joint": "right_gripper_tip_middle_joint",
        "gripper": "right_gripper",
        "gripper_mimic": "right_gripper_passive_joint",
        "finger_links": ["right_gripper_finger_left_link", "right_gripper_finger_right_link"],
        "camera_link": "right_wrist_camera_link",
        # 实际观察位（pipeline.QDEMO，实机确认）
        "homestate": [0.5296, 0.3572, 0.3502, 2.0107, -0.7921, -0.1285, 0.0654],
    },
}

BASE_LINK = "world_root"
HEAD_CAMERA_LINK = "head_camera_link"
GRIPPER_OPEN = 0.047          # 单个 prismatic 指行程 (m)，总开口 = 2x = 94 mm
GRIPPER_CLOSE = 0.0

# 夹爪中心相对 ee_link 的偏移（RoboTwin 硬编码项 0.12 - gripper_bias 要等于 0）
GRIPPER_BIAS = 0.12

# 腕相机：从 URDF 的 *_wrist_camera_link 坐标系 -> SAPIEN 相机光学坐标系（x=forward,y=left,z=up）
# 依据（真机实拍 + FK 交叉验证）：
#     link +z 与"相机->夹爪尖"方向夹角仅 15.1°（+x 为 90.4°、+y 为 74.9°）-> +z 是光轴
#     up 取 -link_y：世界 z 分量 +0.77（正立）；取 +link_y 会倒置
#     真机左腕图里左臂自夹爪在画面底部、右臂夹爪在右上；右腕图里左臂在左侧 —— 两侧对称吻合
#   用法：cam_world_pose = link_world_pose * R_LINK_CAMERA
R_LINK_CAMERA = [[0.0, 0.0, 1.0],
                 [-1.0, 0.0, 0.0],
                 [0.0, -1.0, 0.0]]

# 现场实测桌面高度（AGENTS.md: z_table 0.4425）。RoboTwin 场景桌面固定 0.74。
TABLE_Z_FIELD = 0.4425
TABLE_Z_ROBOTWIN = 0.74


# --------------------------------------------------------------------------------------
# 小工具
# --------------------------------------------------------------------------------------
def rpy_to_R(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def parse_vec(s, default):
    if s is None:
        return np.array(default, dtype=float)
    return np.array([float(x) for x in s.replace(",", " ").split()], dtype=float)


def fmt(v, nd=6):
    return float(f"{float(v):.{nd}f}")


# --------------------------------------------------------------------------------------
# STL 解析（binary + ascii）
# --------------------------------------------------------------------------------------
def load_stl_vertices(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data) and n > 0:
            arr = np.frombuffer(data[84:84 + 50 * n], dtype=np.uint8).reshape(n, 50)
            tri = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
            return tri.reshape(-1, 3)
    # ascii
    verts = []
    for line in data.decode("ascii", "ignore").splitlines():
        line = line.strip()
        if line.startswith("vertex"):
            parts = line.split()
            if len(parts) >= 4:
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if not verts:
        raise ValueError(f"无法解析 STL: {path}")
    return np.array(verts, dtype=np.float64)


def find_mesh(filename):
    """按 URDF 里的 filename 在候选目录里找（大小写容错）。"""
    base = os.path.basename(filename)
    for d in MESH_DIRS:
        cand = os.path.join(d, base)
        if os.path.exists(cand):
            return cand
    low = base.lower()
    for d in MESH_DIRS:
        if not os.path.isdir(d):
            continue
        for f in os.listdir(d):
            if f.lower() == low:
                return os.path.join(d, f)
    raise FileNotFoundError(f"找不到 mesh: {filename}")


# --------------------------------------------------------------------------------------
# 碰撞球生成
# --------------------------------------------------------------------------------------
def spheres_for_cylinder(length, radius, R, t, max_n=20, tol=0.004):
    """
    沿圆柱局部 z 轴布球。球半径 = 圆柱半径。
    球心间距按"表面中段凹陷 <= tol"定：sqrt(r^2+(dz/2)^2) <= r+tol
    （cuRobo 还会再加 collision_sphere_buffer，这里先按裸几何做到位）
    """
    length = float(length); radius = float(radius)
    if radius > 1e-6:
        dz = 2.0 * np.sqrt(max(1e-12, 2.0 * radius * tol + tol * tol))
        n = int(np.ceil(length / dz)) + 1
    else:
        n = 2
    n = max(2, min(n, max_n))
    zs = np.linspace(-length / 2.0, length / 2.0, n)
    out = []
    for z in zs:
        c = R @ np.array([0.0, 0.0, z]) + t
        out.append({"center": [fmt(c[0]), fmt(c[1]), fmt(c[2])],
                    "radius": fmt(radius)})
    return out


def spheres_for_box(size, R, t, n_per_axis=3):
    """
    盒子用 n x n x n 个球覆盖，球半径 = 单元半对角线。
    这样每个单元完全被自己的球包住（角落不漏），代价是球会稍微外伸。
    """
    sx, sy, sz = [float(x) for x in size.replace(",", " ").split()]
    nx = ny = nz = n_per_axis
    ux, uy, uz = sx / nx, sy / ny, sz / nz
    r = 0.5 * float(np.sqrt(ux * ux + uy * uy + uz * uz))
    out = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                x = -sx / 2 + sx * (i + 0.5) / nx
                y = -sy / 2 + sy * (j + 0.5) / ny
                z = -sz / 2 + sz * (k + 0.5) / nz
                c = R @ np.array([x, y, z]) + t
                out.append({"center": [fmt(c[0]), fmt(c[1]), fmt(c[2])],
                            "radius": fmt(r)})
    return out


def spheres_for_mesh(path, R, t, voxel=0.03, max_n=12, pad=0.003):
    """
    网格 → 球：体素法（不是主轴 PCA）。
    STL 里的网格常常是弯的（比如柔性手指是 L 形），单轴 PCA 会在拐角处漏。
    做法：按 voxel 划分非空体素，每个体素放一个球，球心 = 该体素顶点质心，
    半径 = 该体素顶点到球心的最大距离 + pad，保证不漏顶点；球数超限就放大体素。
    """
    V = load_stl_vertices(path)
    V = V @ R.T + t
    lo = V.min(axis=0)
    hi = V.max(axis=0)
    ext = np.maximum(hi - lo, 1e-6)

    v = float(voxel)
    for _ in range(12):
        n = np.maximum(1, np.round(ext / v).astype(int))
        if np.prod(n) <= max_n * 4:
            break
        v *= 1.25

    # 体素索引（hi 边界归到最后一格）
    idx = np.floor((V - lo) / v).astype(int)
    idx = np.clip(idx, 0, n - 1)
    keys = idx[:, 0] * (n[1] * n[2]) + idx[:, 1] * n[2] + idx[:, 2]
    out = []
    for key in np.unique(keys):
        m = keys == key
        seg = V[m]
        c = seg.mean(axis=0)
        r = float(np.max(np.linalg.norm(seg - c, axis=1))) + pad
        out.append({"center": [fmt(c[0]), fmt(c[1]), fmt(c[2])], "radius": fmt(r)})

    # 超过 max_n 就按半径合并（保留半径最大的若干球，保证主体覆盖）
    if len(out) > max_n:
        out.sort(key=lambda s: -s["radius"])
        keep = out[:max_n]
        rest = out[max_n:]
        # 剩下的球把半径摊到最近的保留球上，避免漏掉
        for s in rest:
            c = np.array(s["center"]); rr = s["radius"]
            d = [np.linalg.norm(c - np.array(k["center"])) + k["radius"] for k in keep]
            j = int(np.argmin(d))
            need = float(np.linalg.norm(c - np.array(keep[j]["center"])) + rr)
            keep[j]["radius"] = fmt(max(keep[j]["radius"], need))
        out = keep
    return out


def build_collision_spheres(urdf_root):
    """返回 OrderedDict: link -> [sphere...]"""
    res = OrderedDict()
    for link in urdf_root.findall("link"):
        name = link.get("name")
        cols = link.findall("collision")
        if not cols:
            continue
        sph = []
        for col in cols:
            org = col.find("origin")
            xyz = parse_vec(org.get("xyz") if org is not None else None, [0, 0, 0])
            rpy = parse_vec(org.get("rpy") if org is not None else None, [0, 0, 0])
            R = rpy_to_R(*rpy)
            geo = col.find("geometry")
            if geo is None:
                continue
            for ch in list(geo):
                if ch.tag == "cylinder":
                    sph += spheres_for_cylinder(ch.get("length"), ch.get("radius"), R, xyz)
                elif ch.tag == "box":
                    sph += spheres_for_box(ch.get("size"), R, xyz)
                elif ch.tag == "sphere":
                    c = xyz
                    sph.append({"center": [fmt(c[0]), fmt(c[1]), fmt(c[2])],
                                "radius": fmt(float(ch.get("radius")))})
                elif ch.tag == "mesh":
                    p = find_mesh(ch.get("filename"))
                    sph += spheres_for_mesh(p, R, xyz)
        if sph:
            res[name] = sph
    return res


# --------------------------------------------------------------------------------------
# URDF 重写：相对 mesh 路径 + 合理惯性
# --------------------------------------------------------------------------------------
def volume_of_geometry(geo):
    """粗略体积估计（m^3），用于按密度估质量。"""
    if geo is None:
        return 1e-5
    for ch in list(geo):
        if ch.tag == "cylinder":
            L = float(ch.get("length")); r = float(ch.get("radius"))
            return np.pi * r * r * L
        if ch.tag == "box":
            sx, sy, sz = [float(x) for x in ch.get("size").split()]
            return sx * sy * sz
        if ch.tag == "sphere":
            r = float(ch.get("radius"))
            return 4.0 / 3.0 * np.pi * r ** 3
        if ch.tag == "mesh":
            try:
                V = load_stl_vertices(find_mesh(ch.get("filename")))
                # 用包围盒 * 0.35 当实体体积（网格常是外壳）
                ext = V.max(axis=0) - V.min(axis=0)
                return float(np.prod(ext)) * 0.35
            except Exception:
                return 1e-4
    return 1e-5


def rewrite_urdf(urdf_src, out_urdf, mesh_out_dir, rho=900.0, log=None):
    """复制 mesh、把 package:// 改成 meshes/xxx、按体积重算惯性。"""
    os.makedirs(mesh_out_dir, exist_ok=True)
    os.makedirs(os.path.dirname(out_urdf), exist_ok=True)

    tree = ET.parse(urdf_src)
    root = tree.getroot()

    copied = set()
    mass_report = []
    for link in root.findall("link"):
        # mesh 路径 + 收集文件
        for tag in ("visual", "collision"):
            for el in link.findall(tag):
                geo = el.find("geometry")
                if geo is None:
                    continue
                m = geo.find("mesh")
                if m is None:
                    continue
                fn = m.get("filename")
                base = os.path.basename(fn)
                if base not in copied:
                    src = find_mesh(fn)
                    shutil.copy2(src, os.path.join(mesh_out_dir, base))
                    copied.add(base)
                m.set("filename", f"meshes/{base}")

        # 惯性：体积 * 密度，重算对角惯量
        inertial = link.find("inertial")
        if inertial is not None:
            col = link.find("collision")
            vol = volume_of_geometry(col.find("geometry") if col is not None else None) \
                if col is not None else 1e-4
            mass = max(0.05, vol * rho)
            if link.get("name") == BASE_LINK:
                mass = max(mass, 3.0)     # 底座/躯干，别太轻
            mi = inertial.find("mass")
            if mi is None:
                mi = ET.SubElement(inertial, "mass")
            mi.set("value", f"{mass:.6f}")
            inertia = inertial.find("inertia")
            if inertia is None:
                inertia = ET.SubElement(inertial, "inertia")
            # 实心长方体近似：I = m/12 * (a^2+b^2)
            ext = np.array([0.08, 0.08, 0.08])
            if col is not None:
                geo = col.find("geometry")
                if geo is not None:
                    for ch in list(geo):
                        if ch.tag == "cylinder":
                            r = float(ch.get("radius")); L = float(ch.get("length"))
                            ext = np.array([2 * r, 2 * r, L])
                        elif ch.tag == "box":
                            ext = np.array([float(x) for x in ch.get("size").split()])
            ixx = mass / 12.0 * (ext[1] ** 2 + ext[2] ** 2)
            iyy = mass / 12.0 * (ext[0] ** 2 + ext[2] ** 2)
            izz = mass / 12.0 * (ext[0] ** 2 + ext[1] ** 2)
            for k, v in (("ixx", ixx), ("ixy", 0.0), ("ixz", 0.0),
                         ("iyy", iyy), ("iyz", 0.0), ("izz", izz)):
                inertia.set(k, f"{v:.9e}")
            mass_report.append((link.get("name"), round(mass, 4)))

    tree.write(out_urdf, encoding="utf-8", xml_declaration=True)
    if log is not None:
        log["mass_estimates"] = mass_report
        log["meshes_copied"] = sorted(copied)
    return sorted(copied), mass_report


# --------------------------------------------------------------------------------------
# 夹爪坐标系 → delta_matrix
# --------------------------------------------------------------------------------------
def gripper_frame_delta(urdf_root, arm):
    """
    gripper frame 约定（RoboTwin 文档 5.4）：
        x = 接近方向（腕 → 夹爪中心）
        y = 开合方向（URDF 里两指 prismatic 的轴向，即 wrist_pitch 的 y）
        z = 右手系
    link 系下的三轴 -> R_link_from_gripper；delta = R^T = {ee}_Rotation_{reference}。
    """
    a = ARMS[arm]
    ee_joint = None
    wrist_link = None
    xyz = rpy = None
    for j in urdf_root.findall("joint"):
        if j.get("name") == a["ee_joint"]:
            ee_joint = j
            wrist_link = j.find("parent").get("link")
            org = j.find("origin")
            xyz = parse_vec(org.get("xyz"), [0, 0, 0])
            rpy = parse_vec(org.get("rpy"), [0, 0, 0])
            break
    if ee_joint is None:
        raise RuntimeError(f"URDF 里找不到 {a['ee_joint']}")
    R = rpy_to_R(*rpy)
    t = xyz
    # link 系下的接近方向 = R^T @ t ；开合方向 = R^T @ y_wrist
    x = R.T @ t
    d = float(np.linalg.norm(x))
    if d < 1e-9:
        raise RuntimeError("ee joint origin 平移为 0，无法定义接近方向")
    x = x / d
    y0 = R.T @ np.array([0.0, 1.0, 0.0])
    y = y0 - (y0 @ x) * x
    if np.linalg.norm(y) < 1e-6:
        # 退化：开合方向与接近方向平行，换用 z_wrist
        y0 = R.T @ np.array([0.0, 0.0, 1.0])
        y = y0 - (y0 @ x) * x
    y = y / np.linalg.norm(y)
    z = np.cross(x, y)
    R_link_from_gripper = np.column_stack([x, y, z])
    delta = R_link_from_gripper.T
    return {
        "wrist_link": wrist_link,
        "wrist_to_gripper_center_m": fmt(d),
        "R_link_from_gripper": np.round(R_link_from_gripper, 6).tolist(),
        "delta_matrix": np.round(delta, 6).tolist(),
    }


# --------------------------------------------------------------------------------------
# 各配置文件生成
# --------------------------------------------------------------------------------------
def write_collision_yml(spheres, out_path):
    lines = ["collision_spheres:"]
    for link, sph in spheres.items():
        lines.append(f"    {link}:")
        for s in sph:
            c = s["center"]
            lines.append(f'        - "center": [{c[0]}, {c[1]}, {c[2]}]')
            lines.append(f'          "radius": {s["radius"]}')
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")


def write_curobo_yml(arm, out_path, delta_info, spheres):
    a = ARMS[arm]
    joints = a["joints"] + [a["gripper"], a["gripper_mimic"]]
    have = set(spheres)
    # 碰撞 link：本臂 7 段 + 指尖 + 两指 + 腕相机 + 躯干 + 头相机
    # 只保留 URDF 里真有碰撞几何的 link（肘部转接件/指尖虚拟点没有 collision 体）
    collision_links = [ln for ln in
                       ([BASE_LINK] + a["links"] + a["finger_links"] +
                        [a["ee_link"], a["camera_link"], HEAD_CAMERA_LINK])
                       if ln in have]
    dropped = [ln for ln in
               ([BASE_LINK] + a["links"] + a["finger_links"] +
                [a["ee_link"], a["camera_link"], HEAD_CAMERA_LINK])
               if ln not in have]
    # 自碰撞忽略：相邻段 + 同段并行分支
    ignore = {}
    chain = [BASE_LINK] + a["links"]
    for i in range(len(chain)):
        nxt = []
        if i + 1 < len(chain):
            nxt.append(chain[i + 1])
        if nxt:
            ignore[chain[i]] = nxt
    # wrist_pitch 与它的所有子件（指头、tip、相机）互相不检查（同刚体/相邻）
    ignore.setdefault(a["links"][-1], [])
    ignore[a["links"][-1]] += [a["ee_link"], a["camera_link"]] + a["finger_links"]
    ignore.setdefault(a["finger_links"][0], [])
    ignore[a["finger_links"][0]] += [a["finger_links"][1], a["ee_link"]]
    ignore.setdefault(a["finger_links"][1], [])
    ignore[a["finger_links"][1]] += [a["ee_link"]]
    # 头相机与躯干相邻
    ignore.setdefault(BASE_LINK, [])
    ignore[BASE_LINK] += [HEAD_CAMERA_LINK]
    # 过滤到"两侧都有碰撞球"的 link 对（cuRobo 只认 collision_link_names 内的 link）
    cleaned = {}
    for k, vs in ignore.items():
        if k not in have:
            continue
        keep = [v for v in vs if v in have]
        if keep:
            cleaned[k] = keep
    ignore = cleaned

    def fmt_dict(d, indent=8, lead=6):
        pad = " " * indent
        items = []
        for k, v in d.items():
            vs = ", ".join(f'"{x}"' for x in v)
            items.append(f'{pad}"{k}": [{vs}]')
        return " " * lead + "{\n" + ",\n".join(items) + "\n" + " " * lead + "}"

    def fmt_val_dict(d, val="0.00", indent=8, lead=6):
        pad = " " * indent
        items = [f'{pad}"{k}": {val}' for k in d]
        return " " * lead + "{\n" + ",\n".join(items) + "\n" + " " * lead + "}"

    buf = f"""robot_cfg:
  kinematics:
    use_usd_kinematics: False
    # usd_path: "FILL_THIS"
    # usd_robot_root: "/robot"
    # isaac_usd_path: ""
    # usd_flip_joints: {{}}
    # usd_flip_joint_limits: []
    urdf_path: {EMBODIMENT_PATH_PREFIX}/urdf/lite_000_asm_20261117.urdf
    asset_root_path: null

    base_link: "{BASE_LINK}"
    ee_link: "{a['ee_link']}"
    collision_link_names:
"""
    for ln in collision_links:
        buf += f'      - "{ln}"\n'
    buf += f"""    collision_spheres: {EMBODIMENT_PATH_PREFIX}/collision.yml
    collision_sphere_buffer: 0.004
    extra_collision_spheres: {{}}
    use_global_cumul: True
    self_collision_ignore:
"""
    buf += fmt_dict(ignore) + "\n"
    buf += "    self_collision_buffer:\n"
    buf += fmt_val_dict(collision_links) + "\n"

    buf += "    mesh_link_names:\n"
    for ln in collision_links:
        buf += f'      - "{ln}"\n'

    # 另一条臂：锁在 homestate，不进 cspace、不进碰撞，保证 cuRobo 能建树
    other = "right" if arm == "left" else "left"
    o = ARMS[other]
    lock = {}
    for jn, val in zip(o["joints"], o["homestate"]):
        lock[jn] = fmt(val, 5)
    lock[o["gripper"]] = fmt(GRIPPER_OPEN, 4)
    lock[o["gripper_mimic"]] = fmt(GRIPPER_OPEN, 4)
    lock_str = ", ".join(f'"{k}": {v}' for k, v in lock.items())
    buf += f'    lock_joints: {{{lock_str}}}\n'
    buf += "    extra_links: null\n\n"

    buf += "    cspace:\n      joint_names: [\n"
    for jn in joints:
        buf += f'        "{jn}",\n'
    buf = buf.rstrip(",\n") + "\n      ]\n"

    retract = [fmt(v, 5) for v in a["homestate"]] + [fmt(GRIPPER_OPEN, 4), fmt(GRIPPER_OPEN, 4)]
    buf += f"      retract_config: [{', '.join(str(x) for x in retract)}]\n"
    buf += "      null_space_weight: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]\n"
    buf += "      cspace_distance_weight: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]\n"
    buf += "      max_jerk: 100.0\n      max_acceleration: 3.0\n"
    buf += "planner:\n  # base_link 就是 world_root，无需平移补偿\n  frame_bias: [0.0, 0.0, 0.0]\n"
    with open(out_path, "w") as f:
        f.write(buf)


def write_config_yml(out_path, delta_infos, robot_pose, head_cam):
    left, right = ARMS["left"], ARMS["right"]
    dl = delta_infos["left"]["delta_matrix"]
    dr = delta_infos["right"]["delta_matrix"]

    def mat(m):
        return "[" + ", ".join("[" + ", ".join(f"{v:.6f}" for v in row) + "]" for row in m) + "]"

    buf = f"""urdf_path: "./urdf/lite_000_asm_20261117.urdf"
srdf_path: "./srdf/lite_arm.srdf"
joint_stiffness: 1000
joint_damping: 200
gripper_stiffness: 1000
gripper_damping: 200
move_group: ["{left['ee_link']}", "{right['ee_link']}"]
ee_joints: ["{left['ee_joint']}", "{right['ee_joint']}"]
arm_joints_name: [{left['joints']}, {right['joints']}]
gripper_name:
  - base: "{left['gripper']}"
    mimic: [["{left['gripper_mimic']}", 1.0, 0.0]]
  - base: "{right['gripper']}"
    mimic: [["{right['gripper_mimic']}", 1.0, 0.0]]
gripper_bias: {GRIPPER_BIAS}
gripper_scale: [{GRIPPER_CLOSE}, {GRIPPER_OPEN}]
homestate: [{left['homestate']}, {right['homestate']}]
# delta_matrix 由 URDF 夹爪坐标系推出：ee_Rotation_reference
delta_matrix: {mat(dl)}
global_trans_matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
robot_pose: [[{robot_pose[0]}, {robot_pose[1]}, {robot_pose[2]}, {robot_pose[3]}, {robot_pose[4]}, {robot_pose[5]}, {robot_pose[6]}]]
planner: "curobo"
dual_arm: True
rotate_lim: [0, 1]
grasp_perfect_direction: ['front_right', 'front_left']
static_camera_list:
- name: head_camera
  type: D435
  position:
  - {head_cam['position'][0]}
  - {head_cam['position'][1]}
  - {head_cam['position'][2]}
  forward:
  - {head_cam['forward'][0]}
  - {head_cam['forward'][1]}
  - {head_cam['forward'][2]}
  left:
  - {head_cam['left'][0]}
  - {head_cam['left'][1]}
  - {head_cam['left'][2]}
"""
    with open(out_path, "w") as f:
        f.write(buf)


def write_srdf(out_path):
    l, r = ARMS["left"], ARMS["right"]
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<robot name="lite_arm">']
    for arm, a in (("left", l), ("right", r)):
        lines.append(f'    <group name="{arm}_arm">')
        for jn in a["joints"]:
            lines.append(f'        <joint name="{jn}"/>')
        lines.append(f'        <chain base_link="{BASE_LINK}" tip_link="{a["ee_link"]}"/>')
        lines.append('    </group>')
        lines.append(f'    <group name="{arm}_gripper">')
        lines.append(f'        <joint name="{a["gripper"]}"/>')
        lines.append(f'        <joint name="{a["gripper_mimic"]}"/>')
        lines.append('    </group>')
        lines.append(f'    <group_state name="home" group="{arm}_arm"/>')
        lines.append(f'    <group_state name="close" group="{arm}_gripper">')
        lines.append(f'        <joint name="{a["gripper"]}" value="{GRIPPER_CLOSE}"/>')
        lines.append(f'        <joint name="{a["gripper_mimic"]}" value="{GRIPPER_CLOSE}"/>')
        lines.append('    </group_state>')
        lines.append(f'    <group_state name="open" group="{arm}_gripper">')
        lines.append(f'        <joint name="{a["gripper"]}" value="{GRIPPER_OPEN}"/>')
        lines.append(f'        <joint name="{a["gripper_mimic"]}" value="{GRIPPER_OPEN}"/>')
        lines.append('    </group_state>')

    # 只 disable 相邻对（运动学相邻的 link 本来就不可能碰撞）
    adj_pairs = []
    for arm, a in (("left", l), ("right", r)):
        chain = [BASE_LINK] + a["links"]
        for i in range(len(chain) - 1):
            adj_pairs.append((chain[i], chain[i + 1]))
        # 末端三件互为相邻
        tip = a["links"][-1]
        for x in [a["ee_link"], a["camera_link"]] + a["finger_links"]:
            adj_pairs.append((tip, x))
        adj_pairs.append((a["finger_links"][0], a["finger_links"][1]))
        adj_pairs.append((a["finger_links"][0], a["ee_link"]))
        adj_pairs.append((a["finger_links"][1], a["ee_link"]))
    adj_pairs.append((BASE_LINK, HEAD_CAMERA_LINK))
    for x, y in adj_pairs:
        lines.append(f'    <disable_collisions link1="{x}" link2="{y}" reason="Adjacent"/>')
    lines.append('</robot>')
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")


# --------------------------------------------------------------------------------------
# 校验
# --------------------------------------------------------------------------------------
def verify(out_dir, spheres, delta_infos, log):
    import pinocchio as pin
    urdf = os.path.join(out_dir, "urdf", "lite_000_asm_20261117.urdf")
    model = pin.buildModelFromUrdf(urdf)
    data = model.createData()
    names = [model.names[i] for i in range(model.njoints)]
    q = pin.neutral(model)
    for arm in ("left", "right"):
        for n, v in zip(ARMS[arm]["joints"], ARMS[arm]["homestate"]):
            q[model.joints[model.getJointId(n)].idx_q] = v
    d = model.createData()
    pin.forwardKinematics(model, d, q)
    pin.updateFramePlacements(model, d)

    report = {"nq": int(model.nq), "njoints": int(model.njoints), "arms": {}}
    for arm in ("left", "right"):
        a = ARMS[arm]
        fid = model.getFrameId(a["ee_link"])
        p = d.oMf[fid].translation
        report["arms"][arm] = {
            "ee_link": a["ee_link"],
            "home_tip_xyz": [round(float(x), 4) for x in p],
            "wrist_to_center_m": delta_infos[arm]["wrist_to_gripper_center_m"],
        }
        # 断言关节与 link 存在
        for jn in a["joints"] + [a["gripper"], a["gripper_mimic"]]:
            assert model.existJointName(jn), f"缺少关节 {jn}"
    # 与 AGENTS 记录比对（左臂 demo 位 tip 应为 [0.138,-0.310,0.554]）
    lt = np.array(report["arms"]["left"]["home_tip_xyz"])
    ref = np.array([0.138, -0.310, 0.554])
    report["left_tip_vs_agents_ref_mm"] = round(float(np.linalg.norm(lt - ref) * 1000), 2)

    # 球覆盖统计
    n_spheres = sum(len(v) for v in spheres.values())
    report["spheres"] = {"total": int(n_spheres), "links": len(spheres),
                         "per_link": {k: len(v) for k, v in spheres.items()}}
    log["verify"] = report
    return report


# --------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/root/lite_ws/robotwin_lite")
    ap.add_argument("--urdf", default=URDF_SRC)
    args = ap.parse_args()

    out_root = os.path.join(args.out, ROBOT_NAME)
    log = {}
    os.makedirs(out_root, exist_ok=True)

    root = ET.parse(args.urdf).getroot()
    log["source_urdf"] = args.urdf
    log["source_links"] = len(root.findall("link"))
    log["source_joints"] = len(root.findall("joint"))

    # 1) 碰撞球
    spheres = build_collision_spheres(root)
    write_collision_yml(spheres, os.path.join(out_root, "collision.yml"))

    # 2) URDF 重写 + mesh 复制
    rewritten, mass_report = rewrite_urdf(
        args.urdf,
        os.path.join(out_root, "urdf", "lite_000_asm_20261117.urdf"),
        os.path.join(out_root, "urdf", "meshes"),
        log=log,
    )

    # 3) delta_matrix
    delta_infos = {arm: gripper_frame_delta(root, arm) for arm in ("left", "right")}

    # 4) curobo 配置
    write_curobo_yml("left", os.path.join(out_root, "curobo_left_tmp.yml"), delta_infos["left"], spheres)
    write_curobo_yml("right", os.path.join(out_root, "curobo_right_tmp.yml"), delta_infos["right"], spheres)

    # 5) config.yml：robot_pose
    #    底座抬高量 = RoboTwin 桌面 - 现场桌面 = 0.74 - 0.4425 = 0.2975 m
    #    （等价于"让肩-桌高差保持不变"：肩z-桌 在两边都抵消掉了）
    table_offset = TABLE_Z_ROBOTWIN - TABLE_Z_FIELD
    # 朝向：桌面在 Sapien 世界 (0,0,0.74)，x∈[-0.6,0.6]、y∈[-0.35,0.35]；
    # 机器人站在 y=-0.65，URDF 里臂朝本地 -y 伸展 -> 需绕 z 转 180° 才能对着桌子。
    # 实测（真机+仿真对比）：Rz(-90) 时抓取点落到 y=-0.65（桌面外）,
    # Rz(180) 时落到 y=-0.20（桌面内、高出桌面 2.5 mm）。
    robot_pose = [0.0, -0.65, round(table_offset, 4), 0.0, 0.0, 0.0, 1.0]

    # 6) head_camera：RoboTwin 的 static_camera_list 是**场景相机**（不是机器人头相机）。
    #    这里用官方 aloha-agilex 的参数：光轴打到桌面 z=0.74 的落点是 (-0.032,0.008)，即桌面中心。
    #    up=cross(forward,left) 必须朝上（z 分量 +0.8），否则图像倒置。
    # 注：实测真机头相机在 (0,-0.55,1.30) 附近俯视桌面，与此参数只差约 0.1 m。
    head_cam = {
        "position": [-0.032, -0.45, 1.35],
        "forward": [0.0, 0.6, -0.8],
        "left": [-1.0, 0.0, 0.0],
    }

    write_config_yml(os.path.join(out_root, "config.yml"), delta_infos, robot_pose, head_cam)
    write_srdf(os.path.join(out_root, "srdf", "lite_arm.srdf"))

    # 7) 校验
    report = verify(out_root, spheres, delta_infos, log)

    log["delta_matrices"] = delta_infos
    log["robot_pose"] = robot_pose
    log["head_camera"] = head_cam
    log["wrist_camera_R_link_camera"] = R_LINK_CAMERA
    log["table_offset_note"] = (
        f"底座抬高量 = RoboTwin 桌面 {TABLE_Z_ROBOTWIN} - 现场桌面 {TABLE_Z_FIELD} "
        f"= {table_offset:.4f} m（让肩-桌高差不因换场景而改变）")
    log["output"] = out_root
    with open(os.path.join(args.out, "gen_report.json"), "w") as f:
        json.dump(log, f, indent=2, ensure_ascii=False)

    print(json.dumps({
        "output": out_root,
        "spheres": report["spheres"]["total"],
        "left_tip_mm_vs_ref": report["left_tip_vs_agents_ref_mm"],
        "delta_left": delta_infos["left"]["delta_matrix"],
        "delta_right": delta_infos["right"]["delta_matrix"],
        "robot_pose": robot_pose,
        "mass_estimates": mass_report,
    }, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
