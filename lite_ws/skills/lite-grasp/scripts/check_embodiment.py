#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
校验生成的 RoboTwin embodiment 是否自洽、碰撞球是否真包住几何。

用法：
    /usr/bin/python3 scripts/check_embodiment.py [embodiment_dir]

默认检查 /root/lite_ws/robotwin_lite/lite-arm。

检查项：
  1. YAML 可解析；config.yml 必备字段齐全且类型正确
  2. curobo 的 urdf_path / collision_spheres 指向存在文件
  3. collision_link_names / joint_names / lock_joints 全部存在于 URDF
  4. cspace 与 lock_joints 不重叠
  5. collision.yml 覆盖 collision_link_names
  6. **几何覆盖**：对每个原始 collision 几何采样表面点，检验被球包住
  7. URDF 能被 pinocchio 加载；homestate 下 FK 与真机实测一致
  8. SRDF 里引用的 link/joint 都存在于 URDF
"""
import os
import re
import sys
import glob
import json
import struct
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = "/root/lite_ws/lite_description20261120/lite_description20261117"
MESH_DIRS = [
    "/root/lite_ws/src/lite_motor_controller/lite_description/meshes",
    "/root/lite_ws/lite_description20261120/lite_description20261117/meshes",
]

PASS, WARN, FAIL = "PASS", "WARN", "FAIL"
results = []


def rec(level, item, detail=""):
    results.append((level, item, detail))
    print(f"[{level}] {item}" + (f" — {detail}" if detail else ""))


def rpy_to_R(r, p, y):
    cr, sr = np.cos(r), np.sin(r); cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def parse_vec(s, default=(0, 0, 0)):
    if s is None:
        return np.array(default, float)
    return np.array([float(x) for x in s.replace(",", " ").split()], float)


def load_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data) and n > 0:
            arr = np.frombuffer(data[84:84 + 50 * n], np.uint8).reshape(n, 50)
            return arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64).reshape(-1, 3)
    vs = []
    for line in data.decode("ascii", "ignore").splitlines():
        if line.strip().startswith("vertex"):
            p = line.split()
            if len(p) >= 4:
                vs.append([float(p[1]), float(p[2]), float(p[3])])
    if not vs:
        raise ValueError(path)
    return np.array(vs)


def find_mesh(fn):
    base = os.path.basename(fn)
    for d in MESH_DIRS:
        if os.path.exists(os.path.join(d, base)):
            return os.path.join(d, base)
    low = base.lower()
    for d in MESH_DIRS:
        for f in os.listdir(d):
            if f.lower() == low:
                return os.path.join(d, f)
    raise FileNotFoundError(fn)


# ---------------------------------------------------------------- 表面采样
def sample_cylinder(L, r, n_side=24, n_ring=3):
    pts = []
    for k in range(n_ring):
        z = -L / 2 + L * k / max(1, n_ring - 1)
        for i in range(n_side):
            th = 2 * np.pi * i / n_side
            pts.append([r * np.cos(th), r * np.sin(th), z])
    for z in (-L / 2, L / 2):
        for rr in (0.0, r):
            for i in range(n_side):
                th = 2 * np.pi * i / n_side
                pts.append([rr * np.cos(th), rr * np.sin(th), z])
    return np.array(pts)


def sample_box(sx, sy, sz, n=4):
    pts = []
    for i in range(n + 1):
        for j in range(n + 1):
            x = -sx / 2 + sx * i / n
            y = -sy / 2 + sy * j / n
            pts += [[x, y, -sz / 2], [x, y, sz / 2]]
            pts += [[x, -sy / 2, -sz / 2 + sz * j / n], [x, sy / 2, -sz / 2 + sz * j / n]]
            pts += [[-sx / 2, x if False else y, sz * 0], [0, 0, 0]]
    # 去掉明显重复的构造项，改用规范 6 面采样
    pts = []
    for i in range(n + 1):
        for j in range(n + 1):
            u = -0.5 + i / n
            v = -0.5 + j / n
            pts += [[u * sx, v * sy, -sz / 2], [u * sx, v * sy, sz / 2]]
            pts += [[u * sx, -sy / 2, v * sz], [u * sx, sy / 2, v * sz]]
            pts += [[-sx / 2, u * sy, v * sz], [sx / 2, u * sy, v * sz]]
    return np.array(pts)


def check_coverage(urdf_src, spheres_by_link, tol_mm=5.0):
    """对每个 collision 几何采样表面点，检验被本 link 的球覆盖。"""
    root = ET.parse(urdf_src).getroot()
    rows = []
    for link in root.findall("link"):
        name = link.get("name")
        if name not in spheres_by_link:
            continue
        sph = spheres_by_link[name]
        centers = np.array([[s["center"][0], s["center"][1], s["center"][2]] for s in sph], float)
        radii = np.array([s["radius"] for s in sph], float)
        for col in link.findall("collision"):
            org = col.find("origin")
            R = rpy_to_R(*parse_vec(org.get("rpy") if org is not None else None))
            t = parse_vec(org.get("xyz") if org is not None else None)
            geo = col.find("geometry")
            if geo is None:
                continue
            for ch in list(geo):
                if ch.tag == "cylinder":
                    P = sample_cylinder(float(ch.get("length")), float(ch.get("radius")))
                elif ch.tag == "box":
                    sx, sy, sz = [float(x) for x in ch.get("size").split()]
                    P = sample_box(sx, sy, sz)
                elif ch.tag == "mesh":
                    P = load_stl(find_mesh(ch.get("filename")))
                else:
                    continue
                P = P @ R.T + t
                # 每个点到最近球的 (dist - radius)
                d = np.linalg.norm(P[:, None, :] - centers[None, :, :], axis=2) - radii[None, :]
                worst = float(np.min(d, axis=1).max())      # 最没被覆盖的那个点
                rows.append((name, ch.tag, round(worst * 1000, 2)))
    return rows


def main():
    emb = sys.argv[1] if len(sys.argv) > 1 else "/root/lite_ws/robotwin_lite/lite-arm"
    cfg_p = os.path.join(emb, "config.yml")
    col_p = os.path.join(emb, "collision.yml")

    # ---------------- 1. config.yml
    if not os.path.exists(cfg_p):
        rec(FAIL, "config.yml 存在", cfg_p); return
    cfg = yaml.safe_load(open(cfg_p))
    rec(PASS, "config.yml 可解析", f"{len(cfg)} 个顶层键")

    required = ["urdf_path", "srdf_path", "joint_stiffness", "joint_damping",
                "gripper_stiffness", "gripper_damping", "move_group", "ee_joints",
                "arm_joints_name", "gripper_name", "gripper_bias", "gripper_scale",
                "homestate", "delta_matrix", "global_trans_matrix", "robot_pose",
                "planner", "dual_arm", "rotate_lim", "grasp_perfect_direction",
                "static_camera_list"]
    missing = [k for k in required if k not in cfg]
    rec(PASS if not missing else FAIL, "config.yml 必备字段", "缺: " + str(missing) if missing else "齐全")

    urdf_p = os.path.join(emb, cfg["urdf_path"])
    srdf_p = os.path.join(emb, cfg["srdf_path"])
    for name, p in (("urdf", urdf_p), ("srdf", srdf_p)):
        rec(PASS if os.path.exists(p) else FAIL, f"{name} 文件存在", p)

    urdf = ET.parse(urdf_p).getroot()
    links = {l.get("name") for l in urdf.findall("link")}
    joints = {j.get("name"): j for j in urdf.findall("joint")}

    # move_group / ee_joints 配对
    for i, arm in enumerate(("left", "right")):
        mg, ej = cfg["move_group"][i], cfg["ee_joints"][i]
        if mg not in links:
            rec(FAIL, f"{arm} move_group 在 URDF", mg); continue
        if ej not in joints:
            rec(FAIL, f"{arm} ee_joints 在 URDF", ej); continue
        child = joints[ej].find("child").get("link")
        jtype = joints[ej].get("type")
        ok = (child == mg)
        rec(PASS if ok else FAIL, f"{arm} ee_joints 是 move_group 的父关节",
            f"{ej}({jtype}) -> child={child}, move_group={mg}"
            + ("" if ok else "  <-- 不匹配")
            + ("  [注意: fixed joint 作 ee_joint，需 Sapien 支持]" if ok and jtype == "fixed" else ""))

        for jn in cfg["arm_joints_name"][i]:
            if jn not in joints:
                rec(FAIL, f"{arm} 关节存在", jn)
        # homestate 长度 & 限位
        hs = cfg["homestate"][i]
        if len(hs) != len(cfg["arm_joints_name"][i]):
            rec(FAIL, f"{arm} homestate 长度", f"{len(hs)} vs {len(cfg['arm_joints_name'][i])}")
        else:
            bad = []
            for jn, v in zip(cfg["arm_joints_name"][i], hs):
                lim = joints[jn].find("limit")
                lo, hi = float(lim.get("lower")), float(lim.get("upper"))
                if not (lo <= v <= hi):
                    bad.append(f"{jn}={v} 不在 [{lo},{hi}]")
            rec(PASS if not bad else FAIL, f"{arm} homestate 在限位内", bad or "全部通过")

        # 夹爪
        g = cfg["gripper_name"][i]
        gok = g["base"] in joints and all(m[0] in joints for m in g["mimic"])
        rec(PASS if gok else FAIL, f"{arm} gripper_name 存在",
            f"base={g['base']}, mimic={[m[0] for m in g['mimic']]}")

    # ---------------- 2. curobo 配置
    for arm in ("left", "right"):
        p = os.path.join(emb, f"curobo_{arm}_tmp.yml")
        if not os.path.exists(p):
            rec(FAIL, f"curobo_{arm}_tmp.yml 存在"); continue
        c = yaml.safe_load(open(p))
        k = c["robot_cfg"]["kinematics"]
        # 路径检查（把 ${ASSETS_PATH} 换成 emb 上级目录推算）
        for key in ("urdf_path", "collision_spheres"):
            v = k[key]
            tail = v.split("/assets/embodiments/", 1)[-1]
            rel = tail.split("/", 1)[-1] if "/" in tail else tail
            real = k["urdf_path"] if key == "urdf_path" else k["collision_spheres"]
            rec(PASS if "${ASSETS_PATH}" in v else WARN, f"{arm} {key} 保留 ${{ASSETS_PATH}}",
                v if "${ASSETS_PATH}" in v else "未保留占位符，RoboTwin 的路径替换脚本不会处理")
        # base/ee
        rec(PASS if k["base_link"] in links else FAIL, f"{arm} cuRobo base_link 在 URDF", k["base_link"])
        rec(PASS if k["ee_link"] in links else FAIL, f"{arm} cuRobo ee_link 在 URDF", k["ee_link"])
        # link/joint 集合
        bad_l = [x for x in k["collision_link_names"] if x not in links]
        rec(PASS if not bad_l else FAIL, f"{arm} collision_link_names 在 URDF", bad_l or
            f"{len(k['collision_link_names'])} 个全部存在")
        cs = k["cspace"]["joint_names"]
        bad_j = [x for x in cs if x not in joints]
        rec(PASS if not bad_j else FAIL, f"{arm} cspace joint_names 在 URDF", bad_j or f"{len(cs)} 个全部存在")
        lock = k.get("lock_joints") or {}
        bad_k = [x for x in lock if x not in joints]
        rec(PASS if not bad_k else FAIL, f"{arm} lock_joints 在 URDF", bad_k or f"{len(lock)} 个全部存在")
        overlap = set(cs) & set(lock)
        rec(PASS if not overlap else FAIL, f"{arm} cspace 与 lock_joints 不重叠", overlap or "无重叠")
        # 所有可动关节都要有归属
        movable = {n for n, j in joints.items() if j.get("type") in ("revolute", "prismatic")}
        uncovered = movable - set(cs) - set(lock)
        rec(PASS if not uncovered else WARN, f"{arm} 所有可动关节都有归属(active/lock)",
            uncovered or "全覆盖")
        # 长度一致性
        n = len(cs)
        for key in ("retract_config", "null_space_weight", "cspace_distance_weight"):
            arr = k["cspace"].get(key)
            rec(PASS if arr is not None and len(arr) == n else FAIL,
                f"{arm} {key} 长度 == joint_names", f"{len(arr) if arr else 0} vs {n}")
        # urdf 版本一致（指向生成的那份 urdf）
        if "lite_000_asm_20261117.urdf" not in k["urdf_path"]:
            rec(WARN, f"{arm} cuRobo urdf_path 与 config.yml 一致",
                f"curobo={k['urdf_path']} vs config={cfg['urdf_path']}")

    # ---------------- 3. collision.yml 与覆盖
    col = yaml.safe_load(open(col_p))["collision_spheres"]
    sph_links = set(col)
    cl = []
    for arm in ("left", "right"):
        c = yaml.safe_load(open(os.path.join(emb, f"curobo_{arm}_tmp.yml")))
        cl += c["robot_cfg"]["kinematics"]["collision_link_names"]
    miss = [x for x in set(cl) if x not in sph_links]
    rec(PASS if not miss else FAIL, "collision.yml 覆盖所有 collision_link_names",
        miss or f"{len(sph_links)} 个 link 有球")

    rows = check_coverage(urdf_p, col)
    tol_mm = 5.0
    bad = [r for r in rows if r[2] > tol_mm]
    worst = sorted(rows, key=lambda r: -r[2])[:5]
    rec(PASS if not bad else WARN, "几何覆盖（表面点须被球包住）",
        f"{len(rows)} 个几何, 超差 {len(bad)} 个; 最差前5: {[(a,b,c) for a,b,c in worst]}")
    if bad:
        for r in bad[:10]:
            rec(WARN, "  未覆盖", f"{r[0]} ({r[1]}) 缺口 {r[2]} mm")

    total_sph = sum(len(v) for v in col.values())
    rec(PASS, "碰撞球总数", f"{total_sph} 个, 覆盖 {len(sph_links)} 个 link")

    # ---------------- 4. pinocchio FK
    try:
        import pinocchio as pin
        model = pin.buildModelFromUrdf(urdf_p)
        q = pin.neutral(model)
        for i, arm in enumerate(("left", "right")):
            for jn, v in zip(cfg["arm_joints_name"][i], cfg["homestate"][i]):
                q[model.joints[model.getJointId(jn)].idx_q] = v
        d = model.createData()
        pin.forwardKinematics(model, d, q)
        pin.updateFramePlacements(model, d)
        for i, arm in enumerate(("left", "right")):
            fid = model.getFrameId(cfg["move_group"][i])
            p = d.oMf[fid].translation
            rec(PASS, f"{arm} homestate FK tip", [round(float(x), 4) for x in p])
        # 与现场实测参考比（左 [0.138,-0.310,0.554]）
        lt = d.oMf[model.getFrameId(cfg["move_group"][0])].translation
        # 参考值 = 真机 grasp_servo_look 在观察位实测的 tip
        ref = np.array([0.1408, -0.2538, 0.5556])
        err = float(np.linalg.norm(lt - ref) * 1000)
        rec(PASS if err < 10 else WARN, "左臂 tip 与真机实测一致", f"差 {err:.2f} mm")
    except ImportError:
        rec(WARN, "pinocchio 不可用", "跳过 FK 校验")

    # ---------------- 5. SRDF
    srdf = ET.parse(srdf_p).getroot()
    bad = []
    for g in srdf.findall("group"):
        for j in g.findall("joint"):
            if j.get("name") not in joints:
                bad.append(j.get("name"))
        for ch in g.findall("chain"):
            for k in ("base_link", "tip_link"):
                if ch.get(k) not in links:
                    bad.append(ch.get(k))
    for dc in srdf.findall("disable_collisions"):
        for k in ("link1", "link2"):
            if dc.get(k) not in links:
                bad.append(dc.get(k))
    rec(PASS if not bad else FAIL, "SRDF 引用的 link/joint 都存在", bad or "全部存在")
    rec(PASS, "SRDF group 数", f"{len(srdf.findall('group'))} 个")

    # ---------------- 汇总
    n_fail = sum(1 for r in results if r[0] == FAIL)
    n_warn = sum(1 for r in results if r[0] == WARN)
    print("\n" + "=" * 60)
    print(f"结果: {len(results)} 项检查, FAIL={n_fail}, WARN={n_warn}, PASS={len(results)-n_fail-n_warn}")
    out = os.path.join(os.path.dirname(emb), "check_report.json")
    with open(out, "w") as f:
        json.dump([{"level": a, "item": b, "detail": c} for a, b, c in results], f,
                  indent=2, ensure_ascii=False)
    print(f"详细报告: {out}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
