#!/usr/bin/env python3
"""感知：头相机（RGB-D）定位泡沫 + 腕相机（RGB）闭环居中 + FK/IK。

坐标系约定
----------
* 头相机：`world_root` -> `head_camera_link` 由 URDF 固定 joint 给出，按 OpenCV 光学系
  （x 右 / y 下 / z 前）解释；深度用 `aligned_depth_to_color`（毫米）。
* 腕相机：`{left,right}_wrist_camera_link` 由手眼标定写入 URDF 的 `*_wrist_camera_joint`
  （重标，数值另存 `config/wrist_camera_handeye.json`；旧 `right_wrist_handeye.json` 已作废），
  同一光学系；没有深度，所以**用射线与 z=z_top 水平面求交**得到世界点。
  内参在 `config/wrist_camera_handeye.json` 里是 **1280x720**（fx=fy=530, cx=639.5, cy=359.5），
  左右**畸变系数不同**；采集端若给不出 1280x720，用 `wrist_K(w,h)` 按实际尺寸换算，不要沿用旧 640 值。
* 工具系：`right_gripper_tip_middle_link`。实测指尖网格沿接近轴再伸出 6.7 cm，
  指尖底面 ≈ tip_middle（差 3 mm），所以"tip z"就是"指尖 z"。
"""
from __future__ import annotations

import json
import math
import os
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin

import cv2

from . import paths as _paths                       # 路径推导

URDF = _paths.urdf_path()
HEAD_COLOR = "/camera/camera/color/image_raw"
HEAD_DEPTH = "/camera/camera/aligned_depth_to_color/image_raw"
HEAD_INFO = "/camera/camera/color/camera_info"
# 两支腕相机是两个独立的 "Stereo Vision 1" USB UVC 设备（各占 2 个 /dev/video 节点），
# 与头部的 Intel RealSense 不是一回事。
#
# ⚠️ dev/videoN 的**从属关系会和历史记录相反**，别再按 video0=右 猜。
#   用 2x2 交叉矩阵判定（头相机给世界点 → 两臂各自 FK+手眼外参 → 投进每个设备），
#   证据见 docs/抓取实验/grasp_attempt_20261113_120820/status/identify_cams.log：
#       /dev/video0（usb-0:1.2）vs 左臂 21.2 px  / vs 右臂 298.3 px  → 左臂
#       /dev/video8（usb-0:1.3）vs 左臂 290.3 px / vs 右臂  33.1 px  → 右臂
#   所以 video0 = 左臂、video8 = 右臂，与旧注释（及 11-12 遮挡法记录）相反。
#
# 因此这里**不再用 /dev/videoN**，改用 by-path 固定路径（不随枚举顺序变化）。
# 若换臂/换线，用 identify_cams.py 重新判定后再改这里。
_V4L = os.environ.get("LITE_WRIST_V4L", "/dev/v4l/by-path/platform-34000000.pcie-pci-0000:07:00.0-usb-0:{port}:1.0-video-index0")
# （第二次重判定）：USB 重新枚举后端口又变了，原来写的 1.3.1/1.3.2 **两个都不存在**，
# `grab_wrist` 直接报 cannot open —— 也就是说 `center_lateral` 一直拿不到图，整条闭环是死的。
# 现行拓扑：1.2 -> video8/9，1.3 -> video0~5(头 D435i)，1.4 -> video6/7。
# 判定方法（决定性）：相机装在夹爪上 ⇒ 动那条臂时，**装在它上面的相机整幅画面都在位移**。
#   实测：左臂 shoulder_pitch +0.35 rad 后，
#     端口 1.2 边缘差异 48.78 / 全图 50.42，端口 1.4 边缘 4.66 / 全图 5.22
#   ⇒ **1.2 = 左腕，1.4 = 右腕**。（早期"抬右臂比对变化像素"的结论在换端口后已不适用，
#      判定请以"动一条臂、看哪台相机的边缘差异突变"为准。）
# S100 拓扑：usb 3-1 -> 端口 1；usb 3-2.1 -> 端口 2.1
WRIST_DEV_BY_ARM = {
    "left": os.environ.get("LITE_WRIST_LEFT",
        "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.1:1.0-video-index0"),
    "right": os.environ.get("LITE_WRIST_RIGHT",
        "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.2:1.0-video-index0"),
}
WRIST_DEV = WRIST_DEV_BY_ARM["right"]
MESH_DIR = _paths.mesh_dir()

RIGHT = ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
         "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"]
LEFT = ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"]

# 左爪换过（与右爪同结构），但 URDF 里 left_gripper_tip_middle_joint 仍是**旧爪**几何：
#   旧值 xyz=(0.12600,-0.11112,-0.01849) rpy=(1.5708,-0.0698,0.84503)
#   右爪 xyz=(0.15516,-0.06441,-0.01860) rpy=(1.5708,-0.0698,1.17725)
#   → 位置差 55.1 mm、yaw 差 19.0°，与实测需要的 ~58 mm 校正吻合。
# 不改 URDF（它同时被运控的 IK 用着），而是给左臂套"等效 tip 偏置"：
#   tip_left = left_wrist_pitch_link * (右爪 tip 偏置)
# 左臂一律下发**关节目标**，计划层用正确几何即可。
# URDF 已修正（左臂四个关节原先整体多了 −19.035° yaw，夹爪+相机同一个 bug），
# 现在 left_gripper/tip 与右臂完全一致，**不再需要覆盖**。留 None 以便回退。
LEFT_TIP_OVERRIDE = None

# 腕相机内参 —— **1280x720**，来源 `config/wrist_camera_handeye.json`（19:27 重标）。
#
# ⚠️ 这里原先是旧 `camera_cal/right_wrist.yaml` 的 640x480 副本
#    (fx=331.82 fy=332.06 cx=345.46 cy=227.14, rational_polynomial 8 参数)，
#    而代码从来**没有**读过那个 yaml，所以旧值一直原样留在内存里 →
#    与 1280 采集的实际像素尺度差 25%，`fx` 错就等于所有横向偏移按比例错。
#
# 现行值：手眼解算时对 fx 做过扫掠，±5% 内重投影误差平坦，取 530；
#         主点取像素中心 (1279/2, 719/2)；畸变 5 参数 (k1 k2 p1 p2 k3)。
# 左右**畸变系数不同**（两支镜头各自标定），主点/焦距相同。
WRIST_W, WRIST_H = 1280, 720            # 腕相机标定与采集分辨率（约定：一律 1280x720）
WRIST_BASE = (640, 480)                 # 下面各函数 roi / min_area 的**基准分辨率**

# ⚠️ 这三个数是**占位值**（主点直接取像素中心），不是标定结果。
# 实测用它算 pixel→world 偏差 95 mm（腕说 y=−0.343、头说 −0.438），
# 因为左腕真实 cx=687.5 而这里写 639.5（差 48 px）。
# 现在优先读标定文件；读不到才退回占位值。
K_WRIST = np.array([[530.0, 0.0, 639.5],
                    [0.0, 530.0, 359.5],
                    [0.0, 0.0, 1.0]])
INTR_DIR = Path(os.environ.get("LITE_WRIST_INTR_DIR", str(_paths.out_dir() / "handeye_v2")))
_INTR_CACHE = {}


def _intr_file(arm, w=WRIST_W, h=WRIST_H):
    return INTR_DIR / f"{arm}_intr_{w}x{h}.json"


def wrist_intr(arm="right"):
    """**标定**的腕相机内参 (K, D)；文件缺失时退回占位值并标记 source。

    优先读 {arm}_intr_1280x720.json；它不在就退回硬编码常量（旧行为）。
    """
    arm = "left" if arm == "left" else "right"
    if arm in _INTR_CACHE:
        return _INTR_CACHE[arm]
    out = {"source": "placeholder", "K": K_WRIST.copy(), "D": wrist_D(arm)}

    # ① 优先 `config/wrist_camera_handeye.json` —— 这是 `calib_apply` 写的**权威汇总**，
    #    外参与内参是同一批观测解出来的，必须配套使用；只取外参不取内参会错配。
    try:
        hp = Path(__file__).resolve().parents[1] / "config" / "wrist_camera_handeye.json"
        if not hp.exists():
            hp = _paths.pkg_dir() / "config" / "wrist_camera_handeye.json"
        if hp.exists():
            it = (json.loads(hp.read_text()).get(arm) or {}).get("intrinsics") or {}
            if all(k in it for k in ("fx", "fy", "cx", "cy")):
                K = np.array([[float(it["fx"]), 0.0, float(it["cx"])],
                              [0.0, float(it["fy"]), float(it["cy"])],
                              [0.0, 0.0, 1.0]], float)
                D = np.asarray(it.get("D") or [], float).reshape(-1)
                if D.size >= 4:
                    out = {"source": f"{hp.name}:{arm}", "K": K, "D": D}
    except Exception:  # noqa: BLE001
        pass

    # ② 退回 handeye_v2/{arm}_intr_1280x720.json
    pth = _intr_file(arm)
    if out["source"] == "placeholder":
        try:
            if pth.exists():
                js = json.loads(pth.read_text())
                K = np.asarray(js["K"], float)
                D = np.asarray(js["D"], float).reshape(-1)
                if K.shape == (3, 3) and D.size >= 4:
                    out = {"source": str(pth), "K": K, "D": D}
        except Exception:  # noqa: BLE001
            pass
    _INTR_CACHE[arm] = out
    return out
D_WRIST_L = np.array([-0.27847976839324, 0.06405740263587145, -0.0007458858272778555,
                      0.003185980044129263, -0.005975603161633112])
D_WRIST_R = np.array([-0.2612796910201515, 0.05177515541759248, 0.0028159860032358373,
                      -0.0057605705940233865, -0.0040691466364089395])
D_WRIST = {"left": D_WRIST_L, "right": D_WRIST_R}   # 按臂取；不要当数组直接用


def wrist_D(arm="right"):
    """按臂取畸变系数：**优先用标定文件**里的 D，缺文件才回退硬编码值。"""
    arm = "left" if arm == "left" else "right"
    pth = _intr_file(arm)
    try:
        if pth.exists():
            return np.asarray(json.loads(pth.read_text())["D"], float).reshape(-1)
    except Exception:  # noqa: BLE001
        pass
    return D_WRIST.get(arm, D_WRIST_R)


# ------------------------------------------------------------------ 数学小工具
def rot_from_approach(a, x_hint):
    """右手工具系：z=接近方向，x=开口轴（对 z 正交化）。"""
    a = np.asarray(a, float)
    a /= np.linalg.norm(a)
    x = np.asarray(x_hint, float)
    x = x - np.dot(x, a) * a
    x /= np.linalg.norm(x)
    y = np.cross(a, x)
    return np.column_stack([x, y, a])


def quat_from_R(R):
    q = pin.Quaternion(np.asarray(R))
    return [float(q.x), float(q.y), float(q.z), float(q.w)]


def rpy_to_matrix(r, p, y):
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# 裁定（两个 skill 冲突的解决）：
#   12-05 由机械图+地面/IMU 给出的 RGB 光心偏移 (-32.5,+57.3,+44.4) mm，在
#   "头相机 vs 腕相机同板投影"实测里把残差从 13.7 mm 放大到 ~50 mm（世界 z 压低 69 mm）。
#   根因见上：URDF 的 head_camera_joint 运动学原点本来就落在光心上，再加偏移是重复计算。
#   抓取管线按抓取 skill reference §4 #8 / §5.1：**HEAD_OPTICAL_OFFSET = None**，
#   头相机世界 z 以腕链三角化/接触实测为准。头部标定记录仍在
#   ~/.calib/head_calibration.json（applied_in_pipeline=false），仅作安装存档。
HEAD_OPTICAL_OFFSET = None


def head_extrinsics(urdf=URDF):
    """world_root -> 头相机**光心**（= link 原点 + 网格量出的光心偏移）。"""
    root = ET.parse(urdf).getroot()
    for j in root.findall("joint"):
        if j.get("name") != "head_camera_joint":
            continue
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        R = rpy_to_matrix(*rpy)
        t = np.array(xyz, float)
        if HEAD_OPTICAL_OFFSET is not None:
            t = t + R @ np.array(HEAD_OPTICAL_OFFSET, float)
        return R, t
    raise RuntimeError("head_camera_joint not found")


# ------------------------------------------------------------------ 运动学
class Kin:
    """一条臂的正/逆解。arm="right"|"left"（用各自的关节名与 tip 帧）。"""

    def __init__(self, urdf=URDF, arm="right"):
        self.arm = arm
        self.joints = RIGHT if arm == "right" else LEFT
        self.m = pin.buildModelFromUrdf(urdf)
        self.d = self.m.createData()
        self.tip = self.m.getFrameId("right_gripper_tip_middle_link" if arm == "right"
                                     else "left_gripper_tip_middle_link")
        self.jids = [self.m.getJointId(n) for n in self.joints]
        # 左臂：用"等效 tip 偏置"覆盖 URDF 里过期的左爪几何
        self._ov = None
        if arm == "left" and LEFT_TIP_OVERRIDE:
            from pinocchio import rpy as _rpy
            ov = LEFT_TIP_OVERRIDE
            self._ov = {"frame": self.m.getFrameId(ov["parent"]),
                        "R": _rpy.rpyToMatrix(*ov["rpy"]),
                        "t": np.array(ov["xyz"], float)}
        self.qmin = np.array([self.m.lowerPositionLimit[self.m.joints[j].idx_q] for j in self.jids])
        self.qmax = np.array([self.m.upperPositionLimit[self.m.joints[j].idx_q] for j in self.jids])

    def _q(self, qr):
        q = pin.neutral(self.m)
        for n, v in zip(self.joints, qr):
            q[self.m.joints[self.m.getJointId(n)].idx_q] = v
        return q

    def _fk_frames(self, q):
        pin.forwardKinematics(self.m, self.d, q)
        pin.updateFramePlacements(self.m, self.d)

    def _parent_target(self, p, R):
        """把"tip 该到的位姿"换算成 override 父帧（腕 pitch）的目标位姿。"""
        R_par = R @ self._ov["R"].T
        p_par = np.asarray(p, float) - R_par @ self._ov["t"]
        return p_par, R_par

    def _tip_pose(self, q):
        if self._ov is None:
            M = self.d.oMf[self.tip]
            return M.translation.copy(), M.rotation.copy()
        M = self.d.oMf[self._ov["frame"]]
        return (np.asarray(M.translation + M.rotation @ self._ov["t"]),
                np.asarray(M.rotation @ self._ov["R"]))

    def fk(self, qr, frame=None):
        q = self._q(qr)
        self._fk_frames(q)
        if frame is None:
            return self._tip_pose(q)
        # 用户确认：**当前 URDF 就是这台机器人的实际状态**。
        # 头/腕相机外参、tip 帧一律以 URDF 为准，不要再用 JSON/经验值覆盖。
        M = self.d.oMf[self.m.getFrameId(frame)]
        return M.translation.copy(), M.rotation.copy()

    def ik(self, p, R, seed, iters=300):
        """阻尼最小二乘 6D IK（带 0.02 rad 关节限位缓冲）。"""
        q = self._q(seed)
        if self._ov is not None:
            p, R = self._parent_target(p, R)
        idx = [self.m.joints[j].idx_q for j in self.jids]
        idxv = [self.m.joints[j].idx_v for j in self.jids]
        qmid = (self.qmin + self.qmax) / 2.0
        qrange = np.maximum(0.1, self.qmax - self.qmin)
        ep = er = 9.9
        for _ in range(iters):
            self._fk_frames(q)
            M = self.d.oMf[self.tip if self._ov is None else self._ov["frame"]]
            ep = float(np.linalg.norm(p - M.translation))
            er = float(np.linalg.norm(pin.log3(R @ M.rotation.T)))
            if ep < 1e-5 and er < 1e-4:
                break
            J = pin.computeFrameJacobian(
                self.m, self.d, q,
                self.tip if self._ov is None else self._ov["frame"],
                pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            J_arm = J[:, idxv]
            qa = np.array([q[i] for i in idx])
            grad = 2.0 * (qa - qmid) / (qrange ** 2)
            Jp = J_arm.T @ np.linalg.inv(J_arm @ J_arm.T + 1e-4 * np.eye(6))
            dq = Jp @ np.concatenate([p - M.translation, pin.log3(R @ M.rotation.T)]) \
                + (np.eye(7) - Jp @ J_arm) @ (-0.05 * grad)
            sn = np.max(np.abs(dq))
            if sn > 0.08:
                dq *= 0.08 / sn
            for i, qi in enumerate(idx):
                q[qi] = np.clip(q[qi] + dq[i], self.qmin[i] + 0.02, self.qmax[i] - 0.02)
        return np.array([q[i] for i in idx]), ep, er

    def margin(self, qr):
        qr = np.asarray(qr)
        return float(np.min(np.minimum(qr - self.qmin, self.qmax - qr)))

    def reachable_ranges(self):
        return [{"joint": n, "min": round(float(a), 3), "max": round(float(b), 3)}
                for n, a, b in zip(self.joints, self.qmin, self.qmax)]


# ------------------------------------------------------------------ 头相机
_LAST_CAM_RESTART = 0.0


def _cam_procs():
    """当前 realsense 相关进程 PID。

    只认**确定的命令行**（节点可执行路径 / ros2 launch 前缀），不要用宽匹配——
    遇到过：调用方脚本的命令行里只要出现 "realsense2_camera" 这个串，
    宽匹配就会把自己也列进来，然后 kill -9 把自己杀了。
    """
    import os
    import subprocess
    pats = ("realsense2_camera/realsense2_camera_node",
            "bin/ros2 launch realsense2_camera")
    me = os.getpid()
    pids = set()
    for pat in pats:
        try:
            out = subprocess.run(["pgrep", "-f", pat], capture_output=True,
                                 text=True, timeout=8).stdout
        except Exception:  # noqa: BLE001
            continue
        for tok in out.split():
            if tok.isdigit() and int(tok) != me:
                pids.add(int(tok))
    return sorted(pids)


def restart_head_camera(wait=16.0):
    """kill 掉 realsense 节点并在 ros2-shield 里重新 launch（head D435i）。

    返回 {restarted, procs, waited_s}。USB 掉流（进程活着但无帧）时用。
    """
    import os
    import shutil
    import subprocess
    import time
    t0 = time.monotonic()
    for pid in _cam_procs():
        try:
            subprocess.run(["kill", "-9", str(pid)], timeout=3)
        except Exception:  # noqa: BLE001
            pass
    time.sleep(1.5)
    # 绑核：优先用流程导出的 LITE_CAM_CPU（自适应布局），否则现算一次
    try:
        from . import cpu_layout
        _cam = os.environ.get("LITE_CAM_CPU") or cpu_layout.detect().get("camera") or "0"
    except Exception:                           # noqa: BLE001
        _cam = os.environ.get("LITE_CAM_CPU") or "0"
    cmd = ["/usr/bin/taskset", "-c", _cam,
           "ros2", "launch", "realsense2_camera", "rs_launch.py",
           "align_depth.enable:=true",
           "rgb_camera.color_profile:=1280x720x30",
           "depth_module.depth_profile:=1280x720x30"]
    # 本机 D435i 的 IMU 走 HID/IIO，打开 accel/gyro 会因
    # /sys/.../scan_elements 权限失败 → 节点反复重启、图像流永远不出帧。
    # 抓取流程只用 color+depth，所以这里**不要**开 IMU（与 stack.up 一致）。
    # 注意：**不要**套 ros2-shield —— 它的 cpuset 可能不含 camera 核，
    # 跨 cpuset 的 taskset 会直接失败（遇到过，相机起不来）
    dom = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if not dom:
        raise RuntimeError("ROS_DOMAIN_ID 未设置/未确认；先走 domain 弹窗（preflight.sh domain --fresh）")
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = dom
    try:
        _ld = _paths.out_dir() / "logs"
        _ld.mkdir(parents=True, exist_ok=True)
        log = open(_ld / "camera.log", "ab")
    except Exception:  # noqa: BLE001
        log = subprocess.DEVNULL
    subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                     stdin=subprocess.DEVNULL, start_new_session=True,
                     env=env, cwd=str(_paths.ws_dir()))
    time.sleep(wait)
    return {"restarted": True, "procs": len(_cam_procs()),
            "waited_s": round(time.monotonic() - t0, 1)}


class HeadCam:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo
        from cv_bridge import CvBridge

        self._rclpy = rclpy
        rclpy.init()
        self.bridge = CvBridge()
        self.node = Node("lite_grasp_vision")
        self.color = self.depth = self.info = None
        self.node.create_subscription(Image, HEAD_COLOR, self._c, qos_profile_sensor_data)
        self.node.create_subscription(Image, HEAD_DEPTH, self._d, qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, HEAD_INFO, self._i, qos_profile_sensor_data)

    def _c(self, m):
        self.color = self.bridge.imgmsg_to_cv2(m, "bgr8")

    def _d(self, m):
        self.depth = self.bridge.imgmsg_to_cv2(m, "16UC1")

    def _i(self, m):
        self.info = m

    def grab(self, timeout=15.0, allow_restart=True):
        """取一帧（color+depth+K）。

        RealSense 会"进程活着但不出帧"（USB 掉流），此时
        重建一次订阅 + 重启 realsense 节点，比干等有效得多。
        """
        import time
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.color is not None and self.depth is not None and self.info is not None:
                break
        if self.color is None or self.depth is None or self.info is None:
            if not allow_restart:
                raise RuntimeError("head camera frame incomplete")
            global _LAST_CAM_RESTART
            now = time.monotonic()
            if now - _LAST_CAM_RESTART > 60.0:      # 1 分钟内最多重启一次
                _LAST_CAM_RESTART = now
                self._rebuild()
                try:
                    restart_head_camera()
                except Exception:  # noqa: BLE001
                    pass
            return self.grab(timeout=timeout, allow_restart=False)
        K = np.array(self.info.k, float).reshape(3, 3)
        return self.color.copy(), self.depth.copy(), K

    def _rebuild(self):
        """重建订阅（相机重启后旧订阅会匹配不上，重建是成本最低的自愈）。"""
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo
        try:
            self.node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        self.color = self.depth = self.info = None
        self.node = Node("lite_grasp_vision")
        self.node.create_subscription(Image, HEAD_COLOR, self._c, qos_profile_sensor_data)
        self.node.create_subscription(Image, HEAD_DEPTH, self._d, qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, HEAD_INFO, self._i, qos_profile_sensor_data)

    def close(self):
        try:
            self.node.destroy_node()
            self._rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


def grab_head():
    """一次性取一帧头相机（自己 init/shutdown，方便脚本/工具调用）。"""
    cam = HeadCam()
    try:
        img, depth, K = cam.grab()
    finally:
        cam.close()
    return img, depth, K


def _roi_to_res(roi, w, h, min_area, base=WRIST_BASE):
    """把按 `base`（默认 640x480）写的 ROI / min_area 换算到当前 (w, h)。

    640x480 -> 1280x720 是**绕图像中心**的等比放大（水平 FOV 不变，像素尺度比 = 宽度比），
    实测 fx 908.6 / 454.3 = 2.000，**不是**按 h/480 = 1.5：4:3 与 16:9 竖直视场不同，
    720p 上下被裁掉，按高度缩放会把 ROI 挪到错误方向。
    ROI 会被裁进图像范围，避免越界切片静默变空。

    返回 (roi, min_area, s)；roi=None 表示整幅图。
    """
    if (w, h) == tuple(base):
        if roi is None:
            return (0, w, 0, h), min_area, 1.0
        x0, x1, y0, y1 = [int(round(v)) for v in roi]
        return ((max(0, x0), min(w, x1), max(0, y0), min(h, y1)), min_area, 1.0)
    s = w / float(base[0])
    bx, by = base[0] / 2.0, base[1] / 2.0
    if roi is None:
        return (0, w, 0, h), int(round(min_area * s * s)), s
    x0 = w / 2.0 + (roi[0] - bx) * s
    x1 = w / 2.0 + (roi[1] - bx) * s
    y0 = h / 2.0 + (roi[2] - by) * s
    y1 = h / 2.0 + (roi[3] - by) * s
    roi = (max(0, int(round(x0))), min(w, int(round(x1))),
           max(0, int(round(y0))), min(h, int(round(y1))))
    return roi, int(round(min_area * s * s)), s


def detect_foam_head(color, depth, K, roi=(210, 490, 266, 470),
                     vmin=30, smax=85, vmax=115, min_area=400, save_to=None):
    """灰色泡沫分割 + 顶面世界坐标（只用顶面点，避免侧面把中心拉偏）。"""
    h, w = color.shape[:2]
    # roi / min_area 一律按 640x480 基准给，这里统一换算（见 _roi_to_res）
    roi, min_area, _ = _roi_to_res(roi, w, h, min_area)

    m = np.zeros((h, w), np.uint8)
    x0, x1, y0, y1 = roi
    m[max(0, y0):min(h, y1), max(0, x0):min(w, x1)] = 255
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, vmin), (180, smax, vmax))
    mask = cv2.bitwise_and(mask, m)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]
    if not cnts:
        raise RuntimeError("no foam blob in ROI")
    c = max(cnts, key=cv2.contourArea)
    cm = np.zeros((h, w), np.uint8)
    cv2.drawContours(cm, [c], -1, 255, -1)
    ys, xs = np.where(cm > 0)
    zs = depth[ys, xs].astype(np.float32) / 1000.0
    good = (zs > 0.1) & (zs < 2.0)
    xs, ys, zs = xs[good], ys[good], zs[good]
    if xs.size < 100:
        raise RuntimeError("too few depth pixels")
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    pc = np.column_stack([(xs - cx) * zs / fx, (ys - cy) * zs / fy, zs])
    Rwc, twc = head_extrinsics()
    pw = (Rwc @ pc.T).T + twc
    ztop = float(np.percentile(pw[:, 2], 90))
    top = pw[pw[:, 2] >= ztop - 0.015]
    center = np.median(top, axis=0)
    xy = top[:, :2] - center[:2]
    ev, evec = np.linalg.eigh(np.cov(xy.T))
    la = evec[:, int(np.argmax(ev))]
    if la[0] < 0:
        la = -la
    oa = np.array([-la[1], la[0]])
    if oa[0] < 0:
        oa = -oa
    res = {"ok": True,
           "center_world": [round(float(v), 5) for v in center],
           "z_top": round(ztop, 5),
           "opening_axis_xy": [round(float(v), 5) for v in oa],
           "yaw_opening_rad": round(float(math.atan2(oa[1], oa[0])), 5),
           "bbox": [int(v) for v in cv2.boundingRect(c)],
           "n_top": int(len(top))}
    if save_to:
        Path(save_to).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(save_to), color)
        gp = color.copy()
        for x in range(0, w, 50):
            cv2.line(gp, (x, 0), (x, h), (0, 200, 0), 1)
        for y in range(0, h, 50):
            cv2.line(gp, (0, y), (w, y), (0, 200, 0), 1)
        cv2.drawContours(gp, [c], -1, (0, 255, 0), 2)
        cv2.imwrite(str(Path(save_to).with_name(Path(save_to).stem + "_annotated.jpg")), gp)
    return res


# ------------------------------------------------------------------ 腕相机
def wrist_K(w=WRIST_W, h=WRIST_H, arm="right"):
    """按**实际图像尺寸**给出腕相机内参（**优先用标定值**，按臂区分）。

    原来返回的是硬编码占位值（cx=639.5），而左腕标定值是 687.5，
    光主点就差 48 px —— 在 15 cm 距离、掠射角下 pixel→world 会偏 90 mm 以上。
    现在优先读 `LITE_WRIST_INTR_DIR/{arm}_intr_1280x720.json`；
    分辨率不同时按各轴比例同步缩放焦距**和主点**（不是把主点挪到图像中心）。
    """
    intr = wrist_intr(arm)
    K = np.asarray(intr["K"], float).copy()
    if (w, h) != (WRIST_W, WRIST_H):
        sx, sy = w / float(WRIST_W), h / float(WRIST_H)
        K[0, 0] *= sx
        K[1, 1] *= sy
        K[0, 2] *= sx
        K[1, 2] *= sy
    return K


def grab_wrist(out_path=None, warm=12, width=WRIST_W, height=WRIST_H, arm=None, dev=None):
    """抓一帧腕相机。默认按标定分辨率 1280x720 请求，并**回报实际尺寸**。

    设备若给不出请求的分辨率，`wrist_K()` 会按实际尺寸换算内参，不会静默用错焦距。
    `arm` 用于选设备（见 `WRIST_DEV_BY_ARM`，左右映射待核实）；`dev` 可直接指定节点。
    """
    dev = dev or WRIST_DEV_BY_ARM.get(arm, WRIST_DEV)
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open {dev}")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    img = None
    for _ in range(warm):
        ok, f = cap.read()
        if ok:
            img = f
    cap.release()
    if img is None:
        raise RuntimeError("no wrist frame")
    got = (img.shape[1], img.shape[0])
    if got != (WRIST_W, WRIST_H):
        print(f"⚠️ 腕相机实际 {got[0]}x{got[1]}，与标定的 {WRIST_W}x{WRIST_H} 不同"
              f"（请求的是 {width}x{height}）→ 内参按实际尺寸换算")
    if out_path:
        cv2.imwrite(str(out_path), img)
    return img


def detect_blob_wrist(img, roi=(60, 600, 160, 470), vmin=30, smax=90, vmax=105, min_area=250):
    """腕相机灰色泡沫质心。`roi`/`min_area` 按 640x480 基准给，内部换算到实际分辨率。

    ⚠️ 默认 ROI 是**针对某个臂姿态**调的，姿态一变就得重调；且目标被 ROI 边界切开时
    质心会退化（实测 1280x720 下默认 ROI 会抓到贴左边界的一截线缆）。
    所以额外返回 `touching_border`，调用方应据此判断这次质心能不能用。
    """
    h, w = img.shape[:2]
    roi, min_area, _ = _roi_to_res(roi, w, h, min_area)
    m = np.zeros((h, w), np.uint8)
    x0, x1, y0, y1 = roi
    m[y0:y1, x0:x1] = 255
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, vmin), (180, smax, vmax))
    mask = cv2.bitwise_and(mask, m)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]
    if not cnts:
        return {"ok": False, "reason": "no contour"}
    c = max(cnts, key=cv2.contourArea)
    M = cv2.moments(c)
    if M["m00"] <= 0:
        return {"ok": False, "reason": "degenerate"}
    bx, by, bw, bh = [int(v) for v in cv2.boundingRect(c)]
    # 轮廓贴 ROI 边 = 目标被切掉一部分，质心会偏向切掉的一侧
    touching = (bx <= x0 + 1) or (by <= y0 + 1) or (bx + bw >= x1 - 1) or (by + bh >= y1 - 1)
    return {"ok": True, "u": float(M["m10"] / M["m00"]), "v": float(M["m01"] / M["m00"]),
            "area": float(cv2.contourArea(c)), "contour": c,
            "bbox": [bx, by, bw, bh], "roi": [x0, x1, y0, y1],
            "touching_border": bool(touching)}


def gripper_center_px(img):
    """腕图里**夹爪自身**的中心像素（粉色两指的质心）。

    这是"图像闭环居中"需要的唯一常数来源。
    它是机械臂自身的特征（指尖颜色），与**目标是什么**无关，也不依赖任何内外参标定。
    """
    import cv2
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (160, 60, 90), (180, 255, 255))
    m |= cv2.inRange(hsv, (0, 60, 90), (12, 255, 255))
    k = np.ones((7, 7), np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    # 只在**画面下部**找夹爪，并把**所有**粉色域合并取包围盒中点。
    #   两个坑：① 画面上方/边缘的其它粉色物体（料盒等）会把质心拉偏（实测质心 754，
    #   而两指中点约 700）；② 两指常被连成一个域，用质心不如用包围盒中点稳。
    m[: int(h * 0.62), :] = 0
    n, lab, st, cen = cv2.connectedComponentsWithStats(m, 8)
    if n < 2:
        return None
    # 夹爪**张开**时两根指头是两个分离的域，画面里还可能有别的粉色杂物
    # （实测 n_domains=6、bbox 横跨 168~1020，把中轴拉偏 60+ px）。
    # 只取**面积最大的两个**域（= 两根指头），用它们各自的中心求平均。
    keep = sorted([i for i in range(1, n) if st[i, 4] >= 500],
                  key=lambda i: -int(st[i, 4]))[:2]
    if not keep:
        return None
    x0 = min(int(st[i, 0]) for i in keep)
    y0 = min(int(st[i, 1]) for i in keep)
    x1 = max(int(st[i, 0] + st[i, 2]) for i in keep)
    y1 = max(int(st[i, 1] + st[i, 3]) for i in keep)
    area = int(sum(int(st[i, 4]) for i in keep))
    # ⚠️ 两个不同的点，别混用：
    #   u/v      = 整个粉色夹爪的包围盒中心（爪体中心，**夹爪自己在这里**）
    #   u_aim/v_aim = 两指尖所在的线（包围盒**上边缘**），这才是"夹爪伸下去会夹到东西"
    #                 的瞄准点。把目标推到爪体中心（v 中位）会导致目标被夹爪自身遮挡、
    # 而且物理上也夹不到（实测：目标被推到 v=583 → 匹配到夹爪，翻车）。
    # 中轴取两指自身 bbox 中心的平均（比合并外框的中点更稳，张开时两指间距大）
    u_mid = float(sum(st[i, 0] + st[i, 2] / 2.0 for i in keep) / len(keep))
    v_mid = float((y0 + y1) / 2.0)
    v_aim = float(y0) + 0.06 * float(y1 - y0)
    return {"ok": True, "u": u_mid, "v": v_mid,
            "u_aim": u_mid, "v_aim": v_aim,
            "area": area, "bbox": [x0, y0, x1 - x0, y1 - y0], "n_domains": len(keep)}


def wrist_offset(img, qr, kin, z_plane, det=None):
    """腕相机像素 -> 世界点（与 z=z_plane 平面求交）-> 工具系偏移。

    返回 lateral_m（开口轴方向，正=泡沫在 +x_tool 侧）/ fore_aft_m / tip。
    """
    det = det or detect_blob_wrist(img)
    if not det.get("ok"):
        return det
    arm = getattr(kin, "arm", "right")
    K = wrist_K(img.shape[1], img.shape[0], arm=arm)   # 标定内参 + 按臂取
    D = wrist_D(arm)                             # 左右畸变系数不同
    p_tip, R_tip = kin.fk(qr)
    # ⚠️ 相机帧必须**按臂**取：原先写死 right_wrist_camera_link，左臂会拿错相机位姿
    p_cam, R_cam = kin.fk(qr, f"{arm}_wrist_camera_link")
    und = cv2.undistortPoints(np.array([[[det["u"], det["v"]]]], np.float64), K, D)
    d = np.array([und[0, 0, 0], und[0, 0, 1], 1.0])
    dw = R_cam @ d
    if abs(dw[2]) < 1e-6:
        return {"ok": False, "reason": "ray parallel to plane"}
    s = (z_plane - p_cam[2]) / dw[2]
    if s <= 0:
        return {"ok": False, "reason": "plane behind camera"}
    p = p_cam + s * dw
    off = R_tip.T @ (p - p_tip)
    return {"ok": True, "du_px": round(det["u"] - K[0, 2], 1),
            "lateral_mm": round(float(off[0]) * 1000, 1),
            "fore_aft_mm": round(float(off[1]) * 1000, 1),
            "foam_world": [round(float(v), 5) for v in p],
            "tip": [round(float(v), 5) for v in p_tip],
            "arm": arm, "k": K,
            # 云端只给 uv 时没有 area/bbox，别让 KeyError 打断整条链
            "area": det.get("area"), "bbox": det.get("bbox")}


def lateral_from_edges(img, qr, kin, u0, u1, v, width_m):
    """**轮廓双边 + 已知宽度** → 工具系横向偏差（新测量基准）。

    与 `wrist_offset` 的根本差别：
      * `wrist_offset` 把像素射线与 **z=z_plane 水平面**求交，隐含"目标顶面是水平面、
        且所点的像素恰好落在该平面上"。侧抓 pre 位腕相机几乎贴着该平面掠射：实测
        150 px 的点选误差放大成 194 mm 世界误差（可乐罐事故）；
        斜放的瓶子、圆顶、袋子则连平面假设都不成立。
      * 这里只用物体**自身的已知物理宽度**和左右两条轮廓边，在相机系里解出
        "到轴线的距离 + 轴线的方向"：

            凸物体在图中左右两条轮廓边 = 物体相对相机的两条切线；
            两射线夹角 θ 的平分线指向轴线，距离 d = (W/2)/sin(θ/2)。

        不假设高度、不做平面求交、不依赖外参平移，对掠射姿态也不敏感。

    参数
        u0, u1 : 物体轮廓左右两条边的像素 u（同一行 v）
        v      : 取轮廓的那一行像素（取 bbox 中线即可）
        width_m: 物体在该方向上的真实宽度（米），取自头相机点云的 extent
    """
    import cv2
    arm = getattr(kin, "arm", "right")
    if abs(float(u1) - float(u0)) < 4.0:
        return {"ok": False,
                "reason": f"轮廓太窄（{abs(float(u1) - float(u0)):.1f} px），无法定距"}
    K = wrist_K(img.shape[1], img.shape[0], arm=arm)
    D = wrist_D(arm)
    pts = np.array([[[float(u0), float(v)]], [[float(u1), float(v)]]], np.float64)
    und = cv2.undistortPoints(pts, K, D).reshape(2, 2)
    d0 = np.array([und[0, 0], und[0, 1], 1.0])
    d0 = d0 / np.linalg.norm(d0)
    d1 = np.array([und[1, 0], und[1, 1], 1.0])
    d1 = d1 / np.linalg.norm(d1)
    theta = float(np.arccos(np.clip(float(d0 @ d1), -1.0, 1.0)))
    if theta < 1e-3:
        return {"ok": False, "reason": "两条轮廓边几乎平行（物体太远或轮廓误检）"}
    dist = (float(width_m) / 2.0) / max(np.sin(theta / 2.0), 1e-9)
    bis = d0 + d1
    n = float(np.linalg.norm(bis))
    if n < 1e-9:
        return {"ok": False, "reason": "两条轮廓边夹角异常"}
    bis = bis / n
    p_tip, R_tip = kin.fk(qr)
    p_cam, R_cam = kin.fk(qr, f"{arm}_wrist_camera_link")
    p = p_cam + dist * (R_cam @ bis)
    off = R_tip.T @ (p - p_tip)
    return {"ok": True, "lateral_mm": round(float(off[0]) * 1000, 1),
            "fore_aft_mm": round(float(off[1]) * 1000, 1),
            "dist_m": round(float(dist), 4),
            "edge_deg": round(float(np.degrees(theta)), 2),
            "width_mm": round(float(width_m) * 1000, 1),
            "foam_world": [round(float(x), 5) for x in p],
            "tip": [round(float(x), 5) for x in p_tip], "arm": arm,
            "u0": round(float(u0), 1), "u1": round(float(u1), 1), "v": round(float(v), 1)}


_FINGER_V = {}


_LINK_VISUAL = {}


def _link_visual(link):
    """从 URDF 读该 link 的 **visual mesh 文件名 + visual origin**（缓存）。

    S100 URDF 给指爪引用的是 ``*_flex.STL``（实际机器人用的柔性指垫），
    并且 visual origin 有 (-0.0153,-0.0030,0.0022) 的偏移；旧代码写死
    ``{link}_visual.stl`` 且忽略 origin，算出来的"指尖最低点"与实物差 ~8 mm。
    现在一律按 URDF 的引用 + origin 算。
    """
    if not _LINK_VISUAL:
        try:
            root = ET.parse(URDF).getroot()
            for l in root.findall("link"):
                vis = l.find("visual")
                if vis is None:
                    continue
                geo = vis.find("geometry")
                mesh = geo.find("mesh") if geo is not None else None
                if mesh is None:
                    continue
                o = vis.find("origin")
                xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else "0 0 0".split())]
                rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else "0 0 0".split())]
                _LINK_VISUAL[l.get("name")] = (mesh.get("filename"), np.array(xyz, float),
                                               rpy_to_matrix(*rpy))
        except Exception:  # noqa: BLE001
            pass
    return _LINK_VISUAL.get(link)


def finger_vertices(link):
    """指爪可见网格顶点（**link 系**，缓存）。网格不变，没必要每次重读 STL。"""
    if link in _FINGER_V:
        return _FINGER_V[link]
    vis = _link_visual(link)
    if vis is not None and vis[0]:
        path = MESH_DIR / Path(vis[0]).name
        t_off, R_off = vis[1], vis[2]
    else:
        path, t_off, R_off = MESH_DIR / f"{link}_visual.stl", None, None
    if not path.exists():
        _FINGER_V[link] = None
        return None
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    v = rec[:, 12:48].copy().view("<f4").reshape(-1, 3)
    if R_off is not None:
        v = (R_off @ v.T).T + t_off          # visual origin: mesh -> link 系
    _FINGER_V[link] = v
    return v


def fingers_z_min(qr, kin, arm=None):
    """两指网格在世界系的最低 z（米）。下探时用它保证**指爪不扎进桌面**。

    只算 TCP 高度是不够的：tilt=70° 时下指比 TCP 低 20 mm 以上，
    就是因为只校验 TCP，把抓取深度定到桌面以下、臂被桌面顶住在中途停住。
    """
    arm = arm or getattr(kin, "arm", "right")
    lo = None
    for side in ("left", "right"):
        link = f"{arm}_gripper_finger_{side}_link"
        v = finger_vertices(link)
        if v is None:
            return None
        p, R = kin.fk(qr, link)
        z = float(((R @ v.T).T + p)[:, 2].min())
        lo = z if lo is None else min(lo, z)
    return lo


def finger_mesh_world(qr, kin, save_to=None):
    """把两指碰撞网格变换到世界，返回指尖最低点（用于核对"指尖到底在哪"）。"""
    out = {}
    for link, stl in (("right_gripper_finger_left_link", "right_gripper_finger_left_link_visual.stl"),
                      ("right_gripper_finger_right_link", "right_gripper_finger_right_link_visual.stl")):
        p, R = kin.fk(qr, link)
        path = MESH_DIR / stl
        if not path.exists():
            out[link] = {"ok": False, "reason": f"missing {path}"}
            continue
        data = path.read_bytes()
        n = struct.unpack("<I", data[80:84])[0]
        rec = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
        v = rec[:, 12:48].copy().view("<f4").reshape(n, 3, 3).reshape(-1, 3)
        vw = (R @ v.T).T + p
        low = vw[vw[:, 2] < vw[:, 2].min() + 0.01]
        out[link] = {"ok": True,
                     "z_min": round(float(vw[:, 2].min()), 5),
                     "z_max": round(float(vw[:, 2].max()), 5),
                     "lowest_xy": [round(float(x), 5) for x in np.median(low[:, :2], axis=0)]}
    tip, _ = kin.fk(qr)
    out["tip_middle"] = [round(float(v), 5) for v in tip]
    return out
