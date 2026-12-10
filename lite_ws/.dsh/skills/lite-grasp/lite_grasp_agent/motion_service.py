#!/usr/bin/env python3
"""Lite 双臂：唯一发布者常驻运动服务（TCP 5599）。

为什么必须是"唯一发布者 + 永不断流"
------------------------------------
`lite_move_controller` 的关节模式**目标值一变就重起一段 Hermite，段长下限 120 ms**：

* 一次性 0.1 rad 的"阶跃目标"会被执行成 0.125 s 的冲刺（实测峰值 1.59 rad/s）——这就是
  "每动一次抽一下"的来源；
* 发布者停流 > `target_timeout_ms`(200 ms) 会进 DWELL（该分支 effort 前馈为 0），恢复
  后被拉回——实测断流 5 s 会让 demo 位姿的肘关节掉 0.116 rad，这就是"卸力"。

所以本进程：
  * 独占目标话题（默认 `/lite_move_controller/_internal/task_target`；公开的
    `task_target` 归 TF 适配器，可用 `LITE_TASK_TARGET_TOPIC` 覆盖），
    专用线程按 `time.monotonic` 50 Hz 连续发布；
  * 只有收到指令才改目标，**绝不用实测回填目标**；
  * 一个动作只发一个目标（让运控自己插值成一段），位姿动作用 TARGET_POSE 流式路径。

命令协议（127.0.0.1:5599，一行 JSON 请求 / 一行 JSON 响应）：
  {"cmd":"state"} | {"cmd":"start"} | {"cmd":"goto","arm":"right","q":[...],"tol":..}
  {"cmd":"query","p":[..],"quat":[..]} | {"cmd":"pose","p":[..],"quat":[..],"dur":..}
  {"cmd":"gripper","u":0.0,"step":0.03,"max_effort":0.35}
  {"cmd":"stability","arm":"right"} | {"cmd":"hang"} | {"cmd":"quit"}
"""
from __future__ import annotations

import json
import math
import os
import socket
import threading
import time

import numpy as np
import pinocchio as pin

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from move_msgs.msg import MoveTarget, MoveTargetArray
from move_msgs.srv import GetMoveStatus, QueryIk
from std_srvs.srv import Trigger
from robstride_msgs.srv import SetMode, SetActiveSource, GetBridgeStatus

LEFT = ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"]
RIGHT = ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
         "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"]
from . import paths as _paths

URDF = _paths.urdf_path()
# 目标话题：公开 task_target 归 TF 适配器，本进程发 _internal 话题；
# 交付不同/回退旧栈用 LITE_TASK_TARGET_TOPIC 覆盖，不必改代码。
TASK_TOPIC = os.environ.get("LITE_TASK_TARGET_TOPIC",
                            "/lite_move_controller/_internal/task_target")
PORT = 5599
RATE = 50.0
# jpath 的**速度下限** rad/s。低于这个速度关节会低速爬行（stick-slip）：黏住
# 0.1~0.2 s 再跳一下，指尖单帧跳 1~1.6 mm，肉眼"一顿一顿"。见实验记录 §10。
JPATH_MIN_SPD = 0.06
GRIPPER_FULL = 0.047          # 单指行程；两指合计开度 = 2 * 该值


def log(s):
    print(f"[{time.strftime('%H:%M:%S')}] {s}", flush=True)


def quat_from_R(R):
    q = pin.Quaternion(np.asarray(R))
    return np.array([q.x, q.y, q.z, q.w])


def slerp(q0, q1, t):
    q0 = np.asarray(q0, float) / np.linalg.norm(q0)
    q1 = np.asarray(q1, float) / np.linalg.norm(q1)
    d = float(np.dot(q0, q1))
    if d < 0.0:
        q1, d = -q1, -d
    d = min(1.0, max(-1.0, d))
    if d > 0.9995:
        q = q0 + t * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - t) * th) * q0 + math.sin(t * th) * q1) / math.sin(th)


class Fk:
    """末端正解，**左右臂通用**。

    量的是 `*_gripper_tip_middle_link` 帧原点（两指尖之间的中间帧），
    既不是法兰、也不是指骨最低点：实测指肉体比该帧还低约 7.3 mm
    （见 grasp_finger_geometry：tip_middle z=0.23318 / finger z_min=0.22586），
    而指垫又在指尖往上，所以"tip 落到物体顶面"时指垫其实还在物体上方。
    """

    TIPS = {"right": "right_gripper_tip_middle_link",
            "left": "left_gripper_tip_middle_link"}

    def __init__(self):
        self.m = pin.buildModelFromUrdf(URDF)
        self.d = self.m.createData()
        self.tip = {a: self.m.getFrameId(f) for a, f in self.TIPS.items()}

    def pose(self, qr, arm="right"):
        names = RIGHT if arm == "right" else LEFT
        q = pin.neutral(self.m)
        for n, v in zip(names, qr):
            q[self.m.joints[self.m.getJointId(n)].idx_q] = v
        pin.forwardKinematics(self.m, self.d, q)
        pin.updateFramePlacements(self.m, self.d)
        M = self.d.oMf[self.tip[arm]]
        return M.translation.copy(), M.rotation.copy()


class MotionServer(Node):
    def __init__(self):
        super().__init__("lite_grasp_motion_server")
        self.lock = threading.Lock()
        self.meas, self.eff, self.meas_t = {}, {}, 0.0
        self.joint_tgt = {"left": None, "right": None}
        self.mode = "joint"
        self.pose_p = np.zeros(3)
        self.pose_q = np.array([0.0, 0.0, 0.0, 1.0])
        self.pose_arm = "right"      # pose 目标发给哪条臂；另一条臂用关节目标锚住
        self.pub_on = False
        self.should_quit = False
        self.seq = 0
        self.fk = Fk()
        self.create_subscription(JointState, "/joint_states", self.cb, 20)
        # 公开的 `/lite_move_controller/task_target` 归 `task_target_adapter`
        # （tf2_msgs/TFMessage）所有；本进程的目标发同名 `_internal` 话题
        # （move_controller.launch.py 里 remap）。发错话题会类型冲突、无人订阅，
        # 运控报"上游目标 0.0 Hz"。话题名可用 LITE_TASK_TARGET_TOPIC 覆盖（INC-32）。
        self.pub = self.create_publisher(MoveTargetArray, TASK_TOPIC, 20)
        self.cli = {
            "clear_l": self.create_client(Trigger, "/lite_move_controller/clear_fault"),
            "clear_b": self.create_client(Trigger, "/lite_bridge/clear_fault"),
            "enable": self.create_client(Trigger, "/lite_move_controller/enable"),
            "disable": self.create_client(Trigger, "/lite_move_controller/disable"),
            "source": self.create_client(SetActiveSource, "/lite_bridge/set_active_source"),
            "mode": self.create_client(SetMode, "/lite_bridge/set_mode"),
            "lstat": self.create_client(GetMoveStatus, "/lite_move_controller/get_status"),
            "bstat": self.create_client(GetBridgeStatus, "/lite_bridge/get_status"),
            "ikq": self.create_client(QueryIk, "/lite_move_controller/ik_query"),
        }
        threading.Thread(target=self.pub_loop, daemon=True).start()
        self._recovering = False
        threading.Thread(target=self.watchdog, daemon=True).start()

    # ---------------- 发布线程（永不停） ----------------
    def cb(self, msg):
        with self.lock:
            self.meas = dict(zip(msg.name, msg.position))
            self.eff = dict(zip(msg.name, msg.effort))
            self.meas_t = time.monotonic()

    def watchdog(self):
        """自动恢复：桥仲裁掉 IDLE / 运控 FAULT 时，自己 clear_fault+enable 并冻结目标。

        为什么需要：瞬时的注入超时会让桥进 SAFE_HOLD、仲裁变 IDLE，手臂随即失力下垂，
        而且**不会自己恢复**（两次实测）。有了看门狗，最差只是抖一下，
        1 s 内自动接管回 MIT TRACKING。
        """
        import time as _t
        while rclpy.ok():
            _t.sleep(0.5)
            if self._recovering:
                continue
            try:
                st = self.status(verbose=False)
            except Exception:
                continue
            mode = st.get("bridge_mode")
            arb = st.get("arbitration")
            state = st.get("state")
            # DWELL 是**正常**空闲态（目标已到/尚未接到新任务），不是故障。
            # 把它当故障会让看门狗每 0.5 s "恢复"一次，而恢复末尾的
            # freeze() 会把 joint_tgt 改写成实测姿态 —— 刚下发的 goto 目标当场被抹掉。
            # 后果：臂只走一个 max_joint_step_rad(0.05 rad) 就停，残差恒定 0.045~0.05 rad、
            # 后续所有位姿测量全部失真，还被误判成"被桌面顶住/重力静差"。
            if state in ("RUNNING", "DWELL") and arb == "ACTIVE" and mode == "TRACKING":
                continue
            self._recovering = True
            try:
                log(f"WATCHDOG: state={state} arb={arb} mode={mode} -> 自动恢复")
                for key in ("clear_l", "clear_b", "enable"):
                    try:
                        self.call(key, Trigger.Request(), 3.0)
                    except Exception:
                        pass
                try:
                    self.call("source",
                              SetActiveSource.Request(source="lite_move_controller"), 3.0)
                    self.call("mode", SetMode.Request(protocol=255, mode=2, force=True), 3.0)
                except Exception:
                    pass
                _t.sleep(0.8)
                # 只有在"没有目标流"时才把目标锚到实测；pub_on 为真时目标流本身
                # 就是操作者的意图，freeze 会把它抹掉（见上）。
                if not self.pub_on:
                    self.freeze()
                    log("WATCHDOG: 已恢复，目标已冻结在实测姿态（无目标流）")
                else:
                    log("WATCHDOG: 已恢复，保留既有目标（目标流在发）")
            finally:
                self._recovering = False

    def pub_loop(self):
        period = 1.0 / RATE
        nxt = time.monotonic()
        while rclpy.ok():
            now = time.monotonic()
            if now < nxt:
                time.sleep(min(nxt - now, 0.002))
                continue
            nxt += period
            if nxt < now:
                nxt = now + period
            if not self.pub_on:
                continue
            with self.lock:
                lt, rt = self.joint_tgt["left"], self.joint_tgt["right"]
                mode = self.mode
                pp, pq = self.pose_p.copy(), self.pose_q.copy()
                self.seq += 1
                seq = self.seq
            msg = MoveTargetArray()
            stamp = self.get_clock().now().to_msg()
            if mode == "joint":
                if not lt or not rt:
                    continue
                for arm, q in (("left", lt), ("right", rt)):
                    it = MoveTarget()
                    it.header.stamp = stamp
                    it.header.frame_id = "world_root"
                    it.arm = arm
                    it.frame_id = "world_root"
                    it.target_type = MoveTarget.TARGET_JOINTS
                    it.joint_positions = [float(v) for v in q]
                    it.params_valid = False
                    it.timeout_ms = 1000.0
                    it.sequence = seq
                    msg.targets.append(it)
            else:
                # pose 模式：位姿目标发给 self.pose_arm，**另一条臂用关节目标锚住**，
                # 否则另一臂会因目标超时退化到 DWELL（原来这里 arm 写死 "right"，
                # 左臂根本没法走位姿通道，只能 goto/jpath）。
                pose_arm = getattr(self, "pose_arm", "right")
                other = "left" if pose_arm == "right" else "right"
                oq = lt if other == "left" else rt
                it = MoveTarget()
                it.header.stamp = stamp
                it.header.frame_id = "world_root"
                it.arm = pose_arm
                it.frame_id = "world_root"
                it.target_type = MoveTarget.TARGET_POSE
                it.position.x, it.position.y, it.position.z = [float(v) for v in pp]
                it.orientation.x, it.orientation.y = float(pq[0]), float(pq[1])
                it.orientation.z, it.orientation.w = float(pq[2]), float(pq[3])
                it.params_valid = False
                it.timeout_ms = 1000.0
                it.sequence = seq
                msg.targets.append(it)
                if oq:      # 另一臂仍用关节目标锚住
                    j = MoveTarget()
                    j.header.stamp = stamp
                    j.header.frame_id = "world_root"
                    j.arm = other
                    j.frame_id = "world_root"
                    j.target_type = MoveTarget.TARGET_JOINTS
                    j.joint_positions = [float(v) for v in oq]
                    j.params_valid = False
                    j.timeout_ms = 1000.0
                    j.sequence = seq
                    msg.targets.append(j)
            self.pub.publish(msg)

    # ---------------- 服务调用 ----------------
    def call(self, key, req, timeout=3.0):
        c = self.cli[key]
        if not c.wait_for_service(timeout_sec=min(2.0, timeout)):
            raise RuntimeError(f"service unavailable: {c.srv_name}")
        fut = c.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.005)
        if not fut.done():
            raise TimeoutError(c.srv_name)
        return fut.result()

    def snap(self):
        with self.lock:
            return dict(self.meas), dict(self.eff)

    def qr(self, arm="right"):
        pos, _ = self.snap()
        return [pos.get(n, 0.0) for n in (RIGHT if arm == "right" else LEFT)]

    def stability(self, names, dt=0.4):
        p0, _ = self.snap()
        a = [p0.get(n, 0.0) for n in names]
        time.sleep(dt)
        p1, _ = self.snap()
        b = [p1.get(n, 0.0) for n in names]
        return max(abs(x - y) for x, y in zip(a, b))

    def status(self, verbose=False):
        r = self.call("lstat", GetMoveStatus.Request(verbose=False), 2.0)
        b = self.call("bstat", GetBridgeStatus.Request(), 2.0)
        pos, eff = self.snap()
        st = r.status if (r and r.ok) else None
        out = {
            "ok": bool(r and r.ok),
            "state": st.state_name if st else "NA",
            "state_detail": st.state_detail if st else "",
            "control_mode": st.control_mode if st else "NA",
            "bridge_mode": b.mode_name if b else "NA",
            "arbitration": b.arbitration_state_name if b else "NA",
            "active_source": b.active_source if b else "",
            "safety_level": int(b.safety_level) if b else -1,
            "target_timeouts": st.target_timeouts if st else -1,
            "limit_clamped": st.limit_clamped if st else -1,
            "frames_published": st.frames_published if st else -1,
            "ik_status": list(st.ik_status_name) if st else [],
            "ik_residual_pos": [round(float(v), 5) for v in st.ik_residual_pos] if st else [],
            "pub_mode": self.mode,
            "target_right": [round(v, 5) for v in (self.joint_tgt["right"] or [])],
            "right": [round(pos.get(n, 0.0), 5) for n in RIGHT],
            "left": [round(pos.get(n, 0.0), 5) for n in LEFT],
            "gripper_mm": round(2 * pos.get("right_gripper", 0.0) * 1000, 2),
            "gripper_effort": round(eff.get("right_gripper", 0.0), 5),
            "left_gripper_mm": round(2 * pos.get("left_gripper", 0.0) * 1000, 2),
            "left_gripper_effort": round(eff.get("left_gripper", 0.0), 5),
            "joint_state_age_ms": round((time.monotonic() - self.meas_t) * 1000, 1) if self.meas_t else -1,
        }
        if verbose:
            out["pose_xyz"] = [round(float(v), 5) for v in self.pose_p]
            out["pose_quat"] = [round(float(v), 5) for v in self.pose_q]
        return out

    # ---------------- 动作原语 ----------------
    def wait_joints(self, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if all(n in self.meas for n in LEFT + RIGHT):
                    return True
            time.sleep(0.05)
        return False

    def freeze(self):
        pos, _ = self.snap()
        with self.lock:
            self.joint_tgt = {"left": [pos[n] for n in LEFT], "right": [pos[n] for n in RIGHT]}
            self.mode = "joint"

    def enable_stack(self):
        for key in ("clear_l", "clear_b", "enable"):
            try:
                r = self.call(key, Trigger.Request(), 4.0)
                log(f"{key}: {getattr(r, 'success', None)}")
            except Exception as exc:  # noqa: BLE001
                log(f"{key} failed: {exc}")
        time.sleep(0.3)
        for _ in range(5):
            r = self.call("source", SetActiveSource.Request(source="lite_move_controller"), 3.0)
            if getattr(r, "active_source", "") == "lite_move_controller":
                break
            time.sleep(0.15)
        r = self.call("mode", SetMode.Request(protocol=255, mode=2, force=True), 3.0)
        log(f"mode TRACKING ok={getattr(r, 'ok', '?')}")
        time.sleep(1.0)

    def wait_converge(self, arm, target, tol=0.02, timeout=40.0, settle=0.8,
                      still_win=2.5, still_eps=1.5e-4):
        """等到**真的到位**才返回。

        运控在关节目标下的实际速度只有 ~0.01–0.04 rad/s（远低于
        `max_joint_step_rad=0.05`/拍 的理论值），大跨度下探要 40–150 s。旧版到点就返回，
        结果后续阶段全在"臂还在爬"的情况下测量/下发，看到一堆自相矛盾的位姿，
        还误判成"被桌面顶住"。现在除了 `err < tol`，还要**实测关节在 still_win 秒内
        几乎不动**才算结束（真到不了时也不会傻等满 timeout）。
        """
        names = LEFT if arm == "left" else RIGHT
        t0 = time.monotonic()
        hist = []
        while time.monotonic() - t0 < timeout:
            pos, _ = self.snap()
            q = [pos.get(n, 0.0) for n in names]
            err = max(abs(a - t) for a, t in zip(q, target))
            if err < tol:
                break
            hist.append((time.monotonic(), q))
            while hist and time.monotonic() - hist[0][0] > still_win:
                hist.pop(0)
            if (len(hist) >= 2 and time.monotonic() - hist[0][0] >= still_win * 0.9
                    and max(abs(a - b) for a, b in zip(hist[0][1], q)) < still_eps):
                break                       # 真的停住了，再等也没用
            time.sleep(0.05)
        time.sleep(settle)
        pos, _ = self.snap()
        q = [pos[n] for n in names]
        err = max(abs(a - b) for a, b in zip(q, target))
        return {"converged": bool(err < tol), "error": round(float(err), 5),
                "stable": round(self.stability(names), 6),
                "q": [round(v, 5) for v in q],
                "elapsed": round(time.monotonic() - t0, 2)}

    def goto(self, arm, q, tol=0.02, timeout=40.0):
        if len(q) != 7:
            raise ValueError("need 7 joint values")
        with self.lock:
            self.mode = "joint"
            self.joint_tgt[arm] = [float(v) for v in q]
        log(f"goto {arm}: {[round(v, 4) for v in q]}")
        return self.wait_converge(arm, q, tol=tol, timeout=timeout)

    def jpath(self, arm, q1, dur=5.0, label="", mode="smooth"):
        """关节移动。默认 **smooth**：只下发一个静态目标，轨迹由运控自己规划。

        ⚠️ 为什么**不能**逐帧改目标（定位，实验记录 §10）：
        运控关节模式（`move_controller_node.cpp:solveJointArm`）在目标**一变**就
        重起一段时间基 Hermite：
            T = clamp(1.5 * Δmax / joint_speed_rad_s, 0.12, 20)     # 下限 120 ms
            段末端速度固定为 0（"到点静止"）
        我们原来按 50 Hz 喂小增量（Δ≈0.0016 rad / 20 ms），T 永远被钳在 0.12 s
        下限，于是**每 20 ms 就重起一段"到点静止"的曲线**、只执行 1/6 就被换掉
        ⇒ 天生走-停-走。实测指尖停滞帧 20~27%、单帧跳 1.5 mm，肉眼"一顿一顿"，
        左臂（摩擦更大）比右臂明显一倍。

        `run_circle_square.py` 的预摆位之所以丝滑：**发一个静态目标 8 s**，运控只
        规划一段长 Hermite（两端静止、C¹ 连续），速度剖面一次成型，没有反复起停。
        本函数照这个做法：目标写一次，`pub_loop` 按 50 Hz 持续重发（防目标超时退化
        成 DWELL/保持实测），我们只负责等它到位。

        `dur` 仅用于估算超时；实际速度由运控 `joint_speed_rad_s` 决定
        （峰值 0.25 rad/s、均值 ≈0.167 rad/s）。注意：本层**无法让关节走得更慢**——
        Δ 小于 ~0.02 rad 的段会被 0.12 s 下限吃掉，必然起停。
        `mode="stream"` 保留旧的 50 Hz 增量流，仅用于对照实验。
        """
        names = LEFT if arm == "left" else RIGHT
        pos, _ = self.snap()
        q0 = np.array([pos[n] for n in names], float)
        q1 = np.asarray(q1, float)
        span = float(np.max(np.abs(q1 - q0)))
        with self.lock:
            self.mode = "joint"
        # 运控 Hermite 段长 T = 1.5*span/0.25 ⇒ 理论耗时 6*span，再留余量
        timeout = max(12.0, 6.0 * span + 8.0)
        if mode == "stream":
            dur_lo = span / 0.25
            dur_hi = span / JPATH_MIN_SPD if span > 1e-6 else dur
            dur_eff = min(max(float(dur), dur_lo), max(dur_lo, dur_hi))
            n = max(8, int(dur_eff * RATE))
            log(f"jpath(stream) {arm}: span={span:.3f} rad, {n} 帧 / {n / RATE:.1f}s {label}")
            t0 = time.monotonic()
            for k in range(n + 1):
                sfr = k / n
                sm = sfr * sfr * (3 - 2 * sfr)
                with self.lock:
                    self.joint_tgt[arm] = [float(v) for v in (q0 + sm * (q1 - q0))]
                time.sleep(max(0.0, t0 + k / RATE - time.monotonic()))
            return self.wait_converge(arm, [float(v) for v in q1], tol=0.03, timeout=6.0)
        # ---- smooth：静态目标，运控自己规划一段长 Hermite ----
        log(f"jpath(smooth) {arm}: span={span:.3f} rad, 理论 {6.0 * span:.1f}s "
            f"(峰值 0.25 rad/s), 超时 {timeout:.0f}s {label}")
        with self.lock:
            self.joint_tgt[arm] = [float(v) for v in q1]
        r = self.wait_converge(arm, [float(v) for v in q1], tol=0.03, timeout=timeout)
        r["span"] = round(span, 4)
        return r

    def query(self, p, quat, arm=None):
        # 原来这里写死 req.arm="right"，左臂规划拿到的永远是右臂的结论。
        req = QueryIk.Request()
        req.arm = arm if arm in ("left", "right") else "right"
        req.frame_id = "world_root"
        req.position.x, req.position.y, req.position.z = [float(v) for v in p]
        req.orientation.x, req.orientation.y = float(quat[0]), float(quat[1])
        req.orientation.z, req.orientation.w = float(quat[2]), float(quat[3])
        # lite_ik_node 目前对**任何**点都返回 FAILED/pos_res=0.0
        # （message="无解：朝目标方向连最小一步都走不动"），连实测抓成功的点也一样，
        # 所以它的 status/pos_res **不可用来判定可达性**；这里只当参考。
        try:
            req.seed_joints = [float(v) for v in self.qr(req.arm)]
        except Exception:  # noqa: BLE001
            req.seed_joints = []
        req.want_joints = True
        r = self.call("ikq", req, 8.0)
        return {"ok": bool(r.ok), "status": int(r.ik_status), "status_name": r.ik_status_name,
                "pos_res": round(float(r.position_residual_norm), 5),
                "rot_res": round(float(r.orientation_residual_norm), 5),
                "saturated": list(r.saturated_joints)}

    def pose(self, p, quat, dur=4.0, label="", arm="right"):
        """一条 smoothstep(位置) + slerp(姿态) 的 50 Hz 位姿流（**左右臂都支持**）。"""
        arm = "left" if arm == "left" else "right"
        names = LEFT if arm == "left" else RIGHT
        p0, R0 = self.fk.pose(self.qr(arm), arm=arm)
        q0 = quat_from_R(R0)
        p1 = np.asarray(p, float)
        q1 = np.asarray(quat, float)
        n = max(4, int(dur * RATE))
        with self.lock:
            self.mode = "pose"
            self.pose_arm = arm
            self.pose_p, self.pose_q = p0.copy(), q0.copy()
        log(f"pose[{arm}] {label}: {np.round(p0, 4)} -> {np.round(p1, 4)} in {dur}s")
        t0 = time.monotonic()
        for k in range(1, n + 1):
            s = k / n
            sm = s * s * (3 - 2 * s)
            with self.lock:
                self.pose_p = p0 + sm * (p1 - p0)
                self.pose_q = slerp(q0, q1, sm)
            time.sleep(max(0.0, t0 + k / RATE - time.monotonic()))
        time.sleep(1.2)
        p_act, _ = self.fk.pose(self.qr(arm), arm=arm)
        return {"ok": True, "arm": arm, "target": [round(float(v), 5) for v in p1],
                "actual": [round(float(v), 5) for v in p_act],
                "err": round(float(np.linalg.norm(p_act - p1)), 5),
                "stable": round(self.stability(names), 6),
                "q": [round(float(v), 5) for v in self.qr(arm)]}

    # ---------------------------------------------------------------- 夹爪
    # 夹爪拆成两条独立通道，任何情况下都不在目标里"持续顶"（会把工件压坏）：
    #   * `gripper_open()`  —— 位置模式，按 API 给的归一化开度张开，带"跟不上就卸力"守护；
    #   * `gripper_close()` —— **力反馈**闭爪，一接触（走不动 或 力上升）立刻把目标改成实测值。
    # 铁律：任何情况下都不在下发目标里"持续顶"；判到顶就把目标应回实测位置。
    def _gpub(self, gname, u):
        from sensor_msgs.msg import JointState as JS
        if not hasattr(self, "gpub"):
            self.gpub = self.create_publisher(JS, "/gripper/command", 10)
        msg = JS()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [gname]
        msg.position = [float(max(0.0, min(1.0, float(u))))]
        self.gpub.publish(msg)

    def _gavg(self, gname, n=3, dt=0.05):
        """取 n 次 (位置, 力) 的平均，压掉单帧噪声。"""
        ps, es = [], []
        for _ in range(max(1, n)):
            pos, eff = self.snap()
            ps.append(float(pos.get(gname, 0.0)))
            es.append(float(eff.get(gname, 0.0)))
            time.sleep(dt)
        return sum(ps) / len(ps), sum(es) / len(es)

    def gripper_open(self, u, step=0.05, pause=0.30, hold=0.5, arm="right",
                     max_effort=0.60, stuck_tol=2.0e-4, stuck_n=2):
        """位置模式：按 API 的归一化开度 u∈[0,1] 张开（0=闭合，1=全开）。

        step 也是归一化（0.05 ≈ 单指 2.35 mm）。每步下发后读回实测：
          * 连续 stuck_n 步实测几乎不动（<stuck_tol）而目标还没到 → 卡住/到机械限位，
            立刻把目标改回实测位置（卸掉顶力）并退出；
          * |effort| 超过 max_effort → 同样改回实测位置退出。
        `aborted` 非空即"没按预期张开"，调用方必须当失败处理。
        """
        gname = f"{arm}_gripper"
        u = max(0.0, min(1.0, float(u)))
        p0, e0 = self._gavg(gname, 3, 0.05)
        cur = max(0.0, min(1.0, p0 / GRIPPER_FULL))
        log(f"gripper_open[{arm}] {cur:.3f} -> {u:.3f} (step {step}, 实测 {p0*1000:.1f} mm/指)")
        hist, aborted, stuck = [], None, 0
        prev = p0
        while abs(cur - u) > 1e-3:
            cur = cur + max(-step, min(step, u - cur))
            self._gpub(gname, cur)
            time.sleep(pause)
            p, e = self._gavg(gname, 3, 0.04)
            hist.append({"u": round(cur, 4), "mm": round(2 * p * 1000, 2),
                         "follow_err_mm": round((cur * GRIPPER_FULL - p) * 1000, 2),
                         "effort": round(e, 5)})
            stuck = stuck + 1 if abs(p - prev) < stuck_tol else 0
            prev = p
            if stuck >= stuck_n:
                aborted = f"no-follow: 连续 {stuck} 步实测不动（卡住或已到机械限位）"
            elif abs(e) > max_effort:
                aborted = f"effort {e:.3f} > {max_effort}"
            if aborted:
                log(f"  {aborted} → 目标改回实测 {p*1000:.1f} mm/指，停止")
                self._gpub(gname, p / GRIPPER_FULL)      # 卸力：目标 = 实测
                break
        time.sleep(hold)
        p, e = self._gavg(gname, 4, 0.05)
        mm = round(2 * p * 1000, 2)
        return {"mode": "open", "arm": arm, "u_cmd": round(cur, 4),
                "u_meas": round(p / GRIPPER_FULL, 4), "opening_mm": mm,
                "effort": round(e, 5), "aborted": aborted,
                "looks_like_object": 12.0 < mm < 70.0, "steps": hist}

    def gripper_close(self, step=0.02, pause=0.22, arm="right", u_min=0.0,
                      force_thr=None, backoff=0.5, hold=0.8, stuck_n=2):
        """**力反馈闭爪**：小步下压，接触即停，绝不压到硬限位。

        step 归一化（0.02 ≈ 单指 0.94 mm）。**主判据是机械事实**：
          跟随失败 —— 目标已走到 cur，实测落后 lag > 0.5*step 连续 stuck_n 步，
          说明爪子走不动了（夹到物体，或两指互抵到底）。
        力只作**绝对紧急兜底**（默认 |effort| > 0.60）：起步加速瞬间 effort 本来就会
        尖到 ~0.19，拿它做主判据会在空气中误判接触（实测：77.85 mm 假接触）。
        接触后：目标 = 实测位置 + backoff*step 的预载；若 |effort| 超紧急阈则退回实测位置。
        """
        gname = f"{arm}_gripper"
        p, e = self._gavg(gname, 5, 0.05)
        cur = max(0.0, min(1.0, p / GRIPPER_FULL))
        u_min = max(0.0, min(1.0, float(u_min)))
        log(f"gripper_close[{arm}] 从 {cur:.3f}（{2*p*1000:.1f} mm）开始力反馈下压")
        hist, contact, lag_n, prev = [], None, 0, p
        step_m = step * GRIPPER_FULL
        emerg = force_thr if force_thr is not None else 0.60
        while cur > u_min + 1e-6:
            cur = max(u_min, cur - step)
            self._gpub(gname, cur)
            time.sleep(pause)
            p, e = self._gavg(gname, 3, 0.04)
            lag = cur * GRIPPER_FULL - p
            hist.append({"u": round(cur, 4), "mm": round(2 * p * 1000, 2),
                         "lag_mm": round(lag * 1000, 2), "effort": round(e, 5)})
            prev = p
            lag_n = lag_n + 1 if lag > 0.5 * step_m else 0
            if lag_n >= stuck_n:
                contact = f"跟随失败（落后 {lag*1000:.2f} mm ≥ {0.5*step_m*1000:.2f} mm，连续 {lag_n} 步）"
            elif abs(e) > emerg:
                contact = f"力紧急兜底 |effort| {abs(e):.3f} > {emerg:.3f}"
            if contact:
                log(f"  接触: {contact} @ {2*p*1000:.1f} mm → 预载 {backoff:.2f} step")
                break
        contact_mm = round(2 * p * 1000, 2)
        if contact:
            # 预载保持（backoff*step ≈ 0.5 mm），力到紧急阈就退回零预载
            self._gpub(gname, p / GRIPPER_FULL + backoff * step)
            time.sleep(hold)
            p2, e2 = self._gavg(gname, 3, 0.05)
            if abs(e2) > emerg:
                self._gpub(gname, p / GRIPPER_FULL)     # 退回零预载
                time.sleep(0.4)
                p2, e2 = self._gavg(gname, 3, 0.05)
            p, e = p2, e2
        else:
            self._gpub(gname, cur)      # 一直没接触：保持（两指互抵时由 torque_limit 截断）
            time.sleep(hold)
            p, e = self._gavg(gname, 3, 0.05)
        mm = round(2 * p * 1000, 2)
        return {"mode": "force", "arm": arm, "u_cmd": round(cur, 4),
                "u_meas": round(p / GRIPPER_FULL, 4), "opening_mm": mm,
                "contact_mm": contact_mm if contact else None,
                "contact": contact, "effort": round(e, 5),
                # 夹住物体：用**接触开度**判定，不能用预载后的最终开度
                # （空夹时两指互抵在 ~0-3 mm，预载会把它顶到 ~4 mm，用 mm 判会误报）
                "held": bool(contact) and contact_mm > 8.0,
                "looks_like_object": bool(contact) and 12.0 < contact_mm < 88.0,
                "steps": hist}

    # 旧接口保留（只做位置模式张开），避免老脚本 import 失败
    def gripper(self, u, step=0.05, pause=0.30, max_effort=0.60, hold=0.5, arm="right"):
        return self.gripper_open(u, step, pause, hold, arm, max_effort)

    def hang(self):
        out = {}
        try:
            r = self.call("disable", Trigger.Request(), 6.0)
            out["disable"] = bool(getattr(r, "success", False))
        except Exception as exc:  # noqa: BLE001
            out["disable"] = str(exc)
        time.sleep(0.8)
        for mode, name in ((1, "HOLD"), (0, "ZERO_TORQUE")):
            try:
                r = self.call("mode", SetMode.Request(protocol=255, mode=mode, force=True), 6.0)
                out[name] = bool(getattr(r, "ok", False))
            except Exception as exc:  # noqa: BLE001
                out[name] = str(exc)
            time.sleep(0.8)
        self.pub_on = False
        return out

    # ---------------- 命令循环 ----------------
    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", PORT))
        srv.listen(8)
        srv.settimeout(0.5)
        log(f"motion service listening on {PORT}")
        while not self.should_quit and rclpy.ok():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            with conn:
                f = conn.makefile("rwb")
                line = f.readline()
                if not line:
                    continue
                try:
                    rep = self.dispatch(json.loads(line.decode()))
                except Exception as exc:  # noqa: BLE001
                    rep = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                try:
                    payload = json.dumps(rep, default=float)
                except Exception as exc:      # noqa: BLE001
                    payload = json.dumps({"ok": False, "error": f"serialize: {exc}"})
                f.write((payload + "\n").encode())
                f.flush()
        srv.close()

    def dispatch(self, req):
        cmd = req.get("cmd")
        if cmd == "state":
            return self.status(verbose=bool(req.get("verbose")))
        if cmd == "start":
            if not self.wait_joints():
                raise RuntimeError("no joint states")
            self.freeze()
            self.pub_on = True
            time.sleep(0.6)
            self.enable_stack()
            return {"ok": True, **self.status()}
        if cmd == "enable":
            self.enable_stack()
            return {"ok": True, **self.status()}
        if cmd == "jpath":
            return self.jpath(req["arm"], req["q"], req.get("dur", 5.0),
                              req.get("label", ""), req.get("mode", "smooth"))
        if cmd == "goto":
            return {"ok": True, **self.goto(req["arm"], req["q"],
                                            req.get("tol", 0.02), req.get("timeout", 40.0))}
        if cmd == "query":
            return {"ok": True, **self.query(req["p"], req["quat"], req.get("arm"))}
        if cmd == "pose":
            return self.pose(req["p"], req["quat"], req.get("dur", 4.0),
                             req.get("label", ""), arm=req.get("arm", "right"))
        if cmd == "stability":
            arm = req.get("arm", "right")
            return {"ok": True, "stable": self.stability(LEFT if arm == "left" else RIGHT,
                                                        req.get("dt", 0.5))}
        if cmd == "gripper":
            _arm = req.get("arm", "right")
            _mode = req.get("mode", "open")
            if _mode == "close":
                return {"ok": True, **self.gripper_close(
                    step=req.get("step", 0.02), pause=req.get("pause", 0.22),
                    arm=_arm, u_min=req.get("u_min", 0.0),
                    force_thr=req.get("force_thr"), backoff=req.get("backoff", 0.5),
                    hold=req.get("hold", 0.8))}
            return {"ok": True, **self.gripper_open(
                req["u"], req.get("step", 0.05), req.get("pause", 0.30),
                hold=req.get("hold", 0.5), arm=_arm,
                max_effort=req.get("max_effort", 0.60))}
        if cmd == "gripper_state":
            gname = f"{req.get('arm', 'right')}_gripper"
            p, e = self._gavg(gname, 5, 0.05)
            return {"ok": True, "arm": req.get("arm", "right"),
                    "opening_mm": round(2 * p * 1000, 2),
                    "u_meas": round(p / GRIPPER_FULL, 4),
                    "effort": round(e, 5)}
        if cmd == "hang":
            return {"ok": True, **self.hang(), **self.status()}
        if cmd == "quit":
            self.should_quit = True
            return {"ok": True, "bye": True}
        raise ValueError(f"unknown cmd {cmd}")


def main():
    rclpy.init()
    node = MotionServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    log("motion service up")
    try:
        node.serve()
    finally:
        node.pub_on = False
        time.sleep(0.2)
        node.destroy_node()
        rclpy.try_shutdown()
        log("motion service exit")


if __name__ == "__main__":
    main()
