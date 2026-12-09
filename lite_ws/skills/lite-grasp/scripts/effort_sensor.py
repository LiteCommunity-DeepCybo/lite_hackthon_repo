#!/usr/bin/python3
"""关节力矩（effort）传感器 —— 判断"夹爪已经顶到东西了"。

为什么需要：用户指出，夹爪碰到纸箱面后还在往下使劲，把空心纸盒夹烂。
位置判据（命令到了、实测没到）有滞后，而且分不清"走得慢"和"顶住了"；
力矩是**直接**的证据：阻抗控制下顶住时关节会持续输出反力矩。

数据源：`/joint_states` 的 `effort`（motion_service 内部 `self.eff` 用的也是这个，
但它的 `status()` 没暴露出来，所以这里自己订阅一条轻量 topic）。

实测基线（/23 本机，右臂）：
    自由运动 Δeff 峰值  0.08 ~ 0.32 N·m
    顶住（走到工作空间边界/压到硬物） Δeff  0.47 → 0.71 → **0.98~1.0 饱和**
所以阈值取 **0.45 N·m**（留 40% 余量）就能在"刚开始使劲"时抓到。
"""
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

LEFT = ["left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow_pitch", "left_wrist_yaw", "left_wrist_roll", "left_wrist_pitch"]
RIGHT = ["right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
         "right_elbow_pitch", "right_wrist_yaw", "right_wrist_roll", "right_wrist_pitch"]

THR_D_EFF = 0.40          # N·m，增量阈值（只看俯仰关节）
THR_LAG_CONTACT = 0.004   # m，同一时刻位置也要"跟不上"才算接触（双判据，宁晚勿误）
# ⚠️ 为什么只统计俯仰关节：实测，竖直下探时 wrist_roll / shoulder_yaw
#    的自由波动就能到 0.45~0.57（旋转关节对重力不敏感、friction 起伏大），
#    与"顶住"完全重叠；而**承担竖直载荷**的三个 pitch 关节很干净：
#        自由下探 0.13~0.24   →   顶住 0.418 → 0.675 → 1.0 饱和
PITCH_KEYS = ("shoulder_pitch", "elbow_pitch", "wrist_pitch")


class EffortSensor:
    _cache = {}

    @classmethod
    def get(cls, arm="right", only_pitch=True):
        """进程内复用同一个订阅者。

        rclpy 的 executor 只能 spin 一次，重复 `rclpy.spin()` 会抛
        "Executor is already spinning"（遇到过）。
        """
        key = (arm, only_pitch)
        inst = cls._cache.get(key)
        if inst is None or not getattr(inst, "ok", False):
            inst = cls(arm=arm, only_pitch=only_pitch)
            cls._cache[key] = inst
        return inst

    def __init__(self, arm="right", only_pitch=True):
        self.arm = arm
        names = LEFT if arm == "left" else RIGHT
        # 只保留俯仰关节（同时记录完整列表便于日志）
        self.all_names = names
        self.names = [n for n in names if (not only_pitch or n.split("_", 1)[1] in PITCH_KEYS)]
        if not self.names:
            self.names = names
        self._lock = threading.Lock()
        self._eff = {}
        self._t = 0.0
        self._node = None
        self.ok = False
        try:
            if not rclpy.ok():
                rclpy.init()
            import uuid
            self._node = Node(f"lite_effort_sensor_{uuid.uuid4().hex[:6]}")
            self._node.create_subscription(JointState, "/joint_states", self._cb, 20)
            threading.Thread(target=rclpy.spin, args=(self._node,), daemon=True).start()
            for _ in range(20):          # 最多等 2 s，直到真收到一帧
                time.sleep(0.1)
                if self._eff:
                    break
            self.ok = bool(self._eff)
        except Exception:      # noqa: BLE001
            self.ok = False

    def _cb(self, msg):
        with self._lock:
            self._eff = dict(zip(msg.name, msg.effort))
            self._t = time.monotonic()

    def vec(self, n=3, dt=0.03):
        acc = [0.0] * len(self.names)
        for _ in range(max(1, n)):
            with self._lock:
                v = [float(self._eff.get(k, 0.0)) for k in self.names]
            acc = [a + b for a, b in zip(acc, v)]
            time.sleep(dt)
        return [a / max(1, n) for a in acc]

    def baseline(self, n=5):
        return self.vec(n)

    def delta(self, base, n=3):
        """返回 (max|Δeff|, 关节名, 完整 Δeff 向量)。"""
        cur = self.vec(n)
        dv = [c - b for c, b in zip(cur, base)]
        i = max(range(len(dv)), key=lambda k: abs(dv[k]))
        return abs(dv[i]), self.names[i], [round(v, 3) for v in dv]

    def touched(self, base, thr=THR_D_EFF):
        d, which, dv = self.delta(base)
        return {"touched": bool(d > thr), "d_eff": round(d, 3), "joint": which,
                "vec": dv, "thr": thr}
