#!/usr/bin/env python3
"""verify_hold_target.py —— 复现并判定 P0「目标中断 → 保持点被改成实测」

背景
----
旧行为（2026-12-01 真机）：关节目标流一中断，运控把“保持基准”同步成当前实测
（move_controller_node.cpp 的 solveJointArm，注释“保持实测，不沿用旧目标”），
之后每次 stop / disarm 都让受重力关节再偏一个稳态误差，实测表现为每点动一次
右肩 roll 就往外爬约 0.025 rad。

修复后：目标中断时保持**最后一个有效目标**（或在偏差超过阈值时才改用实测）。
本脚本在真机上复现同一场景，并给出判定：

    PASS  连续多次 stop 之间，被观察关节的**下发目标**保持不变
    FAIL  目标随 stop 变成实测（每轮再偏一个台阶）

它做的事
--------
1. 等 /joint_states、/lite_move_controller/status、/lite_bridge/motion_command；
2. 必要时调用 /lite_move_controller/enable（状态为 STANDBY 时）；
3. 通过 /lite_move_controller/joint_target（MoveTargetArray, TARGET_JOINTS）
   连续下发关节目标 hold-sec 秒，然后**停止下发**（= 目标中断）；
4. 等 settle-sec 秒，记录被观察关节的“下发目标 vs 实测”；
5. 重复 rounds 轮（每轮肘关节目标 ±delta 交替），打印表格与判定。

安全
----
* 只有显式加 --yes 才会真正下发指令；否则只记录（等同 --dry-run）。
* 下发前会检查 MoveStatus：FAULT/ERROR 直接退出，不硬来。
* 结束时默认**不** disable（保持控制器现状）；要收尾加 --disable-on-exit。

用法
----
  # 先只看参数与计划，不发指令
  ./tools/verify_hold_target.py

  # 真机复现（右臂，肘 ±0.05 rad，两轮）
  ./tools/verify_hold_target.py --yes

  # 换关节/幅度/轮数
  ./tools/verify_hold_target.py --yes --delta 0.05 --rounds 3 --watch right_shoulder_roll

  # 只记录 CSV，不发指令（人工点动，脚本旁路采样）
  ./tools/verify_hold_target.py --record-only
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

try:
    from move_msgs.msg import MoveStatus, MoveTarget, MoveTargetArray
    from robstride_msgs.msg import MotionCommand
except ImportError as exc:  # pragma: no cover
    sys.stderr.write(f"✗ 导入消息类型失败：{exc}\n"
                     "  先 source tools/env.sh（或 lite_ws/install/setup.bash）\n")
    raise SystemExit(2)


@dataclass
class Snapshot:
    t: float
    state: str
    cmd: float | None
    meas: float | None
    elbow_cmd: float | None
    elbow_meas: float | None


@dataclass
class StopPoint:
    round_idx: int
    cmd: float | None
    meas: float | None


class VerifyNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("verify_hold_target")
        self.args = args
        self.loc: dict[str, float] = {}
        self.cmd_pos: dict[str, float] = {}
        self.state = "?"
        self.state_detail = ""
        self.samples: list[Snapshot] = []
        self.stops: list[StopPoint] = []
        self.t0 = time.monotonic()
        self._seq = 0

        self.create_subscription(JointState, "/joint_states", self._on_js, 20)
        self.create_subscription(MotionCommand, "/lite_bridge/motion_command", self._on_cmd, 20)
        self.create_subscription(MoveStatus, "/lite_move_controller/status", self._on_status, 10)
        self.pub = self.create_publisher(MoveTargetArray, "/lite_move_controller/joint_target", 20)
        self.create_timer(0.1, self._sample)

    # ------------------------------------------------------------------ 回调
    def _on_js(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self.loc[name] = float(pos)

    def _on_cmd(self, msg: MotionCommand) -> None:
        for name, pos in zip(msg.joint_names, msg.position):
            self.cmd_pos[name] = float(pos)

    def _on_status(self, msg: MoveStatus) -> None:
        self.state = msg.state_name
        self.state_detail = getattr(msg, "state_detail", "")

    def _sample(self) -> None:
        if self.args.record_only and not self.args.yes:
            pass
        self.samples.append(Snapshot(
            t=time.monotonic() - self.t0,
            state=self.state,
            cmd=self.cmd_pos.get(self.args.watch),
            meas=self.loc.get(self.args.watch),
            elbow_cmd=self.cmd_pos.get(self.args.joint),
            elbow_meas=self.loc.get(self.args.joint),
        ))

    # ------------------------------------------------------------------ 环境
    def wait_ready(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            if self.loc and self.state != "?":
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return bool(self.loc) and self.state != "?"

    def call_enable(self) -> bool:
        cli = self.create_client(Trigger, "/lite_move_controller/enable")
        if not cli.wait_for_service(timeout_sec=3.0):
            print("  · /lite_move_controller/enable 不可用（跳过；若控制器已使能可忽略）")
            return False
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        ok = bool(fut.result() and fut.result().success)
        print(f"  {'✓' if ok else '✗'} enable：{getattr(fut.result(), 'message', '超时')}")
        return ok

    def call_disable(self) -> None:
        cli = self.create_client(Trigger, "/lite_move_controller/disable")
        if cli.wait_for_service(timeout_sec=2.0):
            fut = cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            print("  ✓ 已调用 disable")

    # ------------------------------------------------------------------ 目标
    # 与 lite_bringup 的 arm_joints 默认值一致（夹爪不走 joint_positions，
    # 由 MoveTarget.gripper 单独下发）。顺序错会让指令落到别的关节上。
    ARM_CANON = (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
        "wrist_yaw", "wrist_roll", "wrist_pitch",
    )

    def arm_joints(self) -> list[str]:
        """按运控期望的 canonical 顺序返回本臂 7 个关节（不含夹爪）。"""
        names = [f"{self.args.arm}_{s}" for s in self.ARM_CANON]
        missing = [n for n in names if n not in self.loc]
        if missing:
            raise RuntimeError(f"/joint_states 里缺少关节：{missing}")
        return names

    def publish_target(self, joints: list[str], positions: list[float]) -> None:
        msg = MoveTargetArray()
        mt = MoveTarget()
        mt.header.stamp = self.get_clock().now().to_msg()
        mt.target_type = MoveTarget.TARGET_JOINTS
        mt.arm = self.args.arm
        mt.frame_id = ""
        mt.joint_positions = [float(v) for v in positions]
        mt.params_valid = False
        mt.timeout_ms = float(self.args.target_timeout_ms)
        mt.sequence = int(self._seq)
        self._seq += 1
        msg.targets.append(mt)
        self.pub.publish(msg)

    def hold_for(self, joints: list[str], positions: list[float], seconds: float) -> None:
        rate = max(1.0, self.args.rate)
        period = 1.0 / rate
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            self.publish_target(joints, positions)
            rclpy.spin_once(self, timeout_sec=period)

    def write_csv(self) -> None:
        try:
            with open(self.args.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "state", "watch_cmd", "watch_meas", "elbow_cmd", "elbow_meas"])
                for s in self.samples:
                    w.writerow([
                        f"{s.t:.3f}", s.state,
                        "" if s.cmd is None else f"{s.cmd:.6f}",
                        "" if s.meas is None else f"{s.meas:.6f}",
                        "" if s.elbow_cmd is None else f"{s.elbow_cmd:.6f}",
                        "" if s.elbow_meas is None else f"{s.elbow_meas:.6f}",
                    ])
        except OSError as exc:
            print(f"  ! CSV 写入失败：{exc}")

    # ------------------------------------------------------------------ 判定
    def verdict(self) -> tuple[bool, str]:
        cmds = [s.cmd for s in self.stops if s.cmd is not None]
        if len(cmds) < 2:
            return False, "stop 采样不足（需要至少 2 次），无法判定"
        spread = max(cmds) - min(cmds)
        if spread <= 0.002:
            return True, f"目标在 {len(cmds)} 次 stop 间保持不变（极差 {spread:.4f} rad）"
        return False, (f"目标随 stop 变化（极差 {spread:.4f} rad，> 0.002）"
                       "→ 仍是旧行为：保持点被同步成实测")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="复现并判定「目标中断 → 保持点被改成实测」的 P0 问题",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--arm", default="right", choices=["right", "left"], help="操作哪条臂")
    p.add_argument("--joint", default="", help="用来点动的关节（默认 <arm>_elbow_pitch）")
    p.add_argument("--watch", default="", help="用来判定的关节（默认 <arm>_shoulder_roll）")
    p.add_argument("--delta", type=float, default=0.05, help="点动幅度 rad")
    p.add_argument("--hold-sec", type=float, default=1.0, help="每轮持续下发目标的秒数")
    p.add_argument("--settle-sec", type=float, default=2.5, help="停止下发后等待稳定的秒数")
    p.add_argument("--rounds", type=int, default=2, help="点动+stop 的轮数")
    p.add_argument("--rate", type=float, default=20.0, help="目标下发频率 Hz")
    p.add_argument("--target-timeout-ms", type=float, default=500.0,
                   help="MoveTarget.timeout_ms（超过即视为目标陈旧）")
    p.add_argument("--csv", default="/tmp/hold_target_check.csv", help="采样落盘路径")
    p.add_argument("--yes", action="store_true", help="确认下发运动指令（否则只记录）")
    p.add_argument("--record-only", action="store_true",
                   help="完全不下发，只记录（配合人工点动）")
    p.add_argument("--disable-on-exit", action="store_true", help="结束时调用 disable")
    p.add_argument("--timeout", type=float, default=15.0, help="等话题/状态的秒数")
    a = p.parse_args()
    a.joint = a.joint or f"{a.arm}_elbow_pitch"
    a.watch = a.watch or f"{a.arm}_shoulder_roll"
    return a


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = VerifyNode(args)
    try:
        print(f"关节：点动 {args.joint}（±{args.delta} rad），判定 {args.watch}")
        print(f"目标话题：/lite_move_controller/joint_target；观察：/joint_states + /lite_bridge/motion_command")

        if not node.wait_ready(args.timeout):
            print("✗ 等不到 /joint_states 或 /lite_move_controller/status。先起 bringup + move_controller。")
            return 1
        print(f"  当前状态：{node.state}")
        if node.state in ("FAULT", "ERROR"):
            print(f"✗ Move 处于 {node.state}：{node.state_detail}；先恢复再验证。")
            return 1

        if not args.yes or args.record_only:
            print("\n== 只记录模式（未下发任何指令）==")
            print("  现在请人工点动关节并 stop；脚本按 10 Hz 采 /tmp/hold_target_check.csv")
            print("  Ctrl+C 结束。")
            try:
                while rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.1)
            except KeyboardInterrupt:
                pass
            node.write_csv()
            return 0

        print("\n⚠️  即将下发关节目标，请确认手臂周围无人、急停在手。")
        if node.state in ("STANDBY", "IDLE"):
            node.call_enable()

        joints = node.arm_joints()
        idx_elbow = joints.index(args.joint) if args.joint in joints else None
        if idx_elbow is None:
            print(f"✗ {args.joint} 不在本臂关节列表里：{joints}")
            return 1
        base = [node.loc[n] for n in joints]
        print(f"  本臂关节（{len(joints)}）：{joints}")

        # 预热：先稳住当前姿态
        node.hold_for(joints, base, 0.5)
        time.sleep(0.2)

        for r in range(args.rounds):
            sign = 1.0 if r % 2 == 0 else -1.0
            target = list(base)
            target[idx_elbow] += sign * args.delta
            print(f"\n== 第 {r + 1}/{args.rounds} 轮：{args.joint} {sign:+.2f}×{args.delta} = "
                  f"{target[idx_elbow]:+.4f} rad ==")
            node.hold_for(joints, target, args.hold_sec)
            print("  目标流已中断（stop），等待稳定…")
            end = time.monotonic() + args.settle_sec
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
            node.stops.append(StopPoint(r, node.cmd_pos.get(args.watch), node.loc.get(args.watch)))
            print(f"  {args.watch}: 目标={node.cmd_pos.get(args.watch)}  实测={node.loc.get(args.watch)}")

        node.write_csv()

        base_elbow = base[idx_elbow]
        elbow_cmds = [x.elbow_cmd for x in node.samples if x.elbow_cmd is not None]
        moved = max((abs(v - base_elbow) for v in elbow_cmds), default=0.0)
        if moved < args.delta * 0.5:
            print(f"\n✗ 无法判定：{args.joint} 的下发目标最大只到 "
                  f"{base_elbow + moved:+.4f} rad（期望 ±{args.delta}）")
            print("  通常说明 joint_positions 长度/顺序不符被运控丢弃，"
                  "或 Move 没进 TRACKING。看运控日志里的“关节目标长度”告警。")
            print(f"采样已写入 {args.csv}")
            return 2

        print("\n== 结果 ==")
        print(f"{'轮次':<6}{'目标':>12}{'实测':>12}{'偏差':>10}")
        for s in node.stops:
            c = "—" if s.cmd is None else f"{s.cmd:.4f}"
            m = "—" if s.meas is None else f"{s.meas:.4f}"
            d = "—" if s.cmd is None or s.meas is None else f"{s.meas - s.cmd:+.4f}"
            print(f"{s.round_idx + 1:<6}{c:>12}{m:>12}{d:>10}")

        ok, why = node.verdict()
        print(f"\n{'✓ PASS' if ok else '✗ FAIL'}：{why}")
        print(f"采样已写入 {args.csv}")
        return 0 if ok else 1
    finally:
        if args.yes and args.disable_on_exit:
            node.call_disable()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
