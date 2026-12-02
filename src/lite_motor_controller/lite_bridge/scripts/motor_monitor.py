#!/usr/bin/env python3
"""motor_monitor —— 电机监控面板：**目标 vs 实际** + 力矩饱和判定。

与 `lite_moveit/scripts/motor_monitor.py` 的区别
------------------------------------------------
    原版                         本版
    ─────────────────────────    ──────────────────────────────────────
    只显示实际位置               增加「目标 / 实际 / 误差」三列
    力矩只按绝对阈值变色          按**每关节额定值**显示占比 → 一眼看出饱和
    限位/阈值硬编码在脚本里       从 `robot_description` **自动读取**
    夹爪按 rad 换算（错的）       夹爪单独按 **mm** 显示
    ——                            `--once` 快照模式，便于贴日志/脚本采集

为什么要看「目标 vs 实际」和「占额定%」
----------------------------------------
CSP 下电机的力矩是**闭环算出来的**：

    loc_ref − 实测 → ×loc_kp → 速度环 → 电流环 → 力矩（封顶于 limit_cur）

所以「目标与实际差很大 + 力矩顶在额定」= **饱和**。饱和的后果是双重的：

    · 顶不住 → 用手就能顺着重力方向推走（"某些位置特别容易推动"）
    · 长期跑在 100% 的 limit_cur → **发热**

**饱和比"留余量但不饱和"更热** —— 这是排查「某个关节位置相关地变软 + 发烫」
时最直接的证据。占用率那一列到 90% 以上就要注意，到 100% 就是饱和了。

目标位置的来源
--------------
驱动**不发布**目标，所以本节点订阅**控制器命令话题**（`JointCommand`）：

    MIT: /tracking_controller/command
    CSP: /csp_tracking_controller/command

注意这是**驱动钳位之前**的关节空间目标；驱动随后会做
`raw_position_from_joint()` 换算并按关节行程钳位。对本诊断够用。

⚠️ **该话题不是 latched 的**，所以只有**源正在发命令时**才看得到目标：

    mode7 + 源在跑   → 目标持续刷新，误差有意义
    mode6 / 源停了   → 目标列显示 `--`（控制器内部仍锁存着它，但没暴露出来）
    `--once`         → 必须在**源正在发**的时候跑，否则收不到目标

**力矩/占额那一列不受此影响** —— 它来自 `/joint_states`，任何时候都有效。
排查「位置相关地变软 + 发热」时，占额到 90% 以上就是饱和，不必等目标。

用法
----
    # 整机起来之后（另一个终端）
    ros2 run lite_bridge motor_monitor

    # 打印一次快照就退出 —— 排查时最有用，可以直接把结果贴出来
    ros2 run lite_bridge motor_monitor --once

    # 也可直接跑（source 过工作区即可）
    python3 src/lite_bridge/scripts/motor_monitor.py --once

    # 改刷新率 / 话题
    ros2 run lite_bridge motor_monitor --ros-args -p rate:=20.0
    ros2 run lite_bridge motor_monitor --ros-args \
        -p joint_state_topic:=/joint_states \
        -p command_topics:="[/csp_tracking_controller/command]"
"""

import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState

try:
    from robstride_msgs.msg import JointCommand
except ImportError:  # 允许在没 source robstride_msgs 时报错更清楚
    print('错误：找不到 robstride_msgs。请先 source 工作区：\n'
          '  source /opt/ros/jazzy/setup.bash\n'
          '  source install/setup.bash', file=sys.stderr)
    raise

# ---------------------------------------------------------------------------
# ANSI
# ---------------------------------------------------------------------------
CLEAR = '\033[2J\033[H'
HIDE_CURSOR = '\033[?25l'
SHOW_CURSOR = '\033[?25h'
BOLD = '\033[1m'
DIM = '\033[2m'
RESET = '\033[0m'
GREEN = '\033[32m'
YELLOW = '\033[33m'
RED = '\033[31m'
CYAN = '\033[36m'
MAGENTA = '\033[35m'
HEADER = CYAN + BOLD

ARM_ORDER = [
    'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw',
    'elbow_pitch', 'wrist_yaw', 'wrist_roll', 'wrist_pitch',
]

# 关节限位兜底（robot_description 取不到时用）。
LIMITS_FALLBACK = {
    'left_shoulder_pitch': (-3.1416, 0.7854),
    'left_shoulder_roll': (-1.5708, 1.9199),
    'left_shoulder_yaw': (-1.5708, 1.5708),
    'left_elbow_pitch': (-2.3562, 0.0),
    'left_wrist_yaw': (-1.5708, 1.5708),
    'left_wrist_roll': (-0.6981, 0.6981),
    'left_wrist_pitch': (-0.7854, 0.7854),
    'right_shoulder_pitch': (-3.1416, 0.7854),
    'right_shoulder_roll': (-1.9199, 1.5708),
    'right_shoulder_yaw': (-1.5708, 1.5708),
    'right_elbow_pitch': (0.0, 2.3562),
    'right_wrist_yaw': (-1.5708, 1.5708),
    'right_wrist_roll': (-0.6981, 0.6981),
    'right_wrist_pitch': (-0.7854, 0.7854),
}

# 额定力矩保护值兜底（= URDF max_safe_torque，CSP 的 limit_cur 由它折算）。
RATED_FALLBACK = {
    'shoulder_pitch': 7.0,    # rs-02
    'shoulder_roll': 5.0,     # rs-00
    'shoulder_yaw': 5.0,      # rs-00
    'elbow_pitch': 5.0,       # rs-00
    'wrist_yaw': 1.8,         # rs-05
    'wrist_roll': 1.8,        # rs-05
    'wrist_pitch': 1.8,       # rs-05
    'gripper': 1.8,           # rs-05
}

# 饱和判据：占用率 ≥ 该值视为饱和（持续满电流 → 发热）。
SATURATION_RATIO = 0.90
WARN_RATIO = 0.70
# 误差判据（度）
ERR_WARN_DEG = 1.0
ERR_BAD_DEG = 3.0


def _fallback_rated(joint_name):
    for key, val in RATED_FALLBACK.items():
        if joint_name.endswith(key) or key in joint_name:
            return val
    return 0.0


# ---------------------------------------------------------------------------
def parse_robot_description(xml_text):
    """从 robot_description 里取出关节限位与力矩上限。

    返回 (limits, rated, peak, models)：
        limits[name] = (lower, upper)   rad（或夹爪的米）
        rated[name]  = max_safe_torque  N·m —— **CSP 的力矩上限来源**
        peak[name]   = torque_limit     N·m —— 峰值（仅作参考）
        models[name] = 'rs-02' 等
    """
    limits, rated, peak, models = {}, {}, {}, {}
    if not xml_text:
        return limits, rated, peak, models
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        print(f'警告：robot_description 解析失败（{exc}），改用内置兜底表',
              file=sys.stderr)
        return limits, rated, peak, models

    # URDF 关节段：<joint><limit lower= upper=/>
    for j in root.findall('joint'):
        lim = j.find('limit')
        if lim is None:
            continue
        lo, hi = lim.get('lower'), lim.get('upper')
        if lo is not None and hi is not None:
            try:
                limits[j.get('name')] = (float(lo), float(hi))
            except ValueError:
                pass

    # ros2_control 段：<ros2_control><joint name=><param name= .../>
    for rc in root.findall('ros2_control'):
        for j in rc.findall('joint'):
            name = j.get('name')
            for p in j.findall('param'):
                pname, ptext = p.get('name'), (p.text or '').strip()
                if pname == 'model':
                    models[name] = ptext
                    continue
                if pname not in ('max_safe_torque', 'torque_limit'):
                    continue
                try:
                    val = float(ptext)
                except ValueError:
                    continue
                if pname == 'max_safe_torque':
                    rated[name] = val
                else:
                    peak[name] = val
    return limits, rated, peak, models


def fetch_robot_description(node, timeout=5.0):
    """向 /robot_state_publisher 要 robot_description。取不到返回 None。"""
    cli = node.create_client(
        GetParameters, '/robot_state_publisher/get_parameters')
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    req = GetParameters.Request()
    req.names = ['robot_description']
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if not fut.done() or fut.result() is None:
        return None
    vals = fut.result().values
    if not vals or not vals[0].string_value:
        return None
    return vals[0].string_value


# ---------------------------------------------------------------------------
class MotorMonitor(Node):

    def __init__(self):
        super().__init__('motor_monitor')

        self.declare_parameter('rate', 10.0)
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('command_topics', [
            '/tracking_controller/command',
            '/csp_tracking_controller/command',
        ])
        # 目标超过这么久没更新就标成"陈旧"（控制器仍在锁存它，但源已停）
        self.declare_parameter('target_stale_s', 1.0)
        self.declare_parameter('once', False)

        self._rate = max(0.5, float(self.get_parameter('rate').value))
        self._stale_s = float(self.get_parameter('target_stale_s').value)
        self._once = bool(self.get_parameter('once').value) or ('--once' in sys.argv)

        self._lock = threading.Lock()
        self._names = []
        self._pos = []
        self._vel = []
        self._eff = []
        self._target = {}          # name -> 目标位置
        self._target_t = 0.0       # 目标最近一次到达时刻
        self._target_src = ''

        js_topic = self.get_parameter('joint_state_topic').value
        cmd_topics = list(self.get_parameter('command_topics').value)

        # --- 关节实际状态 ---
        self.create_subscription(JointState, js_topic, self._on_joint_state, 10)

        # --- 目标：控制器命令话题（驱动不发布目标）---
        for t in cmd_topics:
            self.create_subscription(
                JointCommand, t,
                lambda msg, topic=t: self._on_command(msg, topic), 10)
        self.get_logger().info(
            f'订阅实际={js_topic}，目标={cmd_topics}')

        # --- 从 robot_description 取逐关节限位与额定力矩 ---
        self._limits = dict(LIMITS_FALLBACK)
        self._rated = {}
        self._peak = {}
        self._models = {}
        urdf = fetch_robot_description(self)
        if urdf:
            lim, rated, peak, models = parse_robot_description(urdf)
            if lim:
                self._limits.update(lim)
            if rated:
                self._rated = rated
            if peak:
                self._peak = peak
            if models:
                self._models = models
            self.get_logger().info(
                f'已从 robot_description 读取 {len(rated)} 个关节的额定力矩、'
                f'{len(lim)} 个限位')
        else:
            self.get_logger().warn(
                '取不到 robot_description（/robot_state_publisher 没起？）'
                '—— 限位用内置兜底表，额定力矩按关节名推断')

        self._running = True
        signal.signal(signal.SIGINT, self._on_signal)
        signal.signal(signal.SIGTERM, self._on_signal)

    # -- 数据回调 ----------------------------------------------------------
    def _on_signal(self, signum, frame):
        self._running = False

    def _on_joint_state(self, msg: JointState):
        n = len(msg.name)
        vel = list(msg.velocity) if len(msg.velocity) == n else [0.0] * n
        eff = list(msg.effort) if len(msg.effort) == n else [0.0] * n
        with self._lock:
            self._names = list(msg.name)
            self._pos = [float(p) for p in msg.position]
            self._vel = [float(v) for v in vel]
            self._eff = [float(e) for e in eff]

    def _on_command(self, msg, topic):
        with self._lock:
            for i, name in enumerate(msg.joint_names):
                if i < len(msg.position):
                    self._target[name] = float(msg.position[i])
            self._target_t = time.monotonic()
            self._target_src = topic.rsplit('/', 2)[-2] if '/' in topic else topic

    def _snapshot(self):
        with self._lock:
            return (list(self._names), list(self._pos), list(self._vel),
                    list(self._eff), dict(self._target), self._target_t,
                    self._target_src)

    # -- 判定 --------------------------------------------------------------
    def _rated_for(self, name):
        if name in self._rated:
            return self._rated[name]
        return _fallback_rated(name)

    def _is_gripper(self, name):
        return 'gripper' in name and 'passive' not in name

    # -- 渲染 --------------------------------------------------------------
    def _render(self):
        names, pos, vel, eff, target, t_t, t_src = self._snapshot()
        if not names:
            return CLEAR + '等待 /joint_states …（驱动起了吗？）\n'

        stale = (time.monotonic() - t_t) > self._stale_s if t_t else True
        have_target = bool(target)

        out = [CLEAR]
        out.append(f'{HEADER}{" MOTOR MONITOR  (目标 vs 实际) ":=^96}{RESET}\n')
        if have_target:
            mark = f'{YELLOW}陈旧{RESET}' if stale else f'{GREEN}新鲜{RESET}'
            out.append(f'  目标来源: {t_src}  [{mark}]'
                       f'   额定: URDF max_safe_torque（CSP 的 limit_cur 由它折算）\n')
        else:
            out.append(f'  {YELLOW}未收到任何目标{RESET}'
                       f'（mode5/6 无数据源时正常；mode7 下应持续有）\n')
        out.append('\n')
        out.append(f'{HEADER}  {"关节":22s} {"目标":>8s} {"实际":>8s} '
                   f'{"误差":>8s} {"v":>7s} {"力矩":>7s} {"额定":>6s} '
                   f'{"占额":>6s}{RESET}\n')

        rows_sat, rows_err, max_t = [], [], [0.0, '']   # max_t 用 list 便于回写
        for prefix in ('left_', 'right_'):
            out.append(f'\n{BOLD}  {"左臂" if prefix == "left_" else "右臂"}{RESET}\n')
            for key in ARM_ORDER:
                name = prefix + key
                out.append(self._row(name, names, pos, vel, eff, target,
                                     rows_sat, rows_err, max_t))
        # 夹爪
        grippers = [n for n in names if self._is_gripper(n)]
        if grippers:
            out.append(f'\n{BOLD}  夹爪（单位 mm）{RESET}\n')
            for name in sorted(grippers):
                out.append(self._row(name, names, pos, vel, eff, target,
                                     rows_sat, rows_err, max_t, unit='mm'))

        out.append(f'\n{"-" * 94}\n')
        tot = sum(abs(e) for e in eff)
        out.append(f'  总 |力矩| = {tot:6.2f} N·m')
        if max_t[1]:
            out.append(f'   最大: {max_t[1]} @ {max_t[0]:.2f} N·m')
        out.append('\n')

        if rows_sat:
            out.append(f'  {RED}{BOLD}⚠ 饱和（≥{SATURATION_RATIO:.0%} 额定）: '
                       f'{len(rows_sat)} 个 —— {", ".join(rows_sat)}{RESET}\n')
            out.append(f'    {DIM}饱和 = 顶不住（推得动）+ 持续满电流 → 发热。'
                       f'若位置相关地出现，多半是 max_safe_torque 对该姿态不够。'
                       f'{RESET}\n')
        else:
            out.append(f'  {GREEN}无饱和关节{RESET}\n')
        if rows_err:
            out.append(f'  {YELLOW}误差 >{ERR_BAD_DEG}° : {len(rows_err)} 个 —— '
                       f'{", ".join(rows_err)}{RESET}\n')
        return ''.join(out)

    def _row(self, name, names, pos, vel, eff, target, rows_sat, rows_err,
             max_t, unit='deg'):
        if name not in names:
            return f'  {DIM}{name:22s}  (无数据){RESET}\n'
        i = names.index(name)
        p, v, e = pos[i], vel[i], eff[i]
        scale = 1000.0 if unit == 'mm' else 57.2958   # m→mm / rad→deg
        tgt = target.get(name)
        tgt_s = f'{tgt * scale:8.3f}' if tgt is not None else f'{"--":>8s}'
        if tgt is None:
            err_s, col = f'{"--":>8s}', DIM
        else:
            err = tgt - p
            err_deg = err * scale
            a = abs(err_deg)
            col = RED if a > ERR_BAD_DEG else (YELLOW if a > ERR_WARN_DEG else GREEN)
            err_s = f'{col}{err_deg:+8.2f}{RESET}'
            if a > ERR_BAD_DEG:
                rows_err.append(f'{name.split("_", 1)[-1]}({err_deg:+.1f}°)')

        rated = self._rated_for(name)
        if rated > 0:
            ratio = abs(e) / rated
            if ratio >= SATURATION_RATIO:
                tcol, mark = RED + BOLD, ' <<饱和'
                rows_sat.append(f'{name.split("_", 1)[-1]}({ratio:.0%})')
            elif ratio >= WARN_RATIO:
                tcol, mark = YELLOW, ''
            else:
                tcol, mark = GREEN, ''
            ratio_s = f'{tcol}{ratio * 100:5.0f}%{RESET}'
            rated_s = f'{rated:6.1f}'
        else:
            tcol, mark, ratio_s, rated_s = DIM, '', f'{"--":>6s}', f'{"--":>6s}'

        if abs(e) > abs(max_t[0]):
            max_t[0], max_t[1] = e, name

        return (f'  {name:22s} {tgt_s} {p * scale:8.3f} {err_s} '
                f'{v:7.3f} {tcol}{e:7.2f}{RESET} {rated_s} {ratio_s}{mark}\n')

    # -- 主循环 ------------------------------------------------------------
    def run(self):
        """交互模式：清屏 + 定时重绘，直到 Ctrl-C。"""
        sys.stdout.write(HIDE_CURSOR)
        try:
            while self._running and rclpy.ok():
                sys.stdout.write(self._render())
                sys.stdout.flush()
                time.sleep(1.0 / self._rate)
        finally:
            sys.stdout.write(SHOW_CURSOR)
            sys.stdout.flush()


def run_once(node, data_timeout=3.0, target_grace=0.5):
    """快照模式：手动 spin 到拿到数据，打印一次就返回（不清屏，可贴日志）。"""
    deadline = time.monotonic() + data_timeout
    got = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        with node._lock:
            got = bool(node._names)
        if got:
            break
    if not got:
        print('超时：没收到 /joint_states —— 驱动/broadcaster 起了吗？')
        return 1
    # 再转一小会儿，让目标帧（另一个话题）也到达
    deadline = time.monotonic() + target_grace
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    sys.stdout.write(node._render())
    sys.stdout.flush()
    return 0


def main(args=None):
    argv = [a for a in (args if args is not None else sys.argv) if a != '--once']
    once_cli = '--once' in (args if args is not None else sys.argv)
    rclpy.init(args=argv)
    node = MotorMonitor()
    once = once_cli or node._once
    spinner = None
    rc = 0
    try:
        if once:
            rc = run_once(node)
        else:
            spinner = threading.Thread(target=lambda: rclpy.spin(node),
                                       daemon=True)
            spinner.start()
            node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        if spinner:
            spinner.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
