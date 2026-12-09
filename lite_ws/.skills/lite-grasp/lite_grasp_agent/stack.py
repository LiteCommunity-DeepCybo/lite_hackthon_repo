#!/usr/bin/env python3
"""整套栈的启停（给 MCP 工具用，等价于 scripts/legacy/up.sh + scripts/legacy/down.sh（已淘汰））。

为什么需要它：dsh 里注册的是工具，`grasp_service_start` 只拉起"唯一发布者运动服务"，
而它依赖 bringup（16 关节反馈）、运控（lite_move_controller）和头相机（RealSense）。
把这三样也做成工具后，板端一句"抓桌上的泡沫"就能从起栈跑到下垂。

安全约束：
  * 绑核**自适应**（SKILL §0.6）：不写死核号，由 `cpu_layout.py` 按本机拓扑分配
    control / motion / camera / flow；显式 LITE_* 环境变量优先。
    `ros2-shield` 是真隔离器时 control 交给它；是 `exec "$@"` 空壳时用 taskset 钉快核。
    运动服务(motion_service)永远不进 control 核（否则抢核→泄力）；
  * bringup 的 CAN 口：S100 是 can0(左)/can1(右)，XDK X5 是 can1/can2。用环境变量
    LITE_CAN_LEFT / LITE_CAN_RIGHT 覆盖，默认 can0/can1（S100）；
  * 运控用 `config/grasp_params.yaml`（joint_speed_rad_s=0.25，抽搐修复的关键）。
"""
from __future__ import annotations

import os
import socket
import subprocess
import time
from pathlib import Path

from . import cpu_layout

BUNDLE = Path(__file__).resolve().parents[1]
PARAMS = BUNDLE / "config" / "grasp_params.yaml"
from . import paths as _paths

WS = _paths.ws_dir()
OUT = _paths.out_dir()


def _log_path(name):
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "logs").mkdir(exist_ok=True)
    return OUT / "logs" / f"{name}.log"


def _spawn(cmd, name, cwd=None):
    logf = open(_log_path(name), "ab")
    p = subprocess.Popen(cmd, cwd=str(cwd or WS), stdout=logf, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, start_new_session=True)
    return {"name": name, "pid": p.pid, "log": str(_log_path(name))}


_LAYOUT = None


def _layout():
    """本机绑核布局（只读拓扑；带缓存）。"""
    global _LAYOUT
    if _LAYOUT is None:
        try:
            _LAYOUT = cpu_layout.detect()
        except Exception:                       # noqa: BLE001
            _LAYOUT = {"control": "", "motion": "0", "camera": "0",
                       "flow": "", "source": {}}
    return _LAYOUT


def _cam_cpu():
    return os.environ.get("LITE_CAM_CPU") or _layout().get("camera") or "0"


def _motion_cpus():
    return os.environ.get("LITE_MOTION_TASKSET") or _layout().get("motion") or "0"


def _shield(*args):
    """control 角色。

    真 ros2-shield（系统级 cpuset）自己管隔离核，不再叠加 taskset（会 cpuset 冲突）；
    空壳/缺失时用 taskset 把 bringup+运控 钉到布局给出的快核。
    """
    ctrl = _layout().get("control") or ""
    src = (_layout().get("source") or {}).get("control")
    if ctrl and src != "ros2-shield":            # taskset 或显式 env 都要钉
        return ["/usr/bin/taskset", "-c", ctrl, "ros2-shield", *args]
    return ["ros2-shield", *args]


CAN_LEFT = os.environ.get("LITE_CAN_LEFT", "can0")
CAN_RIGHT = os.environ.get("LITE_CAN_RIGHT", "can1")


def _pinned(*args):
    """运动服务的绑核（布局里的 motion 角色，通常与 control 分开的另一个快核）。

    运动服务是**客户端发布者**，50 Hz Python 流和桥/运控抢核会引发
    "活跃源注入超时 → 桥 SAFE_HOLD → 仲裁 IDLE → 双臂泄力"（实测）。
    """
    return ["/usr/bin/taskset", "-c", _motion_cpus(), *args]


def _port_open(port=5599, timeout=0.3):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=timeout):
            return True
    except OSError:
        return False


def _ros_env():
    env = dict(os.environ)
    setup = WS / "install" / "setup.bash"
    if setup.exists():
        try:
            import subprocess as sp
            out = sp.run(["bash", "-lc", f"source /opt/ros/jazzy/setup.bash && source {setup} && env"],
                         capture_output=True, text=True, timeout=20).stdout
            for line in out.splitlines():
                if "=" in line:
                    k, v = line.split("=", 1)
                    env[k] = v
        except Exception:  # noqa: BLE001
            pass
    env["PYTHONPATH"] = f"{BUNDLE}:" + env.get("PYTHONPATH", "")
    dom = (os.environ.get("ROS_DOMAIN_ID", "") or env.get("ROS_DOMAIN_ID", "")).strip()
    if not dom:
        raise RuntimeError("ROS_DOMAIN_ID 未设置/未确认；先走 domain 弹窗（preflight.sh domain --fresh）")
    env["ROS_DOMAIN_ID"] = dom
    return env


def _wait_motion_service(timeout=40.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if _port_open():
            return True
        time.sleep(0.3)
    return False


def _joints_ready(timeout=25.0):
    """通过**当前下发端口**判断 16 关节反馈是否就绪。

    原来只看 TCP 5599（`_port_open()`）。切到 MCP 端口后旧服务不起，
    这里会永远 false → `up()` 报 ok=false（其实 bringup/运控/相机都起来了）。
    现在 mcp 模式改读 `motion_server` 的 get_joint_state。
    """
    from . import pipeline as P
    t0 = time.monotonic()
    last = None
    if _motion_mode() == "mcp":
        from . import motion_port as mp
        try:
            port = mp.McpPort()
        except Exception as exc:  # noqa: BLE001
            return False, f"McpPort: {type(exc).__name__}: {exc}"
        while time.monotonic() - t0 < timeout:
            try:
                st = port.state()
                last = st
                if len(st.get("right") or []) == 7 and len(st.get("left") or []) == 7:
                    return True, st
            except Exception as exc:  # noqa: BLE001
                last = f"{type(exc).__name__}: {exc}"
            time.sleep(0.5)
        return False, last
    while time.monotonic() - t0 < timeout:
        if _port_open():
            try:
                st = P.state()
                last = st
                # 注意：motion_service 在**从未收到过一帧**时返回 joint_state_age_ms = -1，
                # 而 -1 < 300 恒真 —— 旧判据会在 ros2_control 根本没起来时报 ready（假阳性）。
                age = st.get("joint_state_age_ms", -1)
                if len(st.get("right", [])) == 7 and 0 <= age < 300:
                    return True, st
            except Exception as exc:  # noqa: BLE001
                last = str(exc)
        time.sleep(0.5)
    return False, last


def _camera_ready(timeout=25.0):
    env = _ros_env()
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            out = subprocess.run(["bash", "-lc",
                                  "source /opt/ros/jazzy/setup.bash && "
                                  f"source {WS}/install/setup.bash && ros2 topic list"],
                                 capture_output=True, text=True, timeout=15, env=env).stdout
            if "/camera/camera/color/image_raw" in out and \
               "/camera/camera/aligned_depth_to_color/image_raw" in out:
                return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(2.0)
    return False


def _pids(pattern):
    """pgrep -f（带方括号技巧，避免匹配到自己这条命令）。"""
    try:
        out = subprocess.run(["bash", "-c", f"pgrep -f '{pattern}'"],
                             capture_output=True, text=True, timeout=8).stdout
    except Exception:  # noqa: BLE001
        return []
    return [int(t) for t in out.split() if t.isdigit()]


def _kill_stale_motion_service():
    """清掉"端口占着但运控已死"的僵尸 motion_service。

    僵尸占着 5599 时 `up()` 以为栈在跑，整段 spawn 被跳过，
    返回 spawned={} / joints_ready=false。必须先清掉再拉。
    """
    pids = _pids("[l]ite_grasp_agent.motion_service")
    for pid in pids:
        try:
            subprocess.run(["kill", "-TERM", str(pid)], timeout=5)
        except Exception:  # noqa: BLE001
            pass
    if pids:
        time.sleep(1.5)


def _stack_alive():
    """运控真的能报状态（只看 5599 端口会被僵尸骗）。

    S100 mcp 模式下端口是 8765 而不是 5599。原来这里无条件查
    5599，mcp 模式下恒 False → `up()` 以为栈没起 → **重复 spawn 了第二套
    bringup/运控/相机**（实测两套 ros2_control_node 同时往 CAN 写帧）。
    """
    if _motion_mode() == "mcp":
        if not _port_open(8765):
            return False
    elif not _port_open():
        return False
    try:
        from . import pipeline as P
        st = P.state()
        return st.get("ok", True) and "state" in st
    except Exception:  # noqa: BLE001
        return False



def _ctrl_states(timeout=12):
    """查 controller_manager 的 (name, state) 集合。

    本机没装 `ros2 control` CLI，所以走 `/controller_manager/list_controllers` 服务；
    单次查询最多 12 s，调用方按 5 s 轮询（AGENTS §0.1：不写死长等待）。
    """
    import re
    import subprocess
    try:
        o = subprocess.run(["ros2", "service", "call",
                            "/controller_manager/list_controllers",
                            "controller_manager_msgs/srv/ListControllers", "{}"],
                           capture_output=True, text=True, timeout=timeout)
        out = (o.stdout or "") + (o.stderr or "")
    except Exception:  # noqa: BLE001
        return set()
    return set(re.findall(r"name='([a-z_]+)', state='([a-z]+)'", out))


def _list_controllers(timeout=12):
    return {n for n, _st in _ctrl_states(timeout=timeout)}


def _wait_active(name, timeout=45.0):
    """轮询到某个控制器 state=active；每 5 s 一次，到位即返回。"""
    t0 = time.monotonic()
    last = set()
    while time.monotonic() - t0 < timeout:
        last = _ctrl_states()
        if (name, "active") in last:
            return {"ok": True, "active": name, "waited_s": round(time.monotonic() - t0, 1)}
        time.sleep(5.0)
    return {"ok": False, "active": name, "states": sorted(last),
            "waited_s": round(time.monotonic() - t0, 1)}


def _wait_controllers(names, timeout=180.0):
    """等 bringup 的 spawner 把控制器加载完。

    spawner 会反复 `Failed to acquire lock in 20 seconds`（重试 5 次、
    最长 ~120 s），而 `stack.up()` 原来只固定等 24 s 就去起 move_controller，于是它
    **抢先去激活还不存在的 tracking_controller**：
        Could not activate 'tracking_controller' because no controller with this name exists
        Aborting, no controller is switched! ('STRICT' switch)
    → 运控直接进 FAULT，且 watchdog 在 FAULT/STANDBY 之间反复自愈、5599 端口起不来。
    """
    t0 = time.monotonic()
    last = set()
    while time.monotonic() - t0 < timeout:
        last = _list_controllers()
        if names.issubset(last):
            return {"ok": True, "loaded": sorted(last), "waited_s": round(time.monotonic() - t0, 1)}
        time.sleep(3.0)
    return {"ok": False, "loaded": sorted(last),
            "waited_s": round(time.monotonic() - t0, 1),
            "missing": sorted(set(names) - last)}

def up(restart=False):
    """bringup -> 运控 -> 头相机 -> 运动服务，并做就绪检查。约 60 s。"""
    steps = {}
    if not WS.exists():
        return {"ok": False, "error": f"workspace not found: {WS}"}
    if not PARAMS.exists():
        return {"ok": False, "error": f"params not found: {PARAMS}"}
    if restart or not _stack_alive():
        _kill_stale_motion_service()
        steps["bringup"] = _spawn(
            _shield("ros2", "launch", "lite_bringup", "lite_bringup.launch.py",
                    "mode:=arms_grippers", "controller:=modes", "control_mode:=mit",
                    "source_names:=lite_move_controller",
                    f"can_interface_left:={CAN_LEFT}", f"can_interface_right:={CAN_RIGHT}"),
            "bringup")
        steps["wait_controllers"] = _wait_controllers(
            {"hold_controller", "tracking_controller"}, timeout=180.0)
        steps["controller"] = _spawn(
            _shield("ros2", "launch", "lite_move_controller", "move_controller.launch.py",
                    "mode:=impedance", "joint_mode:=arms_grippers", "gripper_position:=0.040",
                    f"params_file:={PARAMS}"),
            "move_controller")
        steps["wait_tracking"] = _wait_active("tracking_controller", timeout=45.0)
        steps["camera"] = _spawn(
            # 相机单独一个核（布局里的 camera 角色，优先慢核/非 control 核）：
            # 1280x720+对齐深度能吃掉一整个核，和桥/运控抢核会让
            # /joint_states 偶尔 >200 ms → state_fresh=false → FAULT 抖动。
            ["/usr/bin/taskset", "-c", _cam_cpu(),
             "ros2", "launch", "realsense2_camera", "rs_launch.py",
             # 1280x720：INDEX 铁律「所有图像分析都在 1280x720」，云端看图也按这个分辨率
             "align_depth.enable:=true", "rgb_camera.color_profile:=1280x720x30",
             "depth_module.depth_profile:=1280x720x30",
             # D435i RGB 自动白平衡在荧光灯下收敛到 ~4600K，画面明显偏青
             # （白盒 BGR≈173/132/118）。固定 6200K + 50Hz 后白盒≈144/136/140、灰地中性。
             # 参数经 rs_launch 的 config_file 传入，节点会 apply（实测有效）。
             f"config_file:={BUNDLE / 'config' / 'head_camera_color.yaml'}",
             # S100 librealsense 的 IMU 走 HID 会卡在 IIO buffer
             # （`HID set_power 1 failed`），节点随后退出；IMU 改由内核 IIO 直接读，
             # 相机这边不开 accel/gyro，保证 color+depth 稳定。
             ],
            "camera")
        steps["camera_ready"] = {"ok": _camera_ready(timeout=20.0)}
        if _motion_mode() == "mcp":
            # MCP 端口下**不能起旧 motion_service**——两个写者会互相覆盖
            # （旧服务 50 Hz 发"保持当前"，把新目标盖掉，见 AGENTS §11.1）。
            # 核分配（8 核，5-7 留给运控，irqaffinity=0-4）
            #   motion_server → 0-1（30 Hz 插值+下发，两核足够）
            #   计算/脚本     → 2-4（run_grab_flow.sh 默认）
            # 原来 motion_server 占 0-3，而计算也绑 0-4 → 投放前的 IK 枚举把
            # 30 Hz 流饿死（/joint_states 失鲜 → FAULT → 已夹住的船脱手）。
            # 用 `ros2 run` 而不是 `ros2 launch`：launch 被杀后会 respawn 出新节点，
            # 实测出现"两个 motion_server 同时活着"（一个绑 0-1、一个绑旧的 0-4）
            # → 又是双写者。`ros2 run` 只有一层，杀得干净，绑核也确定继承。
            steps["motion_server"] = _spawn(
                _pinned("ros2", "run",
                        "lite_mcp_server", "motion_server",
                        "--ros-args", "-p", "enable_moveit_planner:=false"),
                "motion_server")
        else:
            steps["motion_service"] = _spawn(
                _pinned("/usr/bin/python3", "-m", "lite_grasp_agent.motion_service"),
                "motion_service")
    if _motion_mode() == "mcp":
        ok_svc = _wait_port(8765, 60)
        # 运控 enable 不归 lite_mcp_server 管（它只做服务自己的 arm 门）：
        # 不补这一步，运控停在 STANDBY/ZERO_TORQUE，目标照发但机器人不动。
        if ok_svc:
            steps["enable_controller"] = relax("enable")
    else:
        ok_svc = _wait_motion_service(40)
    ok_joints, detail = _joints_ready(25)
    ok_cam = _camera_ready(25)
    # 拉起栈 = 新会话，清空"动过的臂"记账。
    # 原来只有 MCP 的 t_stack_up 清（mcp_server.py），**脚本入口 `run_grab_flow.sh up`
    # 走的是这里**，于是上一轮（甚至上一个进程）留下的 .used_arms 会带进新会话。
    try:
        from . import pipeline as _P
        _P.reset_used_arms()
    except Exception:  # noqa: BLE001
        pass
    return {"ok": bool(ok_svc and ok_joints and ok_cam),
            "spawned": steps,
            "motion_port_mode": _motion_mode(),
            ("motion_server_port" if _motion_mode() == "mcp" else "motion_service_port"): ok_svc,
            "joints_ready": ok_joints,
            "joints_detail": detail if not ok_joints else "16 joints fresh",
            "camera_ready": ok_cam,
            "hint": "ok=false 时看 logs/ 下的日志；CAN 默认 can0(左)/can1(右)"}


# ---------------------------------------------------------------- 收尾姿态
# demo（两臂在桌面上方的准备位）。左臂是右臂的镜像。
QDEMO = {"right": [0.441502, 1.051438, -0.092537, 1.814817, -0.463449, -0.179566, 0.021857],
         "left": [0.4415, -1.0514, 0.0925, -1.8148, 0.4634, 0.1796, -0.0219]}

# 「双手下垂」位：两臂卸力后自然停住的位置（tip z≈240 mm、y≈-10 mm，
# 贴着身体、在桌面/标定板禁区之外）。park 主动走到这里再卸力，就不会再"掉"一次。
HANG = {"right": [0.012, 1.514, -0.164, 0.211, -1.569, -0.138, -0.380],
        "left": [0.000, -1.554, 0.381, -0.201, -0.560, 0.346, 0.157]}

# 收工时的"几何兜底"门限：下垂位 tip z≈240 mm，demo 位 tip z≈554 mm。
# tip z 超过这个值就认为臂还抬着，即使记账里没有它也必须先 park 再卸力。
HIGH_ARM_Z_MM = 400.0

# 桌面 + 标定板禁区（mm）：标定板中心 [-31.9,-549.8] z=448，425 mm 见方 → 保守放大
BOX_X = (-260.0, 200.0)
BOX_Y = (-790.0, -320.0)
BOX_Z_TOP = 470.0
_SUF = ("elbow_pitch_link", "wrist_pitch_link", "gripper_tip_middle_link")


def _box_hits(q, arm, n=1):
    """给定关节角，返回撞进桌面禁区的连杆名列表（空=安全）。"""
    from .perception import Kin
    import numpy as np

    kin = Kin(arm=arm)
    hit = []
    for suf in _SUF:
        p = np.asarray(kin.fk(np.asarray(q, float), f"{arm}_{suf}")[0], float) * 1000.0
        if BOX_X[0] < p[0] < BOX_X[1] and BOX_Y[0] < p[1] < BOX_Y[1] and p[2] < BOX_Z_TOP:
            hit.append(suf)
    return hit


def check_path(q0, q1, arm, n=21):
    """关节空间直线插值的碰撞预检（桌面/板禁区）。返回 {ok, hits, samples}。"""
    import numpy as np

    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    bad = []
    for s in np.linspace(0.0, 1.0, n):
        q = q0 + s * (q1 - q0)
        h = _box_hits(q, arm)
        if h:
            bad.append({"s": round(float(s), 3), "links": h})
    return {"ok": not bad, "samples": n, "bad": bad[:5], "n_bad": len(bad)}


def park(dur_demo=20.0, dur_hang=25.0, arms=("left", "right"), check=True):
    """demo → 双手**缓慢**下垂 → 停在下垂位（**不卸力矩**）。

    为什么：`down()` 直接杀运控 = 两臂瞬间脱力，从 demo 高度砸下来
    （实测右臂 j2 1.05→1.52、j4 1.81→0.21）。正确顺序是先回到
    一个"卸力后本来也会在"的低位，再断开，两臂就不会再掉。

    每一步都做关节空间碰撞预检（桌面禁区），预检失败的那一步不动。
    """
    from . import pipeline as P

    rep = {"ok": True, "arms": {}}
    P.start()
    for arm in arms:
        info = {}
        q_cur = [float(v) for v in P.state()[arm]]
        # ① 回 demo（已经在位就跳过）
        # 用户要求：收工**沿观察位那条已验证净空的路线反向**回 demo 再下垂。
        # 旧 QDEMO 的 tip 卡在桌沿（y≈-0.29），demo↔hang 的关节插值会擦着桌面走；
        # 观察位（pipeline.ARM_DEMO）已后退 6 cm，实测插值 0 个采样点落在桌面禁区。
        q_demo = list(P.ARM_DEMO.get(arm, QDEMO[arm]))
        d_demo = max(abs(a - b) for a, b in zip(q_cur, q_demo))
        if d_demo > 0.05:
            ck = check_path(q_cur, q_demo, arm)
            info["check_to_demo"] = ck
            if ck["ok"] or not check:
                r = P.call({"cmd": "jpath", "arm": arm, "q": q_demo,
                            "dur": max(dur_demo, d_demo / 0.08), "label": "park_demo"})
                info["demo"] = {"err": r.get("error"), "stable": r.get("stable")}
                q_cur = [float(v) for v in P.state()[arm]]
            else:
                info["demo"] = {"skipped": "路径预检未过", "bad": ck["bad"]}
                rep["ok"] = False
        else:
            info["demo"] = {"already": round(d_demo, 4)}
        # ② 缓慢下垂
        q_hang = HANG[arm]
        d_hang = max(abs(a - b) for a, b in zip(q_cur, q_hang))
        if d_hang > 0.05:
            ck = check_path(q_cur, q_hang, arm)
            info["check_to_hang"] = ck
            if ck["ok"] or not check:
                r = P.call({"cmd": "jpath", "arm": arm, "q": q_hang,
                            "dur": max(dur_hang, d_hang / 0.08), "label": "park_hang"})
                info["hang"] = {"err": r.get("error"), "stable": r.get("stable")}
            else:
                info["hang"] = {"skipped": "路径预检未过", "bad": ck["bad"]}
                rep["ok"] = False
        else:
            info["hang"] = {"already": round(d_hang, 4)}
        st = P.state()
        info["q_end"] = [round(float(v), 3) for v in st[arm]]
        rep["arms"][arm] = info
    st = P.state()
    rep["state"] = st.get("state")
    rep["gripper_mm"] = st.get("gripper_mm")
    return rep


# --------------------------------------------------------------- 卸力
# `down()` 只 park（demo→下垂）就杀进程，**从没发过卸力指令**，
# 电机一直锁在 TRACKING；而 `grasp_home(hang=true)` 发完 ZERO_TORQUE 后，
# motion_service 里的 watchdog 会立刻"自动恢复"回 TRACKING（日志 `mode=ZERO_TORQUE -> 自动恢复`），
# 所以"卸力"总是反弹。
# 正确顺序：park → 先停 motion_service（摘掉 watchdog）+ 运控（没人再发 TRACKING）
#          → 直接对桥发 disable + ZERO_TORQUE → 读到 mode_name=ZERO_TORQUE 才算数 → 再断桥。
_RELAX_SNIPPET = r'''
import json, sys, time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from robstride_msgs.srv import SetMode, SetActiveSource, GetBridgeStatus

phase = sys.argv[1] if len(sys.argv) > 1 else "both"
rclpy.init()
n = Node("lite_relax")
out = {"phase": phase}

def call(cli, req, timeout=6.0):
    if not cli.wait_for_service(timeout_sec=5.0):
        return None
    f = cli.call_async(req)
    rclpy.spin_until_future_complete(n, f, timeout_sec=timeout)
    return f.result()

if phase in ("disable", "both"):
    rd = call(n.create_client(Trigger, "/lite_move_controller/disable"), Trigger.Request())
    out["disable"] = bool(rd.success) if rd is not None else "no-service"
    time.sleep(0.6)

if phase in ("enable", "both_enable"):
    # mcp 端口下没有 motion_service，**没人 enable 运控** →
    # 运控停在 STANDBY/ZERO_TORQUE（arb=IDLE），目标照发但机器人不动
    # （实测 demo err=1.8 rad、70 s 超时）。这里复刻 motion_service 的 enable 序列。
    for _k, _srv in (("clear_l", "/lite_move_controller/clear_fault"),
                     ("clear_b", "/lite_bridge/clear_fault"),
                     ("enable", "/lite_move_controller/enable")):
        _r = call(n.create_client(Trigger, _srv), Trigger.Request())
        out[_k] = bool(_r.success) if _r is not None else "no-service"
        time.sleep(0.25)
    _r = call(n.create_client(SetActiveSource, "/lite_bridge/set_active_source"),
              SetActiveSource.Request(source="lite_move_controller"))
    out["source"] = getattr(_r, "active_source", None) if _r is not None else "no-service"
    time.sleep(0.2)
    _q = SetMode.Request(); _q.protocol = 255; _q.mode = 2; _q.force = True
    _r = call(n.create_client(SetMode, "/lite_bridge/set_mode"), _q)
    out["mode_tracking"] = bool(_r.ok) if _r is not None else "no-service"
    time.sleep(0.8)
    _st = call(n.create_client(GetBridgeStatus, "/lite_bridge/get_status"),
               GetBridgeStatus.Request())
    if _st is not None:
        out["mode_name"] = _st.mode_name
        out["active_controller"] = _st.active_controller
        out["arbitration"] = _st.arbitration_state_name
    else:
        out["mode_name"] = "no-service"

if phase in ("zero", "both"):
    req = SetMode.Request(); req.protocol = 255; req.mode = 0; req.force = True
    r = call(n.create_client(SetMode, "/lite_bridge/set_mode"), req)
    out["set_mode"] = bool(r.ok) if r is not None else "no-service"
    time.sleep(0.8)
    st = call(n.create_client(GetBridgeStatus, "/lite_bridge/get_status"),
              GetBridgeStatus.Request())
    if st is not None:
        out["mode_name"] = st.mode_name
        out["active_controller"] = st.active_controller
        out["arbitration"] = st.arbitration_state_name
    else:
        out["mode_name"] = "no-service"

n.destroy_node(); rclpy.shutdown()
print("RELAX_JSON " + json.dumps(out))
'''


def relax(phase="both"):
    """切 ZERO_TORQUE（或只 disable 运控）并**校验**（不杀进程）。

    phase:
      "disable" — 只让运控停止发布（运控还活着时才有效）；
      "zero"    — 只切 ZERO_TORQUE 并读回桥状态；
      "both"    — 依次做（默认，适合单独调用）。
    卸力**必须**先摘掉 motion_service 的 watchdog，否则它会立刻把模式拉回 TRACKING。
    返回 ok 仅当桥自报 mode_name == ZERO_TORQUE（phase="disable" 时看 disable 结果）。
    """
    if phase not in ("disable", "zero", "both", "enable"):
        return {"ok": False, "error": f"bad phase {phase!r}"}
    try:
        p = subprocess.run(["/usr/bin/python3", "-c", _RELAX_SNIPPET, phase],
                           capture_output=True, text=True, timeout=45, env=_ros_env())
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    line = ""
    for ln in (p.stdout or "").splitlines():
        if ln.startswith("RELAX_JSON "):
            line = ln[len("RELAX_JSON "):]
    if not line:
        return {"ok": False, "error": "no RELAX_JSON output",
                "stderr": (p.stderr or "")[-400:]}
    import json as _json
    try:
        rep = _json.loads(line)
    except Exception:  # noqa: BLE001
        return {"ok": False, "error": "bad json", "raw": line}
    if phase == "disable":
        rep["ok"] = rep.get("disable") is True
    elif phase == "enable":
        # 接管判据：桥自报 TRACKING 且仲裁 ACTIVE
        rep["ok"] = (rep.get("mode_name") == "TRACKING"
                     and str(rep.get("arbitration") or "").upper() == "ACTIVE")
    else:
        rep["ok"] = rep.get("mode_name") == "ZERO_TORQUE"
    return rep


def _motion_mode():
    """当前下发端口：legacy（TCP 5599）或 mcp（lite_mcp_server 8765）。"""
    return (os.environ.get("LITE_MOTION_PORT") or "legacy").strip().lower()


def _wait_port(port, timeout=60.0):
    """等某个本地 TCP 端口可连（motion_server 的 8765 是 HTTP，能建连即算就绪）。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            with socket.create_connection(("127.0.0.1", int(port)), timeout=1.0):
                return True
        except Exception:  # noqa: BLE001
            time.sleep(0.5)
    return False


def _stack_alive_processes():
    """栈里还有没有活着的进程（bringup / 运控 / 运动服务）。

    **只有 motion_service 活着、bringup/运控都不在**时不算"栈在"。
    这种孤儿服务（切端口后遗留）会让 down() 走进正常分支：park 读不到关节
    （`KeyError: 'left'`）、disable/relax 全 `no-service`，最后返回
    `unloaded_verified=false` —— 明明已经卸过力，只是没有桥可校验，属误报失败。
    判为"栈没起"后走 already_down 分支：只清残留进程，语义正确。
    """
    pats = ("[l]ite_bringup", "[m]ove_controller_node", "[l]ite_grasp_agent.motion_service")
    found = {p: _pids(p) for p in pats}
    has_stack_body = bool(found.get("[l]ite_bringup")) or bool(found.get("[m]ove_controller_node"))
    # 孤儿 motion_service：有服务但没桥/运控 → 不认为自己"栈还在"
    alive = has_stack_body or bool(found.get("[l]ite_grasp_agent.motion_service"))
    return found, (alive and has_stack_body)


def _park_via_mcp(arms=("left", "right")):
    """旧 motion_service 不在时（已切 `LITE_MOTION_PORT=mcp`），用 motion_server 做 demo→HANG。

    切端口后 `down()` 的 park 走 TCP 5599 会 `ConnectionRefused`，
    于是跳过 park 直接 disable → **臂在 demo 高度卸力下垂**。这条兜底用 MCP 端口
    走同样两段（demo → HANG），保证卸力前臂已经在低位。
    """
    from . import motion_port as mp
    from . import pipeline as P

    port = mp.McpPort()
    rep = {"ok": True, "channel": f"mcp:{port.url}", "arms": {}}
    for arm in arms:
        info = {}
        q_cur = [float(v) for v in port.state()[arm]]
        q_demo = [float(v) for v in P.ARM_DEMO.get(arm, QDEMO[arm])]
        d = max(abs(a - b) for a, b in zip(q_cur, q_demo))
        if d > 0.05:
            r = port.call({"cmd": "goto", "arm": arm, "q": q_demo, "tol": 0.03,
                           "timeout": max(40.0, d / 0.05)})
            info["demo"] = {"error": r.get("error"), "converged": r.get("converged")}
            if not r.get("converged"):
                rep["ok"] = False
        else:
            info["demo"] = {"already": round(d, 4)}
        q_now = [float(v) for v in port.state()[arm]]
        q_hang = [float(v) for v in HANG[arm]]
        d = max(abs(a - b) for a, b in zip(q_now, q_hang))
        if d > 0.05:
            r = port.call({"cmd": "goto", "arm": arm, "q": q_hang, "tol": 0.03,
                           "timeout": max(60.0, d / 0.05)})
            info["hang"] = {"error": r.get("error"), "converged": r.get("converged")}
            if not r.get("converged"):
                rep["ok"] = False
        else:
            info["hang"] = {"already": round(d, 4)}
        info["q_end"] = [round(float(v), 3) for v in port.state()[arm]]
        rep["arms"][arm] = info
    return rep


def down(park_first=True, unload=True, arms=None):
    """收工：**demo → 放下双臂 → 停上层 → 卸力 → 断桥**。

    顺序不能省（见上面 的注释）：
      ① `park()`：demo → 缓慢下垂，停在一个"卸力后本来也在"的低位，避免脱力砸下来；
      ② 只杀 motion_service：摘掉会自愈回 TRACKING 的 watchdog（运控暂时留着）；
      ③ `relax("disable")` 让运控停止发布，再杀运控；
      ④ `relax("zero")`：切 ZERO_TORQUE，并读到 mode_name=ZERO_TORQUE 才认卸力成功；
      ⑤ 再杀 bringup/桥/相机等其余进程。
    任何一步失败都只记录、继续往下走（栈本来就可能是坏的）。

    栈本来就没起时**不为了 park 去拉起运动服务**：直接跳过 ①③④，只清残留进程，
    并返回 `already_down=True` / `unloaded_verified=None`（没有桥可校验，不是失败）。
    """
    procs, alive = _stack_alive_processes()
    if not alive:
        # 什么都不用做：没有桥就没有可发的卸力指令，电机保持上次设定（上次收工已置 ZERO_TORQUE）
        pat = ("[g]rasp_server.py|[l]ite_mcp_server/motion_server|[r]os2 launch lite_mcp_server|"
               "[r]ealsense2|[g]ripper_node|[l]ite_ik_node|"
               "[r]os2_control_node|[l]ite_bridge|[l]ite_driver|[r]obot_state_publisher|[s]pawner")
        killed = 0
        for pid in _pids(pat):
            try:
                subprocess.run(["kill", "-KILL", str(pid)], timeout=5)
                killed += 1
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True, "already_down": True, "killed": killed, "left": 0,
                "park": {"skipped": "stack 本来就没起"},
                "disable": {"skipped": "stack 本来就没起"},
                "relax": {"skipped": "没有桥可发卸力指令"}, "unloaded": None,
                "unloaded_verified": None,
                "note": "栈本来就没起，无桥可校验；电机保持上次收工时的状态（是否已卸力需用 /safety_status 或人手确认，不能据此断言 ZERO_TORQUE）"}

    park_rep = None
    if park_first:
        # **几何兜底**。臂"动过"的记账（pipeline._USED_ARMS）只记本进程，
        # 一旦记账丢了/写坏了（当天就是被截断覆写成只剩 right），没被 park 的那条臂
        # 会停在 demo 高位，紧接着 ZERO_TORQUE 就是**脱力砸下来**。
        # 所以除记账外，再看一眼实际抬没抬：tip z 明显高于下垂位的一律补进 park 名单。
        park_arms = tuple(arms) if arms else ("left", "right")
        extra_high = []
        if arms:
            try:
                from . import pipeline as _P
                from .perception import Kin as _Kin
                _st = _P.state()
                for _a in ("left", "right"):
                    if _a in park_arms:
                        continue
                    _tip, _ = _Kin(arm=_a).fk(_st[_a])
                    _z = float(_tip[2]) * 1000.0
                    if _z > HIGH_ARM_Z_MM:
                        extra_high.append({"arm": _a, "tip_z_mm": round(_z, 1)})
            except Exception as exc:  # noqa: BLE001
                extra_high = []
                park_rep = {"probe_error": f"{type(exc).__name__}: {exc}"}
        if extra_high:
            park_arms = tuple(sorted(set(park_arms) | {e["arm"] for e in extra_high}))
        try:
            # 用户要求：**只 park 本次动过的臂**。
            # 原来无条件两条臂都 demo→hang，没动的那条也要抬起来再放下。
            rep_p = park(arms=park_arms) if park_arms else park()
            if extra_high:
                rep_p = dict(rep_p or {})
                rep_p["extra_parked_high_arms"] = extra_high
            park_rep = rep_p if park_rep is None else {**rep_p, **park_rep}
        except Exception as exc:  # noqa: BLE001
            park_rep = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        # 兜底：旧服务已停（切到 MCP 端口）时，用 motion_server 做 demo→HANG，
        # 否则下一步会直接 disable，臂在 demo 高度卸力下垂（实测）。
        if not (park_rep or {}).get("ok"):
            try:
                fb = _park_via_mcp(park_arms)
            except Exception as exc:  # noqa: BLE001
                fb = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
            if isinstance(park_rep, dict):
                park_rep["mcp_fallback"] = fb
            else:
                park_rep = {"ok": bool(fb.get("ok")), "mcp_fallback": fb}

    # ② 先摘掉会自愈的 watchdog：只停 motion_service，运控先留着以便 disable
    for sig in ("-TERM", "-KILL"):
        svc_pids = (_pids("[l]ite_grasp_agent.motion_service")
                    + _pids("[l]ite_mcp_server/motion_server")
                    + _pids("[r]os2 launch lite_mcp_server"))
        for pid in svc_pids:
            try:
                subprocess.run(["kill", sig, str(pid)], timeout=5)
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.4 if sig == "-TERM" else 0.2)
    for _ in range(12):
        if not _pids("[l]ite_grasp_agent.motion_service"):
            break
        time.sleep(0.25)

    # ③ 让运控停止发布（此时它还活着），再把它杀掉
    disable_rep = None
    if unload:
        try:
            disable_rep = relax("disable")
        except Exception as exc:  # noqa: BLE001
            disable_rep = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    for sig in ("-TERM", "-KILL"):
        for pid in _pids("[m]ove_controller_node"):
            try:
                subprocess.run(["kill", sig, str(pid)], timeout=5)
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.4 if sig == "-TERM" else 0.2)
    for _ in range(20):
        if not _pids("[m]ove_controller_node"):
            break
        time.sleep(0.25)

    # ④ 卸力：ZERO_TORQUE 并读回桥状态
    relax_rep = None
    if unload:
        try:
            relax_rep = relax("zero")
        except Exception as exc:  # noqa: BLE001
            relax_rep = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}

    # ⑤ 断桥/其余
    pat = ("[g]rasp_server.py|[l]ite_grasp_agent.motion_service|[l]ite_mcp_server/motion_server|"
               "[r]os2 launch lite_mcp_server|[r]ealsense2|[l]ite_bringup|"
           "[m]ove_controller|[g]ripper_node|[l]ite_ik_node|[r]os2_control_node|[l]ite_bridge|"
           "[l]ite_driver|[r]obot_state_publisher|[s]pawner")
    killed = 0
    # 注意：这里**不能**用 `bash -lc`。板端 login 脚本会执行 resize，无 tty 时它把
    # "resize: can't open terminal /dev/tty" 打到 stdout，被当成 PID 传给 kill
    # （"kill: failed to parse argument: 'resize:'"），最后的 left 计数也跟着被污染，
    # down() 因此永远报 ok=False。用非 login shell + 只接受纯数字 token。
    def _pids_final():
        try:
            out = subprocess.run(["bash", "-c", f"pgrep -f '{pat}'"], capture_output=True,
                                 text=True, timeout=10).stdout
        except Exception:  # noqa: BLE001
            return []
        return [t for t in out.split() if t.isdigit()]

    for sig in ("-TERM", "-KILL"):
        for pid in _pids_final():
            try:
                subprocess.run(["kill", sig, pid], timeout=5)
                killed += 1
            except Exception:  # noqa: BLE001
                pass
        time.sleep(5 if sig == "-TERM" else 2)
    left = len(_pids_final())
    return {"ok": left == 0, "killed": killed, "left": left,
            "park": park_rep, "disable": disable_rep, "relax": relax_rep,
            "unloaded": bool(relax_rep and relax_rep.get("ok")),
            "unloaded_verified": bool(relax_rep and relax_rep.get("mode_name") == "ZERO_TORQUE")}


def status():
    from . import pipeline as P
    out = {"motion_service": _port_open()}
    if out["motion_service"]:
        try:
            out["robot"] = P.state()
        except Exception as exc:  # noqa: BLE001
            out["robot"] = str(exc)
    out["camera_ok"] = _camera_ready(3)
    out["logs"] = str(OUT / "logs")
    return out
