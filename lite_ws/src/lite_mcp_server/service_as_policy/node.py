"""MCP 运动服务：**一个可被 ros2 launch 拉起的 ROS2 节点**。

职责：
1. 30 Hz 定时器（``node.create_timer``）推进控制环——tick 内不做任何阻塞调用；
2. MCP Streamable HTTP 服务跑在独立线程（agent 连 URL），带 Bearer Token 白名单；
3. ROS 侧暴露 ``/lite_mcp/status``（JSON）与 ``/lite_mcp/enable|stop`` 服务；
4. ③ 的规划请求交给独立进程的 ``move_group``（MoveGroup action，plan_only），
   future 回调收结果，绝不 ``spin_until_future_complete``。

所有可调项都是 ROS 参数（见 ``ros_io.RosConfig`` 与本文 ``declare_parameter``），
可通过 ``ros2 run ... --ros-args -p k:=v`` 或 launch/yaml 覆盖。
"""

from __future__ import annotations

import sys
import threading
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dcpolicy.clock import MonotonicClock
from dcpolicy.schema import ObservationSchema
from integrations.lite_move_controller import MoveControllerSink

from . import planner_launch, tools
from .gripper import GripperLimits
from .mcp_http import HttpConfig, start_http_server, tokens_from_param_and_env
from .ramp import SpeedLimits
from .ros_io import JointStateBuffer, PoseTracker, RosConfig, RosStateProvider, StatusBuffer, status_json
from .runtime import AgentRuntime
from .session import MotionSession


class MotionServerNode(Node):
    def __init__(self) -> None:
        super().__init__("motion_server")
        self.cfg = RosConfig.from_node(self)

        # --- 参数（motion 相关）------------------------------------------
        self.declare_parameter("linear_m_s", 0.05)
        self.declare_parameter("angular_rad_s", 0.5)
        self.declare_parameter("joint_rad_s", 0.5)
        self.declare_parameter("gripper_m_s", 0.02)
        self.declare_parameter("max_duration_s", 30.0)
        self.declare_parameter("plan_timeout_s", 10.0)
        self.declare_parameter("pose_lead_m", 0.15)
        self.declare_parameter("pose_lead_rad", 0.60)
        # --- MCP 传输 ----------------------------------------------------
        self.declare_parameter("mcp_transport", "http")          # http | stdio
        self.declare_parameter("mcp_host", "127.0.0.1")
        self.declare_parameter("mcp_port", 8765)
        self.declare_parameter("mcp_auth_tokens", [""])           # 空元素会被过滤
        self.declare_parameter("mcp_token_env", "MCP_AUTH_TOKEN")
        self.declare_parameter("mcp_enabled", True)
        # --- MoveIt 规划（move_action / enable_moveit_planner 已在 RosConfig 声明）---
        self.declare_parameter("planning_time_s", 3.0)
        self.declare_parameter("planning_attempts", 3)
        self.declare_parameter("velocity_scaling", 0.2)
        # --- 夹爪（限速斜坡 + 接触守护，见 gripper.py 与 issue #4/#18/#26）-----
        # ⚠️ 默认值**直接取自 GripperLimits**，不在两处各写一份：
        #   `ros2 run lite_mcp_server motion_server` 不会加载 config/motion_server.yaml，
        #   所以节点声明里的默认值就是"标准启动路径"的真实默认值。历史上两处各写一份，
        #   结果标定值只落在 config 里、ros2 run 起的是旧值（issue #13 真机反馈）。
        #   `gripper_command_topic` 是下行话题名，不属 GripperLimits。
        defaults = GripperLimits()
        self.declare_parameter("gripper_command_topic", "/gripper/command")
        self.declare_parameter("gripper_travel_m", defaults.travel_m)
        self.declare_parameter("gripper_max_speed_m_s", defaults.max_speed_m_s)
        self.declare_parameter("gripper_close_speed_m_s", defaults.close_speed_m_s)
        self.declare_parameter("gripper_max_accel_m_s2", defaults.max_accel_m_s2)
        self.declare_parameter("gripper_contact_lag_m", defaults.contact_lag_m)
        self.declare_parameter("gripper_stall_ticks", defaults.stall_ticks)
        self.declare_parameter("gripper_startup_grace_ticks", defaults.startup_grace_ticks)
        self.declare_parameter("gripper_effort_cap", defaults.effort_cap)
        self.declare_parameter("gripper_preload_m", defaults.preload_m)
        self.declare_parameter("gripper_held_min_m", defaults.held_min_m)
        self.declare_parameter("gripper_feedback_max_age_s", defaults.feedback_max_age_s)
        # --- 规划栈自拉起（方案 B；方案 A 在 launch 里 include move_group）-----
        self.declare_parameter("planner_autostart", False)
        self.declare_parameter("planner_launch_package", "lite_moveit2")
        self.declare_parameter("planner_launch_file", "move_group.launch.py")
        self.declare_parameter("planner_launch_args", [""])   # "k:=v" 列表，空元素过滤
        self.declare_parameter("planner_start_timeout_s", 60.0)
        self.declare_parameter("planner_restart_max", 3)
        self.declare_parameter("planner_log_dir", "")
        # 命名空间隔离：非空时把规划栈拉进 /<ns>，动作服务随之变成 /<ns>/move_action
        self.declare_parameter("planner_namespace", "")
        # 已知会额外拉起 rsp 的 launch（demo 家族）默认拒绝；显式接受风险才允许
        self.declare_parameter("planner_allow_duplicate_rsp", False)
        # --- 相机（lite_vision 的单帧服务；关闭或不部署时不注册相机工具）------
        self.declare_parameter("camera_enabled", True)
        self.declare_parameter("frame_service", "/lite_vision/frame/capture")
        self.declare_parameter("describe_service", "/lite_vision/cameras")
        # 取一帧时最多等多久（秒）：服务端有 ~0.5 s 的新鲜度缓存，正常情况下立刻返回；
        # 只有停流/冷启动才会真的等，超时即失败（不返回旧图）
        self.declare_parameter("camera_wait_s", 2.0)
        self.declare_parameter("camera_save_dir", "")
        # --- 深度（头部换 RealSense 时才有意义；usb_cam 下工具会明确拒绝）-----
        self.declare_parameter("head_camera", "usb_cam")          # usb_cam | realsense
        self.declare_parameter("depth_service", "/lite_vision/depth/capture")
        self.declare_parameter("points_service", "/lite_vision/points/capture")
        self.declare_parameter("pixel_service", "/lite_vision/pixel/point")
        self.declare_parameter("depth_timeout_s", 8.0)
        self.declare_parameter("depth_save_png", True)
        self.declare_parameter("depth_save_preview", True)
        # --- ② 策略进程管理（空 registry 表示本节点不管理策略，② 工具不注册）---
        self.declare_parameter("policy_registry_file", "")
        self.declare_parameter("policy_log_dir", "")
        self.declare_parameter("policy_enabled", True)

        g = self.get_parameter

        # 命名空间隔离要在**建规划器之前**定下来：动作服务名与 launch 必须一致
        self._planner_namespace = planner_launch.normalise_namespace(
            g("planner_namespace").value
        )
        self._planner_action_name = planner_launch.action_name_for_namespace(
            self._planner_namespace, self.cfg.move_action
        )
        self._mono_clock = MonotonicClock("control")
        self._joints = JointStateBuffer()
        self._status = StatusBuffer()

        from sensor_msgs.msg import JointState

        self.create_subscription(JointState, self.cfg.joint_states_topic, self._joints.on_message, 10)
        from move_msgs.msg import MoveStatus

        self.create_subscription(MoveStatus, self.cfg.moveit_status_topic, self._status.on_message, 10)

        self._pose_tracker = PoseTracker(
            self, pose_frame=self.cfg.pose_frame, tip_frames=dict(self.cfg.tip_frames or {})
        )
        self._read_pose = self._pose_tracker.read
        self._state_provider = RosStateProvider(self._joints, self._pose_tracker)
        from geometry_msgs.msg import Point, Quaternion
        from move_msgs.msg import MoveTarget, MoveTargetArray

        pub_pose = self.create_publisher(MoveTargetArray, self.cfg.task_target_topic, 20)
        pub_joint = self.create_publisher(MoveTargetArray, self.cfg.joint_target_topic, 20)

        def to_msg(payload: dict):
            msg = MoveTargetArray()
            for target in payload["targets"]:
                mt = MoveTarget()
                mt.arm = target["arm"]
                mt.target_type = int(target["target_type"])
                mt.frame_id = target["frame_id"]
                mt.position = Point(
                    x=float(target["position"][0]) if target["position"] else 0.0,
                    y=float(target["position"][1]) if target["position"] else 0.0,
                    z=float(target["position"][2]) if target["position"] else 0.0,
                )
                q = target["orientation"] or (0.0, 0.0, 0.0, 1.0)
                mt.orientation = Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))
                mt.joint_positions = [float(v) for v in target["joint_positions"]]
                mt.gripper = float(target["gripper"] or 0.0)
                mt.timeout_ms = float(target["timeout_ms"])
                mt.sequence = int(target["sequence"])
                msg.targets.append(mt)
            return msg

        planner = None
        if self.cfg.enable_moveit_planner:
            from .moveit_planner import MoveItPlanner

            planner = MoveItPlanner(
                self,
                action_name=self._planner_action_name,
                groups=dict(self.cfg.plan_groups or {}),
                planning_time_s=float(g("planning_time_s").value),
                attempts=int(g("planning_attempts").value),
                velocity_scaling=float(g("velocity_scaling").value),
            )

        self.planner = planner
        self.planner_supervisor = self._build_planner_supervisor(planner)
        self._planner_thread: threading.Thread | None = None
        self._planner_last_state = (
            self.planner_supervisor.status()["state"] if self.planner_supervisor is not None else "off"
        )

        limits = SpeedLimits(
            linear_m_s=float(g("linear_m_s").value),
            angular_rad_s=float(g("angular_rad_s").value),
            joint_rad_s=float(g("joint_rad_s").value),
            gripper_m_s=float(g("gripper_m_s").value),
        )
        self.session = MotionSession(
            clock=self._mono_clock,
            read_state=self._joints.values,
            read_pose=self._read_pose,
            limits=limits,
            pose_frame=self.cfg.pose_frame,
            pose_lead_m=float(g("pose_lead_m").value),
            pose_lead_rad=float(g("pose_lead_rad").value),
            max_duration_s=float(g("max_duration_s").value),
            plan_timeout_s=float(g("plan_timeout_s").value),
            control_period=1.0 / self.cfg.rate_hz,
            planner_service=planner,
            plan_groups=dict(self.cfg.plan_groups or {}),
            gripper_limits=self._gripper_limits(),
        )
        self.sink = MoveControllerSink(
            self.session.pose_schema,
            clock=self._mono_clock,
            publish_pose=lambda payload: pub_pose.publish(to_msg(payload)),
            publish_joints=lambda payload: pub_joint.publish(to_msg(payload)),
            read_state=lambda: None,
            frame_id=self.cfg.pose_frame,
            timeout_ms=self.cfg.timeout_ms,
            status_source=self._status.snapshot,
            joint_mode=self.cfg.joint_mode,
            obs_schema=ObservationSchema(state_dims=self.session.joint_schema.dims, frame="joints"),
        )
        self.runtime = AgentRuntime(
            session=self.session,
            sink=self.sink,
            clock=self._mono_clock,
            rate_hz=self.cfg.rate_hz,
            state_provider=self._state_provider,
        )

        # --- 夹爪：反馈 + 归一化下行 --------------------------------------
        from sensor_msgs.msg import JointState as _JointState

        self._gripper_pub = self.create_publisher(
            _JointState, str(g("gripper_command_topic").value), 10
        )
        self.session.read_gripper = self._read_gripper_feedback

        # --- 相机 ---------------------------------------------------------
        self.frames, self._frames_reason = self._build_frames()
        self.runtime.frames = self.frames
        # capabilities 要能说明"为什么没有相机"，而不是只给一个空 dict
        self.runtime.frames_unavailable_reason = self._frames_reason

        # --- 深度 ---------------------------------------------------------
        self.depth = self._build_depth()
        self.runtime.depth = self.depth

        # --- ② 策略管理 ---------------------------------------------------
        self.policy_tools = self._build_policy_tools()

        # --- ROS 侧状态/服务 ---------------------------------------------
        self._status_pub = self.create_publisher(String, self.cfg.mcp_status_topic, 10)
        self.create_service(Trigger, self.cfg.enable_service, self._on_enable)
        self.create_service(Trigger, self.cfg.stop_service, self._on_stop)

        # 进程视角的活性交给 session：动作图在服务端死后还能报 ready 20 s+，不够
        if self.planner_supervisor is not None:
            self.session.set_planner_probes(
                liveness=self._planner_liveness,
                supervisor=self.planner_supervisor.status,
            )

        # --- 规划后端首次探测 / 自拉起（等 executor 起来再做，避免图未发现误判）---
        if planner is not None:
            guard = {"fired": False}

            def _first_report() -> None:
                if guard["fired"]:
                    return
                guard["fired"] = True
                try:
                    self.destroy_timer(self._planner_report_timer)
                except Exception:
                    pass
                self._report_planner_state(initial=True)
                self._maybe_autostart_planner()

            timer = self.create_timer(0.5, _first_report)
            self._planner_report_timer = timer
            # 1 Hz 看门狗：不阻塞，发现死了就按 restart_max 重启，超限转 unavailable
            self.create_timer(1.0, self._on_supervise_planner)

        # --- 30 Hz tick（非阻塞）----------------------------------------
        self._timer = self.create_timer(1.0 / self.cfg.rate_hz, self._on_tick)
        if self.cfg.status_rate_hz > 0:
            self.create_timer(1.0 / self.cfg.status_rate_hz, self._on_status)

        # --- MCP ----------------------------------------------------------
        self._mcp_handle = None
        self._mcp_app = None
        if bool(g("mcp_enabled").value) and str(g("mcp_transport").value) == "http":
            self._start_mcp_http()

        self.get_logger().info(
            f"motion_server 就绪：{self.cfg.rate_hz:g} Hz pose={self.cfg.pose_frame} "
            f"interfaces={list(self.session.available_interfaces)} "
            f"planning={self._planner_state_text(planner)}"
        )

    # --- 夹爪 -----------------------------------------------------------
    def _gripper_limits(self):
        from .gripper import GripperLimits

        g = self.get_parameter
        return GripperLimits(
            travel_m=float(g("gripper_travel_m").value),
            max_speed_m_s=float(g("gripper_max_speed_m_s").value),
            close_speed_m_s=float(g("gripper_close_speed_m_s").value),
            max_accel_m_s2=float(g("gripper_max_accel_m_s2").value),
            contact_lag_m=float(g("gripper_contact_lag_m").value),
            stall_ticks=int(g("gripper_stall_ticks").value),
            startup_grace_ticks=int(g("gripper_startup_grace_ticks").value),
            effort_cap=float(g("gripper_effort_cap").value),
            preload_m=float(g("gripper_preload_m").value),
            held_min_m=float(g("gripper_held_min_m").value),
            feedback_max_age_s=float(g("gripper_feedback_max_age_s").value),
        )

    def _read_gripper_feedback(self) -> dict[str, Any] | None:
        """夹爪（位置, 力矩, 年龄）。力矩优先取 /joint_states 的 effort。"""
        snapshot = self._joints.snapshot()
        if snapshot is None:
            return None
        by_name = snapshot.by_name()
        out: dict[str, Any] = {}
        for arm in ("left", "right"):
            entry = by_name.get(f"{arm}_gripper")
            if entry is None:
                continue
            out[arm] = {
                "position": entry["position"],
                "effort": entry["effort"],
                "age_s": snapshot.age_s,
            }
        return out or None

    # --- 规划栈装配 -----------------------------------------------------
    def _build_planner_supervisor(self, planner):
        """``planner_autostart`` 打开时，MCP 负责把 move_group 拉起来。"""
        g = self.get_parameter
        if planner is None or not bool(g("planner_autostart").value):
            return None
        from .planner_supervisor import PlannerSupervisor

        args = [str(a) for a in (g("planner_launch_args").value or []) if str(a)]
        namespace = self._planner_namespace
        launch_file = str(g("planner_launch_file").value)
        package = str(g("planner_launch_package").value)
        action_name = self._planner_action_name

        refusal = planner_launch.check_launch_choice(
            launch_file, namespace=namespace, action_name=action_name
        )
        if refusal and not bool(g("planner_allow_duplicate_rsp").value):
            self.get_logger().error(f"拒绝拉起规划栈：{refusal}")
            return None
        if refusal:
            self.get_logger().warning(
                f"planner_allow_duplicate_rsp=true：仍按 {launch_file} 拉起，"
                "运控可能因重复的 /robot_description 发布者进 FAULT"
            )

        if namespace:
            self.get_logger().info(
                f"规划栈命名空间隔离：/{namespace}（动作服务 {action_name}）"
            )

        argv = planner_launch.build_planner_argv(
            launch_package=package,
            launch_file=launch_file,
            namespace=namespace,
            extra_args=args,
        )
        probe = getattr(planner, "availability", None)
        supervisor = PlannerSupervisor(
            argv,
            probe=(lambda: bool(probe().ready)) if probe is not None else (lambda: False),
            start_timeout_s=float(g("planner_start_timeout_s").value),
            restart_max=int(g("planner_restart_max").value),
            log_dir=str(g("planner_log_dir").value or "") or None,
        )
        self.get_logger().info(f"planner_autostart=on：{ ' '.join(argv) }")
        return supervisor

    def _planner_state_text(self, planner) -> str:
        """启动日志用：如实反映，但**不阻塞**（探测靠 spin 后的定时器）。"""
        if planner is None:
            return "off"
        availability = self.session.planner_availability()
        supervisor = getattr(self, "planner_supervisor", None)
        if supervisor is None:
            return f"{availability.backend}:{availability.state}"
        return f"{availability.backend}:{supervisor.status()['state']}"

    def _report_planner_state(self, *, initial: bool = False) -> None:
        availability = self.session.planner_availability()
        if availability.state == "ready":
            self.get_logger().info(
                f"规划后端就绪：{availability.backend}（{self.cfg.move_action}）"
            )
            return
        self.get_logger().warning(
            f"规划后端不可用：{availability.state} —— {availability.detail}。"
            "全局位姿接口(③)不会被列出；关节直通(①)/位姿直通(②)不受影响。"
            + (
                "（planner_autostart 未开启：需要外部先起 move_group）"
                if initial and self.planner_supervisor is None
                else ""
            )
        )

    def _planner_liveness(self) -> dict[str, Any]:
        """给 session 的"进程视角"：我们管着它、但它还在不在跑。"""
        supervisor = getattr(self, "planner_supervisor", None)
        if supervisor is None:
            return {"managed": False, "running": False, "detail": ""}
        state = supervisor.status()
        running = supervisor.owns_running_process()
        owned = state.get("state") in ("ready", "starting", "crashed") and (
            state.get("pgid") is not None or state.get("pid") is not None
        )
        return {
            "managed": bool(owned),
            "running": bool(running),
            "detail": (
                ""
                if running
                else f"move_group 进程已不在（supervisor state={state.get('state')}）"
            ),
        }

    def _on_supervise_planner(self) -> None:
        """1 Hz：维护所有权。发现进程没了就重启（退避封顶），并如实记日志。"""
        supervisor = getattr(self, "planner_supervisor", None)
        if supervisor is None:
            return
        try:
            before = self._planner_last_state
            state = supervisor.supervise()
            self._planner_last_state = state["state"]
            if state["state"] != before and state["state"] != "ready":
                self.get_logger().warning(
                    f"规划后端状态 {before} → {state['state']}：{state['last_error']}"
                )
            elif state["state"] == "ready" and before != "ready":
                self.get_logger().info(
                    f"规划后端已就绪（restarts={state['restarts']}, pid={state['pid']}）；③ 已开放"
                )
            elif state["state"] == "unavailable":
                self.get_logger().error(
                    f"规划后端放弃重启（{state['attempts']} 次）：{state['last_error']}"
                )
        except Exception as exc:  # 看门狗自身不能把节点搞挂
            self.get_logger().error(f"规划监督失败：{type(exc).__name__}: {exc}", throttle_duration_sec=10.0)

    def _maybe_autostart_planner(self) -> None:
        """``planner_autostart``：在后台线程里拉起并等就绪，绝不阻塞 30 Hz tick。"""
        supervisor = self.planner_supervisor
        if supervisor is None or (self._planner_thread is not None and self._planner_thread.is_alive()):
            return
        if self.session.planner_ready:
            self.get_logger().info("规划后端已在运行（external），不重复拉起")
            return

        def _run() -> None:
            state = supervisor.ensure_running()
            if state["state"] in ("ready", "external"):
                self.get_logger().info(
                    f"规划后端可用：{state['state']}（pid={state['pid']}，"
                    f"log={state['log_path']}）；全局位姿接口(③)已开放"
                )
            else:
                self.get_logger().error(
                    f"规划后端仍不可用：state={state['state']} —— {state['last_error']}。"
                    "全局位姿接口(③)保持关闭。"
                )

        self._planner_thread = threading.Thread(target=_run, name="planner-autostart", daemon=True)
        self._planner_thread.start()

    def _publish_gripper_command(self) -> None:
        """30 Hz 把斜坡当前值发到 /gripper/command（归一化，运控层已有入口）。

        载荷里只有被指挥过的臂：没收到指令的夹爪若收到 ``0.0`` 会被当成"闭到底"。
        """
        payload = self.session.gripper_command()
        if not payload["positions"]:
            return
        msg = self._gripper_msg_type()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f"{arm}_gripper" for arm in payload["positions"]]
        msg.position = [float(u) for u in payload["positions"].values()]
        self._gripper_pub.publish(msg)

    def _gripper_msg_type(self):
        from sensor_msgs.msg import JointState

        return JointState()

    # --- 相机装配 -------------------------------------------------------
    def _build_frames(self):
        """构造单帧视觉客户端；返回 ``(client|None, 不可用原因)``。

        原因会进 ``capabilities().cameras.detail`` —— 调用方必须能区分
        "部署没接相机" / "接口包缺失" / "被 camera_enabled 关掉"。
        """
        g = self.get_parameter
        if not bool(g("camera_enabled").value):
            return None, "camera_enabled=false：本节点没有启用相机工具"
        from .frame_ros import RosFrameTransport, srv_types_available
        from .frames import FrameClient, FrameConfig

        config = FrameConfig(
            frame_service=str(g("frame_service").value),
            describe_service=str(g("describe_service").value),
            timeout_s=float(g("camera_wait_s").value),
            save_dir=str(g("camera_save_dir").value or "") or None,
        )
        ok, reason = srv_types_available()
        if not ok:
            # 部署问题：如实说清楚，不注册一个只会失败的取图工具
            self.get_logger().warning(f"单帧视觉不可用（相机工具不注册）：{reason}")
            return None, f"单帧视觉接口不可用：{reason}"
        transport = RosFrameTransport(self, config)
        self.get_logger().info(
            f"单帧视觉就绪：frame={config.frame_service} describe={config.describe_service} "
            f"timeout={config.timeout_s:g}s"
        )
        client = FrameClient(
            transport,
            default_timeout_s=config.timeout_s,
            save_dir=config.save_dir,
        )
        return client, ""

    # --- 深度装配 -------------------------------------------------------
    def _build_depth(self):
        """构造深度传输。创建时不连服务（惰性），usb_cam 部署也能正常起节点。"""
        g = self.get_parameter
        from .depth import DepthConfig
        from .depth_ros import RosDepthTransport

        try:
            config = DepthConfig(
                head_camera=str(g("head_camera").value),
                depth_service=str(g("depth_service").value),
                points_service=str(g("points_service").value),
                pixel_service=str(g("pixel_service").value),
                timeout_s=float(g("depth_timeout_s").value),
                save_png=bool(g("depth_save_png").value),
                save_preview=bool(g("depth_save_preview").value),
            )
        except ValueError as exc:
            self.get_logger().error(f"深度配置非法（深度工具将不可用）：{exc}")
            return None
        self.get_logger().info(
            f"深度：head_camera={config.head_camera} "
            f"depth_service={config.depth_service} "
            f"{'（需要 lite_realsense 在跑）' if config.is_realsense else '（工具会提示换成 RealSense）'}"
        )
        return RosDepthTransport(self, config)

    # --- ② 装配 ---------------------------------------------------------
    def _build_policy_tools(self):
        """策略进程管理是可选的：没有 registry 文件就不注册 ② 工具。"""
        g = self.get_parameter
        path = str(g("policy_registry_file").value or "").strip()
        if not path or not bool(g("policy_enabled").value):
            return None
        from call_policy_tools.feed import build_feeds
        from call_policy_tools.manager import PolicyProcessManager
        from call_policy_tools.registry import PolicyRegistry
        from call_policy_tools.tools import PolicyTools

        try:
            registry = PolicyRegistry.from_file(path)
        except Exception as exc:  # 白名单坏了就明确禁用，不半启动
            self.get_logger().error(f"策略 registry 加载失败（② 工具已禁用）：{exc}")
            return None
        manager = PolicyProcessManager(
            registry, log_dir=str(g("policy_log_dir").value or "") or None
        )
        feeds = build_feeds(registry.names(), self.runtime)
        self.get_logger().info(
            f"② 策略管理就绪：policies={list(registry.names())} feeds={sorted(feeds)} "
            f"repo_root={registry.repo_root}"
        )
        return PolicyTools(manager=manager, runtime=self.runtime, feeds=feeds)

    # --- 参数小工具 -----------------------------------------------------
    def _param_str(self, name: str, default: str) -> str:
        self.declare_parameter(name, default)
        return str(self.get_parameter(name).value)

    # --- 定时器 ---------------------------------------------------------
    def _on_tick(self) -> None:
        try:
            # 每拍刷新一次末端位姿历史：关节模式下 session 不读 TF，
            # 但 state provider 的 twist 估计需要连续的采样。
            self._pose_tracker.read()
            self.runtime.tick()
            self._publish_gripper_command()
        except Exception as exc:  # 单拍异常不能杀掉 30 Hz 流
            self.session.tick_errors += 1  # 如实计数：别让丢帧无声无息
            self.get_logger().error(
                f"tick 失败（累计 {self.session.tick_errors} 次）：{type(exc).__name__}: {exc}",
                throttle_duration_sec=5.0,
            )

    def _on_status(self) -> None:
        msg = String()
        msg.data = status_json(self.runtime.status())
        self._status_pub.publish(msg)

    # --- 服务 -----------------------------------------------------------
    def _on_enable(self, request, response):
        payload = tools.arm(self.runtime, confirm=True)
        response.success = bool(payload.get("ok"))
        response.message = "armed" if response.success else str(payload.get("reason", "rejected"))
        return response

    def _on_stop(self, request, response):
        payload = tools.stop(self.runtime)
        response.success = bool(payload.get("ok", True))
        response.message = "stopped"
        return response

    # --- MCP ------------------------------------------------------------
    def _start_mcp_http(self) -> None:
        g = self.get_parameter
        tokens = tokens_from_param_and_env(g("mcp_auth_tokens").value)
        config = HttpConfig(
            host=str(g("mcp_host").value),
            port=int(g("mcp_port").value),
            tokens=tokens,
        )
        from .mcp_server import build_server

        self._mcp_app = build_server(self.runtime, policy_tools=self.policy_tools)
        self._mcp_handle = start_http_server(self._mcp_app, config)
        self.get_logger().info(
            f"MCP 已启动：http://{config.host}:{config.port}{config.path} "
            f"auth={'token 白名单' if tokens else '无（仅 loopback）'}"
        )

    def destroy_node(self) -> bool:
        try:
            if getattr(self, "policy_tools", None) is not None:
                self.policy_tools.shutdown()
                self.policy_tools = None
            if getattr(self, "frames", None) is not None:
                self.frames = None
                self.runtime.frames = None
            if getattr(self, "planner_supervisor", None) is not None:
                self.planner_supervisor.stop()
                self.planner_supervisor = None
            if self._mcp_handle is not None:
                self._mcp_handle.stop()
                self._mcp_handle = None
            self.runtime.stop()
        finally:
            return super().destroy_node()


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = MotionServerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
