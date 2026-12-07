"""``lite_frame_server``：把"现在这一帧"变成**一次性服务调用**。

设计原则：**服务不碰设备，只消费图像话题。**

* 采集归采集：``usb_cam``（腕部，MJPG 720p 直通）与 RealSense（头部）按 ``framerate``
  持续发布 ``.../image_raw/compressed``；VLA 数采要 30 Hz，Agent 读图 10 Hz，
  差别只在**采集侧的 params**（``params_vla.yaml`` / ``params_agent.yaml``），
  本服务不参与，所以永远不会和 30 Hz 采集抢设备；
* 服务只管"最新一帧"：订阅回调只覆盖一个槽位（不排队、不积压），请求来了够新就立刻
  返回，不够新就等一帧更新的；等不到就**如实失败**（不返回旧图充数）；
* 不解码：压缩话题的 JPEG 字节原样返回（尺寸从 SOF 段头读，不调 cv2/PIL）；
* 头部/腕部同一套逻辑：RealSense 的特判只在 ``lite_realsense`` 的**深度**服务里，
  RGB 通路三路共用——将来头部换成 USB2.0 webcam 也不用改这里。

延迟：正常情况下就是"取缓存 + 拷贝"，与直接读话题同量级（毫秒级），冷启动延迟消失。

**执行器**：``CaptureFrame`` 要"等一帧更新的"，就必须让订阅回调在等待期间继续跑，所以用
``MultiThreadedExecutor``；但 rclpy(Jazzy) 的 ``MultiThreadedExecutor.spin()``（无 timeout）
实测只有约 3 Hz/话题，同样的负载换成 ``spin_once(0.05)`` 循环是约 10 Hz（单线程也是 10 Hz）。
所以这里**自己驱动循环**，别换回 ``executor.spin()``。
"""

from __future__ import annotations

import json
import os
import time
from typing import Any

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from lite_vision_interfaces.srv import CaptureFrame, DescribeCameras

from .cache import LatestFrame
from .config import FrameServiceConfig, parse_config
from .jpeg import image_size

# spin_once 的超时：这是"多久看一次有没有新回调"。见模块 docstring 里 spin() 的坑。
SPIN_TIMEOUT_S = 0.05
# 线程池大小：每个等待型 CaptureFrame 会占一个线程（最长 timeout_s），订阅回调也要线程
NUM_THREADS = 6


class FrameServer(Node):
    def __init__(self) -> None:
        super().__init__("lite_frame_server")
        descriptor = ParameterDescriptor(dynamic_typing=True)
        for name, default in (
            ("cameras", ""),
            ("frame_service", "/lite_vision/frame/capture"),
            ("describe_service", "/lite_vision/cameras"),
            ("timeout_s", 2.0),
            ("fresh_age_s", 0.5),
            ("stale_after_s", 2.0),
            ("save_dir", "~/.cache/lite_vision/frame"),
        ):
            self.declare_parameter(name, default, descriptor)

        params = {
            name: self.get_parameter(name).value
            for name in (
                "cameras",
                "frame_service",
                "describe_service",
                "timeout_s",
                "fresh_age_s",
                "stale_after_s",
                "save_dir",
            )
        }
        self.config: FrameServiceConfig = parse_config(params)
        self.requests = 0
        self.failures = 0

        self._group = ReentrantCallbackGroup()
        self._frames: dict[str, LatestFrame] = {}
        for name, spec in self.config.cameras.items():
            cache = LatestFrame(name, spec.topic)
            self._frames[name] = cache
            self.create_subscription(
                CompressedImage,
                spec.topic,
                lambda msg, cache=cache: self._on_image(cache, msg),
                qos_profile_sensor_data,
                callback_group=self._group,
            )

        self.create_service(
            CaptureFrame, self.config.frame_service, self._on_capture, callback_group=self._group
        )
        self.create_service(
            DescribeCameras, self.config.describe_service, self._on_describe, callback_group=self._group
        )
        self.get_logger().info(
            f"lite_frame_server 就绪：frame={self.config.frame_service} "
            f"describe={self.config.describe_service} "
            f"cameras={ {n: s.topic for n, s in self.config.cameras.items()} } "
            f"timeout={self.config.timeout_s:g}s fresh<={self.config.fresh_age_s:g}s"
        )

    # --- 订阅回调：只更新一帧 -------------------------------------------
    def _on_image(self, cache: LatestFrame, msg: Any) -> None:
        cache.on_message(msg)
        frame = cache.latest()
        if frame is not None and frame.width == 0:      # 分辨率只在首帧解析一次
            width, height = image_size(frame.data)
            cache.set_size(width, height)

    # --- CaptureFrame ---------------------------------------------------
    def _on_capture(self, request, response):
        self.requests += 1
        try:
            name = self.config.resolve(request.camera)
        except KeyError as exc:
            self.failures += 1
            response.ok = False
            response.message = str(exc)
            return response
        spec = self.config.cameras[name]
        cache = self._frames[name]
        timeout_s = float(request.timeout_s) if float(request.timeout_s) > 0 else self.config.timeout_s

        frame, reason = cache.wait_fresh(timeout_s=timeout_s, fresh_age_s=self.config.fresh_age_s)
        if frame is None:
            self.failures += 1
            response.ok = False
            response.camera = name
            response.message = self._failure_message(spec.topic, reason)
            return response

        response.ok = True
        response.camera = name
        response.width = int(frame.width)
        response.height = int(frame.height)
        response.encoding = "jpeg"
        response.frame_id = str(frame.frame_id or name)
        response.stamp_s = float(frame.stamp_s or 0.0)
        response.image = frame.data
        response.message = (
            f"{name} {frame.width}x{frame.height} jpeg {len(frame.data)}B "
            f"age={frame.age() * 1000:.0f}ms"
        )
        if bool(request.save_file):
            response.saved_path = self._save(name, frame.data, str(request.save_path or ""))
        return response

    def _failure_message(self, topic: str, reason: str) -> str:
        """失败必须可行动：分清"没有发布者"和"有发布者但停流/掉速"——两种原因的处置完全不同。

        **不要在文案里重复相机名**：响应本来就有 ``camera`` 字段，上层（MCP）也会在聚合
        错误里拼一次 ``camera: reason``，服务端再拼就变成 ``head: head: 话题 …``。
        """
        publishers = self.count_publishers(topic)
        if publishers == 0:
            return (
                f"话题 {topic} 没有发布者 —— 采集节点（usb_cam / RealSense）没起或已退出"
                f"（ros2 topic list | grep image_raw/compressed）；{reason}"
            )
        return (
            f"{reason}；话题 {topic} 有 {publishers} 个发布者但帧不够新 —— "
            f"查采集帧率/带宽（ros2 topic hz {topic}；USB 扩展坞可能掉速）"
        )

    # --- DescribeCameras ------------------------------------------------
    def _on_describe(self, request, response):
        cameras = []
        for name, spec in self.config.cameras.items():
            cache = self._frames[name]
            state = cache.status(stale_after_s=self.config.stale_after_s)
            publishers = self.count_publishers(spec.topic)
            available = bool(state["available"])
            detail = ""
            if not available:
                detail = (
                    "no publisher on topic"
                    if publishers == 0
                    else (state.get("age_s") and f"stalled: newest frame {state['age_s']}s old") or "no frame yet"
                )
            cameras.append(
                {
                    "name": name,
                    "topic": spec.topic,
                    "available": available,
                    "publishers": publishers,
                    "fps": state.get("fps"),
                    "age_s": state.get("age_s"),
                    "width": state.get("width") or 0,
                    "height": state.get("height") or 0,
                    "frames": state.get("frames") or 0,
                    "uptime_s": state.get("uptime_s"),
                    "detail": detail,
                }
            )
        response.ok = True
        response.message = f"{len(cameras)} cameras configured"
        response.cameras_json = json.dumps(cameras, ensure_ascii=False)
        return response

    # --- 落盘（可选）----------------------------------------------------
    def _save(self, camera: str, data: bytes, save_path: str) -> str:
        if not data:
            return ""
        root = os.path.expanduser(save_path or self.config.save_dir)
        if root.lower().endswith((".jpg", ".jpeg")):
            target = root
        else:
            try:
                os.makedirs(root, exist_ok=True)
            except OSError as exc:
                self.get_logger().warning(f"建目录失败 {root}: {exc}")
                return ""
            target = os.path.join(root, f"{camera}_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
        try:
            with open(target, "wb") as handle:
                handle.write(data)
            return target
        except OSError as exc:
            self.get_logger().warning(f"写盘失败 {target}: {exc}")
            return ""


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = FrameServer()
    executor = MultiThreadedExecutor(num_threads=NUM_THREADS)
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT_S)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
