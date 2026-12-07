"""``lite_depth_server``：把 RealSense 的深度/点云变成**一次性服务**调用。

设计要点
--------
1. **触发即取，不持续推流**：收到服务请求才建立临时订阅，拿到一帧立刻
   ``destroy_subscription``。D435i 的点云话题约 640x480x16B ≈ 5 MB/帧，30 Hz 就是
   150 MB/s；只在需要时取一帧，宿主机与网络都省。
2. **点云默认自己反投影**，不打开 ``pointcloud.enable``（那会持续推流）。
   若上游已经有点云话题，可把 ``points_topic`` 设上，节点会取一帧 PointCloud2。
3. **必须用多线程执行器**：服务回调里要等订阅回调，若用单线程执行器会自己等自己。
   因此节点把服务放在 Reentrant 组、临时订阅放在另一个组，并在 ``main`` 里用
   ``MultiThreadedExecutor``。
4. 失败信息必须可行动：超时时顺带列出当前图里跟 depth/point 相关的话题，
   省得再让用户去 ``ros2 topic list`` 猜。
"""

from __future__ import annotations

import os
import time
import traceback

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from lite_vision_interfaces.srv import CaptureDepth, CapturePoints, PixelToPoint

from .depthmath import (
    Intrinsics,
    bounds,
    depth_stats,
    deproject,
    dtype_for_encoding,
    image_to_array,
    limit_points,
    output_paths,
    pixel_point,
    points_from_pointcloud2,
    to_metres,
    voxel_downsample,
    write_pcd_ascii,
)
from .oneshot import OneShot
from .png import colorize_depth, draw_marker, write_gray16, write_rgb8

_DEFAULT_SAVE_DIR = os.path.expanduser("~/.cache/lite_vision/depth")


class DepthServer(Node):
    def __init__(self) -> None:
        super().__init__("lite_depth_server")
        d = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("depth_topic", "/camera/aligned_depth_to_color/image_raw", d)
        self.declare_parameter("depth_info_topic", "/camera/aligned_depth_to_color/camera_info", d)
        self.declare_parameter("points_topic", "", d)
        self.declare_parameter("depth_service", "/lite_vision/depth/capture", d)
        self.declare_parameter("points_service", "/lite_vision/points/capture", d)
        self.declare_parameter("pixel_service", "/lite_vision/pixel/point", d)
        self.declare_parameter("timeout_s", 2.0, d)
        self.declare_parameter("save_dir", _DEFAULT_SAVE_DIR, d)
        self.declare_parameter("depth_scale_m", 0.001, d)
        self.declare_parameter("min_range_m", 0.05, d)
        self.declare_parameter("max_range_m", 3.0, d)
        self.declare_parameter("default_voxel_m", 0.01, d)
        self.declare_parameter("default_max_points", 200000, d)

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.depth_topic = str(g("depth_topic"))
        self.depth_info_topic = str(g("depth_info_topic"))
        self.points_topic = str(g("points_topic"))
        self.timeout_s = float(g("timeout_s"))
        self.save_dir = str(g("save_dir"))
        self.depth_scale_m = float(g("depth_scale_m"))
        self.min_range_m = float(g("min_range_m"))
        self.max_range_m = float(g("max_range_m"))
        self.default_voxel_m = float(g("default_voxel_m"))
        self.default_max_points = int(g("default_max_points"))
        self.captures = 0
        self.failures = 0

        # 服务与临时订阅必须在**不同**回调组，否则等待会自锁
        self._service_group = ReentrantCallbackGroup()
        self._sub_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            CaptureDepth, str(g("depth_service")), self._on_capture_depth, callback_group=self._service_group
        )
        self.create_service(
            CapturePoints, str(g("points_service")), self._on_capture_points, callback_group=self._service_group
        )
        self.create_service(
            PixelToPoint, str(g("pixel_service")), self._on_pixel_point, callback_group=self._service_group
        )
        self.get_logger().info(
            f"lite_depth_server 就绪：depth={self.depth_topic} info={self.depth_info_topic} "
            f"points={'话题 ' + self.points_topic if self.points_topic else '反投影'} "
            f"pixel={g('pixel_service')} save_dir={self.save_dir}"
        )

    # --- 一次性取帧 -----------------------------------------------------
    def _take(self, msg_type, topic: str, timeout_s: float):
        """临时订阅 → 等一帧 → 立刻销毁订阅。返回 ``(msg|None, 等待秒数)``。"""
        shot = OneShot(max(0.0, float(timeout_s)))
        subscription = self.create_subscription(
            msg_type, topic, shot.on_message, qos_profile_sensor_data, callback_group=self._sub_group
        )
        try:
            return shot.wait()
        finally:
            self.destroy_subscription(subscription)

    def _topic_hint(self) -> str:
        """超时时列出可能的深度/点云话题，省一次排查。"""
        candidates = [
            f"{name} [{','.join(types)}]"
            for name, types in self.get_topic_names_and_types()
            if any(token in name for token in ("depth", "point"))
        ]
        return "；当前可见：" + "，".join(candidates) if candidates else "；当前图里没有任何 depth/point 话题（驱动没起来？）"

    # --- 深度 -----------------------------------------------------------
    def _on_capture_depth(self, request, response):
        timeout = float(request.timeout_s) if float(request.timeout_s) > 0 else self.timeout_s
        msg, waited = self._take(Image, self.depth_topic, timeout)
        if msg is None:
            self.failures += 1
            response.ok = False
            response.message = (
                f"{timeout:.1f}s 内没等到深度帧（topic={self.depth_topic}）{self._topic_hint()}"
            )
            return response
        try:
            raw = image_to_array(msg)
            depth_m = to_metres(raw, depth_scale_m=self.depth_scale_m)
            stats = depth_stats(depth_m, min_range_m=self.min_range_m, max_range_m=self.max_range_m)
            png_path = ""
            preview_path = ""
            if bool(request.save_preview):
                preview = colorize_depth(depth_m, min_m=self.min_range_m, max_m=self.max_range_m)
                preview_path = str(
                    write_rgb8(
                        output_paths(str(request.save_path), self.save_dir, "depth_preview", default_ext=".png"),
                        preview,
                    )
                )
            if bool(request.save_png):
                png_path = str(
                    write_gray16(
                        output_paths(str(request.save_path), self.save_dir, "depth", default_ext=".png"), raw
                    )
                )
        except Exception as exc:  # noqa: BLE001 - 服务必须给出原因而不是抛栈
            self.get_logger().error(f"深度处理失败：{exc}\n{traceback.format_exc()}")
            self.failures += 1
            response.ok = False
            response.message = f"深度帧处理失败：{type(exc).__name__}: {exc}"
            return response

        self.captures += 1
        response.ok = True
        response.width = int(getattr(msg, "width", 0))
        response.height = int(getattr(msg, "height", 0))
        response.encoding = str(getattr(msg, "encoding", ""))
        response.frame_id = str(getattr(msg.header, "frame_id", ""))
        response.stamp_s = _stamp(getattr(msg, "header", None))
        response.min_m = float(stats.min_m)
        response.max_m = float(stats.max_m)
        response.mean_m = float(stats.mean_m)
        response.median_m = float(stats.median_m)
        response.valid_ratio = float(stats.valid_ratio)
        response.png_path = png_path
        response.preview_path = preview_path
        response.message = (
            f"{response.width}x{response.height} {response.encoding} "
            f"median={stats.median_m:.3f}m valid={stats.valid_ratio:.0%} waited={waited:.2f}s"
        )
        return response

    # --- 点云 -----------------------------------------------------------
    def _on_capture_points(self, request, response):
        timeout = float(request.timeout_s) if float(request.timeout_s) > 0 else self.timeout_s
        started = time.monotonic()
        try:
            if self.points_topic:
                cloud, waited = self._take(PointCloud2, self.points_topic, timeout)
                if cloud is None:
                    self.failures += 1
                    response.ok = False
                    response.message = (
                        f"{timeout:.1f}s 内没等到点云（topic={self.points_topic}）{self._topic_hint()}"
                    )
                    return response
                raw_points = points_from_pointcloud2(cloud)
                frame_id = str(getattr(cloud.header, "frame_id", ""))
                stamp_s = _stamp(getattr(cloud, "header", None))
            else:
                # 自己反投影：先拿深度帧，再用剩余预算拿 camera_info
                image, _ = self._take(Image, self.depth_topic, timeout * 0.7)
                if image is None:
                    self.failures += 1
                    response.ok = False
                    response.message = (
                        f"{timeout:.1f}s 内没等到深度帧（topic={self.depth_topic}），无法反投影"
                        f"{self._topic_hint()}"
                    )
                    return response
                remain = max(0.2, timeout - (time.monotonic() - started))
                info, _ = self._take(CameraInfo, self.depth_info_topic, remain)
                if info is None:
                    self.failures += 1
                    response.ok = False
                    response.message = (
                        f"没等到相机内参（topic={self.depth_info_topic}）：反投影需要它。"
                        "也可以把 points_topic 指向驱动的点云话题"
                    )
                    return response
                depth_m = to_metres(image_to_array(image), depth_scale_m=self.depth_scale_m)
                raw_points = deproject(
                    depth_m,
                    Intrinsics.from_camera_info(info),
                    min_range_m=self.min_range_m,
                    max_range_m=self.max_range_m,
                )
                frame_id = str(getattr(image.header, "frame_id", ""))
                stamp_s = _stamp(getattr(image, "header", None))

            voxel = float(request.voxel_m) if float(request.voxel_m) > 0 else self.default_voxel_m
            limit = int(request.max_points) if int(request.max_points) > 0 else self.default_max_points
            points = limit_points(voxel_downsample(raw_points, voxel), limit)
            box = bounds(points) or {}
            pcd_path = ""
            if bool(request.save_pcd) and points.shape[0]:
                pcd_path = str(
                    write_pcd_ascii(
                        output_paths(str(request.save_path), self.save_dir, "points", default_ext=".pcd"),
                        points,
                        frame_id=frame_id,
                    )
                )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"点云处理失败：{exc}\n{traceback.format_exc()}")
            self.failures += 1
            response.ok = False
            response.message = f"点云处理失败：{type(exc).__name__}: {exc}"
            return response

        self.captures += 1
        response.ok = True
        response.points = int(points.shape[0])
        response.raw_points = int(raw_points.shape[0])
        response.frame_id = frame_id
        response.stamp_s = stamp_s
        response.pcd_path = pcd_path
        response.min_x = float(box.get("min_x", 0.0))
        response.max_x = float(box.get("max_x", 0.0))
        response.min_y = float(box.get("min_y", 0.0))
        response.max_y = float(box.get("max_y", 0.0))
        response.min_z = float(box.get("min_z", 0.0))
        response.max_z = float(box.get("max_z", 0.0))
        response.centroid_x = float(box.get("centroid_x", 0.0))
        response.centroid_y = float(box.get("centroid_y", 0.0))
        response.centroid_z = float(box.get("centroid_z", 0.0))
        response.message = (
            f"{response.points}/{response.raw_points} 点 voxel={voxel:g}m frame={frame_id or '?'}"
        )
        return response


    # --- 单像素 → 三维点 -------------------------------------------------
    def _on_pixel_point(self, request, response):
        """把一个彩色图像素反投影成相机坐标系下的点。

        深度已 align 到彩色，所以「彩色图上的像素」直接就是深度图上的像素；
        反投影用同一张 camera_info 的内参，结果落在深度图的 frame 里（通常
        camera_color_optical_frame：x 右、y 下、z 前）。
        """
        timeout = float(request.timeout_s) if float(request.timeout_s) > 0 else self.timeout_s
        started = time.monotonic()
        try:
            image, _ = self._take(Image, self.depth_topic, timeout * 0.7)
            if image is None:
                self.failures += 1
                response.ok = False
                response.message = (
                    f"{timeout:.1f}s 内没等到深度帧（topic={self.depth_topic}）{self._topic_hint()}"
                )
                return response
            remain = max(0.2, timeout - (time.monotonic() - started))
            info, _ = self._take(CameraInfo, self.depth_info_topic, remain)
            if info is None:
                self.failures += 1
                response.ok = False
                response.message = f"没等到相机内参（topic={self.depth_info_topic}）：反投影需要它"
                return response

            depth_m = to_metres(image_to_array(image), depth_scale_m=self.depth_scale_m)
            point = pixel_point(
                depth_m,
                Intrinsics.from_camera_info(info),
                int(request.u),
                int(request.v),
                window_px=int(request.window_px),
                search_radius_px=int(request.search_radius_px),
                min_range_m=self.min_range_m,
                max_range_m=self.max_range_m,
            )
            marker_path = ""
            if bool(request.save_marker):
                preview = colorize_depth(depth_m, min_m=self.min_range_m, max_m=self.max_range_m)
                marked = draw_marker(preview, point.used_u, point.used_v)
                marker_path = str(
                    write_rgb8(
                        output_paths("", self.save_dir, f"pixel_{point.used_u}_{point.used_v}", default_ext=".png"),
                        marked,
                    )
                )
        except ValueError as exc:  # 越界 / 无有效深度 / 内参非法：都是可行动原因
            self.failures += 1
            response.ok = False
            response.message = str(exc)
            return response
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"像素反投影失败：{exc}\n{traceback.format_exc()}")
            self.failures += 1
            response.ok = False
            response.message = f"像素反投影失败：{type(exc).__name__}: {exc}"
            return response

        self.captures += 1
        response.ok = True
        response.u = point.u
        response.v = point.v
        response.used_u = point.used_u
        response.used_v = point.used_v
        response.depth_m = float(point.depth_m)
        response.x = float(point.x)
        response.y = float(point.y)
        response.z = float(point.z)
        response.frame_id = str(getattr(image.header, "frame_id", ""))
        response.stamp_s = _stamp(getattr(image, "header", None))
        response.valid_pixels = int(point.valid_pixels)
        response.spread_m = float(point.spread_m)
        response.width = int(getattr(image, "width", 0))
        response.height = int(getattr(image, "height", 0))
        response.marker_path = marker_path
        suffix = f" → 最近有效像素 ({point.used_u}, {point.used_v})" if point.searched else ""
        response.message = (
            f"({point.u}, {point.v}){suffix} depth={point.depth_m:.3f}m "
            f"xyz=({point.x:.3f}, {point.y:.3f}, {point.z:.3f})m "
            f"valid_px={point.valid_pixels} spread={point.spread_m:.3f}m"
        )
        return response


def _stamp(header: object) -> float:
    try:
        stamp = getattr(header, "stamp")
        nsec = getattr(stamp, "nanosec", None)
        if nsec is None:
            nsec = getattr(stamp, "nsecs", 0)
        return float(stamp.sec) + float(nsec) * 1e-9
    except Exception:
        return 0.0


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = DepthServer()
    executor = MultiThreadedExecutor(num_threads=4)  # 服务回调里要等订阅回调，必须多线程
    executor.add_node(node)  # Jazzy：Executor.spin() 不再接受 node 参数
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
