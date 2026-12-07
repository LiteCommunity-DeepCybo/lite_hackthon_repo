"""一次性单帧视觉服务（lite_frame_service）。

纯消费者：订阅 ``usb_cam`` / RealSense 已发布的压缩图像话题并缓存最新一帧。

* ``config`` —— 配置解析 / 相机别名（无 ROS，便于单测）
* ``cache``  —— 最新帧缓存 + 新鲜度判定 + 帧率估算（无 ROS）
* ``jpeg``   —— 从 SOF 段头读分辨率（无 ROS）
* ``server`` —— ROS 2 节点：``CaptureFrame`` + ``DescribeCameras``
"""

__all__ = ["cache", "config", "jpeg", "server"]
