#!/usr/bin/env python3
import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


MSG_TYPES = {
    "image": Image,
    "compressed": CompressedImage,
}


class WindowStats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.count = 0
        self.mean = 0.0
        self.m2 = 0.0
        self.min_value = None
        self.max_value = None

    def add(self, value):
        self.count += 1
        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)
        self.min_value = value if self.min_value is None else min(self.min_value, value)
        self.max_value = value if self.max_value is None else max(self.max_value, value)

    @property
    def stddev(self):
        if self.count < 2:
            return 0.0
        return math.sqrt(self.m2 / (self.count - 1))


class TopicMonitor(Node):
    def __init__(self, args):
        super().__init__("camera_topic_stability_monitor")
        self.args = args
        self.started_at = time.monotonic()
        self.last_msg_at = None
        self.total_messages = 0
        self.total_gaps = 0
        self.window_messages = 0
        self.window_gaps = 0
        self.all_intervals = WindowStats()
        self.window_intervals = WindowStats()
        self.last_report_at = self.started_at

        msg_type = MSG_TYPES[args.msg_type]
        self.create_subscription(msg_type, args.topic, self.on_message, 100)

    def on_message(self, _msg):
        now = time.monotonic()
        self.total_messages += 1
        self.window_messages += 1
        if self.last_msg_at is not None:
            interval = now - self.last_msg_at
            self.all_intervals.add(interval)
            self.window_intervals.add(interval)
            if interval > self.args.gap_threshold:
                self.total_gaps += 1
                self.window_gaps += 1
        self.last_msg_at = now

    def maybe_report(self):
        now = time.monotonic()
        if now - self.last_report_at < self.args.report_period:
            return
        elapsed = now - self.started_at
        window_elapsed = now - self.last_report_at
        total_rate = self.total_messages / elapsed if elapsed > 0 else 0.0
        window_rate = self.window_messages / window_elapsed if window_elapsed > 0 else 0.0
        silence = None if self.last_msg_at is None else now - self.last_msg_at
        device_state = "ok"
        missing = [path for path in self.args.device if not os.path.exists(path)]
        if missing:
            device_state = "missing:" + ",".join(missing)
        silence_text = "none" if silence is None else f"{silence:.3f}s"
        print(
            "report "
            f"elapsed={elapsed:.1f}s "
            f"window_msgs={self.window_messages} "
            f"window_rate={window_rate:.3f}hz "
            f"total_msgs={self.total_messages} "
            f"total_rate={total_rate:.3f}hz "
            f"window_max_gap={self.window_intervals.max_value or 0.0:.3f}s "
            f"window_gaps={self.window_gaps} "
            f"total_gaps={self.total_gaps} "
            f"last_msg_age={silence_text} "
            f"device={device_state}",
            flush=True,
        )
        self.window_messages = 0
        self.window_gaps = 0
        self.window_intervals.reset()
        self.last_report_at = now


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True)
    parser.add_argument("--msg-type", choices=sorted(MSG_TYPES), required=True)
    parser.add_argument("--duration", type=float, default=1800.0)
    parser.add_argument("--report-period", type=float, default=60.0)
    parser.add_argument("--gap-threshold", type=float, default=0.1)
    parser.add_argument("--device", action="append", default=[])
    args = parser.parse_args()

    rclpy.init()
    monitor = TopicMonitor(args)
    deadline = time.monotonic() + args.duration
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(monitor, timeout_sec=0.1)
            monitor.maybe_report()
    finally:
        monitor.maybe_report()
        elapsed = time.monotonic() - monitor.started_at
        total_rate = monitor.total_messages / elapsed if elapsed > 0 else 0.0
        print(
            "summary "
            f"elapsed={elapsed:.1f}s "
            f"total_msgs={monitor.total_messages} "
            f"total_rate={total_rate:.3f}hz "
            f"avg_interval={monitor.all_intervals.mean:.4f}s "
            f"min_interval={monitor.all_intervals.min_value or 0.0:.4f}s "
            f"max_interval={monitor.all_intervals.max_value or 0.0:.4f}s "
            f"stddev_interval={monitor.all_intervals.stddev:.4f}s "
            f"gaps_over_{args.gap_threshold:.3f}s={monitor.total_gaps}",
            flush=True,
        )
        monitor.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
