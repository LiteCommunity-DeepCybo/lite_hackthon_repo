#!/usr/bin/env python3

# Copyright 2026 TeamLite-DeepCybo
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import cv2
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class CompressedImageViewer(Node):

    def __init__(self):
        super().__init__('show_compressed_image')
        self.declare_parameter('topic', '/deepcybo/lite/camera/head/image_raw/compressed')
        self.declare_parameter('window_name', 'compressed_image')
        self.declare_parameter('fullscreen', False)
        self.declare_parameter('rotate_clockwise_90', False)
        self.declare_parameter('screen_x', 0)
        self.declare_parameter('screen_y', 0)
        self.declare_parameter('screen_width', 0)
        self.declare_parameter('screen_height', 0)

        self.topic = str(self.get_parameter('topic').value)
        self.window_name = str(self.get_parameter('window_name').value)
        self.fullscreen = bool(self.get_parameter('fullscreen').value)
        self.rotate_clockwise_90 = bool(
            self.get_parameter('rotate_clockwise_90').value)
        self.screen_x = int(self.get_parameter('screen_x').value)
        self.screen_y = int(self.get_parameter('screen_y').value)
        self.screen_width = int(self.get_parameter('screen_width').value)
        self.screen_height = int(self.get_parameter('screen_height').value)
        self.frames = 0
        self.logged_frame_shape = False
        self.window_configured = False

        self.create_subscription(CompressedImage, self.topic, self.image_callback, 10)
        self.get_logger().info(f'Subscribed to compressed image topic: {self.topic}')
        if self.fullscreen:
            self.get_logger().info(
                'Fullscreen view enabled: '
                f'window=({self.screen_x}, {self.screen_y}), '
                f'size={self.screen_width}x{self.screen_height}, '
                f'rotate_clockwise_90={self.rotate_clockwise_90}')

    def image_callback(self, msg):
        encoded = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn('Failed to decode compressed image frame')
            return

        if not self.logged_frame_shape:
            height, width = frame.shape[:2]
            self.get_logger().info(f'Decoded image frame: {width}x{height}')
            self.logged_frame_shape = True

        self.frames += 1
        frame = self.prepare_frame(frame)
        self.configure_window_once()
        cv2.imshow(self.window_name, frame)
        cv2.waitKey(1)

    def prepare_frame(self, frame):
        if not self.fullscreen:
            return frame

        if self.rotate_clockwise_90:
            frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)

        if self.screen_width > 0 and self.screen_height > 0:
            frame = self.letterbox(frame, self.screen_width, self.screen_height)

        return frame

    def letterbox(self, frame, target_width, target_height):
        frame_height, frame_width = frame.shape[:2]
        if frame_width <= 0 or frame_height <= 0:
            return frame

        scale = min(target_width / frame_width, target_height / frame_height)
        resized_width = max(1, int(round(frame_width * scale)))
        resized_height = max(1, int(round(frame_height * scale)))
        interpolation = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
        resized = cv2.resize(
            frame,
            (resized_width, resized_height),
            interpolation=interpolation)

        canvas = np.zeros((target_height, target_width, 3), dtype=frame.dtype)
        offset_x = (target_width - resized_width) // 2
        offset_y = (target_height - resized_height) // 2
        canvas[
            offset_y:offset_y + resized_height,
            offset_x:offset_x + resized_width,
        ] = resized
        return canvas

    def configure_window_once(self):
        if self.window_configured or not self.fullscreen:
            return

        cv2.namedWindow(
            self.window_name,
            cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        if self.screen_width > 0 and self.screen_height > 0:
            cv2.resizeWindow(
                self.window_name,
                self.screen_width,
                self.screen_height)
        cv2.moveWindow(self.window_name, self.screen_x, self.screen_y)
        cv2.waitKey(1)
        cv2.setWindowProperty(
            self.window_name,
            cv2.WND_PROP_FULLSCREEN,
            cv2.WINDOW_FULLSCREEN)
        self.window_configured = True


def main(args=None):
    rclpy.init(args=args)
    viewer = CompressedImageViewer()
    try:
        rclpy.spin(viewer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        viewer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
