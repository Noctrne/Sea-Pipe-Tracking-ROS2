#!/usr/bin/env python3
"""Subscribe to one sensor_msgs/Image topic, save one frame to a PNG, exit.

Usage:
    ros2 run pipe_tracker save_image --ros-args -p topic:=/pipe/debug -p out:=/tmp/x.png
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class SaveImage(Node):
    def __init__(self):
        super().__init__('save_image')
        self.declare_parameter('topic', '/pipe_tracker/camera/image')
        self.declare_parameter('out', '/tmp/image.png')
        self.out = self.get_parameter('out').value
        topic = self.get_parameter('topic').value
        self.done = False
        self.sub = self.create_subscription(Image, topic, self.cb, 10)

    def cb(self, msg):
        if self.done:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(arr[:, :msg.width * 3].reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'bgr8':
            img = arr[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy()
        elif msg.encoding in ('rgba8', 'bgra8'):
            code = cv2.COLOR_RGBA2BGR if msg.encoding == 'rgba8' else cv2.COLOR_BGRA2BGR
            img = cv2.cvtColor(arr[:, :msg.width * 4].reshape(msg.height, msg.width, 4), code)
        else:
            raise RuntimeError(f'unsupported encoding {msg.encoding}')
        cv2.imwrite(self.out, img)
        self.get_logger().info(f'Saved {self.out} ({img.shape[1]}x{img.shape[0]})')
        self.done = True
        raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = SaveImage()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
