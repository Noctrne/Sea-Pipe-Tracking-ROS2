#!/usr/bin/env python3
"""Pipe detection node (HSV colour segmentation) for the underwater pipeline world.

Subscribe : /pipe_tracker/camera/image  (sensor_msgs/Image, bridged from the
            Gazebo bottom_camera of bluerov2_heavy_pipe)
Publish   : /pipe/offset   (std_msgs/Float32)  normalized lateral offset
            /pipe/visible  (std_msgs/Bool)
            /pipe/info     (std_msgs/String) JSON with cx, width, area, frame size
            /pipe/debug    (sensor_msgs/Image, bgr8) overlay image

Offset definition (brief Day 1):
    offset = (cx - W/2) / (W/2)      in [-1, 1]
    cx is the horizontal centroid of all pipe-coloured pixels.
    offset > 0 means the pipe centroid is to the right of the image centre.

Visible flag:
    true only if the filtered colour mask has enough area and enough width;
    otherwise offset is set to 0.0 and visible=false.

No AI/ML backend: classical HSV threshold + morphology, matching the SAUVC
gate detector approach used elsewhere in the ROV stack.
"""

import json

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String


class PipeDetector(Node):
    def __init__(self):
        super().__init__('pipe_detector')

        self.declare_parameter('image_topic', '/pipe_tracker/camera/image')
        self.declare_parameter('offset_topic', '/pipe/offset')
        self.declare_parameter('visible_topic', '/pipe/visible')
        self.declare_parameter('info_topic', '/pipe/info')
        self.declare_parameter('debug_topic', '/pipe/debug')
        # HSV threshold for the orange/yellow pipe coating (OpenCV H: 0-179)
        self.declare_parameter('hsv_lower', [3, 80, 70])
        self.declare_parameter('hsv_upper', [35, 255, 255])
        self.declare_parameter('min_area_px', 400)
        self.declare_parameter('min_component_area_px', 60)
        self.declare_parameter('min_width_px', 25)
        self.declare_parameter('morph_kernel', 5)
        # optional one-shot snapshot (raw + debug) for evidence
        self.declare_parameter('snapshot_prefix', '')
        self.declare_parameter('snapshot_after_frames', 15)

        self.image_topic = self.get_parameter('image_topic').value
        self.hsv_lower = np.array(self.get_parameter('hsv_lower').value, dtype=np.uint8)
        self.hsv_upper = np.array(self.get_parameter('hsv_upper').value, dtype=np.uint8)
        self.min_area_px = int(self.get_parameter('min_area_px').value)
        self.min_component_area_px = int(self.get_parameter('min_component_area_px').value)
        self.min_width_px = int(self.get_parameter('min_width_px').value)
        self.morph_kernel = int(self.get_parameter('morph_kernel').value)
        self.snapshot_prefix = self.get_parameter('snapshot_prefix').value
        self.snapshot_after_frames = int(self.get_parameter('snapshot_after_frames').value)

        self.offset_pub = self.create_publisher(
            Float32, self.get_parameter('offset_topic').value, 10)
        self.visible_pub = self.create_publisher(
            Bool, self.get_parameter('visible_topic').value, 10)
        self.info_pub = self.create_publisher(
            String, self.get_parameter('info_topic').value, 10)
        self.debug_pub = self.create_publisher(
            Image, self.get_parameter('debug_topic').value, 10)

        self.sub = self.create_subscription(Image, self.image_topic, self.image_cb, 10)
        self.frame_count = 0
        self.snapshot_saved = False
        self.kernel = np.ones((self.morph_kernel, self.morph_kernel), np.uint8)

        self.get_logger().info(
            f'pipe_detector ready on {self.image_topic} | HSV {self.hsv_lower.tolist()}..'
            f'{self.hsv_upper.tolist()} | min_area={self.min_area_px} '
            f'min_width={self.min_width_px}')

    @staticmethod
    def _to_bgr(msg):
        dtype = np.uint8
        ch = 3
        if msg.encoding == 'rgb8':
            arr = np.frombuffer(msg.data, dtype=dtype)
            arr = arr.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if msg.encoding == 'bgr8':
            arr = np.frombuffer(msg.data, dtype=dtype)
            arr = arr.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            return arr.copy()
        if msg.encoding in ('rgba8', 'bgra8'):
            arr = np.frombuffer(msg.data, dtype=dtype)
            arr = arr.reshape(msg.height, msg.step)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
            code = cv2.COLOR_RGBA2BGR if msg.encoding == 'rgba8' else cv2.COLOR_BGRA2BGR
            return cv2.cvtColor(arr, code)
        raise ValueError(f'unsupported image encoding: {msg.encoding}')

    def image_cb(self, msg):
        try:
            bgr = self._to_bgr(msg)
        except Exception as exc:  # pragma: no cover - defensive
            self.get_logger().warn(f'image conversion failed: {exc}')
            return

        self.frame_count += 1
        h, w = bgr.shape[:2]

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        union_mask = np.zeros_like(mask)
        kept = 0
        for label in range(1, num_labels):
            area = int(stats[label, cv2.CC_STAT_AREA])
            if area >= self.min_component_area_px:
                union_mask[labels == label] = 255
                kept += 1

        visible = False
        offset = 0.0
        cx = 0.0
        width_px = 0
        area_px = 0
        debug = bgr.copy()
        # image centre reference
        cv2.line(debug, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
        cv2.putText(debug, 'image centre', (w // 2 + 8, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)

        if kept > 0:
            m = cv2.moments(union_mask, binaryImage=True)
            area_px = int(m['m00'])
            if area_px > 0:
                cx = float(m['m10'] / m['m00'])
                cy = float(m['m01'] / m['m00'])
                ys, xs = np.where(union_mask > 0)
                width_px = int(xs.max() - xs.min() + 1)
                height_px = int(ys.max() - ys.min() + 1)
                if area_px >= self.min_area_px and width_px >= self.min_width_px:
                    visible = True
                    offset = float((cx - w / 2.0) / (w / 2.0))
                # draw overlay
                contours, _ = cv2.findContours(union_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(debug, contours, -1, (0, 255, 0), 2)
                x0, y0 = int(xs.min()), int(ys.min())
                cv2.rectangle(debug, (x0, y0), (x0 + width_px, y0 + height_px), (0, 200, 255), 2)
                cv2.circle(debug, (int(cx), int(cy)), 7, (0, 0, 255), -1)
                cv2.putText(debug,
                            f'cx={cx:.1f} w={width_px} area={area_px}',
                            (15, h - 48), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 0), 2, cv2.LINE_AA)

        status = 'VISIBLE' if visible else 'NOT VISIBLE'
        color = (0, 255, 0) if visible else (0, 0, 255)
        cv2.putText(debug, f'{status}  offset={offset:+.3f}',
                    (15, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2, cv2.LINE_AA)

        self.offset_pub.publish(Float32(data=offset))
        self.visible_pub.publish(Bool(data=visible))
        info = {
            'stamp': float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
            'width': w,
            'height': h,
            'visible': visible,
            'offset': offset,
            'cx_px': cx,
            'width_px': width_px,
            'area_px': area_px,
            'components': kept,
            'frame': self.frame_count,
        }
        self.info_pub.publish(String(data=json.dumps(info)))
        self.debug_pub.publish(self._to_img(debug, msg.header))

        if (self.snapshot_prefix and not self.snapshot_saved
                and self.frame_count >= self.snapshot_after_frames):
            raw_path = self.snapshot_prefix + '_raw.png'
            dbg_path = self.snapshot_prefix + '_debug.png'
            cv2.imwrite(raw_path, bgr)
            cv2.imwrite(dbg_path, debug)
            self.snapshot_saved = True
            self.get_logger().info(f'Saved snapshot: {raw_path} and {dbg_path}')

    @staticmethod
    def _to_img(np_img, header):
        out = Image()
        out.header = header
        out.height, out.width = np_img.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = int(np_img.shape[1] * 3)
        out.data = np_img.tobytes()
        return out


def main(args=None):
    rclpy.init(args=args)
    node = PipeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
