#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 dual_combine=1 的上下拼接图裁出左目。

Stereonet 报 top is not left 时，上半幅可能是右目：用 crop_side:=bottom。
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

_SUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)
_PUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)


class LeftCropNode(Node):
    def __init__(self) -> None:
        super().__init__('left_crop')
        self.declare_parameter('input_topic', '/image_combine_raw')
        self.declare_parameter('output_topic', '/follow/left_image')
        # top | bottom — Stereonet 说 top is not left 时改 bottom
        self.declare_parameter('crop_side', 'top')
        self.declare_parameter('max_fps', 10.0)
        inn = self.get_parameter('input_topic').value
        out = self.get_parameter('output_topic').value
        self.crop_side = str(self.get_parameter('crop_side').value).lower()
        self.min_dt = 1.0 / max(float(self.get_parameter('max_fps').value), 1.0)
        self._last_t = 0.0
        self.pub = self.create_publisher(Image, out, _PUB_QOS)
        self.create_subscription(Image, inn, self.on_image, _SUB_QOS)
        self.get_logger().info(
            f'left_crop: {inn} -> {out} side={self.crop_side} max_fps={1.0/self.min_dt:.1f}')

    def on_image(self, msg: Image) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_t < self.min_dt:
            return
        if msg.height < 2 or msg.width < 1:
            return
        half_h = msg.height // 2
        enc = msg.encoding.lower()
        out = Image()
        out.header = msg.header
        out.width = msg.width
        out.height = half_h
        out.is_bigendian = msg.is_bigendian
        out.encoding = msg.encoding

        if enc in ('nv12',):
            y_full = msg.width * msg.height
            y_half = msg.width * half_h
            uv_half = msg.width * half_h // 2
            data = msg.data
            if self.crop_side == 'bottom':
                y = bytes(data[y_half:y_full])
                uv = bytes(data[y_full + uv_half:y_full + 2 * uv_half])
            else:
                y = bytes(data[0:y_half])
                uv = bytes(data[y_full:y_full + uv_half])
            out.step = msg.width
            out.data = y + uv
        elif enc in ('bgr8', 'rgb8', 'mono8'):
            bpp = 1 if enc == 'mono8' else 3
            row = msg.width * bpp
            out.step = row
            if self.crop_side == 'bottom':
                out.data = bytes(msg.data[row * half_h:row * msg.height])
            else:
                out.data = bytes(msg.data[0:row * half_h])
        else:
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        self._last_t = now
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LeftCropNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
