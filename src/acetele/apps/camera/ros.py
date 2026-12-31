"""Read-only compressed RealSense subscriptions in the operator's preview thread."""

from __future__ import annotations

import time
from functools import partial

import cv2
import numpy as np

from .snapshot import CameraSnapshot


def decode_image(data: bytes, *, depth: bool) -> np.ndarray:
    """compressedDepth sends a transport header before its 16-bit PNG."""
    if depth:
        start = data.find(b"\x89PNG\r\n\x1a\n", 0, 32)
        if start < 0:
            raise ValueError("expected PNG compressedDepth data")
        data = data[start:]
    image = cv2.imdecode(
        np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_UNCHANGED if depth else cv2.IMREAD_COLOR
    )
    if image is None or (depth and (image.ndim != 2 or image.dtype != np.uint16)):
        raise ValueError("invalid camera image")
    return image


class RosOperatorSource:
    def __init__(self):
        self.images = {}
        self.arrivals = {}
        self.node = None
        self.context = None
        self.executor = None

    def open(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("acetele_preview", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        for camera in ("front", "wrist"):
            for key, topic in (
                ("color", "color/image_raw/compressed"),
                ("depth", "aligned_depth_to_color/image_raw/compressedDepth"),
            ):
                self.node.create_subscription(
                    CompressedImage,
                    f"/camera/{camera}/{topic}",
                    partial(self._receive, f"{camera}_{key}"),
                    qos_profile_sensor_data,
                )

    def _receive(self, key, message):
        try:
            self.images[key] = decode_image(bytes(message.data), depth=key.endswith("_depth"))
            self.arrivals[key] = time.monotonic()
        except (ValueError, cv2.error) as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=5)

    def snapshot(self) -> CameraSnapshot:
        for _ in range(8):
            self.executor.spin_once(timeout_sec=0)
        health = {
            k: "ONLINE" if time.monotonic() - t < 2 else "OFFLINE" for k, t in self.arrivals.items()
        }
        return CameraSnapshot(images=self.images, health=health)

    def close(self):
        if self.executor:
            self.executor.shutdown()
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
