"""Optional ROS publisher. Never imported by the standalone deployment."""

from __future__ import annotations

import time

from .codec import ArmJointStateEncoder


class RosPx4:
    def __init__(self, spec, *, startup_timeout_s: float = 3.0):
        self.encoder = ArmJointStateEncoder(spec)
        self.timeout = startup_timeout_s
        self.node = None
        self.context = None

    def start(self):
        import rclpy
        from px4_msgs.msg import ArmJointState
        from rclpy.context import Context
        from rclpy.qos import qos_profile_sensor_data

        if ArmJointState.MAX_JOINTS != 14:
            raise ValueError("expected PX4 ArmJointState with 14 joints")
        self.message = ArmJointState
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("acetele_px4", context=self.context)
        self.publisher = self.node.create_publisher(
            ArmJointState, "/fmu/in/arm_joint_state", qos_profile_sensor_data
        )
        expiry = time.monotonic() + self.timeout
        while not self.publisher.get_subscription_count():
            if time.monotonic() >= expiry:
                raise TimeoutError("no PX4 arm state reader, leaving hardware disconnected")
            time.sleep(0.02)

    def publish(self, state, *, sequence):
        if not self.publisher.get_subscription_count():
            return False
        data = self.encoder.encode(
            state,
            sequence=sequence,
            monotonic_now_ns=time.monotonic_ns(),
            wall_now_ns=self.node.get_clock().now().nanoseconds,
        )
        ts, sample, seq, n, valid, *vectors = self.encoder.schema.payload_struct.unpack(data)
        self.publisher.publish(
            self.message(
                timestamp=ts,
                timestamp_sample=sample,
                sequence=seq,
                joint_count=n,
                arm_velocity_valid=valid,
                arm_position=vectors[:14],
                arm_velocity=vectors[14:],
            )
        )
        return True

    def close(self):
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
