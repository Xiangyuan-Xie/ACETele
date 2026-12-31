"""ROS 2 endpoints for the same envelopes used by the direct link."""

from __future__ import annotations

from collections import deque

from acetele.sdk import Feedback
from acetele.session import Intent


class RosPeer:
    def __init__(self, role: str, namespace: str = "/acetele"):
        self.leader = role == "leader"
        self.namespace = namespace
        self.pending: deque[bytes] = deque(maxlen=1)
        self.events: deque[bytes] = deque(maxlen=1)
        self.stop_requested = False
        self.node = None
        self.context = None
        self.executor = None

    def open(self):
        import rclpy
        from acetele_interfaces.msg import TeleopFrame
        from rclpy.context import Context
        from rclpy.duration import Duration
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_srvs.srv import Trigger

        self.frame = TeleopFrame
        self.joint_type = JointState
        self.context = Context()
        rclpy.init(context=self.context)
        role = "leader" if self.leader else "follower"
        self.node = rclpy.create_node(
            f"acetele_{role}", namespace=self.namespace, context=self.context
        )
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            lifespan=Duration(nanoseconds=100_000_000),
        )
        lifecycle = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            lifespan=Duration(nanoseconds=500_000_000),
        )
        tx, rx = ("command", "state") if self.leader else ("state", "command")
        self.tx = self.node.create_publisher(TeleopFrame, tx, qos)
        self.node.create_subscription(
            TeleopFrame, rx, lambda msg: self.pending.append(bytes(msg.payload)), qos
        )
        if self.leader:
            self.event_pub = self.node.create_publisher(TeleopFrame, "lifecycle", lifecycle)
        else:
            self.node.create_subscription(
                TeleopFrame,
                "lifecycle",
                lambda msg: self.events.append(bytes(msg.payload)),
                lifecycle,
            )
            self.joints = self.node.create_publisher(JointState, "arm/state", qos)
            self.end_effector = self.node.create_publisher(JointState, "end_effector/state", qos)
        self.node.create_service(Trigger, f"{role}/stop", self._stop)

    def _stop(self, request, response):
        self.stop_requested = True
        response.success = True
        response.message = "Stop requested"
        return response

    def receive(self, *, timeout_ms=0):
        for _ in range(3):
            self.executor.spin_once(timeout_sec=timeout_ms / 1000)
        if self.events:
            return self.events.popleft()
        return self.pending.pop() if self.pending else None

    def send(self, payload: bytes, *, body: Feedback | Intent) -> bool:
        event = isinstance(body, Intent) and body.phase != "tracking"
        publisher = self.event_pub if event else self.tx
        publisher.publish(self.frame(payload=list(payload)))
        if isinstance(body, Feedback):
            stamp = self.node.get_clock().now().to_msg()
            state = body.state
            msg = self.joint_type()
            msg.header.stamp = stamp
            msg.name = list(body.info.joint_names)
            msg.position = list(state.positions)
            msg.velocity = list(state.velocities or ())
            msg.effort = list(state.efforts or ())
            self.joints.publish(msg)
            if state.gripper is not None or state.hand is not None:
                aux = self.joint_type()
                aux.header.stamp = stamp
                names = ["gripper"] if state.gripper is not None else []
                values = [state.gripper] if state.gripper is not None else []
                if state.hand is not None:
                    names.extend(body.info.hand_names)
                    values.extend(state.hand)
                aux.name, aux.position = names, values
                self.end_effector.publish(aux)
        return True

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None and self.context.ok():
            self.context.shutdown()
