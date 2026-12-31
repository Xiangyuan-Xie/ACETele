"""Local D1 controller protocol. Both transports share ownership, deadlines and acks."""

from __future__ import annotations

import json
import re
import time
from secrets import token_hex
from typing import Any

from acetele.sdk import RobotInfo

_TIMEOUT_MS = 65


class IpcChannel:
    def __init__(self, endpoint: str):
        if not endpoint.startswith("ipc:///") or "*" in endpoint:
            raise ValueError("D1 IPC requires an absolute local ipc:/// endpoint")
        self.endpoint = endpoint
        self.socket: Any = None

    def connect(self) -> None:
        import zmq

        self.socket = zmq.Context.instance().socket(zmq.REQ)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.setsockopt(zmq.IMMEDIATE, 1)
        self.socket.setsockopt(zmq.MAXMSGSIZE, 4096)
        self.socket.setsockopt(zmq.SNDTIMEO, _TIMEOUT_MS)
        self.socket.setsockopt(zmq.RCVTIMEO, _TIMEOUT_MS)
        self.socket.connect(self.endpoint)
        if not self.socket.poll(2000, zmq.POLLOUT):
            raise TimeoutError(f"controller unavailable at {self.endpoint}")

    def exchange(self, request: dict) -> dict:
        self.socket.send_json(request, allow_nan=False)
        return self.socket.recv_json()

    def close(self) -> None:
        if self.socket is not None:
            self.socket.close()


class RosChannel:
    def __init__(self, namespace: str):
        if not re.fullmatch(r"(/[a-zA-Z_][a-zA-Z_0-9]*)+", namespace):
            raise ValueError("invalid D1 controller namespace")
        self.namespace = namespace
        self.context: Any = None
        self.node: Any = None
        self.executor: Any = None
        self.latest: dict | None = None

    def connect(self) -> None:
        import rclpy
        from acetele_interfaces.srv import D1Control
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("client", namespace=self.namespace, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.service = D1Control
        self.message = String
        self.client = self.node.create_client(D1Control, "control")
        self.command = self.node.create_publisher(String, "command", 1)
        self.state = self.node.create_subscription(String, "state", self._receive, 1)
        due = time.monotonic() + 3
        if not self.client.wait_for_service(timeout_sec=3):
            raise TimeoutError("D1 ROS controller unavailable")
        while not (self.command.get_subscription_count() and self.state.get_publisher_count()):
            if time.monotonic() >= due:
                raise TimeoutError("D1 ROS command/state topics unavailable")
            self.executor.spin_once(timeout_sec=0.01)

    def _receive(self, message: Any) -> None:
        if len(message.data) <= 4096:
            self.latest = json.loads(message.data)

    def exchange(self, request: dict) -> dict:
        payload = json.dumps(request, allow_nan=False)
        if request["op"] != "write":
            future = self.client.call_async(self.service.Request(request=payload))
            self.executor.spin_until_future_complete(future, timeout_sec=_TIMEOUT_MS / 1000)
            if not future.done():
                future.cancel()
                raise TimeoutError("D1 controller service timeout")
            return json.loads(future.result().response)
        self.latest = None
        self.command.publish(self.message(data=payload))
        while True:
            remaining = (request["deadline_ns"] - time.monotonic_ns()) * 1e-9
            if remaining <= 0:
                raise TimeoutError("D1 command acknowledgement timeout")
            self.executor.spin_once(timeout_sec=remaining)
            reply = self.latest
            if (
                reply
                and reply.get("client") == request["client"]
                and reply.get("seq") == request["seq"]
            ):
                return reply

    def close(self) -> None:
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None and self.context.ok():
            self.context.shutdown()


class Controller:
    def __init__(self, transport: str, **options: Any):
        if transport == "ipc":
            self.channel: IpcChannel | RosChannel = IpcChannel(**options)
        elif transport == "ros2":
            self.channel = RosChannel(**options)
        else:
            raise ValueError("D1 controller transport must be ipc or ros2")
        self.client = token_hex(16)
        self.seq = 0
        self.generation = 0
        self.opened = False

    def connect(self, model: str, info: RobotInfo) -> None:
        self.channel.connect()
        self.call("open", model=model, joints=info.joint_names, limits=info.limits)
        self.opened = True

    def call(self, op: str, **fields: Any) -> dict:
        self.seq += 1
        deadline = time.monotonic_ns() + _TIMEOUT_MS * 1_000_000
        request = dict(
            version=1,
            op=op,
            client=self.client,
            seq=self.seq,
            generation=self.generation,
            deadline_ns=deadline,
            **fields,
        )
        reply = self.channel.exchange(request)
        if (
            reply.get("version") != 1
            or reply.get("client") != self.client
            or reply.get("seq") != self.seq
            or time.monotonic_ns() >= deadline
        ):
            raise RuntimeError("D1 controller returned a stale or mismatched reply")
        if reply.get("ok") is not True:
            raise RuntimeError(reply.get("error", "D1 controller rejected command"))
        self.generation = reply["generation"]
        return reply

    def close(self, *, preserve_hold: bool = False) -> None:
        try:
            if self.opened:
                self.call("detach" if preserve_hold else "close")
        finally:
            self.opened = False
            self.channel.close()
