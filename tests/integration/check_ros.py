"""Verify generated ROS types and Python linkage without creating a ROS node."""

from dataclasses import replace
from unittest.mock import Mock

from acetele_interfaces.msg import TeleopFrame
from acetele_interfaces.srv import D1Control
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState

from acetele.adapters.robots.d1t.controller import RosChannel
from acetele.sdk import Feedback, InputFrame, RobotInfo, RobotState
from acetele.session import Intent
from acetele.transport.protocol import MAX_BYTES, Packet, decode, encode
from acetele.transport.ros2.peer import RosPeer


def loopback(obj):
    return deserialize_message(serialize_message(obj), type(obj))


def check():
    robot = RobotInfo("Arm", ("j",), ((-1, 1),), (1,), (1,))
    intent = Intent("tracking", 32, InputFrame(names=("j",), positions=(0.25,)))
    feedback = Feedback(robot, RobotState((0.0,)), "hold", 2**60)
    for body in (intent, feedback):
        packet = Packet(b"a" * 16, 1, body)
        sample = loopback(TeleopFrame(payload=list(encode(packet))))
        assert decode(bytes(sample.payload), leader=isinstance(body, Feedback)) == packet
    assert len(loopback(TeleopFrame(payload=[0] * MAX_BYTES)).payload) == MAX_BYTES
    assert loopback(D1Control.Request(request="read")).request == "read"
    assert loopback(D1Control.Response(response="ack")).response == "ack"
    # Actual generated message classes with in-memory publishers only.
    peer = RosPeer("follower")
    assert peer.node is None
    peer.node = Mock()
    peer.node.get_clock().now().to_msg.return_value = JointState().header.stamp
    peer.frame, peer.joint_type = TeleopFrame, JointState
    peer.tx, peer.joints, peer.end_effector = Mock(), Mock(), Mock()
    mixed = replace(
        feedback,
        info=replace(robot, has_gripper=True, hand_names=("thumb", "index")),
        state=RobotState((0.25,), gripper=0.5, hand=(0.6, 0.3)),
    )
    peer.send(encode(Packet(b"b" * 16, 1, mixed)), body=mixed)
    arm = loopback(peer.joints.publish.call_args.args[0])
    aux = loopback(peer.end_effector.publish.call_args.args[0])
    assert arm.name == ["j"] and list(arm.position) == [0.25]
    assert aux.name == ["gripper", "thumb", "index"]
    assert list(aux.position) == [0.5, 0.6, 0.3]
    assert RosChannel("/acetele/d1t").node is None
    print("ROS 2 offline CDR roundtrips and 64 KiB boundary passed")


if __name__ == "__main__":
    check()
