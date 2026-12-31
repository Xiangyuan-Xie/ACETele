"""Protocol v2 has one validated envelope independent of the network layer."""

from dataclasses import asdict

import msgpack
import pytest

from acetele.sdk import (
    Feedback,
    InputFrame,
    Jog,
    Pose,
    RobotCommand,
    RobotInfo,
    RobotState,
    VisualJoint,
)
from acetele.session import Intent
from acetele.transport.protocol import MAX_BYTES, VERSION, Packet, decode, encode

PEER = b"1" * 16
INFO = RobotInfo(
    "sample",
    ("a",),
    ((-2, 2),),
    (4,),
    (12,),
    ("joint", "ee_pose"),
    has_gripper=True,
    gripper_joints=(VisualJoint("finger", 0, 0.03),),
    native_pose=True,
)
POSE = Pose((0.1, 0.2, 0.3), (0.0, 0.0, 0.0, 1.0))
SAMPLE = Feedback(
    INFO,
    RobotState((0.1,), (0.2,), (0.3,), POSE, 0.1),
    "tracking",
    2**61,
    RobotCommand(pose=POSE, gripper=0.7),
    mode="ee_pose",
)


@pytest.mark.parametrize(
    "body",
    [
        SAMPLE,
        Intent("tracking", 33, InputFrame(pose=POSE)),
        Intent("tracking", 3, InputFrame(names=("a",), positions=(0.3,), gripper=0.6)),
        Intent("hold", 11, InputFrame(action="hold", gripper=0.3)),
        Intent("syncing", 13),
        Intent("stopped", 0),
        Intent("tracking", 13, InputFrame(jog=Jog("ee_pose", "pitch", -0.2))),
    ],
)
def test_roundtrip(body):
    packet = Packet(PEER, 2, body)
    data = encode(packet)
    assert len(data) <= MAX_BYTES
    leader = isinstance(body, Feedback)
    assert decode(data, leader=leader) == packet
    with pytest.raises(ValueError):
        decode(data, leader=not leader)


@pytest.mark.parametrize(
    "body",
    [
        b"",
        b"x" * (MAX_BYTES + 1),
        b"\xc1",
        b"\xc1" * 10,
        b"\x91\x80",
        msgpack.packb([VERSION, "feedback", b"2", 5, {}]),
        msgpack.packb([1, "feedback", PEER, 1, asdict(SAMPLE)]),
        msgpack.packb([VERSION, "feedback", PEER, -1, asdict(SAMPLE)]),
        msgpack.packb([VERSION, "feedback", PEER, True, asdict(SAMPLE)]),
        msgpack.packb([VERSION, "feedback", PEER, 1, {"state": {}}]),
        msgpack.packb(
            [
                VERSION,
                "feedback",
                PEER,
                1,
                {**asdict(SAMPLE), "state": {"positions": [float("nan")]}},
            ]
        ),
        msgpack.packb(
            [VERSION, "feedback", PEER, 1, {**asdict(SAMPLE), "state": {"positions": [1, 2]}}]
        ),
        msgpack.packb(
            [VERSION, "feedback", PEER, 1, {**asdict(SAMPLE), "target": {"positions": [3]}}]
        ),
        msgpack.packb([VERSION, "feedback", PEER, 1, {**asdict(SAMPLE), "epoch": False}]),
        msgpack.packb([VERSION, "feedback", PEER, 1, {"info": msgpack.ExtType(1, b"unknown")}]),
    ],
)
def test_malformed_data_becomes_one_rejected_frame(body):
    with pytest.raises(ValueError):
        decode(body, leader=True)


def test_stop_cannot_smuggle_motion_or_actuators():
    with pytest.raises(ValueError):
        Intent("stopped", 0, InputFrame(gripper=0.3))
    with pytest.raises(ValueError):
        InputFrame(action="stop", gripper=0.3)
    with pytest.raises(ValueError):
        InputFrame(action="hold", jog=Jog("joint", "a", 1))
    with pytest.raises(ValueError):
        InputFrame(jog=Jog("ee_pose", "roll", 0.5), gripper=0.5)
    with pytest.raises(ValueError):
        InputFrame(names=("a", "a"), positions=(0, 0.1))
    with pytest.raises(ValueError):
        Pose((0, 0, 0), (0, 0, 0, 0))
