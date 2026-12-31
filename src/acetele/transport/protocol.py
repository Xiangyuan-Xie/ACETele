"""One bounded MessagePack envelope for ROS 2 and ZeroMQ. No Python object extensions."""

from __future__ import annotations

import secrets
from dataclasses import asdict, dataclass
from typing import Any, Protocol

import msgpack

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
from acetele.session import NETWORK_NS, Intent

from .gate import PeerSequenceGate

VERSION = 2
MAX_BYTES = 65536


@dataclass(frozen=True)
class Packet:
    peer_id: bytes
    sequence: int
    body: Intent | Feedback


def _map(value: Any) -> dict:
    if type(value) is not dict:
        raise ValueError("expected a message map")
    return value


def _pose(data: dict) -> dict:
    if data.get("pose") is not None:
        data["pose"] = Pose(**_map(data["pose"]))
    return data


def _feedback(data: dict) -> Feedback:
    info = _map(data["info"])
    info["gripper_joints"] = tuple(VisualJoint(**_map(j)) for j in info["gripper_joints"])
    data["info"] = RobotInfo(**info)
    data["state"] = RobotState(**_pose(_map(data["state"])))
    if data.get("target") is not None:
        data["target"] = RobotCommand(**_pose(_map(data["target"])))
    return Feedback(**data)


def _intent(data: dict) -> Intent:
    if data.get("frame") is not None:
        frame = _pose(_map(data["frame"]))
        if frame.get("jog") is not None:
            frame["jog"] = Jog(**_map(frame["jog"]))
        data["frame"] = InputFrame(**frame)
    return Intent(**data)


def encode(packet: Packet) -> bytes:
    kind = "feedback" if isinstance(packet.body, Feedback) else "intent"
    result = msgpack.packb(
        [VERSION, kind, packet.peer_id, packet.sequence, asdict(packet.body)], use_bin_type=True
    )
    if len(result) > MAX_BYTES:
        raise ValueError("frame exceeds 64 KiB")
    return result


def decode(payload: bytes, *, leader: bool) -> Packet:
    if not 0 < len(payload) <= MAX_BYTES:
        raise ValueError("invalid frame size")
    try:
        envelope = msgpack.unpackb(
            payload,
            raw=False,
            strict_map_key=True,
            max_ext_len=0,
            max_map_len=128,
            max_array_len=512,
        )
        if type(envelope) is not list:
            raise ValueError("expected an envelope")
        version, kind, peer_id, seq, data = envelope
        if (
            type(version) is not int
            or version != VERSION
            or kind != ("feedback" if leader else "intent")
        ):
            raise ValueError("unexpected version or direction")
        if type(peer_id) is not bytes or len(peer_id) != 16 or type(seq) is not int or seq < 0:
            raise ValueError("invalid peer or sequence")
        body = _feedback(_map(data)) if leader else _intent(_map(data))
        return Packet(peer_id, seq, body)
    except (
        KeyError,
        TypeError,
        AttributeError,
        OverflowError,
        ValueError,
        msgpack.UnpackException,
    ) as exc:
        raise ValueError(f"invalid teleoperation frame: {exc}") from exc


class Peer(Protocol):
    """One pair of endpoints. ROS additionally supports local stop services."""

    stop_requested: bool

    def open(self) -> None: ...
    def receive(self, *, timeout_ms: int = 0) -> bytes | None: ...
    def send(self, payload: bytes, *, body: Intent | Feedback) -> bool: ...
    def close(self) -> None: ...


class Link:
    """Single-owner I/O. A rejected candidate cannot claim a peer or extend its lease."""

    def __init__(self, peer: Peer, *, leader: bool):
        self.peer = peer
        self.leader = leader
        self.session_id = secrets.token_bytes(16)
        self.sequence = 0
        self.gate = PeerSequenceGate(heartbeat_timeout_ns=NETWORK_NS)
        self.rejected = 0
        self.sequence_gaps = 0
        self.send_drops = 0
        self.last_rejection = ""

    def receive(self, now: int) -> Packet | None:
        payload = self.peer.receive(timeout_ms=0)
        if payload is None:
            return None
        try:
            packet = decode(payload, leader=self.leader)
            candidate = self.gate.preview(packet.peer_id, packet.sequence, now_ns=now)
            if not candidate.accepted:
                raise ValueError(candidate.reason)
            return packet
        except ValueError as error:
            self.reject(str(error))
            return None

    def reject(self, reason: str) -> None:
        self.rejected += 1
        self.last_rejection = reason

    def commit(self, packet: Packet, now: int) -> None:
        admission = self.gate.commit(packet.peer_id, packet.sequence, now_ns=now)
        self.sequence_gaps += admission.sequence_gap

    def send(self, body: Intent | Feedback) -> bool:
        self.sequence += 1
        payload = encode(Packet(self.session_id, self.sequence, body))
        sent = self.peer.send(payload, body=body)
        if not sent:
            self.send_drops += 1
        return sent
