from __future__ import annotations

import socket
import time

import pytest
import zmq

from acetele.transport.gate import PeerSequenceGate
from acetele.transport.zmq.options import CurveCredentials, PeerRole, ZmqTeleopOptions
from acetele.transport.zmq.peer import ZmqPeer
from acetele.transport.zmq.security import generate_curve_certificates


def _ports() -> tuple[int, int]:
    with socket.socket() as command, socket.socket() as state:
        command.bind(("127.0.0.1", 0))
        state.bind(("127.0.0.1", 0))
        return command.getsockname()[1], state.getsockname()[1]


def _options(role: PeerRole, command_port: int, state_port: int, *, curve=None):
    return ZmqTeleopOptions(
        role,
        "127.0.0.1",
        "127.0.0.1",
        command_port,
        state_port,
        curve=curve,
    )


def _exchange(leader: ZmqPeer, follower: ZmqPeer, token: bytes) -> None:
    # The peer that starts first can enter libzmq's reconnect backoff.
    # Exercise both directions independently until a new pair is observed.
    command, state = b"command" + token, b"state" + token
    deadline = time.monotonic() + 2.0
    received_command = received_state = False
    while time.monotonic() < deadline:
        leader.send(command)
        follower.send(state)
        received_command |= follower.receive(timeout_ms=10) == command
        received_state |= leader.receive(timeout_ms=10) == state
        if received_command and received_state:
            return
    pytest.fail(f"subscription timeout: command={received_command}, state={received_state}")


@pytest.mark.parametrize("leader_first", [True, False])
def test_direct_peers_exchange_after_late_bind_and_restart(leader_first):
    command_port, state_port = _ports()
    leader = ZmqPeer(_options(PeerRole.LEADER, command_port, state_port))
    follower = ZmqPeer(_options(PeerRole.FOLLOWER, command_port, state_port))
    first, second = (leader, follower) if leader_first else (follower, leader)
    first.open()
    second.open()
    try:
        _exchange(leader, follower, b"initial")
        second.close()
        second.open()
        _exchange(leader, follower, b"restart")
    finally:
        leader.close()
        follower.close()


def test_sequence_gate_rejects_replay_and_requires_expiry_for_new_session():
    gate = PeerSequenceGate(heartbeat_timeout_ns=100)
    first = b"a" * 16
    second = b"b" * 16

    assert gate.admit(first, 1, now_ns=0).new_session
    assert gate.admit(first, 3, now_ns=10).sequence_gap == 1
    assert not gate.admit(first, 3, now_ns=20).accepted
    assert not gate.admit(second, 0, now_ns=100).accepted
    assert gate.admit(second, 1, now_ns=111).new_session
    assert not gate.admit(first, 4, now_ns=500).accepted


def test_curve_peers_exchange_only_with_the_configured_certificates(tmp_path):
    leader_public, leader_secret = generate_curve_certificates(tmp_path, "leader")
    follower_public, follower_secret = generate_curve_certificates(tmp_path, "follower")
    command_port, state_port = _ports()
    leader_curve = CurveCredentials(leader_secret, follower_public)
    follower_curve = CurveCredentials(follower_secret, leader_public)
    leader = ZmqPeer(_options(PeerRole.LEADER, command_port, state_port, curve=leader_curve))
    follower = ZmqPeer(_options(PeerRole.FOLLOWER, command_port, state_port, curve=follower_curve))
    leader.open()
    follower.open()
    try:
        _exchange(leader, follower, b"authenticated")
    finally:
        leader.close()
        follower.close()


def test_curve_server_rejects_a_peer_with_an_unknown_key(tmp_path):
    leader_public, leader_secret = generate_curve_certificates(tmp_path, "leader")
    follower_public, _ = generate_curve_certificates(tmp_path, "follower")
    _, intruder_secret = generate_curve_certificates(tmp_path, "intruder")
    command_port, state_port = _ports()
    leader = ZmqPeer(
        _options(
            PeerRole.LEADER,
            command_port,
            state_port,
            curve=CurveCredentials(leader_secret, follower_public),
        )
    )
    intruder = ZmqPeer(
        _options(
            PeerRole.FOLLOWER,
            command_port,
            state_port,
            curve=CurveCredentials(intruder_secret, leader_public),
        )
    )
    leader.open()
    intruder.open()
    try:
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            leader.send(b"must-not-arrive")
            assert intruder.receive(timeout_ms=10) is None
    finally:
        leader.close()
        intruder.close()


def test_close_attempts_every_resource_after_an_earlier_failure():
    calls = []

    class Socket:
        def __init__(self, name, *, fails=False):
            self.name = name
            self.fails = fails

        def setsockopt(self, *args):
            pass

        def bind(self, endpoint):
            pass

        def connect(self, endpoint):
            pass

        def close(self, *, linger):
            calls.append((self.name, linger))
            if self.fails:
                raise RuntimeError(f"{self.name} failed")

    class Context:
        def socket(self, kind):
            return Socket("publisher", fails=True) if kind == zmq.PUB else Socket("subscriber")

        def term(self):
            calls.append(("context", None))

    peer = ZmqPeer(_options(PeerRole.LEADER, *_ports()), context_factory=Context)
    peer.open()

    with pytest.raises(RuntimeError, match="publisher failed"):
        peer.close()

    assert calls == [
        ("publisher", 0),
        ("subscriber", 0),
        ("context", None),
    ]
