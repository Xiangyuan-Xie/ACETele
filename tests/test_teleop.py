"""The same protocol and session decisions are used by both public transports."""

import math
from dataclasses import replace
from threading import Event
from unittest.mock import Mock

import pytest

from acetele.motion.mapping import Motion
from acetele.sdk import Feedback, InputFrame, Jog, RobotInfo, RobotState
from acetele.session import DEVICE_NS, JOG_NS, NETWORK_NS, Intent, LeaderSession
from acetele.teleop import Follower, run_follower
from acetele.transport.protocol import Link, Packet, encode

INFO = RobotInfo(
    "fixture", ("j1", "j2"), ((-1.0, 1.0), (-2.0, 2.0)), (1.0, 2.0), (2.0, 4.0), has_gripper=True
)
Q = InputFrame(names=INFO.joint_names, positions=(0.45, 0.2))
JOG = InputFrame(jog=Jog("joint", "j1", 1))
NOW = 1_000_000_000


def sample(phase="hold", epoch=5):
    return Feedback(INFO, RobotState((0.0, 0.0)), phase, epoch)


def test_leader_cannot_replay_arm_commands_on_observation_or_feedback_expiry():
    leader = LeaderSession()
    assert leader.update(Q, NOW).phase == "hold"
    leader.observe(sample(), NOW)
    assert leader.update(Q, NOW).phase == "syncing"
    leader.observe(sample("syncing"), NOW + 1)
    assert leader.update(None, NOW + 1) is None
    assert leader.update(Q, NOW + 2) == Intent("tracking", 5, Q)
    leader.observe(sample("tracking"), NOW + 4)
    assert leader.update(None, NOW + 5) is None
    assert leader.update(InputFrame(gripper=0.4), NOW + 6).phase == "tracking"
    assert leader.update(InputFrame(gripper=0.2), NOW + NETWORK_NS + 2).phase == "hold"
    assert leader.update(Q, NOW + NETWORK_NS + 4).phase == "hold"
    leader.observe(sample(epoch=8), NOW + NETWORK_NS + 5)
    assert leader.update(Q, NOW + NETWORK_NS + 5) == Intent("syncing", 8)


def test_single_keypress_is_consumed_once_after_ack_or_invalidated_on_release():
    for action in ("ack", "release", "timeout", "replacement"):
        leader = LeaderSession()
        leader.observe(sample(), NOW)
        assert leader.update(JOG, NOW).phase == "syncing"
        if action == "release":
            leader.update(InputFrame(action="hold"), NOW + 10)
        leader.observe(sample("syncing", epoch=6 if action == "replacement" else 5), NOW + 11)
        result = leader.update(None, NOW + (JOG_NS if action == "timeout" else 12))
        if action == "ack":
            assert result == Intent("tracking", 5, JOG)
            assert leader.update(None, NOW + 14) is None
            assert leader.update(None, NOW + JOG_NS).phase == "hold"
        else:
            assert result.phase == "hold" and result.frame is None


def test_stop_is_immediate_and_latched_on_both_sides():
    leader = LeaderSession()
    assert leader.update(InputFrame(action="stop"), NOW).phase == "stopped"
    leader.observe(sample("tracking"), NOW + 1)
    assert leader.update(Q, NOW + 2).phase == "stopped"
    rig = Rig()
    rig.start()
    result = rig.step("stopped", dt=DEVICE_NS, epoch=0)
    assert result.phase == "stopped"
    assert rig.events[-1] == "stop"
    assert "hold" not in rig.events
    with pytest.raises(ValueError, match="stopped"):
        rig.follower.session.check(Intent("syncing", result.epoch))


class Rig:
    """An instrumented robot and a latest-value peer driven by an explicit local clock."""

    stop_requested = False

    def __init__(self, info=INFO):
        self.events = []
        self.link = Link(self, leader=False)
        self.follower = Follower(self, Motion(info), "joint")
        self.time = NOW
        self.sequence = 0
        self.peer_id = b"a" * 16
        self.pending = None
        self.state = RobotState((0.0, 0.0), velocities=(0.0, 0.0), gripper=0.2)
        self.lag = 0

    @property
    def epoch(self):
        return self.follower.session.epoch

    def receive(self, *, timeout_ms):
        data, self.pending = self.pending, None
        return data

    def read(self):
        return replace(self.state, sampled_ns=self.time - self.lag)

    def write(self, command):
        self.events.append(command)

    def hold(self):
        self.events.append("hold")

    def enable(self):
        self.events.append("enable")

    def stop(self):
        self.events.append("stop")

    def step(self, phase=None, frame=None, *, dt=10_000_000, epoch=None, seq=None):
        self.time += dt
        if phase:
            self.sequence += 1
            packet = Packet(
                self.peer_id,
                seq if seq is not None else self.sequence,
                Intent(phase, self.epoch if epoch is None else epoch, frame),
            )
            self.pending = encode(packet)
        return self.follower.step(self.link, self.time)

    def start(self, frame=Q):
        assert self.step("syncing").phase == "syncing"
        assert self.step("tracking", frame).phase == "tracking"
        assert self.events[0] == "enable"


def test_joint_tracking_is_locally_rate_limited_and_packet_gaps_do_not_reenable():
    rig = Rig()
    rig.start()
    assert rig.events[-1].positions == pytest.approx((0.0001, 0.0002))
    for _ in range(48):
        assert rig.step().phase == "tracking"
    assert rig.events.count("enable") == 1
    assert rig.step().phase == "tracking"
    before = rig.epoch
    assert rig.step().phase == "hold"
    assert rig.epoch != before and rig.events[-1] == "hold"
    rig.step("tracking", Q, epoch=before)
    assert rig.link.rejected == 1
    rig.step("tracking", Q)
    assert rig.link.rejected == 2
    assert rig.events[-1] == "hold"


def test_rejected_packets_and_end_effectors_cannot_extend_arm_lease():
    rig = Rig()
    rig.start()
    expiry = rig.follower.session.deadline_ns
    rig.step("tracking", Q, seq=1)
    rig.step("tracking", InputFrame(names=("x", "y"), positions=(0.1, 0.1)))
    assert rig.link.rejected == 2
    while rig.time < expiry:
        rig.step("tracking", InputFrame(gripper=0.3))
    assert rig.events[-1] == "hold"
    assert rig.step("hold", InputFrame(gripper=0.75, action="hold")).phase == "hold"
    assert rig.events[-1].gripper == 0.75 and not rig.events[-1].moves_arm
    assert rig.follower.session.deadline_ns is None


def test_new_peer_expires_old_epoch_once_and_requires_resync():
    rig = Rig()
    rig.step("hold")
    rig.peer_id = b"b" * 16
    rig.step("syncing")
    assert rig.link.rejected == 1
    for _ in range(50):
        rig.step()
    before = rig.epoch
    result = rig.step("syncing")
    assert result.phase == "hold" and result.epoch == before + 1
    assert rig.link.gate.session_id == rig.peer_id
    assert rig.step("syncing").phase == "syncing"
    assert rig.step("tracking", Q).phase == "tracking"
    rig.peer_id = b"a" * 16
    rig.step("tracking", Q)
    assert rig.link.last_rejection == "retired session"


def test_jog_session_expires_immediately_without_coasting_or_stale_restart():
    rig = Rig()
    rig.start(JOG)
    rig.state = replace(rig.state, velocities=(0.4, 0.2))
    epoch = rig.epoch
    for _ in range(14):
        rig.step()
    assert rig.step("tracking", JOG).phase == "hold"
    assert rig.epoch != epoch
    assert rig.events[-1] == "hold" and rig.follower.motion.goal is None


def test_network_loss_brakes_only_from_measured_velocity_and_obeys_stop():
    rig = Rig()
    rig.start()
    rig.state = replace(rig.state, positions=(0.2, 0.1), velocities=(-0.4, 0.2))
    for _ in range(50):
        status = rig.step()
    assert status.phase == "hold"
    assert status.target.positions == pytest.approx((0.16, 0.105))
    assert rig.events[-1].positions[0] < 0.2
    assert rig.step("syncing").phase == "hold"
    assert rig.step("stopped").phase == "stopped"
    assert rig.events[-1] == "stop"


def test_soft_stop_settles_without_replaying_the_old_goal():
    rig = Rig()
    rig.start()
    rig.state = replace(rig.state, velocities=(0.1, 0.1))
    for _ in range(50):
        rig.step()
    rig.state = replace(rig.state, velocities=(0.0, 0.0))
    for _ in range(11):
        rig.step()
    assert rig.events[-1] == "hold"
    assert rig.follower.motion.goal is None
    assert rig.step("syncing").phase == "syncing"


@pytest.mark.parametrize("lag", [-1, DEVICE_NS])
def test_untrustworthy_measurements_preempt_arm_motion(lag):
    rig = Rig()
    rig.start()
    rig.lag = lag
    assert rig.step("tracking", Q).phase == "stopped"
    assert rig.events[-1] == "stop"


def test_local_stall_discards_simultaneous_tracking_packet():
    rig = Rig()
    rig.start()
    assert rig.step("tracking", Q, dt=DEVICE_NS).phase == "hold"
    assert rig.events[-1] == "hold"


def test_invalid_arm_target_never_reaches_enable_or_write():
    rig = Rig()
    rig.step("syncing")
    bad = replace(Q, positions=(math.pi, 0.0))
    assert rig.step("tracking", bad).phase == "hold"
    assert rig.events == ["hold"]
    assert rig.link.rejected == 1


def test_out_of_range_measured_arm_cannot_be_enabled():
    rig = Rig()
    rig.state = replace(rig.state, positions=(1.01, 0.0))
    rig.step("syncing")
    assert rig.step("tracking", Q).phase == "hold"
    assert rig.events == ["hold"]
    assert "measured arm outside" in rig.link.last_rejection


def test_cancellation_during_startup_measurement_prevents_enable():
    stop = Event()
    robot = Mock()

    def cancel_while_reading():
        stop.set()
        return RobotState((0, 0))

    robot.read.side_effect = cancel_while_reading
    run_follower(robot, Mock(), stop, Motion(INFO), mode="joint", hz=100)
    robot.enable.assert_not_called()
    robot.write.assert_not_called()


def test_hand_jog_changes_only_one_finger_without_extending_arm_control():
    rig = Rig(replace(INFO, hand_names=("thumb", "index", "middle")))
    rig.state = replace(rig.state, hand=(0.1, 0.5, 0.3))
    frame = InputFrame(jog=Jog("hand", "index", -1))
    assert not frame.moves_arm
    assert rig.step("hold", frame).phase == "hold"
    assert rig.events[-1].hand == pytest.approx((0.1, 0.495, 0.3))
    assert rig.events[-1].positions is None and rig.events[-1].gripper is None
    assert "enable" not in rig.events
    rig.events.clear()
    rig.start()
    deadline = rig.follower.session.deadline_ns
    rig.step("tracking", frame)
    assert rig.follower.session.deadline_ns == deadline
    rig.step("tracking", InputFrame(jog=Jog("hand", "missing", 1)))
    assert "unsupported jog axis" in rig.link.last_rejection
    rig.state = replace(rig.state, hand=None)
    assert rig.step("tracking", frame).phase == "hold"
    assert "hand feedback unavailable" in rig.link.last_rejection
