"""The two control loops. Only the follower loop can advance a motion target."""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import replace
from threading import Event

from .motion.mapping import Motion
from .sdk import Feedback, RobotState
from .session import DEVICE_NS, FollowerSession, Intent, LeaderSession
from .transport.protocol import Link, Packet
from .transport.worker import DeviceWorker


def _tick(stop: Event, hz: float):
    """Skip missed periods without replaying a backlog of samples."""
    period = round(1e9 / hz)
    due = time.monotonic_ns()
    while not stop.wait(max(0, due - time.monotonic_ns()) * 1e-9):
        now = time.monotonic_ns()
        yield now
        due = due + period if now - due < period else now + period


def _stop_leader(device: DeviceWorker, link: Link, session: LeaderSession) -> None:
    """Send STOP before local shutdown and repeat briefly on lossy links."""
    intent = session.stop()
    try:
        link.send(intent)
    finally:
        device.stop()
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        packet = link.receive(time.monotonic_ns())
        if packet and isinstance(packet.body, Feedback) and packet.body.phase == "stopped":
            return
        link.send(intent)
        time.sleep(0.01)


def run_leader(
    device: DeviceWorker,
    link: Link,
    stop: Event,
    *,
    mode: str = "joint",
    hz: float = 100,
    monitor: Callable[[Feedback], None] | None = None,
) -> None:
    """Each new input follows the most recent measured feedback."""
    session = LeaderSession()
    ready = False
    try:
        for now in _tick(stop, hz):
            packet = link.receive(now)
            feedback = None
            if packet and isinstance(packet.body, Feedback):
                feedback = packet.body
                if (
                    feedback.mode
                    and feedback.mode != mode
                    and not getattr(device.info, "jog", False)
                ):
                    raise ValueError(
                        f"input mode {mode} does not match follower mode {feedback.mode}"
                    )
                if session.feedback and (
                    packet.peer_id != link.gate.session_id
                    or (session.phase == "tracking" and session.epoch != feedback.epoch)
                ):
                    device.hold()
                link.commit(packet, now)
                session.observe(feedback, now)
                if monitor:
                    monitor(feedback)
            if session.phase == "stopped" or link.peer.stop_requested:
                _stop_leader(device, link, session)
                return
            healthy = session.healthy(now)
            expired = session.deadline_ns is not None and now >= session.deadline_ns
            if (ready and not healthy) or expired:
                device.hold()
            ready = healthy
            frame = device.sample(feedback)
            intent = session.update(frame, time.monotonic_ns())
            if session.phase == "stopped":
                _stop_leader(device, link, session)
                return
            if intent is not None:
                link.send(intent)
    finally:
        if session.phase != "stopped":
            link.send(Intent("hold", session.epoch))


class Follower:
    """Apply one admitted intent and publish the result of each local control tick."""

    def __init__(self, robot: DeviceWorker, motion: Motion, mode: str):
        self.robot = robot
        self.motion = motion
        self.session = FollowerSession(motion.info, mode)

    def hold(self, reason: str) -> None:
        self.session.hold(reason)
        self.motion.reset()
        self.robot.hold()

    def stop(self) -> None:
        self.session.stop()
        self.motion.reset()
        self.robot.stop()

    def _apply(self, intent: Intent, state: RobotState, now: int) -> None:
        if intent.phase == "syncing":
            if self.session.phase == "tracking":
                self.hold("Synchronization requested")
            else:
                self.session.synchronize(now)
            return
        if intent.phase == "hold" and self.session.phase != "hold":
            self.hold("Released")
        frame = intent.frame
        if frame is None or (
            frame.action == "hold" and frame.gripper is None and frame.hand is None
        ):
            return
        goal = self.motion.map(frame, state, now)
        if goal.moves_arm:
            self.motion.goal = goal
        elif self.motion.goal is None:
            self.robot.write(goal)
            return
        else:
            self.motion.goal = replace(self.motion.goal, gripper=goal.gripper, hand=goal.hand)
        command = self.motion.step(state, now)
        if self.session.phase == "syncing":
            self.robot.enable()
        self.robot.write(command)
        self.session.accepted(frame, now)

    def _admit(self, link: Link, packet: Packet, state: RobotState, now: int) -> bool:
        """A new operator must acknowledge a new epoch even after the old lease ended."""
        intent = packet.body
        assert isinstance(intent, Intent)
        try:
            self.session.check(intent)
        except ValueError as error:
            link.reject(str(error))
            return False
        if link.gate.session_id not in (None, packet.peer_id):
            self.hold("Operator restarted")
        else:
            try:
                self._apply(intent, state, now)
            except (ValueError, ArithmeticError) as error:
                self.hold(str(error))
                link.reject(str(error))
                return True
        link.commit(packet, now)
        return True

    def _advance(self, link: Link, state: RobotState, now: int) -> None:
        packet = link.receive(now)
        if link.peer.stop_requested or (packet and packet.body.phase == "stopped"):
            self.stop()
            return
        expired = self.session.expire(now)
        if expired:
            if (
                expired == "Operator input expired"
                and self.session.phase == "tracking"
                and self.motion.brake(state, now)
            ):
                self.session.hold("Decelerating after input loss")
            else:
                self.hold(expired)
        if self.motion.brake_started is not None:
            if self.motion.braking_complete(state, now):
                self.hold("Operator input expired")
            else:
                self.robot.write(self.motion.step(state, now))
            return
        if packet and self._admit(link, packet, state, now):
            return
        if self.session.phase == "tracking":
            self.robot.write(self.motion.step(state, now))

    def step(self, link: Link, now: int | None = None) -> Feedback:
        state = self.robot.read()
        if now is None:
            now = time.monotonic_ns()
        state.check(self.motion.info)
        if state.fault or not 0 <= now - state.sampled_ns < DEVICE_NS:
            self.stop()
            self.session.reason = state.fault or "Stale state"
        else:
            state = self.motion.measured(state)
            self._advance(link, state, now)
        return Feedback(
            self.motion.info,
            state,
            self.session.phase,
            self.session.epoch,
            target=self.motion.goal,
            reason=self.session.reason,
            mode=self.session.mode,
        )


def run_follower(
    robot: DeviceWorker, link: Link, stop: Event, motion: Motion, *, mode: str, hz: float = 100
) -> None:
    """Require fresh measurements before enabling a startup hold, even without a peer."""
    follower = Follower(robot, motion, mode)
    state = robot.read()
    if stop.is_set():
        return
    state.check(motion.info)
    if state.fault or not 0 <= time.monotonic_ns() - state.sampled_ns < DEVICE_NS:
        raise RuntimeError("no trustworthy state for startup")
    motion.require_travel(state)
    robot.enable()
    try:
        follower.hold("Waiting for operator")
        for _ in _tick(stop, hz):
            feedback = follower.step(link)
            link.send(feedback)
            if feedback.phase == "stopped":
                return
    finally:
        if follower.session.phase != "stopped":
            follower.hold("Leader session ended")
