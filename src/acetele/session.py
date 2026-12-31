"""Pure session decisions. A single caller advances each side in monotonic time."""

from __future__ import annotations

from dataclasses import dataclass
from secrets import randbits

from .sdk import Feedback, InputFrame, RobotInfo

NETWORK_NS = 500_000_000
JOG_NS = 150_000_000
DEVICE_NS = 100_000_000


@dataclass(frozen=True)
class Intent:
    phase: str
    epoch: int
    frame: InputFrame | None = None

    def __post_init__(self) -> None:
        if type(self.epoch) is not int or self.epoch < 0:
            raise ValueError("invalid control epoch")
        if self.phase not in ("hold", "syncing", "tracking", "stopped"):
            raise ValueError("unknown intent")
        if self.phase == "tracking":
            if self.frame is None or self.frame.action != "track":
                raise ValueError("tracking requires a fresh active input")
        elif self.frame is not None and (
            self.phase != "hold" or self.frame.moves_arm or self.frame.action == "stop"
        ):
            raise ValueError("unexpected motion in lifecycle intent")


class LeaderSession:
    """Emit a target only for a fresh sample and matching follower acknowledgement."""

    def __init__(self) -> None:
        self.feedback: Feedback | None = None
        self.phase = "idle"
        self.last_feedback_ns: int | None = None
        self.deadline_ns: int | None = None
        self.epoch = 0
        self.pending_jog: InputFrame | None = None

    def _hold(self) -> None:
        self.phase = "hold"
        self.deadline_ns = None
        self.pending_jog = None

    def observe(self, sample: Feedback, now: int) -> None:
        self.feedback = sample
        self.last_feedback_ns = now
        if self.phase == "stopped" or sample.phase == "stopped" or sample.state.fault:
            self.phase = "stopped"
        elif self.epoch != sample.epoch or sample.phase == "idle":
            self._hold()
        self.epoch = sample.epoch

    def healthy(self, now: int) -> bool:
        return (
            self.last_feedback_ns is not None
            and now - self.last_feedback_ns < NETWORK_NS
            and self.phase != "stopped"
        )

    def stop(self) -> Intent:
        self.phase = "stopped"
        return Intent("stopped", self.epoch)

    def update(self, frame: InputFrame | None, now: int) -> Intent | None:
        if self.phase == "stopped" or (frame and frame.action == "stop"):
            return self.stop()
        if not self.healthy(now) or (self.deadline_ns is not None and now >= self.deadline_ns):
            self._hold()
            return Intent("hold", self.epoch)
        assert self.feedback is not None
        acknowledged = self.feedback.phase in ("syncing", "tracking")
        if frame is None:
            # A single key press may finish the handshake on the next tick. Consume
            # it once and keep its original deadline. Never cache a streamed pose.
            if self.pending_jog and acknowledged:
                frame, self.pending_jog = self.pending_jog, None
                self.phase = "tracking"
                return Intent("tracking", self.epoch, frame)
            return Intent("hold", self.epoch) if self.phase in ("idle", "hold") else None
        self.pending_jog = None
        if frame.action == "hold" or not frame.moves_arm:
            if frame.action == "hold" or self.phase != "tracking":
                self._hold()
            return Intent(self.phase, self.epoch, frame)
        self.deadline_ns = now + (JOG_NS if frame.jog else NETWORK_NS)
        if self.phase in ("syncing", "tracking") and acknowledged:
            self.phase = "tracking"
            return Intent("tracking", self.epoch, frame)
        self.phase = "syncing"
        if frame.jog:
            self.pending_jog = frame
        return Intent("syncing", self.epoch)


class FollowerSession:
    """Ownership of the arm expires independently of packet or gripper activity."""

    def __init__(self, info: RobotInfo, mode: str) -> None:
        if mode not in info.control_modes:
            raise ValueError(f"unsupported follower mode {mode}")
        self.info = info
        self.mode = mode
        self.jogging = False
        self.phase = "hold"
        self.epoch = randbits(62) + 1
        self.reason = "Waiting for synchronization"
        self.deadline_ns: int | None = None
        self.last_tick_ns: int | None = None

    def expire(self, now: int) -> str | None:
        previous, self.last_tick_ns = self.last_tick_ns, now
        if previous is not None and now - previous >= DEVICE_NS:
            return "Local motion loop stalled"
        if self.deadline_ns is not None and now >= self.deadline_ns:
            return "Jog expired" if self.jogging else "Operator input expired"
        return None

    def hold(self, reason: str) -> None:
        if self.phase != "stopped":
            self.phase = "hold"
            self.deadline_ns = None
            self.epoch += 1
            self.reason = reason

    def stop(self) -> None:
        self.phase = "stopped"
        self.epoch += 1
        self.deadline_ns = None
        self.reason = "STOP is latched"

    def check(self, intent: Intent) -> None:
        if intent.phase == "stopped":
            return
        if self.phase == "stopped" or intent.epoch != self.epoch:
            raise ValueError("stopped or obsolete control epoch")
        if intent.phase == "tracking" and self.phase not in ("syncing", "tracking"):
            raise ValueError("resynchronize before tracking")
        if intent.frame is not None:
            intent.frame.check(self.info, self.mode)

    def synchronize(self, now: int) -> None:
        self.phase = "syncing"
        self.jogging = False
        self.reason = ""
        self.deadline_ns = now + NETWORK_NS

    def accepted(self, frame: InputFrame, now: int) -> None:
        """Called only after the robot accepted a complete new arm command."""
        if frame.moves_arm:
            self.phase = "tracking"
            self.jogging = frame.jog is not None
            self.reason = ""
            self.deadline_ns = now + (JOG_NS if frame.jog else NETWORK_NS)
