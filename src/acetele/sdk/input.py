"""Public input adapter contract."""

from abc import ABC, abstractmethod
from collections.abc import Mapping
from typing import Any

from .types import Feedback, InputFrame, InputInfo, RobotInfo, RobotState


class Input(ABC):
    api_version = 1
    preflight_notes: tuple[str, ...] = ()

    def __init__(self, options: Mapping[str, Any]):
        self.options = options

    @abstractmethod
    def describe(self) -> InputInfo:
        """Return supported input types without opening the device."""

    @abstractmethod
    def connect(self) -> None:
        """Acquire the device."""

    def observe(self, sample: Feedback) -> None:
        """Deliver the newest follower snapshot before the next read."""
        self.feedback(sample.info, sample.state, sample.phase)

    def feedback(self, info: RobotInfo, state: RobotState, phase: str) -> None:
        """Optional measured feedback for active or device-aware inputs."""

    @abstractmethod
    def read(self) -> InputFrame | None:
        """Return a new observation or None, never a cached sample."""

    def hold(self) -> None:
        """Drop stale alignment state or local targets if applicable."""

    def stop(self) -> None:
        """Active inputs must also stop their own hardware."""
        self.hold()

    @abstractmethod
    def close(self) -> None:
        """Release the device."""
