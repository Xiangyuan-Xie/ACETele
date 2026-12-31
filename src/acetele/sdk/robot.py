"""The public robot adapter contract. Constructors and describe must be I/O free."""

from abc import ABC, abstractmethod
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from .types import RobotCommand, RobotInfo, RobotState


class Robot(ABC):
    api_version = 1
    preflight_notes: tuple[str, ...] = ()
    urdf_path: Path | None = None

    def __init__(self, options: Mapping[str, Any]):
        self.options = options

    @abstractmethod
    def describe(self) -> RobotInfo:
        """Describe the device without connecting it."""

    @abstractmethod
    def connect(self) -> None:
        """Open the SDK in a safe, inactive state."""

    @abstractmethod
    def read(self) -> RobotState:
        """Return one measured snapshot, keeping the original monotonic sample time."""

    @abstractmethod
    def enable(self) -> None:
        """Seed from measured state before enabling. Must never clear a latched stop."""

    @abstractmethod
    def write(self, command: RobotCommand) -> None:
        """Accept an ordered target or raise. Do not replay a previous command on failure."""

    @abstractmethod
    def hold(self) -> None:
        """Invalidate queued motion and perform a controlled hold."""

    @abstractmethod
    def stop(self) -> None:
        """Request the strongest available latched stop, including on repeated calls."""

    @abstractmethod
    def close(self) -> None:
        """Release resources, also after partial connection failure."""

    def close_held(self) -> None:
        """Optional cleanup after mandatory telemetry failed and hold was requested."""
        self.close()
