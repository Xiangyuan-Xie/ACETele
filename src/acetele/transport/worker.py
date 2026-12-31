"""A spawned SDK host with a private, bounded request/reply channel.

Only trusted, explicitly installed Python entry points are loaded. The pipe never
carries network bytes. A parent can have at most one request in flight.
"""

from __future__ import annotations

import signal
import time
from importlib.metadata import entry_points
from multiprocessing import get_context
from multiprocessing.connection import Connection
from pathlib import Path
from typing import Any

from acetele.sdk import (
    Feedback,
    Input,
    InputFrame,
    InputInfo,
    Robot,
    RobotCommand,
    RobotInfo,
    RobotState,
)
from acetele.sdk.testing import check_adapter
from acetele.session import DEVICE_NS


def available(group: str) -> list[str]:
    return sorted(e.name for e in entry_points(group=group))


def _open_adapter(group: str, name: str, options: dict[str, Any]) -> Robot | Input:
    matches = list(entry_points(group=group, name=name))
    if len(matches) != 1:
        raise ValueError(f"expected one {group} entry for {name!r}, found {len(matches)}")
    adapter = matches[0].load()
    options = dict(options)
    required = options.pop("_px4", None)
    device = adapter(options)
    if not isinstance(device, Robot if group == "acetele.robots" else Input):
        raise ValueError(f"adapter {name} implements the wrong interface")
    if required is not None and isinstance(device, Robot):
        from acetele.adapters.px4 import RequiredPx4

        return RequiredPx4(device, required)
    return device


def _serve(channel: Connection, group: str, name: str, options: dict[str, Any]) -> None:
    # The CLI owns terminal cancellation. The child always unwinds via its private pipe.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    device: Robot | Input | None = None
    started = False
    connected = False
    stopped = False
    expiry: int | None = None
    measured_until = 0
    try:
        device = _open_adapter(group, name, options)
        info = check_adapter(device)
        model = device.urdf_path if isinstance(device, Robot) else None
        channel.send((True, (info, model, device.preflight_notes)))
        while True:
            remaining = None if expiry is None else max(0, expiry - time.monotonic_ns()) / 1e9
            if not channel.poll(remaining):
                raise TimeoutError("device worker motion watchdog expired")
            op, payload, deadline = channel.recv()
            now = time.monotonic_ns()
            if op == "close":
                break
            if op not in ("stop", "hold") and (
                now >= deadline or (expiry is not None and now >= expiry)
            ):
                raise TimeoutError("device request expired")
            result: InputFrame | RobotState | None = None
            if op == "connect":
                started = True
                device.connect()
                connected = True
            elif op == "stop":
                stopped = True
                expiry = None
                device.stop()
            elif stopped:
                raise RuntimeError("device STOP is latched")
            elif op == "hold":
                expiry = None
                device.hold()
            elif isinstance(device, Input):
                if op != "sample":
                    raise ValueError(f"unexpected input operation {op}")
                if payload is not None:
                    device.observe(payload)
                result = device.read()
                if result is not None and not isinstance(result, InputFrame):
                    raise TypeError("Input.read must return InputFrame or None")
                expiry = time.monotonic_ns() + DEVICE_NS
            elif op == "enable":
                device.enable()
            elif op == "read":
                result = device.read()
                if not isinstance(result, RobotState):
                    raise TypeError("Robot.read must return RobotState")
                measured_until = result.sampled_ns + DEVICE_NS
            elif op == "write":
                if now >= measured_until:
                    raise TimeoutError("measurement expired before device write")
                payload.check(info)
                device.write(payload)
                if payload.moves_arm:
                    expiry = time.monotonic_ns() + DEVICE_NS
            else:
                raise ValueError(f"unexpected robot operation {op}")
            channel.send((True, result))
    except EOFError:
        pass
    except Exception as exc:
        try:
            channel.send((False, f"{type(exc).__name__}: {exc}"))
        except (BrokenPipeError, OSError):
            pass
    finally:
        if started and device is not None:
            try:
                if connected and not stopped:
                    device.hold()
            finally:
                device.close()
        channel.close()


class DeviceWorker:
    """Own a single SDK child. Check mode stops after the metadata handshake."""

    info: RobotInfo | InputInfo
    urdf_path: Path | None
    preflight_notes: tuple[str, ...]

    def __init__(self, group: str, name: str, options: dict[str, Any]):
        context = get_context("spawn")
        self._pipe, child = context.Pipe()
        self._process = context.Process(
            target=_serve, args=(child, group, name, options), name=f"acetele-{name}"
        )
        self._process.start()
        child.close()
        try:
            self.info, self.urdf_path, self.preflight_notes = self._receive(15.0)
        except BaseException:
            self.close()
            raise

    def _receive(self, timeout: float) -> Any:
        if not self._pipe.poll(timeout):
            self._pipe.close()
            raise TimeoutError("device worker is unresponsive")
        try:
            ok, payload = self._pipe.recv()
        except EOFError as exc:
            raise RuntimeError("device worker exited") from exc
        if not ok:
            self._pipe.close()
            raise RuntimeError(payload)
        return payload

    def _call(self, op: str, payload: Any = None, *, timeout: float = 0.1) -> Any:
        if self._pipe.closed:
            raise RuntimeError("device worker is unavailable")
        self._pipe.send((op, payload, time.monotonic_ns() + int(timeout * 1e9)))
        return self._receive(timeout)

    def connect(self) -> None:
        self._call("connect", timeout=15)

    def read(self) -> RobotState:
        return self._call("read")

    def sample(self, feedback: Feedback | None) -> InputFrame | None:
        return self._call("sample", feedback)

    def enable(self) -> None:
        self._call("enable", timeout=3)

    def write(self, command: RobotCommand) -> None:
        self._call("write", command)

    def hold(self) -> None:
        if not self._pipe.closed:
            self._call("hold", timeout=2)

    def stop(self) -> None:
        self._call("stop", timeout=2)

    def close(self) -> None:
        closing = not self._pipe.closed
        if closing:
            try:
                self._pipe.send(("close", None, 0))
            except OSError:
                pass
            self._pipe.close()
        self._process.join(3)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(2)
            if self._process.is_alive():
                self._process.kill()
                self._process.join()
            raise RuntimeError("device worker failed to close cleanly")
        if closing and self._process.exitcode:
            raise RuntimeError(f"device worker exited with status {self._process.exitcode}")
