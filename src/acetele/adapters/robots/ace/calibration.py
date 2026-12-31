"""Safety-bounded runtime orchestration for FEETECH home calibration."""

from __future__ import annotations

from collections.abc import Callable

from acetele.adapters.robots.ace.runtime import RobotRuntime
from acetele.adapters.robots.ace.spec import Backend, RobotSpec

RuntimeFactory = Callable[..., RobotRuntime]
ProgressCallback = Callable[[str], None]


def _report_progress(
    callback: ProgressCallback | None,
    stage: str,
) -> None:
    """Keep presentation failures from interrupting hardware cleanup."""

    if callback is None:
        return
    try:
        callback(stage)
    except Exception:
        pass


def calibrate_feetech_home(
    spec: RobotSpec,
    *,
    runtime_factory: RuntimeFactory = RobotRuntime,
    progress: ProgressCallback | None = None,
) -> None:
    """Calibrate every FEETECH packet joint from one pre-reviewed specification."""

    if spec.backend != Backend.PHYSICAL:
        raise RuntimeError("FEETECH home calibration requires backend='physical'")
    runtime = runtime_factory(spec)
    runtime.home_calibration_targets()
    _report_progress(progress, "preflight")
    runtime.connect()
    _report_progress(progress, "connect")

    calibration_error: BaseException | None = None
    try:
        runtime.calibrate_home()
        _report_progress(progress, "write")
    except BaseException as exc:
        calibration_error = exc

    disconnect_error: BaseException | None = None
    try:
        runtime.disconnect()
        _report_progress(progress, "disconnect")
    except BaseException as exc:
        disconnect_error = exc

    if calibration_error is not None:
        if disconnect_error is not None:
            raise calibration_error from disconnect_error
        raise calibration_error
    if disconnect_error is not None:
        raise disconnect_error
    _report_progress(progress, "complete")


__all__ = ["ProgressCallback", "calibrate_feetech_home"]


def confirm_home(path) -> None:
    """Present the complete EEPROM plan locally, never through a network endpoint."""
    import sys

    from .loader import load_robot_spec
    from .spec import ParallelGripperSpec

    spec = load_robot_spec(path)
    if spec.backend != Backend.PHYSICAL:
        raise ValueError("calibration only accepts physical FEETECH packet configurations")
    targets = RobotRuntime(spec).home_calibration_targets()
    ports = {bus.name: bus.port for bus in spec.buses}
    for arm in spec.arms:
        joints = [(arm.bus, joint) for joint in arm.joints]
        if isinstance(arm.end_effector, ParallelGripperSpec):
            joints.append((arm.end_effector.bus, arm.end_effector.joint))
        for bus, j in joints:
            print(
                ports[bus],
                bus,
                j.name,
                j.servo_model,
                f"id={j.servo_id}",
                f"direction={j.direction}",
                f"home={j.home_position_rad} rad",
                f"EEPROM target={targets[bus][j.servo_id]}",
            )
    if (
        not sys.stdin.isatty()
        or input("Confirm clearance and independent E-stop. Type CALIBRATE to write: ")
        != "CALIBRATE"
    ):
        print("Cancelled before connecting")
        return
    calibrate_feetech_home(spec, progress=print)
