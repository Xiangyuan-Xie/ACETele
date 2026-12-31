"""Local ACE master alignment, deliberate start gestures and effort assistance."""

from __future__ import annotations

import math
from collections.abc import Sequence
from enum import Enum

import numpy as np

from acetele.adapters.robots.ace.runtime import RobotRuntime
from acetele.adapters.robots.ace.safety import RuntimeSafetyState
from acetele.adapters.robots.ace.spec import ParallelGripperSpec
from acetele.motion import (
    ArmKinematics,
    EffortControlDiagnostics,
    LeaderEffortController,
    wrap_to_pi,
)
from acetele.motion.joints import (
    EndEffectorPose,
    JointCommand,
    JointEffortCommand,
    RobotCommand,
    RobotEffortCommand,
    RobotState,
)


class TeleopMode(str, Enum):
    """Select the arm command representation admitted by one session."""

    JOINT = "joint"
    EE_POSE = "ee_pose"


class LeaderSyncMode(str, Enum):
    IDLE = "idle"
    SYNC_REQUEST = "sync_request"
    READY = "ready"
    TRACKING = "tracking"
    HOLD = "hold"
    STOP = "stop"


class FollowerSyncStatus(str, Enum):
    IDLE = "idle"
    READY = "ready"
    TRACKING = "tracking"
    HOLD = "hold"
    LOST = "lost"
    FAULT = "fault"


class ArmAlignment:
    """Align a physical master once before releasing it to the operator."""

    def __init__(
        self,
        runtime: RobotRuntime,
        *,
        follower_timeout_ns: int = 500_000_000,
        sync_tolerance_rad: float = 0.03,
        sync_stable_ns: int = 200_000_000,
        sync_velocity_limit_rad_s: float = 2.0,
        sync_acceleration_limit_rad_s2: float = 3.0,
        command_deadline_ns: int = 50_000_000,
        start_trigger_threshold: float = 0.75,
        start_trigger_reset_threshold: float = 0.25,
        teleop_mode: TeleopMode = TeleopMode.JOINT,
        kinematics: ArmKinematics | None = None,
    ) -> None:
        if not isinstance(runtime, RobotRuntime):
            raise ValueError("leader session requires a RobotRuntime")
        for name, value in (
            ("follower_timeout_ns", follower_timeout_ns),
            ("sync_stable_ns", sync_stable_ns),
            ("command_deadline_ns", command_deadline_ns),
        ):
            if type(value) is not int or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if not math.isfinite(sync_tolerance_rad) or sync_tolerance_rad <= 0.0:
            raise ValueError("sync_tolerance_rad must be finite and positive")
        for name, limit in (
            ("sync_velocity_limit_rad_s", sync_velocity_limit_rad_s),
            ("sync_acceleration_limit_rad_s2", sync_acceleration_limit_rad_s2),
        ):
            if not math.isfinite(limit) or limit <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if (
            not math.isfinite(start_trigger_threshold)
            or not math.isfinite(start_trigger_reset_threshold)
            or not 0.0 <= start_trigger_reset_threshold < start_trigger_threshold <= 1.0
        ):
            raise ValueError("leader start trigger thresholds must satisfy 0 <= reset < start <= 1")
        self.runtime = runtime
        try:
            self.teleop_mode = TeleopMode(teleop_mode)
        except ValueError as exc:
            raise ValueError("teleop_mode must be 'joint' or 'ee_pose'") from exc
        self.mode = LeaderSyncMode.IDLE
        self._follower_timeout_ns = follower_timeout_ns
        self._sync_tolerance_rad = sync_tolerance_rad
        self._sync_stable_ns = sync_stable_ns
        self._sync_velocity_limit_rad_s = sync_velocity_limit_rad_s
        self._sync_acceleration_limit_rad_s2 = sync_acceleration_limit_rad_s2
        self._start_trigger_threshold = float(start_trigger_threshold)
        self._start_trigger_reset_threshold = float(start_trigger_reset_threshold)
        self._arm_groups = tuple(arm.name for arm in runtime.spec.arms)
        self._arm_names = {
            arm.name: tuple(joint.name for joint in arm.joints) for arm in runtime.spec.arms
        }
        # Alignment uses acceleration only when preflight proved that the selected
        # adapter can encode it; teleop remains independent of protocol families.
        self._acceleration_groups = frozenset(
            arm.name
            for arm in runtime.spec.arms
            if runtime.preflight.buses[arm.bus].supports_acceleration_limits
        )
        self._flat_arm_names = tuple(
            name for group_name in self._arm_groups for name in self._arm_names[group_name]
        )
        self._start_trigger_groups = tuple(
            f"{arm.name}.end_effector"
            for arm in runtime.spec.arms
            if isinstance(arm.end_effector, ParallelGripperSpec)
        )
        self._start_trigger_armed = False
        self._kinematics = self._resolve_kinematics(kinematics)
        self._effort_controllers = self._build_effort_controllers()
        # A slow bus may need a command lifetime longer than the network default;
        # derive it once from the runtime's validated bus schedule.
        self._command_lifetimes_ns = {
            group_name: runtime.command_lifetime_ns(
                group_name,
                minimum_ns=command_deadline_ns,
            )
            for group_name in self._arm_groups
        }
        self._follower_positions: np.ndarray | None = None
        self._last_follower_state_ns: int | None = None
        self._follower_status = FollowerSyncStatus.IDLE
        self._sync_target: np.ndarray | None = None
        self._stable_since_ns: int | None = None
        self._alignment_authorized = False
        self._last_step_ns: int | None = None
        self._latest_state: RobotState | None = None

    @property
    def arm_names(self) -> tuple[str, ...]:
        """Return flattened arm names in configured assembly order."""

        return self._flat_arm_names

    @property
    def follower_status(self) -> FollowerSyncStatus:
        """Return the last status received from the follower."""

        return self._follower_status

    @property
    def start_trigger_threshold(self) -> float:
        """Return the normalized gripper position that starts tracking."""

        return self._start_trigger_threshold

    @property
    def uses_start_trigger(self) -> bool:
        """Return whether a parallel gripper is the deliberate start control."""

        return bool(self._start_trigger_groups)

    @property
    def alignment_authorized(self) -> bool:
        """Return whether the operator authorized powered leader alignment."""

        return self._alignment_authorized

    @property
    def effort_assist_active(self) -> bool:
        """Return whether configured Leader arms are currently in Torque mode."""

        return self.runtime.effort_control_active

    def effort_diagnostics(self) -> dict[str, EffortControlDiagnostics]:
        """Return detached local assistance diagnostics for operator tooling."""

        return {
            name: controller.diagnostics() for name, controller in self._effort_controllers.items()
        }

    def end_effector_pose(
        self,
        state: RobotState,
        *,
        timestamp_ns: int,
    ) -> EndEffectorPose:
        """Return the current leader TCP pose while Cartesian teleoperation is selected."""

        if self.teleop_mode != TeleopMode.EE_POSE or self._kinematics is None:
            raise RuntimeError("leader end-effector pose is available only in ee_pose mode")
        if not isinstance(state, RobotState):
            raise ValueError("leader pose requires a RobotState")
        group_name = self._arm_groups[0]
        return self._kinematics.forward(
            state.joints[group_name].positions,
            timestamp_ns=self._time(timestamp_ns),
        )

    def connect(self) -> None:
        """Connect the owned leader runtime."""

        self.runtime.connect()

    def reset_peer(self) -> None:
        """Stop alignment and discard observations from a restarted follower."""

        if self.mode == LeaderSyncMode.STOP:
            return
        safety_state = self.runtime.diagnostics().safety.state
        if safety_state in (
            RuntimeSafetyState.READY,
            RuntimeSafetyState.ACTIVE,
            RuntimeSafetyState.HOLD,
        ):
            self._leave_effort_or_disable()
        self.mode = LeaderSyncMode.IDLE
        self._follower_positions = None
        self._last_follower_state_ns = None
        self._follower_status = FollowerSyncStatus.IDLE
        self._sync_target = None
        self._stable_since_ns = None
        self._alignment_authorized = False
        self._start_trigger_armed = False
        self._latest_state = None
        for controller in self._effort_controllers.values():
            controller.reset()

    def observe_follower_state(
        self,
        names: Sequence[str],
        positions: Sequence[float],
        *,
        now_ns: int,
    ) -> None:
        """Record one correctly ordered follower sample for alignment."""

        names = tuple(names)
        values = np.asarray(positions, dtype=float)
        if names != self._flat_arm_names:
            raise ValueError(
                f"follower state expects joint order {self._flat_arm_names}, got {names}"
            )
        if values.shape != (len(names),) or not np.all(np.isfinite(values)):
            raise ValueError("follower state positions must be a finite arm vector")
        self._follower_positions = values.copy()
        self._last_follower_state_ns = self._time(now_ns)

    def observe_follower_status(
        self,
        status: FollowerSyncStatus,
        *,
        now_ns: int,
    ) -> None:
        """Record one timestamped follower synchronization status."""

        if not isinstance(status, FollowerSyncStatus):
            raise ValueError("follower status must be a FollowerSyncStatus")
        now_ns = self._time(now_ns)
        if self.teleop_mode == TeleopMode.EE_POSE:
            self._last_follower_state_ns = now_ns
        self._follower_status = status

    def step(self, *, now_ns: int) -> RobotState:
        """Read leader state and advance alignment or tracking behavior."""

        now_ns = self._time(now_ns)
        self._last_step_ns = now_ns
        state = self.runtime.read()
        self._latest_state = state
        if self.mode == LeaderSyncMode.STOP:
            return state
        if self.mode == LeaderSyncMode.HOLD:
            self._write_local_efforts(state, now_ns)
            return state
        available = self._follower_available(now_ns)
        if self.mode == LeaderSyncMode.TRACKING and (
            not available or self._follower_status == FollowerSyncStatus.IDLE
        ):
            self.hold()
        elif self.mode == LeaderSyncMode.READY and not available:
            self.request_sync()
        elif self.mode == LeaderSyncMode.IDLE and available:
            self.request_sync()

        if self.mode == LeaderSyncMode.SYNC_REQUEST and self.uses_start_trigger:
            self._alignment_authorized = True
        if (
            available
            and self.mode in (LeaderSyncMode.SYNC_REQUEST, LeaderSyncMode.READY)
            and self._alignment_authorized
        ):
            if self.teleop_mode == TeleopMode.EE_POSE:
                # Relative mapping anchors the two measured TCPs at engagement.
                # No joint correspondence or powered position alignment is needed.
                self.mode = LeaderSyncMode.READY
            else:
                self._align(state, now_ns)
        if self.mode in (LeaderSyncMode.TRACKING, LeaderSyncMode.HOLD):
            self._write_local_efforts(state, now_ns)
        return state

    def request_sync(self) -> None:
        """Begin alignment from the latest valid follower pose."""

        if self.mode == LeaderSyncMode.STOP:
            raise RuntimeError("cannot synchronize a stopped leader")
        if self.effort_assist_active:
            self.runtime.deactivate_effort_control()
            for controller in self._effort_controllers.values():
                controller.reset()
        self.mode = LeaderSyncMode.SYNC_REQUEST
        self._sync_target = None
        self._stable_since_ns = None
        self._alignment_authorized = False
        self._start_trigger_armed = False

    def authorize_alignment(self) -> None:
        """Explicitly authorize powered alignment when no physical trigger is present.

        Built-in leaders with a gripper align automatically and use that gripper to
        start tracking. External integrations such as VR may call this method from their
        own deliberate operator control, but absence of a gripper must never silently
        become authorization.
        """

        if self.mode != LeaderSyncMode.SYNC_REQUEST:
            raise RuntimeError("leader must be synchronizing before alignment is authorized")
        if not self._follower_can_resynchronize():
            raise RuntimeError("fresh healthy follower feedback is required for alignment")
        self._alignment_authorized = True
        self._start_trigger_armed = False

    def try_start_tracking(self, state: RobotState) -> bool:
        """Start only after a deliberate low-to-high gripper trigger gesture.

        A gripper already closed when alignment completes must first return below the
        reset threshold. This prevents stale startup state from silently beginning
        teleoperation while keeping transport adapters free of trigger policy.
        """

        if not isinstance(state, RobotState):
            raise ValueError("leader start trigger requires a RobotState")
        if self.mode == LeaderSyncMode.HOLD:
            # A low-to-high gesture explicitly authorizes a fresh synchronization. The
            # same gesture may authorize alignment because HOLD already made the risk and
            # recovery action visible to the operator.
            if not self._follower_can_resynchronize():
                return False
            if self._start_trigger_groups and self._trigger_crossed(state):
                self.request_sync()
                self._alignment_authorized = True
            return False
        if self.mode != LeaderSyncMode.READY:
            self._start_trigger_armed = False
            return False
        if not self._start_trigger_groups:
            return False
        if self._trigger_crossed(state):
            self.start_tracking()
            self._start_trigger_armed = False
            return True
        return False

    def start_tracking(self) -> None:
        """Enter tracking after synchronization criteria have held."""

        if self.mode != LeaderSyncMode.READY:
            raise RuntimeError("leader must be READY before tracking starts")
        if self._latest_state is None:
            raise RuntimeError("leader state is unavailable for effort-mode activation")
        if self._effort_controllers:
            command = self._effort_command(self._latest_state, self._last_step_ns or 0)
            try:
                self.runtime.activate_effort_control(command)
                self.runtime.write_efforts(command)
            except BaseException as exc:
                if self.runtime.effort_control_active:
                    try:
                        self.runtime.deactivate_effort_control()
                    except BaseException as cleanup_exc:
                        raise exc from cleanup_exc
                raise
        else:
            safety_state = self.runtime.diagnostics().safety.state
            if safety_state != RuntimeSafetyState.SAFE_DISABLED:
                self.runtime.set_enabled(False)
        self.mode = LeaderSyncMode.TRACKING

    def stop(self) -> None:
        """Latch STOP and emergency-stop the leader runtime."""

        self.mode = LeaderSyncMode.STOP
        self.runtime.emergency_stop()

    def hold(self) -> None:
        """Suspend teleoperation without turning an automatic error into an E-stop."""

        if self.mode == LeaderSyncMode.STOP:
            return
        self.mode = LeaderSyncMode.HOLD
        self._sync_target = None
        self._stable_since_ns = None
        self._alignment_authorized = False
        self._start_trigger_armed = False
        if not self.effort_assist_active:
            safety_state = self.runtime.diagnostics().safety.state
            if safety_state in (
                RuntimeSafetyState.READY,
                RuntimeSafetyState.ACTIVE,
                RuntimeSafetyState.HOLD,
            ):
                self.runtime.set_enabled(False)

    def close(self) -> None:
        """Disconnect the owned leader runtime."""

        self.runtime.disconnect()

    def _write_local_efforts(self, state: RobotState, now_ns: int) -> None:
        """Keep local assistance alive independently of the follower heartbeat."""

        if not self._effort_controllers or not self.effort_assist_active:
            return
        try:
            self.runtime.write_efforts(self._effort_command(state, now_ns))
        except BaseException as primary_error:
            # A model or command failure must not leave the last nonzero current latched.
            # Deactivation is strict and performs zero-current, torque-off, mode reset.
            cleanup_error = None
            try:
                self.runtime.deactivate_effort_control()
            except BaseException as exc:
                cleanup_error = exc
            finally:
                for controller in self._effort_controllers.values():
                    controller.reset()
            if cleanup_error is not None:
                raise primary_error from cleanup_error
            raise

    def _effort_command(self, state: RobotState, now_ns: int) -> RobotEffortCommand:
        """Evaluate all configured arms against one coherent local state snapshot."""

        generation = self.runtime.generation
        commands = {}
        for group_name, controller in self._effort_controllers.items():
            result = controller.compute(state.joints[group_name], now_ns=now_ns)
            commands[group_name] = JointEffortCommand(
                self._arm_names[group_name],
                result.efforts_nm,
                now_ns,
                now_ns + self._command_lifetimes_ns[group_name],
                generation,
            )
        return RobotEffortCommand(commands)

    def _leave_effort_or_disable(self) -> None:
        """Return every Leader arm to disabled Position mode before a new cycle."""

        if self.effort_assist_active:
            self.runtime.deactivate_effort_control()
            return
        if self.runtime.diagnostics().safety.state != RuntimeSafetyState.SAFE_DISABLED:
            self.runtime.set_enabled(False)

    def _build_effort_controllers(self) -> dict[str, LeaderEffortController]:
        """Construct only the local controllers explicitly enabled by RobotSpec."""

        controllers = {}
        for arm in self.runtime.spec.arms:
            control = arm.control
            if not (control.gravity_compensation or control.redundancy_posture):
                continue
            controllers[arm.name] = LeaderEffortController(
                self.runtime.arm_dynamics(arm.name),
                gravity_compensation=control.gravity_compensation,
                redundancy_posture=control.redundancy_posture,
                rest_posture_rad=control.rest_posture_rad,
                effort_limits_nm=self.runtime.arm_effort_limits(arm.name),
            )
        return controllers

    def _align(self, state: RobotState, now_ns: int) -> None:
        """Move the leader to one captured follower pose and require stable convergence."""

        if self._follower_positions is None:
            return
        if self._sync_target is None:
            # Freeze one target for the entire alignment attempt. Following a moving
            # follower here would make the READY criterion unstable and unpredictable.
            self._sync_target = self._follower_positions.copy()
        safety_state = self.runtime.diagnostics().safety.state
        if safety_state in (RuntimeSafetyState.SAFE_DISABLED, RuntimeSafetyState.HOLD):
            # Only arm joints hold the synchronization target. End effectors stay
            # passive so the operator can move the gripper trigger into TRACKING.
            self.runtime.enable_arm_groups(self._arm_groups)
        elif safety_state == RuntimeSafetyState.FAULT:
            raise RuntimeError("cannot align a faulted leader")
        self.runtime.write(self._target_command(now_ns))

        current = np.concatenate([state.joints[group].positions for group in self._arm_groups])
        # Compare shortest angular distance so joints near the wrap boundary do not
        # appear one full revolution apart.
        error = wrap_to_pi(self._sync_target - current)
        if np.all(np.abs(error) <= self._sync_tolerance_rad):
            if self._stable_since_ns is None:
                self._stable_since_ns = now_ns
            elif now_ns - self._stable_since_ns >= self._sync_stable_ns:
                self.mode = LeaderSyncMode.READY
        else:
            self._stable_since_ns = None

    def _target_command(self, now_ns: int) -> RobotCommand:
        """Split the frozen alignment vector into bounded per-arm commands."""

        if self._sync_target is None:
            raise RuntimeError("leader synchronization target is unavailable")
        generation = self.runtime.generation
        commands: dict[str, JointCommand] = {}
        offset = 0
        groups = self.runtime.joint_groups
        # Only FEETECH position profiles expose an acceleration field. Other buses get
        # the common velocity limit without pretending to support that capability.
        for group_name in self._arm_groups:
            names = self._arm_names[group_name]
            count = len(names)
            commands[group_name] = JointCommand(
                names,
                self._sync_target[offset : offset + count],
                now_ns,
                now_ns + self._command_lifetimes_ns[group_name],
                generation,
                groups[group_name].unit,
                velocity_limits=np.full(count, self._sync_velocity_limit_rad_s),
                acceleration_limits=(
                    np.full(count, self._sync_acceleration_limit_rad_s2)
                    if group_name in self._acceleration_groups
                    else None
                ),
            )
            offset += count
        return RobotCommand(commands)

    def _trigger_crossed(self, state: RobotState) -> bool:
        """Consume one deliberate low-to-high gesture from all trigger groups."""

        positions = tuple(
            float(state.joints[group_name].positions[0])
            for group_name in self._start_trigger_groups
        )
        if not all(math.isfinite(position) for position in positions):
            raise ValueError("leader start trigger positions must be finite")
        if not self._start_trigger_armed:
            if all(position <= self._start_trigger_reset_threshold for position in positions):
                self._start_trigger_armed = True
            return False
        return all(position >= self._start_trigger_threshold for position in positions)

    def _follower_recent(self, now_ns: int) -> bool:
        """Return whether the last follower joint sample is still usable."""

        return (
            self._last_follower_state_ns is not None
            and now_ns - self._last_follower_state_ns <= self._follower_timeout_ns
        )

    def _follower_available(self, now_ns: int) -> bool:
        """Return whether current feedback permits alignment or tracking."""

        return self._follower_recent(now_ns) and self._follower_status not in (
            FollowerSyncStatus.HOLD,
            FollowerSyncStatus.LOST,
            FollowerSyncStatus.FAULT,
        )

    def _follower_can_resynchronize(self) -> bool:
        """Require fresh feedback and reject manual resume while hardware is faulted."""

        return (
            self._last_step_ns is not None
            and self._follower_recent(self._last_step_ns)
            and self._follower_status != FollowerSyncStatus.FAULT
        )

    def _resolve_kinematics(
        self,
        supplied: ArmKinematics | None,
    ) -> ArmKinematics | None:
        """Build and validate the single-arm model required only by ee_pose mode."""

        if self.teleop_mode == TeleopMode.JOINT:
            if supplied is not None:
                raise ValueError("joint teleop mode does not accept Cartesian kinematics")
            return None
        if len(self.runtime.spec.arms) != 1:
            raise ValueError("ee_pose teleoperation currently requires exactly one arm")
        arm = self.runtime.spec.arms[0]
        if arm.tool_frame is None:
            raise ValueError(f"arm '{arm.name}' requires tool_frame for ee_pose teleoperation")
        model = supplied or ArmKinematics(
            self.runtime.preflight.urdf_path,
            self._arm_names[arm.name],
            arm.tool_frame,
        )
        if model.joint_names != self._arm_names[arm.name]:
            raise ValueError("leader kinematics joint order does not match RobotSpec")
        return model

    @staticmethod
    def _time(value: int) -> int:
        if type(value) is not int or value < 0:
            raise ValueError("session time must be a non-negative integer")
        return value


__all__ = ["ArmAlignment", "FollowerSyncStatus", "LeaderSyncMode", "TeleopMode"]
