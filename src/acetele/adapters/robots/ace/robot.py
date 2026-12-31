"""Bridge the multi-bus ACE runtime to the small, manufacturer-neutral SDK."""

from __future__ import annotations

import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np

from acetele.motion.joints import JointCommand
from acetele.motion.joints import RobotCommand as GroupCommand
from acetele.sdk import Robot, RobotCommand, RobotInfo, RobotState, VisualJoint

from .catalog import packaged_robot_spec
from .loader import load_robot_spec
from .runtime import RobotRuntime
from .safety import RuntimeSafetyState
from .spec import Backend, DexterousHandSpec, ParallelGripperSpec


def open_profile(options: Mapping[str, Any], model: str) -> RobotRuntime:
    unknown = set(options) - {"mode", "config_path", "preset"}
    if unknown:
        raise ValueError(f"unknown ACE options: {', '.join(sorted(unknown))}")
    if "config_path" in options and "preset" in options:
        raise ValueError("use either config_path or preset")
    path = (
        Path(options["config_path"])
        if "config_path" in options
        else packaged_robot_spec(model, options.get("preset", "feetech_hls_ttl") + ".toml")
    )
    spec = load_robot_spec(path)
    if spec.model != model or spec.backend != Backend.PHYSICAL:
        raise ValueError(f"expected a physical {model} profile")
    return RobotRuntime(spec)


def bus_notes(runtime: RobotRuntime) -> tuple[str, ...]:
    notes = []
    for name, bus in runtime.preflight.buses.items():
        notes.append(f"bus {name}: {bus.budget.utilization:.1%} estimated utilization")
        if not bus.supports_verified_identity:
            notes.append(f"bus {name}: identity unverified, check device models independently")
        if not bus.supports_verified_disable:
            notes.append(f"bus {name}: external_estop required, verify the physical stop")
    return tuple(notes)


class AceRobot(Robot):
    def __init__(self, options: Mapping[str, Any]):
        super().__init__(options)
        self.runtime = open_profile(options, "ace_follower")
        self.preflight_notes = bus_notes(self.runtime)
        self.urdf_path = self.runtime.preflight.urdf_path
        self.arms = self.runtime.spec.arms
        self.aux = next((a for a in self.arms if a.end_effector), None)
        if sum(a.end_effector is not None for a in self.arms) > 1:
            raise ValueError("one independent end-effector group per teleoperation session")
        self.aux_key = self.aux.name + ".end_effector" if self.aux else ""
        self.deadlines = {
            key: self.runtime.command_lifetime_ns(key) for key in self.runtime.joint_groups
        }
        self.accel_buses = {
            name
            for name, bus in self.runtime.preflight.buses.items()
            if bus.supports_acceleration_limits
        }

    def describe(self) -> RobotInfo:
        arms = [self.runtime.preflight.arms[arm.name] for arm in self.arms]
        names = tuple(j for a in arms for j in a.joint_names)
        limits = tuple(pair for arm in arms for pair in zip(arm.lower_limits, arm.upper_limits))
        speeds = tuple(min(4.0, v) for a in arms for v in a.velocity_limits)
        tool = self.arms[0].tool_frame if len(arms) == 1 else None
        ee = self.aux.end_effector if self.aux else None
        fingers = ()
        if isinstance(ee, ParallelGripperSpec):
            fingers = tuple(
                VisualJoint(name, 0.0, -ee.travel_range_rad)
                for name in (ee.kinematic_joint_names or (ee.joint.name,))
            )
        hand = (
            self.runtime.joint_groups[self.aux_key].names
            if isinstance(ee, DexterousHandSpec)
            else ()
        )
        return RobotInfo(
            "ACE Follower",
            names,
            limits,
            speeds,
            (12.0,) * len(names),
            control_modes=("joint", "ee_pose") if tool else ("joint",),
            has_gripper=bool(fingers),
            hand_names=hand,
            gripper_joints=fingers,
            tool_frame=tool or "",
            model_id="ace_follower",
            translation_scale=2.0,
        )

    def connect(self) -> None:
        self.runtime.connect()

    def read(self) -> RobotState:
        measured = self.runtime.read()
        samples = [measured.joints[arm.name] for arm in self.arms]
        ee = measured.joints.get(self.aux_key)
        gripper = self.aux and isinstance(self.aux.end_effector, ParallelGripperSpec)
        return RobotState(
            positions=tuple(v for s in samples for v in s.positions),
            velocities=tuple(v for s in samples for v in s.velocities),
            efforts=tuple(v for s in samples for v in s.efforts),
            sampled_ns=min(s.timestamp_ns for s in samples),
            gripper=float(ee.positions[0]) if gripper and ee else None,
            hand=tuple(ee.positions) if ee and not gripper else None,
        )

    def enable(self) -> None:
        self.runtime.set_enabled(True)

    def write(self, command: RobotCommand) -> None:
        now = time.monotonic_ns()
        groups = self.runtime.joint_groups
        generation = self.runtime.generation
        targets = {}
        if command.positions is not None:
            start = 0
            for arm in self.arms:
                key = arm.name
                count = len(arm.joints)
                targets[key] = JointCommand(
                    groups[key].names,
                    command.positions[start : start + count],
                    now,
                    now + self.deadlines[key],
                    generation,
                    groups[key].unit,
                    velocity_limits=np.full(count, 4.0),
                    acceleration_limits=np.full(count, 12.0)
                    if arm.bus in self.accel_buses
                    else None,
                )
                start += count
        aux = (command.gripper,) if command.gripper is not None else command.hand
        if aux is not None:
            key = self.aux_key
            targets[key] = JointCommand(
                groups[key].names, aux, now, now + self.deadlines[key], generation, groups[key].unit
            )
        self.runtime.write(GroupCommand(targets))

    def hold(self) -> None:
        if self.runtime.connected and self.runtime.diagnostics().safety.state in (
            RuntimeSafetyState.READY,
            RuntimeSafetyState.ACTIVE,
        ):
            self.runtime.hold()

    def stop(self) -> None:
        self.runtime.emergency_stop()

    def close(self) -> None:
        self.runtime.disconnect()

    def close_held(self) -> None:
        self.runtime.disconnect(preserve_hold=True)
