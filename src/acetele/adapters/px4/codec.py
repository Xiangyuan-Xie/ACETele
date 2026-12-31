"""Arm-only PX4 representation shared by the ROS 2 and XRCE transports."""

from __future__ import annotations

import hashlib
import struct
from dataclasses import dataclass
from pathlib import Path

from acetele.sdk import RobotInfo, RobotState


@dataclass(frozen=True)
class ArmJointStateSchema:
    """Canonical PX4 wire contract mirrored from ``px4_msgs``."""

    maximum_joints: int = 14
    minimum_joints: int = 4
    serialized_size: int = 136
    topic_name: str = "rt/fmu/in/arm_joint_state"
    type_name: str = "px4_msgs::msg::dds_::ArmJointState_"

    @property
    def message_path(self) -> Path:
        return Path(__file__).with_name("ArmJointState.msg")

    @property
    def sha256(self) -> str:
        return hashlib.sha256(self.message_path.read_bytes()).hexdigest()

    @property
    def payload_struct(self) -> struct.Struct:
        # The explicit two-byte pad matches PX4's generated micro-CDR serializer.
        return struct.Struct(f"<QQIB?2x{self.maximum_joints}f{self.maximum_joints}f")

    def __post_init__(self) -> None:
        if self.payload_struct.size != self.serialized_size:
            raise ValueError("ArmJointState schema and serialized size disagree")


class ArmJointStateEncoder:
    """Select only measured arm joints and encode the exact PX4 CDR payload."""

    def __init__(
        self,
        spec: RobotInfo,
        *,
        schema: ArmJointStateSchema = ArmJointStateSchema(),
    ) -> None:
        self.schema = schema
        self.info = spec
        count = len(spec.joint_names)
        if not schema.minimum_joints <= count <= schema.maximum_joints:
            raise ValueError(
                "PX4 ArmJointState requires between "
                f"{schema.minimum_joints} and {schema.maximum_joints} arm joints; got {count}"
            )

    def encode(
        self,
        state: RobotState,
        *,
        sequence: int,
        monotonic_now_ns: int,
        wall_now_ns: int,
        timestamp_us: int | None = None,
        timestamp_sample_us: int | None = None,
    ) -> bytes:
        """Return one finite, zero-padded little-endian CDR sample."""

        if type(sequence) is not int or not 0 <= sequence <= 0xFFFFFFFF:
            raise ValueError("PX4 sequence must be an unsigned 32-bit integer")
        if type(monotonic_now_ns) is not int or monotonic_now_ns < 0:
            raise ValueError("monotonic_now_ns must be a non-negative integer")
        if type(wall_now_ns) is not int or wall_now_ns < 0:
            raise ValueError("wall_now_ns must be a non-negative integer")

        state.check(self.info)
        if state.sampled_ns > monotonic_now_ns:
            raise ValueError("arm measurement timestamp is in the future")
        count = len(self.info.joint_names)
        padding = self.schema.maximum_joints - count
        velocity_valid = state.velocities is not None
        velocities = state.velocities or (0.0,) * count
        if (timestamp_us is None) != (timestamp_sample_us is None):
            raise ValueError("explicit PX4 timestamps must be supplied together")
        if timestamp_us is None:
            timestamp_us = wall_now_ns // 1000
            sample_age_ns = monotonic_now_ns - state.sampled_ns
            timestamp_sample_us = max(0, timestamp_us - sample_age_ns // 1000)
        elif (
            type(timestamp_us) is not int
            or type(timestamp_sample_us) is not int
            or timestamp_us <= 0
            or timestamp_sample_us <= 0
            or timestamp_sample_us > timestamp_us
        ):
            raise ValueError(
                "explicit PX4 timestamps must be positive integers with sample <= publish"
            )
        payload = self.schema.payload_struct.pack(
            timestamp_us,
            timestamp_sample_us,
            sequence,
            count,
            velocity_valid,
            *(state.positions + (0.0,) * padding),
            *(velocities + (0.0,) * padding),
        )
        if len(payload) != self.schema.serialized_size:
            raise AssertionError("encoded ArmJointState has an unexpected size")
        return payload
