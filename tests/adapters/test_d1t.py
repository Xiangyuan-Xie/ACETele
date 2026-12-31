"""Kinematic and local IPC tests. ACETELE_D1_TEST_HOST points only to the test CMake target."""

import json
import os
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from acetele.adapters.robots.d1t.robot import D1Nano, D1Robot
from acetele.config import load_config
from acetele.motion.mapping import Motion
from acetele.sdk import InputFrame, Jog, Pose, RobotCommand, RobotState
from acetele.sdk.testing import check_adapter

ROOT = Path(__file__).resolve().parents[2]
OPTIONS = load_config(ROOT / "examples/d1t/nano.toml").options


def test_nano_model_and_gripper():
    arm = D1Nano(OPTIONS)
    info = check_adapter(arm)
    assert info.name == "D1-T Nano"
    assert info.joint_names == ("Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
    assert info.translation_axes == ("x", "z")
    assert info.rotation_axes == ("roll", "pitch")
    assert [(j.name, j.opened, j.closed) for j in info.gripper_joints] == [
        ("Joint_L", 0, 0.033),
        ("Joint_R", 0, 0.033),
    ]
    motion = Motion(info, arm.urdf_path)
    state = motion.measured(RobotState((0.0,) * 5, gripper=0))
    assert state.pose.frame == "Empty_Link1"
    assert state.pose.position == pytest.approx((0.28238, -0.000478, 0.3681532))
    assert motion.map(InputFrame(pose=Pose((0, 0, 0))), state, 1).positions == pytest.approx(
        state.positions
    )
    assert motion.pose_map.map(Pose((0.1, 0.5, -0.1)), state.pose).position == pytest.approx(
        np.asarray(state.pose.position) + [0.025, 0, -0.025]
    )
    for axis in ("y", "yaw"):
        with pytest.raises(ValueError):
            Jog("ee_pose", axis, 1).check(info)


def _six_axis_model(tmp_path):
    """Topology fixture only. No stock manufacturer geometry is redistributed."""
    tree = ET.parse(D1Nano(OPTIONS).urdf_path)
    root = tree.getroot()
    ET.SubElement(root, "link", name="base")
    base = ET.SubElement(root, "joint", name="J0", type="revolute")
    ET.SubElement(base, "axis", xyz="0 0 1")
    ET.SubElement(base, "parent", link="base")
    ET.SubElement(base, "child", link="Empty_Link1")
    ET.SubElement(base, "limit", lower="-1", upper="1", velocity="1", effort="1")
    for i in range(1, 6):
        root.find(f"joint[@name='Joint{i + 1}']").set("name", f"J{i}")
    path = tmp_path / "fixture.urdf"
    tree.write(path)
    return path


def test_local_six_axis_profile(tmp_path):
    with pytest.raises(ValueError, match="six-axis"):
        D1Robot(OPTIONS)
    path = _six_axis_model(tmp_path)
    robot = D1Robot({**OPTIONS, "urdf_path": path, "tool_frame": "Empty_Link6"})
    info = check_adapter(robot)
    assert info.name == "D1-T" and info.joint_names == tuple(f"J{j}" for j in range(6))
    assert info.translation_axes == ("x", "y", "z")
    assert info.rotation_axes == ("roll", "pitch", "yaw")
    assert Motion(info, path).kinematics.root_frame == "base"


@pytest.mark.skipif(
    not os.environ.get("ACETELE_D1_TEST_HOST"), reason="requires the native IPC test target"
)
@pytest.mark.parametrize("model", ["d1t", "d1t_nano"])
def test_native_ipc(tmp_path, model):
    host = Path(os.environ["ACETELE_D1_TEST_HOST"])
    assert host.name == "d1_ipc_test_host"
    path = tmp_path / "profile.json"
    template = ROOT / "native/d1t_controller/profiles" / f"{model}.json"
    config = json.loads(template.read_text())
    result = subprocess.run([str(host), str(template), "--check"], capture_output=True)
    assert result.returncode != 0 and b"verify servo mapping" in result.stderr
    endpoint = "ipc://" + str(tmp_path / "ipc")
    options = {"controller": dict(transport="ipc", endpoint=endpoint)}
    if model == "d1t_nano":
        robot = D1Nano(options)
    else:
        robot = D1Robot(
            {**options, "urdf_path": _six_axis_model(tmp_path), "tool_frame": "Empty_Link6"}
        )
        for joint, limits in zip(config["joints"], robot.describe().limits, strict=True):
            joint["limits"] = limits
    count = len(robot.describe().joint_names)
    config.update(confirmed=True, partial_updates_verified=True)
    config["gripper"].update(open_deg=0, closed_deg=30)
    config["joints"][0].update(sign=-1, zero_deg=5)
    path.write_text(json.dumps(config))
    check = subprocess.run([str(host), str(path), "--check"], check=True, capture_output=True)
    assert f"{model} ({count} arm joints)".encode() in check.stdout
    process = subprocess.Popen([str(host), str(path), "--ipc", endpoint])
    try:
        robot.connect()
        assert robot.read().positions == pytest.approx((np.deg2rad(5),) + (0,) * (count - 1))
        robot.enable()
        robot.hold()
        robot.write(RobotCommand(gripper=0.7))
        assert robot.read().gripper == pytest.approx(0.7)
        robot.enable()
        command = RobotCommand(tuple(i * 0.01 for i in range(1, count + 1)))
        robot.write(command)
        state = robot.read()
        assert state.positions == pytest.approx(command.positions)
        assert state.gripper == pytest.approx(0.7)
        time.sleep(0.13)
        with pytest.raises(RuntimeError, match="generation"):
            robot.write(command)
        robot.hold()
        robot.stop()
        with pytest.raises(RuntimeError, match="latched"):
            robot.enable()
    finally:
        try:
            robot.close()
        finally:
            process.terminate()
            assert process.wait(timeout=3) == 0
