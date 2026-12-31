"""Inspect the built release artifact, including the actual LFS content."""

import re
import sys
import tarfile
import zipfile
from pathlib import Path


def check(wheel: Path) -> None:
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        assert len(names) == len(set(names))
        assert all(name.startswith(("acetele/", "acetele-")) for name in names)
        assert all("node_modules" not in name and "third_party/" not in name for name in names)
        for license_file in ("LICENSE", "NOTICE", "THIRD_PARTY_NOTICES"):
            assert any(name.endswith(".dist-info/licenses/" + license_file) for name in names)
        entries = archive.read(next(n for n in names if n.endswith("entry_points.txt"))).decode()
        for group in ("acetele.inputs", "acetele.robots", "console_scripts"):
            assert "[" + group + "]" in entries
        assert "acetele/py.typed" in names
        assert len([n for n in names if n.endswith(".toml")]) == 4
        meshes = [n for n in names if n.endswith(".STL")]
        assert len(meshes) == 11 and all(archive.getinfo(n).file_size > 1024 for n in meshes), (
            "git lfs pull required"
        )
        for model in ("ace_leader", "ace_follower", "d1t_nano"):
            assert any(n.endswith("/" + model + "/" + model + ".urdf") for n in names)
        assert "acetele/adapters/px4/ArmJointState.msg" in names
        static = "acetele/apps/web/static"
        html = archive.read(static + "/index.html").decode()
        licenses = archive.read(static + "/THIRD_PARTY_LICENSES.md").decode()
        for dependency in (
            "@mantine/core",
            "@tabler/icons-react",
            "react",
            "react-resizable-panels",
            "three-viewport-gizmo",
            "uplot",
            "urdf-loader",
        ):
            assert f"## {dependency} - " in licenses, dependency
        assets = re.findall(r'(?:src|href)="(/assets/[^"]+)"', html)
        assert not re.search(r'(?:src|href)="(?!/assets/)', html)
        assert any(asset.endswith(".woff2") for asset in assets)
        assert assets and all(static + asset in names for asset in assets)
        assert {n for n in names if n.startswith(static + "/assets/")} == {
            static + asset for asset in assets
        }
        print(
            f"{wheel.name} verified with {len(meshes)} meshes and {len(assets)} local browser assets"
        )


def check_source(package: Path) -> None:
    """The source archive must support rebuilding the web UI and running examples."""
    required = {
        "README.md",
        "README.en.md",
        "docs/assets/acetele.svg",
        "docs/assets/python.svg",
        "docs/assets/ros.svg",
        "docs/assets/transport.svg",
        "docs/assets/license.svg",
        "docs/assets/workspace.webp",
        "docs/assets/workspace-joint.webp",
        "docs/assets/workspace-mobile.webp",
        "docs/assets/workspace-monitor.webp",
        "examples/custom_input/pyproject.toml",
        "examples/custom_input/example_input.py",
        "examples/custom_robot/pyproject.toml",
        "examples/custom_robot/example_arm.py",
        "examples/custom_robot/models/example_arm/example_arm.urdf",
        "frontend/package-lock.json",
        "frontend/src/main.tsx",
        "frontend/src/Inspector.tsx",
        "frontend/src/Jog.tsx",
        "frontend/src/JointPlot.tsx",
        "frontend/src/Readings.tsx",
        "frontend/src/Status.tsx",
        "frontend/src/Viewport.tsx",
        "frontend/src/Wheel.tsx",
        "frontend/src/annotations.ts",
        "frontend/src/connection.ts",
        "frontend/src/controls.css",
        "frontend/src/measurements.ts",
        "frontend/src/model.ts",
        "frontend/src/protocol.ts",
        "frontend/src/readings.css",
        "frontend/src/style.css",
        "frontend/src/viewer.ts",
        "frontend/index.html",
        "ros2/acetele_interfaces/msg/TeleopFrame.msg",
        "ros2/acetele_interfaces/srv/D1Control.srv",
        "ros2/acetele_bringup/launch/teleop.launch.py",
        "native/d1t_controller/controller.cpp",
        "native/d1t_controller/profiles/d1t_nano.json",
        "native/px4_bridge/manifest.json.in",
        "native/px4_bridge/src/publisher.c",
        "tests/integration/test_plugins.py",
    }
    with tarfile.open(package) as source:
        names = {name.partition("/")[2] for name in source.getnames()}
        assert required <= names, sorted(required - names)
        assert not any(
            set(Path(name).parts) & {"third_party", "node_modules", "build", "__pycache__"}
            for name in names
        )
    print(f"{package.name} verified with examples, frontend, ROS 2 and native sources")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
    if len(sys.argv) > 2:
        check_source(Path(sys.argv[2]))
