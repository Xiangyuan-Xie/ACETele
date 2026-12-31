"""Command line entry point. Optional dependencies are imported by the selected task."""

from __future__ import annotations

import argparse
import json
import signal
from dataclasses import asdict
from pathlib import Path
from threading import Event

from acetele import __version__
from acetele.config import Config, load_config
from acetele.sdk import RobotInfo
from acetele.transport.worker import available


def parser() -> argparse.ArgumentParser:
    cli = argparse.ArgumentParser(prog="acetele", description="Robot teleoperation")
    cli.add_argument("--version", action="version", version=__version__)
    commands = cli.add_subparsers(required=True, dest="command")
    commands.add_parser(
        "list", help="list installed device entry points without loading their SDKs"
    )
    for name, help_text in (
        ("check", "validate a session offline, without opening devices"),
        ("run", "start a leader or follower session (may enable hardware)"),
    ):
        task = commands.add_parser(name, help=help_text)
        task.add_argument("--config", required=True, type=Path)
        if name == "run":
            task.add_argument(
                "--web", action="store_true", help="enable the leader-side browser monitor"
            )
        else:
            task.add_argument("--json", action="store_true", help="emit JSON capabilities")
    keys = commands.add_parser("keygen", help="create a local ZeroMQ CURVE certificate pair")
    keys.add_argument("--directory", type=Path, required=True)
    keys.add_argument("--name", required=True)
    calibration = commands.add_parser("calibrate", help="review FEETECH Home calibration locally")
    calibration.add_argument("--config", type=Path, required=True, help="ACE hardware TOML")
    commands.add_parser("cameras", help="enumerate local RealSense devices")
    camera = commands.add_parser("camera", help="publish front/wrist RGB-D previews")
    camera.add_argument("--front-serial", required=True)
    camera.add_argument("--wrist-serial", required=True)
    camera.add_argument("--bind-host", default="127.0.0.1")
    camera.add_argument("--camera-port", type=int, default=5562)
    camera.add_argument("--curve-secret-key", type=Path)
    camera.add_argument("--curve-peer-key", type=Path)
    commands.add_parser("record", help="ROS bag recorder, accepts --ros-args")
    return cli


def _check(config: Config, *, as_json: bool) -> None:
    from acetele.launch import check

    info, notes = check(config)
    session = {
        k: getattr(config, k) for k in ("role", "device", "mode", "transport", "hz", "deployment")
    }
    if as_json:
        print(
            json.dumps(
                dict(session=session, capabilities=asdict(info), notes=notes), ensure_ascii=False
            )
        )
        return
    print(f"Offline check passed for {config.device} ({info.name})")
    print(
        f"  {config.role} / {config.mode} / {config.transport} / {config.hz:g} Hz / {config.deployment}"
    )
    if isinstance(info, RobotInfo):
        print("  Arm joints:", ", ".join(info.joint_names))
        if info.tool_frame:
            print("  TCP:", info.tool_frame)
    for note in notes:
        print(f"  {note}")


def main(argv: list[str] | None = None) -> int:
    cli = parser()
    args, rest = cli.parse_known_args(argv)
    if rest and args.command != "record":
        cli.error("unrecognized arguments: " + " ".join(rest))
    try:
        if args.command == "list":
            for kind in ("robots", "inputs"):
                print(kind, *available(f"acetele.{kind}"))
        elif args.command == "keygen":
            from acetele.transport.zmq.security import generate_curve_certificates

            public, secret = generate_curve_certificates(args.directory, args.name)
            print(f"Public certificate: {public}\nPrivate certificate (keep local): {secret}")
        elif args.command == "calibrate":
            from acetele.adapters.robots.ace.calibration import confirm_home

            confirm_home(args.config)
        elif args.command == "record":
            from acetele.apps.recorder import main as record

            record(rest)
        elif args.command in ("camera", "cameras"):
            from acetele.apps.camera.cli import camera_main

            camera_main(args)
        else:
            config = load_config(args.config)
            if args.command == "check":
                _check(config, as_json=args.json)
            else:
                from acetele.launch import run

                end = Event()
                for signum in (signal.SIGINT, signal.SIGTERM):
                    signal.signal(signum, lambda *_: end.set())
                run(config, web=args.web, stop=end)
    except (ImportError, RuntimeError, ValueError, OSError) as error:
        cli.exit(1, f"acetele: {error}\n")
    return 0
