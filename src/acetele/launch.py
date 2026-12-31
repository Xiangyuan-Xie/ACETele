"""Discover installed adapters, check capabilities, and compose one local role."""

from __future__ import annotations

from contextlib import ExitStack
from pathlib import Path
from threading import Event

from .config import Config
from .motion.mapping import Motion
from .sdk import InputInfo, RobotInfo
from .teleop import run_follower, run_leader
from .transport.protocol import Link, Peer
from .transport.worker import DeviceWorker


def _link(config: Config) -> Link:
    if config.transport == "ros2":
        from .transport.ros2.peer import RosPeer

        peer: Peer = RosPeer(config.role, **config.link)
    else:
        from .transport.zmq.options import CurveCredentials, PeerRole, ZmqTeleopOptions
        from .transport.zmq.peer import ZmqPeer

        settings = dict(config.link)
        if "curve_secret_key" in settings:
            settings["curve"] = CurveCredentials(
                Path(settings.pop("curve_secret_key")), Path(settings.pop("curve_peer_key"))
            )
        settings.setdefault("bind_host", "127.0.0.1")
        settings.setdefault("peer_host", "127.0.0.1")
        peer = ZmqPeer(ZmqTeleopOptions(PeerRole(config.role), **settings))
    return Link(peer, leader=config.role == "leader")


def _prepare(config: Config, stack: ExitStack, *, web: bool = False):
    if web and config.role != "leader":
        raise ValueError("only the leader can host a web UI")
    options = dict(config.options)
    if config.role == "leader":
        if config.device == "web":
            if options:
                raise ValueError("set browser options in [web], not [input]")
            options = _web_options(config)
        options["mode"] = config.mode
    if config.deployment == "px4_required":
        options["_px4"] = {**config.px4, "transport": config.transport}
    device = DeviceWorker(config.group, config.device, options)
    stack.callback(device.close)
    info = device.info
    if config.mode not in info.control_modes:
        raise ValueError(f"{info.name} does not support {config.mode}")
    motion = None
    if isinstance(info, RobotInfo):
        motion = Motion(info, device.urdf_path, hz=config.hz, **config.mapping)
    return device, motion, _link(config)


def _web_options(config: Config) -> dict:
    return {
        **config.web,
        "transport": config.transport,
        "link": config.link,
        "hz": config.hz,
        "source": config.device,
    }


def check(config: Config) -> tuple[RobotInfo | InputInfo, tuple[str, ...]]:
    """Offline preflight. Never starts a server, opens a device, or initializes ROS."""
    with ExitStack() as stack:
        device, _, _ = _prepare(config, stack)
        return device.info, device.preflight_notes


def run(config: Config, *, web: bool = False, stop: Event | None = None) -> None:
    """Run until a stop, a failure, or cancellation. Always close in reverse order."""
    stop = stop or Event()
    if stop.is_set():
        return
    with ExitStack() as stack:
        device, motion, link = _prepare(config, stack, web=web)
        monitor = None
        if web and config.device != "web":
            from .apps.web.server import Monitor

            view = Monitor(_web_options(config))
            stack.callback(view.close)
            monitor = view.update
        stack.callback(link.peer.close)
        link.peer.open()
        if stop.is_set():
            return
        device.connect()
        if stop.is_set():
            return
        if config.role == "leader":
            run_leader(device, link, stop, mode=config.mode, hz=config.hz, monitor=monitor)
        else:
            assert motion is not None
            run_follower(device, link, stop, motion, mode=config.mode, hz=config.hz)
