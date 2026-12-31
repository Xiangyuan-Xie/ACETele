"""A session has one role, one peer link and one local device."""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from math import isfinite
from pathlib import Path
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


def _reject_unknown(table: dict, keys: set[str], section: str) -> None:
    unknown = table.keys() - keys
    if unknown:
        raise ValueError(f"unknown keys in {section}: {', '.join(sorted(unknown))}")


def _positive(value: Any, key: str) -> None:
    if type(value) not in (int, float) or not isfinite(value) or value <= 0:
        raise ValueError(f"{key} must be finite and positive")


@dataclass(frozen=True)
class Config:
    role: str
    device: str
    transport: str = "zmq"
    mode: str = "joint"
    hz: float = 100
    deployment: str = "standalone"
    options: dict[str, Any] = field(default_factory=dict)
    link: dict[str, Any] = field(default_factory=dict)
    mapping: dict[str, float] = field(default_factory=dict)
    web: dict[str, Any] = field(default_factory=dict)
    px4: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.role not in ("leader", "follower") or self.mode not in ("joint", "ee_pose"):
            raise ValueError("invalid session.role or session.mode")
        if any(key.startswith("_") for key in self.options) or "mode" in self.options:
            raise ValueError("reserved device option, set the control mode in [session]")
        if not isinstance(self.device, str) or not self.device:
            raise ValueError("device name required")
        if self.transport not in ("zmq", "ros2"):
            raise ValueError("transport must be zmq or ros2")
        if self.deployment not in ("standalone", "px4_required"):
            raise ValueError("unknown session.deployment")
        if self.deployment == "px4_required" and self.role != "follower":
            raise ValueError("px4_required applies to followers only")
        if self.px4 and self.deployment != "px4_required":
            raise ValueError("[px4] requires deployment='px4_required'")
        _positive(self.hz, "session.hz")
        if not 20 <= self.hz <= 250:
            raise ValueError("session.hz must be in [20,250]")
        _reject_unknown(self.mapping, {"translation_scale", "rotation_scale"}, "mapping")
        if self.mapping and self.role != "follower":
            raise ValueError("set mapping on the follower only")
        for key, value in self.mapping.items():
            _positive(value, key)
        if self.role != "leader" and self.web:
            raise ValueError("the browser is only available on the leader")
        _reject_unknown(self.web, {"port", "model_dir", "camera", "camera_port"}, "web")
        for key in ("port", "camera_port"):
            if key in self.web and (
                type(self.web[key]) is not int or not 1 <= self.web[key] <= 65535
            ):
                raise ValueError(f"web.{key} must be in [1,65535]")
        if type(self.web.get("camera", False)) is not bool:
            raise ValueError("web.camera must be a boolean")
        if self.web.get("model_dir") and not Path(self.web["model_dir"]).is_dir():
            raise ValueError("web.model_dir must be a local model directory")
        if self.transport == "ros2":
            _reject_unknown(self.link, {"namespace"}, "ros2")
        else:
            _reject_unknown(
                self.link,
                {
                    "peer_host",
                    "bind_host",
                    "command_port",
                    "state_port",
                    "curve_secret_key",
                    "curve_peer_key",
                },
                "zmq",
            )
            if ("curve_secret_key" in self.link) != ("curve_peer_key" in self.link):
                raise ValueError("CURVE requires both local secret and peer key paths")

    @property
    def group(self) -> str:
        return "acetele.inputs" if self.role == "leader" else "acetele.robots"


def load_config(path: str | Path) -> Config:
    source = Path(path).expanduser().resolve()
    with source.open("rb") as stream:
        data = tomllib.load(stream)
    if not all(isinstance(table, dict) for table in data.values()):
        raise ValueError("configuration must consist of TOML tables")
    session = data.get("session", {})
    _reject_unknown(session, {"role", "transport", "mode", "hz", "deployment"}, "session")
    role = session.get("role")
    if role not in ("leader", "follower"):
        raise ValueError("set session.role to leader or follower")
    section, key = ("input", "type") if role == "leader" else ("robot", "model")
    transport = session.get("transport", "zmq")
    if transport not in ("zmq", "ros2"):
        raise ValueError("transport must be zmq or ros2")
    _reject_unknown(
        data, {"session", section, transport, "mapping", "web", "px4", "controller"}, "root"
    )
    options = data.get(section, {})
    device = options.pop(key, None)
    if not device:
        raise ValueError(f"set {section}.{key}")
    if "controller" in data:
        if role != "follower" or "controller" in options:
            raise ValueError("only a robot may have one controller")
        options["controller"] = data["controller"]
    for table in data.values():
        for k in (
            "config_path",
            "urdf_path",
            "model_dir",
            "curve_secret_key",
            "curve_peer_key",
            "prefix",
        ):
            if k in table:
                if not isinstance(table[k], str) or not table[k].strip():
                    raise ValueError(f"{k} must be a nonempty path")
                table[k] = str((source.parent / Path(table[k]).expanduser()).resolve())
    return Config(
        **session,
        device=device,
        options=options,
        link=data.get(transport, {}),
        mapping=data.get("mapping", {}),
        web=data.get("web", {}),
        px4=data.get("px4", {}),
    )
