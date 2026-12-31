"""Authorization, freshness and operator input on the leader. No device I/O."""

import time
from dataclasses import replace

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from acetele.apps.web.controls import Controls
from acetele.apps.web.server import create_app, model_file
from acetele.sdk import Feedback, Jog, RobotInfo, RobotState
from acetele.session import JOG_NS, NETWORK_NS

INFO = RobotInfo("Arm", ("elbow",), ((-1.0, 1.0),), (1.0,), (2.0,), has_gripper=True)
SAMPLE = Feedback(INFO, RobotState((0.2,), gripper=0.25), "hold", 2**59 + 1)


def cmd(controls, **extra):
    status = controls.snapshot("a")
    return dict(
        {
            "op": "jog",
            "lease": status["lease"],
            "pulse": status["pulse"],
            "space": "joint",
            "axis": "elbow",
            "direction": 1,
        },
        **extra,
    )


@pytest.fixture
def ui():
    now = [100_000_000_000]
    controls = Controls(manual=True, clock=lambda: now[0])
    controls.observe(SAMPLE)
    controls.command("a", {"op": "claim"})
    return controls, now


def test_explicit_claim_manual_mode_only():
    for manual in (True, False):
        controls = Controls(manual=manual)
        controls.command("a", {"op": "claim"})
        assert not controls.snapshot("a")["owner"]
        controls.observe(SAMPLE)
        controls.command("a", cmd(controls))
        assert controls.read() is None
        controls.command("a", {"op": "claim"})
        assert controls.snapshot("a")["owner"] == manual
        if not manual:
            controls.command("a", {"op": "stop"})
            assert controls.read() is None


def test_only_owner_can_jog_and_ownership_is_not_transferred(ui):
    controls, _ = ui
    controls.command("b", {"op": "claim"})
    assert controls.snapshot("b")["occupied"] and not controls.snapshot("b")["lease"]
    controls.command("b", cmd(controls))
    controls.release("b")
    assert controls.read() is None
    assert controls.snapshot("a")["owner"]
    controls.command("a", cmd(controls))
    assert controls.read().jog == Jog("joint", "elbow", 1)
    assert controls.read() is None
    controls.release("a")
    assert controls.read().action == "hold"
    assert not controls.snapshot("b")["owner"]


def test_release_and_expiry_invalidate_in_flight_repeat(ui):
    controls, now = ui
    old = cmd(controls)
    controls.command("a", old)
    controls.command("a", {"op": "hold"})
    assert controls.read().action == "hold"
    assert controls.snapshot("a")["owner"]
    controls.command("a", old)
    assert controls.read() is None
    controls.command("a", cmd(controls))
    now[0] += JOG_NS
    assert controls.read().action == "hold"
    assert not controls.snapshot("a")["owner"]
    controls.command("a", {"op": "claim"})
    controls.command("a", cmd(controls, pulse=old["pulse"]))
    assert controls.read().action == "hold"


def test_feedback_loss_and_peer_epoch_revoke_active_press(ui):
    controls, now = ui
    controls.command("a", cmd(controls))
    controls.observe(replace(SAMPLE, epoch=2))
    assert controls.read().action == "hold"
    controls.command("b", {"op": "claim"})
    now[0] += NETWORK_NS
    controls.observe(SAMPLE)
    assert not controls.snapshot("b")["owner"]


def test_invalid_axis_and_stop_latch(ui):
    controls, _ = ui
    controls.command("a", cmd(controls, axis="wrist"))
    assert controls.read().action == "hold"
    controls.command("a", {"op": "claim"})
    controls.command("a", cmd(controls))
    controls.command("b", {"op": "stop"})
    controls.release()
    assert controls.read().action == "stop"
    controls.command("a", {"op": "claim"})
    assert not controls.snapshot("a")["owner"]


def test_same_origin_and_explicit_browser_protocol(tmp_path):
    controls = Controls(manual=True)
    controls.observe(SAMPLE)
    base = "http://127.0.0.1:8080"
    with TestClient(create_app(controls, {}), base_url=base) as client:
        assert client.get("/").status_code == 200
        assert client.get("/", headers={"host": "untrusted.invalid:8080"}).status_code == 403
        assert client.get("/api/session").status_code == 403
        response = client.get("/api/session", headers={"X-ACETele-UI": "1"})
        assert response.headers["cache-control"] == "no-store"
        token = response.json()["token"]
        for origin, secret in (("https://untrusted.invalid", token), (base, "bad")):
            with (
                pytest.raises(WebSocketDisconnect),
                client.websocket_connect(
                    "ws://127.0.0.1:8080/live",
                    headers={"origin": origin},
                    subprotocols=["acetele", secret],
                ),
            ):
                pass
        with client.websocket_connect(
            "ws://127.0.0.1:8080/live", headers={"origin": base}, subprotocols=["acetele", token]
        ) as ws:
            initial = ws.receive_json()
            assert initial["feedback"]["epoch"] == str(SAMPLE.epoch)
            ws.send_json({"op": "claim"})
            status = ws.receive_json()
            assert status["owner"]
            ws.send_json(
                {
                    "op": "jog",
                    "lease": status["lease"],
                    "pulse": status["pulse"],
                    "space": "joint",
                    "axis": "elbow",
                    "direction": 1,
                }
            )
            deadline = time.monotonic() + 0.2
            while (frame := controls.read()) is None and time.monotonic() < deadline:
                time.sleep(0.002)
            assert frame.jog.axis == "elbow"
        assert controls.read().action == "hold"


def test_model_assets_are_scoped_to_one_folder(tmp_path):
    from fastapi import HTTPException

    assert model_file("ace_follower", "meshes/link_1.STL").stat().st_size > 1000
    assert model_file("d1t_nano", "d1t_nano.urdf").is_file()
    folder = tmp_path / "custom"
    folder.mkdir()
    (folder / "custom.urdf").write_text("<robot/>")
    (tmp_path / "hidden.stl").touch()
    (folder / "leak.stl").symlink_to(tmp_path / "hidden.stl")
    assert model_file("custom", "custom.urdf", str(tmp_path)).is_file()
    for model, res in [
        ("../", "hidden.stl"),
        ("custom", "../hidden.stl"),
        ("custom", "leak.stl"),
        ("custom", "credentials.toml"),
    ]:
        with pytest.raises(HTTPException):
            model_file(model, res, str(tmp_path))


def test_device_replacement_revokes_owner_and_missing_hand_feedback_prevents_motion(ui):
    controls, _ = ui
    sample = replace(SAMPLE, info=replace(INFO, hand_names=("thumb",)))
    controls.observe(sample)
    assert not controls.snapshot("a")["owner"]
    assert controls.read().action == "hold"
    controls.command("a", {"op": "claim"})
    controls.command("a", cmd(controls, space="hand", axis="thumb"))
    assert not controls.snapshot("a")["owner"]
    assert controls.read().action == "hold"
