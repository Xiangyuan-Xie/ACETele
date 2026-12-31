"""Run two installed entry point distributions in isolated processes on loopback."""

import json
import os
import signal
import socket
import subprocess
import sys
import time
from contextlib import contextmanager
from importlib.metadata import entry_points
from pathlib import Path
from urllib.request import Request, urlopen

import pytest

pytestmark = pytest.mark.skipif(
    not (
        entry_points(group="acetele.robots", name="example_arm")
        and entry_points(group="acetele.inputs", name="example_input")
    ),
    reason="install examples/custom_robot and examples/custom_input for loopback tests",
)


def _ports():
    sockets = [socket.socket() for _ in range(3)]
    try:
        for s in sockets:
            s.bind(("127.0.0.1", 0))
        return [s.getsockname()[1] for s in sockets]
    finally:
        for s in sockets:
            s.close()


@contextmanager
def _role(directory, filename, *args):
    process = subprocess.Popen(
        [sys.executable, "-I", "-m", "acetele", "run", "--config", filename, *args],
        cwd=directory,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=12)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            pytest.fail(f"unresponsive role {filename}: {output}")
        assert process.returncode == 0, output


def _wait(test, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = test()
        if result:
            return result
        time.sleep(0.035)
    pytest.fail("loopback condition timed out")


@contextmanager
def _pair(directory: Path, *, manual: bool, model_dir: Path | None = None):
    a, b, web = _ports()
    link = f"\n[zmq]\ncommand_port={a}\nstate_port={b}\n"
    source = "web" if manual else "example_input"
    trace = directory / "fixture.log"
    (directory / "follower.toml").write_text(
        '[session]\nrole="follower"\n[robot]\nmodel="example_arm"\ntrace="fixture.log"\n' + link
    )
    models = f"model_dir={json.dumps(str(model_dir))}\n" if model_dir else ""
    (directory / "leader.toml").write_text(
        f'[session]\nrole="leader"\n[input]\ntype="{source}"\n[web]\nport={web}\n' + models + link
    )
    base = f"127.0.0.1:{web}"

    def session():
        request = Request(f"http://{base}/api/session", headers={"X-ACETele-UI": "1"})
        try:
            with urlopen(request, timeout=0.4) as response:
                return json.load(response)
        except OSError:
            return None

    with (
        _role(directory, "follower.toml") as robot,
        _role(directory, "leader.toml", "--web") as leader,
    ):
        yield robot, leader, trace, base, _wait(session)


def test_two_external_plugins_and_readonly_monitor(tmp_path):
    with _pair(tmp_path, manual=False) as (robot, leader, trace, _, settings):
        assert settings["manual"] is False
        assert settings["source"] == "example_input"
        _wait(lambda: trace.exists() and "0.2 -0.1 0.6" in trace.read_text())
        rows = trace.read_text().splitlines()
        assert len(rows) > 10
        q = [float(x) for x in rows[0].split()]
        assert 0 < q[0] < 0.001 and -0.001 < q[1] < 0 and q[2] == 0.6
        assert robot.poll() is None and leader.poll() is None


def test_worker_will_not_apply_a_first_command_from_an_expired_measurement(tmp_path):
    from acetele.sdk import RobotCommand
    from acetele.transport.worker import DeviceWorker

    trace = tmp_path / "out.log"
    worker = DeviceWorker("acetele.robots", "example_arm", {"trace": str(trace)})
    try:
        worker.connect()
        worker.read()
        worker.enable()
        time.sleep(0.12)
        with pytest.raises(RuntimeError, match="measurement expired"):
            worker.write(RobotCommand(positions=(0.1, 0)))
    finally:
        worker.close()
    assert not trace.exists()


def test_manual_web_input_holds_and_stops_the_external_robot(tmp_path):
    from websockets.sync.client import connect

    with _pair(tmp_path, manual=True) as (robot, leader, trace, base, settings):
        assert settings["manual"]
        with connect(
            f"ws://{base}/live",
            origin=f"http://{base}",
            subprotocols=["acetele", settings["token"]],
            close_timeout=2,
        ) as ws:

            def state():
                return json.loads(ws.recv(timeout=3))

            def send(op, **fields):
                ws.send(json.dumps(dict(op=op, **fields)))

            _wait(lambda: state()["live"])
            assert not trace.exists()
            send("claim")
            _wait(lambda: state()["owner"])
            for _ in range(12):
                status = state()
                assert status["owner"]
                send(
                    "jog",
                    lease=status["lease"],
                    pulse=status["pulse"],
                    space="joint",
                    axis="base",
                    direction=1,
                )
            _wait(lambda: trace.exists() and len(trace.read_text().splitlines()) >= 3)
            send("hold")
            _wait(lambda: state()["feedback"]["phase"] == "hold")
            previous = trace.read_text()
            time.sleep(0.2)
            assert trace.read_text() == previous
            assert float(previous.splitlines()[-1].split()[0]) > 0
            send("stop")
        _wait(lambda: robot.poll() is not None and leader.poll() is not None, timeout=10)


@pytest.mark.skipif(os.getenv("ACETELE_BROWSER_TESTS") != "1", reason="opt-in Chromium test")
def test_browser_jogs_a_separately_installed_arm(tmp_path):
    """Exercise the full input -> transport -> plugin -> measured feedback path."""
    from playwright.sync_api import expect, sync_playwright

    models = Path(__file__).resolve().parents[2] / "examples/custom_robot/models"
    with _pair(tmp_path, manual=True, model_dir=models) as (robot, leader, trace, base, _):
        with sync_playwright() as p:
            browser = p.chromium.launch(
                args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"]
            )
            page = browser.new_page()
            page.goto(f"http://{base}/", wait_until="domcontentloaded")
            expect(page.locator("#model")).to_have_text("Example Arm")
            expect(page.locator("#load")).to_be_hidden(timeout=12000)
            expect(page.locator(".trends > div")).to_have_count(3)
            expect(page.locator("#panel")).to_have_count(0)
            page.locator("#claim").click()
            expect(page.locator("#ee_pose, #joint, .jog")).to_have_count(0)
            expect(page.locator("#rows .axis-row")).to_have_count(3)
            page.locator(".view-trigger").click()
            page.get_by_text("操作说明", exact=True).click()
            expect(page.locator(".help")).to_contain_text("选择关节")
            expect(page.locator(".help")).not_to_contain_text("轮盘")
            page.keyboard.press("Escape")
            page.get_by_role("radio", name="base", exact=True).check()
            joint = page.get_by_role("button", name="增大 base 的角度", exact=True)
            expect(joint).to_be_enabled()
            assert not trace.exists()
            joint.hover()
            page.mouse.down()
            reading = page.locator("#rows .axis-row b").first
            expect(reading).not_to_have_text("0.0°")
            page.mouse.up()
            expect(page.locator("#phase")).to_have_text("保持中")
            last = trace.read_text()
            assert float(last.splitlines()[-1].split()[0]) > 0
            page.wait_for_timeout(180)
            assert trace.read_text() == last
            page.locator("#stop").click()
            _wait(lambda: robot.poll() is not None and leader.poll() is not None)
            browser.close()
