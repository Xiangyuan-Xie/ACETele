"""Exercise the packaged UI and real WebSocket server with hardware-free feedback."""

import json
import math
import os
import socket
import time
from dataclasses import replace
from pathlib import Path
from queue import Queue
from threading import Event, Thread

import pytest

from acetele.adapters.robots.ace.robot import AceRobot
from acetele.adapters.robots.d1t.robot import D1Nano
from acetele.apps.web.controls import Controls
from acetele.apps.web.server import Server
from acetele.motion.mapping import Motion
from acetele.sdk import Feedback, Jog, RobotCommand, RobotState

pytestmark = pytest.mark.skipif(
    os.getenv("ACETELE_BROWSER_TESTS") != "1", reason="opt-in Chromium test"
)


def _sample(arm, positions, offset):
    info = arm.describe()
    state = Motion(info, arm.urdf_path).measured(RobotState(positions, gripper=0.32))
    target = RobotCommand(positions=tuple(a + b for a, b in zip(positions, offset)), gripper=0.5)
    return Feedback(info, state, "hold", 8517606, target=target)


@pytest.fixture(scope="module")
def nano():
    return _sample(
        D1Nano({"controller": dict(transport="ipc", endpoint="ipc:///tmp/unopened.sock")}),
        tuple(map(math.radians, (12.8, 14.6, -21.6, -17.8, 38.4))),
        (0.05, 0.07, 0, 0.1, 0.2),
    )


@pytest.fixture(scope="module")
def engine():
    from playwright.sync_api import sync_playwright

    with sync_playwright() as p:
        yield p.chromium


@pytest.fixture(scope="module")
def chromium(engine):
    with engine.launch(args=["--enable-unsafe-swiftshader", "--use-angle=swiftshader"]) as browser:
        yield browser


class Workspace:
    """Serve fresh samples independently from browser input and rendering."""

    def __init__(self, page, output, manual=True):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        self.url = f"http://127.0.0.1:{port}"
        self.settings = dict(
            port=port,
            transport="zmq" if manual else "ros2",
            source="web" if manual else "xr",
            camera=not manual,
        )
        self.controls = Controls(manual=manual)
        self.page = page
        self.output = output
        self.sent = []
        self.errors = []
        self.current = None
        self.events = Queue()
        self.done = Event()
        page.on("pageerror", lambda err: self.errors.append(str(err)))
        page.on(
            "websocket",
            lambda ws: ws.on("framesent", lambda msg: self.sent.append(json.loads(msg))),
        )
        self.connect()
        self.thread = Thread(target=self.sample)
        self.thread.start()

    def connect(self):
        self.server = Server(self.controls, self.settings)
        self.server.start()

    def open(self, feedback=None):
        self.current = feedback
        self.page.goto(self.url, wait_until="domcontentloaded")
        self.page.locator("#model" if feedback else "#connection").wait_for()

    def sample(self):
        while not self.done.wait(0.01):
            if current := self.current:
                state = replace(current.state, sampled_ns=time.monotonic_ns())
                self.controls.observe(replace(current, state=state))
            if frame := self.controls.read():
                self.events.put(frame)

    def action(self, name):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            frame = self.events.get(timeout=2)
            if frame.action == name:
                return frame
        pytest.fail(f"waiting for {name}, last messages {self.sent[-3:]}")

    def capture(self, filename):
        self.output.mkdir(parents=True, exist_ok=True)
        self.page.screenshot(path=self.output / filename, full_page=True, animations="disabled")

    def close(self):
        self.page.close()
        self.done.set()
        self.thread.join()
        self.server.close()
        assert not self.errors


@pytest.fixture
def ui(chromium, tmp_path):
    page = chromium.new_page(
        viewport={"width": 1440, "height": 900}, locale="zh-CN", has_touch=True
    )
    ui = Workspace(page, Path(os.environ.get("ACETELE_SCREENSHOTS", tmp_path)))
    try:
        yield ui
    finally:
        ui.close()


def _resize(page, label, dx=0, dy=0):
    handle = page.get_by_role("separator", name=label)
    rect = handle.bounding_box()
    assert rect and rect["width"] > 0 and rect["height"] > 0
    x, y = rect["x"] + rect["width"] / 2, rect["y"] + rect["height"] / 2
    page.mouse.move(x, y)
    page.mouse.down()
    page.mouse.move(x + dx, y + dy, steps=5)
    page.mouse.up()


def test_model_plot_and_resizable_panels(ui, nano):
    from playwright.sync_api import expect

    page = ui.page
    ui.open()
    expect(page.locator("#claim")).to_be_disabled()
    expect(page.locator("#load")).to_be_hidden(timeout=15000)
    expect(page.locator("#measured")).to_have_text("模型预览")
    expect(page.locator(".uplot, #panel")).to_have_count(0)
    ui.capture("preview.png")

    ui.current = nano
    expect(page.locator("#model")).to_have_text("D1-T Nano")
    expect(page.locator("#load")).to_be_hidden(timeout=15000)
    expect(page.locator(".trends svg")).to_have_count(6)
    expect(page.locator("#coordinates b").first).to_have_text("336.3 mm")
    page.locator("#viewer").press("Shift+ArrowRight")
    page.locator(".view-trigger").click()
    expect(page.locator("#transport")).to_have_text("ZeroMQ")
    expect(page.locator("#grid")).to_be_checked()
    page.locator("#grid").uncheck()
    page.locator("#axes").check()
    expect(page.locator("#overlay")).not_to_be_checked()
    page.locator("#overlay").check()
    expect(page.locator(".target-key")).to_be_visible()
    page.locator("#reset").click()
    expect(page.locator(".view-menu")).to_be_hidden()
    page.locator(".view-trigger").click()
    page.get_by_text("操作说明", exact=True).click()
    expect(page.locator(".help")).to_contain_text("Esc")
    expect(page.locator(".touch-help")).to_be_visible()
    expect(page.locator(".help")).to_contain_text("轮盘")
    page.keyboard.press("Escape")
    expect(page.locator(".view-menu")).to_be_hidden()
    assert not ui.sent

    page.locator("#claim").click()
    panel = page.locator("#panel")
    expect(panel).to_be_visible()
    expect(page.locator(".jog, .uplot")).to_have_count(0)
    page.get_by_role("radio", name="Joint3").check()
    page.get_by_role("button", name="展开关节曲线").click()
    expect(page.locator(".uplot canvas")).to_be_visible()
    expect(page.locator(".u-legend .u-label")).to_have_text(list(nano.info.joint_names))
    page.get_by_label("曲线时间范围").select_option("5")
    series = page.locator(".u-legend").get_by_role("button").first
    series.click()
    expect(page.locator(".u-legend .u-off")).to_have_count(1)
    expect(series).to_have_attribute("aria-pressed", "false")
    series.press("Enter")
    expect(series).to_have_attribute("aria-pressed", "true")
    expect(page.locator(".u-legend .u-off")).to_have_count(0)
    expect(page.get_by_role("radio", name="Joint3")).to_be_checked()
    plot = page.locator("#history")
    width = panel.bounding_box()["width"]
    height = plot.bounding_box()["height"]
    _resize(page, "调整控制面板宽度", dx=-48)
    _resize(page, "调整曲线高度", dy=-48)
    assert panel.bounding_box()["width"] > width + 20
    assert plot.bounding_box()["height"] > height + 20
    ui.capture("plot.png")

    # A known robot should load directly. Layout is persistent, control is not.
    page.reload(wait_until="domcontentloaded")
    expect(page.locator("#model")).to_have_text("D1-T Nano")
    expect(page.locator("#load")).to_be_hidden()
    expect(page.locator("#panel, #history")).to_have_count(0)
    page.locator("#claim").click()
    page.get_by_role("button", name="展开关节曲线").click()
    expect(plot).to_be_visible()
    assert panel.bounding_box()["width"] > width + 20
    assert plot.bounding_box()["height"] > height + 20
    assert not page.evaluate(
        "performance.getEntriesByType('resource').some(r => r.name.includes('/ace_follower/'))"
    )
    page.get_by_role("button", name="收起关节曲线").click()
    expect(plot).to_have_count(0)


def test_shared_jog_buttons_and_motion_boundaries(ui, nano):
    from playwright.sync_api import expect

    page = ui.page
    ui.open(nano)
    expect(page.locator("#load")).to_be_hidden()
    ui.controls.command("another-window", {"op": "claim"})
    expect(page.locator("#phase")).to_have_text("其他窗口已获取控制权")
    expect(page.locator("#claim, #panel")).to_have_count(0)
    expect(page.locator("#stop")).to_be_enabled()
    ui.controls.release("another-window")
    ui.action("hold")

    page.locator("#claim").click()
    expect(page.locator("#rows .axis-row")).to_have_count(6)
    expect(page.locator(".jog")).to_have_count(0)
    expect(page.locator("#hold")).to_be_disabled()
    page.get_by_role("radio", name="Joint3").check()
    expect(page.locator(".jog")).to_have_count(2)
    assert [e["op"] for e in ui.sent] == ["claim"]
    ui.capture("workspace.png")

    plus = page.get_by_role("button", name="增大 Joint3 的角度")
    plus.hover()
    page.mouse.down()
    assert ui.action("track").jog == Jog("joint", "Joint3", 1)
    expect(plus).to_have_attribute("data-pressed", "true")
    expect(page.locator("#phase")).to_have_text("点动中")
    page.mouse.up()
    ui.action("hold")
    expect(page.get_by_role("radio", name="Joint3")).to_be_checked()
    expect(page.locator("#hold")).to_be_disabled()

    page.get_by_role("radio", name="夹爪闭合度").check()
    page.locator("#speed").get_by_text("微调 0.25×").click()
    page.get_by_role("button", name="张开夹爪").focus()
    page.keyboard.down("Space")
    assert ui.action("track").jog == Jog("gripper", "gripper", -0.25)
    page.keyboard.press("Escape")
    ui.action("hold")
    page.keyboard.up("Space")
    page.get_by_role("button", name="闭合夹爪").focus()
    page.keyboard.down("Enter")
    assert ui.action("track").jog == Jog("gripper", "gripper", 0.25)
    page.keyboard.press("Tab")
    ui.action("hold")
    page.keyboard.up("Enter")
    page.locator("#claim").click()
    expect(page.locator("#panel")).to_have_count(0)
    expect(page.locator("#claim")).to_have_text("获取控制权")
    expect(page.locator(".claim-hint")).to_contain_text("重新获取控制权")
    page.locator("#claim").click()
    expect(page.locator(".selection-prompt")).to_be_visible()
    expect(page.locator("#rows :checked,.jog")).to_have_count(0)


def test_wheel_direction_gaps_and_touch(ui, nano):
    from playwright.sync_api import expect

    page = ui.page
    ui.open(nano)
    expect(page.locator("#load")).to_be_hidden()
    page.locator("#claim").click()
    page.get_by_role("radio", name="Joint3").check()
    # Verify the actual overlay is cleared on a mode change and after a jog.
    marker = """visible => {
        const c = document.querySelector('.annotations')
        const pixels = c.getContext('2d').getImageData(0, 0, c.width, c.height).data
        return pixels.some(v => v !== 0) === visible
    }"""
    page.wait_for_function(marker, arg=True)
    page.locator("#ee_pose").click()
    page.wait_for_function(marker, arg=False)
    expect(page.locator(".sector .direction span")).to_have_text(["+X", "−Z", "−X", "+Z"])
    expect(page.locator(".dial #coordinates .readonly")).to_have_count(2)
    expect(page.locator(".joint-list > div")).to_have_count(5)
    page.locator("#speed").get_by_text("微调 0.25×").click()

    def point(dx, dy):
        box = page.locator(".wheel").bounding_box()
        return (box["x"] + box["width"] * (0.5 + dx), box["y"] + box["height"] * (0.5 + dy))

    page.mouse.click(*point(0, 0))
    page.mouse.click(*point(0.25, -0.25))
    assert [e["op"] for e in ui.sent] == ["claim"]
    page.mouse.move(*point(0, -0.35))
    page.mouse.down()
    assert ui.action("track").jog == Jog("ee_pose", "z", 0.25)
    expect(page.locator(".hub")).to_contain_text("248.2 mm")
    expect(page.locator(".current")).to_contain_text("Z")
    page.wait_for_function(marker, arg=True)
    # Drag directly onto +X. Motion must end even without a pointerup.
    page.mouse.move(*point(0.35, 0))
    ui.action("hold")
    page.mouse.move(*point(0, -0.35))
    page.wait_for_function(marker, arg=False)
    expect(page.locator("[data-pressed]")).to_have_count(0)
    page.mouse.up()
    assert all(m.get("axis", "z") == "z" for m in ui.sent)
    page.mouse.move(*point(0.35, 0))
    page.mouse.down()
    assert ui.action("track").jog == Jog("ee_pose", "x", 0.25)
    page.mouse.up()
    ui.action("hold")

    page.get_by_text("旋转", exact=True).click()
    expect(page.locator(".direction span")).to_have_text(["+Roll", "+Pitch", "−Roll", "−Pitch"])
    sector = page.get_by_role("button", name="绕基座 Y 轴负向旋转")
    sector.focus()
    page.keyboard.down("Space")
    assert ui.action("track").jog == Jog("ee_pose", "pitch", -0.25)
    expect(page.locator(".keyboard-hint")).to_be_visible()
    page.keyboard.up("Space")
    ui.action("hold")
    page.locator("#gripper .jog").last.focus()
    page.keyboard.down("Space")
    assert ui.action("track").jog == Jog("gripper", "gripper", 0.25)
    page.keyboard.up("Space")
    ui.action("hold")

    page.get_by_text("平移", exact=True).click()
    page.set_viewport_size({"width": 390, "height": 844})
    view = page.locator("#viewer > canvas").first
    expect(view).to_be_visible()
    assert view.bounding_box()["height"] > 150
    assert view.bounding_box()["y"] < page.locator("#panel").bounding_box()["y"]
    assert page.evaluate("document.documentElement.scrollWidth") == 390
    ui.capture("mobile.png")
    client = page.context.new_cdp_session(page)

    def touch(event, x=0, y=0):
        pts = []
        if event in ("touchStart", "touchMove"):
            px, py = point(x, y)
            pts = [dict(x=px, y=py)]
        client.send("Input.dispatchTouchEvent", dict(type=event, touchPoints=pts))

    touch("touchStart", -0.35, 0)
    assert ui.action("track").jog == Jog("ee_pose", "x", -0.25)
    touch("touchMove", 0, 0)
    ui.action("hold")
    touch("touchEnd")
    touch("touchStart", 0, 0.35)
    assert ui.action("track").jog == Jog("ee_pose", "z", -0.25)
    touch("touchCancel")
    ui.action("hold")
    expect(page.locator("[data-pressed]")).to_have_count(0)


def test_plugin_capabilities_and_feedback_changes(ui, nano):
    from playwright.sync_api import expect

    page = ui.page
    # A Cartesian-only controller supplies three translation axes, in arbitrary order.
    info = replace(
        nano.info,
        control_modes=("ee_pose",),
        translation_axes=("y", "z", "x"),
        rotation_axes=(),
        model_id="",
    )
    sample = replace(nano, info=info, target=None)
    ui.open(sample)
    page.locator("#claim").click()
    expect(page.locator(".wheel")).to_be_visible()
    expect(page.locator(".modes,#wheel-mode")).to_have_count(0)
    expect(page.locator(".third-axis .jog")).to_have_text(["−Y", "+Y"])
    page.locator(".third-axis .jog").first.focus()
    page.keyboard.down("Enter")
    assert ui.action("track").jog == Jog("ee_pose", "y", -1)
    page.keyboard.up("Enter")
    ui.action("hold")
    ui.current = replace(sample, state=replace(sample.state, pose=None, gripper=None))
    expect(page.locator(".jog:enabled")).to_have_count(0)
    expect(page.locator("#load")).to_contain_text("未配置三维模型")

    ace = _sample(AceRobot({}), (0.9, 1.55, 0.33, 0.2), (0.1, 0.07, 0.1, 0.02))
    ui.current = ace
    expect(page.locator("#model")).to_have_text("ACE Follower")
    expect(page.locator(".claim-hint")).to_contain_text("设备信息已变更")
    expect(page.locator("#panel")).to_have_count(0)
    expect(page.locator("#load")).to_be_hidden(timeout=15000)
    page.locator(".plot-toggle").click()
    expect(page.locator(".u-legend .u-label")).to_have_text(list(ace.info.joint_names))
    ui.capture("ace.png")
    hand = replace(ace.info, hand_names=("thumb", "index", "middle"))
    ui.current = replace(ace, info=hand, state=replace(ace.state, hand=(0.2, 0.4, 0.3)))
    page.locator("#claim").click()
    finger = page.get_by_role("radio", name="index", exact=True)
    finger.check()
    page.get_by_role("button", name="增大 index", exact=True).focus()
    page.keyboard.down("Space")
    assert ui.action("track").jog == Jog("hand", "index", 1)
    ui.current = replace(ace, info=hand)
    expect(finger).to_be_disabled()
    expect(page.locator(".jog:enabled")).to_have_count(0)
    ui.action("hold")
    page.keyboard.up("Space")


def test_blur_offline_and_stale_feedback_require_new_claim(ui, nano):
    from playwright.sync_api import expect

    page = ui.page
    ui.open(nano)
    expect(page.locator("#load")).to_be_hidden()
    page.locator("#claim").click()
    page.get_by_role("radio", name="Joint3").check()
    page.locator(".jog").last.focus()
    page.keyboard.down("Space")
    ui.action("track")
    page.evaluate("window.dispatchEvent(new Event('blur'))")
    ui.action("hold")
    page.keyboard.up("Space")
    expect(page.locator("#panel")).to_have_count(0)
    page.locator("#claim").click()
    expect(page.locator(".selection-prompt")).to_be_visible()
    ui.server.close()
    expect(page.locator("#connection")).to_have_text("连接已断开")
    expect(page.locator("#notice")).to_contain_text("正在重新连接")
    expect(page.locator("#stop")).to_be_disabled()
    expect(page.locator("#panel")).to_have_count(0)
    ui.connect()
    expect(page.locator("#connection")).to_have_text("已连接", timeout=10000)
    expect(page.locator("#panel")).to_have_count(0)
    page.locator("#claim").click()
    page.locator("#ee_pose").click()
    page.locator(".plot-toggle").click()
    ui.current = None
    expect(page.locator("#connection")).to_have_text("设备数据未更新")
    expect(page.locator("#history")).to_contain_text("未更新")
    expect(page.locator("#panel, #claim")).to_have_count(0)
    expect(page.locator("#stop")).to_be_enabled()
    ui.capture("stale.png")
    ui.current = nano
    expect(page.locator("#claim")).to_be_enabled()
    expect(page.locator("#panel")).to_have_count(0)
    expect(page.locator("#notice")).to_have_count(0)
    ui.current = None
    expect(page.locator("#connection")).to_have_text("设备数据未更新")
    page.locator("#stop").click()
    ui.action("stop")
    expect(page.locator("#connection")).to_have_text("已请求停止")
    expect(page.locator("#notice")).to_contain_text("正在等待设备确认")
    expect(page.locator("#stop")).to_be_disabled()
    ui.server.close()
    expect(page.locator("#notice")).to_contain_text("未收到停止确认")


@pytest.mark.parametrize(
    "reason, fault, title",
    [
        ("", "", "已收到停止确认"),
        ("Stale state", "", "测量数据超时"),
        ("", "Drive fault", "设备故障"),
    ],
)
def test_terminal_states(ui, nano, reason, fault, title):
    from playwright.sync_api import expect

    page = ui.page
    ui.open(nano)
    page.locator("#stop").click()
    ui.action("stop")
    expect(page.locator("#connection")).to_have_text("已请求停止")
    ui.current = replace(
        nano, phase="stopped", reason=reason, state=replace(nano.state, fault=fault)
    )
    expect(page.locator("#connection")).to_have_text(title)
    expect(page.locator("#notice")).to_contain_text(fault or "请在现场确认机械臂是否停稳")
    expect(page.locator("#claim, #panel")).to_have_count(0)
    expect(page.locator("#stop")).to_be_disabled()


def test_readonly_camera_and_webgl_fallback(monkeypatch, tmp_path, engine):
    """Keep a physical input read-only even when WebGL is unavailable."""
    from playwright.sync_api import expect

    class Preview:
        def __init__(self, options):
            pass

        def image(self, name):
            return jpeg if name == "wrist_depth" else None

        def close(self):
            pass

    monkeypatch.setattr("acetele.apps.web.server.Preview", Preview)
    ace = _sample(AceRobot({}), (0.9, 1.55, 0.33, 0.2), (0, 0, 0, 0))
    with engine.launch(args=["--disable-webgl"]) as browser:
        page = browser.new_page(viewport={"width": 320, "height": 720}, locale="zh-CN")
        jpeg = page.screenshot(type="jpeg", clip=dict(x=0, y=0, width=16, height=12))
        ui = Workspace(page, tmp_path, manual=False)
        try:
            ui.open(replace(ace, phase="tracking"))
            expect(page.locator("#readonly")).to_be_visible()
            expect(page.locator("#phase")).to_have_text("跟随中")
            expect(page.locator("#load")).to_contain_text("WebGL")
            expect(page.locator("#source")).to_have_text("XRoboToolkit")
            expect(page.locator("#claim, .jog, #hold, #stop, #speed, #panel")).to_have_count(0)
            expect(page.locator(".trends>div")).to_have_count(5)
            page.locator(".plot-toggle").click()
            expect(page.locator(".uplot canvas")).to_be_visible()
            assert page.evaluate("document.documentElement.scrollWidth") <= 320
            page.locator(".view-trigger").click()
            expect(page.locator("#transport")).to_have_text("ROS 2")
            expect(page.locator("#grid, #reset, #overlay")).to_have_count(0)
            page.locator("#camera").click()
            expect(page.locator("#camera-state")).to_contain_text("正在等待相机画面")
            page.locator("#stream").select_option("wrist_depth")
            expect(page.locator("#preview img")).to_be_visible()
            assert page.locator("#preview img").evaluate("img => img.naturalWidth") == 16
            page.locator("#hide-camera").click()
            expect(page.locator("#preview")).to_have_count(0)
            page.keyboard.press("Escape")
            page.evaluate("window.dispatchEvent(new Event('blur'))")
        finally:
            ui.close()
        assert not ui.sent
