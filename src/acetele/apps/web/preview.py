"""Optional RGB-D previews. A stalled camera cannot delay a manual sample."""

from __future__ import annotations

import logging
import time
from pathlib import Path
from threading import Event, Thread


def _source(options):
    if options["transport"] == "ros2":
        from acetele.apps.camera.ros import RosOperatorSource

        return RosOperatorSource()
    from acetele.apps.camera.subscriber import OperatorImageOptions, ZmqOperatorSource
    from acetele.transport.zmq.options import CurveCredentials

    link = options.get("link", {})
    curve = None
    if "curve_secret_key" in link:
        curve = CurveCredentials(Path(link["curve_secret_key"]), Path(link["curve_peer_key"]))
    return ZmqOperatorSource(
        OperatorImageOptions(
            link.get("peer_host", "127.0.0.1"), options.get("camera_port", 5562), curve=curve
        )
    )


class Preview:
    def __init__(self, options):
        self.options = options
        self.stop = Event()
        self.frames: dict[str, bytes] = {}
        self.demand: dict[str, float] = {}
        self.thread = Thread(target=self._run, name="camera-preview", daemon=True)
        self.thread.start()

    def image(self, name: str) -> bytes | None:
        if name not in {"front_color", "wrist_color", "front_depth", "wrist_depth"}:
            return None
        self.demand[name] = time.monotonic()
        return self.frames.get(name)

    def _run(self):
        source = None
        try:
            import cv2

            source = _source(self.options)
            source.open()
            while not self.stop.wait(0.06):
                snapshot = source.snapshot()
                frames = {}
                for name, image in snapshot.images.items():
                    if time.monotonic() - self.demand.get(name, -10) > 1 or not snapshot.health.get(
                        name, ""
                    ).startswith("ONLINE"):
                        continue
                    if name.endswith("depth"):
                        image = cv2.applyColorMap(
                            cv2.convertScaleAbs(image, alpha=255 / 2500), cv2.COLORMAP_TURBO
                        )
                    ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        frames[name] = data.tobytes()
                self.frames = frames
        except Exception:
            logging.getLogger(__name__).exception("Camera preview unavailable")
        finally:
            self.frames = {}
            if source is not None:
                source.close()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
