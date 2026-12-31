"""Loopback-only dashboard. Serve bundled assets and the leader's latest snapshot."""

from __future__ import annotations

import asyncio
import json
import re
import time
from collections.abc import Mapping
from contextlib import asynccontextmanager
from multiprocessing import get_context
from pathlib import Path
from queue import Empty, Full
from secrets import token_hex
from threading import Thread
from typing import Any

import uvicorn
from anyio import create_task_group
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles

from acetele.sdk import Feedback

from .controls import Controls
from .preview import Preview

_STATIC = Path(__file__).with_name("static")
_ROBOTS = Path(__file__).resolve().parents[2] / "adapters" / "robots"
_MODELS = {"ace_follower": "ace", "ace_leader": "ace", "d1t_nano": "d1t"}
_RESOURCE_TYPES = {".urdf", ".stl", ".dae", ".obj", ".png", ".jpg", ".jpeg"}


def model_file(model: str, resource: str, model_dir: str | None = None) -> Path:
    """Resolve files only inside the selected local model's directory."""
    if (
        not re.fullmatch(r"[a-zA-Z0-9_-]+", model)
        or Path(resource).suffix.lower() not in _RESOURCE_TYPES
    ):
        raise HTTPException(404)
    if model_dir and (Path(model_dir) / model / f"{model}.urdf").is_file():
        root = Path(model_dir).resolve()
    elif model in _MODELS:
        root = _ROBOTS / _MODELS[model] / "assets"
    else:
        raise HTTPException(404)
    directory = (root / model).resolve()
    file = (directory / resource).resolve()
    if (
        not directory.is_relative_to(root)
        or not file.is_relative_to(directory)
        or not file.is_file()
    ):
        raise HTTPException(404)
    return file


def create_app(controls: Controls, options: Mapping[str, Any]) -> FastAPI:
    token = token_hex(24)
    port = options.get("port", 8080)
    hosts = {f"{hostname}:{port}" for hostname in ("127.0.0.1", "localhost")}
    if port == 80:
        hosts.update(("localhost", "127.0.0.1"))
    camera = None

    @asynccontextmanager
    async def lifespan(app):
        nonlocal camera
        if options.get("camera"):
            camera = Preview(options)
        try:
            yield
        finally:
            if camera:
                camera.close()

    app = FastAPI(openapi_url=None, docs_url=None, redoc_url=None, lifespan=lifespan)

    @app.middleware("http")
    async def local_only(request: Request, call_next):
        if request.headers.get("host") not in hosts:
            return Response(status_code=403)
        response = await call_next(request)
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Cross-Origin-Resource-Policy"] = "same-origin"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; connect-src 'self' ws://127.0.0.1:"
            + str(port)
            + " ws://localhost:"
            + str(port)
            + "; img-src 'self' data: blob:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; object-src 'none'; base-uri 'none'"
        )
        return response

    @app.get("/")
    async def dashboard():
        return FileResponse(_STATIC / "index.html", headers={"Cache-Control": "no-store"})

    @app.get("/api/session")
    async def session(request: Request, response: Response):
        if request.headers.get("x-acetele-ui") != "1":
            raise HTTPException(403)
        response.headers["Cache-Control"] = "no-store"
        return dict(
            token=token,
            source=options.get("source", "web"),
            hz=options.get("hz", 100),
            transport=options.get("transport", "zmq"),
            camera=bool(camera),
            manual=controls.manual,
        )

    @app.get("/models/{model}/{resource:path}")
    def model_asset(model: str, resource: str):
        return FileResponse(model_file(model, resource, options.get("model_dir")))

    @app.get("/camera/{name}")
    async def frame(name: str):
        data = camera.image(name) if camera else None
        return Response(
            data,
            status_code=200 if data else 204,
            media_type="image/jpeg",
            headers={"Cache-Control": "no-store"},
        )

    @app.websocket("/live")
    async def live(ws: WebSocket):
        host = ws.headers.get("host")
        if (
            host not in hosts
            or ws.headers.get("origin") != "http://" + host
            or ws.scope.get("subprotocols") != ["acetele", token]
        ):
            await ws.close(code=1008)
            return
        client = token_hex(16)
        await ws.accept(subprotocol="acetele")

        async def send():
            while True:
                try:
                    await ws.send_json(controls.snapshot(client))
                except WebSocketDisconnect:
                    controls.release(client)
                    return
                await asyncio.sleep(0.04)

        async def receive():
            while True:
                text = await ws.receive_text()
                if len(text) > 1024:
                    await ws.close(code=1009)
                    return
                event = json.loads(text)
                if not isinstance(event, dict):
                    await ws.close(code=1003)
                    return
                controls.command(client, event)

        try:
            async with create_task_group() as streams:
                streams.start_soon(send)
                try:
                    await receive()
                except (WebSocketDisconnect, ValueError, KeyError):
                    pass
                finally:
                    streams.cancel_scope.cancel()
        finally:
            controls.release(client)

    app.mount("/assets", StaticFiles(directory=_STATIC / "assets", check_dir=False))
    return app


class Server:
    def __init__(self, controls: Controls, options: Mapping[str, Any]):
        self.port = options.get("port", 8080)
        config = uvicorn.Config(
            create_app(controls, options),
            host="127.0.0.1",
            port=self.port,
            log_level="warning",
            access_log=False,
            proxy_headers=False,
            ws_max_size=1024,
            ws_max_queue=2,
            timeout_graceful_shutdown=1,
        )
        self.server = uvicorn.Server(config)
        self.thread = Thread(target=self.server.run, name="web", daemon=True)

    def start(self):
        if not (_STATIC / "index.html").is_file():
            raise RuntimeError("missing dashboard bundle, run npm ci && npm run build in frontend")
        self.thread.start()
        deadline = time.monotonic() + 5
        while not self.server.started:
            if not self.thread.is_alive() or time.monotonic() >= deadline:
                raise RuntimeError(f"web startup failed on port {self.port}")
            time.sleep(0.01)
        print(f"ACETele  http://127.0.0.1:{self.port}", flush=True)

    def close(self):
        self.server.should_exit = True
        if self.thread.is_alive():
            self.thread.join(timeout=3)


def _monitor(options, channel, stop, ready):
    controls = Controls(manual=False)
    server = Server(controls, options)
    try:
        server.start()
        ready.set()
        while not stop.is_set() and server.thread.is_alive():
            try:
                sample = channel.get(timeout=0.1)
                controls.observe(sample)
            except Empty:
                continue
    finally:
        server.close()


class Monitor:
    """Physical inputs keep working independently of the optional visualization."""

    def __init__(self, options):
        context = get_context("spawn")
        self.channel = context.Queue(maxsize=1)
        self.channel.cancel_join_thread()
        self.stop = context.Event()
        ready = context.Event()
        self.process = context.Process(
            target=_monitor, args=(options, self.channel, self.stop, ready), name="acetele-monitor"
        )
        self.process.start()
        if not ready.wait(8):
            self.close()
            raise RuntimeError("web monitor unavailable")

    def update(self, sample: Feedback):
        try:
            self.channel.put_nowait(sample)
        except Full:
            pass

    def close(self):
        self.stop.set()
        self.process.join(4)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join()
        self.channel.close()
