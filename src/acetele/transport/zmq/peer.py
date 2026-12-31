"""Two latest-value sockets. Packet validation and session ownership live in Link."""

from __future__ import annotations

from collections.abc import Callable
from contextlib import ExitStack

import zmq

from .options import PeerRole, ZmqTeleopOptions
from .security import CurveAuthenticator


class ZmqPeer:
    stop_requested = False  # Stop is carried in the command stream.

    def __init__(
        self,
        options: ZmqTeleopOptions,
        *,
        context_factory: Callable[[], zmq.Context] = zmq.Context,
    ) -> None:
        self.options = options
        self.context_factory = context_factory
        self._resources = ExitStack()
        self._publisher: zmq.Socket | None = None
        self._subscriber: zmq.Socket | None = None

    def open(self) -> None:
        if self._publisher is not None:
            return
        options = self.options
        with ExitStack() as resources:
            context = self.context_factory()
            resources.callback(context.term)
            auth = CurveAuthenticator(context, options.curve) if options.curve else None
            if auth:
                resources.callback(auth.close)
            subscriber = context.socket(zmq.SUB)
            resources.callback(subscriber.close, linger=0)
            publisher = context.socket(zmq.PUB)
            resources.callback(publisher.close, linger=0)
            for socket in (publisher, subscriber):
                socket.setsockopt(zmq.LINGER, 0)
                socket.setsockopt(zmq.CONFLATE, 1)
                socket.setsockopt(zmq.TCP_KEEPALIVE, 1)
            # Keep SUB's default connection queue. With IMMEDIATE and CONFLATE
            # together the initial subscription can be lost on a late bind.
            subscriber.setsockopt(zmq.MAXMSGSIZE, options.maximum_frame_bytes)
            subscriber.setsockopt(zmq.SUBSCRIBE, b"")
            if auth:
                auth.configure_server(publisher)
                auth.configure_client(subscriber)
            if options.role == PeerRole.LEADER:
                publisher.bind(options.command_endpoint)
                subscriber.connect(options.state_endpoint)
            else:
                publisher.bind(options.state_endpoint)
                subscriber.connect(options.command_endpoint)
            self._resources = resources.pop_all()
            self._publisher, self._subscriber = publisher, subscriber

    def send(self, payload: bytes, *, body: object = None) -> bool:
        if self._publisher is None:
            raise RuntimeError("ZMQ peer is not open")
        if not 0 < len(payload) <= self.options.maximum_frame_bytes:
            raise ValueError("invalid ZMQ frame size")
        try:
            self._publisher.send(payload, flags=zmq.NOBLOCK)
        except zmq.Again:
            return False
        return True

    def receive(self, *, timeout_ms: int = 0) -> bytes | None:
        if self._subscriber is None:
            raise RuntimeError("ZMQ peer is not open")
        if timeout_ms < 0:
            raise ValueError("timeout_ms must be non-negative")
        if not self._subscriber.poll(timeout_ms, zmq.POLLIN):
            return None
        return self._subscriber.recv(flags=zmq.NOBLOCK)

    def close(self) -> None:
        self._publisher = self._subscriber = None
        self._resources.close()
