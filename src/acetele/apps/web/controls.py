"""One browser may own manual input. The device process consumes each event once."""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import asdict
from secrets import token_hex
from threading import Lock

from acetele.sdk import Feedback, InputFrame, Jog
from acetele.session import JOG_NS, NETWORK_NS


class Controls:
    def __init__(self, *, manual: bool, clock: Callable[[], int] = time.monotonic_ns):
        self.manual = manual
        self.clock = clock
        self.lock = Lock()
        self.feedback: Feedback | None = None
        self.received = 0
        self.owner: str | None = None
        self.lease = ""
        self.jog: Jog | None = None
        self.pending: InputFrame | None = None
        self.due = 0
        self.stopped = False

    def _live(self, now: int) -> bool:
        return bool(self.feedback and now - self.received < NETWORK_NS and not self.stopped)

    def _hold(self, *, release: bool = False) -> None:
        self.jog = None
        self.pending = InputFrame(action="stop" if self.stopped else "hold")
        if release:
            self.owner = None
        self.lease = token_hex(12) if self.owner else ""

    def _expire(self, now: int) -> None:
        if self.owner and (not self._live(now) or (self.jog and now >= self.due)):
            self._hold(release=True)

    def observe(self, sample: Feedback) -> None:
        with self.lock:
            now = self.clock()
            self._expire(now)
            if sample.phase == "stopped" or sample.state.fault:
                self.stopped = True
                self._hold(release=True)
            elif (
                self.owner
                and self.feedback
                and (
                    self.feedback.info != sample.info
                    or (sample.epoch != self.feedback.epoch and self.jog)
                )
            ):
                self._hold(release=True)
            self.feedback = sample
            self.received = now

    def snapshot(self, client: str) -> dict:
        with self.lock:
            now = self.clock()
            self._expire(now)
            sample = self.feedback
            owner = self.owner == client
            response = dict(
                live=self._live(now),
                manual=self.manual,
                owner=owner,
                occupied=bool(self.owner),
                lease=self.lease if owner else "",
                pulse=now // 1_000_000,
                stopped=self.stopped,
                age_ms=(now - self.received) // 1_000_000 if sample else None,
            )
        # Never hold the device lock while encoding a snapshot for a slow browser.
        if sample:
            payload = asdict(sample)
            payload["epoch"] = str(sample.epoch)
            response["feedback"] = payload
        return response

    def command(self, client: str, event: dict) -> None:
        with self.lock:
            now = self.clock()
            self._expire(now)
            if not self.manual or self.stopped:
                return
            op = event.get("op")
            if op == "stop":
                self.stopped = True
                self._hold(release=True)
                return
            if not self._live(now):
                return
            if op == "claim" and not self.owner:
                self.owner = client
                self.lease = token_hex(12)
                return
            if self.owner != client:
                return
            if op == "release" or op == "hold":
                self._hold(release=op == "release")
                return
            if op != "jog" or event.get("lease") != self.lease:
                return
            assert self.feedback is not None
            pulse = event.get("pulse")
            if type(pulse) is not int or not 0 <= now - pulse * 1_000_000 < JOG_NS:
                self._hold(release=True)
                return
            try:
                jog = Jog(event["space"], event["axis"], event["direction"])
                jog.check(self.feedback.info)
                if self.jog and self.jog != jog:
                    raise ValueError("release before changing direction")
                if jog.space == "gripper" and self.feedback.state.gripper is None:
                    raise ValueError("missing gripper feedback")
                if jog.space == "hand" and self.feedback.state.hand is None:
                    raise ValueError("missing hand feedback")
            except (ValueError, KeyError, TypeError):
                self._hold(release=True)
                return
            if self.pending and self.pending.action == "hold":
                return
            self.jog = jog
            self.due = now + JOG_NS
            self.pending = InputFrame(jog=jog)

    def read(self) -> InputFrame | None:
        with self.lock:
            self._expire(self.clock())
            frame, self.pending = self.pending, None
            return frame

    def release(self, client: str | None = None) -> None:
        with self.lock:
            if client is None or self.owner == client:
                self._hold(release=True)
