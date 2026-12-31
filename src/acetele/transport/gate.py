from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class SequenceAdmission:
    """Result of validating one decoded frame against the active peer lease."""

    accepted: bool
    new_session: bool = False
    sequence_gap: int = 0
    reason: str | None = None


class PeerSequenceGate:
    """Reject stale sessions and require heartbeat expiry before peer replacement."""

    def __init__(self, *, heartbeat_timeout_ns: int) -> None:
        if type(heartbeat_timeout_ns) is not int or heartbeat_timeout_ns <= 0:
            raise ValueError("heartbeat_timeout_ns must be a positive integer")
        self._heartbeat_timeout_ns = heartbeat_timeout_ns
        self._session_id: bytes | None = None
        self._sequence: int | None = None
        self._last_valid_ns: int | None = None
        self._retired: list[bytes] = []

    @property
    def session_id(self) -> bytes | None:
        return self._session_id

    def preview(self, session_id: bytes, sequence: int, *, now_ns: int) -> SequenceAdmission:
        """Validate one candidate without renewing or replacing the active lease."""

        if not isinstance(session_id, bytes) or len(session_id) != 16:
            return SequenceAdmission(False, reason="invalid session_id")
        if type(sequence) is not int or sequence < 0:
            return SequenceAdmission(False, reason="invalid sequence")
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError("sequence-gate time must be a non-negative integer")
        if session_id == self._session_id:
            if self._sequence is not None and sequence <= self._sequence:
                return SequenceAdmission(False, reason="duplicate or out-of-order sequence")
            gap = 0 if self._sequence is None else max(0, sequence - self._sequence - 1)
            return SequenceAdmission(True, sequence_gap=gap)
        if session_id in self._retired:
            return SequenceAdmission(False, reason="retired session")
        if (
            self._session_id is not None
            and self._last_valid_ns is not None
            and now_ns - self._last_valid_ns <= self._heartbeat_timeout_ns
        ):
            return SequenceAdmission(False, reason="another peer session is active")
        return SequenceAdmission(True, new_session=True)

    def commit(
        self,
        session_id: bytes,
        sequence: int,
        *,
        now_ns: int,
    ) -> SequenceAdmission:
        """Commit a frame only after the application accepted its runtime effects."""

        admission = self.preview(session_id, sequence, now_ns=now_ns)
        if not admission.accepted:
            raise RuntimeError(
                "sequence admission changed before commit: " + (admission.reason or "rejected")
            )
        if admission.new_session and self._session_id is not None:
            self._retired.append(self._session_id)
            del self._retired[:-8]
        self._session_id = session_id
        self._sequence = sequence
        self._last_valid_ns = now_ns
        return admission

    def admit(self, session_id: bytes, sequence: int, *, now_ns: int) -> SequenceAdmission:
        """Validate and commit immediately for callers without a runtime stage."""

        admission = self.preview(session_id, sequence, now_ns=now_ns)
        if not admission.accepted:
            return admission
        return self.commit(session_id, sequence, now_ns=now_ns)
