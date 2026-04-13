"""Realtime state stream on TCP 20004.

Fairino controllers push a fixed-size binary packet on a periodic interval
(nominally 8 ms for FR5). The format is in-Protocol and version-dependent; we
parse defensively and expose parsed fields that are stable across versions.

This is a skeleton — the exact byte layout is pinned once we cross-reference
a Wireshark capture against the vendor's `data_type_def.h` in the ROS2 repo.
"""

from __future__ import annotations

import logging
import socket
import struct
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

logger = logging.getLogger(__name__)

DEFAULT_STATE_PORT = 20004
EXPECTED_PKT_SIZE = 1024  # TBD — confirm with capture; header says frame_len up front


@dataclass(slots=True)
class RealtimeStateFrame:
    ts_monotonic: float
    joint_positions_deg: tuple[float, ...]
    tcp_pose_mm_deg: tuple[float, ...]
    safety_code: int
    error_code: int
    emergency_stop: bool
    raw: bytes


class StateStream:
    """Background thread that keeps the TCP 20004 stream open and delivers frames."""

    def __init__(
        self,
        ip: str,
        port: int = DEFAULT_STATE_PORT,
        on_frame: Callable[[RealtimeStateFrame], None] | None = None,
    ) -> None:
        self.ip = ip
        self.port = port
        self._on_frame = on_frame or (lambda _f: None)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_frame: RealtimeStateFrame | None = None
        self._last_ts: float = 0.0

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="fr5-state", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    @property
    def last_frame(self) -> RealtimeStateFrame | None:
        return self._last_frame

    @property
    def stale_s(self) -> float:
        return 0.0 if self._last_ts == 0.0 else time.monotonic() - self._last_ts

    # ----------------------------------------------------------------- internal
    def _run(self) -> None:
        backoff = 0.5
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.ip, self.port), timeout=5.0) as s:
                    s.settimeout(1.0)
                    backoff = 0.5
                    logger.info("FR5 state stream connected to %s:%d", self.ip, self.port)
                    self._read_loop(s)
            except (TimeoutError, ConnectionError, OSError) as exc:
                logger.warning("FR5 state stream reconnect in %.1fs: %s", backoff, exc)
                self._stop.wait(backoff)
                backoff = min(backoff * 2.0, 8.0)

    def _read_loop(self, s: socket.socket) -> None:
        buf = bytearray()
        while not self._stop.is_set():
            try:
                chunk = s.recv(4096)
            except TimeoutError:
                continue
            if not chunk:
                raise ConnectionError("state stream closed by peer")
            buf.extend(chunk)
            while len(buf) >= EXPECTED_PKT_SIZE:
                pkt = bytes(buf[:EXPECTED_PKT_SIZE])
                del buf[:EXPECTED_PKT_SIZE]
                frame = self._parse(pkt)
                if frame is None:
                    continue
                self._last_frame = frame
                self._last_ts = frame.ts_monotonic
                try:
                    self._on_frame(frame)
                except Exception:  # noqa: BLE001 — handler must never break the loop
                    logger.exception("on_frame handler raised")

    def _parse(self, pkt: bytes) -> RealtimeStateFrame | None:
        """Best-effort parse. Pinned once byte layout is cross-referenced.

        Placeholder layout used during bring-up:
        - magic header (4B) expected
        - joint positions: 6× double (48B)
        - tcp pose: 6× double (48B)
        - safety_code: uint32
        - error_code: uint32
        - emergency_stop: uint8
        Anything beyond that is dropped until the true layout is confirmed.
        """
        try:
            # Skeleton format — REPLACE with pinned layout after capture:
            j = struct.unpack_from("<6d", pkt, 4)
            t = struct.unpack_from("<6d", pkt, 4 + 48)
            safety, err = struct.unpack_from("<II", pkt, 4 + 48 + 48)
            estop_byte = pkt[4 + 48 + 48 + 8]
            return RealtimeStateFrame(
                ts_monotonic=time.monotonic(),
                joint_positions_deg=tuple(j),
                tcp_pose_mm_deg=tuple(t),
                safety_code=int(safety),
                error_code=int(err),
                emergency_stop=bool(estop_byte),
                raw=pkt,
            )
        except struct.error:
            return None
