"""UDP link from the vision PC to the ESP8266 bridge.

Commands are idempotent on the robot, so each new one is sent ``repeats`` times
to tolerate packet loss (UDP has no delivery guarantee). When the link is idle
a keep-alive is sent every ``heartbeat_s``: the sign still in view, otherwise
"HB". It lets the Arduino detect a dead PC or Wi-Fi link and stop
(LINK_TIMEOUT_MS), and re-delivers a command whose copies were all lost.
"""

from __future__ import annotations

import logging
import socket
import time
from collections.abc import Callable
from types import TracebackType
from typing import Self

from vision.protocol import HEARTBEAT

log = logging.getLogger(__name__)


class CommandLink:
    def __init__(
        self,
        ip: str,
        port: int,
        repeats: int = 3,
        heartbeat_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not 0 < port < 65536:
            raise ValueError(f"invalid UDP port: {port}")
        if repeats < 1:
            raise ValueError("repeats must be >= 1")
        self._addr = (ip, port)
        self._repeats = repeats
        self._heartbeat_s = heartbeat_s
        self._clock = clock
        self._last_tx: float | None = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def _send(self, text: str) -> None:
        try:
            self._sock.sendto(text.encode("ascii"), self._addr)
        except OSError as exc:  # network down: the robot's watchdog will stop it
            log.warning("UDP send of %r to %s:%d failed: %s", text, *self._addr, exc)
        self._last_tx = self._clock()

    def send_command(self, command: str) -> None:
        log.info("-> %s", command)
        for _ in range(self._repeats):
            self._send(command)

    def tick(self, keepalive: str = HEARTBEAT) -> None:
        """Send ``keepalive`` once if nothing was sent for ``heartbeat_s`` seconds."""
        now = self._clock()
        if self._last_tx is None or now - self._last_tx >= self._heartbeat_s:
            self._send(keepalive)

    def close(self) -> None:
        self._sock.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()
