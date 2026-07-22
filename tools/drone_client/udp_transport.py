"""Thin non-blocking UDP socket wrapper.

Binds a local port, sends datagrams to the configured phone address, and
provides a non-blocking ``recv()`` for use from a polling timer or thread.
"""

from __future__ import annotations

import logging
import select
import socket

_logger = logging.getLogger("drone_client.udp")


class UdpTransport:
    def __init__(
        self,
        phone_host: str,
        phone_port: int,
        local_port: int = 0,
    ) -> None:
        self._phone_host = phone_host
        self._phone_port = phone_port
        self._local_port = local_port
        self._sock: socket.socket | None = None

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Create and bind the UDP socket."""
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", self._local_port))
        self._sock.setblocking(False)
        actual_port = self._sock.getsockname()[1]
        _logger.info(
            "UDP transport listening on 0.0.0.0:%d → phone %s:%d",
            actual_port,
            self._phone_host,
            self._phone_port,
        )

    def close(self) -> None:
        """Shut down the socket."""
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    # ------------------------------------------------------------------
    # I/O
    # ------------------------------------------------------------------

    def send(self, data: bytes) -> None:
        """Send *data* to the configured phone address."""
        if self._sock is None:
            return
        try:
            self._sock.sendto(data, (self._phone_host, self._phone_port))
        except OSError as exc:
            _logger.warning("UDP send failed: %s", exc)

    def recv(self, timeout: float = 0.0) -> bytes | None:
        """Non-blocking receive.

        Returns the raw payload bytes or ``None`` if nothing is available.
        """
        if self._sock is None:
            return None
        try:
            ready, _, _ = select.select([self._sock], [], [], max(timeout, 0.0))
            if not ready:
                return None
            data, _addr = self._sock.recvfrom(65535)
            return data
        except OSError as exc:
            _logger.debug("UDP recv error: %s", exc)
            return None

    @property
    def sock(self) -> socket.socket | None:
        return self._sock
