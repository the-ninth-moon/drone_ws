"""Thin non-blocking UDP socket wrapper for the configured Control Hub."""

from __future__ import annotations

import logging
import select
import socket

_logger = logging.getLogger("drone_client.udp")


class UdpTransport:
    def __init__(
        self,
        hub_host: str,
        hub_port: int,
        local_port: int = 0,
    ) -> None:
        self._hub_host = hub_host
        self._hub_port = hub_port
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
            "UDP transport listening on 0.0.0.0:%d → Hub %s:%d",
            actual_port,
            self._hub_host,
            self._hub_port,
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
        """Send *data* to the configured Hub address."""
        if self._sock is None:
            return
        try:
            self._sock.sendto(data, (self._hub_host, self._hub_port))
        except OSError as exc:
            _logger.warning("UDP send failed: %s", exc)

    def recv_with_addr(self, timeout: float = 0.0) -> tuple[bytes, tuple[str, int]] | None:
        """Non-blocking receive.

        Returns the raw payload bytes or ``None`` if nothing is available.
        """
        # Keep one local reference: ``close`` may run on the ROS shutdown
        # path while the receive thread is between select() and recvfrom().
        sock = self._sock
        if sock is None:
            return None
        try:
            ready, _, _ = select.select([sock], [], [], max(timeout, 0.0))
            if not ready:
                return None
            data, addr = sock.recvfrom(65535)
            return data, addr
        except OSError as exc:
            _logger.debug("UDP recv error: %s", exc)
            return None

    def recv(self, timeout: float = 0.0) -> bytes | None:
        """Compatibility wrapper for callers that do not need peer identity."""
        received = self.recv_with_addr(timeout)
        return None if received is None else received[0]

    @property
    def sock(self) -> socket.socket | None:
        return self._sock
