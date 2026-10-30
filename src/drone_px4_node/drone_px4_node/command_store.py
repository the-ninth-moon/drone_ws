"""Thread-safe latest velocity command storage and timeout policy."""

from dataclasses import dataclass
import math
import threading
import time


@dataclass
class VelocityCommand:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw_rate: float = 0.0
    frame_id: str = "base_link"
    received_monotonic: float = 0.0


class CommandStore:
    def __init__(self, timeout_s: float = 0.3, max_speed_m_s: float = 3.0, max_yaw_rate: float = 1.5):
        self._lock = threading.Lock()
        self._command = VelocityCommand(received_monotonic=time.monotonic())
        self.timeout_s = timeout_s
        self.max_speed_m_s = max_speed_m_s
        self.max_yaw_rate = max_yaw_rate

    def update(self, x: float, y: float, z: float, yaw_rate: float, frame_id: str) -> tuple[bool, str]:
        if frame_id not in ("base_link", "odom"):
            return False, "frame_id must be base_link or odom"
        values = (x, y, z, yaw_rate)
        if not all(map(lambda value: abs(float(value)) < 1000.0, values)):
            return False, "velocity contains an invalid value"
        with self._lock:
            x = max(-self.max_speed_m_s, min(self.max_speed_m_s, float(x)))
            y = max(-self.max_speed_m_s, min(self.max_speed_m_s, float(y)))
            z = max(-self.max_speed_m_s, min(self.max_speed_m_s, float(z)))
            # Per-axis clamping alone lets a diagonal command reach
            # sqrt(3) * max_speed_m_s.  Clamp the vector norm as well so the
            # configured limit is a real speed limit for every client.
            norm = math.sqrt(x * x + y * y + z * z)
            if self.max_speed_m_s > 0.0 and norm > self.max_speed_m_s:
                scale = self.max_speed_m_s / norm
                x, y, z = x * scale, y * scale, z * scale
            self._command = VelocityCommand(
                x=x,
                y=y,
                z=z,
                yaw_rate=max(-self.max_yaw_rate, min(self.max_yaw_rate, float(yaw_rate))),
                frame_id=frame_id,
                received_monotonic=time.monotonic(),
            )
        return True, "accepted"

    def get(self) -> tuple[VelocityCommand, bool]:
        with self._lock:
            command = VelocityCommand(**self._command.__dict__)
        fresh = time.monotonic() - command.received_monotonic <= self.timeout_s
        return command, fresh

    def clear(self) -> None:
        with self._lock:
            self._command = VelocityCommand(received_monotonic=time.monotonic())
