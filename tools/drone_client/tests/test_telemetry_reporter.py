from __future__ import annotations

import math
import time
import unittest
from unittest.mock import Mock

from drone_client.telemetry_reporter import TelemetryReporter


class BatteryTelemetryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.reporter = TelemetryReporter(Mock())

    def _set_battery(self, *, voltage: float | None, current: float | None, percent: float | None) -> None:
        with self.reporter._lock:
            self.reporter._voltage_v = voltage
            self.reporter._current_a = current
            self.reporter._remaining_percent = percent
            self.reporter._battery_received_at = time.monotonic()

    def test_invalid_driver_sentinels_are_reported_as_unknown(self) -> None:
        self._set_battery(voltage=-1.0, current=math.nan, percent=-1.0)
        self.assertIsNone(self.reporter.get_v1_battery())

    def test_valid_current_survives_when_other_battery_values_are_unknown(self) -> None:
        self._set_battery(voltage=math.nan, current=1.5, percent=101.0)
        data = self.reporter.get_v1_battery()
        self.assertIsNotNone(data)
        self.assertIsNone(data["voltage_v"])
        self.assertEqual(data["current_a"], 1.5)
        self.assertIsNone(data["remaining_percent"])
