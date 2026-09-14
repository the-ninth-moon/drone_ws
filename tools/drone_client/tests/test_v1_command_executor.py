"""Fake-ROS tests for V1 action guards and ROS request mapping."""

from __future__ import annotations

import sys
import types
import unittest


def _install_ros_stubs() -> None:
    if "rclpy.node" in sys.modules:
        return
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = object
    std_srvs = types.ModuleType("std_srvs")
    std_srvs_srv = types.ModuleType("std_srvs.srv")

    class SetBool:
        class Request:
            def __init__(self) -> None:
                self.data = False

    class Trigger:
        class Request:
            pass

    interfaces = types.ModuleType("drone_interfaces")
    interfaces_srv = types.ModuleType("drone_interfaces.srv")

    class Takeoff:
        class Request:
            def __init__(self) -> None:
                self.altitude_m = 0.0

    std_srvs_srv.SetBool, std_srvs_srv.Trigger = SetBool, Trigger
    interfaces_srv.Takeoff = Takeoff
    sys.modules.update({
        "rclpy": rclpy, "rclpy.node": rclpy_node, "std_srvs": std_srvs,
        "std_srvs.srv": std_srvs_srv, "drone_interfaces": interfaces,
        "drone_interfaces.srv": interfaces_srv,
    })


_install_ros_stubs()
from drone_client.v1_command_executor import V1CommandExecutor  # noqa: E402


class Future:
    def __init__(self, response: object) -> None:
        self.response = response

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.response


class Response:
    success = True
    message = "accepted"


class Client:
    def __init__(self) -> None:
        self.requests = []

    def service_is_ready(self) -> bool:
        return True

    def call_async(self, request):
        self.requests.append(request)
        return Future(Response())


class Node:
    def __init__(self) -> None:
        self.clients = []

    def create_client(self, *_args):
        client = Client()
        self.clients.append(client)
        return client


class Telemetry:
    state_is_fresh = True
    connected = True
    armed = True
    landed = True
    in_air = False
    armable = True


class V1CommandExecutorTests(unittest.TestCase):
    def setUp(self) -> None:
        self.telemetry = Telemetry()
        self.active = False
        self.zero_count = 0
        self.executor = V1CommandExecutor(
            Node(), self.telemetry, velocity_ready=lambda: True,
            velocity_active=lambda: self.active, set_velocity_active=self._set_active,
            publish_zero_velocity=self._zero,
        )

    def _set_active(self, value: bool) -> None:
        self.active = value

    def _zero(self) -> None:
        self.zero_count += 1

    def test_takeoff_requires_explicit_arm(self) -> None:
        self.telemetry.armed = False
        ack, result = self.executor.execute_async("hub", 1, {"action": "takeoff", "relative_altitude_m": 2.0}, lambda _result: None)
        self.assertTrue(ack)
        self.assertEqual(result[:2], ("rejected", "NOT_ARMED"))

    def test_takeoff_maps_relative_altitude_to_existing_ros_service(self) -> None:
        callbacks = []
        ack, immediate = self.executor.execute_async(
            "hub", 2, {"action": "takeoff", "relative_altitude_m": 3.5}, callbacks.append,
        )
        self.assertTrue(ack)
        self.assertIsNone(immediate)
        self.assertEqual(callbacks[0][:2], ("accepted", "ACCEPTED"))

    def test_velocity_start_needs_airborne_state(self) -> None:
        ack, result = self.executor.execute_async(
            "hub", 3, {"action": "velocity_control_start"}, lambda _result: None,
        )
        self.assertTrue(ack)
        self.assertEqual(result[:2], ("rejected", "NOT_AIRBORNE"))


if __name__ == "__main__":
    unittest.main()
