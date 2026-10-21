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


class DeferredFuture:
    def __init__(self) -> None:
        self.response = None
        self.error = None
        self.callbacks = []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        if self.error is not None:
            raise self.error
        return self.response

    def finish(self, response=None, error=None) -> None:
        self.response, self.error = response, error
        for callback in self.callbacks:
            callback(self)


class Response:
    success = True
    message = "accepted"


class Client:
    def __init__(self) -> None:
        self.requests = []
        self.next_future = None

    def service_is_ready(self) -> bool:
        return True

    def call_async(self, request):
        self.requests.append(request)
        if self.next_future is not None:
            future, self.next_future = self.next_future, None
            return future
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
        self.goals = []
        self.node = Node()
        self.executor = V1CommandExecutor(
            self.node, self.telemetry, velocity_ready=lambda: True,
            velocity_active=lambda: self.active, set_velocity_active=self._set_active,
            publish_zero_velocity=self._zero, publish_goal=self._goal,
        )

    def _set_active(self, value: bool) -> None:
        self.active = value

    def _zero(self) -> None:
        self.zero_count += 1

    def _goal(self, x: float, y: float, z: float) -> None:
        self.goals.append((x, y, z))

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

    def test_goto_requires_airborne_and_publishes_goal_not_a_service(self) -> None:
        ack, result = self.executor.execute_async(
            "hub", 30, {"action": "goto", "x_m": 5.0, "y_m": -2.0, "z_m": 2.0}, lambda _r: None,
        )
        self.assertTrue(ack)
        self.assertEqual(result[:2], ("rejected", "NOT_AIRBORNE"))
        self.assertEqual(self.goals, [])

        self.telemetry.in_air = True
        ack, result = self.executor.execute_async(
            "hub", 31, {"action": "goto", "x_m": 5.0, "y_m": -2.0}, lambda _r: None,
        )
        self.assertTrue(ack)
        self.assertEqual(result[:2], ("accepted", "ACCEPTED"))
        self.assertEqual(self.goals, [(5.0, -2.0, 2.0)])

    def test_reboot_requires_disarmed_landed_state_and_uses_existing_service(self) -> None:
        self.telemetry.armed = True
        ack, result = self.executor.execute_async("hub", 4, {"action": "reboot"}, lambda _result: None)
        self.assertTrue(ack)
        self.assertEqual(result[:2], ("rejected", "NOT_LANDED"))

        self.telemetry.armed = False
        results = []
        self.assertEqual(self.executor.execute_async("hub", 5, {"action": "reboot"}, results.append), (True, None))
        self.assertEqual(results[0][:2], ("accepted", "ACCEPTED"))
        reboot_client = next(client for (_kind, name), client in self.executor._clients.items() if name == "/drone/control/reboot")
        self.assertEqual(len(reboot_client.requests), 1)
        self.assertEqual(self.zero_count, 1)

    def test_duplicate_pending_action_is_not_sent_to_ros_twice(self) -> None:
        takeoff_client = next(client for (_kind, name), client in self.executor._clients.items() if name == "/drone/control/takeoff")
        future = DeferredFuture()
        takeoff_client.next_future = future
        results = []
        payload = {"action": "takeoff", "relative_altitude_m": 2.0}
        self.assertEqual(self.executor.execute_async("hub", 10, payload, results.append), (True, None))
        self.assertEqual(self.executor.execute_async("hub", 10, payload, results.append), (True, None))
        self.assertEqual(len(takeoff_client.requests), 1)
        future.finish(Response())
        self.assertEqual(results[0][:2], ("accepted", "ACCEPTED"))

    def test_stop_supersedes_late_action_result(self) -> None:
        self.telemetry.landed, self.telemetry.in_air = False, True
        offboard_client = next(client for (_kind, name), client in self.executor._clients.items() if name == "/drone/control/offboard")
        start_future = DeferredFuture()
        offboard_client.next_future = start_future
        action_results = []
        self.assertEqual(
            self.executor.execute_async("hub", 11, {"action": "velocity_control_start"}, action_results.append),
            (True, None),
        )
        stop_results = []
        self.assertEqual(self.executor.execute_async("hub", 12, {"action": "land"}, stop_results.append)[0], True)
        self.assertEqual(self.zero_count, 1)
        start_future.finish(Response())
        self.assertEqual(action_results[0][:2], ("unknown", "RESULT_UNKNOWN"))

    def test_ros_failure_is_reported_as_execution_failed(self) -> None:
        takeoff_client = next(client for (_kind, name), client in self.executor._clients.items() if name == "/drone/control/takeoff")
        future = DeferredFuture()
        takeoff_client.next_future = future
        results = []
        self.executor.execute_async("hub", 13, {"action": "takeoff", "relative_altitude_m": 2.0}, results.append)
        future.finish(error=RuntimeError("service timeout"))
        self.assertEqual(results[0][:2], ("failed", "EXECUTION_FAILED"))


if __name__ == "__main__":
    unittest.main()
