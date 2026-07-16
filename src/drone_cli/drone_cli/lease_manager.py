"""Control lease management — auto acquire/release, transparent to user."""

import uuid
import rclpy
from drone_interfaces.srv import AcquireControl, ReleaseControl


class LeaseManager:
    def __init__(self, node):
        self.node = node
        self.lease_id = None
        self._acquire = node.create_client(AcquireControl, "/drone/control/acquire_control")
        self._release = node.create_client(ReleaseControl, "/drone/control/release_control")

    def _wait_service(self, client, name, timeout=3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{name} service not available")

    def acquire(self, priority=100, duration=10.0):
        """Get a fresh lease without silently preempting another controller."""
        self._wait_service(self._acquire, "AcquireControl")

        for _attempt in range(1):
            req = AcquireControl.Request()
            req.requester = f"cli_{uuid.uuid4().hex[:6]}"
            req.priority = priority
            req.requested_duration.sec = int(duration)
            req.requested_duration.nanosec = 0

            future = self._acquire.call_async(req)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            if not future.done():
                raise RuntimeError("AcquireControl timed out")
            resp = future.result()
            if resp.granted:
                self.lease_id = resp.lease_id
                return resp.lease_id
            raise RuntimeError(f"Lease denied: {resp.reason}")
        raise RuntimeError("Lease denied")

    def release(self):
        if not self.lease_id:
            return
        self._wait_service(self._release, "ReleaseControl")
        req = ReleaseControl.Request()
        req.lease_id = self.lease_id
        future = self._release.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.lease_id = None
