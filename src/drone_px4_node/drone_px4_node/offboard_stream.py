"""MAVSDK Offboard velocity stream with a 300 ms watchdog."""

import asyncio
import logging
import time

from mavsdk.offboard import VelocityBodyYawspeed

from .frame_transform import ros_body_to_mavsdk, ros_odom_to_mavsdk_body


class OffboardStream:
    def __init__(self, system, command_store, yaw_getter):
        self._system = system
        self._commands = command_store
        self._yaw_getter = yaw_getter
        self._active = False
        self._task = None
        self._logger = logging.getLogger("drone_px4_node.offboard")

    @property
    def active(self) -> bool:
        """True while setpoints are being streamed to PX4."""
        return self._active

    async def start(self) -> None:
        if self._active:
            return
        await self._system.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
        await self._system.offboard.start()
        self._active = True
        self._task = asyncio.create_task(self._run())

    async def stop(self) -> None:
        was_active = self._active or self._task is not None
        self._active = False
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        if was_active:
            try:
                await self._system.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
                await self._system.offboard.stop()
            except Exception as exc:  # noqa: BLE001
                self._logger.warning(f"failed to stop offboard: {exc}")

    async def _run(self) -> None:
        while self._active:
            command, fresh = self._commands.get()
            if not fresh:
                command.x = command.y = command.z = command.yaw_rate = 0.0
            yaw = self._yaw_getter()
            if command.frame_id == "odom":
                velocity = ros_odom_to_mavsdk_body(command.x, command.y, command.z, command.yaw_rate, yaw)
            else:
                velocity = ros_body_to_mavsdk(command.x, command.y, command.z, command.yaw_rate)
            try:
                await self._system.offboard.set_velocity_body(
                    VelocityBodyYawspeed(
                        velocity.forward_m_s,
                        velocity.right_m_s,
                        velocity.down_m_s,
                        velocity.yaw_speed_deg_s,
                    )
                )
            except Exception as exc:  # noqa: BLE001
                self._logger.warning(f"offboard setpoint failed: {exc}")
                self._active = False
                return
            await asyncio.sleep(0.05)
