"""Owns the MAVSDK System and its asyncio event loop."""

import asyncio
import logging
import threading
from collections.abc import Callable

from mavsdk import System


class MavsdkConnection:
    def __init__(self, uri: str, on_telemetry: Callable[[str, object], None], on_connection: Callable[[bool, str], None]):
        self.uri = uri
        self._on_telemetry = on_telemetry
        self._on_connection = on_connection
        self._logger = logging.getLogger("drone_px4_node.mavsdk")
        self._loop = None
        self._thread = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self.system = None
        self._tasks = []
        self._main_task = None
        self._telemetry_event = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._thread_main, name="mavsdk-loop", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=5.0)

    def _thread_main(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._ready.set()
        try:
            self._main_task = self._loop.create_task(self._run())
            self._loop.run_until_complete(self._main_task)
        finally:
            self._loop.close()

    async def _run(self) -> None:
        backoff = 1.0
        max_backoff = 16.0
        while not self._stop.is_set():
            self.system = System()
            telemetry_event = asyncio.Event()
            self._telemetry_event = telemetry_event
            try:
                await self.system.connect(system_address=self.uri)
                connected = False
                async for state in self.system.core.connection_state():
                    if state.is_connected:
                        connected = True
                        self._on_connection(True, f"connected to {self.uri}")
                        break
                if not connected:
                    raise RuntimeError("connection stream ended before PX4 connected")
                self._tasks = [
                    asyncio.create_task(self._watch_connection()),
                    asyncio.create_task(self._watch("position", self.system.telemetry.position)),
                    asyncio.create_task(self._watch("position_velocity_ned", self.system.telemetry.position_velocity_ned)),
                    asyncio.create_task(self._watch("attitude_quaternion", self.system.telemetry.attitude_quaternion)),
                    asyncio.create_task(self._watch("attitude_euler", self.system.telemetry.attitude_euler)),
                    asyncio.create_task(self._watch("imu", self.system.telemetry.imu)),
                    asyncio.create_task(self._watch("battery", self.system.telemetry.battery)),
                    asyncio.create_task(self._watch("gps_info", self.system.telemetry.gps_info)),
                    asyncio.create_task(self._watch("armed", self.system.telemetry.armed)),
                    asyncio.create_task(self._watch("in_air", self.system.telemetry.in_air)),
                    asyncio.create_task(self._watch("landed_state", self.system.telemetry.landed_state)),
                    asyncio.create_task(self._watch("flight_mode", self.system.telemetry.flight_mode)),
                    asyncio.create_task(self._telemetry_watchdog(telemetry_event)),
                ]
                # Any task ending (disconnect, stream failure, or telemetry
                # watchdog timeout) tears down the remaining streams and
                # enters the reconnect backoff below.
                await asyncio.wait(self._tasks, return_when=asyncio.FIRST_COMPLETED)
            except asyncio.CancelledError:
                return
            except Exception as exc:  # noqa: BLE001
                self._logger.warning(f"MAVSDK connection attempt failed: {exc}")
            finally:
                self._telemetry_event = None
                await self._cancel_tasks()
                await self._close_grpc_channel()
                if self.system is not None:
                    self.system._stop_mavsdk_server()
                self._on_connection(False, "disconnected")
            if not self._stop.is_set():
                self._logger.info(f"reconnecting in {backoff:.1f}s...")
                await asyncio.sleep(backoff)
                backoff = min(backoff * 2, max_backoff)

    async def _telemetry_watchdog(self, event: asyncio.Event) -> None:
        """Force a reconnect if no telemetry arrives within 5 seconds."""
        while not self._stop.is_set():
            try:
                await asyncio.wait_for(event.wait(), timeout=5.0)
                event.clear()
            except asyncio.TimeoutError:
                self._logger.warning("no telemetry received for 5s, forcing reconnect")
                return

    async def _watch_connection(self) -> None:
        async for state in self.system.core.connection_state():
            if self._stop.is_set():
                return
            if not state.is_connected:
                self._on_connection(False, "disconnected")
                return

    async def _cancel_tasks(self) -> None:
        tasks = list(self._tasks)
        self._tasks = []
        for task in tasks:
            if not task.done():
                task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)

    async def _close_grpc_channel(self) -> None:
        """Close the shared MAVSDK asyncio channel before its loop exits."""
        if self.system is None:
            return
        core = self.system._plugins.get("core")
        channel = getattr(getattr(core, "_stub", None), "_channel", None)
        if channel is not None:
            try:
                await channel.close(grace=0.2)
                await asyncio.sleep(0.2)
            except Exception as exc:  # noqa: BLE001
                self._logger.debug(f"MAVSDK channel close completed with: {exc}")

    async def _watch(self, name: str, stream_factory) -> None:
        try:
            async for value in stream_factory():
                if self._stop.is_set():
                    return
                event = self._telemetry_event
                if event is not None:
                    event.set()
                self._on_telemetry(name, value)
        except asyncio.CancelledError:
            return
        except Exception as exc:  # noqa: BLE001
            if not self._stop.is_set():
                self._logger.warning(f"telemetry stream {name} stopped: {exc}")

    def submit(self, coroutine):
        if self._loop is None or self._stop.is_set():
            return None
        return asyncio.run_coroutine_threadsafe(coroutine, self._loop)

    def stop(self) -> None:
        self._stop.set()
        if self._loop and self._loop.is_running() and not self._loop.is_closed():
            async def shutdown_loop():
                await self._cancel_tasks()
                current = asyncio.current_task()
                for task in asyncio.all_tasks():
                    if task is not current and task is not self._main_task:
                        task.cancel()
                # Give gRPC cancellation callbacks one event-loop turn before
                # closing the channel and MAVSDK server.
                await asyncio.sleep(0)
                await self._close_grpc_channel()
                if self.system is not None:
                    self.system._stop_mavsdk_server()

            future = asyncio.run_coroutine_threadsafe(shutdown_loop(), self._loop)
            try:
                future.result(timeout=3.0)
            except Exception as exc:  # noqa: BLE001
                self._logger.debug(f"MAVSDK shutdown completed with: {exc}")
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        # A broken gRPC backend should not keep process shutdown blocked
        # forever.  Normally _run observes _stop and exits before this path.
        if self._thread and self._thread.is_alive() and self._loop and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=1.0)
