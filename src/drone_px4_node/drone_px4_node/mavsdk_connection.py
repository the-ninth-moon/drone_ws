"""Owns the MAVSDK System and its asyncio event loop."""

import asyncio
import logging
import threading
from collections.abc import Callable

from mavsdk import System


class MavsdkConnection:
    # If PX4 does not report a connection within this many seconds the
    # attempt is abandoned and the mavsdk_server is rebuilt.  This is what
    # lets the node recover after a flight-controller reboot, when the USB
    # serial device disappears and re-enumerates (possibly as a different
    # ttyACM node) and a stale mavsdk_server would otherwise wait forever.
    CONNECT_TIMEOUT_S = 10.0

    def __init__(
        self,
        uri: str,
        on_telemetry: Callable[[str, object], None],
        on_connection: Callable[[bool, str], None],
        server_port: int = 50051,
    ):
        self.uri = uri
        # Each System() spawns its own mavsdk_server, and the default gRPC port
        # is shared by every node on the machine.  With a real aircraft
        # (serial) and a SITL instance running side by side, the second server
        # cannot bind 50051 and its client silently attaches to the *first*
        # vehicle's server -- SITL then reports the real aircraft's telemetry.
        # Give every graph its own port.
        self.server_port = int(server_port)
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
            self.system = System(port=self.server_port)
            telemetry_event = asyncio.Event()
            self._telemetry_event = telemetry_event
            try:
                # ``System.connect()`` blocks forever when the serial device
                # is absent (e.g. mid USB re-enumeration after a reboot), so
                # bound it as well and rebuild the mavsdk_server on timeout.
                await asyncio.wait_for(
                    self.system.connect(system_address=self.uri),
                    timeout=self.CONNECT_TIMEOUT_S,
                )
                if not await self._wait_for_connection():
                    raise RuntimeError(
                        f"PX4 did not connect within {self.CONNECT_TIMEOUT_S:.0f}s"
                    )
                backoff = 1.0
                # YOPO closes its position loop on /drone/telemetry/odometry.
                # PX4's default LOCAL_POSITION_NED rate left that feedback at
                # ~10 Hz, which shows up as stop-and-go motion; ask for 50 Hz so
                # the bridge can publish a fresh pose at its own 20 Hz.
                try:
                    await self.system.telemetry.set_rate_position_velocity_ned(50.0)
                except Exception as exc:  # noqa: BLE001
                    self._logger.warning(f"could not raise the NED telemetry rate: {exc}")
                self._on_connection(True, f"connected to {self.uri}")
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
                    asyncio.create_task(self._watch("health", self.system.telemetry.health)),
                    asyncio.create_task(self._watch("status_text", self.system.telemetry.status_text)),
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
                self._reap_server()
                self._on_connection(False, "disconnected")
            if not self._stop.is_set():
                self._logger.info(f"reconnecting in {backoff:.1f}s...")
                await asyncio.sleep(backoff)
                backoff = min(backoff * 2, max_backoff)

    async def _wait_for_connection(self) -> bool:
        """Wait up to ``CONNECT_TIMEOUT_S`` for PX4 to report connected.

        A stale ``mavsdk_server`` attached to a vanished serial device never
        reports connected, so bounding the wait lets ``_run`` tear it down and
        retry instead of hanging until the process is restarted.
        """
        async def _watch() -> bool:
            async for state in self.system.core.connection_state():
                if self._stop.is_set():
                    return False
                if state.is_connected:
                    return True
            return False

        try:
            return await asyncio.wait_for(_watch(), timeout=self.CONNECT_TIMEOUT_S)
        except asyncio.TimeoutError:
            return False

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
        try:
            async for state in self.system.core.connection_state():
                if self._stop.is_set():
                    return
                if not state.is_connected:
                    self._on_connection(False, "disconnected")
                    return
        except asyncio.CancelledError:
            return
        except Exception as exc:  # noqa: BLE001
            if not self._stop.is_set():
                self._logger.warning(f"connection state stream stopped: {exc}")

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

    def _reap_server(self) -> None:
        """Stop the mavsdk_server subprocess and reap it.

        ``System._stop_mavsdk_server()`` only sends SIGKILL; without a
        ``wait()`` the terminated child stays a zombie and every reconnect
        leaks one PID.  Capture the process before the call (which resets
        ``_server_process``) and reap it afterwards.
        """
        if self.system is None:
            return
        process = getattr(self.system, "_server_process", None)
        self.system._stop_mavsdk_server()
        if process is not None:
            try:
                process.wait(timeout=2.0)
            except Exception as exc:  # noqa: BLE001
                self._logger.debug(f"mavsdk_server reap completed with: {exc}")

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
                self._reap_server()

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
