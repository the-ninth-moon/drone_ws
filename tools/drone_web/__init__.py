"""Web-based PX4 drone control panel.

Operates a Flask server that renders a browser-friendly control interface.
It connects to the project's ROS 2 facade in the same way as the terminal-based
``drone_control.py`` tool — through ``/drone/*`` services and topics — and never
opens its own MAVLink connection.

Modules are split by responsibility so that each file owns one concern:
- ``ros_bridge``   – threaded ROS 2 node, shared state, service helpers
- ``flight_commands`` – discrete actions (arm, takeoff, land, offboard)
- ``velocity_control`` – continuous velocity setpoint publishing
- ``state_monitor``   – telemetry subscriptions that update the shared snapshot
- ``vins_service``    – fixed restart of ``drone-vins.service`` (ground only)
- ``vins_monitor``    – live VINS/EKF diagnostics snapshot
- ``vins_metrics``    – pure helpers for the VINS diagnostics inference
- ``reboot_profiles`` – whitelisted PX4 positioning presets for the reboot buttons
- ``app``             – Flask entry-point, routes, and SSE stream
"""
