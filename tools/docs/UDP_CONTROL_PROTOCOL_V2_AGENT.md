# UDP Control Protocol v2.1 agent

The ROS 2 Humble agent uses wire version 2. It reads /drone/state and
uses /drone services and /drone/cmd_vel to control the PX4 node.

Start the corresponding PX4 and ROS stack first. Use
./start_connect_server_sim.sh for SITL (ROS Domain 42, Hub 127.0.0.1:8081)
or ./start_connect_server_hard.sh for hardware (ROS Domain 0, config.yaml).
Set HUB_HOST, HUB_PORT, LOCAL_PORT, AGENT_CONFIG or ROS_DOMAIN_ID to override
deployment settings. Use UDP v2.1 only on a trusted network.

Takeoff and landing each declare a 30 second timeout. Goto accepts heights
between 0.5 and 30 m and rejects out-of-range values. Landing blocks takeoff
and completes on confirmed touchdown. Stale or disconnected flight_phase
is null. An undeclared extension returns UNSUPPORTED_ACTION.

Build and run unit tests from the workspace root:

    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    source install/setup.bash
    pytest -v tools/drone_client/tests

Start headless PX4 SITL, the ROS node and the SITL agent. Run the protocol
repository harness:

    python3 conformance.py --agent 127.0.0.1:8090 --listen 127.0.0.1:8081 --drone-id px4-drone-01 --profile real
