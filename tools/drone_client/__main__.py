"""Entry-point for the PX4 onboard UDP Control Protocol v2.1 agent (ROS 2)."""

from __future__ import annotations

import argparse
import logging
import sys

import rclpy
from rclpy.executors import ExternalShutdownException

from .v2_drone_bridge import DroneV2Bridge


def _load_config(path: str) -> dict:
    try:
        import yaml
    except ImportError:
        print("PyYAML is required; install with: pip install pyyaml", file=sys.stderr)
        raise SystemExit(2)

    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="PX4 onboard UDP Control Protocol v2.1 agent (UDP <-> ROS 2 /drone/*)"
    )
    parser.add_argument(
        "--config",
        default="tools/drone_client/config.yaml",
        help="path to YAML configuration (default: tools/drone_client/config.yaml)",
    )
    parser.add_argument("--hub-host", help="override configured Hub host")
    parser.add_argument("--hub-port", type=int, help="override configured Hub UDP port")
    parser.add_argument("--local-port", type=int, help="override local agent UDP port")
    parser.add_argument("--drone-id", help="override configured drone_id")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(name)s] %(levelname)s: %(message)s",
    )

    config = _load_config(args.config)
    agent_config = config.get("drone_client")
    if not isinstance(agent_config, dict):
        agent_config = config
    if args.hub_host is not None:
        agent_config["hub_host"] = args.hub_host
    if args.hub_port is not None:
        agent_config["hub_port"] = args.hub_port
    if args.local_port is not None:
        agent_config["local_port"] = args.local_port
    if args.drone_id is not None:
        agent_config["drone_id"] = args.drone_id

    rclpy.init()
    node = None
    try:
        node = DroneV2Bridge(config)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
