"""Entry-point for the PX4 onboard phone-bridge.

Usage::

    python3 -m drone_client --config tools/drone_client/config.yaml
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException


def _load_config(path: str) -> dict:
    """Load a YAML configuration file (requires PyYAML)."""
    try:
        import yaml
    except ImportError:
        print("PyYAML is required; install with: pip install pyyaml", file=sys.stderr)
        raise SystemExit(2)

    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="PX4 onboard UDP Control Protocol V1 agent (UDP ↔ ROS 2 /drone/*)"
    )
    parser.add_argument(
        "--config",
        default="tools/drone_client/config.yaml",
        help="path to YAML configuration (default: tools/drone_client/config.yaml)",
    )
    parser.add_argument(
        "--hub-host",
        help="override the reviewed config Hub host (for the V1 launcher script)",
    )
    parser.add_argument(
        "--hub-port",
        type=int,
        help="override the reviewed config Hub UDP port (for the V1 launcher script)",
    )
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

    # Resolve tools/ on sys.path so the drone_client package is importable
    # when run as ``python3 -m drone_client`` from the workspace root.
    _tools = str(Path(__file__).resolve().parent.parent)
    if _tools not in sys.path:
        sys.path.insert(0, _tools)

    from drone_client.v1_drone_bridge import V1DroneBridge  # noqa: E402

    rclpy.init()
    node = V1DroneBridge(config)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
