"""Explicit, non-default launcher for the candidate UDP Control Protocol V1 agent."""

from __future__ import annotations

import argparse
import logging
import sys

import rclpy
from rclpy.executors import ExternalShutdownException

from .v1_drone_bridge import V1DroneBridge


def _load_config(path: str) -> dict:
    try:
        import yaml
    except ImportError:
        print("PyYAML is required; install with: pip install pyyaml", file=sys.stderr)
        raise SystemExit(2)
    with open(path, encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def main() -> int:
    parser = argparse.ArgumentParser(description="explicit UDP Control Protocol V1 agent launcher")
    parser.add_argument("--config", required=True, help="reviewed V1 YAML configuration")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(name)s] %(levelname)s: %(message)s")
    rclpy.init()
    node = V1DroneBridge(_load_config(args.config))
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
