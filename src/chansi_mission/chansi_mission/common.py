import json
import math
import os

import rclpy
import yaml


def default_scenario_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("chansi_mission"), "config", "scenario.yaml")
    except Exception:  # running from source
        return os.path.join(os.path.dirname(__file__), "..", "config", "scenario.yaml")


def load_scenario(path=""):
    with open(path or default_scenario_path()) as f:
        return yaml.safe_load(f)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def dumps(d):
    return json.dumps(d, separators=(",", ":"))


def smoothstep(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def run_node(cls):
    """Spin one node until Ctrl-C / launch shutdown, exiting without a traceback."""
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():      # a real error, not the context being shut down under us
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
