"""OpenFleet <-> ROS 2 (Humble / Jazzy) Bridge Adapter.

Translates standard ROS 2 messages (`sensor_msgs/NavSatFix`, `vision_msgs/Detection2DArray`,
and `geometry_msgs/PoseStamped`) into OpenFleet Open Integration API tracks/entities and forwards
OpenFleet mission waypoints back to ROS 2 navigation stacks (Nav2 / PX4-ROS2 / Autoware).

Pure conversion helpers are decoupled from `rclpy` so they can be unit-tested in CI without a
full ROS 2 workspace installed.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any

_SDK_DIR = Path(__file__).resolve().parents[2] / "sdk" / "python"
if str(_SDK_DIR) not in sys.path:
    sys.path.insert(0, str(_SDK_DIR))

from openfleet_sdk import OpenFleetClient


def navsat_detection_to_publish_payload(
    *,
    robot_id: str,
    classification: str,
    confidence: float,
    lat_deg: float,
    lon_deg: float,
    position_std_m: float = 2.0,
    heading_deg: float = 0.0,
) -> dict[str, Any]:
    """Converts a ROS 2 NavSatFix + vision detection into an OpenFleet `/api/entities/publish` body."""
    return {
        "id": f"ros2-{robot_id}-{classification.lower().replace(' ', '-')}",
        "source_sensor": f"ros2:{robot_id}",
        "track": {
            "classification": classification,
            "confidence": max(0.0, min(1.0, float(confidence))),
            "lon_deg": float(lon_deg),
            "lat_deg": float(lat_deg),
            "position_std_m": max(0.5, float(position_std_m)),
            "heading_deg": float(heading_deg),
        },
    }


def extract_goal_waypoint_for_robot(
    state_snapshot: dict[str, Any], robot_id: str
) -> dict[str, float] | None:
    """Extracts the active OpenFleet mission waypoint for a ROS 2 robot (`ugv-1`, `drone-1`, etc.)."""
    for ent in state_snapshot.get("entities", []):
        if ent.get("id") != robot_id:
            continue
        task = ent.get("mission_task") or {}
        waypoints = task.get("waypoints") or []
        if waypoints:
            wp = waypoints[0]
            return {
                "lat_deg": float(wp.get("lat_deg", 0.0)),
                "lon_deg": float(wp.get("lon_deg", 0.0)),
                "alt_rel_m": float(wp.get("alt_rel_m", 0.0)),
            }
    return None


def run_ros2_node(c2_url: str, robot_id: str) -> int:
    """Runs the live ROS 2 node bridging `/openfleet/navsat` and `/openfleet/goal_navsat`."""
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import NavSatFix
    except ImportError:
        print(
            "[OpenFleet ROS2] rclpy not found in this Python environment. "
            "Source /opt/ros/jazzy/setup.bash (or humble) before running live ROS 2 mode."
        )
        return 1

    client = OpenFleetClient(c2_url)
    rclpy.init()

    class OpenFleetRos2Bridge(Node):
        def __init__(self) -> None:
            super().__init__(f"openfleet_bridge_{robot_id.replace('-', '_')}")
            self.goal_pub = self.create_publisher(NavSatFix, "/openfleet/goal_navsat", 10)
            self.create_subscription(NavSatFix, "/openfleet/detection_navsat", self._on_det, 10)
            self.create_timer(1.0, self._poll_goal)

        def _on_det(self, msg: NavSatFix) -> None:
            payload = navsat_detection_to_publish_payload(
                robot_id=robot_id,
                classification="ROS2 Detection",
                confidence=0.88,
                lat_deg=msg.latitude,
                lon_deg=msg.longitude,
            )
            client.publish_entity(payload)

        def _poll_goal(self) -> None:
            snap = client.get_state()
            goal = extract_goal_waypoint_for_robot(snap, robot_id)
            if goal:
                out = NavSatFix()
                out.latitude = goal["lat_deg"]
                out.longitude = goal["lon_deg"]
                out.altitude = goal["alt_rel_m"]
                self.goal_pub.publish(out)

    node = OpenFleetRos2Bridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="OpenFleet <-> ROS 2 Bridge")
    parser.add_argument("--c2", default="http://127.0.0.1:8080")
    parser.add_argument("--robot-id", default="ugv-1")
    args = parser.parse_args()
    return run_ros2_node(args.c2, args.robot_id)


if __name__ == "__main__":
    raise SystemExit(main())
