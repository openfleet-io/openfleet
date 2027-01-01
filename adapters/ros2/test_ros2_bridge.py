import unittest

from openfleet_ros2_bridge import (
    extract_goal_waypoint_for_robot,
    navsat_detection_to_publish_payload,
)


class Ros2BridgeTest(unittest.TestCase):
    def test_navsat_detection_maps_to_openfleet_entity(self) -> None:
        payload = navsat_detection_to_publish_payload(
            robot_id="ugv-1",
            classification="Thermal Person",
            confidence=1.4,
            lat_deg=37.4285,
            lon_deg=-122.1682,
            position_std_m=1.2,
        )
        self.assertEqual(payload["source_sensor"], "ros2:ugv-1")
        self.assertEqual(payload["track"]["confidence"], 1.0)
        self.assertAlmostEqual(payload["track"]["lat_deg"], 37.4285)

    def test_extracts_active_waypoint_for_matching_robot(self) -> None:
        snap = {
            "entities": [
                {
                    "id": "ugv-1",
                    "mission_task": {
                        "waypoints": [
                            {"lat_deg": 37.429, "lon_deg": -122.167, "alt_rel_m": 0.0}
                        ]
                    },
                }
            ]
        }
        wp = extract_goal_waypoint_for_robot(snap, "ugv-1")
        self.assertIsNotNone(wp)
        assert wp is not None
        self.assertAlmostEqual(wp["lat_deg"], 37.429)
        self.assertIsNone(extract_goal_waypoint_for_robot(snap, "ugv-99"))


if __name__ == "__main__":
    unittest.main()
