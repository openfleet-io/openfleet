# OpenFleet ROS 2 Adapter (`adapters/ros2`)

Bridges standard ROS 2 Humble / Jazzy robotics stacks (UGVs running Nav2, PX4-ROS2 drones, USVs, and perception nodes) into an OpenFleet multi-domain fleet with zero custom C++ glue.

## Quickstart
```bash
source /opt/ros/jazzy/setup.bash
python3 adapters/ros2/openfleet_ros2_bridge.py --c2 http://127.0.0.1:8080 --robot-id ugv-1
```

## Topics Bridged
- **Inbound (`ROS 2 -> OpenFleet`):** `/openfleet/detection_navsat` (`sensor_msgs/NavSatFix`) -> `POST /api/entities/publish` (`fleet.v1.Track`)
- **Outbound (`OpenFleet -> ROS 2`):** Active OpenFleet `MissionTask.waypoints[0]` -> `/openfleet/goal_navsat` (`sensor_msgs/NavSatFix`)
