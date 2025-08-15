# FollowPath ROS2 Node

## Overview

`FollowPath` is a ROS2 node that allows a mobile robot to follow user-defined waypoints with a smooth, interpolated path. It also visualizes the path in RViz and provides basic obstacle avoidance using LiDAR/PointCloud2 data.

**Features:**

- Accept waypoints from RViz (`/clicked_point`)
- Smooth path generation using cubic splines
- Real-time path following with proportional control
- Obstacle detection and avoidance
- Path visualization in RViz using `Marker`

---

## Requirements

- ROS2 (tested on Humble/Foxy)
- Python 3.x
- Python packages:
  - `numpy`
  - `scipy`
  - `sensor_msgs_py`

Install Python dependencies:

```bash
pip install numpy scipy

Setup:

Clone or copy the package into your ROS2 workspace:

cd ~/ros2_ws/src
git clone <your-repo-url> path_tracker


Build the workspace:

cd ~/ros2_ws
colcon build --symlink-install


Source your workspace:

source install/setup.bash

Running the Node


ros2 launch path_tracker lauch.py

Launch your robot and ensure the following topics are available:

/odom → Odometry of the robot

/laser_controller/out → LiDAR or PointCloud2 data

/cmd_vel → Velocity commands to the robot

Run the node:

ros2 run path_tracker follow_path



Open RViz and set up the following:

Add the Odometry topic (/odom) to visualize the robot

Add the PointCloud2 topic (/laser_controller/out) to visualize obstacles

Add the Marker topic (/path_marker) to visualize the planned path

Use the Publish Point tool to click waypoints on the map

After adding enough waypoints, the robot will automatically follow the smoothed path and avoid obstacles.

Parameters

required_waypoints (int, default=5): Minimum waypoints before smoothing

num_points (int, default=200): Number of points in the smooth path

min_spacing (float, default=0.3 m): Minimum distance between consecutive smooth points






Notes

Ensure your robot frame and RViz frames match (odom recommended)

Adjust control gains and obstacle thresholds for your robot

The path is visualized in green in RViz