#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry 
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import math
import numpy as np
from scipy.interpolate import CubicSpline
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point
import matplotlib.pyplot as plt


def smooth_path(waypoints, num_points=300, min_spacing=0.3):
    """
    Generate smooth cubic spline path and return waypoints spaced apart.
    """
    waypoints = np.array(waypoints)
    x = waypoints[:, 0]
    y = waypoints[:, 1]

    # Parameterize path
    distances = np.cumsum(np.sqrt(np.diff(x, prepend=x[0])**2 + np.diff(y, prepend=y[0])**2))
    distances -= distances[0]

    cs_x = CubicSpline(distances, x)
    cs_y = CubicSpline(distances, y)

    t_new = np.linspace(0, distances[-1], num_points)
    x_smooth = cs_x(t_new)
    y_smooth = cs_y(t_new)

    # Downsample: keep points at least min_spacing apart
    smooth_points = []
    last_point = None
    for px, py in zip(x_smooth, y_smooth):
        if last_point is None or math.hypot(px - last_point[0], py - last_point[1]) >= min_spacing:
            smooth_points.append((px, py))
            last_point = (px, py)

    return smooth_points

def plot_path(raw_waypoints, smooth_waypoints, filename="path_plot.png"):
    """
    Plots raw waypoints and smoothed path and saves to file.
    """
    raw_waypoints = np.array(raw_waypoints)
    smooth_waypoints = np.array(smooth_waypoints)

    plt.figure(figsize=(8, 6))
    # Plot raw waypoints
    if len(raw_waypoints) > 0:
        plt.scatter(raw_waypoints[:, 0], raw_waypoints[:, 1], color='red', label='Raw Waypoints', zorder=5)
    # Plot smooth path
    if len(smooth_waypoints) > 0:
        plt.plot(smooth_waypoints[:, 0], smooth_waypoints[:, 1], color='blue', linewidth=2, label='Smoothed Path')
        plt.scatter(smooth_waypoints[:, 0], smooth_waypoints[:, 1], color='blue', s=10)

    plt.title("Waypoints and Smoothed Path")
    plt.xlabel("X (meters)")
    plt.ylabel("Y (meters)")
    plt.legend()
    plt.grid(True)
    plt.axis('equal')
    plt.savefig(filename)
    plt.close()
    print(f"[INFO] Path plot saved to {filename}")


class FollowPath(Node):
    def __init__(self):
        super().__init__('follow_path')
        self.raw_waypoints = []   # Discrete clicked points
        self.waypoints = []       # Smoothed path
        self.current_pose = (0.0, 0.0, 0.0)  # x, y, yaw
        self.obstacle_distance = float('inf')
        self.required_waypoints = 5   # Wait for N waypoints before smoothing
        self.saved=False
        # Subscribers
        self.create_subscription(PointStamped, '/clicked_point', self.waypoint_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PointCloud2, '/laser_controller/out', self.scan_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_marker_pub = self.create_publisher(Marker, '/path_marker', 10)

        # Timer to call follow loop at 10 Hz
        self.timer = self.create_timer(0.1, self.follow_loop)
        
    def waypoint_callback(self, msg):
        x, y = msg.point.x, msg.point.y
        self.raw_waypoints.append((x, y))
        self.get_logger().info(f'Added waypoint: ({x:.2f}, {y:.2f})')

        # Once N waypoints are collected, smooth the path
        if len(self.raw_waypoints) >= self.required_waypoints:
            self.waypoints = smooth_path(self.raw_waypoints, num_points=200)
            self.get_logger().info("Smoothed path generated.")

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.current_pose = (x, y, yaw)

    def scan_callback(self, msg):
        front_distance = float('inf')
        for point in point_cloud2.read_points(msg, field_names=["x", "y", "z"], skip_nans=True):
            x, y, z = point
            if x > 0 and abs(y/x) <= math.tan(math.radians(30)):  # within ±30° cone
                dist = math.hypot(x, y)
                if dist < front_distance:
                    front_distance = dist
        self.obstacle_distance = front_distance

    def follow_loop(self):
        cmd = Twist()
        # No path → stop
        if not self.waypoints:
            self.cmd_pub.publish(cmd)
            return
        if not self.saved:
            plot_path(self.raw_waypoints, self.waypoints, filename="path_plot.png")
            self.saved=True
        target = self.waypoints[0]
        x, y, yaw = self.current_pose
        dx = target[0] - x
        dy = target[1] - y
        distance_to_target = math.hypot(dx, dy)
        angle_to_target = math.atan2(dy, dx)
        # Obstacle avoidance
        obstacle_gain = 0.5
        if self.obstacle_distance < 1.0:  # only consider close obstacles
            self.get_logger().warn("obstacles.")
            # steer away proportionally to how close the obstacle is
            repulsive_angle = 0.5 / max(self.obstacle_distance, 0.1)
            # randomly pick direction away (left/right) or based on point cloud
            if dx*math.sin(yaw) - dy*math.cos(yaw) > 0:
                repulsive_angle *= -1
        else:
            repulsive_angle = 0.0

        # --- Combine goal and repulsive angles ---
        angular_command = 1.5*(angle_to_target - yaw) + repulsive_angle
        cmd.angular.z = np.clip(angular_command, -1.0, 1.0)

        # --- Linear velocity slows down near obstacles or waypoint ---
        cmd.linear.x = min(0.3, 0.5*distance_to_target)
        if self.obstacle_distance < 0.5:
            cmd.linear.x *= 0.3  # slow down near obstacle

        self.cmd_pub.publish(cmd)
        self.publish_path_marker()
        

        # Current goal
        

        # Normalize heading error to [-pi, pi]
        heading_error = angle_to_target - yaw
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

        # Check if waypoint is reached
        if distance_to_target < 0.2:
            self.get_logger().info(f"Reached waypoint: ({target[0]:.2f}, {target[1]:.2f})")
            self.waypoints.pop(0)

            # If it was the final waypoint → stop
            if not self.waypoints:
                self.get_logger().info("Final destination reached. Stopping.")
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                self.cmd_pub.publish(cmd)
                
            return

        # Proportional control
        cmd.linear.x = min(0.25, 0.5 * distance_to_target)

        # Reduce speed if large turn needed
        if abs(heading_error) > 0.5:
            cmd.linear.x *= 0.5  

        cmd.angular.z = 1.5 * heading_error
        self.cmd_pub.publish(cmd)
    def publish_path_marker(self):
        if not self.waypoints:
            return
        
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05  # line width
        marker.color = ColorRGBA()
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.points = [Point(x=pt[0], y=pt[1], z=0.0) for pt in self.waypoints] 

        self.path_marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = FollowPath()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
