#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from scipy.interpolate import CubicSpline
import matplotlib.pyplot as plt

class PathFollower(Node):
    def __init__(self):
        super().__init__('follow_path_node')

        # Declare a parameter called 'waypoints'
        self.declare_parameter('waypoints', [])

        # Read waypoints parameter
        waypoints = self.get_parameter('waypoints').get_parameter_value().string_array_value
        if not waypoints:
            self.get_logger().warn("No waypoints provided, using default")
            waypoints = ["0,0", "1,0.5", "2.5,1.0", "3.5,1.2", "4.5,0.8"]

        # Convert string array to float tuples
        self.waypoints = [tuple(map(float, w.split(','))) for w in waypoints]

        # Generate smoothed path
        self.path = self.smooth_path(self.waypoints, resolution=300)

        # Optional: plot for testing
        self.plot_path()

    def smooth_path(self, waypoints, resolution=300, closed=False):
        wps = np.asarray(waypoints, dtype=float)
        seg = np.linalg.norm(wps[1:] - wps[:-1], axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        if s[-1] == 0.0:
            return np.repeat(wps[:1], resolution, axis=0)
        s /= s[-1]
        s_fine = np.linspace(0.0, 1.0, resolution)
        bc = "periodic" if closed else "not-a-knot"
        csx = CubicSpline(s, wps[:, 0], bc_type=bc)
        csy = CubicSpline(s, wps[:, 1], bc_type=bc)
        xs = csx(s_fine)
        ys = csy(s_fine)
        return np.stack([xs, ys], axis=1)

    def plot_path(self):
        plt.figure(figsize=(8,5))
        wps = np.array(self.waypoints)
        plt.plot(wps[:,0], wps[:,1], 'ro', label='Waypoints')
        plt.plot(self.path[:,0], self.path[:,1], 'b-', label='Smoothed Path')
        plt.xlabel('X')
        plt.ylabel('Y')
        plt.title('Path from Launch Parameter')
        plt.legend()
        plt.grid(True)
        plt.axis('equal')
        plt.show()


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
