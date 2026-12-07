#!/usr/bin/env python3
"""Record the trajectory of each robot, show it in RViz, and save it when the node stops.

  in:  /<robot>/state_estimation (nav_msgs/Odometry, the pose of the lidar)
  out: /<robot>/trajectory (nav_msgs/Path, map frame, latched), where the robot has been, a little
       above the ground under it so that it shows over the terrain
       when the node stops: the distance and time of each robot, and, if `directory` is set,
       <directory>/<robot>.csv with t (s since the first pose), x, y, z (of the ground), yaw
"""

import csv
import math
import os
import signal

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# The lidar above the ground, as in robot_sim
SENSOR_HEIGHT = {"wheel": 0.75, "quadruped": 0.4}
SPACING = 0.05  # m between two points of a trajectory
LIFT = 0.15     # m above the ground, over the terrain of the planner (0.1 m)
PERIOD = 0.5    # s between two publications of a trajectory


class Trajectory(Node):
    def __init__(self):
        super().__init__("trajectory")
        robots = self.declare_parameter("robots", [""]).value
        self.directory = self.declare_parameter("directory", "").value
        self.points = {robot: [] for robot in robots}  # (t, x, y, z of the ground, yaw)
        self.length = {robot: 0.0 for robot in robots}
        self.paths = {robot: self.create_publisher(Path, f"/{robot}/trajectory", LATCHED)
                      for robot in robots}
        self.changed = set()
        self.start = None
        for robot in robots:
            self.create_subscription(
                Odometry, f"/{robot}/state_estimation",
                lambda msg, robot=robot: self.on_pose(robot, msg), 10)
        self.create_timer(PERIOD, self.publish)

    def on_pose(self, robot, msg):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.start is None:
            self.start = stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        ground = p.z - SENSOR_HEIGHT.get(robot, 0.0)
        points = self.points[robot]
        if points:
            _, x, y, z, _ = points[-1]
            step = math.dist((x, y, z), (p.x, p.y, ground))
            if step < SPACING:
                return
            self.length[robot] += step
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        points.append((stamp - self.start, p.x, p.y, ground, yaw))
        self.changed.add(robot)

    def publish(self):
        for robot in self.changed:
            path = Path()
            path.header.frame_id = "map"
            path.header.stamp = self.get_clock().now().to_msg()
            for _, x, y, z, yaw in self.points[robot]:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.position.z = z + LIFT
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                path.poses.append(pose)
            self.paths[robot].publish(path)
        self.changed.clear()

    def summary(self):
        for robot, points in self.points.items():
            duration = points[-1][0] - points[0][0] if points else 0.0
            self.get_logger().info(
                f"{robot}: {self.length[robot]:.1f} m in {duration:.0f} s")
        if not self.directory:
            return
        os.makedirs(self.directory, exist_ok=True)
        for robot, points in self.points.items():
            name = os.path.join(self.directory, f"{robot}.csv")
            with open(name, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["t", "x", "y", "z", "yaw"])
                writer.writerows([f"{v:.3f}" for v in point] for point in points)
            self.get_logger().info(f"{robot}: trajectory saved to {name}")


def main():
    # Ctrl-C, or the end of the launch, stops the spinning but not rclpy, which the summary needs
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Trajectory()

    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while True:  # with a timeout, so that the signals get handled
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
