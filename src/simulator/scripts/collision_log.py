#!/usr/bin/env python3
"""Log when a robot runs into the hall: its body overlaps a wall or a piece of furniture.

Neither robot has collision shapes in the simulation, so they go through things instead of hitting
them. This node checks the footprint of each robot, a rectangle along its heading, against the
collision boxes of the hall, at 20 Hz:
  in:  /<robot>/state_estimation (nav_msgs/Odometry)
  out: a warning when a contact begins, with the position, heading, waypoint and box, and a line
       when it ends, with how long it lasted and how deep the body went in. All contacts are
       summed up when the node stops.
A box counts if it reaches above the ground under the robot by more than `step`, so the steps and
the edge of the platform that the quadruped climbs do not, and if it starts below the top of the
body.
"""

import math
import os
import re
import signal
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

ENVIRONMENT = "hall"  # in environments

# Footprint (length, width), the pose above the ground, the height of the body above the ground,
# and the highest box that does not count, above the ground, all in m
ROBOTS = {
    "wheel": dict(length=0.61, width=0.58, pose_height=0.75, height=0.8, step=0.1),  # Scout Mini
    "quadruped": dict(length=0.7, width=0.31, pose_height=0.4, height=0.5, step=0.3),
}
PERIOD = 0.05  # s between two checks of a robot
SAMPLES = (15, 7)  # points of the footprint, along and across


def hall_boxes():
    """(lower corner, upper corner, centre, size) of the collision boxes of the hall."""
    path = os.path.join(get_package_share_directory("environments"), "meshes", ENVIRONMENT,
                        "model.sdf")
    with open(path) as f:
        sdf = f.read()
    boxes = []
    for pose, size in re.findall(
            r"<collision name=\"[^\"]*\"><pose>([^<]+)</pose><geometry><box><size>([^<]+)</size>",
            sdf):
        centre = np.array(pose.split()[:3], float)
        size = np.array(size.split(), float)
        boxes.append((centre - size / 2, centre + size / 2, centre, size))
    return boxes


class Contact:
    def __init__(self, start, box, position, yaw, depth):
        self.start = start
        self.box = box
        self.position = position
        self.yaw = yaw
        self.depth = depth
        self.last = start


class CollisionLog(Node):
    def __init__(self):
        super().__init__("collision_log")
        robots = self.declare_parameter("robots", list(ROBOTS)).value
        self.boxes = hall_boxes()
        self.waypoints = {}
        self.contacts = {}  # robot -> Contact going on
        self.done = []      # (robot, Contact) that are over
        self.checked = {}
        for robot in robots:
            if robot not in ROBOTS:
                continue
            self.create_subscription(
                Odometry, f"/{robot}/state_estimation",
                lambda msg, robot=robot: self.on_odometry(robot, msg), 20)
            self.create_subscription(
                PointStamped, f"/{robot}/way_point",
                lambda msg, robot=robot: self.waypoints.__setitem__(
                    robot, (msg.point.x, msg.point.y)), 5)
        along, across = SAMPLES
        self.unit = np.array([(a, b) for a in np.linspace(-0.5, 0.5, along)
                              for b in np.linspace(-0.5, 0.5, across)])
        self.get_logger().info(
            f"checking {', '.join(r for r in robots if r in ROBOTS)} against "
            f"{len(self.boxes)} boxes of the {ENVIRONMENT}")

    def footprint(self, robot, x, y, yaw):
        shape = ROBOTS[robot]
        local = self.unit * (shape["length"], shape["width"])
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([x + c * local[:, 0] - s * local[:, 1],
                         y + s * local[:, 0] + c * local[:, 1]], 1)

    def deepest(self, robot, x, y, z, yaw):
        """The box that the body is furthest into, and how far, or None."""
        shape = ROBOTS[robot]
        ground = z - shape["pose_height"]
        points = self.footprint(robot, x, y, yaw)
        best = None
        for low, high, centre, size in self.boxes:
            if high[2] <= ground + shape["step"] or low[2] >= ground + shape["height"]:
                continue
            inside = ((low[0] < points[:, 0]) & (points[:, 0] < high[0]) &
                      (low[1] < points[:, 1]) & (points[:, 1] < high[1]))
            if not inside.any():
                continue
            p = points[inside]
            depth = float(np.minimum(np.minimum(p[:, 0] - low[0], high[0] - p[:, 0]),
                                     np.minimum(p[:, 1] - low[1], high[1] - p[:, 1])).max())
            if best is None or depth > best[1]:
                best = ((centre, size), depth)
        return best

    def on_odometry(self, robot, msg):
        now = time.monotonic()
        if now - self.checked.get(robot, 0.0) < PERIOD:
            return
        self.checked[robot] = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        hit = self.deepest(robot, p.x, p.y, p.z, yaw)
        contact = self.contacts.get(robot)
        if hit is not None:
            box, depth = hit
            if contact is None or not same_box(contact.box, box):
                if contact is not None:
                    self.end(robot, contact)
                contact = Contact(now, box, (p.x, p.y, p.z), yaw, depth)
                self.contacts[robot] = contact
                waypoint = self.waypoints.get(robot)
                self.get_logger().warn(
                    f"{robot} runs into {describe(box)} at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}), "
                    f"heading {math.degrees(yaw):.0f} deg, {depth:.2f} m in, waypoint "
                    + (f"({waypoint[0]:.2f}, {waypoint[1]:.2f})" if waypoint else "none"))
            elif depth > contact.depth:
                contact.depth = depth
                contact.position = (p.x, p.y, p.z)
                contact.yaw = yaw
            contact.last = now
        elif contact is not None:
            self.end(robot, contact)
            del self.contacts[robot]

    def end(self, robot, contact):
        self.done.append((robot, contact))
        x, y, z = contact.position
        self.get_logger().info(
            f"{robot} is out of {describe(contact.box)} "
            f"after {contact.last - contact.start:.1f} s, "
            f"at most {contact.depth:.2f} m in, at ({x:.2f}, {y:.2f}, {z:.2f}) heading "
            f"{math.degrees(contact.yaw):.0f} deg")

    def summary(self):
        for robot, contact in list(self.contacts.items()):
            self.end(robot, contact)
        self.contacts.clear()
        if not self.done:
            self.get_logger().info("no collisions")
            return
        lines = [f"{len(self.done)} collisions:"]
        for robot, c in self.done:
            x, y, z = c.position
            lines.append(f"  {robot}: {describe(c.box)}, {c.last - c.start:.1f} s, "
                         f"{c.depth:.2f} m in, at ({x:.2f}, {y:.2f}, {z:.2f})")
        self.get_logger().info("\n".join(lines))


def same_box(a, b):
    return np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])


def describe(box):
    centre, size = box
    return (f"the box at ({centre[0]:.2f}, {centre[1]:.2f}, {centre[2]:.2f}) of "
            f"{size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} m")


def main():
    # Ctrl-C, or the end of the launch, stops the spinning but not rclpy, which the summary needs
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CollisionLog()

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
