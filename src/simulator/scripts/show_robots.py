#!/usr/bin/env python3
"""Show the robots and their planned paths in RViz.

Each robot is a model that follows its state_estimation: quadruped is the Unitree Go2 of
go2_description, standing with its legs in a stance, wheel the AgileX Scout Mini of
scout_description, with its lidar on a mast. The models are only shown, nothing sees or hits them.
  out: /<robot>/robot_description (std_msgs/String, latched), for the RobotModel displays
       /<robot>/tf_static, the links of the model below its sensor frame, which tf_merge puts in /tf
       /<robot>/planned_path, the path of the local planner in the frame <robot>/vehicle
"""

import math
import xml.etree.ElementTree as ElementTree

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# The base of the Go2 stands this far below the pose of /quadruped/state_estimation
GO2_DROP = 0.08
# The Scout Mini: its base_link above the ground and the top of its body, and the lidar above the
# ground, as in the simulation (body_height of robot_sim)
SCOUT_BASE, SCOUT_TOP, SCOUT_LIDAR = 0.181, 0.25, 0.75


def go2():
    """The Go2, hanging from the sensor frame."""
    return model("go2_description", "go2_stance.urdf", "base", -GO2_DROP)


def scout():
    """The Scout Mini, hanging from the sensor frame, with a mast up to the lidar."""
    mast = SCOUT_LIDAR - SCOUT_TOP - 0.035  # up to the bottom of the lidar
    return model(
        "scout_description", "scout_mini.urdf", "base_link", SCOUT_BASE - SCOUT_LIDAR,
        f'<visual><origin xyz="0 0 {-0.035 - mast / 2}"/><geometry><cylinder radius="0.015" '
        f'length="{mast}"/></geometry><material name="mast"><color rgba="0.6 0.6 0.6 1"/>'
        '</material></visual><visual><geometry><cylinder radius="0.05" length="0.07"/></geometry>'
        '<material name="lidar"><color rgba="0.1 0.1 0.1 1"/></material></visual>')


def model(package, urdf, base, height, sensor_visuals=""):
    """A URDF of a package with a sensor link on top of its base link, `height` above it."""
    root = ElementTree.parse(f"{get_package_share_directory(package)}/urdf/{urdf}").getroot()
    root.append(ElementTree.fromstring(f'<link name="sensor">{sensor_visuals}</link>'))
    root.append(ElementTree.fromstring(
        f'<joint name="sensor_joint" type="fixed"><parent link="sensor"/><child link="{base}"/>'
        f'<origin xyz="0 0 {height}" rpy="0 0 0"/></joint>'))
    return ElementTree.tostring(root, encoding="unicode")


def links(urdf):
    """The transforms of the fixed joints of a URDF, from parent to child link."""
    transforms = []
    for joint in ElementTree.fromstring(urdf).iter("joint"):
        t = TransformStamped()
        t.header.frame_id = joint.find("parent").get("link")
        t.child_frame_id = joint.find("child").get("link")
        origin = joint.find("origin")
        origin = {} if origin is None else origin.attrib
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        r, p, y = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
        cr, sr, cp, sp = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2)
        cy, sy = math.cos(y / 2), math.sin(y / 2)
        q = t.transform.rotation
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        transforms.append(t)
    return transforms


class ShowRobots(Node):
    def __init__(self):
        super().__init__("show_robots")
        robots = self.declare_parameter("robots", [""]).value
        self.keep = []  # the latched publishers
        for robot in robots:
            urdf = {"quadruped": go2, "wheel": scout}[robot]()
            description = self.create_publisher(String, f"/{robot}/robot_description", LATCHED)
            description.publish(String(data=urdf))
            # Stamped 0: they hold at all times
            static = self.create_publisher(TFMessage, f"/{robot}/tf_static", LATCHED)
            static.publish(TFMessage(transforms=links(urdf)))
            self.keep += [description, static]
        # The path of the local planner is in the vehicle frame, which has the name of the robot as
        # a prefix in /tf
        self.paths = {robot: self.create_publisher(Path, f"/{robot}/planned_path", 5)
                      for robot in robots}
        for robot in robots:
            self.create_subscription(
                Path, f"/{robot}/path", lambda msg, robot=robot: self.on_path(robot, msg), 5)

    def on_path(self, robot, msg):
        msg.header.frame_id = f"{robot}/vehicle"
        self.paths[robot].publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(ShowRobots())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
