#!/usr/bin/env python3
"""Publish the point cloud of the environment once, for RViz.

  out: /environment_cloud (sensor_msgs/PointCloud2, map frame, latched), in voxels of `voxel` m
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField


def read_pcd(path):
    """The points of a PCD file with the fields x y z as floats, in binary or ASCII."""
    with open(path, "rb") as f:
        header = {}
        while True:
            words = f.readline().decode().split()
            if words:
                header[words[0]] = words[1:]
            if words and words[0] == "DATA":
                break
        if header["FIELDS"] != ["x", "y", "z"]:
            raise RuntimeError(f"{path} has the fields {header['FIELDS']}, not x y z")
        count = int(header["POINTS"][0])
        if header["DATA"][0] == "binary":
            return np.frombuffer(f.read(12 * count), dtype="<f4").reshape(count, 3)
        return np.loadtxt(f, dtype=np.float32).reshape(-1, 3)


class EnvironmentCloud(Node):
    def __init__(self):
        super().__init__("environment_cloud")
        path = self.declare_parameter("cloud", "").value
        voxel = self.declare_parameter("voxel", 0.1).value
        points = read_pcd(path)
        cells = np.unique(np.floor(points / voxel).astype(np.int64), axis=0)
        points = ((cells + 0.5) * voxel).astype(np.float32)

        msg = PointCloud2()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = len(points)
        msg.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate("xyz")]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        msg.data = points.tobytes()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(PointCloud2, "/environment_cloud", latched)
        self.publisher.publish(msg)
        self.get_logger().info(f"{len(points)} voxels of {path}")


def main():
    rclpy.init()
    try:
        rclpy.spin(EnvironmentCloud())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
