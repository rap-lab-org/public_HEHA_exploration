"""Top-level launch: run the robots and their navigation stacks in the hall.

ros2 launch simulator simulator.launch.py                        # both robots
ros2 launch simulator simulator.launch.py robot:=quadruped       # only one of them
ros2 launch simulator simulator.launch.py trajectory:=/heha_ws/runs/1   # save the trajectories

The hall has one floor and a half, as in the demonstration on real robots of HEHA: wheel explores
the flat ground, quadruped also takes the stairs to the platform.
Both robots are simulated alike, by robot_sim, each with its own size, speed and steps: a kinematic
simulation that drives the robot as its navigation stack commands, and casts the rays of its lidar
at the boxes of the hall's Gazebo model, from the true pose. Both navigate with the ground stack
(terrain analysis, local planner, path follower), each with its own parameters. There is no Gazebo:
RViz shows the hall's point cloud and the models of the robots (show_robots).

Every robot has the same interface, in a namespace with its name:
  out: /<robot>/state_estimation (nav_msgs/Odometry, the true pose of the lidar),
       /<robot>/registered_scan (PointCloud2, map frame)
  in:  /<robot>/way_point (geometry_msgs/PointStamped)
The map frame is shared, the other frames are called <robot>/sensor and so on in /tf.

Neither robot collides with the hall in the simulation: collision_log warns when one of them goes
into a wall or a piece of furniture, and sums the collisions up at the end.

The hall comes from environments, the start poses from config/start_poses.yaml.
"""

import math
import os
import xml.etree.ElementTree as ElementTree

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

ENVIRONMENT = "hall"  # in environments

# The nodes of the ground stack use absolute names, which a namespace does not change
STACK_TOPICS = [
    "added_obstacles", "check_obstacle", "cmd_vel", "free_paths", "joy", "map_clearing",
    "navigation_boundary", "path", "registered_scan", "speed", "stacked_scans", "state_estimation",
    "stop", "terrain_map", "way_point",
]


def include(package, launch_file, source=FrontendLaunchDescriptionSource, **arguments):
    return IncludeLaunchDescription(
        source(os.path.join(get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=[(name, str(value)) for name, value in arguments.items()])


def in_namespace(robot, topics=()):
    """Put all nodes that follow into the namespace of a robot."""
    return [PushRosNamespace(robot)] + [
        SetRemap(f"/{topic}", f"/{robot}/{topic}") for topic in ("tf", "tf_static", *topics)]


def vehicle_frame():
    """The sensor frame comes from the simulated lidar, cmd_vel is in the vehicle frame."""
    return Node(package="tf2_ros", executable="static_transform_publisher",
                name="vehicle_frame", arguments=["--frame-id", "sensor",
                                                 "--child-frame-id", "vehicle"])


def boxes(model):
    """The collision boxes of a Gazebo model, as centre and size of each, for robot_sim. The
    boxes must not be rotated, nor the model's link."""
    values = []
    for collision in ElementTree.parse(model).getroot().iter("collision"):
        pose = [float(v) for v in collision.findtext("pose", "0 0 0 0 0 0").split()]
        size = collision.findtext("geometry/box/size")
        if size is None or any(pose[3:]):
            raise RuntimeError(f"{model}: {collision.get('name')} is no box that is not rotated")
        values += pose[:3] + [float(v) for v in size.split()]
    return values


QUADRUPED_SPEED = 0.6  # m/s, at most, for the quadruped, `speed` in the planner's hall.yaml

# Size of the quadruped for the local planner, which keeps a circle of 0.45 times the diagonal
# clear, shrunk by the path scale down to minPathScale when it has to squeeze through. At the
# smallest scale, the circle still covers half the length of a Go2 (0.7 m): 0.35 m; at full scale
# it is 0.47 m, and the door and the stairs of the hall, 1.6 m wide, still let it through.
QUADRUPED_LENGTH, QUADRUPED_WIDTH = 0.95, 0.45


def quadruped(model, start):
    """The ground stack with the parameters of CMU's Go2 (autonomy_stack_go2), but for the size, the
    speed and the steps of the stairs."""
    goal = {"goalX": float(start["x"]), "goalY": float(start["y"])}
    return [
        robot_sim(model, start, max_vx=1.0, max_vy=0.35, max_vyaw=1.5, body_height=0.4,
                  max_step=0.2, length=0.6, width=0.3),
        vehicle_frame(),
        Node(package="terrain_analysis", executable="terrainAnalysis", name="terrainAnalysis",
             output="screen", parameters=[{
                 "scanVoxelSize": 0.05, "decayTime": 2.0, "noDecayDis": 4.0, "clearingDis": 8.0,
                 "useSorting": True, "quantileZ": 0.25, "considerDrop": True,
                 "limitGroundLift": False, "maxGroundLift": 0.15, "clearDyObs": False,
                 "minDyObsDis": 0.3, "minDyObsAngle": 0.0, "minDyObsRelZ": -0.3,
                 "absDyObsRelZThre": 0.2, "minDyObsVFOV": -16.0, "maxDyObsVFOV": 16.0,
                 "minDyObsPointNum": 1, "noDataObstacle": False, "noDataBlockSkipNum": 0,
                 "minBlockPointNum": 10,
                 "vehicleHeight": 1.0,  # higher points are no obstacles for the Go2
                 "voxelPointUpdateThre": 100, "voxelTimeUpdateThre": 2.0,
                 "minRelZ": -1.5, "maxRelZ": 0.5, "disRatioZ": 0.2}]),
        Node(package="local_planner", executable="localPlanner", name="localPlanner",
             output="screen", parameters=[{
                 "pathFolder": os.path.join(get_package_share_directory("local_planner"), "paths"),
                 "vehicleLength": QUADRUPED_LENGTH, "vehicleWidth": QUADRUPED_WIDTH,
                 "sensorOffsetX": 0.0, "sensorOffsetY": 0.0, "twoWayDrive": False,
                 "laserVoxelSize": 0.05, "terrainVoxelSize": 0.2, "useTerrainAnalysis": True,
                 "checkObstacle": True, "checkRotObstacle": False, "adjacentRange": 3.5,
                 # above the steps of the stairs, 0.125 m, as the ground under the points is
                 # estimated over a few of them
                 "obstacleHeightThre": 0.3,
                 "groundHeightThre": 0.1, "costHeightThre": 0.1, "costScore": 0.02,
                 "useCost": False, "pointPerPathThre": 2, "minRelZ": -0.5, "maxRelZ": 0.25,
                 # Only paths that set off within 30 degrees of the way point: the local planner
                 # favours paths that set off straight ahead (by the 4th power of a weight), so
                 # within 90 degrees it takes a wide arc to a way point to the side, as a car
                 # would. A path that sets off to the side makes pathFollower stop and turn the
                 # Go2 on the spot first, as it is more than dirDiffThre off its heading.
                 "maxSpeed": QUADRUPED_SPEED, "dirWeight": 0.02, "dirThre": 30.0,
                 "dirToVehicle": False, "pathScale": 1.0, "minPathScale": 0.75,
                 "pathScaleStep": 0.25, "pathScaleBySpeed": True, "minPathRange": 1.0,
                 "pathRangeStep": 0.5, "pathRangeBySpeed": True, "pathCropByGoal": True,
                 "autonomyMode": True, "autonomySpeed": QUADRUPED_SPEED, "joyToSpeedDelay": 2.0,
                 "joyToCheckObstacleDelay": 5.0, "goalClearRange": 0.5, **goal}]),
        Node(package="local_planner", executable="pathFollower", name="pathFollower",
             output="screen", parameters=[{
                 "sensorOffsetX": 0.0, "sensorOffsetY": 0.0, "pubSkipNum": 1,
                 "twoWayDrive": False, "lookAheadDis": 0.5, "yawRateGain": 1.5,
                 "stopYawRateGain": 1.5, "maxYawRate": 80.0, "maxSpeed": QUADRUPED_SPEED,
                 "maxAccel": 2.0, "switchTimeThre": 1.0, "dirDiffThre": 0.4, "stopDisThre": 0.3,
                 "slowDwnDisThre": 0.75, "useInclRateToSlow": False, "inclRateThre": 120.0,
                 "slowRate1": 0.25, "slowRate2": 0.5, "slowTime1": 2.0, "slowTime2": 2.0,
                 "useInclToStop": False, "inclThre": 45.0, "stopTime": 5.0, "noRotAtStop": False,
                 "noRotAtGoal": True, "autonomyMode": True, "autonomySpeed": QUADRUPED_SPEED,
                 "joyToSpeedDelay": 2.0}]),
    ]


WHEEL_SPEED = 1.0  # m/s, at most, for the wheeled robot
SCOUT_LENGTH, SCOUT_WIDTH = 0.61, 0.58  # m, of the wheeled robot, an AgileX Scout Mini


def robot_sim(model, start, **parameters):
    """The simulation of a robot, from its start pose: x, y, the height z of the ground, and yaw."""
    return Node(package="simulator", executable="robot_sim", name="robot_sim", output="screen",
                parameters=[{"boxes": boxes(model), "x": float(start["x"]), "y": float(start["y"]),
                             "z": float(start["z"]), "yaw": float(start.get("yaw", 0.0)),
                             **parameters}])


def wheel(model, start):
    """The ground stack with its own parameters, as in its simulation of a wheeled robot, the size
    of a Scout Mini: the lidar 0.75 m above the ground, which it does not leave, as it takes no
    steps."""
    return [
        robot_sim(model, start, max_vx=WHEEL_SPEED, max_vy=0.0, max_vyaw=math.radians(90.0),
                  body_height=0.75, max_step=0.05, length=SCOUT_LENGTH, width=SCOUT_WIDTH),
        # The planner counts on this speed, `speed` of the wheel in the planner's hall.yaml
        include("local_planner", "local_planner.launch", goalX=start["x"], goalY=start["y"],
                vehicleLength=SCOUT_LENGTH, vehicleWidth=SCOUT_WIDTH,
                maxSpeed=WHEEL_SPEED, autonomySpeed=WHEEL_SPEED),
        include("terrain_analysis", "terrain_analysis.launch"),
    ]


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    environment = ENVIRONMENT
    config = os.path.join(get_package_share_directory("simulator"), "config")
    with open(os.path.join(config, "start_poses.yaml")) as f:
        start = yaml.safe_load(f)
    robots = ["wheel", "quadruped"] if value("robot") == "all" else [value("robot")]
    environments = os.path.join(get_package_share_directory("environments"), "meshes")
    if not os.path.isdir(os.path.join(environments, environment)):
        raise RuntimeError(f"The {environment} is missing, build environments first")
    cloud = os.path.join(environments, environment, "preview", "pointcloud.pcd")

    actions = [
        Node(package="simulator", executable="environment_cloud.py", name="environment_cloud",
             output="screen", parameters=[{"cloud": cloud}]),
        Node(package="simulator", executable="tf_merge.py", name="tf_merge",
             output="screen", parameters=[{"robots": robots}]),
        Node(package="simulator", executable="show_robots.py", name="show_robots",
             output="screen", parameters=[{"robots": robots}]),
        Node(package="simulator", executable="collision_log.py", name="collision_log",
             output="screen", parameters=[{"robots": robots}]),
        Node(package="simulator", executable="trajectory.py", name="trajectory",
             output="screen", parameters=[{"robots": robots, "directory": value("trajectory")}]),
    ]
    if value("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(config, "robots.rviz")]))
    model = os.path.join(environments, environment, "model.sdf")
    for robot, stack in (("wheel", wheel), ("quadruped", quadruped)):
        if robot in robots:
            actions.append(GroupAction(in_namespace(robot, STACK_TOPICS) + stack(model, start[robot])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="all", choices=["all", "wheel", "quadruped"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("trajectory", default_value="",
                              description="directory to save the trajectories in, as CSV"),
        OpaqueFunction(function=setup),
    ])
