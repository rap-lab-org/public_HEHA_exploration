# go2_description

The meshes of the Unitree Go2, from the `go2_description` package of Unitree's
[unitree_ros](https://github.com/unitreerobotics/unitree_ros) (BSD-3-Clause), and a URDF made once from its `robot.xacro`, standing with its legs in a stance.
Only what the simulator needs to show the quadruped in RViz is kept: `simulator/scripts/show_robots.py` hangs
`urdf/go2_stance.urdf` from the frame of the lidar.
