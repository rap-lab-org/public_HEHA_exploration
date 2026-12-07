# scout_description

The meshes of the AgileX Scout Mini, from the `scout_description` package of
[scout_ros](https://github.com/agilexrobotics/scout_ros) (BSD, commit 01e0788), and a URDF made from
its `scout_mini.urdf.xacro` that only shows the body and the wheels. Only what the simulator needs
to show the wheeled robot in RViz is kept: `simulator/scripts/show_robots.py` hangs
`urdf/scout_mini.urdf` from the frame of the lidar, on a mast.
