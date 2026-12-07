<div align="center">
  <h2>HEHA: Bounded Suboptimal Planning for Constrained<br/>Routing and Its Use in Heterogeneous Multi-Robot<br/>Exploration of Unknown Environments</h2>
  <p>Longrui Yang<sup>†</sup>, Yiyu Wang<sup>†</sup>, Jingfan Tang<sup>†</sup>, Yunpeng Lyu, Shizhe Zhao, Chao Cao, Zhongqiang Ren</p>
  <p><sub><sup>†</sup> Equal contribution</sub></p>
  <p><i>IEEE Transactions on Robotics</i>, 2026</p>
  <p><a href="https://ieeexplore.ieee.org/abstract/document/11807946">Paper</a> · <a href="README.zh-CN.md">中文说明</a></p>
  <img src="assets/heha.gif" alt="The wheeled robot and the quadruped exploring the hall" width="60%"/>
  <p><sub>A wheeled robot (AgileX Scout Mini) and a quadruped (Unitree Go2) explore a hall of one floor and a half in simulation.</sub></p>
</div>

This repository contains code to simulate a wheeled robot and a quadruped explore a hall of one floor and a half together.
It provides navigation stacks, mapping and planning modules of the whole system.

## Names

| Label | Full name | Description |
|---|---|---|
| HEHA | Hierarchical Exploration with Heterogeneous Agents | The exploration planner of the paper, in `src/planner`: global and local planning |
| mHPP | Multiple Hamiltonian Path Problem | Global planning: a min-max set of paths, one per robot, through the frontiers outside all local areas |
| RCH | Routing with Constraints and Heterogeneity | The bounded-suboptimal solver of the mHPP, which only gives a robot the frontiers it can reach |

## Repository contents

| Directory | Contents |
|---|---|
| `src/planner/` | The HEHA planner: shared voxel map, terrain analysis, frontiers, roadmaps, local and global planning, waypoints, and an RViz panel |
| `src/simulator/` | Kinematic simulation of the robots and their lidars in the hall, the navigation stacks, RViz |
| `src/environments/` | The hall: its Gazebo model, whose boxes the simulated lidars see, and its point cloud |
| `src/navigation_stack/ground_stack/` | Submodule: terrain analysis, local planner and path follower of both robots |
| `src/go2_description/`, `src/scout_description/` | Meshes and URDFs of the Unitree Go2 and the AgileX Scout Mini, only for RViz |
| `docker/` | The ROS 2 Humble image and the script that runs the container |

## Start on a new computer

Recommended: x86-64 Linux with Docker, an X11 display, 16 GB RAM and 10 GB free disk space for the image (about 5.9 GB) and the build. A GPU is not needed; with an NVIDIA GPU and the NVIDIA Container Toolkit, RViz uses it.

```bash
git clone --recursive https://github.com/rap-lab-org/public_HEHA_exploration.git
cd public_HEHA_exploration
./docker/build.sh   # the image heha_humble
./docker/run.sh     # a shell in the container heha, in /heha_ws
```

In the container, build the workspace once:

```bash
colcon build --symlink-install
source install/setup.bash
```

`run.sh` mounts `src/` into the container and keeps the build in the Docker volume `heha_ws`. Run it again in every new terminal: it opens another shell in the same container. `docker stop heha` stops the container. See [docker/README.md](docker/README.md) for details.

## Run the exploration

In one terminal, start the robots in the hall, their navigation stacks and RViz:

```bash
ros2 launch simulator simulator.launch.py                    # both robots
```

In a second terminal, start the planner:

```bash
ros2 launch planner planner.launch.py
ros2 launch planner planner.launch.py drive:=false   # only plan and show the routes
```

The robots start at the entrance of the hall, the wheeled robot at (0, 1), the quadruped at (0, −1) (`src/simulator/config/start_poses.yaml`). RViz shows the robots, the voxel map as the lidars build it up, coloured by height, the frontiers, the routes and the planning graph (`/planner/graph`). `trajectory` draws where each robot has been, and prints how far each went at the end.

## Robots

| Robot | Model in RViz | Size | Speed | Lidar above the ground | Stairs |
|---|---|---|---|---|---|
| `wheel` | AgileX Scout Mini | 0.61 × 0.58 m | 1.0 m/s | 0.75 m | no |
| `quadruped` | Unitree Go2 | 0.6 × 0.3 m | 0.6 m/s | 0.4 m | yes, steps up to 0.2 m; turns in place |

Both are simulated alike by `robot_sim`: it drives the robot as its navigation stack commands, puts it on the ground under it, and casts the rays of its lidar at the boxes of the hall from its true pose. There is no Gazebo and no physics; the robots do not collide with the hall or with each other.

## Citation

```bibtex
@article{yang2026heha,
  title={HEHA: Bounded Suboptimal Planning for Constrained Routing and Its Use in Heterogeneous Multi-Robot Exploration of Unknown Environments},
  author={Yang, Longrui and Wang, Yiyu and Tang, Jingfan and Lyu, Yunpeng and Zhao, Shizhe and Cao, Chao and Ren, Zhongqiang},
  journal={IEEE Transactions on Robotics},
  year={2026},
  publisher={IEEE}
}
```
