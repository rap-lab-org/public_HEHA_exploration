<div align="center">
  <h2>HEHA: Bounded Suboptimal Planning for Constrained<br/>Routing and Its Use in Heterogeneous Multi-Robot<br/>Exploration of Unknown Environments</h2>
  <p>Longrui Yang<sup>†</sup>, Yiyu Wang<sup>†</sup>, Jingfan Tang<sup>†</sup>, Yunpeng Lyu, Shizhe Zhao, Chao Cao, Zhongqiang Ren</p>
  <p><sub><sup>†</sup> 共同第一作者</sub></p>
  <p><i>IEEE Transactions on Robotics</i>, 2026</p>
  <p><a href="https://ieeexplore.ieee.org/abstract/document/11807946">论文</a> · <a href="README.md">English</a></p>
  <img src="assets/heha.gif" alt="轮式机器人和四足机器人协同探索大厅" width="60%"/>
  <p><sub>轮式机器人（AgileX Scout Mini）和四足机器人（Unitree Go2）在仿真中协同探索一层半的大厅。</sub></p>
</div>

一台轮式机器人和一只四足机器人共同探索一个一层半的大厅，与论文中的真机演示相同：轮式机器人探索平地，
四足机器人还能走楼梯上到平台。两台机器人共享一张体素地图。规划器在每台机器人的地图上找出前沿，
为每台机器人在其附近做局部规划，为整个团队做全局规划，再把每台机器人的路线转成航点交给它的导航栈。
全部在 Docker 中的 ROS 2 Humble 里运行。

## 名称

| 缩写 | 英文全称 | 含义 |
|---|---|---|
| HEHA | Hierarchical Exploration with Heterogeneous Agents | 论文中的探索规划器，位于 `src/planner`：全局规划加局部规划 |
| mHPP | Multiple Hamiltonian Path Problem | 全局规划：经过所有局部区域之外的前沿、每台机器人一条路径、最小化最长路径 |
| RCH | Routing with Constraints and Heterogeneity | mHPP 的有界次优求解器，只把机器人能到达的前沿分给它 |
| TSP | Traveling Salesman Problem | 局部规划：每台机器人从当前位置出发、经过其周围方形区域内的前沿再回到原处的回路 |
| Hetero-frontier | Heterogeneous frontier | 异构前沿：并非所有机器人都能到达或看到的前沿；局部规划降低去那里的代价，见式 (9) |
| Vertex | Vertex of a frontier | 前沿的观测点：离前沿近、在其已知一侧、雷达能看到前沿的路网节点 |

## 仓库内容

| 目录 | 内容 |
|---|---|
| `src/planner/` | HEHA 规划器：共享体素地图、地形分析、前沿、路网、局部与全局规划、航点，以及 RViz 面板 |
| `src/simulator/` | 机器人及其雷达在大厅中的运动学仿真、导航栈、RViz |
| `src/environments/` | 大厅：Gazebo 模型（仿真雷达照射其中的箱体）和点云 |
| `src/navigation_stack/ground_stack/` | 子模块：两台机器人的地形分析、局部规划器和路径跟踪器 |
| `src/go2_description/`、`src/scout_description/` | Unitree Go2 和 AgileX Scout Mini 的网格与 URDF，仅用于 RViz 显示 |
| `docker/` | ROS 2 Humble 镜像和启动容器的脚本 |

## 在新电脑上开始

推荐：装有 Docker 和 X11 显示的 x86-64 Linux，16 GB 内存，10 GB 空闲磁盘空间，用于镜像（约 5.9 GB）和编译结果。
不需要 GPU；如有 NVIDIA GPU 并安装了 NVIDIA Container Toolkit，RViz 会使用它。

```bash
git clone --recursive https://github.com/rap-lab-org/public_HEHA_exploration.git
cd public_HEHA_exploration
./docker/build.sh   # 镜像 heha_humble
./docker/run.sh     # 在容器 heha 中打开 shell，位于 /heha_ws
```

在容器中编译一次工作空间：

```bash
colcon build --symlink-install
source install/setup.bash
```

`run.sh` 把 `src/` 挂载进容器，编译结果保存在 Docker 卷 `heha_ws` 中。每开一个新终端就再运行一次：
它会在同一个容器里再开一个 shell。`docker stop heha` 停止容器。详见 [docker/README.md](docker/README.md)。

## 运行探索

在第一个终端中，启动大厅中的机器人、它们的导航栈和 RViz：

```bash
ros2 launch simulator simulator.launch.py                    # 两台机器人
ros2 launch simulator simulator.launch.py robot:=quadruped   # 只启动其中一台
```

在第二个终端中，启动规划器：

```bash
ros2 launch planner planner.launch.py
ros2 launch planner planner.launch.py drive:=false   # 只规划并显示路线，不驱动机器人
```

机器人从大厅入口出发，轮式机器人在 (0, 1)，四足机器人在 (0, −1)（`src/simulator/config/start_poses.yaml`）。
RViz 显示机器人、随雷达扫描逐步建起来的体素地图（按高度着色）、前沿、路线和规划图（`/planner/graph`）。**Planner** 面板（Panels → Add New Panel → planner/PlannerPanel）显示每台机器人在上一个规划周期中的状态：
目标、路线、到每个前沿要多久，以及它为什么把某个前沿留给别的机器人。机器人撞进墙或家具时，`collision_log` 会打印警告，结束时给出汇总。
`trajectory` 画出每台机器人走过的轨迹，结束时打印每台机器人走了多远；加上 `trajectory:=<目录>` 时，
还会把轨迹以 CSV（t, x, y, z, yaw）保存到该目录：

```bash
ros2 launch simulator simulator.launch.py trajectory:=/heha_ws/runs/1
```

## 规划器如何工作

| 节点 | 作用 |
|---|---|
| `mapping_node` | 把每台机器人的每帧扫描放进一张 0.1 m 的体素地图，每 0.5 s 发给 `planner_node` |
| `planner_node` | 每秒一次：地形分析（平地、楼梯、障碍）、每台机器人的占据地图、前沿、路网、观测点；每 2.5 s 按优先级做局部规划；附近没有前沿的机器人做全局规划（RCH）；给每台机器人一条路线 |
| `waypoint_converter` | 把路线转成机器人前方不远处的航点，交给它的导航栈 |

参数在 [src/planner/config/hall.yaml](src/planner/config/hall.yaml) 中。

## 机器人

| 机器人 | RViz 中的模型 | 尺寸 | 速度 | 雷达离地高度 | 楼梯 |
|---|---|---|---|---|---|
| `wheel` | AgileX Scout Mini | 0.61 × 0.58 m | 1.0 m/s | 0.75 m | 不能 |
| `quadruped` | Unitree Go2 | 0.6 × 0.3 m | 0.6 m/s | 0.4 m | 能，台阶最高 0.2 m；可原地转向 |

两台机器人都由 `robot_sim` 以同样的方式仿真：按导航栈的指令驱动机器人，把它放在脚下的地面上，并从真实位姿向大厅的箱体发射雷达光线。
没有 Gazebo，也没有物理仿真；机器人不会与大厅或彼此发生碰撞。

## 引用

```bibtex
@article{yang2026heha,
  title={HEHA: Bounded Suboptimal Planning for Constrained Routing and Its Use in Heterogeneous Multi-Robot Exploration of Unknown Environments},
  author={Yang, Longrui and Wang, Yiyu and Tang, Jingfan and Lyu, Yunpeng and Zhao, Shizhe and Cao, Chao and Ren, Zhongqiang},
  journal={IEEE Transactions on Robotics},
  year={2026},
  publisher={IEEE}
}
```
