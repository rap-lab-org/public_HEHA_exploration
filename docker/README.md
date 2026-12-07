# ROS 2 Humble Image

This directory builds the image and runs the container. Docker is required.

```bash
./build.sh              # creates heha_humble:latest (about 5.9 GB)
./build.sh --no-cache   # arguments are passed on to docker build
```

## Files

| File | Purpose |
|---|---|
| `build.sh` | Build script; passes in the current user's UID/GID |
| `run.sh` | Starts the container if needed and opens a shell in it |
| `Dockerfile` | Image definition, including the entrypoint and environment scripts |

## Build process

1. Start from `osrf/ros:humble-desktop` (Ubuntu 22.04)
2. Install the dependencies of ground_stack (`gazebo` 11.10.2, `gazebo_ros_pkgs`, `xacro`, `joy`, `pcl_ros`) and development tools with apt
3. Install [PyRCH](https://pypi.org/project/PyRCH/), the RCH solver that planner_node calls for global planning, with pip
4. Create a `ros` user with the same UID/GID as the host user, so mounted sources do not become root-owned
5. Set up the entrypoint and `.bashrc`, so ROS 2 and the workspace are ready to use inside the container

## Run

Run from any terminal, as many times as you like:

```bash
./docker/run.sh          # opens a shell in the container "heha"
./docker/run.sh <cmd>    # runs a command in it instead
docker stop heha         # stops the container (it is removed when stopped)
```

The first call starts the container in the background; every call then opens a shell in it
with `docker exec`, so closing a terminal never stops the others. With an NVIDIA GPU the
container gets `--gpus all`, and `__NV_PRIME_RENDER_OFFLOAD=1` so that OpenGL also uses it on
laptops whose display runs on the integrated GPU.

The workspace is `/heha_ws`. Its build results stay in the Docker volume `heha_ws`.
