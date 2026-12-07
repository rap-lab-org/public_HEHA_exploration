# ROS 2 Humble (Ubuntu 22.04) with what ground_stack needs to build
FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
        # ground_stack dependencies: its vehicle and Velodyne simulators, which the simulator does not
        # use, still need Gazebo and xacro to build (curl and unzip fetch its environments)
        gazebo \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-xacro \
        curl \
        ros-humble-joy \
        ros-humble-pcl-ros \
        unzip \
        # Development and graphics debugging tools
        bash-completion \
        build-essential \
        gdb \
        git \
        less \
        mesa-utils \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        sudo \
        vim \
    && rm -rf /var/lib/apt/lists/*

# RCH, the solver of global planning, which planner_node calls through an embedded Python
RUN pip3 install --no-cache-dir PyRCH==0.2.1

# Match the host UID/GID so the mounted src does not end up with root-owned files,
# and so X11 can grant access by local user
ARG USER_UID=1000
ARG USER_GID=1000
RUN (getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} ros) \
    && useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash ros \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros \
    && install -d -o ${USER_UID} -g ${USER_GID} /heha_ws /heha_ws/src

# ROS / workspace environment, shared by the entrypoint and .bashrc
COPY <<'EOF' /etc/ros_env.sh
source /opt/ros/humble/setup.bash
if [ -f /heha_ws/install/setup.bash ]; then
    source /heha_ws/install/setup.bash
fi
EOF

# Container entrypoint: load the environment, then run the given command
COPY --chmod=755 <<'EOF' /entrypoint.sh
#!/bin/bash
set -e
source /etc/ros_env.sh
exec "$@"
EOF

RUN echo 'source /etc/ros_env.sh' >> /home/ros/.bashrc

USER ros
WORKDIR /heha_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
